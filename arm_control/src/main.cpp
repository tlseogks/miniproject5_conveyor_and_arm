/*
 * 분류 팔 - Arduino UNO 펌웨어
 *
 * Jetson 과 USB 로 직접 연결. Jetson 이 감지된 물체 id 를 시리얼로 보내면
 * 우노가 D5 / D6 서보로 분류 동작을 스스로 실행하고, 끝나면 "DONE" 을 보낸다.
 *
 * 시리얼 (9600 baud, 줄바꿈 없이 한 글자만 보내도 되고 "0\n" 처럼 보내도 됨)
 *   0      : 물체 id 0 -> A 동작  -> "ACK A" ... "DONE A"
 *   1      : 물체 id 1 -> B 동작  -> "ACK B" ... "DONE B"
 *   2 / 3  : 다른 팔 담당 id -> "SKIP 2" / "SKIP 3" (동작 안 함)
 *            동작 중에 0 / 1 을 또 받으면 "BUSY" (무시)
 *   X      : 즉시 정지 (그 자리 유지) -> "STOP"
 *   H      : 동작 취소 후 기본 자세 -> "HOME"
 *   ?      : 상태 -> "STATE IDLE" / "STATE RUN A 2/5"
 *   P      : 연결 확인 -> "PONG"
 *   부팅 완료 시 "READY" 출력
 *
 * 동작 (기본 자세 D5 90°, D6 90°)
 *   A : D5 120° -> D6 170° -> D5 10°  -> D6 90° -> D5 90°
 *   B : D5 60°  -> D6 170° -> D5 170° -> D6 90° -> D5 90°
 *
 * 배선 (서보 전원은 외부 5V, GND 는 우노와 공통)
 *   D5, D6        : 분류 동작 서보
 *   D9, D10, D11  : 나머지 축 - 90° 로 고정 유지
 */
#include <Servo.h>
#include<Arduino.h>

const long BAUD = 9600;
const uint8_t N = 5;
const uint8_t PINS[N]     = {5, 6, 9, 10, 11};

// ---- 기구에 맞게 조정할 값 ----
const float MIN_DEG[N]    = { 10,  10,  10,   0,   0};   // 각 축 소프트 리밋
const float MAX_DEG[N]    = {170, 170, 170, 180, 180};
const float HOME_DEG[N]   = { 90,  90,  90,  90,  90};   // 기본 자세
const float TRIM_DEG[N]   = {  0,   0,   0,   0,   0};   // 서보 혼 조립 오차 보정
const int   PULSE_MIN_US  = 500;    // SG90: 0도  (개체차 있으면 조정)
const int   PULSE_MAX_US  = 2400;   // SG90: 180도
const float MAX_SPEED_DPS = 240.0;  // 축당 최대 속도 (도/초) - 떨림/전류 피크 완화
const unsigned long UPDATE_MS = 15; // 서보 갱신 주기

// ---- 분류 동작 (D5, D6 각도) ----
// 각 단계: 두 서보가 목표에 도착한 뒤 SETTLE_MS 만큼 더 기다리고 다음 단계로
const unsigned long SETTLE_MS = 300;
struct Step { uint8_t d5; uint8_t d6; };

const Step SEQ_A[] = {
  {120,  90},   // 0) D5 -> 120 (가야 할 10° 의 반대쪽으로 30° 먼저)
  {120, 170},   // 1) D6 -> 170
  { 10, 170},   // 2) D5 -> 10
  { 10,  90},   // 3) D6 -> 90 먼저 (기본자세로 복귀)
  { 90,  90},   // 4) D5 -> 90
};
const Step SEQ_B[] = {
  { 60,  90},   // 0) D5 -> 60 (가야 할 170° 의 반대쪽으로 30° 먼저)
  { 60, 170},   // 1) D6 -> 170
  {170, 170},   // 2) D5 -> 170
  {170,  90},   // 3) D6 -> 90 먼저
  { 90,  90},   // 4) D5 -> 90
};
const uint8_t LEN_A = sizeof(SEQ_A) / sizeof(SEQ_A[0]);
const uint8_t LEN_B = sizeof(SEQ_B) / sizeof(SEQ_B[0]);

Servo servos[N];
float cur[N];
float tgt[N];
unsigned long lastUpdateMs = 0;

// 분류 동작 상태
const Step *seq = NULL;
uint8_t seqLen = 0;
uint8_t seqStep = 0;
char seqLabel = 0;
unsigned long arrivedMs = 0;     // 0 이면 아직 도착 전

void writeServo(uint8_t i, float deg) {
  float d = constrain(deg + TRIM_DEG[i], 0.0, 180.0);
  int us = PULSE_MIN_US + (int)((PULSE_MAX_US - PULSE_MIN_US) * d / 180.0 + 0.5);
  servos[i].writeMicroseconds(us);
}

void setTarget(uint8_t i, float deg) {
  tgt[i] = constrain(deg, MIN_DEG[i], MAX_DEG[i]);
}

void goHome() {
  for (uint8_t i = 0; i < N; i++) setTarget(i, HOME_DEG[i]);
}

void loadStep() {
  setTarget(0, seq[seqStep].d5);
  setTarget(1, seq[seqStep].d6);
  arrivedMs = 0;
}

void startSequence(char label) {
  if (seq != NULL) {
    Serial.println(F("BUSY"));
    return;
  }
  seqLabel = label;
  seq = (label == 'A') ? SEQ_A : SEQ_B;
  seqLen = (label == 'A') ? LEN_A : LEN_B;
  seqStep = 0;
  loadStep();
  Serial.print(F("ACK "));
  Serial.println(label);
}

void updateSequence(unsigned long now) {
  if (seq == NULL) return;
  bool arrived = fabs(cur[0] - tgt[0]) < 0.01 && fabs(cur[1] - tgt[1]) < 0.01;
  if (!arrived) return;
  if (arrivedMs == 0) {
    arrivedMs = now;
    return;
  }
  if (now - arrivedMs < SETTLE_MS) return;
  seqStep++;
  if (seqStep >= seqLen) {
    seq = NULL;
    Serial.print(F("DONE "));
    Serial.println(seqLabel);
    return;
  }
  loadStep();
}

void handleChar(char c) {
  switch (c) {
    case '0': startSequence('A'); break;
    case '1': startSequence('B'); break;
    case '2': case '3':
      Serial.print(F("SKIP "));
      Serial.println(c);
      break;
    case 'X': case 'x':
      seq = NULL;
      for (uint8_t i = 0; i < N; i++) tgt[i] = cur[i];
      Serial.println(F("STOP"));
      break;
    case 'H': case 'h':
      seq = NULL;
      goHome();
      Serial.println(F("HOME"));
      break;
    case 'P': case 'p':
      Serial.println(F("PONG"));
      break;
    case '?':
      if (seq == NULL) {
        Serial.println(F("STATE IDLE"));
      } else {
        Serial.print(F("STATE RUN "));
        Serial.print(seqLabel);
        Serial.print(' ');
        Serial.print(seqStep + 1);
        Serial.print('/');
        Serial.println(seqLen);
      }
      break;
    case '\n': case '\r': case ' ':
      break;
    default:
      Serial.println(F("ERR"));
  }
}

void setup() {
  Serial.begin(BAUD);
  for (uint8_t i = 0; i < N; i++) {
    cur[i] = tgt[i] = HOME_DEG[i];
    writeServo(i, cur[i]);
    servos[i].attach(PINS[i], PULSE_MIN_US, PULSE_MAX_US);
    writeServo(i, cur[i]);
    delay(200);  // 서보를 하나씩 켜서 돌입전류 분산
  }
  lastUpdateMs = millis();
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available()) handleChar(Serial.read());

  unsigned long now = millis();
  if (now - lastUpdateMs < UPDATE_MS) return;
  float dt = (now - lastUpdateMs) / 1000.0;
  lastUpdateMs = now;

  float maxStep = MAX_SPEED_DPS * dt;
  for (uint8_t i = 0; i < N; i++) {
    float diff = tgt[i] - cur[i];
    if (diff > maxStep) diff = maxStep;
    else if (diff < -maxStep) diff = -maxStep;
    if (diff != 0) {
      cur[i] += diff;
      writeServo(i, cur[i]);
    }
  }

  updateSequence(now);
}
