#include <Arduino.h>
#include <Servo.h>

const int SERVO_COUNT = 4;
const int PINS[SERVO_COUNT] = {5, 6, 9, 10};
const int HOME_ANGLE = 90;
const int STEP_DELAY = 10;      // 1도 움직일 때마다 기다리는 시간(ms)

// 요구사항의 "1번핀", "2번핀" = 첫 번째, 두 번째 서보
const int SERVO_1 = 0;          // 5번 핀
const int SERVO_2 = 1;          // 6번 핀
// 9번, 10번 핀 서보는 90도로 유지만 하고 움직이지 않는다

Servo servos[SERVO_COUNT];
int angles[SERVO_COUNT];        // 각 서보의 현재 각도


// 현재 각도에서 목표 각도까지 1도씩 천천히 움직인다
void moveServo(int index, int target) {
  int step = (target > angles[index]) ? 1 : -1;
  for (int angle = angles[index]; angle != target; ) {
    angle += step;
    servos[index].write(angle);
    delay(STEP_DELAY);
  }
  angles[index] = target;
}


// 기본 설정: 모든 각도를 90도로
void setDefault() {
  for (int i = 0; i < SERVO_COUNT; i++) {
    moveServo(i, HOME_ANGLE);
  }
}


// 쳐내기: 1번 0도 -> 2번 0도 -> 1번 180도 -> 기본 설정
void strike() {
  moveServo(SERVO_1, 90);
  moveServo(SERVO_2, 20);
  moveServo(SERVO_1, 170);
  moveServo(SERVO_2, 90);
  setDefault();
}


void close(){
  setDefault();
  moveServo(SERVO_1, 90);
  moveServo(SERVO_2, 10);
}


void setup() {
  Serial.begin(9600);
  // 전원을 켠 직후에는 실제 각도를 알 수 없으므로 90도를 바로 지정한다
  for (int i = 0; i < SERVO_COUNT; i++) {
    servos[i].write(HOME_ANGLE);
    servos[i].attach(PINS[i]);
    angles[i] = HOME_ANGLE;
  }
  Serial.println("READY");
}


// 받은 명령 한 줄을 실행하고, 끝나면 완료 메시지를 보낸다
void runCommand(const String &command) {
  if (command == "strike") {
    strike();
    setDefault();
    Serial.println("strike done");
  }
  else if (command == "close") {
    setDefault();
    close();
    Serial.println("Close Done");
  }
  else if (command == "default") {
    setDefault();
    Serial.println("Default Done");
  }
  else {
    Serial.println("Unknown Command");
  }
}

void loop() {
  // Serial.read()는 한 글자씩만 읽으므로, 줄바꿈이 올 때까지 모아서 비교한다
  static String command;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (command.length() < 16) command += c;
    }
    else if (command.length() > 0) {
      runCommand(command);
      command = "";
    }
  }
}
