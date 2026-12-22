#include <Arduino.h>
#include <Servo.h>

const int SERVO_COUNT = 4;
const int PINS[SERVO_COUNT] = {5, 6, 9, 10};
const int HOME_ANGLES[SERVO_COUNT] = {0, 0, 90, 90};  // 기본자세
const int STEP_DELAY = 10;      // 1도 움직일 때마다 기다리는 시간(ms)

// 0번 서보만 움직인다. 1, 2, 3번 서보는 기본자세를 유지만 한다
const int ARM = 0;
const int OPEN_ANGLE = HOME_ANGLES[ARM];
const int CLOSE_ANGLE = 90;
const int STRIKE_ANGLE = 180;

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


// 열기(기본자세): 0번 서보를 0도로
void open() {
  moveServo(ARM, OPEN_ANGLE);
}


// 막기: 0번 서보를 90도로
void close() {
  moveServo(ARM, CLOSE_ANGLE);
}


// 쳐내기: 0번 서보를 0도 -> 180도 -> 0도로 왕복
// 막은 상태에서 받아도 0도부터 시작하고, 끝나면 열린 상태가 된다
void strike() {
  open();
  moveServo(ARM, STRIKE_ANGLE);
  open();
}


void setup() {
  Serial.begin(9600);
  // 전원을 켠 직후에는 실제 각도를 알 수 없으므로 기본자세를 바로 지정한다
  for (int i = 0; i < SERVO_COUNT; i++) {
    servos[i].write(HOME_ANGLES[i]);
    servos[i].attach(PINS[i]);
    angles[i] = HOME_ANGLES[i];
  }
  Serial.println("READY");
}


// 받은 명령 한 줄을 실행하고, 끝나면 완료 메시지를 보낸다
//   0, 2 : 쳐내기
//   1, 3 : 받을 때마다 막기 / 열기를 번갈아 실행
//   strike, close, open : 해당 동작을 바로 실행 (GUI용)
void runCommand(const String &command) {
  bool toggle = (command == "1" || command == "3");
  bool closed = (angles[ARM] == CLOSE_ANGLE);

  if (command == "0" || command == "2" || command == "strike") {
    strike();
    Serial.println("Strike Done");
  }
  else if (command == "close" || (toggle && !closed)) {
    close();
    Serial.println("Close Done");
  }
  else if (command == "open" || (toggle && closed)) {
    open();
    Serial.println("Open Done");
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
