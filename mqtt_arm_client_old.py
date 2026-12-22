"""MQTT로 발행된 물체 id를 구독해서, 담당 로봇팔에 동작 명령을 보낸다.

  /detect/0, /detect/1 -> 다른 팀원 팔 (arm_tracker.ino)
  /detect/2, /detect/3 -> 내 팔 (arm_control/src/main.cpp)

실행: python mqtt_arm_client.py                                    포트 자동 탐색
      python mqtt_arm_client.py --my-port COM3 --other-port COM4   포트 직접 지정
      python mqtt_arm_client.py --my-port COM3                     내 팔만 사용
"""
import argparse
import queue
import threading
import time

import paho.mqtt.client as mqtt
import serial
from serial.tools import list_ports

MQTT_HOST = "192.168.0.154"  # server_jetson/conveyor.py와 같은 브로커
MQTT_PORT = 1883
MQTT_TOPIC = "/detect/{id}"

BAUD_RATE = 9600
READY_TIMEOUT = 5  # 포트를 열면 Uno가 재시작하므로 READY를 기다린다(초)
REPLY_TIMEOUT = 2
DONE_TIMEOUT = 10  # 두 팔 모두 동작 한 번에 3초쯤 걸린다
RECONNECT_DELAY = 3
MAX_WAIT = 5  # 팔이 바빠서 이보다 오래 기다린 명령은 버린다(물체가 이미 지나갔다)

# 우노 정품과 호환 보드에 쓰이는 USB 칩 제조사 번호
ARDUINO_VIDS = {0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4}

# 물체 id: (보낼 명령, 끝나면 오는 메시지). 메시지는 소문자로 바꿔서 비교한다.
MY_ACTIONS = {
    2: ("strike", "strike done"),  # 쳐내기
    3: ("close", "close done"),    # 막기. 다음 명령이 올 때까지 막은 자세를 유지한다
}
OTHER_ACTIONS = {
    0: ("0", "done a"),
    1: ("1", "done b"),
}

# "P"를 보냈을 때의 응답으로 어느 팔인지 구분한다. 내 펌웨어에는 P 명령이 없다.
MY_REPLY = "unknown command"
OTHER_REPLY = "pong"
ERROR_REPLIES = {"unknown command", "err", "busy", "stop", "home", "ready"}


def log(message):
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def wait_for(port, expected, timeout):
    """expected 중 하나가 올 때까지 기다렸다가 그 메시지를 돌려준다."""
    deadline = time.monotonic() + timeout
    received = b""
    while time.monotonic() < deadline:
        received += port.readline()
        if not received.endswith(b"\n"):
            continue  # 아직 한 줄이 다 오지 않았다
        line = received.decode("ascii", errors="ignore").strip().lower()
        received = b""
        if line in expected:
            return line
        if line in ERROR_REPLIES:
            raise RuntimeError(f"아두이노 응답: {line}")
    raise TimeoutError("아두이노가 응답하지 않습니다")


def open_port(device):
    """포트를 열고 (시리얼, 팔을 구분하는 응답)을 돌려준다."""
    port = serial.Serial(device, BAUD_RATE, timeout=0.2, write_timeout=2)
    try:
        wait_for(port, {"ready"}, READY_TIMEOUT)
        port.write(b"P\n")
        return port, wait_for(port, {MY_REPLY, OTHER_REPLY}, REPLY_TIMEOUT)
    except Exception:
        port.close()
        raise


class Arm:
    """팔 하나. 받은 명령을 자기 스레드에서 차례대로 실행한다."""

    def __init__(self, name, actions, reply, device=None):
        self.name = name
        self.actions = actions
        self.reply = reply
        self.device = device
        self.port = None
        self.jobs = queue.Queue()

    def start(self):
        threading.Thread(target=self._loop, daemon=True).start()

    def submit(self, object_id):
        self.jobs.put((object_id, time.monotonic()))

    def _connect(self):
        port, reply = open_port(self.device)
        if reply != self.reply:
            port.close()
            raise RuntimeError("다른 팔이 연결된 포트입니다. 포트 지정을 확인하세요")
        self.port = port
        log(f"{self.name}: 연결됨 ({self.device})")

    def _disconnect(self):
        if self.port is not None:
            self.port.close()
            self.port = None

    def _loop(self):
        while True:
            try:
                if self.port is None:
                    self._connect()
                object_id, received_at = self.jobs.get()
                self._run(object_id, received_at)
            except (serial.SerialException, TimeoutError, RuntimeError) as error:
                log(f"{self.name}: 오류 ({error}) -> {RECONNECT_DELAY}초 뒤 다시 연결")
                self._disconnect()
                time.sleep(RECONNECT_DELAY)

    def _run(self, object_id, received_at):
        waited = time.monotonic() - received_at
        if waited > MAX_WAIT:
            log(f"{self.name}: id {object_id} 버림 ({waited:.1f}초 지남)")
            return
        command, done = self.actions[object_id]
        log(f"{self.name}: id {object_id} -> {command} 실행")
        self.port.reset_input_buffer()
        self.port.write(f"{command}\n".encode("ascii"))
        wait_for(self.port, {done}, DONE_TIMEOUT)
        log(f"{self.name}: id {object_id} 완료")


def find_arms(arms):
    """연결된 아두이노를 하나씩 열어 보고 어느 팔인지 찾아 연결한다."""
    for info in list_ports.comports():
        if info.vid not in ARDUINO_VIDS:
            continue
        try:
            port, reply = open_port(info.device)
        except (serial.SerialException, TimeoutError, RuntimeError) as error:
            log(f"{info.device}: 건너뜀 ({error})")
            continue
        for arm in arms:
            if arm.reply == reply and arm.port is None:
                arm.device, arm.port = info.device, port
                log(f"{arm.name}: 연결됨 ({arm.device})")
                break
        else:
            port.close()


def create_mqtt_client(arms):
    arm_by_id = {object_id: arm for arm in arms for object_id in arm.actions}

    def on_connect(client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            log(f"MQTT: 연결 거부 ({reason_code})")
            return
        # 다시 연결됐을 때도 구독이 살아나도록 여기서 구독한다
        client.subscribe([(MQTT_TOPIC.format(id=i), 1) for i in arm_by_id])
        log(f"MQTT: 연결됨, 구독 id {sorted(arm_by_id)}")

    def on_disconnect(client, userdata, flags, reason_code, properties):
        log(f"MQTT: 연결 끊김 ({reason_code})")

    def on_message(client, userdata, message):
        if message.retain:
            return  # 브로커에 남아 있던 옛 메시지로 팔이 움직이면 안 된다
        try:
            object_id = int(message.payload)
            arm = arm_by_id[object_id]
        except (ValueError, KeyError):
            log(f"MQTT: 알 수 없는 메시지 {message.topic} {message.payload!r}")
            return
        log(f"MQTT: 받음 {message.topic} {object_id}")
        arm.submit(object_id)

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    return client


def main():
    parser = argparse.ArgumentParser(description="MQTT 로봇팔 클라이언트")
    parser.add_argument("--my-port", help="내 팔(id 2, 3) 포트. 예: COM3")
    parser.add_argument("--other-port", help="다른 팀원 팔(id 0, 1) 포트. 예: COM4")
    parser.add_argument("--mqtt-host", default=MQTT_HOST)
    parser.add_argument("--mqtt-port", type=int, default=MQTT_PORT)
    args = parser.parse_args()

    arms = [
        Arm("내 팔", MY_ACTIONS, MY_REPLY, args.my_port),
        Arm("다른 팔", OTHER_ACTIONS, OTHER_REPLY, args.other_port),
    ]
    if not args.my_port and not args.other_port:
        log("아두이노를 찾는 중...")
        find_arms(arms)
    # 포트를 지정하지 않았거나 찾지 못한 팔은 쓰지 않는다
    for arm in arms:
        if arm.device is None:
            log(f"{arm.name}: 사용 안 함 (id {sorted(arm.actions)} 무시)")
    arms = [arm for arm in arms if arm.device is not None]
    if not arms:
        parser.exit(1, "연결된 팔이 없습니다. --my-port, --other-port로 포트를 지정해 보세요.\n")
    for arm in arms:
        arm.start()

    client = create_mqtt_client(arms)
    log(f"MQTT: {args.mqtt_host}:{args.mqtt_port} 연결 시도")
    client.connect_async(args.mqtt_host, args.mqtt_port, keepalive=30)
    try:
        client.loop_forever(retry_first_connection=True)
    except KeyboardInterrupt:
        log("종료")
    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
