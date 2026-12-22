"""test.py : MQTT 발행 테스트
/detect/0 ~ /detect/3 토픽에 각각 클래스 id 숫자 하나를 발행한다 (컨베이어 프로그램과 같은 형식)
  /detect/0 → "0",  /detect/1 → "1",  /detect/2 → "2",  /detect/3 → "3"

실행:  python3 test.py
수신 확인:  mosquitto_sub -h 192.168.0.154 -t '/detect/#' -v
"""
import time

import paho.mqtt.client as mqtt

MQTT_HOST = "192.168.0.154"
MQTT_PORT = 1883
IDS = range(0, 4)       # 0, 1, 2, 3
INTERVAL = 1.0          # 발행 간격(초)

try:   # paho-mqtt 2.x 는 콜백 버전을 지정해야 한다, 1.x 에는 이 인자가 없다
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
except AttributeError:
    client = mqtt.Client()

client.connect(MQTT_HOST, MQTT_PORT, keepalive=30)
client.loop_start()
print(f"브로커 {MQTT_HOST}:{MQTT_PORT} 연결됨")

for i in IDS:
    topic = f"/detect/{i}"
    info = client.publish(topic, str(i), qos=1)
    info.wait_for_publish()     # 브로커가 받았다고 응답할 때까지 기다림
    print(f"발행 {topic} {i}")
    time.sleep(INTERVAL)

client.loop_stop()
client.disconnect()
print("끝")