"""conveyor_for_jetson.py : 컨베이어 벨트 제어 + USB 카메라 + YOLO 객체 인식 웹페이지
(MOEBIUS 보드 M1, 115200bps), Jetson(Linux)/Windows 겸용

기본값 = 정방향, 속도 50 (DEFAULT_DIRECTION, DEFAULT_SPEED)
웹 서버는 표준 라이브러리만 쓴다. 카메라는 OpenCV, 객체 인식은 ultralytics + TensorRT(.engine)가 필요하다.
OpenCV / ultralytics / .engine 파일이 없어도 그 기능만 꺼지고 컨베이어 제어는 그대로 동작한다.

[Jetson 준비 (한 번만)]
  sudo apt install python3-serial
  sudo usermod -aG dialout,video $USER  # 시리얼 포트·카메라 권한, 실행 후 다시 로그인
  # OpenCV(cv2)는 JetPack에 들어 있다.  python3 -c "import cv2"  로 확인
  pip3 install ultralytics              # 객체 인식용 (Python 3.8 이상 = JetPack 5/6)
  pip3 install paho-mqtt                # MQTT 발행용

[MQTT]  물체가 새로 감지되면  /detect/<클래스 id>  토픽 발행 (브로커 192.168.0.154:1883, --mqtt-host/--mqtt-port 로 변경)
  받아 보기:  mosquitto_sub -h 192.168.0.154 -t '/detect/#' -v

[.engine 파일 만들기]  ← Jetson에서 직접 만들어야 한다 (TensorRT 버전·GPU마다 달라서 PC에서 만든 건 안 됨)
  yolo export model=yolo11n.pt format=engine half=True imgsz=640
  → 생긴 yolo11n.engine 을 이 파일과 같은 폴더에 둔다 (다른 이름/위치면 --engine 으로 지정)
  직접 학습한 모델이면  model=best.pt  로 바꿔서 export 하고  --engine best.engine

[실행]
  python3 conveyor_for_jetson.py                     웹 서버 시작 (기본 8000번)
  python3 conveyor_for_jetson.py --http 8080         웹 포트 변경
  python3 conveyor_for_jetson.py --camera /dev/video1 --engine best.engine --imgsz 640
  브라우저에서  http://<Jetson IP>:8000
  (같은 네트워크가 아니면 PC에서  ssh -L 8000:localhost:8000 사용자@jetson  후  http://localhost:8000)

  페이지: [카메라] 장치 고르고 [켜기] → 영상 표시, [객체 인식] 체크 → YOLO 결과를 영상에 그림
          [자동 정지] 체크(기본) → 운전 중 새 물체가 2프레임 연속 인식되면 벨트 정지
                      (물체가 보이는 채로 다시 출발하면, 그 물체가 빠지고 다음 물체가 올 때 멈춘다)
          [컨베이어] 포트 고르고 [연결] → 방향 / 속도 / 시간 → [출발] (출발/정지는 한 버튼)
          운전 중에는 시간 입력칸과 [해제]가 잠김, 시간 지정 운전은 남은 시간 표시
          여러 브라우저에서 열어도 같은 상태를 본다
  서버 종료(Ctrl+C) = 벨트 정지, 포트·카메라 닫기

[코드]
  from conveyor_for_jetson import Conveyor
  with Conveyor() as cv:            # 기본 포트
      cv.start()                    # 정방향 50
      time.sleep(3)
      cv.stop()
  cv.start(70) / cv.run_for(5) / cv.backward() / cv.forward() / cv.status
"""
import argparse
import glob
import json
import os
import re
import threading
import time
from collections import Counter
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import urlparse


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    """Python 3.6 (JetPack 4)에는 http.server.ThreadingHTTPServer가 없어서 직접 만든다"""
    daemon_threads = True

import serial
from serial.tools import list_ports

IS_WINDOWS = os.name == "nt"
HERE = os.path.dirname(os.path.abspath(__file__))
# Jetson(Linux)에서는 USB 시리얼이 /dev/ttyUSB0 / /dev/ttyACM0 으로 잡히는데,
# WCH 제조사 CH341 드라이버가 깔린 Jetson에서는 /dev/ttyCH341USB0 으로 잡힌다 (이 Jetson의 보드)
DEFAULT_PORT = "COM4" if IS_WINDOWS else "/dev/ttyCH341USB0"
DEFAULT_SPEED = 50
DEFAULT_DIRECTION = "f"   # 기본 방향: "f" 정방향 / "b" 역방향
DEFAULT_HTTP_PORT = 8000
BAUD = 115200

DEFAULT_CAMERA = "0" if IS_WINDOWS else "/dev/video0"
DEFAULT_ENGINE = os.path.join(HERE, "yolo11n.engine")   # Jetson에서 export한 TensorRT 엔진
DEFAULT_IMGSZ = 640       # export할 때 쓴 imgsz와 같아야 한다
DEFAULT_CONF = 0.4        # 이 확률 이상인 것만 표시
AUTO_STOP_FRAMES = 2      # 이 프레임 수만큼 연속으로 물체가 보여야 자동 정지 (한 프레임 오인식 무시)
CAM_WIDTH, CAM_HEIGHT = 640, 480
CAM_MAX_FPS = 30          # 카메라 영상 최대 fps

MQTT_HOST = "192.168.0.154"   # MQTT 브로커 주소
MQTT_PORT = 1883
MQTT_TOPIC = "/detect/{id}"   # {id} = 감지된 물체의 클래스 id (YOLO 모델의 번호)
MQTT_FRAMES = 2               # 이 프레임 수만큼 연속으로 보여야 발행 (한 프레임 오인식 무시)


class Conveyor:
    def __init__(self, port=DEFAULT_PORT, speed=DEFAULT_SPEED):
        self.speed = speed
        self.count = 0      # 엔코더 누적
        self.cps = 0        # 초당 펄스 (회전 속도)
        self.pwm = 0        # 보드의 현재 PWM (보드 기준 +F / -B)
        self._ready = threading.Event()
        self._running = True
        # DTR을 끈 채로 열어서 보드가 리셋되지 않게 한다 (돌고 있던 벨트가 멈추지 않음)
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, BAUD, 0.3
        self.ser.dtr = False
        self.ser.rts = False
        if not IS_WINDOWS:
            # Linux는 같은 포트를 여러 프로그램이 동시에 열 수 있어서 명령이 섞인다 → 독점으로 연다
            self.ser.exclusive = True
        try:
            self.ser.open()
        except serial.SerialException as e:
            msg = str(e)
            if "PermissionError" in msg or "액세스" in msg or "Errno 11" in msg or "Errno 16" in msg \
                    or "exclusively lock" in msg:
                raise RuntimeError(f"{port}를 다른 프로그램이 쓰는 중입니다. "
                                   "그 프로그램에서 포트를 해제하거나 종료하세요.") from None
            if "Errno 13" in msg:   # Linux: 권한 없음
                raise RuntimeError(f"{port} 접근 권한이 없습니다. Jetson에서 "
                                   "'sudo usermod -aG dialout $USER' 실행 후 다시 로그인하세요.") from None
            raise RuntimeError(f"{port}를 열 수 없습니다. USB 연결과 포트 번호를 확인하세요.") from None
        threading.Thread(target=self._reader, daemon=True).start()
        if not self._ready.wait(4):  # 보드가 보고를 보내기 시작해야 명령을 받을 수 있다
            self._running = False
            self.ser.close()
            raise RuntimeError(f"{port}에서 컨베이어 보드 응답이 없습니다.")

    def _reader(self):
        while self._running:
            try:
                line = self.ser.readline().decode(errors="replace").strip()
            except (serial.SerialException, TypeError, AttributeError):
                break
            parts = line.split(",")
            if len(parts) == 4 and parts[0] == "E":
                try:
                    self.count, self.cps, self.pwm = map(int, parts[1:])
                except ValueError:
                    continue
                self._ready.set()

    def _send(self, text):
        self.ser.write((text + "\n").encode())

    # 벨트 실제 방향 기준: 보드의 B 명령 = 정방향, F 명령 = 역방향
    def forward(self, speed=None):
        """정방향. speed 0~255 (생략하면 self.speed)"""
        self.speed = speed if speed is not None else self.speed
        self._send(f"B {self.speed}")

    def backward(self, speed=None):
        """역방향. speed 0~255 (생략하면 self.speed)"""
        self.speed = speed if speed is not None else self.speed
        self._send(f"F {self.speed}")

    def move(self, direction, speed=None):
        """direction "f" 정방향 / "b" 역방향"""
        (self.forward if direction == "f" else self.backward)(speed)

    def start(self, speed=None):
        """기본 방향(정방향)으로 출발. speed 생략 시 50"""
        self.move(DEFAULT_DIRECTION, speed)

    def stop(self):
        self._send("S")

    def run_for(self, sec, speed=None, reverse=None):
        """sec초 동안 돌리고 정지. reverse 생략 시 기본 방향(정방향)"""
        if reverse is None:
            self.start(speed)
        else:
            self.move("b" if reverse else "f", speed)
        time.sleep(sec)
        self.stop()

    @property
    def status(self):
        return {"encoder": self.count, "pulses_per_sec": self.cps, "pwm": self.pwm}

    def close(self, stop=True):
        if stop and self.ser.is_open:
            self.stop()
            time.sleep(0.1)
        self._running = False
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def usb_ports():
    ports = list_ports.comports()
    if IS_WINDOWS:
        return sorted(p.device for p in ports)
    # Jetson 내장 UART(/dev/ttyTHS*, /dev/ttyS*)는 빼고 USB 시리얼만
    found = {p.device for p in ports if p.vid is not None}
    # pyserial 목록에 안 나오는 WCH CH341 드라이버 포트도 넣는다
    found.update(glob.glob("/dev/ttyCH341USB*"))
    return sorted(found)


_capture_cache = {}     # 장치 경로 → 영상 장치인지 (상태 요청마다 장치를 열지 않게 기억)


def _is_capture_device(dev):
    """V4L2에 장치 기능을 물어 영상 캡처가 되는 장치인지 확인한다.
    USB 카메라는 /dev/video0(영상) + /dev/video1(메타데이터 전용) 두 개를 만드는데, 뒤의 것을 걸러낸다"""
    import fcntl
    import struct
    VIDIOC_QUERYCAP = 0x80685600        # _IOR('V', 0, struct v4l2_capability) (104바이트)
    V4L2_CAP_VIDEO_CAPTURE = 0x00000001
    V4L2_CAP_DEVICE_CAPS = 0x80000000
    try:
        fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return True                     # 권한 등으로 못 열면 일단 목록에 둔다 (켤 때 오류로 안내)
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, VIDIOC_QUERYCAP, buf)   # bytearray를 넘기면 결과가 buf에 채워진다 (반환값은 상태 숫자)
        caps, device_caps = struct.unpack_from("<II", buf, 84)
        if caps & V4L2_CAP_DEVICE_CAPS:  # 이 노드 자체의 기능 (없으면 장치 전체 기능)
            caps = device_caps
        return bool(caps & V4L2_CAP_VIDEO_CAPTURE)
    except Exception:                   # 확인 자체가 실패하면 목록에 둔다 (상태 요청이 죽지 않게)
        return True
    finally:
        os.close(fd)


def camera_devices():
    if IS_WINDOWS:
        return ["0", "1", "2"]          # Windows는 장치 번호로 연다
    devs = glob.glob("/dev/video*")
    for gone in set(_capture_cache) - set(devs):    # 뽑힌 장치는 잊는다 (다시 꽂으면 새로 확인)
        del _capture_cache[gone]
    for d in devs:
        if d not in _capture_cache:
            _capture_cache[d] = _is_capture_device(d)
    devs = [d for d in devs if _capture_cache[d]]
    return sorted(devs, key=lambda d: int(re.sub(r"\D", "", d) or 0))


class Vision:
    """USB 카메라 + YOLO(TensorRT .engine). 한 스레드가 읽고 → (인식하고) → JPEG로 만들어 둔다"""

    def __init__(self, engine=DEFAULT_ENGINE, imgsz=DEFAULT_IMGSZ, default_device=DEFAULT_CAMERA):
        self.cond = threading.Condition()   # 새 JPEG가 나오면 영상 스트림들을 깨운다
        self.engine = engine
        self.imgsz = imgsz
        self.default_device = default_device
        self.device = None
        self.cap = None
        self.on = False
        self.thread = None
        self.jpeg = None
        self.seq = 0            # JPEG 번호 (스트림이 새 그림인지 구분)
        self.fps = 0.0
        self.error = None       # 카메라가 도중에 끊긴 경우 등
        # 객체 인식
        self.detect = False
        self.conf = DEFAULT_CONF
        self.model = None
        self.model_loading = False
        self.model_error = None
        self.objects = []       # [{"name": "person", "count": 2}, ...]
        self.on_objects = None  # 매 프레임 인식 결과를 받을 함수 (컨베이어 자동 정지용)

    def _report(self, objects):
        if self.on_objects:
            try:
                self.on_objects(objects)
            except Exception as e:      # 시리얼 오류 등이 카메라 스레드를 죽이지 않게
                print(f"[자동 정지] 오류: {e}")

    # ---------- 상태 ----------
    def state(self):
        with self.cond:
            return {
                "devices": camera_devices(),
                "default_device": self.default_device,
                "device": self.device,
                "on": self.on,
                "fps": round(self.fps, 1),
                "error": self.error,
                "detect": self.detect,
                "conf": self.conf,
                "model_ready": self.model is not None,
                "model_loading": self.model_loading,
                "model_error": self.model_error,
                "engine": os.path.basename(self.engine),
                "objects": self.objects,
            }

    # ---------- 카메라 ----------
    def open(self, device):
        try:
            import cv2
        except ImportError:
            raise RuntimeError("OpenCV(cv2)가 없습니다. Jetson에서 'python3 -c \"import cv2\"'로 확인하세요.") from None
        device = str(device or self.default_device).strip()
        with self.cond:
            if self.on:
                raise RuntimeError(f"카메라 {self.device}가 이미 켜져 있습니다.")
        src = int(device) if device.isdigit() else device
        if IS_WINDOWS:
            cap = cv2.VideoCapture(src)
        else:
            cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
            # USB 대역폭을 아끼려고 MJPG로 받는다 (YUYV면 640x480에서도 프레임이 떨어지는 카메라가 많다)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, CAM_MAX_FPS)  # 카메라에도 요청 (무시하는 카메라가 있어 아래 루프에서 한 번 더 제한)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)     # 인식이 느려도 밀린 옛 프레임 대신 최신 프레임을 받게
        ok = cap.isOpened() and cap.read()[0]
        if not ok:
            cap.release()
            hint = "" if IS_WINDOWS else " 권한 문제면 'sudo usermod -aG video $USER' 후 다시 로그인하세요."
            raise RuntimeError(f"카메라 {device}를 열 수 없습니다. 다른 번호를 골라 보세요.{hint}")
        with self.cond:
            self.cap, self.device, self.on = cap, device, True
            self.error = None
            self.fps = 0.0
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def close(self):
        with self.cond:
            if not self.on:
                return
            self.on = False
            thread, cap = self.thread, self.cap
            self.cond.notify_all()
        if thread:
            thread.join(timeout=3)
        if cap:
            cap.release()
        with self.cond:
            self.cap = self.thread = None
            self.jpeg = None
            self.objects = []
            self.cond.notify_all()
        self._report([])

    def _loop(self):
        import cv2
        fails = 0
        last = time.monotonic()
        interval = 1.0 / CAM_MAX_FPS
        next_t = last           # 다음 프레임을 읽을 시각
        while self.on:
            wait = next_t - time.monotonic()
            if wait > 0:        # 너무 빠르면 기다려서 최대 CAM_MAX_FPS로 맞춘다
                time.sleep(wait)
            next_t = max(next_t + interval, time.monotonic())   # 인식이 느려 밀렸으면 지금부터 다시 센다
            ok, frame = self.cap.read()
            if not ok:
                fails += 1
                if fails > 30:          # 계속 못 읽으면 USB가 빠진 것으로 본다
                    with self.cond:
                        self.error = f"카메라 {self.device}에서 영상을 받지 못했습니다. USB 연결을 확인하세요."
                        self.on = False
                        self.cond.notify_all()
                    self.cap.release()
                    return
                time.sleep(0.03)
                continue
            fails = 0

            objects = []
            model = self.model if self.detect else None
            if model is not None:
                try:
                    r = model(frame, conf=self.conf, imgsz=self.imgsz, verbose=False)[0]
                    frame = r.plot()    # 상자와 이름을 그린 그림
                    ids = [int(c) for c in r.boxes.cls.tolist()]
                    objects = [{"id": i, "name": r.names[i], "count": k} for i, k in Counter(ids).most_common()]
                except Exception as e:  # 엔진이 깨졌거나 imgsz가 안 맞는 경우 등 → 인식만 끄고 영상은 계속
                    with self.cond:
                        self.model_error = f"인식 중 오류: {e}"
                        self.detect = False
            self._report(objects)       # 인식이 꺼져 있으면 빈 목록

            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            now = time.monotonic()
            dt, last = now - last, now
            with self.cond:
                if dt > 0:
                    self.fps = 1 / dt if self.fps == 0 else self.fps * 0.9 + (1 / dt) * 0.1
                self.objects = objects
                if ok:
                    self.jpeg = buf.tobytes()
                    self.seq += 1
                self.cond.notify_all()

    def wait_frame(self, last_seq, timeout=1.0):
        """last_seq 다음 JPEG가 나올 때까지 기다린다. (jpeg 또는 None, seq)"""
        with self.cond:
            self.cond.wait_for(lambda: self.seq != last_seq or not self.on, timeout)
            if self.seq != last_seq and self.jpeg is not None:
                return self.jpeg, self.seq
            return None, last_seq

    # ---------- 객체 인식 ----------
    def set_detect(self, data):
        with self.cond:
            if "conf" in data:
                conf = float(data["conf"])
                if not 0.05 <= conf <= 0.95:
                    raise RuntimeError("신뢰도는 0.05~0.95")
                self.conf = conf
            if "on" in data:
                self.detect = bool(data["on"])
                if not self.detect:
                    self.objects = []
            need_load = self.detect and self.model is None and not self.model_loading
            if need_load:
                self.model_loading = True
                self.model_error = None
        if need_load:
            threading.Thread(target=self._load_model, daemon=True).start()

    def _load_model(self):
        """엔진을 불러오는 데 몇 초~수십 초 걸리므로 따로 돈다"""
        error, model = None, None
        if not os.path.isfile(self.engine):
            error = (f"엔진 파일이 없습니다: {self.engine}  "
                     "Jetson에서 'yolo export model=yolo11n.pt format=engine half=True' 로 만드세요.")
        else:
            try:
                from ultralytics import YOLO
            except ImportError:
                error = "ultralytics가 없습니다. Jetson에서 'pip3 install ultralytics' 로 설치하세요."
            else:
                try:
                    model = YOLO(self.engine, task="detect")
                    import numpy as np  # 첫 추론이 느리므로 빈 그림으로 한 번 미리 돌려 둔다
                    model(np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8),
                          imgsz=self.imgsz, verbose=False)
                except Exception as e:
                    model, error = None, f"엔진을 불러오지 못했습니다: {e}"
        with self.cond:
            self.model = model
            self.model_error = error
            self.model_loading = False
            if model is None:
                self.detect = False


class Controller:
    """웹 요청들이 함께 쓰는 컨베이어 상태. 모든 브라우저가 같은 상태를 본다"""

    def __init__(self):
        self.lock = threading.RLock()
        self.cv = None
        self.port = None
        self.running = False
        self.direction = DEFAULT_DIRECTION
        self.speed = DEFAULT_SPEED
        self.end_time = None    # 시간 지정 운전의 정지 예정 시각 (time.monotonic 기준)
        self._timer = None
        # 물체 인식 → 자동 정지
        self.auto_stop = True
        self._obj_frames = 0    # 물체가 연속으로 보인 프레임 수
        self._armed = True      # False = 지금 보이는 물체로는 이미 멈췄거나, 보이는 채로 출발함
        self.auto_event = {"id": 0, "text": ""}   # 페이지가 id가 바뀌면 알림을 띄운다

    def on_objects(self, objects):
        """카메라 스레드가 매 프레임 부른다. 새 물체가 들어오면 벨트를 멈춘다"""
        with self.lock:
            if not objects:
                self._obj_frames = 0
                self._armed = True      # 물체가 빠졌으니 다음 물체를 기다린다
                return
            self._obj_frames += 1
            if self.auto_stop and self.running and self._armed and self._obj_frames >= AUTO_STOP_FRAMES:
                self._armed = False
                self.stop()
                names = ", ".join(f"{o['name']} {o['count']}" for o in objects)
                self.auto_event = {"id": self.auto_event["id"] + 1, "text": f"물체 인식 → 자동 정지 ({names})"}
                print(f"[자동 정지] {names}")

    def set_auto_stop(self, data):
        with self.lock:
            self.auto_stop = bool(data.get("on"))

    def _cancel_timer(self):
        if self._timer:
            self._timer.cancel()
            self._timer = None
        self.end_time = None

    def state(self):
        with self.lock:
            remaining = None
            if self.running and self.end_time:
                remaining = max(0.0, self.end_time - time.monotonic())
            return {
                "ports": usb_ports(),
                "default_port": DEFAULT_PORT,
                "connected": self.cv is not None,
                "port": self.port,
                "running": self.running,
                "direction": self.direction,
                "speed": self.speed,
                "remaining": remaining,
                "status": self.cv.status if self.cv else None,
                "auto_stop": self.auto_stop,
                "auto_event": self.auto_event,
            }

    def connect(self, port):
        with self.lock:
            if self.cv:
                raise RuntimeError(f"이미 {self.port}에 연결되어 있습니다.")
        cv = Conveyor(port, self.speed)     # 최대 4초 기다리므로 잠금 밖에서
        with self.lock:
            if self.cv:                     # 그 사이 다른 브라우저가 먼저 연결함
                cv.close(stop=False)
                raise RuntimeError(f"이미 {self.port}에 연결되어 있습니다.")
            self.cv, self.port = cv, port
            self.running = cv.pwm != 0      # 이미 돌고 있던 벨트면 [정지] 상태로

    def release(self):
        with self.lock:
            if self.running:
                raise RuntimeError("운전 중에는 해제할 수 없습니다. 먼저 정지하세요.")
            self._cancel_timer()
            if self.cv:
                self.cv.close(stop=False)
            self.cv, self.port = None, None

    def _settings(self, data):
        if data.get("direction") in ("f", "b"):
            self.direction = data["direction"]
        if "speed" in data:
            speed = int(data["speed"])
            if not 0 <= speed <= 255:
                raise RuntimeError("속도는 0~255")
            self.speed = speed

    def start(self, data):
        with self.lock:
            if not self.cv:
                raise RuntimeError("먼저 포트에 연결하세요.")
            sec = data.get("sec")
            if sec in (None, ""):
                sec = None
            else:
                try:
                    sec = float(sec)
                except ValueError:
                    sec = -1
                if sec <= 0:
                    raise RuntimeError("시간은 0보다 큰 숫자이거나 비워 두세요.")
            self._settings(data)
            self._cancel_timer()
            if self._obj_frames > 0:
                self._armed = False     # 물체가 보이는 채로 출발 → 그 물체가 빠질 때까지는 안 멈춘다
            self.cv.move(self.direction, self.speed)
            self.running = True
            if sec:
                self.end_time = time.monotonic() + sec
                timer = threading.Timer(sec, self._timed_stop)
                timer.daemon = True
                self._timer = timer
                timer.start()

    def _timed_stop(self):
        with self.lock:
            if self._timer is threading.current_thread():   # 그 사이 다시 출발했으면 무시
                self._timer = None
                self.stop()

    def stop(self):
        with self.lock:
            self._cancel_timer()
            if self.cv:
                self.cv.stop()
            self.running = False

    def change(self, data):
        """방향/속도 저장. 운전 중이면 바로 반영 (시간 예약은 유지)"""
        with self.lock:
            self._settings(data)
            if self.cv and self.running:
                self.cv.move(self.direction, self.speed)

    def shutdown(self):
        with self.lock:
            self._cancel_timer()
            if self.cv:
                self.cv.close()     # 정지하고 포트 닫기
                self.cv = None


PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>컨베이어 제어</title>
<style>
  body { font-family: sans-serif; max-width: 1080px; margin: 24px auto; padding: 0 12px; color: #222; }
  h1 { font-size: 20px; }
  .layout { display: grid; grid-template-columns: minmax(0, 1fr) 400px; gap: 16px; align-items: start; }
  @media (max-width: 820px) { .layout { grid-template-columns: 1fr; } }
  fieldset { border: 1px solid #ccc; border-radius: 8px; margin: 0 0 12px; padding: 10px 12px; }
  legend { padding: 0 4px; color: #555; }
  .row { display: flex; align-items: center; gap: 8px; margin: 8px 0; flex-wrap: wrap; }
  .row > label:first-child { width: 64px; color: #555; }
  select, input[type=number], input[type=text] { font-size: 16px; padding: 4px 6px; }
  input[type=range] { flex: 1; }
  button { font-size: 16px; padding: 6px 14px; border-radius: 6px; border: 1px solid #888; background: #f4f4f4; cursor: pointer; }
  button:disabled { opacity: .45; cursor: default; }
  #run { display: block; width: 100%; font-size: 22px; padding: 14px; margin: 8px 0; color: #fff; border: none; background: #2a7d2e; }
  #run.stop { background: #c62828; }
  .state { flex: 1; font-weight: bold; font-size: 15px; }
  .state.off { color: #c62828; }     /* 연결 안 된 상태 */
  .screen { position: relative; aspect-ratio: 4 / 3; background: #111; border-radius: 6px; overflow: hidden;
            display: flex; align-items: center; justify-content: center; color: #888; }
  .screen img { width: 100%; height: 100%; object-fit: contain; display: none; }
  .screen.live img { display: block; }
  .screen.live #noVideo { display: none; }
  #objects { min-height: 28px; }
  #objects span { display: inline-block; margin: 2px; padding: 3px 10px; border-radius: 12px; background: #2a7d2e; color: #fff; font-size: 14px; }
  #modelMsg { font-size: 13px; color: #c62828; }
  #modelMsg.ok { color: #2a7d2e; }
  #toast { position: fixed; left: 50%; bottom: 24px; transform: translate(-50%, 20px); max-width: 90%;
           background: #c62828; color: #fff; padding: 10px 16px; border-radius: 8px; font-size: 14px;
           box-shadow: 0 4px 12px rgba(0,0,0,.25); opacity: 0; pointer-events: none;
           transition: opacity .2s, transform .2s; }
  #toast.show { opacity: 1; transform: translate(-50%, 0); }
  .hint { color: #999; font-size: 13px; }
</style>
</head>
<body>
<h1>컨베이어 제어</h1>

<div class="layout">
<section>
  <fieldset>
    <legend>카메라</legend>
    <div class="row">
      <select id="camDev"></select>
      <button id="camBtn">켜기</button>
      <div id="camState" class="state off">꺼짐</div>
    </div>
    <div class="screen" id="screen">
      <img id="video" alt="카메라 영상">
      <div id="noVideo">카메라 꺼짐</div>
    </div>
    <div class="row">
      <label><input type="checkbox" id="detect"> 객체 인식</label>
      <span class="hint">신뢰도</span>
      <input type="range" id="conf" min="0.05" max="0.95" step="0.05">
      <span id="confVal" style="width:36px"></span>
    </div>
    <div class="row">
      <label><input type="checkbox" id="autoStop"> 물체가 인식되면 컨베이어 자동 정지</label>
    </div>
    <div id="modelMsg"></div>
    <div id="mqttMsg" class="hint"></div>
    <div id="objects"></div>
  </fieldset>
</section>

<section>
  <fieldset>
    <legend>컨베이어 포트</legend>
    <div class="row">
      <select id="port"></select>
      <button id="connect">연결</button>
      <div id="state" class="state off">연결 안 됨</div>
    </div>
  </fieldset>

  <fieldset>
    <legend>설정</legend>
    <div class="row">
      <label>방향</label>
      <label><input type="radio" name="dir" value="f"> 정방향</label>
      <label><input type="radio" name="dir" value="b"> 역방향</label>
    </div>
    <div class="row">
      <label>속도</label>
      <input type="range" id="speedRange" min="0" max="255">
      <input type="number" id="speed" min="0" max="255" style="width:64px">
    </div>
    <div class="row">
      <label>시간(초)</label>
      <input type="text" id="sec" inputmode="decimal" style="width:80px">
      <span class="hint">비우면 계속</span>
    </div>
  </fieldset>

  <button id="run">출발</button>
</section>
</div>
<div id="toast"></div>

<script>
const $ = id => document.getElementById(id);
let st = null;              // 서버 상태
let seen = {};              // 마지막으로 반영한 서버 설정값 (남이 바꿨을 때만 화면에 반영)
let lastEdit = 0;           // 마지막으로 내가 컨베이어 설정을 바꾼 시각
let camEdit = 0;            // 마지막으로 내가 인식 설정을 바꾼 시각
let connecting = false;     // [연결] 누르고 응답 기다리는 중 (최대 4초)
let camOpening = false;     // [켜기] 누르고 응답 기다리는 중
let streaming = false;      // <img>가 영상 스트림을 받는 중
let toastTimer = null;

function toast(msg) {        // 오류 메시지를 화면 아래에 4초간 띄운다
  const t = $("toast");
  t.textContent = msg;
  t.classList.add("show");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.remove("show"), 4000);
}

async function api(path, body) {
  try {
    const r = await fetch(path, {method: body === undefined ? "GET" : "POST",
      headers: {"Content-Type": "application/json"}, body: body === undefined ? undefined : JSON.stringify(body)});
    const j = await r.json();
    if (!r.ok) throw new Error(j.error || r.statusText);
    if (j.state) render(j.state);
    return j;
  } catch (e) {
    toast(e.message);
  }
}

function dir() { return document.querySelector("input[name=dir]:checked").value; }
function speed() { return Math.max(0, Math.min(255, parseInt($("speed").value) || 0)); }
function esc(s) { return String(s).replace(/[&<>"]/g, c => ({"&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;"}[c])); }

function fillSelect(sel, list, current, fallback, empty) {
  const items = list.slice();
  if (current && !items.includes(current)) items.unshift(current);
  if (sel.dataset.list !== items.join("|")) {
    const cur = sel.value;
    sel.innerHTML = items.map(p => `<option>${esc(p)}</option>`).join("") || `<option value=''>${empty}</option>`;
    sel.dataset.list = items.join("|");
    if (items.includes(cur)) sel.value = cur;
  }
  if (current) sel.value = current;
  else if (!items.includes(sel.value)) sel.value = items.includes(fallback) ? fallback : (items[0] || "");
}

function renderCamera(c) {
  fillSelect($("camDev"), c.devices, c.on ? c.device : null, c.default_device, "(카메라 없음)");
  $("camDev").disabled = c.on || camOpening;
  $("camBtn").textContent = c.on ? "끄기" : "켜기";
  $("camBtn").disabled = camOpening;

  let text;
  if (camOpening) text = "켜는 중...";
  else if (!c.on) text = "꺼짐";
  else text = `${c.fps} fps`;
  $("camState").textContent = text;
  $("camState").classList.toggle("off", !c.on);
  if (c.error && !c.on && seen.camError !== c.error) toast(c.error);
  seen.camError = c.error;

  // 영상: 켜지면 스트림 연결, 꺼지면 끊는다
  if (c.on && !streaming) {
    streaming = true;
    $("video").src = "/video?t=" + Date.now();
  } else if (!c.on && streaming) {
    streaming = false;
    $("video").removeAttribute("src");
  }
  $("screen").classList.toggle("live", c.on);
  $("noVideo").textContent = camOpening ? "켜는 중..." : "카메라 꺼짐";

  // 인식 설정 (방금 내가 바꾼 직후엔 덮어쓰지 않는다)
  if (Date.now() - camEdit > 600) {
    $("detect").checked = c.detect;
    $("conf").value = c.conf;
  }
  $("confVal").textContent = Number($("conf").value).toFixed(2);

  const msg = $("modelMsg");
  msg.classList.remove("ok");
  if (c.model_loading) { msg.textContent = `${c.engine} 불러오는 중... (수십 초 걸릴 수 있음)`; msg.classList.add("ok"); }
  else if (c.model_error) msg.textContent = c.model_error;
  else if (c.detect && c.model_ready) { msg.textContent = `${c.engine} 인식 중`; msg.classList.add("ok"); }
  else msg.textContent = "";

  $("objects").innerHTML = c.detect && c.on
    ? (c.objects.map(o => `<span>${esc(o.name)} ${o.count}</span>`).join("") || '<span class="hint">인식된 물체 없음</span>')
    : "";
}

function render(s) {
  st = s;
  if (s.camera) renderCamera(s.camera);
  if (s.mqtt) {
    const m = s.mqtt;
    $("mqttMsg").textContent = m.error ? `MQTT: ${m.error}`
      : `MQTT ${m.host}: ${m.connected ? "연결됨" : "연결 안 됨"} · 발행 ${m.sent}건`;
  }
  if (Date.now() - camEdit > 600) $("autoStop").checked = s.auto_stop;
  // 자동 정지가 일어나면 알림 (페이지를 처음 열 때의 지난 기록은 띄우지 않는다)
  if (seen.autoId !== undefined && seen.autoId !== s.auto_event.id) toast(s.auto_event.text);
  seen.autoId = s.auto_event.id;
  fillSelect($("port"), s.ports, s.port, s.default_port, "(포트 없음)");

  // 설정: 서버 값이 바뀌었을 때만 화면에 반영 (내가 만지는 중인 값을 덮어쓰지 않게)
  // 방금 바꾼 직후엔, 바꾸기 전에 출발한 상태 요청의 옛 값이 덮어쓰지 않게 잠깐 건너뛴다
  if (Date.now() - lastEdit >= 600) {
    if (seen.direction !== s.direction) {
      document.querySelector(`input[name=dir][value=${s.direction}]`).checked = true;
      seen.direction = s.direction;
    }
    if (seen.speed !== s.speed) {
      $("speed").value = $("speedRange").value = s.speed;
      seen.speed = s.speed;
    }
  }

  // 잠금
  $("port").disabled = s.connected;
  $("connect").textContent = s.connected ? "해제" : "연결";
  $("connect").disabled = s.running || connecting;   // 운전 중엔 [해제] 불가
  $("sec").disabled = s.running;                // 운전 중엔 시간 변경 불가
  $("run").disabled = !s.connected;
  $("run").textContent = s.running ? "정지" : "출발";
  $("run").classList.toggle("stop", s.running);

  // 상태
  let text;
  if (!s.connected) text = connecting ? "연결 중..." : "연결 안 됨";
  else if (!s.running) text = "연결됨";    // 포트 이름은 왼쪽 목록에 보이므로 생략
  else if (s.remaining !== null) text = `남은 시간 ${s.remaining.toFixed(1)}초`;
  else text = `운전 중`;
  $("state").textContent = text;
  $("state").classList.toggle("off", !s.connected);
}

// ---------- 카메라 ----------
$("camBtn").onclick = () => {
  if (st && st.camera.on) return api("/api/camera/close", {});
  if (!$("camDev").value) { toast("카메라가 없습니다. USB 연결을 확인하세요."); return; }
  camOpening = true;
  if (st) renderCamera(st.camera);
  api("/api/camera/open", {device: $("camDev").value})
    .finally(() => { camOpening = false; if (st) renderCamera(st.camera); });
};
$("video").onerror = () => { streaming = false; };    // 스트림이 끊기면 다음 상태 갱신 때 다시 연결
function detectChanged() {
  camEdit = Date.now();
  $("confVal").textContent = Number($("conf").value).toFixed(2);
  api("/api/detect", {on: $("detect").checked, conf: Number($("conf").value)});
}
$("detect").onchange = detectChanged;
$("conf").oninput = () => { camEdit = Date.now(); $("confVal").textContent = Number($("conf").value).toFixed(2); };
$("conf").onchange = detectChanged;
$("autoStop").onchange = () => { camEdit = Date.now(); api("/api/autostop", {on: $("autoStop").checked}); };

// ---------- 컨베이어 ----------
$("connect").onclick = () => {
  if (st && st.connected) return api("/api/release", {});
  if (!$("port").value) { toast("연결할 포트가 없습니다. USB 연결을 확인하세요."); return; }
  connecting = true;
  $("connect").disabled = true;
  $("state").textContent = "연결 중...";
  api("/api/connect", {port: $("port").value}).finally(() => { connecting = false; $("connect").disabled = false; });
};

$("run").onclick = () => st && st.running
  ? api("/api/stop", {})
  : api("/api/start", {direction: dir(), speed: speed(), sec: $("sec").value.trim()});

function changed() {
  // 정지 중에도 서버에 저장해야 다음 상태 요청 때 옛 값으로 되돌아가지 않는다
  seen.direction = dir(); seen.speed = speed();
  lastEdit = Date.now();
  api("/api/change", {direction: dir(), speed: speed()});
}
document.querySelectorAll("input[name=dir]").forEach(r => r.onchange = changed);
$("speedRange").oninput = () => { $("speed").value = $("speedRange").value; };
$("speedRange").onchange = changed;
$("speed").onchange = () => { $("speed").value = $("speedRange").value = speed(); changed(); };

async function poll() {
  try {
    const r = await fetch("/api/state");
    render(await r.json());
  } catch (e) {
    $("state").textContent = "서버와 연결이 끊겼습니다";
    $("state").classList.add("off");
  }
  setTimeout(poll, 200);
}
poll();
</script>
</body>
</html>
"""


class MqttPublisher:
    """물체가 새로 감지되면  /detect/<클래스 id>  토픽으로 발행한다.
    메시지: 클래스 id 숫자 하나 (예: /detect/0 토픽에 "0")
    같은 물체가 계속 보이는 동안은 다시 보내지 않고, 화면에서 빠졌다가 다시 들어오면 또 보낸다.
    paho-mqtt가 없거나 브로커가 꺼져 있어도 다른 기능은 그대로 동작한다 (끊기면 알아서 다시 연결)."""

    def __init__(self, host=MQTT_HOST, port=MQTT_PORT):
        self.host, self.port = host, port
        self.client = None
        self.connected = False
        self.error = ""
        self.sent = 0
        self._frames = {}     # 클래스 id → 연속으로 보인 프레임 수
        self._lock = threading.Lock()

    def start(self):
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            self.error = "paho-mqtt가 없습니다 (pip3 install paho-mqtt) → MQTT 발행 꺼짐"
            print(f"[MQTT] {self.error}")
            return
        try:   # paho-mqtt 2.x 는 콜백 버전을 지정해야 한다, 1.x 에는 이 인자가 없다
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        except AttributeError:
            self.client = mqtt.Client()
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.reconnect_delay_set(1, 10)
        self.client.connect_async(self.host, self.port, keepalive=30)
        self.client.loop_start()   # 백그라운드 스레드에서 연결·재연결·전송
        print(f"[MQTT] 브로커 {self.host}:{self.port} 연결 시도")

    def _on_connect(self, client, userdata, flags, rc):
        self.connected = rc == 0
        self.error = "" if rc == 0 else f"브로커 연결 거부 (코드 {rc})"
        print(f"[MQTT] {'연결됨' if rc == 0 else self.error}")

    def _on_disconnect(self, client, userdata, rc):
        if self.connected:
            print("[MQTT] 연결 끊김 → 다시 연결 시도")
        self.connected = False

    def on_objects(self, objects):
        """Vision이 매 프레임 부르는 함수"""
        new = []
        with self._lock:
            seen = {o["id"]: o for o in objects if "id" in o}
            for i in list(self._frames):
                if i not in seen:
                    del self._frames[i]          # 화면에서 빠짐 → 다음에 들어오면 다시 발행
            for i, o in seen.items():
                n = self._frames.get(i, 0) + 1
                self._frames[i] = n
                if n == MQTT_FRAMES:             # 연속 MQTT_FRAMES 프레임째에 한 번만
                    new.append(o)
        for o in new:
            self.publish(o)

    def publish(self, o):
        topic = MQTT_TOPIC.format(id=o["id"])
        msg = str(o["id"])      # 메시지 = 클래스 id 숫자 하나 (예: "0")
        if not (self.client and self.connected):
            print(f"[MQTT] 브로커에 연결 안 됨 → 발행 못 함: {topic} {msg}")
            return
        self.client.publish(topic, msg, qos=1)
        self.sent += 1
        print(f"[MQTT] 발행 {topic} {msg} ({o['name']})")

    def state(self):
        return {"host": f"{self.host}:{self.port}", "connected": self.connected,
                "error": self.error, "sent": self.sent}

    def stop(self):
        if self.client:
            self.connected = False      # 일부러 끊는 것이므로 '다시 연결' 로그를 띄우지 않는다
            self.client.loop_stop()
            self.client.disconnect()


ctrl = Controller()
vision = Vision()
mqtt_pub = MqttPublisher()


def _on_objects(objects):
    ctrl.on_objects(objects)        # 인식 결과 → 컨베이어 자동 정지
    mqtt_pub.on_objects(objects)    # 인식 결과 → MQTT 발행


vision.on_objects = _on_objects


def full_state():
    s = ctrl.state()
    s["camera"] = vision.state()
    s["mqtt"] = mqtt_pub.state()
    return s


class Handler(BaseHTTPRequestHandler):
    def _json(self, code, obj):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _video(self):
        """MJPEG 스트림: JPEG를 끝없이 이어 보내면 <img>가 동영상처럼 보여 준다"""
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, no-store")
        self.end_headers()
        seq = -1
        try:
            while True:
                jpg, seq = vision.wait_frame(seq)
                if jpg is None:
                    if not vision.on:       # 카메라가 꺼지면 스트림을 끝낸다
                        break
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass                            # 브라우저가 페이지를 닫음

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/state":
            self._json(200, full_state())
        elif path == "/video":
            self._video()
        else:
            self._json(404, {"error": "없는 주소"})

    def do_POST(self):
        actions = {
            "/api/connect": lambda d: ctrl.connect(str(d.get("port", "")).strip()),
            "/api/release": lambda d: ctrl.release(),
            "/api/start": ctrl.start,
            "/api/stop": lambda d: ctrl.stop(),
            "/api/change": ctrl.change,
            "/api/camera/open": lambda d: vision.open(d.get("device")),
            "/api/camera/close": lambda d: vision.close(),
            "/api/detect": vision.set_detect,
            "/api/autostop": ctrl.set_auto_stop,
        }
        action = actions.get(urlparse(self.path).path)
        if not action:
            return self._json(404, {"error": "없는 주소"})
        try:
            length = int(self.headers.get("Content-Length") or 0)
            data = json.loads(self.rfile.read(length) or b"{}")
            action(data)
        except (RuntimeError, ValueError, TypeError) as e:
            return self._json(400, {"error": str(e), "state": full_state()})
        except (serial.SerialException, OSError) as e:
            return self._json(500, {"error": f"장치 오류: {e}", "state": full_state()})
        self._json(200, {"state": full_state()})

    def log_message(self, fmt, *args):
        if not self.path.startswith(("/api/state", "/video")):   # 0.2초마다 오는 상태 요청·영상은 로그 생략
            super().log_message(fmt, *args)


def main():
    p = argparse.ArgumentParser(description="컨베이어 벨트 제어 + 카메라 + YOLO 웹페이지")
    p.add_argument("--host", default="0.0.0.0", help="접속 허용 주소 (기본 0.0.0.0 = 같은 네트워크 어디서나)")
    p.add_argument("--http", type=int, default=DEFAULT_HTTP_PORT, help="웹 포트 (기본 8000)")
    p.add_argument("--camera", default=DEFAULT_CAMERA, help=f"기본 카메라 (기본 {DEFAULT_CAMERA})")
    p.add_argument("--engine", default=DEFAULT_ENGINE, help="YOLO TensorRT 엔진 파일 (기본 yolo11n.engine)")
    p.add_argument("--imgsz", type=int, default=DEFAULT_IMGSZ, help="엔진을 export할 때 쓴 imgsz (기본 640)")
    p.add_argument("--mqtt-host", default=MQTT_HOST, help=f"MQTT 브로커 주소 (기본 {MQTT_HOST})")
    p.add_argument("--mqtt-port", type=int, default=MQTT_PORT, help=f"MQTT 브로커 포트 (기본 {MQTT_PORT})")
    a = p.parse_args()

    vision.default_device = a.camera
    vision.engine = os.path.abspath(a.engine)
    vision.imgsz = a.imgsz
    if not os.path.isfile(vision.engine):
        print(f"[알림] 엔진 파일이 없습니다: {vision.engine}  → 카메라 영상만 나오고 객체 인식은 꺼진다")

    mqtt_pub.host, mqtt_pub.port = a.mqtt_host, a.mqtt_port
    mqtt_pub.start()

    server = ThreadingHTTPServer((a.host, a.http), Handler)
    print(f"컨베이어 웹 제어: http://192.168.0.154:{a.http}  (Ctrl+C로 종료)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        vision.close()
        ctrl.shutdown()
        mqtt_pub.stop()
        server.server_close()
        print("정지하고 종료")


if __name__ == "__main__":
    main()