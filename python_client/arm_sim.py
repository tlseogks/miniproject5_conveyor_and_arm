"""로봇팔 MuJoCo 시뮬레이션. 아두이노(main.cpp)와 같은 순서와 속도로 움직인다.

로봇팔 크기와 컨베이어 옆면은 실측값이다. 팔의 폭과 두께, 컨베이어의 폭과 위치, 받침대 높이는
실측값이 아니므로 아래 MODEL_XML에서 맞춰야 한다.
"""
import math
import threading
import time

import mujoco
import mujoco.viewer

HOME_ANGLES = [90, 90]  # 서보 1, 2(D5, D6)의 기본자세
STEP_DELAY = 1 / 240  # 1도 움직이는 시간(초). main.cpp의 MAX_SPEED_DPS
SETTLE = 0.3  # 각 단계가 끝난 뒤 기다리는 시간(초). main.cpp의 SETTLE_MS

SERVO_1, SERVO_2 = 0, 1
SERVO_COUNT = len(HOME_ANGLES)

# (서보 번호, 목표 각도) 순서. main.cpp의 동작을 바꾸면 여기도 바꿔야 한다.
SEQUENCES = {
    "0": [(SERVO_1, 120), (SERVO_2, 170), (SERVO_1, 10), (SERVO_2, 90), (SERVO_1, 90)],
    "1": [(SERVO_1, 60), (SERVO_2, 170), (SERVO_1, 170), (SERVO_2, 90), (SERVO_1, 90)],
    "H": [(SERVO_1, 90), (SERVO_2, 90)],
}

# 서보 1: 밑판 회전(90도 = 컨베이어 쪽), 서보 2: 어깨(90도 = 수직, 0도 = 수평)
# 서보 3, 4는 항상 90도로 고정이므로 팔을 한 덩어리로 만들고 관절을 두지 않는다
# 밑판 폭 8cm, 높이 5cm / 브래킷 높이 4cm / 밑판 윗면에서 서보 2 축까지 3cm / 팔 길이 17cm
# 컨베이어 옆면: 입구(-x) 높이 2.5cm, 출구(+x) 높이 5.5cm, 바닥과 윗면 길이 45cm. 1cm 받침대 위에 있다
MODEL_XML = """
<mujoco model="conveyor_arm">
  <compiler angle="degree"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <default>
    <geom contype="0" conaffinity="0" density="300"/>
    <joint type="hinge" axis="0 -1 0" range="0 180" damping="0.01"/>
    <position kp="20" dampratio="1"/>
  </default>
  <asset>
    <mesh name="conveyor" vertex="-0.225 -0.078 0  0.225 -0.078 0  0.224 -0.078 0.051  -0.225 -0.078 0.021
                                  -0.225  0.078 0  0.225  0.078 0  0.224  0.078 0.051  -0.225  0.078 0.021"/>
  </asset>
  <worldbody>
    <light pos="0 -0.5 1.5" dir="0 0.3 -1"/>
    <geom type="plane" size="1 1 0.1" rgba="0.85 0.87 0.9 1"/>
    <geom name="stand" type="box" pos="0 0.13 0.005" size="0.215 0.07 0.005" rgba="0.6 0.62 0.66 1"/>
    <geom name="conveyor" type="mesh" mesh="conveyor" pos="0 0.13 0.01" rgba="0.3 0.42 0.55 1"/>
    <geom name="belt" type="box" pos="-0.0004 0.13 0.048" euler="0 -3.821 0" size="0.225 0.08 0.002" rgba="0.2 0.2 0.22 1"/>
    <geom name="base" type="cylinder" pos="0 0 0.025" size="0.04 0.025" rgba="0.3 0.35 0.4 1"/>
    <body name="turntable" pos="0 0 0.05" gravcomp="1">
      <joint name="servo1" axis="0 0 1"/>
      <geom type="box" pos="0 -0.009 0.02" size="0.013 0.002 0.02" rgba="0.95 0.55 0.15 1"/>
      <geom type="box" pos="0 0.009 0.02" size="0.013 0.002 0.02" rgba="0.95 0.55 0.15 1"/>
      <body name="arm" pos="0 0 0.03" gravcomp="1">
        <joint name="servo2"/>
        <geom name="arm" type="box" pos="0.085 0 0" size="0.085 0.006 0.02" rgba="0.2 0.5 0.85 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position joint="servo1"/>
    <position joint="servo2"/>
  </actuator>
</mujoco>
"""


class ArmSim:
    def __init__(self, show_viewer=True):
        self.show_viewer = show_viewer
        self.angles = list(HOME_ANGLES)
        self.model = mujoco.MjModel.from_xml_string(MODEL_XML)
        self.data = mujoco.MjData(self.model)
        self._thread = None
        self._stop = threading.Event()

    def is_running(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        """시뮬레이션 창을 연다. 이미 열려 있으면 그대로 둔다."""
        if self.is_running():
            return
        mujoco.mj_resetData(self.model, self.data)
        for i, angle in enumerate(self.angles):
            self.data.qpos[i] = self.data.ctrl[i] = math.radians(angle)
        mujoco.mj_forward(self.model, self.data)
        viewer = None
        if self.show_viewer:
            viewer = mujoco.viewer.launch_passive(
                self.model, self.data, show_left_ui=False, show_right_ui=False
            )
            viewer.cam.lookat[:] = [0, 0.1, 0.1]
            viewer.cam.distance = 0.9
            viewer.cam.azimuth = 60
            viewer.cam.elevation = -25
        self._stop.clear()
        self._thread = threading.Thread(target=self._physics_loop, args=(viewer,), daemon=True)
        self._thread.start()

    def _physics_loop(self, viewer):
        """실제 시간에 맞춰 물리 계산을 진행한다."""
        start = time.perf_counter()
        while not self._stop.is_set() and (viewer is None or viewer.is_running()):
            elapsed = time.perf_counter() - start
            if elapsed - self.data.time > 0.2:  # 창이 멈췄다 풀렸을 때 한꺼번에 따라잡지 않는다
                start += elapsed - self.data.time
                elapsed = self.data.time
            while self.data.time < elapsed:
                mujoco.mj_step(self.model, self.data)
            if viewer is not None:
                viewer.sync()
            time.sleep(0.005)
        if viewer is not None:
            viewer.close()

    def run(self, command):
        """명령을 끝까지 실행한다. 끝날 때까지 기다린다."""
        self.start()
        next_time = time.perf_counter()
        for index, target in SEQUENCES[command]:
            step = 1 if target > self.angles[index] else -1
            while self.angles[index] != target:
                if not self.is_running():
                    raise RuntimeError("시뮬레이션 창이 닫혔습니다")
                self.angles[index] += step
                self.data.ctrl[index] = math.radians(self.angles[index])
                next_time += STEP_DELAY
                time.sleep(max(0, next_time - time.perf_counter()))
            next_time += SETTLE
            time.sleep(max(0, next_time - time.perf_counter()))

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
