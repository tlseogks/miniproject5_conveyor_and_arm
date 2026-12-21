"""로봇팔 MuJoCo 시뮬레이션. 아두이노(main.cpp)와 같은 순서와 속도로 움직인다.

링크 길이와 컨베이어 위치는 실측값이 아니므로 아래 MODEL_XML에서 맞춰야 한다.
"""
import math
import threading
import time

import mujoco
import mujoco.viewer

HOME_ANGLE = 90
STEP_DELAY = 0.015  # 1도 움직일 때마다 기다리는 시간(초)

SERVO_1, SERVO_2 = 0, 1
HOME = [(i, HOME_ANGLE) for i in range(4)]

# (서보 번호, 목표 각도) 순서. main.cpp의 동작을 바꾸면 여기도 바꿔야 한다.
SEQUENCES = {
    "strike": [(SERVO_1, 0), (SERVO_2, 0), (SERVO_1, 180)] + HOME,
    "close": HOME + [(SERVO_1, 90), (SERVO_2, 0)],
    "default": HOME,
}

# 서보 1: 밑판 회전(90도 = 컨베이어 쪽), 서보 2: 어깨(90도 = 수직, 0도 = 수평)
# 서보 3, 4: 팔꿈치와 손목(90도 = 일직선)
MODEL_XML = """
<mujoco model="conveyor_arm">
  <compiler angle="degree"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <default>
    <geom contype="0" conaffinity="0" density="300"/>
    <joint type="hinge" axis="0 -1 0" range="0 180" damping="0.01"/>
    <position kp="20" dampratio="1"/>
  </default>
  <worldbody>
    <light pos="0 -0.5 1.5" dir="0 0.3 -1"/>
    <geom type="plane" size="1 1 0.1" rgba="0.85 0.87 0.9 1"/>
    <geom name="conveyor" type="box" pos="0 0.2 0.025" size="0.5 0.08 0.025" rgba="0.2 0.2 0.22 1"/>
    <geom name="base" type="cylinder" pos="0 0 0.035" size="0.045 0.035" rgba="0.3 0.35 0.4 1"/>
    <body name="turntable" pos="0 0 0.08" gravcomp="1">
      <joint name="servo1" axis="0 0 1"/>
      <geom type="box" size="0.03 0.025 0.015" rgba="0.95 0.55 0.15 1"/>
      <body name="upper_arm" pos="0 0 0.02" gravcomp="1">
        <joint name="servo2"/>
        <geom type="capsule" fromto="0 0 0 0.11 0 0" size="0.012" rgba="0.2 0.5 0.85 1"/>
        <body name="forearm" pos="0.11 0 0" gravcomp="1">
          <joint name="servo3" ref="90"/>
          <geom type="capsule" fromto="0 0 0 0.1 0 0" size="0.01" rgba="0.3 0.65 0.9 1"/>
          <body name="hand" pos="0.1 0 0" gravcomp="1">
            <joint name="servo4" ref="90"/>
            <geom type="box" pos="0.03 0 0" size="0.03 0.008 0.02" rgba="0.9 0.3 0.25 1"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position joint="servo1"/>
    <position joint="servo2"/>
    <position joint="servo3"/>
    <position joint="servo4"/>
  </actuator>
</mujoco>
"""


class ArmSim:
    def __init__(self, show_viewer=True):
        self.show_viewer = show_viewer
        self.angles = [HOME_ANGLE] * 4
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

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
