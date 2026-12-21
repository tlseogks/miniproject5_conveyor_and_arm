"""로봇팔 제어 GUI. 버튼을 누르면 아두이노와 시뮬레이션이 해당 행동을 수행한다.

실행: python arm_client.py [--port COM3]
"""
import argparse
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
from serial.tools import list_ports

BAUD_RATE = 9600
READY_TIMEOUT = 5  # 포트를 열면 Uno가 재시작하므로 READY를 기다린다(초)
COMMAND_TIMEOUT = 20

# 우노 정품과 호환 보드에 쓰이는 USB 칩 제조사 번호
ARDUINO_VIDS = {0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4}

# 명령: (버튼 이름, 아두이노가 끝나고 보내는 메시지)
COMMANDS = {
    "strike": ("쳐내기", "strike done"),
    "close": ("막기", "close done"),
    "default": ("기본자세", "default done"),
}
MODES = {
    "both": "둘 다",
    "arduino": "아두이노만",
    "sim": "시뮬레이션만",
}


class Arduino:
    def __init__(self, port=None):
        self.port = port
        self.serial = None

    def is_connected(self):
        return self.serial is not None

    def connect(self):
        """아두이노를 찾아 연결한다. 성공하면 True."""
        self.disconnect()
        if self.port:
            ports = [self.port]
        else:
            ports = [p.device for p in list_ports.comports() if p.vid in ARDUINO_VIDS]
        for port in ports:
            try:
                self.serial = serial.Serial(port, BAUD_RATE, timeout=0.2, write_timeout=2)
                self._wait_for("ready", READY_TIMEOUT)
                return True
            except (serial.SerialException, TimeoutError):
                self.disconnect()
        return False

    def disconnect(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def _wait_for(self, expected, timeout):
        deadline = time.monotonic() + timeout
        received = b""
        while time.monotonic() < deadline:
            received += self.serial.readline()
            if not received.endswith(b"\n"):
                continue  # 아직 한 줄이 다 오지 않았다
            line = received.decode("ascii", errors="ignore").strip().lower()
            received = b""
            if line == expected:
                return
            if line == "unknown command":
                raise RuntimeError("아두이노가 모르는 명령입니다")
        raise TimeoutError("아두이노가 응답하지 않습니다")

    def run(self, command):
        """명령을 보내고 완료 메시지가 올 때까지 기다린다."""
        try:
            self.serial.reset_input_buffer()
            self.serial.write(f"{command}\n".encode("ascii"))
            self._wait_for(COMMANDS[command][1], COMMAND_TIMEOUT)
        except (serial.SerialException, TimeoutError):
            self.disconnect()
            raise


class ArmController:
    """선택한 모드에 따라 아두이노와 시뮬레이션에 명령을 나눠 준다."""

    def __init__(self, port=None):
        self.arduino = Arduino(port)
        self.sim = None

    def targets(self, mode):
        """실제로 실행할 대상. 아두이노가 연결되지 않았으면 시뮬레이션만 실행한다."""
        if mode == "sim" or not self.arduino.is_connected():
            return ["sim"]
        return ["arduino"] if mode == "arduino" else ["arduino", "sim"]

    def prepare_sim(self):
        if self.sim is None:
            from arm_sim import ArmSim  # 아두이노만 쓸 때는 mujoco가 없어도 된다

            self.sim = ArmSim()
        self.sim.start()

    def execute(self, command, mode):
        """대상들을 동시에 실행하고 {대상: 오류 또는 None}을 돌려준다."""
        targets = self.targets(mode)
        results = {}
        if "sim" in targets:
            try:
                self.prepare_sim()  # 창이 뜬 다음에 함께 출발하도록 먼저 연다
            except Exception as error:
                results["sim"] = error

        def run(target):
            try:
                getattr(self, target).run(command)
                results[target] = None
            except Exception as error:
                results[target] = error

        threads = [
            threading.Thread(target=run, args=(t,), daemon=True) for t in targets if t not in results
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        return results

    def close(self):
        self.arduino.disconnect()
        if self.sim is not None:
            self.sim.close()


class App:
    TARGET_NAMES = {"arduino": "아두이노", "sim": "시뮬레이션"}

    def __init__(self, root, controller):
        self.root = root
        self.controller = controller
        self.results = queue.Queue()  # 작업 스레드의 결과를 화면 스레드로 넘긴다
        self.mode = tk.StringVar(value="both")
        self.connection = tk.StringVar()
        self.status = tk.StringVar()

        root.title("로봇팔 제어")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.quit)
        frame = ttk.Frame(root, padding=16)
        frame.grid()

        ttk.Label(frame, textvariable=self.connection, width=32).grid(row=0, column=0, columnspan=2, sticky="w")
        self.connect_button = ttk.Button(frame, text="다시 연결", command=self.connect)
        self.connect_button.grid(row=0, column=2, sticky="e")

        mode_frame = ttk.LabelFrame(frame, text="실행 대상", padding=8)
        mode_frame.grid(row=1, column=0, columnspan=3, sticky="ew", pady=12)
        self.controls = [self.connect_button]
        for column, (value, label) in enumerate(MODES.items()):
            radio = ttk.Radiobutton(mode_frame, text=label, value=value, variable=self.mode)
            radio.grid(row=0, column=column, padx=8)
            self.controls.append(radio)

        for column, (command, (label, _)) in enumerate(COMMANDS.items()):
            button = ttk.Button(frame, text=label, command=lambda c=command: self.run(c))
            button.grid(row=2, column=column, padx=4, ipady=10, sticky="ew")
            self.controls.append(button)

        ttk.Label(frame, textvariable=self.status, wraplength=360).grid(
            row=3, column=0, columnspan=3, sticky="w", pady=(12, 0)
        )
        self.connect()
        self.poll()

    def start_work(self, work, on_done):
        """오래 걸리는 일을 다른 스레드에서 실행한다. 그동안 버튼을 막는다."""
        for widget in self.controls:
            widget.state(["disabled"])
        threading.Thread(target=lambda: self.results.put((on_done, work())), daemon=True).start()

    def poll(self):
        while not self.results.empty():
            on_done, result = self.results.get()
            for widget in self.controls:
                widget.state(["!disabled"])
            on_done(result)
            self.show_connection()
        self.root.after(50, self.poll)

    def show_connection(self):
        arduino = self.controller.arduino
        if arduino.is_connected():
            self.connection.set(f"아두이노: 연결됨 ({arduino.serial.port})")
        else:
            self.connection.set("아두이노: 연결 안 됨 (시뮬레이션만 실행)")

    def connect(self):
        self.connection.set("아두이노: 연결 중...")
        self.status.set("")
        self.start_work(self.controller.arduino.connect, lambda _: self.status.set("준비됨"))

    def run(self, command):
        mode = self.mode.get()
        label = COMMANDS[command][0]
        names = ", ".join(self.TARGET_NAMES[t] for t in self.controller.targets(mode))
        self.status.set(f"{label} 실행 중: {names}")

        def on_done(results):
            self.status.set(f"{label} - " + ", ".join(
                f"{self.TARGET_NAMES[t]}: {'완료' if error is None else f'실패 ({error})'}"
                for t, error in results.items()
            ))

        self.start_work(lambda: self.controller.execute(command, mode), on_done)

    def quit(self):
        self.controller.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="로봇팔 제어 GUI")
    parser.add_argument("--port", help="아두이노 포트(예: COM3). 생략하면 자동으로 찾는다")
    args = parser.parse_args()
    root = tk.Tk()
    App(root, ArmController(args.port))
    root.mainloop()


if __name__ == "__main__":
    main()
