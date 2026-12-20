#!/usr/bin/env python3
"""RayNeo 实时姿态显示：Pitch/Roll 仅用加速度计，Yaw 仅用磁力计。"""

import math
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import rayneo_calib_tools as calib
from rayneo_turn_calibrate import Reader


def wrapped_degrees(value):
    while value > 180.0:
        value -= 360.0
    while value < -180.0:
        value += 360.0
    return value


class AttitudePanel(ttk.Frame):
    """单轴数值和红色十字指示器。"""

    def __init__(self, parent, title, source, mode):
        super().__init__(parent, padding=8)
        self.mode = mode
        self.title_label = ttk.Label(self, text=title, font=("Microsoft YaHei UI", 12, "bold"))
        self.title_label.pack()
        self.value_label = ttk.Label(self, text="--", font=("Consolas", 22, "bold"))
        self.value_label.pack(pady=(2, 0))
        ttk.Label(self, text=source, foreground="#555555").pack(pady=(0, 5))

        self.canvas = tk.Canvas(self, width=230, height=190, background="white",
                                highlightthickness=1, highlightbackground="#cccccc")
        self.canvas.pack()
        self.cx = 115
        self.cy = 95
        self.radius = 72
        arrow_shape = (16, 20, 7)
        self.canvas.create_line(self.cx - self.radius, self.cy,
                                self.cx + self.radius, self.cy,
                                fill="#ed1c24", width=11, arrow=tk.BOTH,
                                arrowshape=arrow_shape)
        self.canvas.create_line(self.cx, self.cy - self.radius,
                                self.cx, self.cy + self.radius,
                                fill="#ed1c24", width=11, arrow=tk.BOTH,
                                arrowshape=arrow_shape)
        self.dot = self.canvas.create_oval(self.cx - 8, self.cy - 8,
                                           self.cx + 8, self.cy + 8,
                                           fill="black", outline="black")

    def set_angle(self, angle):
        if angle is None:
            self.value_label.config(text="无效")
            x, y = self.cx, self.cy
        else:
            self.value_label.config(text="{:+.1f}°".format(angle))
            if self.mode == "yaw":
                fraction = max(-1.0, min(1.0, angle / 180.0))
                x, y = self.cx + self.radius * fraction, self.cy
            elif self.mode == "pitch":
                fraction = max(-1.0, min(1.0, angle / 90.0))
                x, y = self.cx, self.cy - self.radius * fraction
            else:
                radians = math.radians(angle - 90.0)
                x = self.cx + self.radius * 0.82 * math.cos(radians)
                y = self.cy + self.radius * 0.82 * math.sin(radians)
        self.canvas.coords(self.dot, x - 8, y - 8, x + 8, y + 8)


class AttitudeApp:
    def __init__(self, root, config_path):
        self.root = root
        self.config_path = config_path
        self.root.title("RayNeo 实时姿态")
        self.root.geometry("790x370")
        self.root.resizable(False, False)

        self.closed = False
        self.running = threading.Event()
        self.worker = None
        self.reader = None
        self.lock = threading.Lock()
        self.latest_sample = None
        self.sample_count = 0
        self.connection_text = "未连接"
        self.error_text = ""
        self.rate_hz = 0.0
        self.rate_count = 0
        self.rate_started = time.perf_counter()
        self.poll_job = None

        top = ttk.Frame(root, padding=(10, 8))
        top.pack(fill=tk.X)
        self.start_button = ttk.Button(top, text="开始", command=self.start)
        self.start_button.pack(side=tk.LEFT)
        self.stop_button = ttk.Button(top, text="停止", command=self.stop, state=tk.DISABLED)
        self.stop_button.pack(side=tk.LEFT, padx=(6, 14))
        self.status_label = ttk.Label(top, text="未连接", font=("Microsoft YaHei UI", 10))
        self.status_label.pack(side=tk.LEFT)

        panels = ttk.Frame(root, padding=(6, 0))
        panels.pack(fill=tk.BOTH, expand=True)
        self.yaw_panel = AttitudePanel(panels, "Yaw", "完整椭球校正 · 重力倾斜补偿", "yaw")
        self.pitch_panel = AttitudePanel(panels, "Pitch", "仅加速度计", "pitch")
        self.roll_panel = AttitudePanel(panels, "Roll", "仅加速度计", "roll")
        self.yaw_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.pitch_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.roll_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.calibration_label = ttk.Label(root, text="", foreground="#555555", padding=(10, 3))
        self.calibration_label.pack(fill=tk.X)
        self.load_calibration()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll_job = self.root.after(40, self.poll)

    def load_calibration(self):
        import json
        data = json.loads(self.config_path.read_text(encoding="utf-8"))
        ellipsoid_path = Path(data.get(
            "constrained_fit_file",
            self.config_path.with_name("rayneo_constrained_calibration.json"),
        ))
        if not ellipsoid_path.is_absolute():
            ellipsoid_path = self.config_path.parent / ellipsoid_path
        ellipsoid = json.loads(ellipsoid_path.read_text(encoding="utf-8"))
        if not ellipsoid.get("accepted", False):
            raise ValueError("完整椭球标定未通过交叉验证，请重新运行 rayneo_constrained_fit.py")
        if "reference" not in ellipsoid:
            raise ValueError("完整椭球配置缺少同模型参考航向，请重新运行 rayneo_constrained_fit.py")

        self.center_imu = tuple(ellipsoid["center_imu"])
        self.matrix = tuple(tuple(row) for row in ellipsoid["matrix"])
        self.input_scale = float(ellipsoid["input_scale"])
        self.gravity_ref = tuple(ellipsoid["reference"]["gravity"])
        self.heading_ref = float(ellipsoid["reference"]["heading_deg"])
        calib.YAW_SIGN = float(data.get("yaw_sign", 1.0))
        created = ellipsoid.get("created", "未知时间")
        center_text = ", ".join("{:.2f}".format(v) for v in self.center_imu)
        self.calibration_label.config(
            text="完整椭球标定：{}  |  中心 ({}) µT  |  Yaw 不使用陀螺仪".format(
                created, center_text))

    def start(self):
        if self.worker is not None and self.worker.is_alive():
            return
        self.running.set()
        self.error_text = ""
        self.rate_count = 0
        self.rate_started = time.perf_counter()
        self.worker = threading.Thread(target=self.read_loop, daemon=True)
        self.worker.start()
        self.start_button.config(state=tk.DISABLED)
        self.stop_button.config(state=tk.NORMAL)
        self.status_label.config(text="正在连接…")

    def stop(self):
        self.running.clear()
        self.stop_button.config(state=tk.DISABLED)
        self.status_label.config(text="正在停止…")

    def read_loop(self):
        root = Path(__file__).resolve().parent
        dll_path = root / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll"
        reader = Reader(dll_path)
        try:
            reader.open()
            with self.lock:
                self.connection_text = "已连接"
            while self.running.is_set():
                for _, sample in reader.read_available():
                    with self.lock:
                        self.latest_sample = sample
                        self.sample_count += 1
        except Exception as exc:
            with self.lock:
                self.error_text = str(exc)
        finally:
            reader.close()
            with self.lock:
                self.connection_text = "未连接"

    def poll(self):
        if self.closed:
            return
        with self.lock:
            sample = self.latest_sample
            count = self.sample_count
            connected = self.connection_text
            error = self.error_text

        now = time.perf_counter()
        if now - self.rate_started >= 0.5:
            self.rate_hz = (count - self.rate_count) / (now - self.rate_started)
            self.rate_count = count
            self.rate_started = now

        if error:
            self.status_label.config(text="错误：" + error)
            self.start_button.config(state=tk.NORMAL)
            self.stop_button.config(state=tk.DISABLED)
        elif self.worker is not None and self.worker.is_alive():
            self.status_label.config(text="{} · {:.0f} Hz".format(connected, self.rate_hz))
        else:
            self.status_label.config(text="未连接")
            self.start_button.config(state=tk.NORMAL)
            self.stop_button.config(state=tk.DISABLED)

        if sample is not None:
            roll, pitch = calib.tilt_angles(sample.acceleration, self.gravity_ref)
            field = calib.mag_to_imu(sample.magnet)
            normalized = tuple(
                (field[i] - self.center_imu[i]) / self.input_scale for i in range(3)
            )
            corrected = tuple(
                sum(self.matrix[row][column] * normalized[column] for column in range(3))
                for row in range(3)
            )
            internal_yaw = calib.yaw_from_imu(sample.acceleration, corrected,
                                              self.gravity_ref, self.heading_ref)
            yaw = None if internal_yaw is None else -internal_yaw
            self.pitch_panel.set_angle(math.degrees(pitch))
            self.roll_panel.set_angle(-math.degrees(roll))
            self.yaw_panel.set_angle(None if yaw is None else wrapped_degrees(yaw))

        self.poll_job = self.root.after(40, self.poll)

    def on_close(self):
        self.closed = True
        self.running.clear()
        if self.poll_job is not None:
            try:
                self.root.after_cancel(self.poll_job)
            except Exception:
                pass
        if self.worker is not None and self.worker.is_alive():
            self.worker.join(timeout=0.5)
        self.root.destroy()


def main():
    root_dir = Path(__file__).resolve().parent
    config_path = root_dir / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "rayneo_mag_calibration.json"
    if not config_path.exists():
        raise SystemExit("找不到标定配置：{}，请先运行 rayneo_turn_calibrate.py".format(config_path))
    root = tk.Tk()
    AttitudeApp(root, config_path)
    root.mainloop()


if __name__ == "__main__":
    main()
