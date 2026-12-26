#!/usr/bin/env python3
"""RayNeo 实时姿态显示：陀螺仪积分 + 加速度计/磁力计互补校正。"""

import math
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import rayneo_calib_tools as calib
from rayneo_paths import PROJECT_ROOT, find_hidapi
from rayneo_turn_calibrate import Reader

CALIBRATION_SECONDS = 2.0
CALIBRATION_MIN_SAMPLES = 80
KP_ACC = 0.95 # 1/时间常数(s)即为kp
KP_YAW = 1.2 # 建议0.3~2


def wrapped_degrees(value):
    while value > 180.0:
        value -= 360.0
    while value < -180.0:
        value += 360.0
    return value


def quat_normalize(q):
    length = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if length < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / length, q[1] / length, q[2] / length, q[3] / length)


def quat_conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate(q, v):
    """用四元数把体坐标向量转到世界坐标。"""
    qv = (q[1], q[2], q[3])
    t = calib.cross(qv, v)
    t = (2.0 * t[0], 2.0 * t[1], 2.0 * t[2])
    c = calib.cross(qv, t)
    return (v[0] + q[0] * t[0] + c[0],
            v[1] + q[0] * t[1] + c[1],
            v[2] + q[0] * t[2] + c[2])


def quat_from_vectors(up, heading):
    """构造把 up 转到 +Y、把 heading 水平分量转到 +Z 的四元数。"""
    up = calib.unit(up)
    projection = calib.dot(heading, up)
    planar = (heading[0] - projection * up[0],
              heading[1] - projection * up[1],
              heading[2] - projection * up[2])
    side = calib.unit(planar)
    third = calib.cross(up, side)

    # 世界系三轴在体坐标中的像：+Y 对应 up，+Z 对应 side，+X 对应 up x side
    target = ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    body = (up, side, third)
    matrix = [[sum(target[i][k] * body[k][j] for k in range(3)) for j in range(3)]
              for i in range(3)]

    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = (0.25 * s,
             (matrix[2][1] - matrix[1][2]) / s,
             (matrix[0][2] - matrix[2][0]) / s,
             (matrix[1][0] - matrix[0][1]) / s)
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        s = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        q = ((matrix[2][1] - matrix[1][2]) / s,
             0.25 * s,
             (matrix[0][1] + matrix[1][0]) / s,
             (matrix[0][2] + matrix[2][0]) / s)
    elif matrix[1][1] > matrix[2][2]:
        s = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        q = ((matrix[0][2] - matrix[2][0]) / s,
             (matrix[0][1] + matrix[1][0]) / s,
             0.25 * s,
             (matrix[1][2] + matrix[2][1]) / s)
    else:
        s = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        q = ((matrix[1][0] - matrix[0][1]) / s,
             (matrix[0][2] + matrix[2][0]) / s,
             (matrix[1][2] + matrix[2][1]) / s,
             0.25 * s)
    return quat_normalize(q)


class GyroAhrs:
    """陀螺积分为主，加速度计修正俯仰滚转，磁力计慢速修正航向。"""

    def __init__(self, gravity_ref, heading_ref, mag_ref, gyro_bias):
        self.gravity_ref = gravity_ref
        self.heading_ref = heading_ref
        self.mag_ref = mag_ref
        self.gyro_bias = gyro_bias
        self.quaternion = quat_from_vectors(gravity_ref, mag_ref)
        self.mag_world = quat_rotate(self.quaternion, calib.unit(mag_ref))

    def _apply_rate(self, rate, dt):
        half = 0.5 * dt
        delta = (1.0, rate[0] * half, rate[1] * half, rate[2] * half)
        self.quaternion = quat_normalize(quat_multiply(self.quaternion, delta))

    def update(self, acc, gyro_dps, mag, dt):
        """按给定时间步进推进：先陀螺积分，再用观测做误差反馈。"""
        if dt <= 0.0 or dt > 0.25:
            return
        rate = (
            math.radians(gyro_dps[0] - self.gyro_bias[0]),
            math.radians(gyro_dps[1] - self.gyro_bias[1]),
            math.radians(gyro_dps[2] - self.gyro_bias[2]),
        )
        self._apply_rate(rate, dt)

        # 加速度计给出重力方向，只修正俯仰与滚转，不干扰航向
        inverse = quat_conjugate(self.quaternion)
        predicted_up = quat_rotate(inverse, (0.0, 1.0, 0.0))
        measured_up = calib.unit(acc)
        error = calib.cross(measured_up, predicted_up)
        tilt_only = calib.dot(error, predicted_up)
        error = (error[0] - tilt_only * predicted_up[0],
                 error[1] - tilt_only * predicted_up[1],
                 error[2] - tilt_only * predicted_up[2])
        correction = (KP_ACC * error[0], KP_ACC * error[1], KP_ACC * error[2])

        # 磁力计只修正绕竖直轴的航向，目标是与纯磁算法一致的航向角
        measured_yaw = calib.yaw_from_imu(acc, mag, self.gravity_ref, self.heading_ref)
        if measured_yaw is not None:
            estimated_yaw = self._yaw(inverse, predicted_up)
            if estimated_yaw is not None:
                delta = math.radians(wrapped_degrees(measured_yaw - estimated_yaw))
                correction = (
                    correction[0] + KP_YAW * delta * predicted_up[0],
                    correction[1] + KP_YAW * delta * predicted_up[1],
                    correction[2] + KP_YAW * delta * predicted_up[2],
                )
        self._apply_rate(correction, dt)

    def _yaw(self, inverse, predicted_up):
        mag_body = quat_rotate(inverse, self.mag_world)
        return calib.yaw_from_imu(predicted_up, mag_body,
                                  self.gravity_ref, self.heading_ref)

    def angles(self):
        """返回内部定义的 (roll, pitch, yaw)，单位度，尚未做最终取负。"""
        inverse = quat_conjugate(self.quaternion)
        predicted_up = quat_rotate(inverse, (0.0, 1.0, 0.0))
        roll, pitch = calib.tilt_angles(predicted_up, self.gravity_ref)
        return math.degrees(roll), math.degrees(pitch), self._yaw(inverse, predicted_up)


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
        self.root.geometry("790x418")
        self.root.resizable(False, False)

        self.closed = False
        self.running = threading.Event()
        self.worker = None
        self.reader = None
        self.lock = threading.Lock()
        self.latest_sample = None
        self.latest_angles = None
        self.ahrs = None
        self.calibrating = False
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
        self.yaw_panel = AttitudePanel(panels, "Yaw", "陀螺积分 · 磁力计校正", "yaw")
        self.pitch_panel = AttitudePanel(panels, "Pitch", "陀螺积分 · 加速度计校正", "pitch")
        self.roll_panel = AttitudePanel(panels, "Roll", "陀螺积分 · 加速度计校正", "roll")
        self.yaw_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.pitch_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.roll_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        tuning = ttk.Frame(root, padding=(10, 0))
        tuning.pack(fill=tk.X)
        ttk.Label(tuning, text="俯仰滚转校正").pack(side=tk.LEFT)
        self.kp_acc_scale = ttk.Scale(tuning, from_=0.2, to=3.0, length=170,
                                      command=self.on_kp_acc)
        self.kp_acc_label = ttk.Label(tuning, text="{:.2f}".format(KP_ACC), width=6)
        self.kp_acc_scale.set(KP_ACC)
        self.kp_acc_scale.pack(side=tk.LEFT, padx=(6, 4))
        self.kp_acc_label.pack(side=tk.LEFT)
        ttk.Label(tuning, text="磁力校正").pack(side=tk.LEFT, padx=(16, 0))
        self.kp_yaw_scale = ttk.Scale(tuning, from_=0.05, to=2.0, length=170,
                                      command=self.on_kp_yaw)
        self.kp_yaw_label = ttk.Label(tuning, text="{:.2f}".format(KP_YAW), width=6)
        self.kp_yaw_scale.set(KP_YAW)
        self.kp_yaw_scale.pack(side=tk.LEFT, padx=(6, 4))
        self.kp_yaw_label.pack(side=tk.LEFT)

        self.calibration_label = ttk.Label(root, text="", foreground="#555555", padding=(10, 3))
        self.calibration_label.pack(fill=tk.X)
        self.load_calibration()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.poll_job = self.root.after(40, self.poll)

    def on_kp_acc(self, value):
        """滑块回调：加速度计校正增益，立即作用于正在运行的积分。"""
        global KP_ACC
        KP_ACC = float(value)
        self.kp_acc_label.config(text="{:.2f}".format(KP_ACC))

    def on_kp_yaw(self, value):
        """滑块回调：磁力计航向校正增益，立即作用于正在运行的积分。"""
        global KP_YAW
        KP_YAW = float(value)
        self.kp_yaw_label.config(text="{:.2f}".format(KP_YAW))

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

        self.center_imu = tuple(ellipsoid["center_imu"])
        self.matrix = tuple(tuple(row) for row in ellipsoid["matrix"])
        self.input_scale = float(ellipsoid["input_scale"])
        calib.YAW_SIGN = float(data.get("yaw_sign", 1.0))
        created = ellipsoid.get("created", "未知时间")
        center_text = ", ".join("{:.2f}".format(v) for v in self.center_imu)
        self.calibration_label.config(
            text="完整椭球标定：{}  |  中心 ({}) µT  |  启动后静止 {:g} 秒校准陀螺零偏".format(
                created, center_text, CALIBRATION_SECONDS))

    def correct_mag(self, magnet):
        field = calib.mag_to_imu(magnet)
        normalized = tuple(
            (field[i] - self.center_imu[i]) / self.input_scale for i in range(3)
        )
        return tuple(
            sum(self.matrix[row][column] * normalized[column] for column in range(3))
            for row in range(3)
        )

    def start(self):
        if self.worker is not None and self.worker.is_alive():
            return
        self.running.set()
        self.error_text = ""
        self.rate_count = 0
        self.rate_started = time.perf_counter()
        with self.lock:
            self.latest_angles = None
            self.ahrs = None
            self.calibrating = True
        self.worker = threading.Thread(target=self.read_loop, daemon=True)
        self.worker.start()
        self.start_button.config(state=tk.DISABLED)
        self.stop_button.config(state=tk.NORMAL)
        self.status_label.config(text="正在连接…")

    def stop(self):
        self.running.clear()
        self.stop_button.config(state=tk.DISABLED)
        self.status_label.config(text="正在停止…")

    def build_ahrs(self, samples):
        """用启动时的一小段静止样本确定零偏、重力参考和航向零点。"""
        gyro_bias = tuple(
            sum(sample.gyroscope_dps[i] for sample in samples) / len(samples)
            for i in range(3)
        )
        acc_mean = tuple(
            sum(sample.acceleration[i] for sample in samples) / len(samples)
            for i in range(3)
        )
        mag_mean = tuple(
            sum(self.correct_mag(sample.magnet)[i] for sample in samples) / len(samples)
            for i in range(3)
        )
        gravity_ref = calib.unit(acc_mean)
        heading_ref = calib.heading_from_imu(acc_mean, mag_mean, gravity_ref)
        return GyroAhrs(gravity_ref, heading_ref, mag_mean, gyro_bias)

    def read_loop(self):
        dll_path = find_hidapi()
        reader = Reader(dll_path)
        calibration = []
        calibration_start = None
        last_now = None
        try:
            reader.open()
            with self.lock:
                self.connection_text = "校准中"
            while self.running.is_set():
                for now, sample in reader.read_available():
                    if self.calibrating:
                        if calibration_start is None:
                            calibration_start = now
                        calibration.append(sample)
                        if now - calibration_start < CALIBRATION_SECONDS:
                            continue
                        if len(calibration) < CALIBRATION_MIN_SAMPLES:
                            continue
                        ahrs = self.build_ahrs(calibration)
                        calibration = []
                        calibration_start = None
                        last_now = now
                        with self.lock:
                            self.ahrs = ahrs
                            self.calibrating = False
                            self.connection_text = "已连接"
                        continue
                    with self.lock:
                        ahrs = self.ahrs
                    if ahrs is None:
                        continue
                    if last_now is None:
                        last_now = now
                        continue
                    dt = now - last_now
                    last_now = now
                    ahrs.update(sample.acceleration, sample.gyroscope_dps,
                                self.correct_mag(sample.magnet), dt)
                    with self.lock:
                        self.latest_angles = ahrs.angles()
                        self.sample_count += 1
        except Exception as exc:
            with self.lock:
                self.error_text = str(exc)
        finally:
            reader.close()
            with self.lock:
                self.connection_text = "未连接"
                self.calibrating = False

    def poll(self):
        if self.closed:
            return
        with self.lock:
            angles = self.latest_angles
            count = self.sample_count
            connected = self.connection_text
            error = self.error_text
            calibrating = self.calibrating

        now = time.perf_counter()
        if now - self.rate_started >= 0.5:
            self.rate_hz = (count - self.rate_count) / (now - self.rate_started)
            self.rate_count = count
            self.rate_started = now

        if error:
            self.status_label.config(text="错误：" + error)
            self.start_button.config(state=tk.NORMAL)
            self.stop_button.config(state=tk.DISABLED)
        elif calibrating:
            self.status_label.config(text="校准中：请保持静止 {:.1f} 秒".format(CALIBRATION_SECONDS))
        elif self.worker is not None and self.worker.is_alive():
            self.status_label.config(text="{} · {:.0f} Hz".format(connected, self.rate_hz))
        else:
            self.status_label.config(text="未连接")
            self.start_button.config(state=tk.NORMAL)
            self.stop_button.config(state=tk.DISABLED)

        if angles is not None:
            roll, pitch, yaw = angles
            self.pitch_panel.set_angle(pitch)
            self.roll_panel.set_angle(-roll)
            self.yaw_panel.set_angle(None if yaw is None else wrapped_degrees(-yaw))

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
    root_dir = PROJECT_ROOT
    config_path = root_dir / "rayneo_mag_calibration.json"
    if not config_path.exists():
        raise SystemExit("找不到标定配置：{}，请先运行 rayneo_turn_calibrate.py".format(config_path))
    root = tk.Tk()
    AttitudeApp(root, config_path)
    root.mainloop()


if __name__ == "__main__":
    main()
