#!/usr/bin/env python3
"""RayNeo 眼镜传感器实时曲线查看器。

在一个 tkinter 窗口里实时显示加速度计、陀螺仪、磁力计的原始数据：
- 加速度计显示原始值（m/s²），默认量程 ±10，超出时自动扩展；
- 陀螺仪显示原始角速度（°/s），量程自动扩展；
- 磁力计按模长归一化后显示，量程固定 ±1。
三个轴使用统一且对称的纵轴范围。
"""

import math
import threading
import time
from collections import deque
from pathlib import Path

import matplotlib

matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import tkinter as tk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from tkinter import messagebox, ttk

from rayneo_sensor_recorder import (
    COMMAND_IMU_OFF,
    COMMAND_IMU_ON,
    HidApi,
    PacketAssembler,
    parse_sensor_packet,
)

# 曲线上保留的时间窗口，单位秒
WINDOW_SECONDS = 4.0
# 缓冲区最多保留的样本数
MAX_SAMPLES = 4000
# 界面刷新间隔，单位毫秒
REFRESH_MS = 50
# 绘制时最多保留的点数，避免重绘过慢
PLOT_POINTS = 600
# 加速度计的纵轴下限
ACC_FLOOR = 10.0
# 陀螺仪的纵轴下限
GYRO_FLOOR = 30.0
# 三轴颜色：X 红、Y 绿、Z 蓝
AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")
AXIS_LABELS = ("X", "Y", "Z")


def symmetric_limit(axis_columns, floor):
    """由三轴数据求统一的对称纵轴范围。"""
    peak = 0.0
    for column in axis_columns:
        for value in column:
            magnitude = abs(value)
            if magnitude > peak:
                peak = magnitude
    # 留 10% 余量，并保证不小于下限
    return max(peak * 1.1, floor)


def normalize_vector(vector):
    """按模长归一化三轴向量，模长过小时返回零向量。"""
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-6:
        return (0.0, 0.0, 0.0)
    return tuple(value / norm for value in vector)


class SensorReader:
    """在后台线程读取 HID 报告并解析成传感器样本。"""

    def __init__(self, dll_path):
        self.dll_path = dll_path
        self.api = None
        self.device = 0
        self.thread = None
        self.stop_event = threading.Event()
        self.samples = deque(maxlen=MAX_SAMPLES)
        self.error = None
        self.started_at = 0.0
        self.total = 0

    def start(self):
        self.stop_event.clear()
        self.samples.clear()
        self.error = None
        self.total = 0

        api = HidApi(self.dll_path)
        api.initialize()
        interfaces = api.enumerate_rayneo()
        if not interfaces:
            api.shutdown()
            raise RuntimeError("没有找到 RayNeo HID 接口，请确认眼镜已连接")

        device = api.open(interfaces[0])
        api.send_imu_command(device, COMMAND_IMU_ON)

        self.api = api
        self.device = device
        self.started_at = time.perf_counter()
        self.thread = threading.Thread(target=self._run, name="RayNeo-Live", daemon=True)
        self.thread.start()

    def _run(self):
        assembler = PacketAssembler()
        api = self.api
        while not self.stop_event.is_set():
            count, raw = api.read(self.device, 100)
            if count < 0:
                self.error = "hid_read_timeout 返回 {}".format(count)
                return
            if count == 0:
                continue

            assembler.append(raw)
            now = time.perf_counter() - self.started_at
            for packet in assembler.packets():
                sample = parse_sensor_packet(packet, now, 0)
                if sample is not None:
                    self.samples.append(sample)
                    self.total += 1

    def stop(self):
        self.stop_event.set()
        thread = self.thread
        if thread is not None:
            thread.join(timeout=2.0)
        self.thread = None

        if self.api is not None and self.device:
            try:
                self.api.send_imu_command(self.device, COMMAND_IMU_OFF)
            except Exception:
                pass
            try:
                self.api.close(self.device)
            except Exception:
                pass
            self.device = 0
        if self.api is not None:
            try:
                self.api.shutdown()
            except Exception:
                pass
            self.api = None


class LiveViewApp:
    """实时曲线窗口。"""

    def __init__(self, root, dll_path):
        self.root = root
        self.reader = SensorReader(dll_path)
        self.visible_count = 0

        root.title("RayNeo GT 传感器实时曲线")
        root.geometry("1000x760")

        toolbar = ttk.Frame(root, padding=(8, 6))
        toolbar.pack(side=tk.TOP, fill=tk.X)
        self.start_button = ttk.Button(toolbar, text="开始", command=self.on_start)
        self.start_button.pack(side=tk.LEFT)
        self.stop_button = ttk.Button(toolbar, text="停止", command=self.on_stop, state=tk.DISABLED)
        self.stop_button.pack(side=tk.LEFT, padx=(6, 0))
        self.status = tk.StringVar(value="未连接")
        ttk.Label(toolbar, textvariable=self.status).pack(side=tk.LEFT, padx=(12, 0))

        self.figure, axes = plt.subplots(3, 1, sharex=True)
        self.figure.subplots_adjust(left=0.09, right=0.98, top=0.95, bottom=0.07, hspace=0.28)

        panels = (
            ("加速度计 (m/s²)", ACC_FLOOR),
            ("陀螺仪 (°/s)", GYRO_FLOOR),
            ("磁力计 (归一化)", 1.0),
        )
        self.axes = list(axes)
        self.lines = []
        for axis, (title, _) in zip(self.axes, panels):
            axis.set_title(title, fontsize=10, loc="left")
            axis.grid(True, color="#e0e0e0", linewidth=0.6)
            axis.axhline(0.0, color="#999999", linewidth=0.6)
            axis.tick_params(labelsize=8)
            group = []
            for index, color in enumerate(AXIS_COLORS):
                line, = axis.plot([], [], color=color, linewidth=1.0, label=AXIS_LABELS[index])
                group.append(line)
            axis.legend(loc="upper right", fontsize=7, ncol=3, frameon=False)
            self.lines.append(group)
        self.axes[-1].set_xlabel("时间 (s)", fontsize=8)

        self.canvas = FigureCanvasTkAgg(self.figure, master=root)
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # 底部原始数据文字区，使用等宽字体保持列对齐
        self.readout = tk.Label(
            root,
            text="等待数据…",
            font=("Consolas", 10),
            justify=tk.LEFT,
            anchor="w",
            background="#f7f7f7",
            padx=8,
            pady=4,
        )
        self.readout.pack(side=tk.BOTTOM, fill=tk.X)

        root.protocol("WM_DELETE_WINDOW", self.on_close)
        # 保存定时器句柄，关窗时取消，避免销毁后回调报 invalid command name
        self._closed = False
        self._refresh_job = None
        self._refresh_job = root.after(REFRESH_MS, self.refresh)

    def on_start(self):
        try:
            self.reader.start()
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            return
        self.start_button.configure(state=tk.DISABLED)
        self.stop_button.configure(state=tk.NORMAL)
        self.status.set("已连接，等待数据…")

    def on_stop(self):
        self.reader.stop()
        self.start_button.configure(state=tk.NORMAL)
        self.stop_button.configure(state=tk.DISABLED)
        self.status.set("已停止")

    def on_close(self):
        self._closed = True
        if self._refresh_job is not None:
            try:
                self.root.after_cancel(self._refresh_job)
            except Exception:
                pass
            self._refresh_job = None
        self.reader.stop()
        self.root.destroy()

    def refresh(self):
        # 关窗后不再刷新，避免访问已销毁的控件
        if self._closed:
            return
        self._refresh_job = None
        samples = list(self.reader.samples)
        if samples:
            newest = samples[-1].time_s
            oldest = newest - WINDOW_SECONDS
            visible = [sample for sample in samples if sample.time_s >= oldest]
        else:
            visible = []

        # 抽稀，控制绘制点数
        if len(visible) > PLOT_POINTS:
            stride = max(1, len(visible) // PLOT_POINTS)
            visible = visible[::stride]

        if visible:
            times = [sample.time_s for sample in visible]
            acceleration = [sample.acceleration for sample in visible]
            gyroscope = [sample.gyroscope_dps for sample in visible]
            magnet = [normalize_vector(sample.magnet) for sample in visible]

            groups = (
                (acceleration, ACC_FLOOR),
                (gyroscope, GYRO_FLOOR),
                (magnet, 1.0),
            )
            for panel_index, (values, floor) in enumerate(groups):
                columns = list(zip(*values))
                for axis_index, line in enumerate(self.lines[panel_index]):
                    line.set_data(times, columns[axis_index])
                # 磁力计固定 ±1，其余按峰值对称扩展
                limit = 1.0 if panel_index == 2 else symmetric_limit(columns, floor)
                self.axes[panel_index].set_ylim(-limit, limit)
            self.axes[-1].set_xlim(max(times[-1] - WINDOW_SECONDS, times[0]), times[-1])
            if times[-1] <= times[0]:
                # 只有单点数据时给一个最小宽度，避免坐标轴退化
                self.axes[-1].set_xlim(times[-1], times[-1] + 0.1)
            self.canvas.draw()

        # 状态栏同时给出采样率与温度、接近状态
        if self.reader.error:
            self.status.set("错误：" + self.reader.error)
        elif self.reader.api is not None:
            elapsed = time.perf_counter() - self.reader.started_at
            rate = self.reader.total / elapsed if elapsed > 0 else 0.0
            text = "采样 {:.0f} Hz  样本 {}".format(rate, self.reader.total)
            if samples:
                text += "  温度 {:.1f} °C  接近 {:.2f}".format(
                    samples[-1].temperature_c, samples[-1].proximity
                )
            self.status.set(text)

        # 底部文字区显示最新一帧的原始数值
        if samples:
            newest = samples[-1]
            acc = newest.acceleration
            gyro = newest.gyroscope_dps
            magnet = newest.magnet
            magnet_norm = math.sqrt(sum(value * value for value in magnet))
            magnet_unit = normalize_vector(magnet)
            self.readout.configure(
                text=(
                    "加速度  X{:9.3f}  Y{:9.3f}  Z{:9.3f}   |a|{:8.3f} m/s²\n"
                    "陀螺仪  X{:9.3f}  Y{:9.3f}  Z{:9.3f}   °/s\n"
                    "磁力计  X{:9.3f}  Y{:9.3f}  Z{:9.3f}   |m|{:8.3f} µT   归一化 X{:7.3f} Y{:7.3f} Z{:7.3f}\n"
                    "温度{:6.2f} °C    接近{:6.3f}    时间戳{:12d}    帧号{:6d}/{}"
                ).format(
                    acc[0], acc[1], acc[2], newest.acceleration_norm,
                    gyro[0], gyro[1], gyro[2],
                    magnet[0], magnet[1], magnet[2], magnet_norm,
                    magnet_unit[0], magnet_unit[1], magnet_unit[2],
                    newest.temperature_c, newest.proximity, newest.tick_100us,
                    self.reader.total, len(samples),
                )
            )

        if not self._closed:
            self._refresh_job = self.root.after(REFRESH_MS, self.refresh)


def main():
    # 中文标签需要中文字体，缺省时退回系统默认
    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False

    script_dir = Path(__file__).resolve().parent
    dll_path = script_dir / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll"
    if not dll_path.exists():
        raise SystemExit("找不到 hidapi.dll: {}".format(dll_path))

    root = tk.Tk()
    LiveViewApp(root, dll_path)
    root.mainloop()


if __name__ == "__main__":
    main()
