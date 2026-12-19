#!/usr/bin/env python3
"""RayNeo 声音引导的姿态方位采集工具。

面向人工操作：每一步用中文语音提示目标方位，操作者摆好姿势后按回车确认，
再采集固定时长并统计该方位的陀螺仪、加速度和磁力计读数。
不使用掐秒数的方式，动作节奏完全由操作者控制。
"""

import argparse
import csv
import math
import subprocess
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rayneo_sensor_recorder as recorder

STEPS = [
    ("front", "请面向正前方，保持不动"),
    ("yaw_left90", "请从正前方向左转九十度"),
    ("yaw_right90", "请从正前方向右转九十度"),
    ("yaw_back180", "请从正前方转向正后方一百八十度"),
    ("pitch_up45", "请回到正前方，再抬头大约四十五度"),
    ("pitch_down45", "请回到正前方，再低头大约四十五度"),
    ("roll_left30", "请回到正前方，再向左歪头大约三十度"),
    ("roll_right30", "请回到正前方，再向右歪头大约三十度"),
]


def speak(text):
    """用系统中文语音播报提示，失败时退回蜂鸣，保证提示仍可听见。"""
    script = (
        "Add-Type -AssemblyName System.Speech; "
        "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
        "$s.Rate = 0; "
        "$s.Speak('" + text.replace("'", "''") + "')"
    )
    try:
        subprocess.run(
            ["powershell", "-NoProfile", "-Command", script],
            check=False,
            timeout=30,
            capture_output=True,
        )
        return True
    except Exception:
        try:
            import winsound

            winsound.Beep(880, 250)
        except Exception:
            pass
        return False


class SampleBuffer:
    """后台读取线程维护的环形缓冲，按设备时间戳保留最近样本。"""

    def __init__(self, api, device, interface_index):
        self.api = api
        self.device = device
        self.interface_index = interface_index
        self.samples = deque(maxlen=6000)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def start(self):
        self.thread = threading.Thread(target=self._run, name="GuidedReader", daemon=True)
        self.thread.start()

    def _run(self):
        assembler = recorder.PacketAssembler()
        while not self.stop_event.is_set():
            count, raw = self.api.read(self.device, 100)
            if count <= 0:
                continue
            assembler.append(raw)
            for packet in assembler.packets():
                sample = recorder.parse_sensor_packet(packet, time.perf_counter(), self.interface_index)
                if sample is not None:
                    with self.lock:
                        self.samples.append(sample)

    def clear(self):
        with self.lock:
            self.samples.clear()

    def snapshot(self, seconds):
        """按设备时间戳截取最近 seconds 秒的样本，避免使用过期数据。"""
        with self.lock:
            data = list(self.samples)
        if not data:
            return []
        last_tick = data[-1].tick_100us
        span = int(seconds * 10000)
        return [s for s in data if ((last_tick - s.tick_100us) & 0xFFFFFFFF) <= span]

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2)


def summarize(samples):
    """计算一组样本的均值与标准差。"""
    def mean(values):
        return sum(values) / len(values) if values else 0.0

    def stdev(values):
        if len(values) < 2:
            return 0.0
        m = mean(values)
        return math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1))

    result: dict = {}
    for index, axis in enumerate(("x", "y", "z")):
        acc = [s.acceleration[index] for s in samples]
        gyro = [s.gyroscope_dps[index] for s in samples]
        mag = [s.magnet[index] for s in samples]
        result["acc_" + axis] = mean(acc)
        result["acc_std_" + axis] = stdev(acc)
        result["gyro_" + axis] = mean(gyro)
        result["gyro_std_" + axis] = stdev(gyro)
        result["mag_" + axis] = mean(mag)
        result["mag_std_" + axis] = stdev(mag)
    norms = [math.sqrt(sum(v * v for v in s.magnet)) for s in samples]
    result["mag_norm"] = mean(norms)
    result["mag_norm_std"] = stdev(norms)
    result["count"] = len(samples)
    result["rate_hz"] = 0.0
    if len(samples) > 1:
        first = samples[0].tick_100us
        last = samples[-1].tick_100us
        span = ((last - first) & 0xFFFFFFFF) / 10000.0
        if span > 0:
            result["rate_hz"] = (len(samples) - 1) / span
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-seconds", type=float, default=1.3, help="每个方位的采集时长")
    parser.add_argument("--output-dir", type=Path, default=None, help="CSV 输出目录")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    dll_path = script_dir / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll"
    if not dll_path.exists():
        parser.error("找不到 hidapi.dll: {}".format(dll_path))

    api = recorder.HidApi(dll_path)
    if not api.initialize():
        parser.error("hid_init 失败")

    interfaces = api.enumerate_rayneo()
    if not interfaces:
        print("未发现 RayNeo HID 接口，请检查 USB 连接。", flush=True)
        return 1

    interface = interfaces[0]
    device = api.open(interface)
    if not device:
        print("打开 RayNeo HID 接口失败。", flush=True)
        return 1

    written = api.send_imu_command(device, recorder.COMMAND_IMU_ON)
    if written != recorder.HID_COMMAND_LENGTH:
        print("IMU 开启命令写入失败: {}".format(written), flush=True)
        api.close(device)
        return 1

    buffer = SampleBuffer(api, device, interface.index)
    buffer.start()

    rows = []
    print("已连接 RayNeo GT，IMU 已开启。每一步到位后按回车开始采集。", flush=True)
    try:
        for name, instruction in STEPS:
            speak(instruction)
            input("\n[{}] {}。到位后按回车开始采集……".format(name, instruction))
            buffer.clear()
            time.sleep(args.capture_seconds)
            samples = buffer.snapshot(args.capture_seconds)
            if not samples:
                print("  该方位没有采集到样本，请重试该步骤。", flush=True)
                continue
            stats = summarize(samples)
            stats["step"] = name
            rows.append(stats)
            print(
                "  样本={count} 频率={rate_hz:.1f}Hz | 陀螺=({gyro_x:+.2f}, {gyro_y:+.2f}, {gyro_z:+.2f}) | "
                "加速度=({acc_x:+.2f}, {acc_y:+.2f}, {acc_z:+.2f}) | 磁力=({mag_x:+.2f}, {mag_y:+.2f}, {mag_z:+.2f}) | 磁场模长={mag_norm:.2f}".format(
                    **stats
                ),
                flush=True,
            )
            speak("已记录")
    finally:
        speak("采集结束")
        buffer.stop()
        api.send_imu_command(device, recorder.COMMAND_IMU_OFF)
        api.close(device)
        api.shutdown()

    if not rows:
        print("没有任何有效步骤，未生成 CSV。", flush=True)
        return 1

    output_dir = args.output_dir or (script_dir / "recordings")
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / "rayneo_guided_{}.csv".format(datetime.now().strftime("%Y%m%d_%H%M%S"))
    fields = list(rows[0].keys())
    ordered = ["step", "count", "rate_hz"] + [f for f in fields if f not in ("step", "count", "rate_hz")]
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=ordered)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)

    print("\n汇总（陀螺仪 °/s，加速度 m/s²，磁力计原始单位）", flush=True)
    header = "{:<14}{:>22}{:>24}{:>26}{:>12}".format("方位", "陀螺 X/Y/Z", "加速度 X/Y/Z", "磁力 X/Y/Z", "模长")
    print(header, flush=True)
    for row in rows:
        print(
            "{:<14}{:>22}{:>24}{:>26}{:>12.2f}".format(
                row["step"],
                "{:+.2f}/{:+.2f}/{:+.2f}".format(row["gyro_x"], row["gyro_y"], row["gyro_z"]),
                "{:+.2f}/{:+.2f}/{:+.2f}".format(row["acc_x"], row["acc_y"], row["acc_z"]),
                "{:+.2f}/{:+.2f}/{:+.2f}".format(row["mag_x"], row["mag_y"], row["mag_z"]),
                row["mag_norm"],
            ),
            flush=True,
        )
    print("\nCSV: {}".format(path), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
