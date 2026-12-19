#!/usr/bin/env python3
"""RayNeo HID 接口诊断、30 秒传感器录制与绘图工具。"""

import argparse
import ctypes
import csv
import math
import struct
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Optional

PACKET_MAGIC = 0x99
PACKET_SENSOR = 0x65
PACKET_RESPONSE = 0xC8
COMMAND_IMU_ON = 0x01
COMMAND_IMU_OFF = 0x02
HID_COMMAND_LENGTH = 65
KNOWN_RAYNEO_IDS = {(0x3941, 0xAF50), (0x1BBB, 0xAF50)}


class HidDeviceInfo(ctypes.Structure):
    pass


HidDeviceInfoPointer = ctypes.POINTER(HidDeviceInfo)
HidDeviceInfo._fields_ = [
    ("path", ctypes.c_char_p),
    ("vendor_id", ctypes.c_ushort),
    ("product_id", ctypes.c_ushort),
    ("serial_number", ctypes.c_wchar_p),
    ("release_number", ctypes.c_ushort),
    ("manufacturer_string", ctypes.c_wchar_p),
    ("product_string", ctypes.c_wchar_p),
    ("usage_page", ctypes.c_ushort),
    ("usage", ctypes.c_ushort),
    ("interface_number", ctypes.c_int),
    ("next", HidDeviceInfoPointer),
]


@dataclass
class HidInterface:
    index: int
    path: str
    vendor_id: int
    product_id: int
    product: str
    manufacturer: str
    usage_page: int
    usage: int
    interface_number: int

    @property
    def path_bytes(self):
        return self.path.encode("utf-8", errors="replace")


@dataclass
class ReportRow:
    time_s: float
    interface_index: int
    raw: bytes


@dataclass
class PacketEvent:
    time_s: float
    interface_index: int
    packet_type: int
    command: Optional[int]
    raw: bytes


@dataclass
class SensorSample:
    time_s: float
    interface_index: int
    acceleration: tuple
    gyroscope_dps: tuple
    temperature_c: float
    magnet: tuple
    proximity: float
    tick_100us_copy: int
    tick_100us: int
    raw: bytes

    @property
    def acceleration_norm(self):
        return math.sqrt(sum(value * value for value in self.acceleration))


class HidApi:
    def __init__(self, dll_path: Path):
        self.library = ctypes.CDLL(str(dll_path))
        self._configure_signatures()

    def _configure_signatures(self):
        self.library.hid_init.restype = ctypes.c_int
        self.library.hid_exit.restype = ctypes.c_int
        self.library.hid_enumerate.argtypes = [ctypes.c_ushort, ctypes.c_ushort]
        self.library.hid_enumerate.restype = HidDeviceInfoPointer
        self.library.hid_free_enumeration.argtypes = [HidDeviceInfoPointer]
        self.library.hid_open_path.argtypes = [ctypes.c_char_p]
        self.library.hid_open_path.restype = ctypes.c_void_p
        self.library.hid_close.argtypes = [ctypes.c_void_p]
        self.library.hid_write.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_ubyte),
            ctypes.c_size_t,
        ]
        self.library.hid_write.restype = ctypes.c_int
        self.library.hid_read_timeout.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_ubyte),
            ctypes.c_size_t,
            ctypes.c_int,
        ]
        self.library.hid_read_timeout.restype = ctypes.c_int

    def initialize(self):
        return self.library.hid_init() == 0

    def shutdown(self):
        self.library.hid_exit()

    def enumerate_rayneo(self):
        matches = []
        seen_paths = set()
        first = self.library.hid_enumerate(0, 0)
        current = first
        try:
            while current:
                item = current.contents
                product = item.product_string or ""
                manufacturer = item.manufacturer_string or ""
                identity = (item.vendor_id, item.product_id)
                is_rayneo = identity in KNOWN_RAYNEO_IDS or "rayneo" in (
                    product + " " + manufacturer
                ).lower()
                path = item.path.decode("utf-8", errors="replace")
                if is_rayneo and path not in seen_paths:
                    seen_paths.add(path)
                    matches.append(
                        HidInterface(
                            index=len(matches),
                            path=path,
                            vendor_id=item.vendor_id,
                            product_id=item.product_id,
                            product=product,
                            manufacturer=manufacturer,
                            usage_page=item.usage_page,
                            usage=item.usage,
                            interface_number=item.interface_number,
                        )
                    )
                current = item.next
        finally:
            if first:
                self.library.hid_free_enumeration(first)
        return matches

    def open(self, interface):
        return self.library.hid_open_path(interface.path_bytes)

    def close(self, device):
        if device:
            self.library.hid_close(device)

    def send_imu_command(self, device, command):
        # hidapi 写报告时保留首字节 Report ID 0，实际协议帧从索引 1 开始。
        report = bytearray(HID_COMMAND_LENGTH)
        report[1] = 0x66
        report[2] = command
        report[3] = 0
        buffer = (ctypes.c_ubyte * len(report)).from_buffer_copy(report)
        return self.library.hid_write(device, buffer, len(report))

    def read(self, device, timeout_ms=100):
        buffer = (ctypes.c_ubyte * 256)()
        count = self.library.hid_read_timeout(device, buffer, 256, timeout_ms)
        if count <= 0:
            return count, b""
        return count, bytes(bytearray(buffer[:count]))


class PacketAssembler:
    def __init__(self):
        self.buffer = bytearray()

    def append(self, data):
        self.buffer.extend(data)

    def packets(self):
        while self.buffer:
            magic_offset = self.buffer.find(bytes([PACKET_MAGIC]))
            if magic_offset < 0:
                self.buffer.clear()
                return
            if magic_offset:
                del self.buffer[:magic_offset]
            if len(self.buffer) < 4:
                return

            packet_type = self.buffer[1]
            packet_length = self.buffer[2]
            if (
                packet_type not in (PACKET_SENSOR, PACKET_RESPONSE)
                or packet_length < 4
                or packet_length > 64
            ):
                del self.buffer[0]
                continue
            if len(self.buffer) < packet_length:
                return

            packet = bytes(self.buffer[:packet_length])
            del self.buffer[:packet_length]
            yield packet


def parse_sensor_packet(packet, time_s, interface_index):
    if (
        len(packet) < 56
        or packet[0] != PACKET_MAGIC
        or packet[1] != PACKET_SENSOR
        or packet[2] < 56
    ):
        return None

    acceleration = struct.unpack_from("<3f", packet, 4)
    gyroscope = struct.unpack_from("<3f", packet, 16)
    temperature = struct.unpack_from("<f", packet, 28)[0]
    magnet = (
        struct.unpack_from("<f", packet, 32)[0],
        struct.unpack_from("<f", packet, 36)[0],
        struct.unpack_from("<f", packet, 52)[0],
    )
    tick = struct.unpack_from("<I", packet, 40)[0]
    proximity = struct.unpack_from("<f", packet, 44)[0]
    tick_100us_copy = struct.unpack_from("<I", packet, 48)[0]
    values = acceleration + gyroscope + magnet + (
        temperature,
        proximity,
    )
    if not all(math.isfinite(value) for value in values):
        return None

    return SensorSample(
        time_s=time_s,
        interface_index=interface_index,
        acceleration=acceleration,
        gyroscope_dps=gyroscope,
        temperature_c=temperature,
        magnet=magnet,
        proximity=proximity,
        tick_100us_copy=tick_100us_copy,
        tick_100us=tick,
        raw=packet,
    )


@dataclass
class InterfaceRecorder:
    api: HidApi
    interface: HidInterface
    device: int
    reports: list = field(default_factory=list)
    packets: list = field(default_factory=list)
    samples: list = field(default_factory=list)
    errors: list = field(default_factory=list)
    thread: Optional[threading.Thread] = None

    def start(self, start_time, stop_event):
        thread = threading.Thread(
            target=self._run,
            args=(start_time, stop_event),
            name=f"RayNeo-HID-{self.interface.index}",
            daemon=True,
        )
        self.thread = thread
        thread.start()

    def _run(self, start_time, stop_event):
        assembler = PacketAssembler()
        while not stop_event.is_set():
            count, raw = self.api.read(self.device, 100)
            now = time.perf_counter() - start_time
            if count < 0:
                self.errors.append(f"hid_read_timeout returned {count}")
                return
            if count == 0:
                continue

            self.reports.append(ReportRow(now, self.interface.index, raw))
            assembler.append(raw)
            for packet in assembler.packets():
                command = packet[8] if len(packet) > 8 and packet[1] == PACKET_RESPONSE else None
                self.packets.append(
                    PacketEvent(now, self.interface.index, packet[1], command, packet)
                )
                sample = parse_sensor_packet(packet, now, self.interface.index)
                if sample is not None:
                    self.samples.append(sample)

    def finish(self, send_imu_off=True):
        thread = self.thread
        if thread is not None:
            thread.join(timeout=2)
        self.thread = None
        if send_imu_off:
            self.api.send_imu_command(self.device, COMMAND_IMU_OFF)
        self.api.close(self.device)
        self.device = 0


def print_interface(interface, open_result=None):
    print(f"\n接口 [{interface.index}] {interface.product or 'Unknown RayNeo device'}", flush=True)
    print(f"  VID/PID       : {interface.vendor_id:04X}:{interface.product_id:04X}")
    print(f"  HID 接口编号  : {interface.interface_number}")
    print(f"  Usage Page    : 0x{interface.usage_page:04X}")
    print(f"  Usage         : 0x{interface.usage:04X}")
    print(f"  HID Path      : {interface.path}")
    if open_result is not None:
        print(f"  打开连接      : {'成功' if open_result else '失败'}", flush=True)


def save_recordings(output_dir: Path, recorders):
    output_dir.mkdir(parents=True, exist_ok=True)
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    reports_path = output_dir / f"rayneo_{run_id}_reports.csv"
    samples_path = output_dir / f"rayneo_{run_id}_samples.csv"

    with reports_path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["time_s", "interface_index", "report_length", "raw_hex", "hid_path"]
        )
        for recorder in recorders:
            for report in recorder.reports:
                writer.writerow(
                    [
                        f"{report.time_s:.6f}",
                        report.interface_index,
                        len(report.raw),
                        report.raw.hex(" "),
                        recorder.interface.path,
                    ]
                )

    with samples_path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "interface_index",
                "acc_x_mps2",
                "acc_y_mps2",
                "acc_z_mps2",
                "acc_norm_mps2",
                "gyro_x_dps",
                "gyro_y_dps",
                "gyro_z_dps",
                "temperature_c",
                "mag_x",
                "mag_y",
                "mag_z",
                "proximity",
                "tick_100us_copy",
                "tick_100us",
                "raw_hex",
                "hid_path",
            ]
        )
        for recorder in recorders:
            for sample in recorder.samples:
                writer.writerow(
                    [
                        f"{sample.time_s:.6f}",
                        sample.interface_index,
                        *sample.acceleration,
                        sample.acceleration_norm,
                        *sample.gyroscope_dps,
                        sample.temperature_c,
                        *sample.magnet,
                        sample.proximity,
                        sample.tick_100us_copy,
                        sample.tick_100us,
                        sample.raw.hex(" "),
                        recorder.interface.path,
                    ]
                )

    return reports_path, samples_path


def plot_recordings(recorders):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    recorders_with_samples = [recorder for recorder in recorders if recorder.samples]
    if recorders_with_samples:
        for recorder in recorders_with_samples:
            samples = recorder.samples
            times = [sample.time_s for sample in samples]
            figure, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 9))
            figure.suptitle(
                f"RayNeo 接口 {recorder.interface.index} | {len(samples)} 个 IMU 样本"
            )
            for axis_index, label in enumerate(("X", "Y", "Z")):
                axes[0].plot(
                    times,
                    [sample.acceleration[axis_index] for sample in samples],
                    label=f"加速度 {label}",
                )
            axes[0].set_ylabel("m/s²")
            axes[0].legend()
            axes[0].grid(True, alpha=0.3)

            # 第二张子图改为陀螺仪，避免同一坐标轴混合两种单位。
            for axis_index, label in enumerate(("X", "Y", "Z")):
                axes[1].plot(
                    times,
                    [sample.gyroscope_dps[axis_index] for sample in samples],
                    label=f"陀螺仪 {label}",
                )
            axes[1].set_ylabel("°/s")
            axes[1].legend()
            axes[1].grid(True, alpha=0.3)

            axes[2].plot(
                times,
                [sample.acceleration_norm for sample in samples],
                color="black",
                label="加速度模长",
            )
            axes[2].axhline(9.81, color="red", linestyle="--", label="9.81 m/s²")
            axes[2].set_ylabel("m/s²")
            axes[2].set_xlabel("录制时间（秒）")
            axes[2].legend()
            axes[2].grid(True, alpha=0.3)
            figure.tight_layout()
    else:
        figure, axis = plt.subplots(figsize=(12, 4))
        for recorder in recorders:
            if recorder.packets:
                axis.scatter(
                    [packet.time_s for packet in recorder.packets],
                    [packet.packet_type for packet in recorder.packets],
                    label=f"接口 {recorder.interface.index}",
                )
        axis.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"0x{int(value):02X}"))
        axis.set_xlabel("录制时间（秒）")
        axis.set_ylabel("完整数据包类型")
        axis.set_title("未收到 IMU 样本；下图为实际收到的数据包")
        axis.grid(True, alpha=0.3)
        if any(recorder.packets for recorder in recorders):
            axis.legend()
        figure.tight_layout()

    plt.show()


def record(api, interfaces, duration, output_dir, passive=False):
    recorders = []
    for interface in interfaces:
        device = api.open(interface)
        if not device:
            print(f"接口 {interface.index} 打开失败，跳过。", flush=True)
            continue
        if passive:
            print(f"接口 {interface.index} 被动读取，不发送 IMU 命令。", flush=True)
        else:
            written = api.send_imu_command(device, COMMAND_IMU_ON)
            print(f"接口 {interface.index} IMU 开启命令写入长度: {written}", flush=True)
            if written != HID_COMMAND_LENGTH:
                api.close(device)
                continue
        recorders.append(InterfaceRecorder(api, interface, device))

    if not recorders:
        print("没有可录制的接口。", flush=True)
        return 1

    start_time = time.perf_counter()
    stop_event = threading.Event()
    for recorder in recorders:
        recorder.start(start_time, stop_event)

    mode = "被动" if passive else "主动"
    print(f"\n{mode}录制已开始，请现在晃动眼镜；{duration:g} 秒后自动停止。", flush=True)
    try:
        time.sleep(duration)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，保存已录制的数据。", flush=True)
    finally:
        stop_event.set()
        for recorder in recorders:
            recorder.finish(send_imu_off=not passive)

    for recorder in recorders:
        response_count = sum(packet.packet_type == PACKET_RESPONSE for packet in recorder.packets)
        print(
            f"接口 {recorder.interface.index}: 原始报告={len(recorder.reports)}, "
            f"ACK={response_count}, IMU 样本={len(recorder.samples)}, "
            f"错误={recorder.errors or '无'}",
            flush=True,
        )

    reports_path, samples_path = save_recordings(output_dir, recorders)
    print(f"原始报告 CSV: {reports_path}")
    print(f"传感器样本 CSV: {samples_path}")
    plot_recordings(recorders)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list-only", action="store_true", help="只枚举并尝试打开接口")
    parser.add_argument("--passive", action="store_true", help="只读取 HID，不发送 IMU 开启或关闭命令")
    parser.add_argument("--duration", type=float, default=30, help="录制秒数，默认 30")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "recordings",
        help="CSV 输出目录",
    )
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    dll_path = script_dir / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll"
    if not dll_path.exists():
        parser.error(f"找不到 hidapi.dll: {dll_path}")

    api = HidApi(dll_path)
    if not api.initialize():
        parser.error("hid_init 失败")

    try:
        interfaces = api.enumerate_rayneo()
        print(f"发现 {len(interfaces)} 个 RayNeo HID 接口。", flush=True)
        if not interfaces:
            print("未发现 RayNeo HID 接口，请检查 USB 连接。", flush=True)
            return 1

        open_results = []
        for interface in interfaces:
            if args.passive and not args.list_only:
                print_interface(interface)
                continue
            device = api.open(interface)
            opened = bool(device)
            print_interface(interface, opened)
            open_results.append(opened)
            api.close(device)

        if args.list_only:
            return 0 if any(open_results) else 1
        if args.duration <= 0:
            parser.error("--duration 必须大于 0")
        return record(api, interfaces, args.duration, args.output_dir, passive=args.passive)
    finally:
        api.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
