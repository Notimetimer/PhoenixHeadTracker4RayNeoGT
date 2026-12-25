#!/usr/bin/env python3
"""RayNeo GT HID 命令台。

用于手工探测私有 HID 命令：界面上把 65 字节报告逐字节摊开，每字节都有
独立序号和十六进制输入框，改完点“发送”即可下发；后台线程持续读取设备
回报，把命令应答（0x99 0xC8）按命令字和状态字节解出来写进日志。

已知事实（来自 rayneo_sensor_recorder 与 RAYNEO_DIAGNOSIS.md）：
- 报告固定 65 字节，索引 0 是 Report ID，hidapi 写入时保留 0；
- 索引 1 固定 0x66 作为命令帧头，索引 2 是命令字，索引 3 是参数；
- 命令应答帧为 0x99 0xC8，索引 8 回显命令字，索引 9 是状态，0 表示接受。

本工具不主动发送任何命令（连接、断开都不会写 IMU 开关），所有写入都由
用户点按钮触发，避免探测时混入干扰数据。
"""

import ctypes
import queue
import threading
import time

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from rayneo_paths import find_hidapi
from rayneo_sensor_recorder import (
    HID_COMMAND_LENGTH,
    PACKET_RESPONSE,
    PACKET_SENSOR,
    HidApi,
    PacketAssembler,
)

# 每行摆几个字节输入框
BYTES_PER_ROW = 8
# 队列轮询与界面刷新间隔，单位毫秒
POLL_MS = 50
# 默认帧：IMU 开启命令，用来验证“工具→设备”这条链路是通的
DEFAULT_FRAME = {0: 0x00, 1: 0x66, 2: 0x01, 3: 0x00}
# 预先高亮的字节数（Report ID、帧头、命令字、参数）
KEY_BYTES = 4
# 扫描时允许手动编辑的字节：索引 2 命令字、索引 3 参数
SCAN_BYTES = (2, 3)


def write_report(api, device, payload):
    """把任意长度的负载原样写入 HID 设备，返回 hid_write 的返回值。"""
    report = bytearray(payload)
    buffer = (ctypes.c_ubyte * len(report)).from_buffer_copy(report)
    return api.library.hid_write(device, buffer, len(report))


class HidpCaps(ctypes.Structure):
    """hid.dll 的 HIDP_CAPS 结构，只用前几个字段判断报告长度。"""

    _fields_ = [
        ("Usage", ctypes.c_ushort),
        ("UsagePage", ctypes.c_ushort),
        ("InputReportByteLength", ctypes.c_ushort),
        ("OutputReportByteLength", ctypes.c_ushort),
        ("FeatureReportByteLength", ctypes.c_ushort),
        ("Reserved", ctypes.c_ushort * 17),
        ("NumberLinkCollectionNodes", ctypes.c_ushort),
        ("NumberInputButtonCaps", ctypes.c_ushort),
        ("NumberInputValueCaps", ctypes.c_ushort),
        ("NumberInputDataIndices", ctypes.c_ushort),
        ("NumberOutputButtonCaps", ctypes.c_ushort),
        ("NumberOutputValueCaps", ctypes.c_ushort),
        ("NumberOutputDataIndices", ctypes.c_ushort),
        ("NumberFeatureButtonCaps", ctypes.c_ushort),
        ("NumberFeatureValueCaps", ctypes.c_ushort),
        ("NumberFeatureDataIndices", ctypes.c_ushort),
    ]


def read_hid_caps(hid_path):
    """按设备路径打开句柄，读 HID 能力：报告长度与 usage。

    hidapi.dll 的句柄是它自己的结构体，不能直接喂给 hid.dll，所以这里用
    CreateFileW 单独开一个只读句柄，读完立即关闭，不影响 hidapi 的使用。
    """
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.CreateFileW.argtypes = [
        ctypes.c_wchar_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
    ]
    kernel32.CreateFileW.restype = ctypes.c_void_p
    kernel32.CloseHandle.argtypes = [ctypes.c_void_p]

    hid = ctypes.WinDLL("hid")
    hid.HidD_GetPreparsedData.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    hid.HidD_GetPreparsedData.restype = ctypes.c_int
    hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(HidpCaps)]
    hid.HidP_GetCaps.restype = ctypes.c_long
    hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]

    # 0x80000000 = GENERIC_READ，3 = OPEN_EXISTING，共享读写避免和 hidapi 冲突
    handle = kernel32.CreateFileW(hid_path, 0x80000000, 0x3, None, 3, 0, None)
    if not handle or handle == ctypes.c_void_p(-1).value:
        return None
    preparsed = ctypes.c_void_p()
    try:
        if not hid.HidD_GetPreparsedData(handle, ctypes.byref(preparsed)):
            return None
        caps = HidpCaps()
        if hid.HidP_GetCaps(preparsed, ctypes.byref(caps)) != 0x00110000:
            return None
        return caps
    finally:
        if preparsed:
            hid.HidD_FreePreparsedData(preparsed)
        kernel32.CloseHandle(handle)


class HidConsoleApp:
    """手工 HID 命令发送台。"""

    def __init__(self, root):
        self.root = root
        self.api = None
        self.device = 0
        self.thread = None
        self.stop_event = threading.Event()
        self.events = queue.Queue()
        # 传感器帧数量很多，只计数不写日志，避免把命令应答冲掉
        self.sensor_frames = 0
        # 命令字扫描用的定时器句柄与待发队列
        self.scan_job = None
        self.scan_queue = []
        # 关窗时要取消的轮询句柄
        self._poll_job = None
        self._closed = False
        # 字节输入框与“锁定 4–64 字节”复选状态
        self.byte_entries = []
        self.lock_bytes = tk.BooleanVar(value=True)
        # 已连接设备的 HID 路径，读能力信息时用
        self.hid_path = ""

        root.title("RayNeo GT HID 命令台")
        root.geometry("1000x820")

        self._build_toolbar()
        self._build_bytes_panel()
        self._build_action_panel()
        self._build_log_panel()

        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._poll_job = root.after(POLL_MS, self.poll)

    # ---------- 界面构建 ----------

    def _build_toolbar(self):
        toolbar = ttk.Frame(self.root, padding=(8, 6))
        toolbar.pack(side=tk.TOP, fill=tk.X)

        self.connect_button = ttk.Button(toolbar, text="连接", command=self.on_connect)
        self.connect_button.pack(side=tk.LEFT)
        self.disconnect_button = ttk.Button(
            toolbar, text="断开", command=self.on_disconnect, state=tk.DISABLED
        )
        self.disconnect_button.pack(side=tk.LEFT, padx=(6, 0))

        self.status = tk.StringVar(value="未连接")
        ttk.Label(toolbar, textvariable=self.status).pack(side=tk.LEFT, padx=(12, 0))

        self.ack_status = tk.StringVar(value="最近应答：—")
        ttk.Label(toolbar, textvariable=self.ack_status).pack(side=tk.LEFT, padx=(12, 0))

    def _build_bytes_panel(self):
        panel = ttk.LabelFrame(self.root, text="报告字节（十六进制，共 65 字节）", padding=(8, 6))
        panel.pack(side=tk.TOP, fill=tk.X, padx=8)

        self.byte_vars = []
        for index in range(HID_COMMAND_LENGTH):
            row, column = divmod(index, BYTES_PER_ROW)
            cell = ttk.Frame(panel)
            cell.grid(row=row, column=column, padx=2, pady=1)
            ttk.Label(
                cell, text=str(index), font=("Segoe UI", 7), foreground="#888888"
            ).pack(anchor="w")
            var = tk.StringVar()
            entry = tk.Entry(
                cell,
                textvariable=var,
                width=3,
                justify="center",
                font=("Consolas", 10),
                relief=tk.SOLID,
                bd=1,
            )
            # 前 4 个字节是协议关键位，用底色区分
            if index < KEY_BYTES:
                entry.configure(background="#fff6c8")
            entry.pack()
            self.byte_vars.append(var)
            self.byte_entries.append(entry)

        hint = ttk.Label(
            panel,
            text="扫描只动索引 2（命令字）和 3（参数）；0、1、4–64 已屏蔽为固定值。输入按十六进制解析（可写 66 或 0x66）。",
            foreground="#666666",
        )
        hint.grid(row=9, column=0, columnspan=BYTES_PER_ROW, sticky="w", pady=(6, 0))

        self._apply_frame(DEFAULT_FRAME)
        # 默认屏蔽 0、1、4–64，扫描只动命令字和参数两个字节
        self._toggle_lock()

    def _toggle_lock(self):
        """按复选状态把扫描范围之外的字节输入框全部屏蔽。"""
        locked = self.lock_bytes.get()
        for index, entry in enumerate(self.byte_entries):
            if index in SCAN_BYTES:
                entry.configure(state=tk.NORMAL)
                continue
            if locked:
                entry.configure(
                    state=tk.DISABLED,
                    disabledbackground="#e8e8e8",
                    disabledforeground="#999999",
                )
            else:
                entry.configure(state=tk.NORMAL, background="#fff6c8" if index < KEY_BYTES else "white")

    def _build_action_panel(self):
        panel = ttk.Frame(self.root, padding=(8, 6))
        panel.pack(side=tk.TOP, fill=tk.X)

        ttk.Button(panel, text="IMU 开 (66 01 00)", command=lambda: self._apply_frame(DEFAULT_FRAME)).pack(
            side=tk.LEFT
        )
        ttk.Button(
            panel,
            text="IMU 关 (66 02 00)",
            command=lambda: self._apply_frame({0: 0x00, 1: 0x66, 2: 0x02, 3: 0x00}),
        ).pack(side=tk.LEFT, padx=(6, 0))
        ttk.Button(panel, text="全部清零", command=lambda: self._apply_frame({})).pack(
            side=tk.LEFT, padx=(6, 0)
        )
        ttk.Checkbutton(
            panel,
            text="屏蔽扫描范围外的字节",
            variable=self.lock_bytes,
            command=self._toggle_lock,
        ).pack(side=tk.LEFT, padx=(12, 0))
        ttk.Button(panel, text="读 HID 能力", command=self.on_read_caps).pack(
            side=tk.LEFT, padx=(12, 0)
        )

        self.send_button = ttk.Button(panel, text="发送这一帧", command=self.on_send)
        self.send_button.pack(side=tk.LEFT, padx=(16, 0))
        self.write_status = tk.StringVar(value="")
        ttk.Label(panel, textvariable=self.write_status).pack(side=tk.LEFT, padx=(10, 0))

        scan = ttk.Frame(self.root, padding=(8, 0))
        scan.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(scan, text="命令字扫描：起始").pack(side=tk.LEFT)
        self.scan_start = tk.StringVar(value="03")
        tk.Entry(scan, textvariable=self.scan_start, width=4, justify="center").pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(scan, text="结束").pack(side=tk.LEFT)
        self.scan_end = tk.StringVar(value="1F")
        tk.Entry(scan, textvariable=self.scan_end, width=4, justify="center").pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(scan, text="参数").pack(side=tk.LEFT)
        self.scan_arg = tk.StringVar(value="00")
        tk.Entry(scan, textvariable=self.scan_arg, width=4, justify="center").pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(scan, text="间隔(ms)").pack(side=tk.LEFT)
        self.scan_interval = tk.StringVar(value="300")
        tk.Entry(scan, textvariable=self.scan_interval, width=5, justify="center").pack(side=tk.LEFT, padx=(4, 8))
        self.scan_button = ttk.Button(scan, text="开始扫描", command=self.on_scan)
        self.scan_button.pack(side=tk.LEFT)
        self.scan_stop_button = ttk.Button(
            scan, text="停止扫描", command=self.stop_scan, state=tk.DISABLED
        )
        self.scan_stop_button.pack(side=tk.LEFT, padx=(6, 0))

    def _build_log_panel(self):
        panel = ttk.LabelFrame(self.root, text="收发日志", padding=(6, 4))
        panel.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=8)

        # 按钮先靠右摆放，再让日志区填充剩余空间，避免按钮被挤出窗口
        buttons = ttk.Frame(panel)
        buttons.pack(side=tk.RIGHT, fill=tk.Y, padx=(6, 0))
        ttk.Button(buttons, text="清空日志", command=self.clear_log).pack(side=tk.TOP, fill=tk.X)
        ttk.Button(buttons, text="保存日志", command=self.save_log).pack(side=tk.TOP, fill=tk.X, pady=(6, 0))

        self.log_text = tk.Text(panel, height=14, font=("Consolas", 9), state=tk.DISABLED)
        scrollbar = ttk.Scrollbar(panel, orient=tk.VERTICAL, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

    # ---------- 帧编辑 ----------

    def _apply_frame(self, values):
        """把整帧重置为 0，再写入给定的字节映射。"""
        for index, var in enumerate(self.byte_vars):
            var.set("{:02X}".format(values.get(index, 0)))

    def read_frame(self):
        """解析输入框，返回字节数组；有非法值则弹提示并返回 None。"""
        payload = bytearray(HID_COMMAND_LENGTH)
        for index, var in enumerate(self.byte_vars):
            text = var.get().strip().lower().replace("0x", "")
            try:
                value = int(text, 16)
            except ValueError:
                value = -1
            if not 0 <= value <= 0xFF:
                messagebox.showerror(
                    "字节非法", "第 {} 个字节的值 {!r} 不是 00–FF".format(index, var.get())
                )
                return None
            payload[index] = value
        return payload

    # ---------- 连接与读写 ----------

    def on_connect(self):
        dll_path = find_hidapi()
        if not dll_path.is_file():
            messagebox.showerror("连接失败", "找不到 hidapi.dll：{}".format(dll_path))
            return

        try:
            api = HidApi(dll_path)
            api.initialize()
            interfaces = api.enumerate_rayneo()
            if not interfaces:
                api.shutdown()
                messagebox.showerror(
                    "连接失败",
                    "没有找到 RayNeo HID 接口。\n请确认眼镜已插上，且带 DP 视频链路（无视频时固件不回报数据）。",
                )
                return
            device = api.open(interfaces[0])
            if not device:
                api.shutdown()
                messagebox.showerror("连接失败", "HID 接口打开失败")
                return
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            return

        self.api = api
        self.device = device
        self.hid_path = interfaces[0].path
        self.sensor_frames = 0
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._reader, name="RayNeo-Console", daemon=True)
        self.thread.start()

        self.connect_button.configure(state=tk.DISABLED)
        self.disconnect_button.configure(state=tk.NORMAL)
        self.status.set(
            "已连接 {}  {:04X}:{:04X}".format(
                interfaces[0].product or "RayNeo", interfaces[0].vendor_id, interfaces[0].product_id
            )
        )
        self.log("已连接，接口路径 {}".format(interfaces[0].path))

    def _reader(self):
        assembler = PacketAssembler()
        while not self.stop_event.is_set():
            count, raw = self.api.read(self.device, 100)
            if count < 0:
                self.events.put(("error", "hid_read_timeout 返回 {}".format(count)))
                return
            if count == 0:
                continue
            assembler.append(raw)
            for packet in assembler.packets():
                self.events.put(("packet", packet))

    def on_disconnect(self):
        self.stop_scan()
        self.stop_event.set()
        thread = self.thread
        if thread is not None:
            thread.join(timeout=2.0)
        self.thread = None

        if self.api is not None:
            try:
                self.api.close(self.device)
            except Exception:
                pass
            try:
                self.api.shutdown()
            except Exception:
                pass
        self.api = None
        self.device = 0
        self.hid_path = ""

        self.connect_button.configure(state=tk.NORMAL)
        self.disconnect_button.configure(state=tk.DISABLED)
        self.status.set("已断开")
        self.log("已断开")

    # ---------- 发送 ----------

    def on_send(self):
        if not self.device:
            messagebox.showwarning("未连接", "请先点“连接”")
            return
        payload = self.read_frame()
        if payload is None:
            return
        written = write_report(self.api, self.device, payload)
        self.write_status.set("写入 {}".format(written))
        head = " ".join("{:02X}".format(value) for value in payload[:KEY_BYTES])
        self.log("发送 写入={} 头部 {} 整帧 {} 字节".format(written, head, len(payload)))

    def on_read_caps(self):
        """读 HID 能力，确认设备到底有几条报告通道、报告多长。"""
        if not self.device or not self.hid_path:
            messagebox.showwarning("未连接", "请先点“连接”")
            return
        caps = read_hid_caps(self.hid_path)
        if caps is None:
            self.log("读取 HID 能力失败")
            return
        self.log(
            "HID 能力：Usage {:04X} UsagePage {:04X} | 输入 {} 字节 输出 {} 字节 特征 {} 字节 | 输出值项 {}".format(
                caps.Usage,
                caps.UsagePage,
                caps.InputReportByteLength,
                caps.OutputReportByteLength,
                caps.FeatureReportByteLength,
                caps.NumberOutputValueCaps,
            )
        )

    def on_scan(self):
        """按命令字区间逐帧发送，每帧之间留出观察时间。"""
        if not self.device:
            messagebox.showwarning("未连接", "请先点“连接”")
            return
        try:
            start = int(self.scan_start.get().strip().lower().replace("0x", ""), 16)
            end = int(self.scan_end.get().strip().lower().replace("0x", ""), 16)
            arg = int(self.scan_arg.get().strip().lower().replace("0x", ""), 16)
            interval = int(self.scan_interval.get().strip())
        except ValueError:
            messagebox.showerror("参数非法", "扫描参数需要十六进制命令字和十进制间隔")
            return
        if not 0 <= start <= end <= 0xFF or not 0 <= arg <= 0xFF:
            messagebox.showerror("参数非法", "命令字与参数需落在 00–FF，且起始不大于结束")
            return
        if interval < 50:
            messagebox.showerror("参数非法", "间隔至少 50 ms")
            return

        self.scan_interval_ms = interval
        self.scan_arg_value = arg
        self.scan_queue = list(range(start, end + 1))
        self.scan_button.configure(state=tk.DISABLED)
        self.scan_stop_button.configure(state=tk.NORMAL)
        self.log("开始扫描命令字 {:02X}–{:02X}，参数 {:02X}，间隔 {} ms".format(start, end, arg, interval))
        self._scan_step()

    def _scan_step(self):
        self.scan_job = None
        if not self.scan_queue or not self.device:
            self.stop_scan()
            return
        command = self.scan_queue.pop(0)
        payload = bytearray(HID_COMMAND_LENGTH)
        payload[1] = 0x66
        payload[2] = command
        payload[3] = self.scan_arg_value
        written = write_report(self.api, self.device, payload)
        self.log("扫描 命令 {:02X} 参数 {:02X} 写入={}".format(command, self.scan_arg_value, written))
        self.scan_job = self.root.after(self.scan_interval_ms, self._scan_step)

    def stop_scan(self):
        if self.scan_job is not None:
            try:
                self.root.after_cancel(self.scan_job)
            except Exception:
                pass
            self.scan_job = None
        if self.scan_queue:
            self.scan_queue = []
        self.scan_button.configure(state=tk.NORMAL)
        self.scan_stop_button.configure(state=tk.DISABLED)

    # ---------- 回报处理 ----------

    def poll(self):
        if self._closed:
            return
        self._poll_job = None
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == "error":
                    self.log("错误：{}".format(value))
                    self.status.set("读取错误")
                    continue
                self._handle_packet(value)
        except queue.Empty:
            pass

        if self.device:
            self.status.set(
                "已连接，传感器帧 {}".format(self.sensor_frames)
            )
        self._poll_job = self.root.after(POLL_MS, self.poll)

    def _handle_packet(self, packet):
        packet_type = packet[1]
        if packet_type == PACKET_SENSOR:
            # 传感器帧频率很高，只累计数量
            self.sensor_frames += 1
            return
        if packet_type == PACKET_RESPONSE:
            command = packet[8] if len(packet) > 8 else None
            status = packet[9] if len(packet) > 9 else None
            command_text = "{:02X}".format(command) if command is not None else "??"
            status_text = "{:02X}".format(status) if status is not None else "??"
            self.ack_status.set("最近应答：命令 {} 状态 {}".format(command_text, status_text))
            self.log(
                "应答 命令 {} 状态 {} | {}".format(command_text, status_text, packet.hex(" "))
            )
            return
        self.log("其他帧类型 {:02X} | {}".format(packet_type, packet.hex(" ")))

    # ---------- 日志与退出 ----------

    def log(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, "{}  {}\n".format(stamp, text))
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def clear_log(self):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def save_log(self):
        path = filedialog.asksaveasfilename(
            title="保存日志",
            defaultextension=".txt",
            filetypes=[("文本", "*.txt"), ("所有文件", "*.*")],
        )
        if not path:
            return
        with open(path, "w", encoding="utf-8") as stream:
            stream.write(self.log_text.get("1.0", tk.END))
        self.log("日志已保存到 {}".format(path))

    def on_close(self):
        self._closed = True
        if self._poll_job is not None:
            try:
                self.root.after_cancel(self._poll_job)
            except Exception:
                pass
            self._poll_job = None
        self.stop_scan()
        if self.device:
            self.on_disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    HidConsoleApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
