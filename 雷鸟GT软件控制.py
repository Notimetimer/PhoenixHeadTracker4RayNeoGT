#!/usr/bin/env python3
"""RayNeo GT 眼镜控制面板。

只封装已经实测确认可用的命令（依据 rayneo_command_test.csv）：
- 2D / 3D 切换：命令字 0x06 切 3D、0x07 切 2D，均为单向，参数无意义；
- 显示模式：命令字 0x08，参数 0x00 跟头、0x01 固定、0x02 云台；
- 亮度档位：命令字 0x09，参数即档位。实测 0x01–0x04 与 0x05–0x0C 各是一段
  由暗到亮，本程序采用第二段 0x05–0x0C，可用滑条拖动或鼠标滚轮调节。

亮度命令没有 ACK，属于静默命令，界面上以“已发送”日志为准。
3D 模式会把刷新率降到 60 Hz，并且可能重置亮度档位，切换后请重新调亮度。
"""

import ctypes
import tkinter as tk
from tkinter import messagebox, ttk

from rayneo_paths import find_hidapi
from rayneo_sensor_recorder import HID_COMMAND_LENGTH, HidApi

# 实测确认的命令字
COMMAND_TO_3D = 0x06
COMMAND_TO_2D = 0x07
COMMAND_DISPLAY_MODE = 0x08
COMMAND_BRIGHTNESS = 0x09

# 亮度可用档位：取第二段 0x05–0x0C（拖动方向为由暗到亮）
BRIGHTNESS_MIN = 0x05
BRIGHTNESS_MAX = 0x0C
# 滑条停止变化多久后真正下发，避免拖动过程中连发大量帧
BRIGHTNESS_DELAY_MS = 150
# 显示模式名称与参数
DISPLAY_MODES = (("跟头模式", 0x00), ("固定模式", 0x01), ("云台模式", 0x02))


class GlassesControlApp:
    """亮度、2D-3D、显示模式的图形控制面板。"""

    def __init__(self, root):
        self.root = root
        self.api = None
        self.device = 0
        # 亮度下发用的定时器句柄，拖动时不断重置
        self._brightness_job = None
        self._closed = False

        root.title("RayNeo GT 控制面板")
        root.geometry("520x420")
        root.resizable(False, False)

        self._build_toolbar()
        self._build_display_panel()
        self._build_mode_panel()
        self._build_brightness_panel()
        self._build_log_panel()

        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------- 界面构建 ----------

    def _build_toolbar(self):
        toolbar = ttk.Frame(self.root, padding=(10, 8))
        toolbar.pack(side=tk.TOP, fill=tk.X)

        self.connect_button = ttk.Button(toolbar, text="连接", command=self.on_connect)
        self.connect_button.pack(side=tk.LEFT)
        self.disconnect_button = ttk.Button(
            toolbar, text="断开", command=self.on_disconnect, state=tk.DISABLED
        )
        self.disconnect_button.pack(side=tk.LEFT, padx=(6, 0))

        self.status = tk.StringVar(value="未连接")
        ttk.Label(toolbar, textvariable=self.status).pack(side=tk.LEFT, padx=(12, 0))

    def _build_display_panel(self):
        panel = ttk.LabelFrame(self.root, text="2D / 3D", padding=(10, 8))
        panel.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(4, 0))

        ttk.Button(panel, text="切换到 3D", command=self.on_to_3d).pack(side=tk.LEFT)
        ttk.Button(panel, text="切换到 2D", command=self.on_to_2d).pack(side=tk.LEFT, padx=(8, 0))
        ttk.Label(
            panel,
            text="单向切换：3D 会把刷新率降到 60 Hz",
            foreground="#666666",
        ).pack(side=tk.LEFT, padx=(12, 0))

    def _build_mode_panel(self):
        panel = ttk.LabelFrame(self.root, text="显示模式", padding=(10, 8))
        panel.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(8, 0))

        self.display_mode = tk.IntVar(value=DISPLAY_MODES[0][1])
        for text, value in DISPLAY_MODES:
            ttk.Radiobutton(
                panel,
                text=text,
                value=value,
                variable=self.display_mode,
                command=self.on_display_mode,
            ).pack(side=tk.LEFT, padx=(0, 12))

    def _build_brightness_panel(self):
        panel = ttk.LabelFrame(self.root, text="亮度", padding=(10, 8))
        panel.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(8, 0))

        self.brightness_var = tk.IntVar(value=BRIGHTNESS_MIN)
        self.scale = ttk.Scale(
            panel,
            from_=BRIGHTNESS_MIN,
            to=BRIGHTNESS_MAX,
            orient=tk.HORIZONTAL,
            variable=self.brightness_var,
            command=self.on_brightness_change,
        )
        self.scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        # 滚轮调节：滑条和所在面板都绑定，鼠标停在任意位置都能滚
        for widget in (self.scale, panel):
            widget.bind("<MouseWheel>", self.on_brightness_wheel)

        self.brightness_label = tk.StringVar()
        ttk.Label(panel, textvariable=self.brightness_label, width=16).pack(side=tk.LEFT, padx=(10, 0))
        self._update_brightness_label()

    def _build_log_panel(self):
        panel = ttk.LabelFrame(self.root, text="操作日志", padding=(6, 4))
        panel.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=10, pady=(8, 10))

        self.log_text = tk.Text(panel, height=6, font=("Consolas", 9), state=tk.DISABLED)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

    # ---------- 连接与写入 ----------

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
                    "没有找到 RayNeo HID 接口。\n请确认眼镜已插上，并且有 DP 视频链路。",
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
        self.connect_button.configure(state=tk.DISABLED)
        self.disconnect_button.configure(state=tk.NORMAL)
        self.status.set("已连接 {}".format(interfaces[0].product or "RayNeo"))
        self.log("已连接 {:04X}:{:04X}".format(interfaces[0].vendor_id, interfaces[0].product_id))

    def on_disconnect(self):
        if self._brightness_job is not None:
            try:
                self.root.after_cancel(self._brightness_job)
            except Exception:
                pass
            self._brightness_job = None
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
        self.connect_button.configure(state=tk.NORMAL)
        self.disconnect_button.configure(state=tk.DISABLED)
        self.status.set("未连接")
        self.log("已断开")

    def send(self, command, argument=0x00):
        """按协议拼一帧 65 字节命令写入设备，返回写入长度。"""
        if not self.device:
            self.status.set("未连接，先点“连接”")
            return -1
        report = bytearray(HID_COMMAND_LENGTH)
        report[1] = 0x66
        report[2] = command
        report[3] = argument
        buffer = (ctypes.c_ubyte * len(report)).from_buffer_copy(report)
        written = self.api.library.hid_write(self.device, buffer, len(report))
        self.log("发送 {:02X} {:02X} → 写入 {}".format(command, argument, written))
        return written

    # ---------- 功能按钮 ----------

    def on_to_3d(self):
        self.send(COMMAND_TO_3D)

    def on_to_2d(self):
        self.send(COMMAND_TO_2D)

    def on_display_mode(self):
        self.send(COMMAND_DISPLAY_MODE, self.display_mode.get())

    def on_brightness_change(self, _value=None):
        """滑条变化时先更新显示，延迟一小段时间再下发，避免拖动时连发。"""
        self._update_brightness_label()
        if self._brightness_job is not None:
            try:
                self.root.after_cancel(self._brightness_job)
            except Exception:
                pass
        level = int(round(self.brightness_var.get()))
        self._brightness_job = self.root.after(
            BRIGHTNESS_DELAY_MS, lambda: self._apply_brightness(level)
        )

    def _apply_brightness(self, level):
        self._brightness_job = None
        self.send(COMMAND_BRIGHTNESS, level)

    def on_brightness_wheel(self, event):
        """鼠标滚轮一次加减一个档位，到边界后不再变化。"""
        step = 1 if event.delta > 0 else -1
        level = int(round(self.brightness_var.get())) + step
        level = max(BRIGHTNESS_MIN, min(BRIGHTNESS_MAX, level))
        self.brightness_var.set(level)
        self.on_brightness_change()
        return "break"

    def _update_brightness_label(self):
        level = int(round(self.brightness_var.get()))
        self.brightness_label.set("档位 0x{:02X}（{}）".format(level, level))

    # ---------- 日志与退出 ----------

    def log(self, text):
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text + "\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def on_close(self):
        self._closed = True
        if self.device:
            self.on_disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    GlassesControlApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
