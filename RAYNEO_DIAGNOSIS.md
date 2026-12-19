# RayNeo GT 传感器接入诊断与交接

日期：2026-12-19  
目标：把 PhoenixHeadTracker 的传感器来源从 XREAL Air 2 改为 RayNeo GT，最终在 Windows 上获得可用的 Roll / Pitch / Yaw。

## 0. 给下一位 Trae 的优先结论

**最新状态：2026-12-19 15:31 已证实可脱离 VertoXR 独立开启 IMU。第 1～13 节保留历史诊断；若与第 0、12、13、14 节冲突，以第 14 节为准。**

1. 在用户确认 VertoXR 已能真实头部跟踪后，使用新增的 `--passive` 模式录到 **13,957 个真实 `0x65` IMU 样本**，不再处于“只有 ACK、没有传感器帧”的状态。
2. **2026-12-19 15:31 的对照实验证明：眼镜不会自动输出 IMU，但只要发送一次 `66 01 00`，无需 VertoXR、无需任何额外初始化，即可获得完整 IMU 流。**发送 `66 02 00` 后数据流停止。因此“脱离 VertoXR 的初始化序列”这个阻塞已经解决，USBPcap 抓包对本项目的目标不再必要。
3. 被动模式只打开和读取 HID，不发送 IMU 开启或关闭命令；与 VertoXR 同时打开同一 HID 接口也成功过，没有独占冲突或读取错误。
4. 实测全部为 64 字节、`99 65 40` 前缀的报告，约 465 Hz。加速度模长均值 9.7575 m/s²，陀螺仪静止时接近 0，设备时间戳连续，没有 NaN 或无穷大。
5. 三次独立动作已确认主导轴：**Yaw ↔ 原始 gyro Y，Pitch ↔ 原始 gyro X，Roll ↔ 原始 gyro Z**，能量占比分别为 90.61%、98.88%、96.30%。首次向左 Yaw 为 `gyro Y+`，抬头为 `gyro X-`，向左歪头为 `gyro Z+`；这些是原始设备符号，不是最终 OpenTrack 符号。
6. 偏移 48–51 在全部 13,957 帧中都复制偏移 40–43 的时间戳，不能按第三方参考解释为环境光 float32；脚本已改存为 `tick_100us_copy`。
7. 当前 VertoXR 日志没有 `IMU opened`，但真实 HID 样本已经存在。因此不能再把缺少该日志行当作“没有 IMU 数据”的判据。
8. 当前 `python` 是 Python 3.14.6；已从官方 PyPI 安装 matplotlib 3.11.2。清华镜像未返回可用版本，不是 IMU 数据错误。
9. C# 源码仍是原始 XREAL 状态。现在独立启动方式已确认，可以直接实现正式适配器：打开 HID、发送 `66 01 00`、解析 `0x65` 帧、按第 13 节轴向积分姿态、退出时发送 `66 02 00`。

## 1. 当前硬件和软件约束

### 眼镜

- 设备：RayNeo GT。
- Windows 产品字符串：`RayNeo AR Glasses`。
- USB VID/PID：`3941:AF50`。
- HID Usage Page / Usage：`FF00 / 0001`。
- hidapi 的 `interface_number` 为 `-1`；这是 Windows hidapi 未暴露 USB `bInterfaceNumber`，不是连接失败。
- 旧电脑的 HID Path：

```text
\\?\HID#VID_3941&PID_AF50#6&18189565&0&0000#{4d1e55b2-f16f-11cf-88cb-001111000030}
```

HID Path 中的实例部分与电脑和 USB 拓扑有关，换电脑后不要硬编码。

### 当前电脑限制

- 没有显卡到 RayNeo GT 的视频链路。
- VertoXR 虚拟空间屏幕因此无法开启。
- 用户无法通过 Game Mode 启动跟踪。
- USB HID 可以打开、写入和接收 ACK。
- 如需插拔眼镜，必须先通知用户；本轮诊断没有要求插拔。

### 原电脑环境

- Windows x64。
- Python 3.12.x，脚本也通过了 Python 3.8 语法规则解析。
- matplotlib 3.10.8。
- VertoXR 0.2.17+25。
- VertoXR 安装目录：`F:\Program Files\verto_xr\`。
- VertoXR 后端：`F:\Program Files\verto_xr\binaries\uni_ar_space.exe`。
- VertoXR 日志：`C:\Users\LYH\AppData\Local\verto_xr\logs\`。
- VertoXR 配置：`C:\Users\LYH\AppData\Roaming\verto_xr\storage\`。

这些用户目录和安装盘符只适用于原电脑。

## 2. 当前文件系统实况

### 已存在且可使用

- [rayneo_sensor_recorder.py](rayneo_sensor_recorder.py)：独立 Python 诊断和录制工具。
- [recordings](recordings)：三次 30 秒录制的原始报告和解析样本 CSV。
- `PhoenixHeadTracker/bin/x64/Release/hidapi.dll`：Python 脚本通过 `ctypes` 加载它。
- `PhoenixHeadTracker/bin/x64/Release/AirAPI_Windows.dll`：原 XREAL 接口。
- `PhoenixHeadTracker/bin/x64/Release/PhoenixHeadTracker.exe`：原项目可执行文件。

### 当前 C# 源码仍是原始 XREAL 状态

磁盘复核结果：

- [Form1.cs](PhoenixHeadTracker/Form1.cs) 仍通过 `DllImport("AirAPI_Windows")` 调用 `StartConnection()` 和 `GetEuler()`。
- [PhoenixHeadTracker.csproj](PhoenixHeadTracker/PhoenixHeadTracker.csproj) 没有 RayNeo 适配器条目。
- `PhoenixHeadTracker/RayNeoSensor.cs` 当前不存在。

此前对话中出现过“已新增 RayNeoSensor.cs、已修改 Form1”的总结，但与当前文件系统不一致。**交接和后续修改必须以磁盘实况为准，不要假设 C# 适配已经落地。**

本轮后续诊断只新增和修改了 Python 脚本，没有继续修改 C# 或重新构建 exe。

## 3. Python 录制脚本

### 仅枚举接口

在项目根目录运行：

```bash
python rayneo_sensor_recorder.py --list-only
```

此模式只枚举并尝试打开/关闭 HID，不发送 IMU 开启命令，不启动录制。

原电脑输出结论：只发现一个 RayNeo HID 接口，打开成功。

### 默认 30 秒主动录制

```bash
python rayneo_sensor_recorder.py
```

默认行为：

1. 枚举 RayNeo HID。
2. 打开所有匹配接口。
3. 发送 IMU 开启命令。
4. 后台线程读取 30 秒。
5. 自动发送 IMU 关闭命令并关闭 HID。
6. 在 `recordings` 下生成两个 CSV。
7. 有 IMU 样本时绘制加速度、陀螺仪和加速度模长；没有样本时绘制实际收到的数据包类型。

可指定时长和输出目录：

```bash
python rayneo_sensor_recorder.py --duration 30 --output-dir recordings
```

脚本不生成 PNG，使用 matplotlib 交互窗口。

### 被动模式（2026-12-19 已实现并实测）

在 VertoXR 已完成初始化并正常跟踪时运行：

```bash
python rayneo_sensor_recorder.py --passive
```

- 只打开和读取 HID，不发送 `66 01 00` 或 `66 02 00`。
- 被动录制前不再额外预打开/关闭一次设备，统一由录制函数打开。
- 默认主动录制行为保持不变；不要在 VertoXR 正常跟踪时混用主动模式。
- 本次实测 Python 与 VertoXR 可以同时打开同一 HID 接口，并取得持续 IMU 数据。
- 如果其他电脑上被动打开失败，应改用 USBPcap，不要强行重复打开设备。
- 已通过模拟 API 验证被动路径写入命令列表为空，默认主动路径仍发送开启和关闭命令；合成帧与真实捕获帧解析回归均通过。
- 最后一次通过受限工具宿主运行时，CSV 写入成功后出现过宿主文件权限提示；此前交互绘图已实际弹出。新电脑可先用普通终端运行，必要时把 `MPLCONFIGDIR` 指向可写目录。该提示不是 IMU 数据错误。

### 已完成的脚本自测

- Python 3.12 编译通过。
- 按 Python 3.8 语法规则解析通过。
- 真实 HID 枚举和打开成功。
- 合成帧验证通过：错误前缀后的帧头重同步、拆包、粘包、IEEE 754 正负数、小端时间戳和 NaN 拒绝。
- 有样本和无样本两条绘图分支均用后台 Agg 做过逻辑测试。
- 合成测试只能证明代码路径，不证明 RayNeo GT 的真实协议字段已经得到硬件验证。

## 4. 当前协议参考与实现

这些偏移来自第三方 RayNeo 协议参考，**尚未由本项目捕获到真实 GT IMU 帧来最终确认**。

### HID 写入

- hidapi 写缓冲长度：65 字节。
- 索引 0 保留为 Report ID `0`。
- 实际协议内容从索引 1 开始。
- IMU 开启：协议内容 `66 01 00`。
- IMU 关闭：协议内容 `66 02 00`。

### 读取和组帧

- 帧头：`0x99`。
- 传感器类型：`0x65`。
- 命令应答类型：`0xC8`。
- 不假设帧永远位于 HID 缓冲区索引 0；先查找 `0x99`，兼容可能的 Report ID 前缀。
- 检查类型、长度和完整帧，支持拆包与粘包。

### 传感器字段参考

| 字段 | 字节偏移 | 类型 | 参考单位 |
|---|---:|---|---|
| 加速度 X/Y/Z | 4 / 8 / 12 | 小端 IEEE 754 float32 | m/s² |
| 陀螺仪 X/Y/Z | 16 / 20 / 24 | 小端 IEEE 754 float32 | °/s |
| 温度 | 28 | 小端 float32 | °C |
| 磁力计 X/Y | 32 / 36 | 小端 float32 | 未验证 |
| 时间戳 | 40 | 小端 uint32 | 参考为 100 μs/tick |
| 接近状态 | 44 | 小端 float32 | 未验证 |
| 时间戳副本 | 48 | 小端 uint32 | 本次 GT 全部样本均等于偏移 40 的时间戳；不是环境光 float32 |
| 磁力计 Z | 52 | 小端 float32 | 未验证 |

Python 使用 `struct.unpack_from("<f", ...)` 和 `struct.unpack_from("<I", ...)`，不是结构体内存强转。

若以后收到数据，先检查：

- 静止时加速度合成模长是否接近 9.81 m/s²。
- 静止时陀螺仪是否接近 0。
- 时间戳是否单调并正确处理回绕。
- 是否出现 NaN、无穷大或明显不合理数量级。
- 再分别验证 Yaw、Pitch、Roll 的轴向和符号。

## 5. 三次 30 秒录制的实际结果

所有录制都只有 64 字节 ACK，没有传感器样本。

### 104930

- [原始报告](recordings/rayneo_20261219_104930_reports.csv)
- [样本 CSV](recordings/rayneo_20261219_104930_samples.csv)
- ACK 时间：约 0.001509 秒。

### 110912

- [原始报告](recordings/rayneo_20261219_110912_reports.csv)
- [样本 CSV](recordings/rayneo_20261219_110912_samples.csv)
- ACK 时间：约 0.024053 秒。

### 115306：模拟 VertoXR Activate + StartCalibration 后并行录制

- [原始报告](recordings/rayneo_20261219_115306_reports.csv)
- [样本 CSV](recordings/rayneo_20261219_115306_samples.csv)
- 原始报告数：1。
- ACK 数：1。
- IMU 样本数：0。
- HID 读取错误：无。

### 共同 ACK 内容

```text
99 c8 40 00 00 00 00 00 01 00 00 00 00 00 00 00 ... 00
```

按当前第三方协议参考：

- `99 C8`：命令应答。
- 字节 8 为命令 `01`，对应 IMU 开启。
- 字节 9 为 `00`，参考实现将其视为成功状态。

重要结论：原始报告 CSV 在组帧和 IEEE 754 解析之前记录所有 HID 报告。因此“没有 IMU 数据”不是解析器把 `0x65` 帧过滤掉了；设备在这段测试里确实没有向该 HID 接口发出其他报告。

## 6. 第三方 SDK 和官方 API 调研

### 非官方 RayNeoSDK

仓库：`verncat/RayNeo-Air-3S-Pro-OpenVR`。

- 构建目录包含 `RayNeoSDK.dll` 和 `libusb-1.0.dll`。
- README 声称支持 GT。
- 已用自动接口模式做过运行测试。
- 结果与当前 hidapi 脚本相同：只有 IMU 开启 ACK，没有传感器数据。
- 因此“单纯换成这个非官方 SDK”没有解决问题。

### 官方 API

公开资料核查结果：

- RayNeo Park 当前公开 SDK 面向 RayNeo iO，使用 TypeScript。
- RayNeo GT 官方支持页提供产品、App 和按键说明，没有公开 Windows IMU API。
- 官方 Windows 指南描述显示连接和空间模式，没有公开 USB 传感器接口。

准确表述应是：**没有找到公开的适用 API**，不能据此断言厂商内部不存在 SDK。若后续能联系雷鸟，应直接询问 Windows x64 的 RayNeo GT USB IMU SDK、协议文档或开发支持。

## 7. VertoXR 文件和协议分析结果

### 已确认的组件

VertoXR 0.2.17+25 安装目录中：

- `rust_lib_vertoxr.dll`：主程序 Rust 组件。
- `binaries/uni_ar_space.exe`：AR 后端，包含 RayNeo 驱动。
- `binaries/glasses.dll`：主要是 VITURE 相关 `xr_device_provider_*` 导出，不应误认为 RayNeo GT 的直接入口。
- `binaries/libusb-1.0.dll`：存在，但 RayNeo 代码路径同时明确包含 Rust `hidapi-2.6.1`。

`uni_ar_space.exe` 中包含：

```text
rust_libs\ar_drivers\src\rayneo\mod.rs
Rayneo read error:
ar_drivers::rayneo
RayNeo GT
RayNeo GT MAX
IMU opened
```

这表明 VertoXR 使用了带 RayNeo 扩展的私有 ar-drivers 版本。公开 `badicsalex/ar-drivers-rs` 和公开 `rohitsangwan01/Verto_XR` 仓库没有找到这份 RayNeo 驱动源码。

VertoXR 0.2.11 更新记录明确提到改善新固件下 RayNeo GT 的 Windows 检测，因此新固件适配是已有事实，但具体实现未公开。

### 后端命令行

已实际读取到的帮助：

```text
uni_ar_space.exe [OPTIONS] [COMMAND]

Commands:
  osd-controls
  mouse
  udp
  web-socket
  monado

Options:
  --connect-ui
  --ar-device-type <AR_DEVICE_TYPE>
  --imu-filter <IMU_FILTER>
  ...
```

`mouse` 支持：

```text
--sensitivity <SENSITIVITY>
--use-hid-driver <true|false>
--invert <true|false>
```

`udp` 默认目标为 `127.0.0.1:4242`，测试中为避免与项目冲突使用过 `4243`。

### 不使用 UI 直接启动后端

以下两种方式都试过：

```bash
uni_ar_space.exe --ar-device-type rayneo --imu-filter plain udp --host 127.0.0.1 --port 4243
```

```bash
uni_ar_space.exe --ar-device-type rayneo --imu-filter plain mouse --sensitivity 0 --use-hid-driver false
```

共同结果：

- 能识别并加载 `RayNeo GT` 配置。
- 日志出现 `Socket is not connected, adding message to pending messages`。
- 没有出现 `IMU opened`。
- 没有启动传感器输出。

`--connect-ui` 在没有本地控制管道时失败：

```text
Attempting to connect to UI socket...
Failed to connect to socket: Os { code: 2, kind: NotFound }
```

后端 CLI 的 `c` 能输出：

```text
Received CLI command: Calibrate
Sending fusion command: StartCalibration
```

但仍没有 `IMU opened`。

### 本地命名管道

控制管道名称：

```text
\\.\pipe\vertoxr.sock
```

实现库：`interprocess 2.2.3`，Windows named pipe。

通过临时创建 `vertoxr.sock` 并启动带 `--connect-ui` 的后端，成功收到逐行 JSON：

```json
{"GlassesFusionEvent":{"GlassConnected":"RayNeo GT"}}
{"GlassesFusionEvent":{"SupportedGlassSettings":[["DisplayMode",null]]}}
{"GlassesFusionEvent":{"GlassSetting":{"DisplayMode":"Normal"}}}
{"GlassesFusionEvent":{"Calibrated":false}}
```

这证明不需要显卡到眼镜的视频链路，后端也能通过 USB 识别 GT。

### UI 到后端的命令格式

单元命令可以直接写成 JSON 字符串：

```json
"StartCalibration"
```

后端确认：

```text
Got message: StartCalibration
Server requested calibration
Sending fusion command: StartCalibration
```

`Activate` 不是单元 variant，而是携带 `RenderingWindow` 的 newtype variant。

最终通过解析的错误信息恢复出的可用对象如下：

```json
{
  "Activate": {
    "id": 65537,
    "name": "DISPLAY1",
    "friendly_name": "Generic PnP Monitor",
    "x": 0,
    "y": 0,
    "width": 1920,
    "height": 1080,
    "scale_factor": 1.0,
    "window_type": {
      "Display": {
        "rotation": 0.0,
        "refresh_rate": 60.0,
        "is_primary": true
      }
    },
    "properties": {
      "enabled": false,
      "capture_resolution": "R720p",
      "capture_fps": "F30"
    },
    "pipewire_node_id": null
  }
}
```

字段类型要点：

- `id`：`u32`。
- `x/y/width/height`：`i32`。
- `scale_factor`：浮点。
- `capture_resolution` 可用 `R720p`。
- `capture_fps` 是枚举字符串，可用值为 `F30`、`F60`、`F75`、`F90`、`F120`。
- `properties.enabled: false` 表示测试中没有主动启用屏幕捕获。

后端最终接受：

```text
Got message: Activate(RenderingWindow { ... })
Got message: StartCalibration
Server requested calibration
```

占位显示 ID `0` 和主程序日志中的实际显示 ID `65537` 都测试过。两者都没有进一步出现 `IMU opened`，随后并行 30 秒录制仍只有 ACK。

### 管道测试的实现注意事项

- 后端标准输入如果直接是 EOF，会反复输出 `Unknown command`；测试时应保持 `stdin` 管道打开。
- Python 字符串中 `\v` 会变成垂直制表符。构造 `\\.\pipe\vertoxr.sock` 时必须正确处理反斜杠。
- 阻塞 `ctypes` 管道读写在同一测试中发生过卡死。
- 改用 .NET `NamedPipeServerStream` 异步模式后，能够向后端写入并被解析。
- .NET 模拟服务器测试中，后端向服务器回写事件时出现 `WriteZero`；初始 Python 只读管道则成功收到事件。因此若下一台电脑继续此路线，应先修正双向异步管道的事件回读，不要假设模拟 UI 已完整实现。
- 模拟 UI 只实现了命令接受和有限事件观察，不等于完整 VertoXR UI 状态机。

## 8. VertoXR 配置状态

`glasses_state_rayneo_gt.json` 中：

```json
"pause_3dof": false
```

并且：

```json
"has_completed_imu_onboarding": false
```

曾提出“备份后临时把 `has_completed_imu_onboarding` 改为 `true`”的实验，但用户选择交接，因此：

- **该修改没有执行。**
- 没有改动这个配置标志。
- 后续若在另一台电脑尝试，必须先备份并获得用户确认；无效时恢复。

后端启动时生成或读取过默认的 GT 校准和状态文件。当前 `calibration_data_rayneo_gt.json` 仍是全零偏置、单位四元数的默认内容，不能视为完成了真实校准。

## 9. 已排除或不应重复的方向

1. **不要再说必须先切到 Pinned。** 用户已明确指出实际 VertoXR 使用锁定/跟头模式，Pinned 假设不成立。
2. **不要把虚拟空间屏幕作为 USB 传感器读取的必要条件。** 当前电脑无视频链路，且后端通过模拟管道也能上报 `GlassConnected`。
3. **不要重复怀疑帧头查找或 IEEE 754 解析导致数据丢失。** 原始 HID 报告层已经证明只有 ACK。
4. **不要反复运行完全相同的主动 30 秒录制。** 三次结果一致，除非设备初始化条件发生变化。
5. **不要默认改用非官方 RayNeoSDK 就能解决。** 已实测同样无 IMU 数据。
6. **不要把 `glasses.dll` 当作 RayNeo 专用 API。** 其导出和字符串主要指向 VITURE。
7. **不要认为 `Activate` 被接受就代表 IMU 已启动。** 实测不是。
8. **不要认为 CLI `c` 被接受就代表校准已执行。** 没有 `IMU opened` 或真实校准数据。
9. **不要继续使用不完整的模拟 UI 反复试窗口参数。** 占位和真实显示 ID 都没有启动 IMU。
10. **不要直接修改 exe 或继续调 C# 姿态滤波。** 先取得真实原始传感器流。

## 10. 下一台电脑的建议执行顺序

### 第一步：确认新电脑上的设备和脚本环境

```bash
python --version
python -m pip install matplotlib
python rayneo_sensor_recorder.py --list-only
```

确认：

- Python 与 `hidapi.dll` 都是 x64。
- 能发现 RayNeo GT。
- 记录新的 VID/PID、产品字符串和 HID Path。

### 第二步：若初始化条件没变，只主动录制一次

```bash
python rayneo_sensor_recorder.py
```

若仍只有一个 ACK，停止重复主动测试。

### 第三步：优先获得真实工作基准

在另一台电脑上，如果硬件和显示条件使 VertoXR 能真正进入头部跟踪：

1. 确认头部运动会改变 VertoXR 输出，而不只是程序识别设备。
2. 检查日志是否出现 `IMU opened`。
3. 保持该状态。
4. 先给 Python 脚本增加 `--passive`，只读 HID，不写 IMU 命令。
5. 被动录制 30 秒，检查是否能收到 `0x65` 或其他持续报告。

### 第四步：若 HID 被独占或仍读不到，使用 USBPcap

经用户同意后安装抓包组件，抓取 VertoXR 初始化前后与 `VID_3941&PID_AF50` 相关的 USB 通信，重点比较：

- 是否仍是同一个 HID 接口。
- 是否有额外的版本查询、固件查询或初始化命令。
- 实际 IMU 开启写包是否仍为 `66 01 00`。
- 是否使用中断传输、控制传输或其他 USB 接口。
- 传感器报告是否仍为 64 字节、`99 65` 格式。

只有拿到这个工作序列后，才应修改项目的正式传感器适配器。

### 可选但未验证的实验

- 在备份和明确授权后，尝试 VertoXR 的 `has_completed_imu_onboarding = true`。
- 修正模拟 UI 的双向异步命名管道，并继续恢复缺失的状态机。
- 联系 VertoXR 作者，询问私有 `ar_drivers::rayneo` 的 GT 初始化流程。
- 联系雷鸟获取未公开的 Windows x64 GT SDK 或协议。

## 11. 参考资料

- RayNeo GT / Air 3S Pro 非官方 SDK：<https://github.com/verncat/RayNeo-Air-3S-Pro-OpenVR>
- RayNeo 数据包与姿态滤波参考：<https://github.com/informalTechCode/RayNeo-Air-Series-3DoF-Scaffold>
- RayNeo Park 官方开发指南：<https://open.rayneo.cn/portal/guide/index.html>
- RayNeo GT 官方支持：<https://eu.rayneo.com/pages/support-rayneo-gt-series-ar-glasses>
- RayNeo Windows 官方连接指南：<https://www.rayneo.com/en-ca/blogs/news/smart-glasses-external-display-windows-pc>
- VertoXR 文档：<https://docs.vertoxr.com/>
- VertoXR 0.2.11 新固件检测更新：<https://docs.vertoxr.com/changelog/0211/>
- VertoXR Game Mode 文档：<https://docs.vertoxr.com/docs/getting-started/>
- VertoXR 公开仓库：<https://github.com/rohitsangwan01/Verto_XR>
- ar-drivers 上游：<https://github.com/badicsalex/ar-drivers-rs>

## 12. 2026-12-19 12:11 被动读取突破

### 录制条件与文件

- 用户确认 VertoXR 已能真实头部跟踪，转动眼镜会改变输出。
- `vertoxr` 和 `uni_ar_space` 进程均在运行，后端日志已识别 `RayNeo GT`。
- 执行 `python rayneo_sensor_recorder.py --passive --duration 30`，没有发送任何 IMU 开启或关闭命令。
- [原始报告 CSV](recordings/rayneo_20261219_121107_reports.csv)
- [解析样本 CSV](recordings/rayneo_20261219_121107_samples.csv)
- 原始报告数：13,957。
- `0x65` IMU 样本数：13,957。
- ACK 数：0。
- HID 读取错误：无。

### 实测统计

| 项目 | 结果 |
|---|---:|
| 主机侧录制跨度 | 30.000857 秒 |
| 主机侧平均样本率 | 465.187 Hz |
| 设备时间戳跨度 | 30.004 秒 |
| 设备时间戳平均样本率 | 465.138 Hz |
| 时间戳相邻增量 | 21 或 22 tick，无零增量、回绕或乱序 |
| 加速度模长均值 | 9.757529 m/s² |
| 加速度模长范围 | 9.752228～9.761989 m/s² |
| 陀螺仪 X 均值 / 范围 | 0.3203 °/s / 0.14～0.49 °/s |
| 陀螺仪 Y 均值 / 范围 | 0.1453 °/s / -0.07～0.35 °/s |
| 陀螺仪 Z 均值 / 范围 | 0.1069 °/s / 0～0.21 °/s |
| 温度范围 | 25.3711～25.5273 °C |
| 非有限数值 | 0 |

这些结果支持以下字段解释：

- 偏移 4 / 8 / 12 的加速度 float32 和 m/s² 数量级合理，静止模长接近 9.81 m/s²。
- 偏移 16 / 20 / 24 的陀螺仪 float32 和 °/s 数量级合理，静止读数接近 0，分辨率表现为约 0.07 °/s。
- 偏移 28 的温度 float32 合理。
- 偏移 40 的小端 uint32 时间戳与 100 μs/tick 完全一致，应优先用于样本时间和姿态积分，而不是可能成批到达的主机读取时间。
- 偏移 32 / 36 / 52 的磁力计 float32 数值连续，但单位和轴向仍未验证。
- 偏移 44 的四个字节本次全为零，不能据此确认接近状态语义。
- 偏移 48–51 在全部样本中都与偏移 40–43 完全相同，应以 uint32 时间戳副本记录；旧脚本输出的 `light` 列因此不是有效环境光测量。
- 偏移 56–63 本次全为零。

### 脚本和环境变化

- [rayneo_sensor_recorder.py](rayneo_sensor_recorder.py) 新增 `--passive`，跳过开始和结束的 IMU 写命令。
- 被动录制跳过枚举后的预打开/关闭；`--list-only` 和默认主动模式原行为不变。
- 模拟 API 验证：被动写入列表为 `[]`，主动写入列表为 `[1, 2]`。
- 合成拆包、粘包、浮点和时间戳解析，以及真实帧解析回归均通过。
- 录制首次结束时仅绘图阶段报错：当前 Python 3.14.6 没有 matplotlib；两个 CSV 已成功保存，数据未丢失。
- 清华镜像未返回 matplotlib 可用版本，随后从官方 PyPI 成功安装 matplotlib 3.11.2。

### 尚未完成与下一步

1. 本次加速度三轴和陀螺仪读数几乎不变，只能作为静止基准，不能验证运动轴向、符号、零偏变化或漂移。
2. 做一次 30 秒受控被动录制：分别执行纯 Yaw、纯 Pitch、纯 Roll，并记录动作顺序，再决定轴向映射。
3. 当前只证明“VertoXR 初始化后可被动共享读取”，还不知道脱离 VertoXR 独立启动 IMU 所需的完整初始化序列。
4. 经用户同意后使用 USBPcap 抓取 VertoXR 启动前后的 `VID_3941&PID_AF50` 通信，比较初始化命令和传输类型。
5. 在轴向和独立初始化序列明确之前，不实现正式 C# 适配器，不调整姿态滤波。

## 13. 2026-12-19 单轴动作标定

### 混合动作录制不作标定依据

12:47 的 [样本 CSV](recordings/rayneo_20261219_124711_samples.csv) 中，0～11 秒出现大幅多轴混合运动，11～30 秒基本静止，与事先约定的“静止—Yaw—Pitch—Roll—静止”时间窗口不一致。因此该文件保留作原始记录，**不用于判断任何轴向或符号**。

随后改成三次独立的 8 秒被动录制，每次由用户单独确认后只做一个动作。三次均无 HID 读取错误，样本数分别为 3,723、3,724、3,724。

### 三次有效文件和主导轴

| 动作 | 样本 CSV | gyro X 能量 | gyro Y 能量 | gyro Z 能量 | 结论 |
|---|---|---:|---:|---:|---|
| Yaw：向左→向右 | [131554](recordings/rayneo_20261219_131554_samples.csv) | 0.35% | **90.61%** | 9.04% | Yaw 主导原始 gyro Y |
| Pitch：抬头→低头 | [131643](recordings/rayneo_20261219_131643_samples.csv) | **98.88%** | 0.48% | 0.64% | Pitch 主导原始 gyro X |
| Roll：向左歪头→向右歪头 | [131729](recordings/rayneo_20261219_131729_samples.csv) | 2.26% | 1.45% | **96.30%** | Roll 主导原始 gyro Z |

对应原始报告：

- [Yaw 原始报告](recordings/rayneo_20261219_131554_reports.csv)
- [Pitch 原始报告](recordings/rayneo_20261219_131643_reports.csv)
- [Roll 原始报告](recordings/rayneo_20261219_131729_reports.csv)

陀螺仪 RMS（X/Y/Z，°/s）：

- Yaw：2.771 / 44.636 / 14.099。
- Pitch：51.670 / 3.614 / 4.150。
- Roll：6.476 / 5.185 / 42.296。

### 首次动作方向符号

按用户实际执行的“向左→向右”“抬头→低头”“向左歪头→向右歪头”顺序，首个 0.5 秒的主轴均值为：

| 首次动作 | 原始主轴均值 | 后续反向动作 | 原始观察 |
|---|---:|---|---|
| 向左 Yaw | `gyro Y = +26.852 °/s` | 向右转为负 | 左 Yaw ↔ `gyro Y+` |
| 抬头 Pitch | `gyro X = -41.161 °/s` | 低头转为正 | 抬头 ↔ `gyro X-` |
| 向左歪头 Roll | `gyro Z = +46.517 °/s` | 向右歪头转为负 | 左 Roll ↔ `gyro Z+` |

这些符号只描述原始设备输出与本次动作的关系。要在 PhoenixHeadTracker / OpenTrack 中使用，仍需根据该项目现有欧拉角约定决定最终符号，不能直接把上表当成最终 GUI 方向。

### 当前剩余阻塞

- 已验证真实样本、主要字段、样本率、原始主导轴和动作符号。
- 尚未验证长期零偏、漂移和姿态滤波；应在正式适配器落地后单独评估。
- 脱离 VertoXR 的启动方式已在第 14 节解决：发送一次 `66 01 00` 即可，无需额外初始化序列。

### USBPcap 安装现状（重启后仍不可用）

- 已安装 USBPcap 1.5.4.0，安装包数字签名验证为 `Valid`，签发者为 Tomasz Moś（desowin）。
- 安装目录：`C:\Program Files\USBPcap\`，含 `USBPcapCMD.exe`。
- 服务 `USBPcap` 状态 `Running`，启动类型 `Manual`。
- USB 类过滤器已注册：`UpperFilters = hrdevmon, USBPcap`。
- 已执行 `USBPcapCMD.exe -I` 写入 USB 3.0 所需的 `NonStandardHWIDs` 键。
- 系统为 Windows 10 专业版 19045，在 USBPcap 声明支持范围内。
- **重启电脑后 `\\.\USBPcap1` 到 `\\.\USBPcap12` 仍全部返回 `err=2`**，说明过滤器没有成功挂到 USB 设备栈。
- 运行中的第三方过滤器 `hrdevmon` 排在 `USBPcap` 之前，是当前最可疑的冲突来源；未做进一步驱动层修改。
- 自动重启 PCI USB 主控制器被工具安全策略拦截，未执行。
- Wireshark 未安装：官方镜像下载速度约 20 KB/s，多次尝试未完成，已放弃。
- 结论：**本机 USBPcap 路线不可用，但因第 14 节已证明不需要抓包，不再继续排查驱动冲突。**

## 14. 2026-12-19 15:31 脱离 VertoXR 独立开启成功

### 实验条件

重启电脑后完成以下对照，全程不使用 VertoXR 后端：

1. 用户完全退出 VertoXR，并拔插眼镜 USB-C 重新上电。
2. 纯被动读取 10 秒：不发送任何写命令。
3. 主动模式 10 秒：仅发送 `66 01 00`。
4. 再次纯被动读取 5 秒：验证关闭命令是否生效。

### 实测结果

| 步骤 | 条件 | 原始报告 | IMU 样本 |
|---|---|---:|---:|
| [153130](recordings/rayneo_20261219_153130_reports.csv) | 重新上电后无任何进程，纯被动 | 0 | 0 |
| [153148](recordings/rayneo_20261219_153148_reports.csv) | 仅发送 `66 01 00` | 4,654 | 4,653 |
| [153203](recordings/rayneo_20261219_153203_reports.csv) | 关闭命令后纯被动 | 0 | 0 |

主动录制质量：

- 时长 10.0016 秒，平均 465.13 Hz。
- 设备时间戳相邻增量为 21 或 22 tick，连续无回绕。
- 加速度模长均值 9.83145 m/s²。
- 陀螺仪静止读数约 0.32 / 0.16 / 0.10 °/s，标准差均小于 0.07 °/s。
- 原始报告 4,654 个，其中 ACK 1 个，其余全部为 `99 65 40` 传感器帧。

### 结论

1. **RayNeo GT 不会在上电后自动输出 IMU。**重新上电且无进程时，10 秒内 0 个报告。
2. **只需一次 `66 01 00` 即可启动完整 IMU 流，不需要 VertoXR，不需要额外初始化命令。**
3. **`66 02 00` 能停止数据流**：关闭后被动读取重新变为 0。
4. 15:01 和 15:29 在“后端未运行”时仍有数据，是因为设备处于之前被开启的粘滞状态，直到关闭命令或重新上电才复位。
5. 因此本项目不需要 USBPcap 抓包，也不需要复刻 VertoXR 的私有 `ar_drivers::rayneo` 初始化流程。

### 对正式适配器的直接结论

C# 适配器所需的最小实现路径已经明确：

1. 用 `hidapi` 按 VID `0x3941` / PID `0xAF50` 且 Usage Page `0xFF00` 枚举并打开设备。
2. 写入 65 字节报告，索引 0 为 Report ID `0`，索引 1–3 为 `66 01 00`。
3. 用 `hid_read_timeout` 连续读取，按 `0x99` 帧头、类型 `0x65`、长度 `0x40` 组帧，处理拆包与粘包。
4. 用偏移 4/8/12 的加速度与 16/20/24 的陀螺仪做姿态积分，样本时间使用偏移 40 的 uint32 tick（100 μs/tick）。
5. 原始轴映射：`Pitch → gyro X`，`Yaw → gyro Y`，`Roll → gyro Z`；首次动作符号为左 Yaw `Y+`、抬头 `X-`、左 Roll `Z+`。
6. 退出时写入 `66 02 00`，并关闭 HID 句柄。
7. 结构体布局必须显式指定 `Pack = 1`，不能依赖默认对齐。

## 15. 2026-12-19 最小 C# 适配器落地

### 改动内容

1. 新增 [RayNeoSensor.cs](PhoenixHeadTracker/RayNeoSensor.cs)：RayNeo GT 的 HID 适配器。
   - 用 `hidapi.dll` 枚举 VID `0x3941` / PID `0xAF50`，优先匹配 Usage Page `0xFF00`。
   - `Start()` 写入 65 字节报告开启 IMU，启动后台读取线程。
   - 按 `0x99` + `0x65` + `0x40` 组帧，支持拆包、粘包和错误前缀重同步。
   - 用偏移 40 的 uint32 tick 计算 dt，积分陀螺仪得到欧拉角。
   - 静止时慢速更新零偏并扣除，抑制漂移。
   - `GetEuler()` 返回 `[Roll, Pitch, Yaw]`，与原项目 `arr` 下标一致。
   - `Stop()` 停线程、写 `66 02 00`、关闭句柄。
2. [PhoenixHeadTracker.csproj](PhoenixHeadTracker/PhoenixHeadTracker.csproj)：加入 `RayNeoSensor.cs` 编译项。
3. [Form1.cs](PhoenixHeadTracker/Form1.cs)：
   - 删除 `AirAPI_Windows` 的 `StartConnection`、`StopConnection`、`GetEuler` 三个 `DllImport`。
   - `timer1_Tick` 改为从 `RayNeoSensor.GetEuler()` 取角度，其余逻辑不变。
   - `button2_Click` 改为调用 `rayneoSensor.Start()`，返回值语义仍为 1 表示成功。
   - 新增 `OnFormClosing`，退出时停止读取并关闭 IMU。

### 构建说明

- 本机只安装了到 v4.7 的 .NET Framework 引用程序集，项目目标为 v4.7.2，直接构建会报 `MSB3644`。
- 本次用命令行覆盖目标框架完成编译验证：

```bash
MSBuild.exe PhoenixHeadTracker.sln -p:Configuration=Release -p:Platform=x64 -p:TargetFrameworkVersion=v4.7
```

- 产物：`PhoenixHeadTracker/bin/x64/Release/PhoenixHeadTracker.exe`。
- 仅出现原有的未使用字段警告，没有新增编译错误。
- 若要在 Visual Studio 内正常构建，需安装 .NET Framework 4.7.2 开发人员工具包，或把项目目标改为 v4.7。

### 独立验证

用临时控制台程序直接引用同一个 `RayNeoSensor.cs` 运行，未修改项目代码：

- `Start()` 返回 true，`IsRunning` 为 true，`LastError` 为空。
- 30 秒内解析 14,198 次读取、14,197 帧、14,196 帧参与积分，约 470 帧/秒。
- 静止时角度稳定在 ±0.05° 以内。
- 实际转动眼镜时：峰值角速度 128 °/s，Pitch 达到 -96.27° 和 +73.41°，Roll 达到 +107.54° 和 -69.03°，Yaw 达到 +91.86° 和 -52.31°。
- `Stop()` 后 `IsRunning` 变为 false，随后纯被动读取为 0，确认关闭命令生效。

### 当前限制

- 这是最小版本：只有陀螺仪积分，未做加速度计重力校正，因此长时间使用会漂移，俯仰和横滚在大角度下不绝对准确。
- 零偏只在三轴都小于 1 °/s 时缓慢更新，快速连续运动时不会更新。
- 尚未验证 GUI 内的原始角度显示与 OpenTrack 输出方向是否符合实际使用习惯。
- 未做设备热插拔重连；重新插拔后需要重新点击连接。

### 零偏校准接口（2026-12-19 16:30）

- `Start()` 后自动进入校准：按设备时间戳累计 **5 秒**静止样本取平均作为零偏，与界面红字提示一致，期间角度保持 0。
- 校准期间若角速度标准差超过 1.5 °/s，判定为设备在动，自动丢弃并重新计满 5 秒。
- 零偏跟踪改为按时间常数 10 秒自适应（`alpha = dt / 10`），仅在三轴原始值都小于 0.5 °/s 时更新。
- 新增 `Recalibrate()` 与 `IsCalibrating`；`Form1.buttonReset_Click` 已接入 `Recalibrate()`。
- Form1 原有的映射、卡尔曼滤波、漂移补偿逻辑未改动，接口仍返回 `[Roll, Pitch, Yaw]`。
- 实测：静止时角度稳定在 ±0.01°，`calibrating` 在第 5.0 秒转 false，重复校准可正常重新计时。

### 磁力计实测结论（2026-12-19 16:15）

- 单位：µT，量化步长约 1/64 µT；远离干扰时模长 34–50 µT。
- 轴向与前文假设不同：**偏移 36 = 机体 X，偏移 32 = 机体 Y，偏移 52 = 机体 Z**（X/Y 交叉）。
- 当前环境存在强硬磁干扰：同地点旋转一圈模长在 27.9–64.6 µT 之间变化，球面拟合残差 1.95 µT。
- 用 `dm/dt ≈ ω × m` 对齐陀螺仪的最优映射残差仍为 0.99，说明磁场数据不像干净同步的机体三轴向量。
- 结论：暂不用于 Yaw 绝对化；先用方案 B 的加速度计互补滤波处理 Pitch/Roll。


