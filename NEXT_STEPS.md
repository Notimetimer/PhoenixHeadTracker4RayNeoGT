# 后续开发计划（交接文档）

本文档面向接手的开发者/Agent，说明当前实现状态与三项待办。改动前请先通读「通用约束」。

## 一、当前状态

硬件为 RayNeo GT（`VID:PID = 3941:AF50`，HID 约 465 Hz），通过 `hidapi.dll` 直接读取私有接口。
C# 端与 Python 端的姿态算法已经一致，并用合成姿态与实测样本交叉验证，误差在 `1e-6°` 量级。

实时姿态解算**不使用陀螺仪**：

- Pitch / Roll：仅加速度计。
- Yaw：磁力计经完整椭球校正，再由加速度计做重力倾斜补偿。
- 陀螺仪仅在离线标定采集时用于判断转圈圈数和选取样本。

坐标系约定（务必遵守，历史上有过多次返工）：

| 用途 | 轴系 | 说明 |
|---|---|---|
| 内部解算 | X 右、Y 上、Z 后 | 右手系，前方为 `-Z` |
| 对外输出 | X 右、Y 下、Z 前 | 与内部相差 Y/Z 取负 |

因此最终输出时：`Roll` 取负、`Yaw` 取负、`Pitch` 不变。对应代码在
`rayneo_attitude_view.py` 的 `poll()` 与 `RayNeoSensor.cs` 的 `TryUpdateMagYaw` 调用处。

磁轴映射为 `mag_to_imu(v) = (-v[1], v[0], -v[2])`，是依据三轮转圈的半径、竖直分量和模长一致性穷举推定的，
**不是官方协议确认**，不要当作既定事实写进对外文档。磁铁实验只证明了这些字段确实响应磁场。

## 二、关键文件

| 文件 | 作用 |
|---|---|
| `rayneo_calib_tools.py` | 统一数学工具：轴映射、`tilt_angles`、`leveled_imu_field`、`yaw_from_imu` |
| `rayneo_paths.py` | 项目根定位、`hidapi.dll` 查找、JSON 相对路径读写 |
| `rayneo_sensor_recorder.py` | HID 通信与 0x99 0x65 数据包解析 |
| `rayneo_turn_calibrate.py` | 静止参考 + 三种头姿转圈采集，产出 CSV 与主配置 |
| `rayneo_constrained_fit.py` | 约束椭球拟合、留一轮交叉验证，产出椭球配置 |
| `rayneo_attitude_view.py` | Python 实时姿态窗口（调试用） |
| `rayneo_turn_visualize.py`、`rayneo_raw_data_view.py` | 数据可视化与原始数据查看 |
| `PhoenixHeadTracker/RayNeoSensor.cs` | C# 端适配器，与 Python 算法对齐 |
| `OpenVR-xrealAirGlassesHMD-master/` | XREAL 转 OpenVR 驱动，待扩展雷鸟 |

配置文件两处，内容一致，路径字段均为相对路径：

- 项目根：Python 工具读写。
- `PhoenixHeadTracker/bin/x64/Release`：C# 读取。

JSON 契约：C# 只读取主配置的 `constrained_fit_file`、`yaw_sign`，以及椭球配置的
`accepted`、`center_imu`、`matrix`、`input_scale`、`reference`。其余字段仅供追溯，可自由增删。

## 三、计划一：静止校准时修正 Roll 偏移

**现象**：静止平视时 Roll 仍有轻微非零值。

**根源**：`tilt_angles()` 只用 `gravity_ref` 的 Y/Z 分量做绕 X 轴转正，Roll 由 `atan2(-ux, uy)` 得出。
当 `gravity_ref` 的 X 分量不为零时，静止姿态算出的 Roll 自然不为零。
现有校准只记录了俯仰安装偏角 `tilt_x_deg`，没有独立的 Roll 零点。

**改动范围**：`rayneo_calib_tools.py`、`rayneo_turn_calibrate.py`、`rayneo_constrained_fit.py`、
`PhoenixHeadTracker/RayNeoSensor.cs`，两端必须同步。

**两种可选做法**：

1. 输出层扣除零点：标定时用 `gravity_ref` 算出参考 Roll 写入 JSON，实时输出时减去该值。
   改动小、风险低，但 `leveled_imu_field()` 的水平投影仍基于绕 X 转正的平面。
2. 用完整旋转替代单轴倾斜：把 `gravity_ref` 扩展为含 Roll 的完整参考姿态，
   让 `tilt_angles()` 与 `leveled_imu_field()` 在静止时严格输出 0。
   物理上更正确，但会改变 Yaw 的补偿路径，必须整体复验。

**验收**：静止时 Roll 接近 0；倾斜后 Yaw 仍与姿态无关；已保存的 CSV 可直接重跑，无需重新采集。

**注意**：若采用做法 2，需重跑 `rayneo_constrained_fit.py` 重新生成 `reference`，并确认 C# 与 Python 输出一致。

## 四、计划二：加回陀螺仪积分与持续校准

**目标**：陀螺仪提供高频姿态，加速度计与磁力计提供长期校正，减少噪声并改善跟手性。

`RayNeoSensor.cs` 中陀螺仪解析、`dt`、零偏、积分代码仍在，只是被注释，可原地恢复。

**建议结构**（互补滤波）：

- Roll / Pitch：陀螺积分为主，加速度低通修正，时间常数约 0.5–1 s。
- Yaw：陀螺积分为主，用**完整椭球校正后的磁航向**慢速修正，时间常数约 5–20 s；
  磁向量水平分量异常时暂停修正，避免磁干扰被直接吸进航向。
- 复用现有设备时间戳（单位 100 µs）计算 `dt`，并对超时跳帧做保护。
- 零偏沿用已有的静止检测 + 慢速跟踪逻辑。

**风险点**：

- 欧拉角在 Pitch 接近 ±90° 时有奇异，航向会跳变。此前明确不引入四元数，
  若需全姿态覆盖必须先确认是否放开这个限制。
- 磁修正过快会把磁干扰变成航向抖动；过慢则无法消除陀螺漂移，需要实测调参。
- 静止参考中的 Roll 零点（计划一）应在积分前扣除，否则陀螺会把偏差积进去。

**验收**：静止放置数分钟漂移可接受；快速转头无明显延迟；倾斜时 Yaw 不随姿态变化；
断开磁力计后仍能短时保持航向。

## 五、计划三：OpenVR 驱动接入雷鸟

目录 `OpenVR-xrealAirGlassesHMD-master/`，核心是 `src/driver_air_glasses.cpp/.h`，
配置在 `air_glasses/driver.vrdrivermanifest` 与 `resources/settings/default.vrsettings`，构建用 `CMakeLists.txt`。

**目标**：在保留 XREAL 支持的前提下，新增 RayNeo GT 后端，让 SteamVR 把眼镜识别为 3DoF HMD。

**要点**：

- 若能直接复用现有 C++ 侧 IMU 抽象，新增一个与 XREAL 并列的数据源实现；否则按设备类型分派。
- HID 通信协议与 Python 端一致：命令 `66 01 00` 开启、`66 02 00` 关闭；
  帧头 `0x99 0x65`；加速度、陀螺在偏移 `8/12/16/20/24`，磁力计在 `32/36/52`。
  建议对照 `rayneo_sensor_recorder.py` 的解析逻辑实现，不要凭记忆写偏移。
- 姿态算法需移植 `rayneo_calib_tools.py` 的椭球矩阵、倾斜补偿和航向差分，
  并读取项目根的 JSON 配置；缺少配置时应给出明确提示而不是输出错误朝向。
- OpenVR 使用 Y 上、`-Z` 前，与内部「右/上/后」接近，但**输出符号仍要与 C# 端逐一核对**，
  不要直接照搬 Python 的最终取负。
- 雷鸟只有 3DoF，没有位置追踪，需按 3DoF 设备上报，并设置合理的 IPD 与刷新率默认值。

**验收**：SteamVR 能识别设备；转头画面跟随；俯仰、滚转、偏航方向与实机一致；
倾斜时航向不漂移；不安装雷鸟时 XREAL 路径不受影响。

## 六、通用约束

- 修改姿态相关代码后，必须让 Python 与 C# 两端结果一致，并用相同输入交叉验证。
- 已保存的 CSV 是原始传感器数值，算法或坐标变化不需要重新采集；只有更换设备、佩戴方式
  或明显改变磁环境时才需要重标。
- 标定 JSON 中不得出现绝对路径或用户名；Python 侧统一用 `rayneo_paths.py` 的
  `relative_path()` / `resolve_path()`。
- C# 重新编译：

  ```powershell
  & 'C:\Program Files\Microsoft Visual Studio\2022\Community\MSBuild\Current\Bin\MSBuild.exe' `
    '.\PhoenixHeadTracker.sln' '/t:Rebuild' '/p:Configuration=Release' '/p:Platform=x64' `
    '/p:DebugType=None' '/p:DebugSymbols=false'
  ```

  `DebugType=None` 用于避免 EXE 内嵌含用户名的 PDB 路径，不要去掉。
  `Release` 目录中 Python 打包产物与 JSON 不受 `Rebuild` 影响。
- Python 入口可用 PyInstaller 打包，产物放在项目根，运行时以 EXE 所在目录为根。

#### PyInstaller 打包 tkinter 程序：必须先移除 PATH 中的 Graphviz

任何含 tkinter 的入口（`rayneo_attitude_view.py`、`雷鸟GT软件控制.py`）在打包前都要检查 PATH，
若存在 `C:\Program Files\Graphviz\bin` 必须先移除，否则打出来的 EXE 无法启动。

**症状**：双击后无窗口，控制台版报

```text
_tkinter.TclError: Can't find a usable init.tcl ...
This probably means that Tcl wasn't installed properly.
```

**根因**：PyInstaller 解析 `_tkinter.pyd` 的依赖时沿 PATH 搜索，会命中 Graphviz 自带的
**Tcl 8.6.10**，而 Python 环境自带的是 **8.6.15**。结果 EXE 里同时存在

| 内容 | 来源 | 版本 |
|---|---|---|
| `tcl86t.dll` | Graphviz（错误） | 8.6.10 |
| `tk86t.dll` | Anaconda | 8.6.15 |
| `tcl8.6/init.tcl` | Anaconda | 8.6.15 |

运行时 `init.tcl` 执行 `package require -exact Tcl 8.6.15`，与进程内实际加载的 8.6.10 冲突，
于是报"找不到可用的 init.tcl"。注意 Tcl 数据文件本身是完整的，**不要被报错里的缺失路径列表误导**。

**正确做法**：打包前在会话内剔除该路径，再执行打包。

```bash
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -vi graphviz | paste -sd: -)
python -m PyInstaller --noconfirm --clean --onefile --noconsole \
  --distpath . \
  --workpath "C:/Users/LYH/AppData/Local/Temp/pht_build" \
  --specpath "C:/Users/LYH/AppData/Local/Temp" \
  --exclude-module numpy --exclude-module scipy \
  --exclude-module pandas --exclude-module matplotlib \
  --name "雷鸟GT软件控制" "雷鸟GT软件控制.py"
```

打包后确认 DLL 来源，输出应为 `D:\anaconda\Library\bin\tcl86t.dll`：

```bash
grep -oE "'[^']*tcl86t\.dll'" \
  "C:/Users/LYH/AppData/Local/Temp/pht_build/<名称>/Analysis-00.toc" | sort -u
```

**验证时不要用 `Start-Process` 的返回对象判断是否成功**。onefile 模式下 PyInstaller 有父子两个进程，
`Start-Process` 拿到的是没有窗口的父进程，`HasExited == False` 只能说明进程还在，不能说明界面起来了
（此坑已导致过一次误判）。应按进程名枚举并读取 `MainWindowTitle`，标题非空才算真正启动成功。

**不需要**为此加运行时钩子（`--runtime-hook` 里预加载 DLL）。实测预加载不改变 `init.tcl`
`package require` 的校验结果，只是掩盖问题；修正打包来源才是正解。

- 构建或发布前，检查待提交文件中不含盘符路径与用户名。
