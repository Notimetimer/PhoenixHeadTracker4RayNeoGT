# PhoenixHeadTracker

本项目为Phoenix Head Tracker适配雷鸟RayNeo GT眼镜（原项目适配的为xreal的AR眼镜），雷鸟其余型号不清楚，本项目也不再对xreal提供适配，xreal项目看原项目，地址：

https://github.com/iVideoGameBoss/PhoenixHeadTracker

雷鸟的官方api地址：


项目通过连接opentrack将眼镜虚拟为头瞄，地址：
https://github.com/opentrack/opentrack/releases


已知雷鸟GT拥有9轴姿态传感器（加速度计、陀螺仪和磁力计各3轴）


实时姿态解算不使用陀螺仪：俯仰和滚转只使用加速度计，航向使用经过完整椭球校正的磁力计，并由加速度计提供重力倾斜补偿。陀螺仪仅在离线标定采集时用于判断转圈圈数和筛选样本，不参与实时姿态计算，因此不会产生陀螺仪积分漂移。


## 使用说明（当前版本）

以下步骤适用于没有任何 CSV 样本和 JSON 配置文件的新用户。**不能只启动 EXE 而跳过标定，否则软件没有计算姿态所需的配置。**

### 1. 准备环境和设备

1. 下载完整项目文件，而不只是 EXE，并进入项目根目录执行后续命令。
2. 运行 C# 软件需要 Windows x64 和 .NET Framework 4.7.2。
3. 离线标定需要 Python 3，并安装 NumPy：

```powershell
python -m pip install numpy
```

4. 通过 USB 连接 RayNeo GT，确认 `PhoenixHeadTracker\bin\x64\Release\hidapi.dll` 存在。
5. 标定前关闭 PhoenixHeadTracker.exe 以及其他可能占用眼镜 HID 接口的程序。
6. 尽量在实际使用位置标定，远离磁铁、音箱、手机和大块金属等磁干扰源。

### 2. 采集静止参考和三轮转圈样本

在项目根目录运行：

```powershell
python rayneo_turn_calibrate.py
```

按照命令行中的文字提示操作：

1. **静止参考**：佩戴眼镜并平视前方，按回车后保持不动，稳定后自动完成。这一步同时确定重力参考和相对航向零点。
2. **姿势 1（推荐平视）**：取下眼镜，按下 enter 并水平转两圈，直到提示完成。
3. **姿势 2（推荐捏住右镜腿并且悬挂）**：再次按下 enter，开始第二轮水平转圈采样，直到提示完成。
4. **姿势 3（推荐捏住两片镜片中间的“鼻梁”部分并悬挂）**：再次按下 enter，开始第三轮水平转圈采样，直到提示完成。

根据提示判断每轮转圈是否完成，完成后下一轮转圈在按下 enter 后开始。

完成后会生成：

- 原始标定样本：`recordings\rayneo_turn_calibration_时间戳.csv`
- 主配置文件：项目根目录的 `rayneo_mag_calibration.json`（与 Python 脚本和打包的 EXE 同级）

### 3. 拟合完整椭球并检查验证结果

继续在项目根目录运行：

```powershell
python rayneo_constrained_fit.py
```

该脚本会读取上一步主配置中记录的 CSV 路径，执行完整椭球拟合和留一轮交叉验证，并生成：

项目根目录的 `rayneo_constrained_calibration.json`（与主配置同级）

同时会更新主配置中的参考信息。**必须确认命令行显示 `交叉验证: 通过` 后再继续。** 如果没有通过，请改善磁环境、让三轮头姿差异更明显并重新采集，不要直接使用未通过验证的配置。

### 4. 启动软件并连接 opentrack

标定生成的两个 JSON 位于项目根目录，而 C# 软件只读取自己所在目录的配置。因此启动前，请把 `rayneo_mag_calibration.json` 和 `rayneo_constrained_calibration.json` 复制到 `PhoenixHeadTracker\bin\x64\Release`，与 `PhoenixHeadTracker.exe` 放在一起。

确认 `PhoenixHeadTracker\bin\x64\Release` 中至少保留以下文件：

- `PhoenixHeadTracker.exe`
- `hidapi.dll`
- `rayneo_mag_calibration.json`
- `rayneo_constrained_calibration.json`

启动 `PhoenixHeadTracker.exe`，佩戴眼镜并点击 **Connect**。当前版本直接加载已经生成的 JSON 配置，**不需要在 Connect 后平视等待约 2 秒自动校准**。

实时运行只读取 JSON 和当前传感器数据，不读取标定 CSV；配置生成后，运行 EXE 本身不需要 Python。

opentrack 下载地址：https://github.com/opentrack/opentrack/releases

在软件中启动 opentrack UDP，并在 opentrack 中选择 UDP over network 输入。软件默认地址为 `127.0.0.1`、端口为 `4242`。需要回中时，使用 opentrack 的 Center 快捷键；其他界面操作可参考上游项目：https://github.com/iVideoGameBoss/PhoenixHeadTracker

### 5. 何时需要重新标定

更换眼镜、明显改变佩戴或安装方式、使用地点的磁环境发生较大变化，或者航向误差明显增大时，请按顺序重新运行上述两个标定命令。建议使用自己的眼镜和环境生成配置，不要直接套用他人的标定 JSON。
