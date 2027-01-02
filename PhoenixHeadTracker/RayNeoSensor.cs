using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;
using System.Threading;

namespace PhoenixHeadTracker
{
    /// <summary>
    /// RayNeo GT 的 HID 传感器适配器。
    /// 打开 VID 3941 / PID AF50 的私有接口，发送 IMU 开启命令，
    /// 在后台线程解析 0x99 0x65 传感器帧并积分成欧拉角。
    /// </summary>
    public sealed class RayNeoSensor
    {
        private const ushort RayNeoVendorId = 0x3941;
        private const ushort RayNeoProductId = 0xAF50;
        private const ushort RayNeoUsagePage = 0xFF00;

        private const byte PacketMagic = 0x99;
        private const byte PacketSensor = 0x65;
        private const byte CommandPrefix = 0x66;
        private const byte CommandImuOn = 0x01;
        private const byte CommandImuOff = 0x02;
        private const int CommandReportLength = 65;
        private const int SensorPacketLength = 64;

        // 设备时间戳单位为 100 微秒，换算成秒的系数
        private const double TickToSeconds = 0.0001;
        // 启动后保持静止采集参考姿态的时长，单位秒
        private const double CalibrationSeconds = 1.5;
        // 校准所需的最小样本数，采样率异常时避免过早结束
        private const int CalibrationMinSamples = 60;
        // 启动默认校正增益的配置文件，放在 exe 目录，只读，不随滑条拖动回写
        private const string AhrsConfigFileName = "rayneo_ahrs_config.json";

        [StructLayout(LayoutKind.Sequential)]
        private struct HidDeviceInfo
        {
            public IntPtr path;
            public ushort vendor_id;
            public ushort product_id;
            public IntPtr serial_number;
            public ushort release_number;
            public IntPtr manufacturer_string;
            public IntPtr product_string;
            public ushort usage_page;
            public ushort usage;
            public int interface_number;
            public IntPtr next;
        }

        private static class Hid
        {
            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern int hid_init();

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern int hid_exit();

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern IntPtr hid_enumerate(ushort vendorId, ushort productId);

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern void hid_free_enumeration(IntPtr devices);

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern IntPtr hid_open_path(byte[] path);

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern void hid_close(IntPtr device);

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern int hid_write(IntPtr device, byte[] data, UIntPtr length);

            [DllImport("hidapi.dll", CallingConvention = CallingConvention.Cdecl)]
            public static extern int hid_read_timeout(IntPtr device, byte[] data, UIntPtr length, int milliseconds);
        }

        [DataContract]
        private sealed class MagCalibrationConfig
        {
            [DataMember(Name = "constrained_fit_file")]
            public string ConstrainedFitFile;
            [DataMember(Name = "yaw_sign")]
            public double? YawSign;
        }

        [DataContract]
        private sealed class ConstrainedCalibrationConfig
        {
            [DataMember(Name = "accepted")]
            public bool Accepted;
            [DataMember(Name = "center_imu")]
            public double[] CenterImu;
            [DataMember(Name = "matrix")]
            public double[][] Matrix;
            [DataMember(Name = "input_scale")]
            public double InputScale;
            [DataMember(Name = "reference")]
            public CalibrationReference Reference;
        }

        [DataContract]
        private sealed class CalibrationReference
        {
            [DataMember(Name = "gravity")]
            public double[] Gravity;
            [DataMember(Name = "heading_deg")]
            public double HeadingDeg;
        }

        [DataContract]
        private sealed class AhrsConfig
        {
            [DataMember(Name = "kpAcc")]
            public double KpAcc;
            [DataMember(Name = "kpYaw")]
            public double KpYaw;
            [DataMember(Name = "smoothMsYaw")]
            public double? SmoothMsYaw;
            [DataMember(Name = "smoothMsPitch")]
            public double? SmoothMsPitch;
            [DataMember(Name = "smoothMsRoll")]
            public double? SmoothMsRoll;
        }

        private readonly object _sync = new object();
        private readonly List<byte> _buffer = new List<byte>(256);
        private readonly float[] _euler = new float[3];
        private readonly RayNeoAhrs _ahrs = new RayNeoAhrs();
        private readonly double[] _calibGyro = new double[3];
        private readonly double[] _gyroBias = new double[3];
        private readonly double[] _calibAcc = new double[3];
        private readonly double[] _calibMag = new double[3];
        private readonly double[] _magBuffer = new double[3];
        private readonly double[] _accBuffer = new double[3];
        private readonly double[] _gyroBuffer = new double[3];
        private double[] _magCenterImu = new double[3];
        private double[][] _magCorrection;
        private double _magInputScale = 50.0;
        private double _yawSign = 1.0;
        // 输出级抖动平滑的启动默认时间常数，单位毫秒，三轴各自独立
        private double _smoothMillisecondsYaw = 50.0;
        private double _smoothMillisecondsPitch = 50.0;
        private double _smoothMillisecondsRoll = 50.0;

        private IntPtr _device = IntPtr.Zero;
        private Thread _readThread;
        private volatile bool _running;
        private volatile bool _calibrating;
        private int _calibCount;
        private double _calibSeconds;
        // 校准进度百分比，读取线程写、界面线程读，故用 volatile int 传递
        private volatile int _calibPercent;
        private uint _lastTick;
        private bool _hasLastTick;

        /// <summary>最近一次失败原因，供界面或日志显示。</summary>
        public string LastError { get; private set; }

        public RayNeoSensor()
        {
            LoadAhrsDefaults();
        }

        /// <summary>
        /// 读取 exe 目录下的 rayneo_ahrs_config.json 作为启动默认校正增益。
        /// 文件缺失或数值越界时沿用代码内默认值；运行时拖动滑条不回写该文件。
        /// </summary>
        private void LoadAhrsDefaults()
        {
            try
            {
                string path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, AhrsConfigFileName);
                if (!File.Exists(path))
                {
                    return;
                }

                AhrsConfig config = ReadJson<AhrsConfig>(path);
                if (config == null)
                {
                    return;
                }

                if (IsFinite(config.KpAcc) && config.KpAcc >= 0.05 && config.KpAcc <= 5.0)
                {
                    _ahrs.KpAcc = config.KpAcc;
                }
                if (IsFinite(config.KpYaw) && config.KpYaw >= 0.01 && config.KpYaw <= 5.0)
                {
                    _ahrs.KpYaw = config.KpYaw;
                }
                if (config.SmoothMsYaw.HasValue && IsFinite(config.SmoothMsYaw.Value) &&
                    config.SmoothMsYaw.Value >= 0.0 && config.SmoothMsYaw.Value <= 1000.0)
                {
                    _smoothMillisecondsYaw = config.SmoothMsYaw.Value;
                }
                if (config.SmoothMsPitch.HasValue && IsFinite(config.SmoothMsPitch.Value) &&
                    config.SmoothMsPitch.Value >= 0.0 && config.SmoothMsPitch.Value <= 1000.0)
                {
                    _smoothMillisecondsPitch = config.SmoothMsPitch.Value;
                }
                if (config.SmoothMsRoll.HasValue && IsFinite(config.SmoothMsRoll.Value) &&
                    config.SmoothMsRoll.Value >= 0.0 && config.SmoothMsRoll.Value <= 1000.0)
                {
                    _smoothMillisecondsRoll = config.SmoothMsRoll.Value;
                }
            }
            catch (Exception)
            {
                // 配置损坏时不影响启动，沿用代码内默认值
            }
        }

        /// <summary>数据流是否已建立。</summary>
        public bool IsRunning
        {
            get { return _running; }
        }

        /// <summary>是否正在采集静止样本做零偏校准。</summary>
        public bool IsCalibrating
        {
            get { return _calibrating; }
        }

        /// <summary>校准进度百分比，范围 0～100，供界面显示。</summary>
        public int CalibrationPercent
        {
            get { return _calibPercent; }
        }

        /// <summary>配置的校准时长，单位秒，供界面换算已用时间。</summary>
        public double CalibrationDurationSeconds
        {
            get { return CalibrationSeconds; }
        }

        /// <summary>加速度计校正增益，单位 1/s，界面滑块可实时修改。</summary>
        public double KpAcc
        {
            get { return _ahrs.KpAcc; }
            set { _ahrs.KpAcc = value; }
        }

        /// <summary>磁力计航向校正增益，单位 1/s，界面滑块可实时修改。</summary>
        public double KpYaw
        {
            get { return _ahrs.KpYaw; }
            set { _ahrs.KpYaw = value; }
        }

        /// <summary>偏航轴输出级抖动平滑的启动默认时间常数，单位毫秒。</summary>
        public double SmoothMillisecondsYaw
        {
            get { return _smoothMillisecondsYaw; }
        }

        /// <summary>俯仰轴输出级抖动平滑的启动默认时间常数，单位毫秒。</summary>
        public double SmoothMillisecondsPitch
        {
            get { return _smoothMillisecondsPitch; }
        }

        /// <summary>横滚轴输出级抖动平滑的启动默认时间常数，单位毫秒。</summary>
        public double SmoothMillisecondsRoll
        {
            get { return _smoothMillisecondsRoll; }
        }

        /// <summary>
        /// 连接眼镜并开启 IMU。成功返回 true。
        /// 顺序：初始化 hidapi → 枚举匹配接口 → 打开 → 写入 66 01 00 → 启动读取线程。
        /// </summary>
        public bool Start()
        {
            if (_running)
            {
                return true;
            }

            LastError = null;
            if (!LoadCalibration())
            {
                return false;
            }

            _buffer.Clear();
            _hasLastTick = false;
            _calibCount = 0;
            _calibSeconds = 0.0;
            _calibPercent = 0;
            _calibrating = true;
            Array.Clear(_calibGyro, 0, _calibGyro.Length);
            Array.Clear(_calibAcc, 0, _calibAcc.Length);
            Array.Clear(_calibMag, 0, _calibMag.Length);
            Array.Clear(_euler, 0, _euler.Length);

            if (Hid.hid_init() != 0)
            {
                LastError = "hid_init 失败";
                return false;
            }

            byte[] path = FindRayNeoPath();
            if (path == null)
            {
                LastError = "未找到 RayNeo HID 接口";
                Hid.hid_exit();
                return false;
            }

            _device = Hid.hid_open_path(path);
            if (_device == IntPtr.Zero)
            {
                LastError = "打开 RayNeo HID 接口失败";
                Hid.hid_exit();
                return false;
            }

            byte[] command = BuildCommand(CommandImuOn);
            int written = Hid.hid_write(_device, command, (UIntPtr)command.Length);
            if (written != CommandReportLength)
            {
                LastError = string.Format("IMU 开启命令写入长度异常: {0}", written);
                Hid.hid_close(_device);
                _device = IntPtr.Zero;
                Hid.hid_exit();
                return false;
            }

            _running = true;
            _readThread = new Thread(ReadLoop);
            _readThread.IsBackground = true;
            _readThread.Name = "RayNeoSensorReader";
            _readThread.Start();
            return true;
        }

        /// <summary>
        /// 停止读取、关闭 IMU 并释放句柄。顺序：停线程 → 写入 66 02 00 → 关闭 → 退出 hidapi。
        /// </summary>
        public void Stop()
        {
            if (!_running && _device == IntPtr.Zero)
            {
                return;
            }

            _running = false;
            Thread thread = _readThread;
            _readThread = null;
            if (thread != null)
            {
                thread.Join(500);
            }

            if (_device != IntPtr.Zero)
            {
                byte[] command = BuildCommand(CommandImuOff);
                Hid.hid_write(_device, command, (UIntPtr)command.Length);
                Hid.hid_close(_device);
                _device = IntPtr.Zero;
            }

            Hid.hid_exit();
        }

        /// <summary>
        /// 返回当前欧拉角，单位度。下标约定沿用原项目：
        /// [0]=Roll，[1]=Pitch，[2]=Yaw。
        /// </summary>
        public float[] GetEuler()
        {
            lock (_sync)
            {
                return new float[] { _euler[0], _euler[1], _euler[2] };
            }
        }

        /// <summary>
        /// 枚举 hidapi 设备，返回第一个匹配 RayNeo 私有接口的路径。
        /// 优先严格匹配 Usage Page，找不到时退回只按 VID/PID 匹配。
        /// </summary>
        private static byte[] FindRayNeoPath()
        {
            IntPtr first = Hid.hid_enumerate(0, 0);
            if (first == IntPtr.Zero)
            {
                return null;
            }

            byte[] fallback = null;
            try
            {
                IntPtr current = first;
                while (current != IntPtr.Zero)
                {
                    HidDeviceInfo info = (HidDeviceInfo)Marshal.PtrToStructure(current, typeof(HidDeviceInfo));
                    if (info.vendor_id == RayNeoVendorId && info.product_id == RayNeoProductId && info.path != IntPtr.Zero)
                    {
                        string path = Marshal.PtrToStringAnsi(info.path);
                        if (!string.IsNullOrEmpty(path))
                        {
                            byte[] encoded = System.Text.Encoding.UTF8.GetBytes(path);
                            byte[] terminated = new byte[encoded.Length + 1];
                            Array.Copy(encoded, terminated, encoded.Length);
                            if (info.usage_page == RayNeoUsagePage)
                            {
                                return terminated;
                            }
                            if (fallback == null)
                            {
                                fallback = terminated;
                            }
                        }
                    }

                    current = info.next;
                }
            }
            finally
            {
                Hid.hid_free_enumeration(first);
            }

            return fallback;
        }

        /// <summary>
        /// 构造 65 字节命令报告：索引 0 为 Report ID，协议内容从索引 1 开始。
        /// </summary>
        private static byte[] BuildCommand(byte command)
        {
            byte[] report = new byte[CommandReportLength];
            report[1] = CommandPrefix;
            report[2] = command;
            report[3] = 0;
            return report;
        }

        private static T ReadJson<T>(string path)
        {
            using (FileStream stream = File.OpenRead(path))
            {
                DataContractJsonSerializer serializer = new DataContractJsonSerializer(typeof(T));
                return (T)serializer.ReadObject(stream);
            }
        }

        private bool LoadCalibration()
        {
            try
            {
                string directory = AppDomain.CurrentDomain.BaseDirectory;
                string primaryPath = Path.Combine(directory, "rayneo_mag_calibration.json");
                MagCalibrationConfig primary = ReadJson<MagCalibrationConfig>(primaryPath);
                if (primary == null)
                {
                    throw new InvalidDataException("主标定配置为空");
                }

                string constrainedPath = primary.ConstrainedFitFile;
                if (string.IsNullOrWhiteSpace(constrainedPath))
                {
                    constrainedPath = Path.Combine(directory, "rayneo_constrained_calibration.json");
                }
                else if (!Path.IsPathRooted(constrainedPath))
                {
                    constrainedPath = Path.Combine(directory, constrainedPath);
                }

                ConstrainedCalibrationConfig data = ReadJson<ConstrainedCalibrationConfig>(constrainedPath);
                if (data == null || !data.Accepted || data.Reference == null)
                {
                    throw new InvalidDataException("完整椭球标定未通过验证或缺少参考航向");
                }
                if (data.CenterImu == null || data.CenterImu.Length != 3 ||
                    data.Matrix == null || data.Matrix.Length != 3 ||
                    data.Reference.Gravity == null || data.Reference.Gravity.Length != 3 ||
                    !IsFinite(data.InputScale) || data.InputScale <= 0.0 ||
                    !IsFinite(data.Reference.HeadingDeg))
                {
                    throw new InvalidDataException("完整椭球标定参数不完整");
                }

                double gravityNorm = 0.0;
                for (int axis = 0; axis < 3; axis++)
                {
                    if (data.Matrix[axis] == null || data.Matrix[axis].Length != 3 ||
                        !IsFinite(data.CenterImu[axis]) || !IsFinite(data.Reference.Gravity[axis]))
                    {
                        throw new InvalidDataException("完整椭球标定参数无效");
                    }
                    gravityNorm += data.Reference.Gravity[axis] * data.Reference.Gravity[axis];
                    for (int column = 0; column < 3; column++)
                    {
                        if (!IsFinite(data.Matrix[axis][column]))
                        {
                            throw new InvalidDataException("完整椭球校正矩阵无效");
                        }
                    }
                }
                if (gravityNorm < 1e-12)
                {
                    throw new InvalidDataException("标定参考重力为零");
                }

                _magCenterImu = data.CenterImu;
                _magCorrection = data.Matrix;
                _magInputScale = data.InputScale;
                _yawSign = primary.YawSign ?? 1.0;
                if (!IsFinite(_yawSign))
                {
                    throw new InvalidDataException("Yaw 符号配置无效");
                }
                return true;
            }
            catch (Exception exc)
            {
                LastError = "加载 RayNeo 完整椭球标定失败: " + exc.Message;
                return false;
            }
        }

        /// <summary>
        /// 后台读取循环：读取原始报告、组帧、解析并积分。
        /// </summary>
        private void ReadLoop()
        {
            byte[] readBuffer = new byte[256];
            while (_running)
            {
                int count = Hid.hid_read_timeout(_device, readBuffer, (UIntPtr)readBuffer.Length, 100);
                if (count < 0)
                {
                    LastError = string.Format("hid_read_timeout 返回 {0}", count);
                    _running = false;
                    return;
                }
                if (count == 0)
                {
                    continue;
                }

                for (int i = 0; i < count; i++)
                {
                    _buffer.Add(readBuffer[i]);
                }
                ConsumePackets();
            }
        }

        /// <summary>
        /// 从缓冲区提取完整传感器帧：查找 0x99 帧头，校验类型与长度，
        /// 支持拆包与粘包，遇到非法前缀时逐字节重同步。
        /// </summary>
        private void ConsumePackets()
        {
            while (true)
            {
                int magicIndex = _buffer.IndexOf(PacketMagic);
                if (magicIndex < 0)
                {
                    _buffer.Clear();
                    return;
                }
                if (magicIndex > 0)
                {
                    _buffer.RemoveRange(0, magicIndex);
                }
                if (_buffer.Count < 3)
                {
                    return;
                }
                if (_buffer[1] != PacketSensor || _buffer[2] != SensorPacketLength)
                {
                    _buffer.RemoveAt(0);
                    continue;
                }
                if (_buffer.Count < SensorPacketLength)
                {
                    return;
                }

                byte[] packet = _buffer.GetRange(0, SensorPacketLength).ToArray();
                _buffer.RemoveRange(0, SensorPacketLength);
                ProcessSensorPacket(packet);
            }
        }

        /// <summary>
        /// 解析一帧传感器数据：偏移 4/8/12 为加速度，16/20/24 为陀螺仪，
        /// 32/36/52 为磁力计，40 为设备时间戳。
        /// 启动后先累计静止样本建立参考姿态，之后用陀螺积分加互补校正输出角度。
        /// </summary>
        private void ProcessSensorPacket(byte[] packet)
        {
            double accX = BitConverter.ToSingle(packet, 4);
            double accY = BitConverter.ToSingle(packet, 8);
            double accZ = BitConverter.ToSingle(packet, 12);
            double gyroX = BitConverter.ToSingle(packet, 16);
            double gyroY = BitConverter.ToSingle(packet, 20);
            double gyroZ = BitConverter.ToSingle(packet, 24);
            uint tick = BitConverter.ToUInt32(packet, 40);
            double magX = BitConverter.ToSingle(packet, 32);
            double magY = BitConverter.ToSingle(packet, 36);
            double magZ = BitConverter.ToSingle(packet, 52);

            if (!IsFinite(accX) || !IsFinite(accY) || !IsFinite(accZ) ||
                !IsFinite(gyroX) || !IsFinite(gyroY) || !IsFinite(gyroZ) ||
                !IsFinite(magX) || !IsFinite(magY) || !IsFinite(magZ))
            {
                return;
            }

            // 设备时间戳换算成秒；首帧只记录时间，避免产生巨大步长
            double dt = 0.0;
            if (_hasLastTick)
            {
                uint elapsed = unchecked(tick - _lastTick);
                dt = elapsed * TickToSeconds;
                if (dt <= 0.0 || dt > 0.25)
                {
                    dt = 0.0;
                }
            }
            _lastTick = tick;
            _hasLastTick = true;

            double[] mag = CorrectedMag(magX, magY, magZ);

            // 校准阶段：累计零偏、重力参考和磁参考，期间不输出角度
            if (_calibrating)
            {
                _calibGyro[0] += gyroX;
                _calibGyro[1] += gyroY;
                _calibGyro[2] += gyroZ;
                _calibAcc[0] += accX;
                _calibAcc[1] += accY;
                _calibAcc[2] += accZ;
                _calibMag[0] += mag[0];
                _calibMag[1] += mag[1];
                _calibMag[2] += mag[2];
                _calibSeconds += dt;
                _calibCount++;
                // 换算成百分比供界面显示，超过 100 时截断
                int percent = (int)(_calibSeconds * 100.0 / CalibrationSeconds);
                _calibPercent = percent > 100 ? 100 : percent;
                if (_calibSeconds >= CalibrationSeconds && _calibCount >= CalibrationMinSamples)
                {
                    BuildAhrs();
                }
                return;
            }

            _accBuffer[0] = accX;
            _accBuffer[1] = accY;
            _accBuffer[2] = accZ;
            _gyroBuffer[0] = gyroX - _gyroBias[0];
            _gyroBuffer[1] = gyroY - _gyroBias[1];
            _gyroBuffer[2] = gyroZ - _gyroBias[2];

            _ahrs.Update(_accBuffer, _gyroBuffer, mag, dt);

            double roll;
            double pitch;
            double yaw;
            _ahrs.GetAngles(out roll, out pitch, out yaw);

            lock (_sync)
            {
                _euler[0] = (float)(-roll);
                _euler[1] = (float)pitch;
                _euler[2] = (float)(-yaw);
            }
        }

        /// <summary>
        /// 把原始磁字段转成 IMU 坐标并应用完整约束椭球校正，
        /// 返回的向量直接供姿态解算使用。
        /// </summary>
        private double[] CorrectedMag(double magX, double magY, double magZ)
        {
            // IMU=(-磁Y, +磁X, -磁Z)，随后应用完整约束椭球校正。
            double fieldX = -magY;
            double fieldY = magX;
            double fieldZ = -magZ;
            double normalizedX = (fieldX - _magCenterImu[0]) / _magInputScale;
            double normalizedY = (fieldY - _magCenterImu[1]) / _magInputScale;
            double normalizedZ = (fieldZ - _magCenterImu[2]) / _magInputScale;
            _magBuffer[0] =
                _magCorrection[0][0] * normalizedX +
                _magCorrection[0][1] * normalizedY +
                _magCorrection[0][2] * normalizedZ;
            _magBuffer[1] =
                _magCorrection[1][0] * normalizedX +
                _magCorrection[1][1] * normalizedY +
                _magCorrection[1][2] * normalizedZ;
            _magBuffer[2] =
                _magCorrection[2][0] * normalizedX +
                _magCorrection[2][1] * normalizedY +
                _magCorrection[2][2] * normalizedZ;
            return _magBuffer;
        }

        /// <summary>
        /// 用校准样本求陀螺零偏、重力参考和航向零点，并建立初始姿态。
        /// </summary>
        private void BuildAhrs()
        {
            int count = _calibCount > 0 ? _calibCount : 1;
            for (int axis = 0; axis < 3; axis++)
            {
                _gyroBias[axis] = _calibGyro[axis] / count;
                _calibAcc[axis] /= count;
                _calibMag[axis] /= count;
            }

            double norm = Math.Sqrt(
                _calibAcc[0] * _calibAcc[0] +
                _calibAcc[1] * _calibAcc[1] +
                _calibAcc[2] * _calibAcc[2]);
            double[] gravityRef = new double[3];
            if (norm < 1e-6)
            {
                gravityRef[0] = 0.0;
                gravityRef[1] = 1.0;
                gravityRef[2] = 0.0;
            }
            else
            {
                gravityRef[0] = _calibAcc[0] / norm;
                gravityRef[1] = _calibAcc[1] / norm;
                gravityRef[2] = _calibAcc[2] / norm;
            }

            double heading = RayNeoAhrs.HeadingFromImu(_calibAcc, _calibMag, gravityRef);
            _ahrs.Initialize(gravityRef, _calibMag, heading, _yawSign);
            _calibrating = false;
        }

        /// <summary>
        /// 重新校准：清零姿态并重新采集静止样本，用于复位后重新确定零点。
        /// </summary>
        public void Recalibrate()
        {
            if (!_running)
            {
                return;
            }
            _calibCount = 0;
            _calibSeconds = 0.0;
            _calibPercent = 0;
            Array.Clear(_calibGyro, 0, _calibGyro.Length);
            Array.Clear(_calibAcc, 0, _calibAcc.Length);
            Array.Clear(_calibMag, 0, _calibMag.Length);
            _hasLastTick = false;
            lock (_sync)
            {
                Array.Clear(_euler, 0, _euler.Length);
            }
            _calibrating = true;
        }

        private static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
