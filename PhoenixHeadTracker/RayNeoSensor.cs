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
        // 启动校准采集的样本数，约 0.85 秒
        private const int CalibrationSampleCount = 400;
        // 零偏跟踪的时间常数，单位秒
        private const double BiasTimeConstantSeconds = 10.0;
        // 零偏更新的静止判定阈值，单位 °/s
        private const double BiasUpdateThresholdDps = 0.5;
        // 校准期间允许的角速度标准差上限，超过说明设备在动，需要重新采集
        private const double CalibrationMaxStdDps = 1.5;
        // 加速度低通系数，抑制重力计算的抖动
        private const double AccelLowPassAlpha = 0.08;
        // 弧度转角度系数
        private const double RadToDeg = 57.29577951308232;
        // 角度转弧度系数
        private const double DegToRad = 0.017453292519943295;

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

        private readonly object _sync = new object();
        private readonly List<byte> _buffer = new List<byte>(256);
        private readonly float[] _euler = new float[3];
        private readonly double[] _gyroBias = new double[3];
        private readonly double[] _biasAccumulator = new double[3];
        private readonly double[] _biasSquareAccumulator = new double[3];
        private readonly double[] _accAccumulator = new double[3];
        private readonly double[] _accelFiltered = new double[3];
        private double[] _magCenterImu = new double[3];
        private double[][] _magCorrection;
        private double _magInputScale = 50.0;
        private double _headingRef;
        private double _yawSign = 1.0;

        private IntPtr _device = IntPtr.Zero;
        private Thread _readThread;
        private volatile bool _running;
        private bool _biasReady;
        private volatile bool _calibrating;
        private volatile bool _recalibrationRequested;
        private int _biasSampleCount;
        private uint _lastTick;
        private bool _hasLastTick;
        private bool _accelReady;
        // 校准时刻的倾斜校正量，把重力先转正到以 +Y 为竖直的坐标系
        private double _tiltCos = 1.0;
        private double _tiltSin = 0.0;

        /// <summary>最近一次失败原因，供界面或日志显示。</summary>
        public string LastError { get; private set; }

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
            _biasReady = false;
            _biasSampleCount = 0;
            _recalibrationRequested = false;
            _calibrating = false;
            _accelReady = false;
            Array.Clear(_gyroBias, 0, _gyroBias.Length);
            Array.Clear(_biasAccumulator, 0, _biasAccumulator.Length);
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
                _headingRef = data.Reference.HeadingDeg;
                _yawSign = primary.YawSign ?? 1.0;
                if (!IsFinite(_yawSign))
                {
                    throw new InvalidDataException("Yaw 符号配置无效");
                }

                double tiltAngle = Math.Atan2(data.Reference.Gravity[2], data.Reference.Gravity[1]);
                _tiltCos = Math.Cos(tiltAngle);
                _tiltSin = Math.Sin(tiltAngle);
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
        /// 40 为设备时间戳。陀螺仪扣除零偏后按 dt 积分成角度。
        /// </summary>
        private void ProcessSensorPacket(byte[] packet)
        {
            double accX = BitConverter.ToSingle(packet, 4);
            double accY = BitConverter.ToSingle(packet, 8);
            double accZ = BitConverter.ToSingle(packet, 12);
            // double gyroX = BitConverter.ToSingle(packet, 16);
            // double gyroY = BitConverter.ToSingle(packet, 20);
            // double gyroZ = BitConverter.ToSingle(packet, 24);
            // uint tick = BitConverter.ToUInt32(packet, 40);
            double magX = BitConverter.ToSingle(packet, 32);
            double magY = BitConverter.ToSingle(packet, 36);
            double magZ = BitConverter.ToSingle(packet, 52);

            if (!IsFinite(accX) || !IsFinite(accY) || !IsFinite(accZ) ||
                !IsFinite(magX) || !IsFinite(magY) || !IsFinite(magZ))
            {
                return;
            }

            /*
            // 收到重校准请求时，先清零姿态再重新采集静止样本
            if (_recalibrationRequested)
            {
                _recalibrationRequested = false;
                BeginCalibration();
            }

            // 校准期间只累计零偏与重力方向，不输出角度
            if (_calibrating)
            {
                _biasAccumulator[0] += gyroX;
                _biasAccumulator[1] += gyroY;
                _biasAccumulator[2] += gyroZ;
                _biasSquareAccumulator[0] += gyroX * gyroX;
                _biasSquareAccumulator[1] += gyroY * gyroY;
                _biasSquareAccumulator[2] += gyroZ * gyroZ;
                _accAccumulator[0] += accX;
                _accAccumulator[1] += accY;
                _accAccumulator[2] += accZ;
                _biasSampleCount++;
                if (_biasSampleCount >= CalibrationSampleCount)
                {
                    FinishCalibration();
                }
                return;
            }
            */

            /*
            // 首帧只记录时间戳，避免产生一个巨大的 dt
            if (!_hasLastTick)
            {
                _lastTick = tick;
                _hasLastTick = true;
                return;
            }

            uint delta = unchecked(tick - _lastTick);
            _lastTick = tick;
            double dt = delta * TickToSeconds;
            // 过滤异常间隔：乱序、重复或明显过期的帧不参与积分
            if (delta == 0 || dt <= 0 || dt > 0.2)
            {
                return;
            }

            UpdateBias(gyroX, gyroY, gyroZ, dt);
            */
            UpdateAccelFilter(accX, accY, accZ);

            /*
            // Yaw 仍由角速度积分；Pitch/Roll 全部来自加速度计的重力方向
            double yawRate = gyroY - _gyroBias[1];
            */
            double roll;
            double pitch;
            UpdateTilt(out roll, out pitch);

            // 磁力计经完整椭球校正后计算绝对航向，最终输出再按当前体轴取号。
            double yaw;
            bool yawValid = TryUpdateMagYaw(magX, magY, magZ, out yaw);

            lock (_sync)
            {
                _euler[0] = (float)(-roll);
                _euler[1] = (float)pitch;
                // _euler[2] += (float)(yawRate * dt);
                if (yawValid)
                {
                    _euler[2] = (float)yaw;
                }
            }
        }

        /// <summary>
        /// 用重力方向求 Pitch/Roll。
        /// 先把重力绕 X 轴转正，使校准时刻的重力落在 +Y，
        /// 于是 Roll 为 X/Y 平面极角（值域 ±180，翻转点正好在 Pitch ±90），
        /// Pitch 由 Z 分量取反正弦（±90 内单调，越过 ±90 后折回）。
        /// </summary>
        private void UpdateTilt(out double roll, out double pitch)
        {
            double mx = _accelFiltered[0];
            double my = _accelFiltered[1];
            double mz = _accelFiltered[2];

            // Rx(-tilt) 作用后的 Y、Z 分量，X 分量在绕 X 旋转时不变
            double uy = _tiltCos * my + _tiltSin * mz;
            double uz = -_tiltSin * my + _tiltCos * mz;

            double norm = Math.Sqrt(mx * mx + my * my + mz * mz);
            if (norm < 1e-6)
            {
                roll = 0.0;
                pitch = 0.0;
                return;
            }

            roll = Math.Atan2(-mx, uy) * RadToDeg;

            double sinPitch = -uz / norm;
            if (sinPitch > 1.0)
            {
                sinPitch = 1.0;
            }
            else if (sinPitch < -1.0)
            {
                sinPitch = -1.0;
            }
            pitch = Math.Asin(sinPitch) * RadToDeg;
        }

        private bool TryUpdateMagYaw(double magX, double magY, double magZ, out double yaw)
        {
            yaw = 0.0;
            double accNorm = Math.Sqrt(
                _accelFiltered[0] * _accelFiltered[0] +
                _accelFiltered[1] * _accelFiltered[1] +
                _accelFiltered[2] * _accelFiltered[2]);
            if (accNorm < 1e-6)
            {
                return false;
            }

            // IMU=(-磁Y, +磁X, -磁Z)，随后应用完整约束椭球校正。
            double fieldX = -magY;
            double fieldY = magX;
            double fieldZ = -magZ;
            double normalizedX = (fieldX - _magCenterImu[0]) / _magInputScale;
            double normalizedY = (fieldY - _magCenterImu[1]) / _magInputScale;
            double normalizedZ = (fieldZ - _magCenterImu[2]) / _magInputScale;
            double correctedX =
                _magCorrection[0][0] * normalizedX +
                _magCorrection[0][1] * normalizedY +
                _magCorrection[0][2] * normalizedZ;
            double correctedY =
                _magCorrection[1][0] * normalizedX +
                _magCorrection[1][1] * normalizedY +
                _magCorrection[1][2] * normalizedZ;
            double correctedZ =
                _magCorrection[2][0] * normalizedX +
                _magCorrection[2][1] * normalizedY +
                _magCorrection[2][2] * normalizedZ;

            double gravityX = _accelFiltered[0] / accNorm;
            double gravityY = _accelFiltered[1] / accNorm;
            double gravityZ = _accelFiltered[2] / accNorm;
            double uprightY = _tiltCos * gravityY + _tiltSin * gravityZ;
            double uprightZ = -_tiltSin * gravityY + _tiltCos * gravityZ;
            double roll = Math.Atan2(-gravityX, uprightY);
            double sinPitch = -uprightZ;
            if (sinPitch > 1.0)
            {
                sinPitch = 1.0;
            }
            else if (sinPitch < -1.0)
            {
                sinPitch = -1.0;
            }
            double pitch = Math.Asin(sinPitch);

            // 与 Python 相同，先消除安装倾角，再依次补偿 Roll 和 Pitch。
            double tiltedY = _tiltCos * correctedY + _tiltSin * correctedZ;
            double tiltedZ = -_tiltSin * correctedY + _tiltCos * correctedZ;
            double cosRoll = Math.Cos(roll);
            double sinRoll = -Math.Sin(roll);
            double leveledX = cosRoll * correctedX - sinRoll * tiltedY;
            double leveledRollY = sinRoll * correctedX + cosRoll * tiltedY;
            double cosPitch = Math.Cos(pitch);
            double sinPitchValue = Math.Sin(pitch);
            double leveledZ = sinPitchValue * leveledRollY + cosPitch * tiltedZ;

            double planar = Math.Sqrt(leveledX * leveledX + leveledZ * leveledZ);
            double fieldNorm = Math.Sqrt(
                correctedX * correctedX + correctedY * correctedY + correctedZ * correctedZ);
            if (planar < 0.2 * fieldNorm || planar < 1e-6)
            {
                return false;
            }

            double heading = Math.Atan2(leveledX, leveledZ) * RadToDeg;
            // Python 内部 Yaw=-YAW_SIGN*delta，最终输出再取负。
            yaw = Wrap180(_yawSign * (heading - _headingRef));
            return true;
        }

        /// <summary>把角度归一化到 ±180 度。</summary>
        private static double Wrap180(double degrees)
        {
            double value = degrees % 360.0;
            if (value > 180.0)
            {
                value -= 360.0;
            }
            else if (value < -180.0)
            {
                value += 360.0;
            }
            return value;
        }

        /// <summary>对加速度做一阶低通，减小重力计算的抖动。</summary>
        private void UpdateAccelFilter(double accX, double accY, double accZ)
        {
            if (!_accelReady)
            {
                _accelFiltered[0] = accX;
                _accelFiltered[1] = accY;
                _accelFiltered[2] = accZ;
                _accelReady = true;
                return;
            }
            _accelFiltered[0] += (accX - _accelFiltered[0]) * AccelLowPassAlpha;
            _accelFiltered[1] += (accY - _accelFiltered[1]) * AccelLowPassAlpha;
            _accelFiltered[2] += (accZ - _accelFiltered[2]) * AccelLowPassAlpha;
        }

        /// <summary>
        /// 请求重新校准：清零当前角度并重新采集静止样本估计零偏。
        /// 只影响零偏与角度零点，不改变上层方位计算方式。
        /// </summary>
        public void Recalibrate()
        {
            if (!_running)
            {
                return;
            }
            // _recalibrationRequested = true;
            _recalibrationRequested = false;
            _calibrating = false;
            _accelReady = false;
            lock (_sync)
            {
                Array.Clear(_euler, 0, _euler.Length);
            }
        }

        /// <summary>开始一次校准，清空累计值与姿态。</summary>
        private void BeginCalibration()
        {
            Array.Clear(_biasAccumulator, 0, _biasAccumulator.Length);
            Array.Clear(_biasSquareAccumulator, 0, _biasSquareAccumulator.Length);
            Array.Clear(_accAccumulator, 0, _accAccumulator.Length);
            _accelReady = false;
            _biasSampleCount = 0;
            _biasReady = false;
            _hasLastTick = false;
            lock (_sync)
            {
                Array.Clear(_euler, 0, _euler.Length);
            }
            _calibrating = true;
        }

        /// <summary>
        /// 校准结束：若采集期间角速度波动过大，说明设备在动，
        /// 丢弃本次数据重新采集；否则用均值写入零偏并恢复积分。
        /// </summary>
        private void FinishCalibration()
        {
            int count = _biasSampleCount > 0 ? _biasSampleCount : 1;
            if (count >= 2)
            {
                for (int axis = 0; axis < 3; axis++)
                {
                    double mean = _biasAccumulator[axis] / count;
                    double variance = _biasSquareAccumulator[axis] / count - mean * mean;
                    if (variance > 0 && Math.Sqrt(variance) > CalibrationMaxStdDps)
                    {
                        // 检测到运动，保留校准状态并从头采集
                        BeginCalibration();
                        return;
                    }
                }
            }

            _gyroBias[0] = _biasAccumulator[0] / count;
            _gyroBias[1] = _biasAccumulator[1] / count;
            _gyroBias[2] = _biasAccumulator[2] / count;

            // 记录校准时刻的重力方向作为倾角零点，抵消眼镜佩戴倾斜
            double gx = _accAccumulator[0] / count;
            double gy = _accAccumulator[1] / count;
            double gz = _accAccumulator[2] / count;
            if (Math.Sqrt(gx * gx + gy * gy + gz * gz) < 1e-6)
            {
                gx = 0.0;
                gy = 1.0;
                gz = 0.0;
            }
            _accelFiltered[0] = gx;
            _accelFiltered[1] = gy;
            _accelFiltered[2] = gz;
            _accelReady = true;

            // 记录校准时刻的倾斜量，用于把重力转正到 +Y 竖直坐标系
            double tiltAngle = Math.Atan2(gz, gy);
            _tiltCos = Math.Cos(tiltAngle);
            _tiltSin = Math.Sin(tiltAngle);

            _biasReady = true;
            _hasLastTick = false;
            _calibrating = false;
        }

        /// <summary>
        /// 仅在接近静止时缓慢更新零偏，运动过程中不介入，避免吃掉真实角速度。
        /// 更新步长按 dt 与时间常数换算，使收敛速度与采样率无关。
        /// </summary>
        private void UpdateBias(double gyroX, double gyroY, double gyroZ, double dt)
        {
            if (!_biasReady)
            {
                return;
            }
            if (Math.Abs(gyroX) > BiasUpdateThresholdDps ||
                Math.Abs(gyroY) > BiasUpdateThresholdDps ||
                Math.Abs(gyroZ) > BiasUpdateThresholdDps)
            {
                return;
            }

            double alpha = dt / BiasTimeConstantSeconds;
            if (alpha > 1.0)
            {
                alpha = 1.0;
            }
            _gyroBias[0] += (gyroX - _gyroBias[0]) * alpha;
            _gyroBias[1] += (gyroY - _gyroBias[1]) * alpha;
            _gyroBias[2] += (gyroZ - _gyroBias[2]) * alpha;
        }

        private static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
