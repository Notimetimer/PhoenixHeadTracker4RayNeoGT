using System;

namespace PhoenixHeadTracker
{
    /// <summary>
    /// 陀螺仪积分加加速度计、磁力计互补校正的姿态解算。
    /// 与 Python 端雷鸟姿态显示.py 的 GyroAhrs 使用同一套坐标与符号约定：
    /// 内部为 X 右、Y 上、Z 后，输出时再按项目习惯取号。
    /// </summary>
    internal sealed class RayNeoAhrs
    {
        private const double RadToDeg = 57.29577951308232;
        private const double DegToRad = 0.017453292519943295;

        private static readonly double[] UnitY = { 0.0, 1.0, 0.0 };

        private readonly double[] _quaternion = { 1.0, 0.0, 0.0, 0.0 };
        private readonly double[] _inverse = new double[4];
        private readonly double[] _delta = new double[4];
        private readonly double[] _work = new double[4];
        private readonly double[] _rate = new double[3];
        private readonly double[] _predictedUp = new double[3];
        private readonly double[] _measuredUp = new double[3];
        private readonly double[] _correction = new double[3];
        private readonly double[] _magBody = new double[3];
        private readonly double[] _gravityRef = { 0.0, 1.0, 0.0 };
        private readonly double[] _magWorld = new double[3];

        private double _headingRef;
        private double _yawSign = 1.0;
        // 连续航向：对外输出不截断，只在内部比较时使用 ±180 的短角差
        private double _yawUnwrapped;
        private bool _yawInitialized;

        /// <summary>加速度计校正增益，单位 1/s，时间常数约为其倒数。</summary>
        public double KpAcc = 0.95;

        /// <summary>磁力计航向校正增益，单位 1/s。</summary>
        public double KpYaw = 1.2;

        /// <summary>
        /// 用启动时采集的参考重力、参考磁向量与航向零点建立初始姿态，
        /// 使启动瞬间三个角度都为零。
        /// </summary>
        public void Initialize(double[] gravityRef, double[] magRef, double headingRef, double yawSign)
        {
            Normalize(gravityRef, _gravityRef);
            _headingRef = headingRef;
            _yawSign = yawSign;
            _yawUnwrapped = 0.0;
            _yawInitialized = false;

            QuatFromVectors(_gravityRef, magRef, _quaternion);

            double[] unitMag = new double[3];
            Normalize(magRef, unitMag);
            Rotate(_quaternion, unitMag, _magWorld);
        }

        /// <summary>推进一个采样：陀螺积分后用加速度计修正倾斜，再用磁力计修正航向。</summary>
        public void Update(double[] acc, double[] gyroDps, double[] mag, double dt)
        {
            if (dt <= 0.0 || dt > 0.25)
            {
                return;
            }

            _rate[0] = gyroDps[0] * DegToRad;
            _rate[1] = gyroDps[1] * DegToRad;
            _rate[2] = gyroDps[2] * DegToRad;
            ApplyRate(_rate, dt);

            Conjugate(_quaternion, _inverse);
            Rotate(_inverse, UnitY, _predictedUp);
            Normalize(acc, _measuredUp);
            Cross(_measuredUp, _predictedUp, _correction);

            // 只保留倾斜分量，避免加速度计干扰航向
            double vertical = Dot(_correction, _predictedUp);
            _correction[0] = (_correction[0] - vertical * _predictedUp[0]) * KpAcc;
            _correction[1] = (_correction[1] - vertical * _predictedUp[1]) * KpAcc;
            _correction[2] = (_correction[2] - vertical * _predictedUp[2]) * KpAcc;

            // 磁力计以纯磁算法的航向为目标，只绕竖直轴慢速修正
            double measuredYaw;
            if (TryYawFromImu(acc, mag, out measuredYaw))
            {
                Rotate(_inverse, _magWorld, _magBody);
                double estimatedYaw;
                if (TryYawFromImu(_predictedUp, _magBody, out estimatedYaw))
                {
                    double delta = Wrap180(measuredYaw - estimatedYaw) * DegToRad;
                    _correction[0] += KpYaw * delta * _predictedUp[0];
                    _correction[1] += KpYaw * delta * _predictedUp[1];
                    _correction[2] += KpYaw * delta * _predictedUp[2];
                }
            }

            ApplyRate(_correction, dt);
        }

        /// <summary>返回内部定义的 Roll、Pitch、Yaw，单位度，尚未按输出习惯取号。</summary>
        public void GetAngles(out double roll, out double pitch, out double yaw)
        {
            Conjugate(_quaternion, _inverse);
            Rotate(_inverse, UnitY, _predictedUp);
            TiltAngles(_predictedUp, _gravityRef, out roll, out pitch);
            roll *= RadToDeg;
            pitch *= RadToDeg;

            Rotate(_inverse, _magWorld, _magBody);
            double wrapped;
            if (TryYawFromImu(_predictedUp, _magBody, out wrapped))
            {
                // 输出连续航向：只累加最短角差，跨 ±180 时不再翻回负值
                if (!_yawInitialized)
                {
                    _yawUnwrapped = wrapped;
                    _yawInitialized = true;
                }
                else
                {
                    _yawUnwrapped += Wrap180(wrapped - Wrap180(_yawUnwrapped));
                }
                yaw = _yawUnwrapped;
            }
            else
            {
                yaw = _yawInitialized ? _yawUnwrapped : 0.0;
            }
        }

        /// <summary>由参考重力和参考磁向量求航向零点，供校准使用。</summary>
        public static double HeadingFromImu(double[] acc, double[] field, double[] gravityRef)
        {
            double tilt = Math.Atan2(gravityRef[2], gravityRef[1]);
            double cosTilt = Math.Cos(tilt);
            double sinTilt = Math.Sin(tilt);

            double[] gravity = new double[3];
            Normalize(acc, gravity);
            double roll = Math.Atan2(-gravity[0], cosTilt * gravity[1] + sinTilt * gravity[2]);
            double sinPitch = -(-sinTilt * gravity[1] + cosTilt * gravity[2]);
            if (sinPitch > 1.0)
            {
                sinPitch = 1.0;
            }
            else if (sinPitch < -1.0)
            {
                sinPitch = -1.0;
            }
            double pitch = Math.Asin(sinPitch);

            double[] leveled = new double[3];
            LevelField(field, roll, pitch, cosTilt, sinTilt, leveled);
            return Math.Atan2(leveled[0], leveled[2]) * RadToDeg;
        }

        private bool TryYawFromImu(double[] acc, double[] field, out double yaw)
        {
            yaw = 0.0;
            double roll;
            double pitch;
            TiltAngles(acc, _gravityRef, out roll, out pitch);

            double tilt = Math.Atan2(_gravityRef[2], _gravityRef[1]);
            LevelField(field, roll, pitch, Math.Cos(tilt), Math.Sin(tilt), _magBody);

            double planar = Math.Sqrt(_magBody[0] * _magBody[0] + _magBody[2] * _magBody[2]);
            double norm = Math.Sqrt(field[0] * field[0] + field[1] * field[1] + field[2] * field[2]);
            if (planar < 0.2 * norm || planar < 1e-6)
            {
                return false;
            }

            double heading = Math.Atan2(_magBody[0], _magBody[2]) * RadToDeg;
            yaw = -_yawSign * Wrap180(heading - _headingRef);
            return true;
        }

        private static void TiltAngles(double[] acc, double[] gravityRef, out double roll, out double pitch)
        {
            double tilt = Math.Atan2(gravityRef[2], gravityRef[1]);
            double cosTilt = Math.Cos(tilt);
            double sinTilt = Math.Sin(tilt);

            double norm = Math.Sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
            if (norm < 1e-9)
            {
                roll = 0.0;
                pitch = 0.0;
                return;
            }

            double ux = acc[0] / norm;
            double uy = (cosTilt * acc[1] + sinTilt * acc[2]) / norm;
            double uz = (-sinTilt * acc[1] + cosTilt * acc[2]) / norm;

            roll = Math.Atan2(-ux, uy);

            double sinPitch = -uz;
            if (sinPitch > 1.0)
            {
                sinPitch = 1.0;
            }
            else if (sinPitch < -1.0)
            {
                sinPitch = -1.0;
            }
            pitch = Math.Asin(sinPitch);
        }

        /// <summary>消除安装倾角、Roll 和 Pitch，把磁向量转到水平参考系。</summary>
        private static void LevelField(double[] field, double roll, double pitch,
                                       double cosTilt, double sinTilt, double[] result)
        {
            double cx = field[0];
            double cy = cosTilt * field[1] + sinTilt * field[2];
            double cz = -sinTilt * field[1] + cosTilt * field[2];

            double cosRoll = Math.Cos(roll);
            double sinRoll = -Math.Sin(roll);
            double afterX = cosRoll * cx - sinRoll * cy;
            double afterY = sinRoll * cx + cosRoll * cy;

            double cosPitch = Math.Cos(pitch);
            double sinPitch = Math.Sin(pitch);
            result[0] = afterX;
            result[1] = cosPitch * afterY - sinPitch * cz;
            result[2] = sinPitch * afterY + cosPitch * cz;
        }

        private void ApplyRate(double[] rate, double dt)
        {
            double half = 0.5 * dt;
            _delta[0] = 1.0;
            _delta[1] = rate[0] * half;
            _delta[2] = rate[1] * half;
            _delta[3] = rate[2] * half;

            Multiply(_quaternion, _delta, _work);
            NormalizeQuat(_work, _quaternion);
        }

        /// <summary>构造把 up 转到 +Y、把磁水平分量转到 +Z 的四元数。</summary>
        private static void QuatFromVectors(double[] up, double[] heading, double[] quaternion)
        {
            double[] unitUp = new double[3];
            Normalize(up, unitUp);

            double projection = Dot(heading, unitUp);
            double[] planar = new double[3];
            planar[0] = heading[0] - projection * unitUp[0];
            planar[1] = heading[1] - projection * unitUp[1];
            planar[2] = heading[2] - projection * unitUp[2];
            double[] side = new double[3];
            Normalize(planar, side);
            double[] third = new double[3];
            Cross(unitUp, side, third);

            double[][] body = { unitUp, side, third };
            double[][] target = {
                new double[] { 0.0, 0.0, 1.0 },
                new double[] { 1.0, 0.0, 0.0 },
                new double[] { 0.0, 1.0, 0.0 }
            };

            double[][] matrix = new double[3][];
            for (int i = 0; i < 3; i++)
            {
                matrix[i] = new double[3];
                for (int j = 0; j < 3; j++)
                {
                    double sum = 0.0;
                    for (int k = 0; k < 3; k++)
                    {
                        sum += target[i][k] * body[k][j];
                    }
                    matrix[i][j] = sum;
                }
            }

            double trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
            if (trace > 0.0)
            {
                double s = Math.Sqrt(trace + 1.0) * 2.0;
                quaternion[0] = 0.25 * s;
                quaternion[1] = (matrix[2][1] - matrix[1][2]) / s;
                quaternion[2] = (matrix[0][2] - matrix[2][0]) / s;
                quaternion[3] = (matrix[1][0] - matrix[0][1]) / s;
            }
            else if (matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2])
            {
                double s = Math.Sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0;
                quaternion[0] = (matrix[2][1] - matrix[1][2]) / s;
                quaternion[1] = 0.25 * s;
                quaternion[2] = (matrix[0][1] + matrix[1][0]) / s;
                quaternion[3] = (matrix[0][2] + matrix[2][0]) / s;
            }
            else if (matrix[1][1] > matrix[2][2])
            {
                double s = Math.Sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0;
                quaternion[0] = (matrix[0][2] - matrix[2][0]) / s;
                quaternion[1] = (matrix[0][1] + matrix[1][0]) / s;
                quaternion[2] = 0.25 * s;
                quaternion[3] = (matrix[1][2] + matrix[2][1]) / s;
            }
            else
            {
                double s = Math.Sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0;
                quaternion[0] = (matrix[1][0] - matrix[0][1]) / s;
                quaternion[1] = (matrix[0][2] + matrix[2][0]) / s;
                quaternion[2] = (matrix[1][2] + matrix[2][1]) / s;
                quaternion[3] = 0.25 * s;
            }
            NormalizeQuat(quaternion, quaternion);
        }

        private static void Multiply(double[] a, double[] b, double[] result)
        {
            double aw = a[0], ax = a[1], ay = a[2], az = a[3];
            double bw = b[0], bx = b[1], by = b[2], bz = b[3];
            result[0] = aw * bw - ax * bx - ay * by - az * bz;
            result[1] = aw * bx + ax * bw + ay * bz - az * by;
            result[2] = aw * by - ax * bz + ay * bw + az * bx;
            result[3] = aw * bz + ax * by - ay * bx + az * bw;
        }

        private static void Conjugate(double[] q, double[] result)
        {
            result[0] = q[0];
            result[1] = -q[1];
            result[2] = -q[2];
            result[3] = -q[3];
        }

        private static void Rotate(double[] q, double[] v, double[] result)
        {
            double[] qv = { q[1], q[2], q[3] };
            double[] t = new double[3];
            Cross(qv, v, t);
            t[0] *= 2.0;
            t[1] *= 2.0;
            t[2] *= 2.0;
            double[] c = new double[3];
            Cross(qv, t, c);
            result[0] = v[0] + q[0] * t[0] + c[0];
            result[1] = v[1] + q[0] * t[1] + c[1];
            result[2] = v[2] + q[0] * t[2] + c[2];
        }

        private static void NormalizeQuat(double[] source, double[] result)
        {
            double length = Math.Sqrt(
                source[0] * source[0] + source[1] * source[1] +
                source[2] * source[2] + source[3] * source[3]);
            if (length < 1e-12)
            {
                result[0] = 1.0;
                result[1] = 0.0;
                result[2] = 0.0;
                result[3] = 0.0;
                return;
            }
            result[0] = source[0] / length;
            result[1] = source[1] / length;
            result[2] = source[2] / length;
            result[3] = source[3] / length;
        }

        private static void Normalize(double[] source, double[] result)
        {
            double length = Math.Sqrt(
                source[0] * source[0] + source[1] * source[1] + source[2] * source[2]);
            if (length < 1e-9)
            {
                result[0] = 0.0;
                result[1] = 1.0;
                result[2] = 0.0;
                return;
            }
            result[0] = source[0] / length;
            result[1] = source[1] / length;
            result[2] = source[2] / length;
        }

        private static double Dot(double[] a, double[] b)
        {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        }

        private static void Cross(double[] a, double[] b, double[] result)
        {
            double x = a[1] * b[2] - a[2] * b[1];
            double y = a[2] * b[0] - a[0] * b[2];
            double z = a[0] * b[1] - a[1] * b[0];
            result[0] = x;
            result[1] = y;
            result[2] = z;
        }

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
    }
}
