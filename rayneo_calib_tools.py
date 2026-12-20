"""RayNeo 标定共用的向量、姿态与磁航向计算工具，不包含命令行标定流程。"""

import math

# yaw 符号：若左右方向与预期相反，把它改成 -1.0
YAW_SIGN = 1.0


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(a):
    return math.sqrt(dot(a, a))


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mag_to_imu(vector):
    """磁字段转 IMU：IMU=(-磁Y, +磁X, -磁Z)，符号由三轮物理一致性确定。"""
    return (-vector[1], vector[0], -vector[2])


def imu_to_mag(vector):
    """上述正交变换的逆变换。"""
    return (vector[1], -vector[0], -vector[2])


def unit(a):
    length = norm(a)
    if length < 1e-9:
        return (0.0, 0.0, 0.0)
    return (a[0] / length, a[1] / length, a[2] / length)


def solve_linear(matrix, rhs):
    """高斯消元解小型线性方程组，用于最小二乘法的法方程。"""
    size = len(rhs)
    a = [list(row) + [rhs[i]] for i, row in enumerate(matrix)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda r: abs(a[r][column]))
        if abs(a[pivot][column]) < 1e-12:
            raise ValueError("法方程奇异，样本姿态不足")
        a[column], a[pivot] = a[pivot], a[column]
        for row in range(column + 1, size):
            factor = a[row][column] / a[column][column]
            for k in range(column, size + 1):
                a[row][k] -= factor * a[column][k]
    result = [0.0] * size
    for row in range(size - 1, -1, -1):
        total = a[row][size] - sum(a[row][k] * result[k] for k in range(row + 1, size))
        result[row] = total / a[row][row]
    return result


def tilt_angles(acc, gravity_ref):
    """在 X右/Y上/Z后体轴中求姿态：右倾 Roll 为正，抬头 Pitch 为正。

    先把重力绕 X 转正；Roll 用 -X/Y 极角，Pitch 用 -Z 分量。
    """
    tilt = math.atan2(gravity_ref[2], gravity_ref[1])
    cosine = math.cos(tilt)
    sine = math.sin(tilt)
    gravity = unit(acc)
    ux = gravity[0]
    uy = cosine * gravity[1] + sine * gravity[2]
    uz = -sine * gravity[1] + cosine * gravity[2]
    roll = math.atan2(-ux, uy)
    pitch = math.asin(max(-1.0, min(1.0, -uz)))
    return roll, pitch


def leveled_imu_field(acc, field, gravity_ref):
    """把已经在 IMU 坐标中的磁向量完整消除安装偏角、滚转和俯仰。"""
    roll, pitch = tilt_angles(acc, gravity_ref)

    # 先转到校准时的体轴坐标：Rx(-tilt)
    tilt = math.atan2(gravity_ref[2], gravity_ref[1])
    cos_t = math.cos(tilt)
    sin_t = math.sin(tilt)
    corrected = (
        field[0],
        cos_t * field[1] + sin_t * field[2],
        -sin_t * field[1] + cos_t * field[2],
    )

    # 对外 Roll 为右倾正，倾斜补偿对应 Rz(-roll)，随后 Rx(+pitch)
    cos_r = math.cos(roll)
    sin_r = -math.sin(roll)
    after_roll = (
        cos_r * corrected[0] - sin_r * corrected[1],
        sin_r * corrected[0] + cos_r * corrected[1],
        corrected[2],
    )
    cos_p = math.cos(pitch)
    sin_p = math.sin(pitch)
    return (
        after_roll[0],
        cos_p * after_roll[1] - sin_p * after_roll[2],
        sin_p * after_roll[1] + cos_p * after_roll[2],
    )


def leveled_field(acc, mag, offset, gravity_ref):
    """原始磁字段先转换到 IMU 坐标，再进行完整倾斜补偿。"""
    field = mag_to_imu(sub(mag, offset))
    return leveled_imu_field(acc, field, gravity_ref)


def heading_from_imu(acc, field, gravity_ref):
    """由已校正的 IMU 磁向量求水平参考系航向角。"""
    leveled = leveled_imu_field(acc, field, gravity_ref)
    return math.degrees(math.atan2(leveled[0], leveled[2]))


def heading_from(acc, mag, offset, gravity_ref):
    """求水平参考系里的磁航向角，单位度。"""
    field = mag_to_imu(sub(mag, offset))
    return heading_from_imu(acc, field, gravity_ref)


def yaw_from_imu(acc, field, gravity_ref, heading_ref):
    """由已校正的 IMU 磁向量求 Yaw，X右/Y上/Z后体轴中右转为正。"""
    horizontal = leveled_imu_field(acc, field, gravity_ref)
    planar = math.hypot(horizontal[0], horizontal[2])
    if planar < 0.2 * norm(field) or planar < 1e-6:
        return None

    heading = math.degrees(math.atan2(horizontal[0], horizontal[2]))
    delta = heading - heading_ref
    while delta > 180.0:
        delta -= 360.0
    while delta < -180.0:
        delta += 360.0
    # YAW_SIGN=-1 可整体反向
    return -YAW_SIGN * delta


def yaw_from(acc, mag, offset, gravity_ref, heading_ref):
    """原始磁字段先转换到 IMU 坐标，再求相对参考朝向的 Yaw。"""
    field = mag_to_imu(sub(mag, offset))
    return yaw_from_imu(acc, field, gravity_ref, heading_ref)


def reference_from(acc_mean, mag_mean, offset):
    """由参考姿势求重力单位向量与磁航向零点。"""
    return unit(acc_mean), heading_from(acc_mean, mag_mean, offset, unit(acc_mean))
