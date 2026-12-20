#!/usr/bin/env python3
"""RayNeo 转圈标定：静止校准 IMU 参考，再用三种头姿转圈校准磁力计。

流程：
A. 平视前方，自动等待稳定静止，估计陀螺零偏、重力参考和 X 轴安装偏角；
B1/B2/B3. 用三种不同头姿转圈，陀螺仪累计满指定圈数后自动结束；
    记录点按陀螺仪角间距选取，不使用固定采集时长；
C. 联合三轮圆心做冗余最小二乘，求三维硬磁偏置并写配置和样本 CSV。

"""

import argparse
import csv
import json
import math
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from rayneo_sensor_recorder import (
    COMMAND_IMU_OFF,
    COMMAND_IMU_ON,
    HidApi,
    PacketAssembler,
    parse_sensor_packet,
)
from rayneo_calib_tools import (
    cross,
    dot,
    heading_from,
    imu_to_mag,
    mag_to_imu,
    norm,
    solve_linear,
    sub,
    unit,
)

READ_TIMEOUT_MS = 100
STILL_RATE_DPS = 2.0
TURN_ACTIVE_DPS = 1.5


def beep(frequency=1000, duration=180):
    try:
        import winsound
        winsound.PlaySound("SystemAsterisk", winsound.SND_ALIAS | winsound.SND_ASYNC)
    except Exception:
        print("\a", end="", flush=True)


def make_sample(stage, now, sample):
    return {
        "stage": stage,
        "time": now,
        "acc": sample.acceleration,
        "gyro": sample.gyroscope_dps,
        "mag": sample.magnet,
    }


def mean_vectors(vectors):
    count = len(vectors)
    return tuple(sum(v[i] for v in vectors) / count for i in range(3))


def plane_basis(axis):
    """为世界竖直轴构造水平面正交基。"""
    helper = (1.0, 0.0, 0.0) if abs(axis[0]) < 0.8 else (0.0, 1.0, 0.0)
    e1 = unit(cross(axis, helper))
    e2 = unit(cross(axis, e1))
    return e1, e2


def fit_circle(points):
    """代数圆拟合，返回圆心、半径、径向 RMS 和总转角。"""
    if len(points) < 20:
        raise ValueError("转圈样本太少")
    normal = [[0.0] * 3 for _ in range(3)]
    rhs = [0.0] * 3
    for x, y in points:
        row = (x, y, 1.0)
        target = -(x * x + y * y)
        for i in range(3):
            rhs[i] += row[i] * target
            for j in range(3):
                normal[i][j] += row[i] * row[j]
    d, e, f = solve_linear(normal, rhs)
    center = (-d / 2.0, -e / 2.0)
    radius = math.sqrt(max(center[0] ** 2 + center[1] ** 2 - f, 0.0))
    residuals = [
        abs(math.hypot(x - center[0], y - center[1]) - radius)
        for x, y in points
    ]
    rms = math.sqrt(sum(value * value for value in residuals) / len(residuals))
    angles = []
    previous = None
    unwrapped = 0.0
    for x, y in points:
        angle = math.atan2(y - center[1], x - center[0])
        if previous is not None:
            delta = angle - previous
            while delta > math.pi:
                delta -= 2.0 * math.pi
            while delta < -math.pi:
                delta += 2.0 * math.pi
            unwrapped += delta
        previous = angle
        angles.append(unwrapped)
    coverage = math.degrees(max(angles) - min(angles))
    return center, radius, rms, coverage


def robust_circle(points):
    result = fit_circle(points)
    center, radius, rms, coverage = result
    threshold = max(3.0 * rms, 1.0)
    filtered = [
        (x, y) for x, y in points
        if abs(math.hypot(x - center[0], y - center[1]) - radius) <= threshold
    ]
    if len(filtered) >= 0.7 * len(points) and len(filtered) >= 20:
        return fit_circle(filtered), filtered
    return result, points


def project_turn(samples, bias=(0.0, 0.0, 0.0)):
    """把一轮转圈磁数据投影到水平面，返回圆拟合与中间量。"""
    acc_mean = mean_vectors([s["acc"] for s in samples])
    vertical = unit(acc_mean)
    e1, e2 = plane_basis(vertical)
    points = []
    z_values = []
    for sample in samples:
        # 加速度是 IMU 坐标，磁数据必须先做同样的坐标统一
        mag = mag_to_imu(sub(sample["mag"], bias))
        points.append((dot(mag, e1), dot(mag, e2)))
        z_values.append(dot(mag, vertical))
    (center, radius, rms, coverage), filtered = robust_circle(points)
    center3 = tuple(center[0] * e1[i] + center[1] * e2[i] for i in range(3))
    return {
        "vertical": vertical,
        "e1": e1,
        "e2": e2,
        "center": center,
        "center3": center3,
        "radius": radius,
        "rms": rms,
        "coverage": coverage,
        "z_mean": sum(z_values) / len(z_values),
        "points": points,
        "filtered": filtered,
    }


def solve_offset(turns):
    """联立 P_i*b=center_i 求三维偏置，P_i=I-v_i*v_i^T。"""
    normal = [[0.0] * 3 for _ in range(3)]
    rhs = [0.0] * 3
    for turn in turns:
        v = turn["vertical"]
        projection = [[(1.0 if i == j else 0.0) - v[i] * v[j] for j in range(3)] for i in range(3)]
        for i in range(3):
            for j in range(3):
                for k in range(3):
                    normal[i][j] += projection[k][i] * projection[k][j]
            rhs[i] += sum(projection[k][i] * turn["center3"][k] for k in range(3))
    return tuple(solve_linear(normal, rhs))


class Reader:
    def __init__(self, dll_path):
        self.dll_path = dll_path
        self.api = None
        self.device = 0
        self.assembler = PacketAssembler()
        self.started_at = 0.0

    def open(self):
        api = HidApi(self.dll_path)
        api.initialize()
        interfaces = api.enumerate_rayneo()
        if not interfaces:
            api.shutdown()
            raise RuntimeError("没有找到 RayNeo HID 接口")
        self.api = api
        self.device = api.open(interfaces[0])
        api.send_imu_command(self.device, COMMAND_IMU_ON)
        self.started_at = time.perf_counter()

    def read_available(self):
        count, raw = self.api.read(self.device, READ_TIMEOUT_MS)
        if count <= 0:
            return []
        self.assembler.append(raw)
        now = time.perf_counter() - self.started_at
        result = []
        for packet in self.assembler.packets():
            sample = parse_sensor_packet(packet, now, 0)
            if sample is not None:
                result.append((now, sample))
        return result

    def close(self):
        if self.api is not None and self.device:
            try:
                self.api.send_imu_command(self.device, COMMAND_IMU_OFF)
                self.api.close(self.device)
            except Exception:
                pass
        if self.api is not None:
            try:
                self.api.shutdown()
            except Exception:
                pass


def collect_window(reader, seconds):
    """采集一个短窗口，由调用方使用平均值而不是逐帧静止判定。"""
    deadline = time.perf_counter() + seconds
    collected = []
    while time.perf_counter() < deadline:
        collected.extend(reader.read_available())
    return collected


def collect_stable(reader, gyro_bias, stable_seconds):
    """用滑动窗口的平均角速度判断静止，允许窗口内轻微抖动。"""
    window = deque()
    while True:
        for now, sample in reader.read_available():
            window.append((now, sample))
            while window and now - window[0][0] > stable_seconds:
                window.popleft()
            if len(window) < 80 or now - window[0][0] < stable_seconds * 0.9:
                continue
            mean_gyro = mean_vectors([
                s.gyroscope_dps if gyro_bias is None else sub(s.gyroscope_dps, gyro_bias)
                for _, s in window
            ])
            if norm(mean_gyro) <= STILL_RATE_DPS:
                return list(window)


class TurnTracker:
    """陀螺仪累计转角，并按相对上一记录点的角位移选点。"""

    def __init__(self, stage, vertical, gyro_bias, target_turns, point_step_deg):
        self.stage = stage
        self.vertical = vertical
        self.gyro_bias = gyro_bias
        self.target_angle = 360.0 * target_turns
        self.point_step = point_step_deg
        self.angle = 0.0
        self.last_record_angle = 0.0
        self.last_time = None
        self.samples = []
        self.raw_count = 0

    def add(self, now, sample):
        self.raw_count += 1
        if self.last_time is None:
            self.last_time = now
            return False
        dt = now - self.last_time
        self.last_time = now
        if dt <= 0.0 or dt > 0.1:
            return False
        corrected = sub(sample.gyroscope_dps, self.gyro_bias)
        axis_rate = dot(corrected, self.vertical)
        if abs(axis_rate) < TURN_ACTIVE_DPS:
            return False
        self.angle += axis_rate * dt
        if abs(self.angle - self.last_record_angle) >= self.point_step:
            self.samples.append(make_sample(self.stage, now, sample))
            self.last_record_angle = self.angle
        return abs(self.angle) >= self.target_angle


def collect_turn(reader, tracker):
    next_report = 180.0
    while True:
        for now, sample in reader.read_available():
            done = tracker.add(now, sample)
            progress = abs(tracker.angle)
            if progress >= next_report and progress < tracker.target_angle:
                print("    已转 {:.0f}° / {:.0f}°，记录点 {}".format(
                    progress, tracker.target_angle, len(tracker.samples)), flush=True)
                next_report += 180.0
            if done:
                print("    已到 {:.0f}°，原始样本 {}，角间距记录点 {}".format(
                    tracker.angle, tracker.raw_count, len(tracker.samples)))
                return


def save_csv(path, samples):
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.writer(handle)
        writer.writerow(["stage", "time_s", "acc_x", "acc_y", "acc_z",
                         "gyro_x", "gyro_y", "gyro_z", "mag_x", "mag_y", "mag_z"])
        for sample in samples:
            writer.writerow([sample["stage"], sample["time"],
                             *sample["acc"], *sample["gyro"], *sample["mag"]])


def main():
    parser = argparse.ArgumentParser(description="RayNeo 静止 + 三姿势转圈标定")
    parser.add_argument("--turns", type=float, default=2.0, help="每轮净转圈数")
    parser.add_argument("--point-step-deg", type=float, default=2.0, help="相邻记录点的角间距")
    root = Path(__file__).resolve().parent
    default_output = root / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "rayneo_mag_calibration.json"
    parser.add_argument("--output", type=Path, default=default_output)
    parser.add_argument("--samples", type=Path, default=None)
    args = parser.parse_args()

    dll_path = root / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll"
    samples = []
    reader = Reader(dll_path)
    reader.open()
    try:
        input("[A] 平视前方，按回车后保持不动，稳定后自动完成…")
        print("    正在按 0.8 秒窗口的平均角速度检测静止，轻微抖动不影响，请尽量保持平视前方…", flush=True)
        stable = collect_stable(reader, None, 0.8)
        still = [make_sample("still", now, sample) for now, sample in stable]
        samples.extend(still)
        gyro_mean = mean_vectors([s["gyro"] for s in still])
        acc_ref = mean_vectors([s["acc"] for s in still])
        mag_ref = mean_vectors([s["mag"] for s in still])
        gravity_ref = unit(acc_ref)
        tilt_x = math.degrees(math.atan2(acc_ref[2], acc_ref[1]))
        beep(1000)
        print("    静止完成：样本 {}，陀螺均值 ({:.3f}, {:.3f}, {:.3f}) °/s".format(len(still), *gyro_mean))
        print("    重力模长 {:.3f} m/s²，X 轴安装偏角 {:.2f}°".format(norm(acc_ref), tilt_x))

        turns = []
        turn_prompts = (
            ("turn_pose1", "姿势1（自然头姿，例如头正立）", "[B1] 选一个自然头姿（例如头正立）"),
            ("turn_pose2", "姿势2（与第一轮不同的头姿）", "[B2] 换一种明显不同的头姿，抬头、低头或轻歪头均可，角度不用准确"),
            ("turn_pose3", "姿势3（与前两轮均不同的头姿）", "[B3] 再换一种头姿，与前两轮均不同即可，例如向另一侧轻歪头或改变俯仰"),
        )
        for turn_index, (stage, pose_name, prompt) in enumerate(turn_prompts):
            if turn_index > 0:
                print("\n各轮之间已暂停。请休息，把设备转回归位并整理线缆；此时转动不会计入标定。")
            input(prompt + "。准备好后按回车；保持当前头姿约半秒，看到开始提示后再转圈…")
            print("    已按下回车。正在采集 0.5 秒平均值确定{}，轻微手动不影响…".format(pose_name), flush=True)
            rest = collect_window(reader, 0.5)
            vertical = unit(mean_vectors([sample.acceleration for _, sample in rest]))
            beep(800)
            print("\n>>> 请开始以{}旋转 {:g} 圈（共 {:.0f}°） <<<".format(
                pose_name, args.turns, 360.0 * args.turns), flush=True)
            print("    保持头姿不变，顺时针或逆时针均可；转够后自动停止，无需按回车。", flush=True)
            tracker = TurnTracker(stage, vertical, gyro_mean, args.turns, args.point_step_deg)
            collect_turn(reader, tracker)
            beep(1400)
            print("    本轮采集已停止。现在可以停止转动并自由归位，归位角度不会被记录。")
            samples.extend(tracker.samples)
            result = project_turn(tracker.samples)
            result["stage"] = stage
            turns.append(result)
            print("    圆半径 {:.2f} µT，残差 {:.2f} µT，覆盖 {:.0f}°".format(
                result["radius"], result["rms"], result["coverage"]))
            if result["coverage"] < 0.8 * 360.0 * args.turns:
                print("    警告：磁场轨迹覆盖不足，可能头姿变化或转速不稳定")
    finally:
        reader.close()

    offset_imu = solve_offset(turns)
    offset = imu_to_mag(offset_imu)
    axis_angles = []
    for first in range(len(turns)):
        for second in range(first + 1, len(turns)):
            alignment = max(-1.0, min(1.0, dot(
                turns[first]["vertical"], turns[second]["vertical"])))
            axis_angles.append(math.degrees(math.acos(alignment)))
    min_axis_angle = min(axis_angles)
    horizontal = sum(t["radius"] for t in turns) / len(turns)
    vertical_values = [t["z_mean"] - dot(t["vertical"], offset_imu) for t in turns]
    vertical_field = sum(vertical_values) / len(vertical_values)
    vertical_spread = max(vertical_values) - min(vertical_values)
    radius = math.hypot(horizontal, vertical_field)
    inclination = math.degrees(math.atan2(abs(vertical_field), horizontal))
    heading_ref = heading_from(acc_ref, mag_ref, offset, gravity_ref)

    print("\n联合标定结果")
    print("  三维硬磁偏置（磁字段坐标）({:.3f}, {:.3f}, {:.3f}) µT".format(*offset))
    print("  三维硬磁偏置（IMU 坐标）  ({:.3f}, {:.3f}, {:.3f}) µT".format(*offset_imu))
    print("  水平地磁 {:.2f} µT，竖直地磁 {:.2f} µT，总场 {:.2f} µT".format(
        horizontal, vertical_field, radius))
    print("  估计地磁倾角 {:.1f}°，各轮竖直分量最大差 {:.2f} µT".format(
        inclination, vertical_spread))
    print("  参考航向 {:.2f}°".format(heading_ref))
    print("  各轮头姿重力轴最小夹角 {:.1f}°".format(min_axis_angle))
    if min_axis_angle < 10.0:
        print("  警告：有两轮头姿太接近，第三方向偏置可能不稳定；建议换更不同的头姿重新标定")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    samples_path = args.samples or root / "recordings" / ("rayneo_turn_calibration_{}.csv".format(timestamp))
    samples_path.parent.mkdir(parents=True, exist_ok=True)
    save_csv(samples_path, samples)

    result = {
        "version": 3,
        "created": datetime.now().isoformat(timespec="seconds"),
        "offset": list(offset),
        "offset_imu": list(offset_imu),
        "radius_uT": radius,
        "horizontal_radius_uT": horizontal,
        "vertical_field_uT": vertical_field,
        "estimated_inclination_deg": inclination,
        "residual_uT": math.sqrt(sum(t["rms"] ** 2 for t in turns) / len(turns)),
        "yaw_sign": 1.0,
        "reference": {"gravity": list(gravity_ref), "heading_deg": heading_ref},
        "imu": {
            "gyro_bias_dps": list(gyro_mean),
            "gravity_ref": list(gravity_ref),
            "tilt_x_deg": tilt_x,
        },
        "turns": [{
            "stage": t["stage"], "vertical": list(t["vertical"]),
            "center3": list(t["center3"]), "radius_uT": t["radius"],
            "residual_uT": t["rms"], "coverage_deg": t["coverage"],
        } for t in turns],
        "samples_csv": str(samples_path),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    beep(1800, 300)
    print("  配置已写入 {}".format(args.output))
    print("  样本已写入 {}".format(samples_path))


if __name__ == "__main__":
    main()
