#!/usr/bin/env python3
"""三维显示体轴、IMU 轴、磁轴、旋转轴及居中点云与约束椭球面。"""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

from rayneo_calib_tools import mag_to_imu, unit


def load_samples(path):
    samples = []
    with path.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            samples.append({
                "stage": row["stage"],
                "acc": tuple(float(row["acc_" + axis]) for axis in "xyz"),
                "mag": tuple(float(row["mag_" + axis]) for axis in "xyz"),
            })
    return samples


def draw_axis_set(ax, axes, colors, names, length, linewidth, linestyle):
    """从原点画一组正方向轴；不同长度用于分开同方向的轴。"""
    origin = np.zeros(3)
    for vector, color, name in zip(axes, colors, names):
        endpoint = np.asarray(vector, dtype=float) * length
        ax.quiver(*origin, *endpoint, color=color, arrow_length_ratio=0.14,
                  linewidth=linewidth, linestyle=linestyle, label=name)
        ax.text(*(endpoint * 1.08), name, color=color, fontsize=9,
                alpha=1.0, fontweight="bold")


def mean_acc(samples):
    count = len(samples)
    return tuple(sum(s["acc"][i] for s in samples) / count for i in range(3))


def main():
    parser = argparse.ArgumentParser(description="体轴、IMU 轴与磁轴三维方向图")
    root = Path(__file__).resolve().parent
    parser.add_argument("samples", type=Path, nargs="?", default=None,
                        help="标定样本 CSV；省略时读取配置记录或最新标定文件")
    parser.add_argument("--config", type=Path,
                        default=root / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "rayneo_mag_calibration.json")
    parser.add_argument("--fit", type=Path,
                        default=root / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "rayneo_constrained_calibration.json",
                        help="物理约束椭球拟合结果")
    args = parser.parse_args()

    if not args.config.exists():
        raise SystemExit("找不到标定配置 {}，请先运行 python rayneo_turn_calibrate.py".format(args.config))
    if not args.fit.exists():
        raise SystemExit("找不到约束椭球 {}，请先运行 python rayneo_constrained_fit.py".format(args.fit))
    config = json.loads(args.config.read_text(encoding="utf-8"))
    fit = json.loads(args.fit.read_text(encoding="utf-8"))

    samples_path = args.samples
    if samples_path is None and fit.get("source_csv"):
        samples_path = Path(fit["source_csv"])
    if samples_path is None and config.get("samples_csv"):
        samples_path = Path(config["samples_csv"])
    if samples_path is None:
        candidates = list((root / "recordings").glob("rayneo_turn_calibration_*.csv"))
        if candidates:
            samples_path = max(candidates, key=lambda path: path.stat().st_mtime)
    if samples_path is None or not samples_path.exists():
        raise SystemExit("没有找到标定样本，请先标定或手动指定 CSV 路径")

    samples = load_samples(samples_path)
    turn_samples = [s for s in samples if s["stage"].startswith("turn")]
    if not turn_samples:
        raise SystemExit("CSV 中没有转圈样本")

    imu_config = config.get("imu", {})
    if "tilt_x_deg" in imu_config:
        tilt_deg = float(imu_config["tilt_x_deg"])
    else:
        gravity = config["reference"]["gravity"]
        tilt_deg = math.degrees(math.atan2(gravity[2], gravity[1]))
    tilt = math.radians(tilt_deg)
    cosine = math.cos(tilt)
    sine = math.sin(tilt)

    # 体轴为右手系 X右/Y上/Z后；前方向是 -Z
    body_axes = (
        (1.0, 0.0, 0.0),
        (0.0, cosine, sine),
        (0.0, -sine, cosine),
    )
    imu_axes = (
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
    )
    # 磁传感器三个正轴也统一转换到图所用的 IMU 坐标
    mag_axes = tuple(mag_to_imu(vector) for vector in (
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
    ))

    stages = sorted(set(s["stage"] for s in turn_samples))
    center = np.array(fit["center_imu"])
    matrix = np.array(fit["matrix"])
    input_scale = float(fit["input_scale"])
    sphere_radius = float(fit["sphere_radius_normalized"])

    # 原始磁数据转换到 IMU 坐标后减去椭球中心，点云因此围绕原点分布
    clouds = []
    for stage in stages:
        stage_samples = [s for s in turn_samples if s["stage"] == stage]
        mag_imu = np.array([mag_to_imu(s["mag"]) for s in stage_samples])
        clouds.append(mag_imu - center)

    # n=A·x，球面 |n|=R 反变换回居中原始坐标，得到椭球面
    azimuth, polar = np.meshgrid(
        np.linspace(0.0, 2.0 * math.pi, 60),
        np.linspace(0.0, math.pi, 30),
    )
    unit_sphere = np.array([
        np.sin(polar) * np.cos(azimuth),
        np.sin(polar) * np.sin(azimuth),
        np.cos(polar),
    ]).reshape(3, -1)
    surface = input_scale * np.linalg.inv(matrix) @ (sphere_radius * unit_sphere)
    surface_shape = azimuth.shape
    surface_x = surface[0].reshape(surface_shape)
    surface_y = surface[1].reshape(surface_shape)
    surface_z = surface[2].reshape(surface_shape)

    cloud_limit = max(
        5.0,
        max(float(np.max(np.abs(cloud))) for cloud in clouds) * 1.12,
        float(np.max(np.abs(surface))) * 1.12,
    )
    axis_length = float(np.median(fit["ellipsoid_axes_uT"]))

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(111, projection="3d")
    point_colors = ("#4c72b0", "#dd8452", "#55a868")
    for index, cloud in enumerate(clouds):
        ax.scatter(cloud[:, 0], cloud[:, 1], cloud[:, 2], s=8, alpha=0.45,
                   color=point_colors[index % len(point_colors)],
                   label="第{}轮居中点云".format(index + 1))
    ax.plot_surface(surface_x, surface_y, surface_z, color="#8da0cb",
                    alpha=0.10, linewidth=0, antialiased=True)
    ax.plot_wireframe(surface_x, surface_y, surface_z, rstride=3, cstride=4,
                      color="#6a5d8a", alpha=0.22, linewidth=0.6)
    ax.plot([], [], [], color="#6a5d8a", linewidth=2, alpha=0.6, label="拟合椭球面")

    draw_axis_set(ax, body_axes,
                  ("#d62728", "#2ca02c", "#1f77b4"),
                  ("体轴 右", "体轴 上", "体轴 后"), 1.05 * axis_length, 3.0, "-")
    draw_axis_set(ax, imu_axes,
                  ("#ff7f0e", "#17becf", "#9467bd"),
                  ("IMU +X", "IMU +Y", "IMU +Z"), 0.82 * axis_length, 2.5, "--")
    draw_axis_set(ax, mag_axes,
                  ("#8c564b", "#e377c2", "#bcbd22"),
                  ("磁轴 +X", "磁轴 +Y", "磁轴 +Z"), 0.60 * axis_length, 3.0, ":")

    # 每轮竖直轴与该轮点云使用相同颜色
    vertical_colors = point_colors
    for index, stage in enumerate(stages):
        vertical = unit(mean_acc([s for s in turn_samples if s["stage"] == stage]))
        ax.quiver(0, 0, 0, *(np.asarray(vertical) * (0.48 * axis_length)),
                  color=vertical_colors[index % len(vertical_colors)], arrow_length_ratio=0.18,
                  linewidth=7.0, alpha=0.45, label="第{}轮竖直轴".format(index + 1))

    ax.set_xlim(-cloud_limit, cloud_limit)
    ax.set_ylim(-cloud_limit, cloud_limit)
    ax.set_zlim(-cloud_limit, cloud_limit)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("居中 IMU X（µT）", alpha=1.0, fontweight="bold")
    ax.set_ylabel("居中 IMU Y（µT）", alpha=1.0, fontweight="bold")
    ax.set_zlabel("居中 IMU Z（µT）", alpha=1.0, fontweight="bold")
    validation = "留一验证通过" if fit.get("accepted") else "留一验证未通过"
    ax.set_title("物理约束椭球与居中磁点云（{}）".format(validation),
                 alpha=1.0, fontweight="bold")
    legend = ax.legend(loc="upper left", fontsize=8, ncol=2)
    for text in legend.get_texts():
        text.set_alpha(1.0)
        text.set_fontweight("bold")
    for label in ax.get_xticklabels() + ax.get_yticklabels() + ax.get_zticklabels():
        label.set_alpha(1.0)
        label.set_fontweight("bold")
    ax.view_init(elev=22, azim=35)

    print("使用样本：{}".format(samples_path))
    print("体轴相对 IMU 的 X 轴安装偏角：{:.2f}°".format(tilt_deg))
    print("体轴约定：X 右、Y 上、Z 后；IMU +Y 上偏前，IMU +Z 后偏上。")
    print("体轴为实线，IMU 轴为虚线，磁轴为点线；旋转轴短、粗且半透明。")
    print("椭球中心 (IMU, µT):", np.round(center, 3))
    print("椭球轴长 (µT):", np.round(fit["ellipsoid_axes_uT"], 3))
    print("估计倾角 {:.2f}°，{}，留出轮最差 RMS {:.3f}".format(
        fit["estimated_inclination_deg"], validation, fit["worst_held_out_rms"]))
    print("点云已转换到 IMU 坐标并减去椭球中心；半透明面为拟合椭球。")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
