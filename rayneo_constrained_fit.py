#!/usr/bin/env python3
"""用转圈几何约束拟合三维磁椭球，并执行留一轮交叉验证。

校正模型 n = A · (m_imu / input_scale - b)。约束每轮水平半径为 1、
圆心在原点、竖直分量恒定且各轮一致；A 为对称正定矩阵，避免把安装旋转、
软磁和环境误差混成无约束仿射变换。只使用 NumPy，不依赖 SciPy。
"""

import argparse
import csv
import json
import math
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import numpy as np

from rayneo_calib_tools import (
    heading_from,
    heading_from_imu,
    imu_to_mag,
    mag_to_imu,
    unit,
)
from rayneo_turn_calibrate import plane_basis, robust_circle, solve_offset
from rayneo_paths import PROJECT_ROOT, relative_path, resolve_path

INPUT_SCALE = 50.0


def load_samples(path):
    groups = defaultdict(list)
    with path.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle):
            sample = {
                "acc": np.array([float(row["acc_" + axis]) for axis in "xyz"]),
                "mag": np.array([float(row["mag_" + axis]) for axis in "xyz"]),
            }
            groups[row["stage"]].append(sample)
    still = groups.get("still", [])
    turns = {stage: rows for stage, rows in groups.items() if stage.startswith("turn")}
    if len(turns) < 3:
        raise ValueError("约束拟合与留一验证需要至少三轮转圈样本")
    for rows in turns.values():
        for sample in rows:
            sample["x"] = np.array(mag_to_imu(sample["mag"])) / INPUT_SCALE
    return still, turns


def project_turn(rows):
    vertical = np.array(unit(tuple(
        sum(sample["acc"][i] for sample in rows) / len(rows) for i in range(3)
    )))
    e1, e2 = plane_basis(vertical)
    mapped = [np.array(mag_to_imu(sample["mag"])) for sample in rows]
    points = [(float(vector @ e1), float(vector @ e2)) for vector in mapped]
    (center, radius, rms, coverage), _ = robust_circle(points)
    center3 = tuple(center[0] * e1[i] + center[1] * e2[i] for i in range(3))
    z_mean = float(np.mean([vector @ vertical for vector in mapped]))
    return {
        "vertical": vertical,
        "center3": center3,
        "radius": radius,
        "rms": rms,
        "coverage": coverage,
        "z_mean": z_mean,
    }


def initial_parameters(train, turns):
    projections = [project_turn(turns[stage]) for stage in train]
    center = np.array(solve_offset(projections)) / INPUT_SCALE
    horizontal = float(np.mean([item["radius"] for item in projections]))
    vertical = float(np.mean([
        (item["z_mean"] - item["vertical"] @ (center * INPUT_SCALE)) / item["radius"]
        for item in projections
    ]))
    diagonal = math.sqrt(INPUT_SCALE / horizontal)
    parameters = np.r_[
        center,
        math.log(diagonal), 0.0, 0.0,
        math.log(diagonal), 0.0,
        math.log(diagonal),
        vertical,
    ]
    return parameters, projections


def unpack(parameters):
    chol = np.array([
        [math.exp(parameters[3]), 0.0, 0.0],
        [parameters[4], math.exp(parameters[6]), 0.0],
        [parameters[5], parameters[7], math.exp(parameters[8])],
    ])
    return parameters[:3], chol @ chol.T, parameters[9]


def residuals(parameters, train, turns, verticals, initial_center, initial_vertical):
    center, matrix, vertical_field = unpack(parameters)
    parts = []
    for stage in train:
        vertical = verticals[stage]
        samples = np.array([sample["x"] for sample in turns[stage]])
        corrected = (samples - center) @ matrix.T
        z_values = corrected @ vertical
        horizontal = corrected - z_values[:, None] * vertical
        parts.append(np.linalg.norm(horizontal, axis=1) - 1.0)
        parts.append(z_values - vertical_field)

    # 防止中心无限漂移、矩阵奇异，以及把噪声解释成极端软磁
    eigenvalues = np.maximum(np.linalg.eigvalsh(matrix), 1e-12)
    log_eigenvalues = np.log(eigenvalues)
    parts.append(log_eigenvalues - log_eigenvalues.mean())
    parts.append(0.1 * (center - initial_center))
    parts.append(np.array([0.01 * (vertical_field - initial_vertical)]))
    return np.concatenate(parts)


def fit_model(train, turns, verticals):
    parameters, projections = initial_parameters(train, turns)
    initial_center = parameters[:3].copy()
    initial_vertical = parameters[9]
    current = residuals(parameters, train, turns, verticals, initial_center, initial_vertical)
    cost = float(current @ current)
    damping = 1e-3

    for iteration in range(100):
        jacobian = np.empty((len(current), 10))
        for column in range(10):
            step = 1e-5 * (1.0 + abs(parameters[column]))
            shifted = parameters.copy()
            shifted[column] += step
            shifted_residuals = residuals(
                shifted, train, turns, verticals, initial_center, initial_vertical
            )
            jacobian[:, column] = (shifted_residuals - current) / step

        transpose = jacobian.T
        diagonal = np.maximum(np.diag(transpose @ jacobian), 1e-6)
        system = transpose @ jacobian + damping * np.diag(diagonal)
        delta = np.linalg.lstsq(system, -transpose @ current, rcond=None)[0]
        if np.linalg.norm(delta) > 2.0:
            delta *= 2.0 / np.linalg.norm(delta)
        candidate = parameters + delta
        try:
            candidate_residuals = residuals(
                candidate, train, turns, verticals, initial_center, initial_vertical
            )
            candidate_cost = float(candidate_residuals @ candidate_residuals)
        except (OverflowError, ValueError):
            candidate_cost = float("inf")

        if candidate_cost < cost:
            improvement = cost - candidate_cost
            parameters = candidate
            current = candidate_residuals
            cost = candidate_cost
            damping = max(damping / 3.0, 1e-9)
            if np.linalg.norm(delta) < 1e-8 or improvement < 1e-10:
                break
        else:
            damping = min(damping * 10.0, 1e12)

    center, matrix, vertical_field = unpack(parameters)
    return {
        "center": center,
        "matrix": matrix,
        "vertical": vertical_field,
        "iterations": iteration + 1,
        "projections": projections,
    }


def evaluate(model, stage, turns, verticals):
    vertical = verticals[stage]
    samples = np.array([sample["x"] for sample in turns[stage]])
    corrected = (samples - model["center"]) @ model["matrix"].T
    z_values = corrected @ vertical
    horizontal_values = np.linalg.norm(corrected - z_values[:, None] * vertical, axis=1)
    norms = np.linalg.norm(corrected, axis=1)
    return {
        "horizontal_mean": float(np.mean(horizontal_values)),
        "horizontal_std": float(np.std(horizontal_values)),
        "horizontal_rms": float(np.sqrt(np.mean((horizontal_values - 1.0) ** 2))),
        "vertical_mean": float(np.mean(z_values)),
        "vertical_std": float(np.std(z_values)),
        "vertical_rms": float(np.sqrt(np.mean((z_values - model["vertical"]) ** 2))),
        "norm_std": float(np.std(norms)),
    }


def serializable_model(model):
    center_uT = model["center"] * INPUT_SCALE
    singular_values = np.linalg.svd(model["matrix"], compute_uv=False)
    sphere_radius = math.sqrt(1.0 + model["vertical"] ** 2)
    axes = INPUT_SCALE * sphere_radius / singular_values
    return {
        "center_imu": center_uT.tolist(),
        "center_mag": list(imu_to_mag(center_uT)),
        "matrix": model["matrix"].tolist(),
        "input_scale": INPUT_SCALE,
        "horizontal_radius_normalized": 1.0,
        "vertical_normalized": float(model["vertical"]),
        "sphere_radius_normalized": sphere_radius,
        "ellipsoid_axes_uT": axes.tolist(),
        "estimated_inclination_deg": math.degrees(math.atan2(abs(model["vertical"]), 1.0)),
        "matrix_condition": float(max(singular_values) / min(singular_values)),
        "iterations": model["iterations"],
    }


def main():
    root = PROJECT_ROOT
    parser = argparse.ArgumentParser(description="物理约束磁椭球拟合与留一轮验证")
    parser.add_argument("--config", type=Path, default=root / "rayneo_mag_calibration.json")
    parser.add_argument("--samples", type=Path, default=None)
    parser.add_argument("--output", type=Path, default=root / "rayneo_constrained_calibration.json")
    args = parser.parse_args()

    source_config = json.loads(args.config.read_text(encoding="utf-8"))
    samples_path = args.samples or resolve_path(source_config["samples_csv"])
    still, turns = load_samples(samples_path)
    stages = sorted(turns)
    verticals = {stage: project_turn(turns[stage])["vertical"] for stage in stages}

    model = fit_model(stages, turns, verticals)
    result = serializable_model(model)
    if not still:
        raise ValueError("CSV 缺少 still 参考样本，无法生成完整椭球航向零点")
    acc_reference = np.mean([sample["acc"] for sample in still], axis=0)
    mag_reference = np.mean([sample["mag"] for sample in still], axis=0)
    mag_reference_imu = np.array(mag_to_imu(mag_reference))
    corrected_reference = model["matrix"] @ (
        mag_reference_imu / INPUT_SCALE - model["center"]
    )
    gravity_reference = unit(acc_reference)
    result["reference"] = {
        "gravity": list(gravity_reference),
        "heading_deg": heading_from_imu(acc_reference, corrected_reference, gravity_reference),
    }
    result["training"] = {stage: evaluate(model, stage, turns, verticals) for stage in stages}

    folds = []
    for held in stages:
        train = [stage for stage in stages if stage != held]
        fold_model = fit_model(train, turns, verticals)
        fold = serializable_model(fold_model)
        fold["held"] = held
        fold["training_score"] = float(np.mean([
            metrics["horizontal_rms"] + metrics["vertical_rms"]
            for metrics in [evaluate(fold_model, stage, turns, verticals) for stage in train]
        ]))
        fold["test"] = evaluate(fold_model, held, turns, verticals)
        folds.append(fold)

    center = np.array(result["center_imu"])
    max_center_difference = max(
        float(np.linalg.norm(np.array(fold["center_imu"]) - center)) for fold in folds
    )
    max_vertical_difference = max(
        abs(fold["vertical_normalized"] - result["vertical_normalized"]) for fold in folds
    )
    worst_test_rms = max(
        max(fold["test"]["horizontal_rms"], fold["test"]["vertical_rms"]) for fold in folds
    )
    accepted = (
        max_center_difference < 10.0
        and max_vertical_difference < 0.3
        and worst_test_rms < 0.35
        and result["matrix_condition"] < 5.0
        and 35.0 < result["estimated_inclination_deg"] < 65.0
    )

    result.update({
        "version": 1,
        "created": datetime.now().isoformat(timespec="seconds"),
        "source_csv": relative_path(samples_path),
        "axis_mapping": "IMU = (-magY, +magX, -magZ)",
        "cross_validation": folds,
        "max_center_difference_uT": max_center_difference,
        "max_vertical_difference": max_vertical_difference,
        "worst_held_out_rms": worst_test_rms,
        "accepted": accepted,
    })
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    print("约束拟合中心 (IMU, µT):", np.round(center, 3))
    print("椭球轴长 (µT):", np.round(result["ellipsoid_axes_uT"], 3))
    print("估计倾角: {:.2f}°，矩阵条件数: {:.3f}".format(
        result["estimated_inclination_deg"], result["matrix_condition"]))
    for fold in folds:
        test = fold["test"]
        print("留出 {}：水平 RMS {:.3f}，竖直 RMS {:.3f}，模长 std {:.3f}".format(
            fold["held"], test["horizontal_rms"], test["vertical_rms"], test["norm_std"]))
    print("留一中心最大差 {:.3f} µT，竖直分量最大差 {:.3f}".format(
        max_center_difference, max_vertical_difference))
    print("交叉验证:", "通过" if accepted else "未通过")
    print("约束拟合已写入", args.output)

    if not accepted:
        print("不更新实时姿态使用的硬磁配置。")
        return

    # 同时修复实时硬磁配置的坐标和参考航向；约束矩阵仅供可视化与后续使用
    projections = [project_turn(turns[stage]) for stage in stages]
    hard_center = np.array(solve_offset(projections))
    horizontal = float(np.mean([item["radius"] for item in projections]))
    vertical_values = [
        item["z_mean"] - item["vertical"] @ hard_center for item in projections
    ]
    vertical_field = float(np.mean(vertical_values))
    acc_ref = np.mean([sample["acc"] for sample in still], axis=0)
    mag_ref = np.mean([sample["mag"] for sample in still], axis=0)
    gravity_ref = unit(acc_ref)
    hard_center_mag = imu_to_mag(hard_center)
    heading_ref = heading_from(acc_ref, mag_ref, hard_center_mag, gravity_ref)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = root / "recordings" / ("rayneo_mag_calibration_before_{}.json".format(timestamp))
    backup.parent.mkdir(parents=True, exist_ok=True)
    backup.write_text(json.dumps(source_config, ensure_ascii=False, indent=2), encoding="utf-8")

    # 主配置与椭球配置默认同目录；同目录只写文件名，C# 按 EXE 目录、Python 按配置目录都能解析
    try:
        fit_reference = args.output.resolve().relative_to(args.config.resolve().parent).as_posix()
    except ValueError:
        fit_reference = str(args.output.resolve())

    updated = dict(source_config)
    updated.update({
        "version": 4,
        "created": datetime.now().isoformat(timespec="seconds"),
        "offset": list(hard_center_mag),
        "offset_imu": hard_center.tolist(),
        "radius_uT": math.hypot(horizontal, vertical_field),
        "horizontal_radius_uT": horizontal,
        "vertical_field_uT": vertical_field,
        "estimated_inclination_deg": math.degrees(math.atan2(abs(vertical_field), horizontal)),
        "residual_uT": math.sqrt(float(np.mean([item["rms"] ** 2 for item in projections]))),
        "axis_mapping": "IMU = (-magY, +magX, -magZ)",
        "reference": {"gravity": list(gravity_ref), "heading_deg": heading_ref},
        "turns": [{
            "stage": stage,
            "vertical": list(item["vertical"]),
            "center3": list(item["center3"]),
            "radius_uT": item["radius"],
            "residual_uT": item["rms"],
            "coverage_deg": item["coverage"],
        } for stage, item in zip(stages, projections)],
        "samples_csv": relative_path(samples_path),
        "constrained_fit_file": fit_reference,
    })
    args.config.write_text(json.dumps(updated, ensure_ascii=False, indent=2), encoding="utf-8")
    print("实时硬磁配置已修正并写入", args.config)
    print("旧配置备份到", backup)


if __name__ == "__main__":
    main()
