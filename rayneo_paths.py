"""源码与打包 EXE 共用的项目根目录定位。"""

import sys
from pathlib import Path


def project_root():
    """源码运行时取项目脚本目录，打包后取 EXE 所在目录。"""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


PROJECT_ROOT = project_root()


def resolve_path(value):
    """配置中的路径：绝对路径直接使用，相对路径按项目根目录解析。"""
    path = Path(value)
    if path.is_absolute():
        return path
    return PROJECT_ROOT / path


def relative_path(path):
    """尽量写成相对项目根目录的路径，项目外的路径保留绝对形式。"""
    resolved = Path(path).resolve()
    try:
        return resolved.relative_to(PROJECT_ROOT.resolve()).as_posix()
    except ValueError:
        return str(resolved)


def find_hidapi():
    """hidapi.dll：优先同级目录，其次源码树的 Release 目录。"""
    candidates = [
        PROJECT_ROOT / "hidapi.dll",
        PROJECT_ROOT / "PhoenixHeadTracker" / "bin" / "x64" / "Release" / "hidapi.dll",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return candidates[0]


if getattr(sys, "frozen", False):
    # 打包后的控制台统一 UTF-8，避免 µT 等输出在 GBK 重定向下失败。
    for stream in (sys.stdout, sys.stderr):
        if stream is not None:
            stream.reconfigure(encoding="utf-8")
