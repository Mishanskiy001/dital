#!/usr/bin/env python3

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, Tuple

import yaml

BACKUP_SUFFIX: str = ".nto_stage1.bak"
TARGET_MAP_FILENAME: str = "nto_stage1_map.yaml"


def ros2_pkg_share_realpath(pkg_name: str) -> Path:
    proc = subprocess.run(
        ["ros2", "pkg", "prefix", "--share", pkg_name],
        capture_output=True,
        text=True,
        check=True,
    )
    return Path(os.path.realpath(proc.stdout.strip()))


def ensure_backup(path: Path) -> Path:
    backup = path.with_name(path.name + BACKUP_SUFFIX)
    if not backup.exists():
        shutil.copy2(path, backup)
        print(f"[patch_clover2_sim] Backup created: {backup}")
    return backup


def restore_file(path: Path) -> bool:
    backup = path.with_name(path.name + BACKUP_SUFFIX)
    if backup.exists():
        shutil.copy2(backup, path)
        backup.unlink()
        print(f"[patch_clover2_sim] Restored: {path}")
        return True
    return False


def patch_enable_front_camera_py(path: Path) -> Tuple[bool, int]:
    if not path.exists():
        return False, 0
    backup = ensure_backup(path)
    src = backup.read_text(encoding="utf-8")

    pattern = re.compile(
        r"(DeclareLaunchArgument\s*\([^)]*['\"]enable_front_camera['\"][^)]*?default_value\s*=\s*"
        r"(?:TextSubstitution\s*\(\s*text\s*=\s*)?['\"])(false|False)(['\"])",
        re.DOTALL,
    )
    patched, count = pattern.subn(r"\g<1>true\g<3>", src)

    if count == 0:
        pattern_alt = re.compile(
            r"(['\"]enable_front_camera['\"]\s*,\s*default_value\s*=\s*['\"])(false|False)(['\"])",
            re.DOTALL,
        )
        patched, count = pattern_alt.subn(r"\g<1>true\g<3>", src)

    if count == 0 and "enable_front_camera" in src:
        pattern_dict = re.compile(
            r"(['\"]enable_front_camera['\"]\s*:\s*['\"])(false|False)(['\"])"
        )
        patched, count = pattern_dict.subn(r"\g<1>true\g<3>", src)

    if count > 0:
        path.write_text(patched, encoding="utf-8")
        print(f"[patch_clover2_sim] Enabled front_camera default=true ({count} match) in {path}")
        return True, count

    shutil.copy2(backup, path)
    return False, 0


def patch_spawn_map_filename(path: Path) -> bool:
    # вызывать после patch_enable_front_camera_py
    if not path.exists():
        return False
    ensure_backup(path)
    src = path.read_text(encoding="utf-8")

    pattern = re.compile(
        r"(['\"]localization\.map_server\.map_filename['\"]\s*:\s*['\"])simulation\.yaml(['\"])"
    )
    patched, count = pattern.subn(rf"\g<1>{TARGET_MAP_FILENAME}\g<2>", src)
    if count == 0:
        pattern_alt = re.compile(r"(['\"])simulation\.yaml(['\"])")
        patched, count = pattern_alt.subn(rf"\g<1>{TARGET_MAP_FILENAME}\g<2>", src)

    if count == 0:
        raise RuntimeError(f"Could not find 'simulation.yaml' reference in {path}.")
    path.write_text(patched, encoding="utf-8")
    print(f"[patch_clover2_sim] Patched map_filename -> {TARGET_MAP_FILENAME} ({count} match) in {path}")
    return True


def inspect_camera_launch_xml(path: Path) -> Dict[str, object]:
    info: Dict[str, object] = {
        "file": str(path),
        "modified": False,
        "detected_topic_hints": [],
    }
    if not path.exists():
        return info
    raw = path.read_text(encoding="utf-8")
    topic_hints = sorted(set(re.findall(r"[a-zA-Z0-9_/\$\(\)\s~]+(?:image_raw|image|camera_info)", raw)))
    info["detected_topic_hints"] = [h.strip() for h in topic_hints if len(h.strip()) <= 80]
    print(f"[patch_clover2_sim] Inspected {path} (read-only, untouched).")
    return info


def write_manifest_yaml(
    repo_root: Path,
    pkg_paths: Dict[str, str],
    camera_launch_info: Dict[str, object],
) -> Path:
    manifest = {
        "stage": 1,
        "platform": "klever5_ros2_jazzy_gz_harmonic",
        "packages": pkg_paths,
        "aruco_map": {
            "name": "nto_stage1_map",
            "filename": TARGET_MAP_FILENAME,
            "frame_id": "map",
            "dict": "4X4_1000",
            "default_size_m": 0.36,
            "center_size_m": 0.12,
            "center_xy_m": [-0.055, 0.0],
            "board_size_m": 20.48,
            "texture_px": 4096,
            "marker_coverage_m": 18.36,
            "model_name": "aruco_field_16x16",
            "world_file": "clover2_aruco.sdf",
        },
        "cameras": {
            "main_camera": {
                "body_frame": "main_camera_body_link",
                "optical_frame": "main_camera_link",
                "expected_xyz_base_link": [0.055, 0.0, 0.0],
                "expected_optical_z_in_base_link": [0.0, 0.0, -1.0],
                "expected_optical_y_in_base_link": [1.0, 0.0, 0.0],
                "width": 640,
                "height": 480,
                "horizontal_fov_rad": 1.8,
            },
            "front_camera": {
                "body_frame": "front_camera_body_link",
                "optical_frame": "front_camera_link",
                "expected_xyz_base_link": [0.085, 0.0, -0.0085],
                "expected_optical_z_in_base_link": [1.0, 0.0, 0.0],
                "expected_optical_y_in_base_link": [0.0, 0.0, -1.0],
                "width": 640,
                "height": 480,
                "horizontal_fov_rad": 1.8,
            },
        },
        "camera_launch_inspection": camera_launch_info,
    }
    out_path = repo_root / "config" / "stage1_contract.yaml"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        yaml.safe_dump(manifest, sort_keys=False, default_flow_style=False, allow_unicode=True),
        encoding="utf-8",
    )
    print(f"[patch_clover2_sim] Wrote simulator manifest: {out_path}")
    return out_path


def main() -> int:
    parser = argparse.ArgumentParser(description="Patch Clover 2 simulation launch files.")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Path to project repository root.",
    )
    parser.add_argument(
        "--restore",
        action="store_true",
        help="Restore all patched files from .nto_stage1.bak backups.",
    )
    args = parser.parse_args()

    sim_share = ros2_pkg_share_realpath("clover2_sim")
    gz_share = ros2_pkg_share_realpath("clover2_gz_sim")
    desc_share = ros2_pkg_share_realpath("clover2_description")
    bringup_share = ros2_pkg_share_realpath("clover2_bringup")
    map_share = ros2_pkg_share_realpath("clover2_map")

    launch_targets = [
        sim_share / "launch" / "gz_simple.launch.py",
        sim_share / "launch" / "spawn.launch.py",
        gz_share / "launch" / "spawn.launch.py",
    ]
    camera_launch_xml = gz_share / "launch" / "sensing" / "camera.launch.xml"

    if args.restore:
        restored = 0
        for p in launch_targets:
            if restore_file(p):
                restored += 1
        print(f"[patch_clover2_sim] Restore complete ({restored} files restored).")
        return 0

    total_front_cam_patches = 0
    for lf in launch_targets:
        _, cnt = patch_enable_front_camera_py(lf)
        total_front_cam_patches += cnt

    if total_front_cam_patches == 0:
        raise RuntimeError("Did not patch enable_front_camera in any launch file.")

    patch_spawn_map_filename(sim_share / "launch" / "spawn.launch.py")
    cam_xml_info = inspect_camera_launch_xml(camera_launch_xml)

    pkg_paths = {
        "clover2_sim": str(sim_share),
        "clover2_gz_sim": str(gz_share),
        "clover2_description": str(desc_share),
        "clover2_bringup": str(bringup_share),
        "clover2_map": str(map_share),
    }
    write_manifest_yaml(args.repo_root, pkg_paths, cam_xml_info)
    print("[patch_clover2_sim] SUCCESS: Simulation patches applied cleanly.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
