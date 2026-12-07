#!/usr/bin/env python3

from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
import yaml

BOARD_SIZE_M: float = 20.48
TEXTURE_PX: int = 4096
PX_PER_M: float = TEXTURE_PX / BOARD_SIZE_M
# оффсет 2 мм от Z-fighting
BOARD_Z_OFFSET_M: float = 0.002

MAP_NAME: str = "nto_stage1_map"
MAP_FILENAME: str = f"{MAP_NAME}.yaml"
MODEL_NAME: str = "aruco_field_16x16"
MARKER_DICT_NAME: str = "4X4_1000"
DEFAULT_MARKER_SIZE_M: float = 0.36
CENTER_MARKER_SIZE_M: float = 0.12
# центр под надиром main_camera
CENTER_MARKER_X_M: float = -0.055
CENTER_MARKER_Y_M: float = 0.0
GRID_HALF_SPAN_M: int = 9
BACKUP_SUFFIX: str = ".nto_stage1.bak"


def ros2_pkg_share_realpath(pkg_name: str) -> Path:
    proc = subprocess.run(
        ["ros2", "pkg", "prefix", "--share", pkg_name],
        capture_output=True,
        text=True,
        check=True,
    )
    return Path(os.path.realpath(proc.stdout.strip()))


def generate_aruco_marker_img(
    aruco_dict: cv2.aruco.Dictionary,
    marker_id: int,
    side_pixels: int,
    border_bits: int = 1,
) -> np.ndarray:
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, side_pixels, borderBits=border_bits)
    return cv2.aruco.drawMarker(aruco_dict, marker_id, side_pixels, borderBits=border_bits)


def build_marker_specs(uniform_size_m: float | None = None) -> List[Dict[str, float | int]]:
    markers: List[Dict[str, float | int]] = []
    if uniform_size_m is not None:
        mid = 0
        markers.append(
            {
                "id": mid,
                "x": CENTER_MARKER_X_M,
                "y": CENTER_MARKER_Y_M,
                "size": float(uniform_size_m),
                "yaw": 0.0,
            }
        )
        mid += 1
        for iy in range(-GRID_HALF_SPAN_M, GRID_HALF_SPAN_M + 1):
            for ix in range(-GRID_HALF_SPAN_M, GRID_HALF_SPAN_M + 1):
                if ix == 0 and iy == 0:
                    continue
                markers.append(
                    {"id": mid, "x": float(ix), "y": float(iy), "size": float(uniform_size_m), "yaw": 0.0}
                )
                mid += 1
        return markers

    markers.append(
        {
            "id": 0,
            "x": CENTER_MARKER_X_M,
            "y": CENTER_MARKER_Y_M,
            "size": CENTER_MARKER_SIZE_M,
            "yaw": 0.0,
        }
    )
    mid = 1
    for mx, my in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]:
        markers.append({"id": mid, "x": float(mx), "y": float(my), "size": DEFAULT_MARKER_SIZE_M, "yaw": 0.0})
        mid += 1
    for iy in range(-GRID_HALF_SPAN_M, GRID_HALF_SPAN_M + 1):
        for ix in range(-GRID_HALF_SPAN_M, GRID_HALF_SPAN_M + 1):
            if ix == 0 and iy == 0:
                continue
            markers.append(
                {"id": mid, "x": float(ix), "y": float(iy), "size": DEFAULT_MARKER_SIZE_M, "yaw": 0.0}
            )
            mid += 1
    return markers


def verify_marker_geometry(markers: List[Dict[str, float | int]]) -> Tuple[float, float, float]:
    xs_min = min(float(m["x"]) - float(m["size"]) / 2.0 for m in markers)
    xs_max = max(float(m["x"]) + float(m["size"]) / 2.0 for m in markers)
    ys_min = min(float(m["y"]) - float(m["size"]) / 2.0 for m in markers)
    ys_max = max(float(m["y"]) + float(m["size"]) / 2.0 for m in markers)
    span_x = xs_max - xs_min
    span_y = ys_max - ys_min
    if span_x < 16.0 or span_y < 16.0:
        raise ValueError(f"ArUco span {span_x:.2f}x{span_y:.2f} m is below required 16x16 m")

    min_gap_m = float("inf")
    for i in range(len(markers)):
        m1 = markers[i]
        for j in range(i + 1, len(markers)):
            m2 = markers[j]
            dx = abs(float(m1["x"]) - float(m2["x"])) - (float(m1["size"]) + float(m2["size"])) / 2.0
            dy = abs(float(m1["y"]) - float(m2["y"])) - (float(m1["size"]) + float(m2["size"])) / 2.0
            gap = max(dx, dy)
            if gap < min_gap_m:
                min_gap_m = gap
    if min_gap_m < 0.05:
        raise ValueError(f"Insufficient white quiet-zone separation between markers: {min_gap_m:.4f} m")

    max_err_mm = 0.0
    half_board = BOARD_SIZE_M / 2.0
    for m in markers:
        mx, my, size = float(m["x"]), float(m["y"]), float(m["size"])
        cx = (mx + half_board) * PX_PER_M
        cy = (half_board - my) * PX_PER_M
        side_px = int(round(size * PX_PER_M))
        x0 = int(round(cx - side_px / 2.0))
        y0 = int(round(cy - side_px / 2.0))
        if x0 < 0 or y0 < 0 or x0 + side_px > TEXTURE_PX or y0 + side_px > TEXTURE_PX:
            raise ValueError(f"Marker id={m['id']} exceeds texture bounds")
        rec_x = ((x0 + side_px / 2.0) / PX_PER_M) - half_board
        rec_y = half_board - ((y0 + side_px / 2.0) / PX_PER_M)
        err_mm = math.hypot(rec_x - mx, rec_y - my) * 1000.0
        max_err_mm = max(max_err_mm, err_mm)
    if max_err_mm > 0.5:
        raise ValueError(f"Pixel quantization error {max_err_mm:.3f} mm exceeds 0.5 mm limit")

    return span_x, span_y, max_err_mm


def render_field_texture(
    markers: List[Dict[str, float | int]],
    output_png: Path,
    flip_v: bool = False,
) -> None:
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    canvas = np.full((TEXTURE_PX, TEXTURE_PX, 3), 245, dtype=np.uint8)

    half_board = BOARD_SIZE_M / 2.0
    for m in markers:
        mid = int(m["id"])
        mx, my, size = float(m["x"]), float(m["y"]), float(m["size"])
        side_px = int(round(size * PX_PER_M))
        raw = generate_aruco_marker_img(aruco_dict, mid, side_px, border_bits=1)
        marker_rgb = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)

        cx = (mx + half_board) * PX_PER_M
        cy = (half_board - my) * PX_PER_M
        x0 = int(round(cx - side_px / 2.0))
        y0 = int(round(cy - side_px / 2.0))
        canvas[y0 : y0 + side_px, x0 : x0 + side_px] = marker_rgb

    if flip_v:
        canvas = cv2.flip(canvas, 0)

    output_png.parent.mkdir(parents=True, exist_ok=True)
    ok = cv2.imwrite(str(output_png), canvas, [cv2.IMWRITE_PNG_COMPRESSION, 6])
    if not ok:
        raise RuntimeError(f"Failed to write PNG texture to {output_png}")


def write_gazebo_model(model_dir: Path) -> None:
    meshes_dir = model_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    half = BOARD_SIZE_M / 2.0

    obj_text = (
        "# Deterministic 20.48x20.48 m ENU ArUco field quad\n"
        "mtllib aruco_field.mtl\n"
        "o aruco_field_plane\n"
        f"v {-half:.6f} {-half:.6f} 0.000000\n"
        f"v {half:.6f} {-half:.6f} 0.000000\n"
        f"v {half:.6f} {half:.6f} 0.000000\n"
        f"v {-half:.6f} {half:.6f} 0.000000\n"
        "vt 0.000000 0.000000\n"
        "vt 1.000000 0.000000\n"
        "vt 1.000000 1.000000\n"
        "vt 0.000000 1.000000\n"
        "vn 0.000000 0.000000 1.000000\n"
        "usemtl aruco_field_mat\n"
        "s off\n"
        "f 1/1/1 2/2/1 3/3/1\n"
        "f 1/1/1 3/3/1 4/4/1\n"
    )
    (meshes_dir / "aruco_field.obj").write_text(obj_text, encoding="utf-8")

    mtl_text = (
        "# Matte diffuse material for Ogre 1.x and Ogre 2.x\n"
        "newmtl aruco_field_mat\n"
        "Ka 0.850000 0.850000 0.850000\n"
        "Kd 1.000000 1.000000 1.000000\n"
        "Ks 0.000000 0.000000 0.000000\n"
        "Ns 10.000000\n"
        "d 1.000000\n"
        "illum 1\n"
        "map_Kd aruco_field.png\n"
    )
    (meshes_dir / "aruco_field.mtl").write_text(mtl_text, encoding="utf-8")

    model_config = f"""<?xml version="1.0"?>
<model>
  <name>{MODEL_NAME}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Extended 18.36x18.36 m ArUco field (4X4_1000, 365 markers) on 20.48x20.48 m board aligned 1:1 with Gazebo ENU.</description>
</model>
"""
    (model_dir / "model.config").write_text(model_config, encoding="utf-8")

    model_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{MODEL_NAME}">
    <static>true</static>
    <pose>0 0 {BOARD_Z_OFFSET_M:.6f} 0 0 0</pose>
    <link name="field_link">
      <visual name="field_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>model://{MODEL_NAME}/meshes/aruco_field.obj</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(model_sdf, encoding="utf-8")


def write_aruco_yaml(
    markers: List[Dict[str, float | int]],
    repo_yaml_path: Path,
    install_yaml_path: Path,
) -> None:
    default_size = float(markers[-1]["size"]) if markers else DEFAULT_MARKER_SIZE_M
    yaml_markers = []
    for m in markers:
        mid = int(m["id"])
        entry: Dict[str, object] = {
            "id": mid,
            "pose": {
                "x": round(float(m["x"]), 6),
                "y": round(float(m["y"]), 6),
                "rot": {
                    "yaw": round(float(m["yaw"]), 6),
                },
            },
            "frame_id": f"map_aruco_{mid}",
        }
        if abs(float(m["size"]) - default_size) > 1e-6:
            entry["size"] = round(float(m["size"]), 6)
        yaml_markers.append(entry)

    payload = {
        "name": MAP_NAME,
        "frame_id": "map",
        "dict": MARKER_DICT_NAME,
        "default_size": round(default_size, 6),
        "markers": yaml_markers,
    }

    content = yaml.safe_dump(payload, sort_keys=False, default_flow_style=False, allow_unicode=True)
    repo_yaml_path.parent.mkdir(parents=True, exist_ok=True)
    repo_yaml_path.write_text(content, encoding="utf-8")

    install_yaml_path.parent.mkdir(parents=True, exist_ok=True)
    install_yaml_path.write_text(content, encoding="utf-8")


def patch_world_sdf(world_sdf_path: Path, restore: bool = False) -> None:
    backup_path = world_sdf_path.with_name(world_sdf_path.name + BACKUP_SUFFIX)
    if restore:
        if backup_path.exists():
            shutil.copy2(backup_path, world_sdf_path)
            backup_path.unlink()
            print(f"[generate_aruco_field] Restored {world_sdf_path} from {backup_path}")
        else:
            print(f"[generate_aruco_field] No backup found at {backup_path}; skipping restore.")
        return

    if not backup_path.exists():
        shutil.copy2(world_sdf_path, backup_path)
        print(f"[generate_aruco_field] Created backup: {backup_path}")

    tree = ET.parse(backup_path)
    root = tree.getroot()
    world_elem = root.find("world")
    if world_elem is None:
        raise RuntimeError(f"No <world> element found in {backup_path}")

    removed = []
    for inc in list(world_elem.findall("include")):
        uri_elem = inc.find("uri")
        uri_text = (uri_elem.text or "").strip() if uri_elem is not None else ""
        if any(token in uri_text for token in ("aruco_plane", "football_map", MODEL_NAME)):
            world_elem.remove(inc)
            removed.append(uri_text)

    new_inc = ET.SubElement(world_elem, "include")
    uri_el = ET.SubElement(new_inc, "uri")
    uri_el.text = f"model://{MODEL_NAME}"
    name_el = ET.SubElement(new_inc, "name")
    name_el.text = MODEL_NAME
    pose_el = ET.SubElement(new_inc, "pose")
    pose_el.text = "0 0 0 0 0 0"

    ET.indent(tree, space="  ")
    tree.write(world_sdf_path, encoding="utf-8", xml_declaration=True)
    text = world_sdf_path.read_text(encoding="utf-8")
    if not text.endswith("\n"):
        world_sdf_path.write_text(text + "\n", encoding="utf-8")

    print(
        f"[generate_aruco_field] Patched {world_sdf_path} "
        f"(removed: {removed or 'none'}, added: model://{MODEL_NAME})"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate ArUco field model, map YAML, and world patch.")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Path to project repository root.",
    )
    parser.add_argument(
        "--uniform-size",
        type=float,
        default=None,
        help="Optional uniform marker size in meters (disables 0.12 m ground marker).",
    )
    parser.add_argument(
        "--flip-v",
        action="store_true",
        help="Flip generated PNG vertically (diagnostic fallback if a custom mesh loader differs).",
    )
    parser.add_argument(
        "--restore",
        action="store_true",
        help="Restore original clover2_aruco.sdf from backup and remove installed map YAML.",
    )
    args = parser.parse_args()

    gz_share = ros2_pkg_share_realpath("clover2_gz_sim")
    map_share = ros2_pkg_share_realpath("clover2_map")
    world_sdf = gz_share / "worlds" / "clover2_aruco.sdf"
    install_yaml = map_share / "map" / MAP_FILENAME

    if args.restore:
        patch_world_sdf(world_sdf, restore=True)
        if install_yaml.exists():
            install_yaml.unlink()
            print(f"[generate_aruco_field] Removed {install_yaml}")
        return 0

    markers = build_marker_specs(uniform_size_m=args.uniform_size)
    span_x, span_y, max_err_mm = verify_marker_geometry(markers)

    model_dir = args.repo_root / "models" / MODEL_NAME
    png_path = model_dir / "meshes" / "aruco_field.png"
    repo_yaml = args.repo_root / "config" / MAP_FILENAME

    write_gazebo_model(model_dir)
    render_field_texture(markers, png_path, flip_v=args.flip_v)
    write_aruco_yaml(markers, repo_yaml, install_yaml)
    patch_world_sdf(world_sdf, restore=False)

    print(
        f"[generate_aruco_field] SUCCESS: {len(markers)} markers (IDs 0..{markers[-1]['id']}), "
        f"marker coverage {span_x:.2f}x{span_y:.2f} m on {BOARD_SIZE_M:.2f}x{BOARD_SIZE_M:.2f} m board, "
        f"max pixel error = {max_err_mm:.4f} mm."
    )
    print(f"[generate_aruco_field] Model: {model_dir}")
    print(f"[generate_aruco_field] Map YAML (repo): {repo_yaml}")
    print(f"[generate_aruco_field] Map YAML (installed): {install_yaml}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
