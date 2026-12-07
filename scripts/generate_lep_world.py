#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import math
import os
import random
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

ARUCO_MARKER_LIMIT_M: float = 9.18
TOWER_CENTER_BOUND_M: float = 6.80
ELEMENT_BOUND_M: float = 8.80

SPAWN_MIN_TOWER_DIST_M: float = 2.20
SPAWN_MIN_SEGMENT_DIST_M: float = 1.80
SPAWN_MIN_INSULATOR_DIST_M: float = 1.60

LINE_LEN_MIN_M: float = 5.50
LINE_LEN_MAX_M: float = 9.20
SPEC_LINE_LEN_MIN_M: float = 5.00
SPEC_LINE_LEN_MAX_M: float = 10.00
ADJ_SPACING_MIN_M: float = 1.80
MAX_MID_BEND_OFFSET_M: float = 0.35
MAX_BEND_ANGLE_DEG: float = 15.0

# табличка plate_blue на -X
INSULATOR_LOCAL_MOUNTS: Dict[int, Tuple[float, float, float]] = {
    1: (0.0, -0.60, 1.20),
    2: (0.0, +0.60, 1.20),
    3: (0.0, +0.60, 0.90),
    4: (0.0, -0.60, 0.90),
}
INSULATOR_WIRE_DROP_M: float = 0.150

WIRE_RADIUS_M: float = 0.008
WIRE_SEGMENTS: int = 16
WIRE_RADIAL_SIDES: int = 8
WIRE_MAX_SAG_M: float = 0.12
WIRE_SAG_RATIO: float = 0.025

COLOR_SPECS: Dict[str, Dict[str, str]] = {
    "black": {
        "color_ru": "Чёрный",
        "state": "Исправен",
        "model_name": "lep_insulator_black",
    },
    "brown": {
        "color_ru": "Коричневый",
        "state": "Износ",
        "model_name": "lep_insulator_brown",
    },
    "red": {
        "color_ru": "Красный",
        "state": "Дефект",
        "model_name": "lep_insulator_red",
    },
}
COLOR_KEYS: Tuple[str, ...] = ("black", "brown", "red")


def wrap_to_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def ros2_pkg_share_realpath(pkg_name: str) -> Path:
    proc = subprocess.run(
        ["ros2", "pkg", "prefix", "--share", pkg_name],
        capture_output=True,
        text=True,
        check=True,
    )
    return Path(os.path.realpath(proc.stdout.strip()))


def point_to_segment_dist_2d(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def _orient_2d(
    ax: float, ay: float, bx: float, by: float, cx: float, cy: float
) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def segments_intersect_2d(
    a: Tuple[float, float],
    b: Tuple[float, float],
    c: Tuple[float, float],
    d: Tuple[float, float],
) -> bool:
    o1 = _orient_2d(a[0], a[1], b[0], b[1], c[0], c[1])
    o2 = _orient_2d(a[0], a[1], b[0], b[1], d[0], d[1])
    o3 = _orient_2d(c[0], c[1], d[0], d[1], a[0], a[1])
    o4 = _orient_2d(c[0], c[1], d[0], d[1], b[0], b[1])
    if (o1 * o2 < 0.0) and (o3 * o4 < 0.0):
        return True
    eps = 1e-9
    for o, p, s, e in (
        (o1, c, a, b),
        (o2, d, a, b),
        (o3, a, c, d),
        (o4, b, c, d),
    ):
        if abs(o) <= eps:
            if (
                min(s[0], e[0]) - eps <= p[0] <= max(s[0], e[0]) + eps
                and min(s[1], e[1]) - eps <= p[1] <= max(s[1], e[1]) + eps
            ):
                return True
    return False


def local_to_world_xy(
    base_x: float, base_y: float, tower_yaw: float, lx: float, ly: float
) -> Tuple[float, float]:
    cy = math.cos(tower_yaw)
    sy = math.sin(tower_yaw)
    wx = base_x + lx * cy - ly * sy
    wy = base_y + lx * sy + ly * cy
    return wx, wy


def sample_insulator_colors(rng: random.Random) -> List[str]:
    while True:
        colors = [rng.choice(COLOR_KEYS) for _ in range(12)]
        if len(set(colors)) == len(COLOR_KEYS):
            return colors


def generate_layout(seed: Optional[int] = None) -> Dict[str, Any]:
    if seed is None:
        seed = random.SystemRandom().randint(1, 2_147_483_647)
    rng = random.Random(int(seed))

    for _attempt in range(5000):
        total_len = rng.uniform(LINE_LEN_MIN_M, LINE_LEN_MAX_M)
        line_yaw = rng.uniform(-math.pi, math.pi)
        ux, uy = math.cos(line_yaw), math.sin(line_yaw)
        px, py = -uy, ux

        cx = rng.uniform(-5.5, 5.5)
        cy = rng.uniform(-5.5, 5.5)

        t1_x = cx - 0.5 * total_len * ux
        t1_y = cy - 0.5 * total_len * uy
        t3_x = cx + 0.5 * total_len * ux
        t3_y = cy + 0.5 * total_len * uy

        alpha = rng.uniform(0.35, 0.65)
        bend = rng.uniform(-MAX_MID_BEND_OFFSET_M, MAX_MID_BEND_OFFSET_M)
        t2_x = t1_x + alpha * (t3_x - t1_x) + bend * px
        t2_y = t1_y + alpha * (t3_y - t1_y) + bend * py

        pts = [(t1_x, t1_y), (t2_x, t2_y), (t3_x, t3_y)]

        if any(
            abs(x) > TOWER_CENTER_BOUND_M or abs(y) > TOWER_CENTER_BOUND_M
            for x, y in pts
        ):
            continue

        len_13 = math.hypot(t3_x - t1_x, t3_y - t1_y)
        len_12 = math.hypot(t2_x - t1_x, t2_y - t1_y)
        len_23 = math.hypot(t3_x - t2_x, t3_y - t2_y)
        if not (SPEC_LINE_LEN_MIN_M <= len_13 <= SPEC_LINE_LEN_MAX_M):
            continue
        if len_12 < ADJ_SPACING_MIN_M or len_23 < ADJ_SPACING_MIN_M:
            continue

        dir_12 = math.atan2(t2_y - t1_y, t2_x - t1_x)
        dir_23 = math.atan2(t3_y - t2_y, t3_x - t2_x)
        bend_deg = math.degrees(abs(wrap_to_pi(dir_23 - dir_12)))
        if bend_deg > MAX_BEND_ANGLE_DEG:
            continue

        if any(math.hypot(x, y) < SPAWN_MIN_TOWER_DIST_M for x, y in pts):
            continue
        if (
            point_to_segment_dist_2d(0.0, 0.0, t1_x, t1_y, t2_x, t2_y)
            < SPAWN_MIN_SEGMENT_DIST_M
        ):
            continue
        if (
            point_to_segment_dist_2d(0.0, 0.0, t2_x, t2_y, t3_x, t3_y)
            < SPAWN_MIN_SEGMENT_DIST_M
        ):
            continue

        # единый face_sign исключает пересечение проводов
        bisector = math.atan2(
            math.sin(dir_12) + math.sin(dir_23),
            math.cos(dir_12) + math.cos(dir_23),
        )
        local_dirs = [dir_12, bisector, dir_23]
        face_sign = rng.choice((1, -1))
        yaw_offset = 0.0 if face_sign == 1 else math.pi
        tower_yaws = [wrap_to_pi(d + yaw_offset) for d in local_dirs]

        colors = sample_insulator_colors(rng)
        towers: List[Dict[str, Any]] = []
        valid_geom = True

        for idx in range(3):
            tid = idx + 1
            bx, by = pts[idx]
            tyaw = tower_yaws[idx]
            front_nx = -math.cos(tyaw)
            front_ny = -math.sin(tyaw)
            front_yaw = wrap_to_pi(tyaw + math.pi)

            insulators: List[Dict[str, Any]] = []
            for pos in (1, 2, 3, 4):
                lx, ly, lz = INSULATOR_LOCAL_MOUNTS[pos]
                wx, wy = local_to_world_xy(bx, by, tyaw, lx, ly)
                if abs(wx) > ELEMENT_BOUND_M or abs(wy) > ELEMENT_BOUND_M:
                    valid_geom = False
                    break
                if math.hypot(wx, wy) < SPAWN_MIN_INSULATOR_DIST_M:
                    valid_geom = False
                    break

                color_key = colors[idx * 4 + (pos - 1)]
                cspec = COLOR_SPECS[color_key]
                insulators.append(
                    {
                        "position": pos,
                        "name": f"insulator_t{tid}_p{pos}_{color_key}",
                        "color": color_key,
                        "color_ru": cspec["color_ru"],
                        "state": cspec["state"],
                        "model_name": cspec["model_name"],
                        "mount_xyz": [round(wx, 6), round(wy, 6), round(lz, 6)],
                        "bottom_xyz": [
                            round(wx, 6),
                            round(wy, 6),
                            round(lz - INSULATOR_WIRE_DROP_M, 6),
                        ],
                    }
                )
            if not valid_geom:
                break

            towers.append(
                {
                    "id": tid,
                    "name": f"tower_{tid}",
                    "base_center": {
                        "x": round(bx, 6),
                        "y": round(by, 6),
                        "z": 0.0,
                    },
                    "tower_yaw_rad": round(tyaw, 6),
                    "front_yaw_rad": round(front_yaw, 6),
                    "front_yaw_deg": round(math.degrees(front_yaw), 3),
                    "front_normal": {
                        "x": round(front_nx, 6),
                        "y": round(front_ny, 6),
                    },
                    "insulators": insulators,
                }
            )

        if not valid_geom:
            continue

        spans: List[Dict[str, Any]] = []
        crossing = False
        for span_idx, (ta_idx, tb_idx) in enumerate(((0, 1), (1, 2)), start=1):
            ta, tb = towers[ta_idx], towers[tb_idx]
            mid_x = 0.5 * (ta["base_center"]["x"] + tb["base_center"]["x"])
            mid_y = 0.5 * (ta["base_center"]["y"] + tb["base_center"]["y"])

            ins_a = {i["position"]: i["bottom_xyz"] for i in ta["insulators"]}
            ins_b = {i["position"]: i["bottom_xyz"] for i in tb["insulators"]}

            if segments_intersect_2d(
                (ins_a[1][0], ins_a[1][1]),
                (ins_b[1][0], ins_b[1][1]),
                (ins_a[2][0], ins_a[2][1]),
                (ins_b[2][0], ins_b[2][1]),
            ) or segments_intersect_2d(
                (ins_a[3][0], ins_a[3][1]),
                (ins_b[3][0], ins_b[3][1]),
                (ins_a[4][0], ins_a[4][1]),
                (ins_b[4][0], ins_b[4][1]),
            ):
                crossing = True
                break

            wires_meta = []
            for pos in (1, 2, 3, 4):
                p_start = ins_a[pos]
                p_end = ins_b[pos]
                wlen = math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])
                sag = min(WIRE_MAX_SAG_M, WIRE_SAG_RATIO * wlen)
                wires_meta.append(
                    {
                        "position": pos,
                        "start_xyz": p_start,
                        "end_xyz": p_end,
                        "length_m": round(wlen, 6),
                        "sag_m": round(sag, 6),
                    }
                )

            spans.append(
                {
                    "id": span_idx,
                    "name": f"lep_span_{span_idx}",
                    "from_tower": ta["id"],
                    "to_tower": tb["id"],
                    "model_pose": {
                        "x": round(mid_x, 6),
                        "y": round(mid_y, 6),
                        "z": 0.0,
                    },
                    "wires": wires_meta,
                }
            )

        if crossing:
            continue

        color_counts = {k: colors.count(k) for k in COLOR_KEYS}
        return {
            "stage": 2,
            "seed": int(seed),
            "frame_id": "map",
            "aruco_map_bounds_m": [-ARUCO_MARKER_LIMIT_M, ARUCO_MARKER_LIMIT_M],
            "line_yaw_rad": round(line_yaw, 6),
            "line_length_m": round(len_13, 6),
            "segment_lengths_m": [round(len_12, 6), round(len_23, 6)],
            "bend_angle_deg": round(bend_deg, 3),
            "face_sign": int(face_sign),
            "color_counts": color_counts,
            "towers": towers,
            "spans": spans,
        }

    raise RuntimeError("Failed to sample a valid LEP geometry within 5000 attempts.")


def _vec_sub(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _vec_cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vec_norm(v: Tuple[float, float, float]) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _vec_unit(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    n = _vec_norm(v)
    if n < 1e-12:
        return (1.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)


def sample_wire_centerline(
    start: Tuple[float, float, float],
    end: Tuple[float, float, float],
    sag: float,
    segments: int = WIRE_SEGMENTS,
) -> List[Tuple[float, float, float]]:
    pts: List[Tuple[float, float, float]] = []
    for i in range(segments + 1):
        t = i / float(segments)
        x = (1.0 - t) * start[0] + t * end[0]
        y = (1.0 - t) * start[1] + t * end[1]
        z = (1.0 - t) * start[2] + t * end[2] - 4.0 * sag * t * (1.0 - t)
        pts.append((x, y, z))
    return pts


def write_span_model(span: Dict[str, Any], models_root: Path) -> Path:
    span_name = span["name"]
    model_dir = models_root / span_name
    meshes_dir = model_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    ox = float(span["model_pose"]["x"])
    oy = float(span["model_pose"]["y"])
    oz = float(span["model_pose"]["z"])

    obj_lines: List[str] = [
        f"# Dynamic 4-wire LEP span ({span_name}) for Gazebo Sim 8 (Ogre 1.x & 2.x)",
        "mtllib wires.mtl",
    ]

    v_offset = 1
    vn_offset = 1
    ref_up = (0.0, 0.0, 1.0)

    for wire in span["wires"]:
        pos = int(wire["position"])
        s = wire["start_xyz"]
        e = wire["end_xyz"]
        local_start = (float(s[0]) - ox, float(s[1]) - oy, float(s[2]) - oz)
        local_end = (float(e[0]) - ox, float(e[1]) - oy, float(e[2]) - oz)
        sag = float(wire["sag_m"])

        centerline = sample_wire_centerline(local_start, local_end, sag, WIRE_SEGMENTS)
        n_rings = len(centerline)

        obj_lines.append(f"g wire_pos_{pos}")
        obj_lines.append("usemtl wire_mat")

        ring_start_v = v_offset
        ring_start_vn = vn_offset

        for i, p in enumerate(centerline):
            if i == 0:
                tangent = _vec_unit(_vec_sub(centerline[1], centerline[0]))
            elif i == n_rings - 1:
                tangent = _vec_unit(_vec_sub(centerline[-1], centerline[-2]))
            else:
                tangent = _vec_unit(_vec_sub(centerline[i + 1], centerline[i - 1]))

            u_vec = _vec_unit(_vec_cross(ref_up, tangent))
            v_vec = _vec_unit(_vec_cross(tangent, u_vec))

            for k in range(WIRE_RADIAL_SIDES):
                theta = (2.0 * math.pi * k) / float(WIRE_RADIAL_SIDES)
                ct, st = math.cos(theta), math.sin(theta)
                nx = ct * u_vec[0] + st * v_vec[0]
                ny = ct * u_vec[1] + st * v_vec[1]
                nz = ct * u_vec[2] + st * v_vec[2]
                vx = p[0] + WIRE_RADIUS_M * nx
                vy = p[1] + WIRE_RADIUS_M * ny
                vz = p[2] + WIRE_RADIUS_M * nz
                obj_lines.append(f"v {vx:.6f} {vy:.6f} {vz:.6f}")
                obj_lines.append(f"vn {nx:.6f} {ny:.6f} {nz:.6f}")

        v_offset += n_rings * WIRE_RADIAL_SIDES
        vn_offset += n_rings * WIRE_RADIAL_SIDES

        for i in range(n_rings - 1):
            r0 = ring_start_v + i * WIRE_RADIAL_SIDES
            r1 = ring_start_v + (i + 1) * WIRE_RADIAL_SIDES
            n0 = ring_start_vn + i * WIRE_RADIAL_SIDES
            n1 = ring_start_vn + (i + 1) * WIRE_RADIAL_SIDES
            for k in range(WIRE_RADIAL_SIDES):
                kn = (k + 1) % WIRE_RADIAL_SIDES
                v00, v01 = r0 + k, r0 + kn
                v10, v11 = r1 + k, r1 + kn
                n00, n01 = n0 + k, n0 + kn
                n10, n11 = n1 + k, n1 + kn
                obj_lines.append(f"f {v00}//{n00} {v01}//{n01} {v11}//{n11}")
                obj_lines.append(f"f {v00}//{n00} {v11}//{n11} {v10}//{n10}")

        t_start = _vec_unit(_vec_sub(centerline[0], centerline[1]))
        t_end = _vec_unit(_vec_sub(centerline[-1], centerline[-2]))
        c_start_v = v_offset
        c_start_vn = vn_offset
        obj_lines.append(f"v {local_start[0]:.6f} {local_start[1]:.6f} {local_start[2]:.6f}")
        obj_lines.append(f"vn {t_start[0]:.6f} {t_start[1]:.6f} {t_start[2]:.6f}")
        c_end_v = v_offset + 1
        c_end_vn = vn_offset + 1
        obj_lines.append(f"v {local_end[0]:.6f} {local_end[1]:.6f} {local_end[2]:.6f}")
        obj_lines.append(f"vn {t_end[0]:.6f} {t_end[1]:.6f} {t_end[2]:.6f}")
        v_offset += 2
        vn_offset += 2

        first_ring = ring_start_v
        last_ring = ring_start_v + (n_rings - 1) * WIRE_RADIAL_SIDES
        for k in range(WIRE_RADIAL_SIDES):
            kn = (k + 1) % WIRE_RADIAL_SIDES
            obj_lines.append(
                f"f {c_start_v}//{c_start_vn} {first_ring + kn}//{c_start_vn} {first_ring + k}//{c_start_vn}"
            )
            obj_lines.append(
                f"f {c_end_v}//{c_end_vn} {last_ring + k}//{c_end_vn} {last_ring + kn}//{c_end_vn}"
            )

    (meshes_dir / "wires.obj").write_text("\n".join(obj_lines) + "\n", encoding="utf-8", newline="\n")

    mtl_text = (
        "# Dark matte aluminum/steel power line cable (Ogre 1.x & Ogre 2.x)\n"
        "newmtl wire_mat\n"
        "Ka 0.120000 0.120000 0.130000\n"
        "Kd 0.160000 0.160000 0.170000\n"
        "Ks 0.080000 0.080000 0.080000\n"
        "Ns 20.000000\n"
        "d 1.000000\n"
        "illum 2\n"
    )
    (meshes_dir / "wires.mtl").write_text(mtl_text, encoding="utf-8", newline="\n")

    model_config = f"""<?xml version="1.0"?>
<model>
  <name>{span_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Dynamic 4-wire power line span ({span_name}) connecting matching insulators 1-1..4-4.</description>
</model>
"""
    (model_dir / "model.config").write_text(model_config, encoding="utf-8", newline="\n")

    model_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{span_name}">
    <static>true</static>
    <link name="wires_link">
      <visual name="wires_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>model://{span_name}/meshes/wires.obj</uri>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(model_sdf, encoding="utf-8", newline="\n")
    return model_dir


def write_ground_truth_and_wires(
    layout: Dict[str, Any], repo_root: Path
) -> Tuple[Path, Path]:
    cfg_dir = repo_root / "config"
    cfg_dir.mkdir(parents=True, exist_ok=True)

    gt_path = cfg_dir / "world_ground_truth.yaml"
    gt_text = yaml.safe_dump(layout, sort_keys=False, default_flow_style=False, allow_unicode=True)
    gt_path.write_text(gt_text, encoding="utf-8", newline="\n")

    wires_payload: Dict[str, Any] = {
        "frame_id": layout["frame_id"],
        "aruco_map_bounds_m": layout["aruco_map_bounds_m"],
        "spans": [],
    }
    for span in layout["spans"]:
        span_wires = []
        for w in span["wires"]:
            s = tuple(float(v) for v in w["start_xyz"])
            e = tuple(float(v) for v in w["end_xyz"])
            pts = sample_wire_centerline(s, e, float(w["sag_m"]), segments=8)
            span_wires.append(
                {
                    "position": int(w["position"]),
                    "start_xyz": [round(s[0], 6), round(s[1], 6), round(s[2], 6)],
                    "end_xyz": [round(e[0], 6), round(e[1], 6), round(e[2], 6)],
                    "polyline_xyz": [[round(p[0], 6), round(p[1], 6), round(p[2], 6)] for p in pts],
                }
            )
        wires_payload["spans"].append({"id": int(span["id"]), "wires": span_wires})

    wires_path = cfg_dir / "world_wires.json"
    wires_path.write_text(
        json.dumps(wires_payload, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    return gt_path, wires_path


def _is_lep_include(inc_elem: ET.Element) -> bool:
    name_txt = (inc_elem.findtext("name") or "").strip()
    uri_txt = (inc_elem.findtext("uri") or "").strip()
    prefixes = ("tower_", "insulator_", "lep_span_")
    uri_tokens = ("lep_tower", "lep_insulator_", "lep_span_")
    return name_txt.startswith(prefixes) or any(tok in uri_txt for tok in uri_tokens)


def _append_include(world_elem: ET.Element, name: str, uri: str, pose: str) -> None:
    inc = ET.SubElement(world_elem, "include")
    n_el = ET.SubElement(inc, "name")
    n_el.text = name
    u_el = ET.SubElement(inc, "uri")
    u_el.text = uri
    p_el = ET.SubElement(inc, "pose")
    p_el.text = pose


def _ensure_subelement(parent: ET.Element, tag: str) -> ET.Element:
    elem = parent.find(tag)
    if elem is None:
        elem = ET.SubElement(parent, tag)
    return elem


def patch_clover2_world(
    world_sdf_path: Path,
    layout: Optional[Dict[str, Any]],
    save_copy_path: Optional[Path] = None,
) -> int:
    tree = ET.parse(world_sdf_path)
    root = tree.getroot()
    world_elem = root.find("world")
    if world_elem is None:
        raise RuntimeError(f"No <world> element in {world_sdf_path}")

    uris = [(inc.findtext("uri") or "").strip() for inc in world_elem.findall("include")]
    if not any("aruco_field_16x16" in u for u in uris):
        raise RuntimeError(
            f"model://aruco_field_16x16 not found in {world_sdf_path}. "
            "Run `bash scripts/setup_sim.sh` first."
        )

    removed_count = 0
    for inc in list(world_elem.findall("include")):
        if _is_lep_include(inc):
            world_elem.remove(inc)
            removed_count += 1

    added_count = 0
    if layout is not None:
        for tower in layout["towers"]:
            bc = tower["base_center"]
            tyaw = float(tower["tower_yaw_rad"])
            _append_include(
                world_elem,
                tower["name"],
                "model://lep_tower",
                f"{bc['x']:.6f} {bc['y']:.6f} {bc['z']:.6f} 0 0 {tyaw:.6f}",
            )
            added_count += 1
            for ins in tower["insulators"]:
                mx, my, mz = ins["mount_xyz"]
                _append_include(
                    world_elem,
                    ins["name"],
                    f"model://{ins['model_name']}",
                    f"{mx:.6f} {my:.6f} {mz:.6f} 0 0 {tyaw:.6f}",
                )
                added_count += 1

        for span in layout["spans"]:
            mp = span["model_pose"]
            _append_include(
                world_elem,
                span["name"],
                f"model://{span['name']}",
                f"{mp['x']:.6f} {mp['y']:.6f} {mp['z']:.6f} 0 0 0",
            )
            added_count += 1

    scene_elem = _ensure_subelement(world_elem, "scene")
    _ensure_subelement(scene_elem, "shadows").text = "false"
    for light_elem in world_elem.findall("light"):
        _ensure_subelement(light_elem, "cast_shadows").text = "false"

    ET.indent(tree, space="  ")
    tree.write(world_sdf_path, encoding="utf-8", xml_declaration=True)
    text = world_sdf_path.read_text(encoding="utf-8")
    if not text.endswith("\n"):
        world_sdf_path.write_text(text + "\n", encoding="utf-8", newline="\n")

    if save_copy_path is not None:
        save_copy_path.parent.mkdir(parents=True, exist_ok=True)
        save_copy_path.write_text(world_sdf_path.read_text(encoding="utf-8"), encoding="utf-8", newline="\n")

    print(
        f"[generate_lep_world] Patched {world_sdf_path}: "
        f"removed={removed_count}, added={added_count} LEP entities."
    )
    return added_count


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate random LEP power line in Gazebo Sim 8 world.")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Path to repository root.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Optional integer RNG seed for reproducible world generation.",
    )
    parser.add_argument(
        "--clear",
        action="store_true",
        help="Remove all LEP entities from clover2_aruco.sdf.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Generate layout in memory and print summary without modifying files.",
    )
    parser.add_argument(
        "--save-world-copy",
        type=Path,
        default=None,
        help="Optional path to save a copy of the patched world SDF.",
    )
    args = parser.parse_args()

    if args.clear:
        gz_share = ros2_pkg_share_realpath("clover2_gz_sim")
        world_sdf = gz_share / "worlds" / "clover2_aruco.sdf"
        patch_clover2_world(world_sdf, layout=None, save_copy_path=args.save_world_copy)
        print("[generate_lep_world] Cleared LEP entities from world.")
        return 0

    layout = generate_layout(seed=args.seed)

    if args.dry_run:
        print(
            f"[generate_lep_world] DRY-RUN seed={layout['seed']}: "
            f"L={layout['line_length_m']:.3f}m, segs={layout['segment_lengths_m']}, "
            f"bend={layout['bend_angle_deg']:.2f} deg, colors={layout['color_counts']}"
        )
        return 0

    models_root = args.repo_root / "models"
    for span in layout["spans"]:
        write_span_model(span, models_root)

    gt_path, wires_path = write_ground_truth_and_wires(layout, args.repo_root)

    gz_share = ros2_pkg_share_realpath("clover2_gz_sim")
    world_sdf = gz_share / "worlds" / "clover2_aruco.sdf"
    patch_clover2_world(world_sdf, layout=layout, save_copy_path=args.save_world_copy)

    print(
        f"[generate_lep_world] SUCCESS seed={layout['seed']}: "
        f"L={layout['line_length_m']:.3f}m (segs={layout['segment_lengths_m']}), "
        f"face_sign={layout['face_sign']}, colors={layout['color_counts']}"
    )
    for t in layout["towers"]:
        bc = t["base_center"]
        c_str = ", ".join(f"{i['position']}:{i['color']}" for i in t["insulators"])
        print(
            f"  {t['name']}: center=({bc['x']:+.3f}, {bc['y']:+.3f}), "
            f"front_yaw={t['front_yaw_deg']:+.1f} deg, insulators=[{c_str}]"
        )
    print(f"[generate_lep_world] Ground truth: {gt_path}")
    print(f"[generate_lep_world] Wire schematic: {wires_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
