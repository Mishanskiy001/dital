#!/usr/bin/env python3

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import sys
import threading
import time
import traceback
from dataclasses import dataclass, field
from typing import Any, Dict, FrozenSet, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from clover2_fcu_bridge import (
    FCUClient,
    NavigationCanceledError,
    NavigationError,
    OffboardClient,
)
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from mavros_msgs.srv import CommandLong
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion, quaternion_matrix

TOWER_HEIGHT_M: float = 1.505
PLATE_CENTER_Z_M: float = 0.600
PLATE_FRONT_OFFSET_M: float = 0.232
PLATE_HALF_SIZE_M: float = 0.100

# табличка plate_blue на -X
INSULATOR_CERAMIC_LOCAL: Dict[int, Tuple[float, float, float]] = {
    1: (0.0, -0.60, 1.122),
    2: (0.0, +0.60, 1.122),
    3: (0.0, +0.60, 0.822),
    4: (0.0, -0.60, 0.822),
}
INSULATOR_HALF_W_M: float = 0.055
INSULATOR_HALF_H_M: float = 0.058

MAP_SAFE_LIMIT_M: float = 8.15
SCAN_ALT_M: float = 1.12
INSPECT_ALT_M: float = 0.96
RETURN_ALT_M: float = 1.85
CRUISE_SPEED_MPS: float = 0.85
INSPECT_SPEED_MPS: float = 0.75
CORRIDOR_LAT_OFFSET_M: float = 1.55
CORRIDOR_LONG_OFFSET_M: float = 1.15

COLOR_MAP_RU: Dict[str, Tuple[str, str]] = {
    "black": ("Чёрный", "Исправен"),
    "brown": ("Коричневый", "Износ"),
    "red": ("Красный", "Дефект"),
}


class MissionAbortedException(RuntimeError):
    pass


def wrap_to_pi(angle: float) -> float:
    w = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if w <= -math.pi:
        w += 2.0 * math.pi
    return w


def clamp_to_map(x: float, y: float, limit: float = MAP_SAFE_LIMIT_M) -> Tuple[float, float]:
    return (max(-limit, min(limit, x)), max(-limit, min(limit, y)))


def point_to_segment_dist_2d(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def local_to_world_xyz(
    tx: float, ty: float, tower_yaw: float, lx: float, ly: float, lz: float
) -> np.ndarray:
    cy, sy = math.cos(tower_yaw), math.sin(tower_yaw)
    return np.array(
        [tx + lx * cy - ly * sy, ty + lx * sy + ly * cy, lz],
        dtype=np.float64,
    )


@dataclass
class RayObservation:
    cam_xy: Tuple[float, float]
    bearing: float
    est_xy: Optional[Tuple[float, float]] = None
    weight: float = 1.0
    bbox_h: Optional[float] = None
    range_est: Optional[float] = None


@dataclass
class ViewRay:
    rid: int
    cam_xy: Tuple[float, float]
    bearing: float
    obs_list: List[RayObservation] = field(default_factory=list)
    est_xy: Optional[Tuple[float, float]] = None
    bbox_h: Optional[float] = None
    range_est: Optional[float] = None


@dataclass
class TowerCluster:
    observations: List[RayObservation] = field(default_factory=list)
    xy: Tuple[float, float] = (0.0, 0.0)
    triangulated: bool = False
    n_views: int = 1
    view_ray_ids: FrozenSet[int] = field(default_factory=frozenset)


def count_independent_views(
    cam_points: List[Tuple[float, float]], thresh_m: float = 0.85
) -> int:
    centers: List[Tuple[float, float]] = []
    for px, py in cam_points:
        if not any(math.hypot(px - cx, py - cy) < thresh_m for cx, cy in centers):
            centers.append((px, py))
    return len(centers)


def solve_ray_intersection(
    obs_list: List[RayObservation], min_parallax_deg: float = 10.0
) -> Optional[Tuple[float, float]]:
    if len(obs_list) < 2:
        return None

    # триангуляция при достаточном параллаксе
    bearings = [o.bearing for o in obs_list]
    max_sep = 0.0
    for i in range(len(bearings)):
        for j in range(i + 1, len(bearings)):
            diff = abs(wrap_to_pi(bearings[i] - bearings[j]))
            diff = min(diff, math.pi - diff)
            if diff > max_sep:
                max_sep = diff
    if max_sep < math.radians(min_parallax_deg):
        return None

    rows_a = []
    rows_b = []
    for o in obs_list:
        w = math.sqrt(max(o.weight, 0.1))
        nx = -math.sin(o.bearing)
        ny = math.cos(o.bearing)
        rows_a.append([w * nx, w * ny])
        rows_b.append(w * (nx * o.cam_xy[0] + ny * o.cam_xy[1]))

    a_mat = np.asarray(rows_a, dtype=np.float64)
    b_vec = np.asarray(rows_b, dtype=np.float64)
    try:
        sol, _, _, _ = np.linalg.lstsq(a_mat, b_vec, rcond=None)
    except np.linalg.LinAlgError:
        return None

    px, py = float(sol[0]), float(sol[1])
    if abs(px) > 9.5 or abs(py) > 9.5:
        return None

    in_front = 0
    for o in obs_list:
        vx, vy = px - o.cam_xy[0], py - o.cam_xy[1]
        if vx * math.cos(o.bearing) + vy * math.sin(o.bearing) > 0.3:
            in_front += 1
    if in_front < max(2, (len(obs_list) + 1) // 2):
        return None

    return (px, py)


def ray_distance_to_point(obs: Any, pt: Tuple[float, float]) -> float:
    vx = pt[0] - obs.cam_xy[0]
    vy = pt[1] - obs.cam_xy[1]
    along = vx * math.cos(obs.bearing) + vy * math.sin(obs.bearing)
    if along <= 0.2:
        return 999.0
    perp = abs(-math.sin(obs.bearing) * vx + math.cos(obs.bearing) * vy)
    return perp


def ray_angle_to_point(obs: Any, pt: Tuple[float, float]) -> float:
    vx = pt[0] - obs.cam_xy[0]
    vy = pt[1] - obs.cam_xy[1]
    if math.hypot(vx, vy) <= 0.3:
        return math.pi
    return abs(wrap_to_pi(math.atan2(vy, vx) - obs.bearing))


def ray_range_consistent(obs: Any, pt: Tuple[float, float]) -> bool:
    if obs.bbox_h is None or obs.bbox_h < 6.0 or obs.range_est is None:
        return True
    d = math.hypot(pt[0] - obs.cam_xy[0], pt[1] - obs.cam_xy[1])
    return (0.60 * obs.range_est) <= d <= (1.65 * obs.range_est)


def order_three_towers(points: List[Tuple[float, float]], drone_xy: Tuple[float, float]) -> List[Tuple[float, float]]:
    if len(points) != 3:
        return points
    dists = [
        (math.hypot(points[i][0] - points[j][0], points[i][1] - points[j][1]), i, j)
        for i in range(3)
        for j in range(i + 1, 3)
    ]
    _, i_end1, i_end2 = max(dists, key=lambda item: item[0])
    i_mid = (set((0, 1, 2)) - {i_end1, i_end2}).pop()

    d1 = math.hypot(points[i_end1][0] - drone_xy[0], points[i_end1][1] - drone_xy[1])
    d2 = math.hypot(points[i_end2][0] - drone_xy[0], points[i_end2][1] - drone_xy[1])
    if d1 <= d2:
        return [points[i_end1], points[i_mid], points[i_end2]]
    return [points[i_end2], points[i_mid], points[i_end1]]


def build_camera_ray_world(
    u: float, v: float, k_mat: np.ndarray, rot_map_cam: np.ndarray
) -> np.ndarray:
    fx, fy = float(k_mat[0, 0]), float(k_mat[1, 1])
    cx, cy = float(k_mat[0, 2]), float(k_mat[1, 2])
    d_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=np.float64)
    d_world = rot_map_cam @ d_cam
    n = float(np.linalg.norm(d_world))
    return d_world / max(n, 1e-9)


def project_world_to_pixel(
    pt_world: np.ndarray,
    cam_pos: np.ndarray,
    rot_map_cam: np.ndarray,
    k_mat: np.ndarray,
) -> Optional[Tuple[float, float, float]]:
    p_cam = rot_map_cam.T @ (pt_world - cam_pos)
    z = float(p_cam[2])
    if z <= 0.15:
        return None
    u = float(k_mat[0, 0] * (p_cam[0] / z) + k_mat[0, 2])
    v = float(k_mat[1, 1] * (p_cam[1] / z) + k_mat[1, 2])
    return (u, v, z)


def estimate_sky_v(s_ch: np.ndarray, v_ch: np.ndarray) -> float:
    sky_strip = v_ch[20:70, 100:540]
    sky_s = s_ch[20:70, 100:540]
    sky_pixels = sky_strip[sky_s < 25]
    return float(np.percentile(sky_pixels, 80)) if sky_pixels.size > 100 else 178.0


def detect_horizon_towers(
    bgr: np.ndarray,
    cam_pos: np.ndarray,
    rot_map_cam: np.ndarray,
    k_mat: np.ndarray,
) -> List[RayObservation]:
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s_ch = hsv[:, :, 1]
    v_ch = hsv[:, :, 2]

    sky_v = estimate_sky_v(s_ch, v_ch)

    fx, fy = float(k_mat[0, 0]), float(k_mat[1, 1])
    cx, cy = float(k_mat[0, 2]), float(k_mat[1, 2])
    us = (np.arange(w, dtype=np.float64) - cx) / fx
    vs = (np.arange(h, dtype=np.float64) - cy) / fy
    uu, vv = np.meshgrid(us, vs)

    rz = rot_map_cam[2, 0] * uu + rot_map_cam[2, 1] * vv + rot_map_cam[2, 2]
    rx = rot_map_cam[0, 0] * uu + rot_map_cam[0, 1] * vv + rot_map_cam[0, 2]
    ry = rot_map_cam[1, 0] * uu + rot_map_cam[1, 1] * vv + rot_map_cam[1, 2]
    horiz = np.hypot(rx, ry)

    above_mask = (rz > 0.004 * horiz) & (rz < 0.45 * horiz)
    above_mask[:120, :] = False

    fg_mask = above_mask & (
        (np.abs(sky_v - v_ch.astype(np.float32)) > 18.0) | ((s_ch > 50) & (v_ch < 240))
    )
    fg_mask[:, fg_mask.sum(axis=0) < 2] = False
    fg_u8 = fg_mask.astype(np.uint8) * 255

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    closed = cv2.morphologyEx(fg_u8, cv2.MORPH_CLOSE, kernel)

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    peak_items: List[Tuple[float, float, float, Optional[Tuple[float, float]], float]] = []

    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        x0 = int(stats[lbl, cv2.CC_STAT_LEFT])
        y0 = int(stats[lbl, cv2.CC_STAT_TOP])
        bw = int(stats[lbl, cv2.CC_STAT_WIDTH])
        bh = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        if area < 12 or bh < 3 or bw < 3:
            continue
        if x0 <= 2 or (x0 + bw) >= (w - 3):
            continue

        comp_raw = fg_mask & (labels == lbl)
        ys, xs = np.nonzero(comp_raw)
        if xs.size < 6:
            continue

        v_top = float(np.percentile(ys, 2))
        v_cut = v_top + max(4.0, 0.35 * (float(ys.max()) - v_top))
        peak_xs = xs[ys <= v_cut]
        if peak_xs.size < 5:
            peak_xs = xs
        u_peak = 0.5 * (float(np.percentile(peak_xs, 5)) + float(np.percentile(peak_xs, 95)))

        ray_peak = build_camera_ray_world(u_peak, v_top, k_mat, rot_map_cam)
        bearing = math.atan2(float(ray_peak[1]), float(ray_peak[0]))

        est_xy: Optional[Tuple[float, float]] = None
        if ray_peak[2] > 0.015 and TOWER_HEIGHT_M > float(cam_pos[2]) + 0.08:
            t_dist = (TOWER_HEIGHT_M - float(cam_pos[2])) / float(ray_peak[2])
            if 1.0 <= t_dist <= 13.5:
                ex = float(cam_pos[0] + t_dist * ray_peak[0])
                ey = float(cam_pos[1] + t_dist * ray_peak[1])
                if abs(ex) <= 9.2 and abs(ey) <= 9.2:
                    est_xy = (ex, ey)

        peak_items.append((u_peak, v_top, bearing, est_xy, min(3.0, area / 150.0)))

    b_ch = bgr[:, :, 0].astype(np.float32)
    g_ch = bgr[:, :, 1].astype(np.float32)
    r_ch = bgr[:, :, 2].astype(np.float32)
    h_ch = hsv[:, :, 0]
    blue_mask = (
        (h_ch >= 95)
        & (h_ch <= 136)
        & (s_ch >= 70)
        & (v_ch >= 35)
        & (b_ch > 1.35 * r_ch)
        & (b_ch > 1.15 * g_ch)
    )
    blue_u8 = blue_mask.astype(np.uint8) * 255
    blue_closed = cv2.morphologyEx(
        blue_u8, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    )
    b_num, _, b_stats, b_centroids = cv2.connectedComponentsWithStats(blue_closed, connectivity=8)
    blue_plates: List[Tuple[float, float, Tuple[float, float, float]]] = []
    for blbl in range(1, b_num):
        b_area = int(b_stats[blbl, cv2.CC_STAT_AREA])
        by = int(b_stats[blbl, cv2.CC_STAT_TOP])
        bw_b = int(b_stats[blbl, cv2.CC_STAT_WIDTH])
        bh_b = int(b_stats[blbl, cv2.CC_STAT_HEIGHT])
        if b_area < 12 or bw_b < 2 or bh_b < 6:
            continue
        if by <= 0 or (by + bh_b) >= (h - 1):
            continue
        bcx = float(b_centroids[blbl][0])
        bcy = float(b_centroids[blbl][1])
        ray_b = build_camera_ray_world(bcx, bcy, k_mat, rot_map_cam)
        if ray_b[2] >= -0.02:
            continue
        # оценка дальности по высоте таблички
        range_est = float(fy * (2.0 * PLATE_HALF_SIZE_M) / float(bh_b))
        if not (1.0 <= range_est <= 15.0):
            continue
        horiz_n = math.hypot(float(ray_b[0]), float(ray_b[1]))
        if horiz_n < 1e-6:
            continue
        pt_top_est = np.array(
            [
                cam_pos[0] + range_est * float(ray_b[0]) / horiz_n,
                cam_pos[1] + range_est * float(ray_b[1]) / horiz_n,
                TOWER_HEIGHT_M,
            ],
            dtype=np.float64,
        )
        proj_top = project_world_to_pixel(pt_top_est, cam_pos, rot_map_cam, k_mat)
        if proj_top is not None:
            blue_plates.append((float(bh_b), range_est, proj_top))

    matches: List[Tuple[float, int, int]] = []
    for p_idx, (u_peak, v_top, _, _, _) in enumerate(peak_items):
        for b_idx, (_, r_est, proj_top) in enumerate(blue_plates):
            du = abs(proj_top[0] - u_peak)
            dv = abs(proj_top[1] - v_top)
            if du <= max(18.0, 0.35 * fx / r_est + 12.0) and dv <= max(
                28.0, 0.35 * fy / r_est + 16.0
            ):
                matches.append((du + 0.5 * dv, p_idx, b_idx))
    matches.sort(key=lambda item: item[0])

    used_peaks: set[int] = set()
    used_plates: set[int] = set()
    peak_plate: Dict[int, Tuple[float, float]] = {}
    for _, p_idx, b_idx in matches:
        if p_idx in used_peaks or b_idx in used_plates:
            continue
        used_peaks.add(p_idx)
        used_plates.add(b_idx)
        peak_plate[p_idx] = (blue_plates[b_idx][0], blue_plates[b_idx][1])

    observations: List[RayObservation] = []
    for p_idx, (_, _, bearing, est_xy, weight) in enumerate(peak_items):
        bh_val, r_val = peak_plate.get(p_idx, (None, None))
        observations.append(
            RayObservation(
                cam_xy=(float(cam_pos[0]), float(cam_pos[1])),
                bearing=bearing,
                est_xy=est_xy,
                weight=weight,
                bbox_h=bh_val,
                range_est=r_val,
            )
        )

    return observations


def extract_closeup_tower_axis_ray(
    bgr: np.ndarray,
    cam_pos: np.ndarray,
    rot_map_cam: np.ndarray,
    k_mat: np.ndarray,
    approx_xy: Tuple[float, float],
) -> Optional[RayObservation]:
    h, w = bgr.shape[:2]
    p_top = project_world_to_pixel(
        np.array([approx_xy[0], approx_xy[1], TOWER_HEIGHT_M], dtype=np.float64),
        cam_pos,
        rot_map_cam,
        k_mat,
    )
    p_cap_low = project_world_to_pixel(
        np.array([approx_xy[0], approx_xy[1], 1.33], dtype=np.float64),
        cam_pos,
        rot_map_cam,
        k_mat,
    )
    if p_top is None or p_cap_low is None:
        return None

    u_exp = 0.5 * (p_top[0] + p_cap_low[0])
    v_hi = max(120, int(round(p_top[1])) - 28)
    v_lo = min(h - 1, int(round(p_cap_low[1])) + 8)
    u_lo = max(0, int(round(u_exp)) - 95)
    u_hi = min(w - 1, int(round(u_exp)) + 95)
    if v_lo <= v_hi + 4 or u_hi <= u_lo + 10:
        return None

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s_ch = hsv[:, :, 1]
    v_ch = hsv[:, :, 2]
    sky_v = estimate_sky_v(s_ch, v_ch)

    roi_v = v_ch[v_hi:v_lo, u_lo:u_hi]
    roi_s = s_ch[v_hi:v_lo, u_lo:u_hi]
    fg = ((sky_v - roi_v.astype(np.float32)) > 20.0) | (roi_s > 55)
    fg_u8 = fg.astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 5))
    closed = cv2.morphologyEx(fg_u8, cv2.MORPH_CLOSE, kernel)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(closed, connectivity=8)
    best_lbl = -1
    best_score = -1e9
    exp_local_u = u_exp - u_lo
    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < 35:
            continue
        du = abs(float(centroids[lbl][0]) - exp_local_u)
        score = area - 4.0 * du
        if score > best_score:
            best_score = score
            best_lbl = lbl

    if best_lbl < 0:
        return None

    ys, xs = np.nonzero(fg & (labels == best_lbl))
    if xs.size < 20:
        return None

    y_min = int(ys.min())
    cap_mask = ys <= (y_min + max(8, int(round(0.75 * (p_cap_low[1] - p_top[1])))))
    cap_xs = xs[cap_mask]
    cap_ys = ys[cap_mask]
    if cap_xs.size < 10:
        cap_xs, cap_ys = xs, ys

    u_center = u_lo + 0.5 * (float(np.percentile(cap_xs, 3)) + float(np.percentile(cap_xs, 97)))
    v_center = v_hi + float(np.median(cap_ys))
    ray = build_camera_ray_world(u_center, v_center, k_mat, rot_map_cam)
    bearing = math.atan2(float(ray[1]), float(ray[0]))

    return RayObservation(
        cam_xy=(float(cam_pos[0]), float(cam_pos[1])),
        bearing=bearing,
        est_xy=approx_xy,
        weight=2.0,
    )


def score_blue_plate(
    bgr: np.ndarray,
    cam_pos: np.ndarray,
    rot_map_cam: np.ndarray,
    k_mat: np.ndarray,
    tower_xy: Tuple[float, float],
    cand_front_yaw: float,
) -> int:
    h, w = bgr.shape[:2]
    nx, ny = math.cos(cand_front_yaw), math.sin(cand_front_yaw)

    to_cam_x = float(cam_pos[0]) - tower_xy[0]
    to_cam_y = float(cam_pos[1]) - tower_xy[1]
    if (to_cam_x * nx + to_cam_y * ny) <= 0.10:
        return 0

    tx, ty = -ny, nx
    plate_center = np.array(
        [
            tower_xy[0] + PLATE_FRONT_OFFSET_M * nx,
            tower_xy[1] + PLATE_FRONT_OFFSET_M * ny,
            PLATE_CENTER_Z_M,
        ],
        dtype=np.float64,
    )

    us, vs = [], []
    for ds in (-PLATE_HALF_SIZE_M, PLATE_HALF_SIZE_M):
        for dz in (-PLATE_HALF_SIZE_M, PLATE_HALF_SIZE_M):
            corner = plate_center + np.array([ds * tx, ds * ty, dz], dtype=np.float64)
            proj = project_world_to_pixel(corner, cam_pos, rot_map_cam, k_mat)
            if proj is None:
                return 0
            us.append(proj[0])
            vs.append(proj[1])

    pad = 16
    u0 = max(0, int(math.floor(min(us))) - pad)
    u1 = min(w, int(math.ceil(max(us))) + pad)
    v0 = max(0, int(math.floor(min(vs))) - pad)
    v1 = min(h, int(math.ceil(max(vs))) + pad)
    if u1 <= u0 + 4 or v1 <= v0 + 4:
        return 0

    roi_bgr = bgr[v0:v1, u0:u1]
    roi_hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    b_ch = roi_bgr[:, :, 0].astype(np.float32)
    g_ch = roi_bgr[:, :, 1].astype(np.float32)
    r_ch = roi_bgr[:, :, 2].astype(np.float32)
    h_ch = roi_hsv[:, :, 0]
    s_ch = roi_hsv[:, :, 1]
    v_ch = roi_hsv[:, :, 2]

    blue_mask = (
        (h_ch >= 96)
        & (h_ch <= 134)
        & (s_ch >= 85)
        & (v_ch >= 38)
        & (b_ch > 1.45 * r_ch)
        & (b_ch > 1.20 * g_ch)
    )
    return int(np.count_nonzero(blue_mask))


def measure_insulator_color_votes(
    bgr: np.ndarray,
    cam_pos: np.ndarray,
    rot_map_cam: np.ndarray,
    k_mat: np.ndarray,
    tower_xy: Tuple[float, float],
    tower_yaw: float,
    position: int,
) -> Optional[Tuple[int, int, int]]:
    h, w = bgr.shape[:2]
    lx, ly, lz = INSULATOR_CERAMIC_LOCAL[position]
    center_w = local_to_world_xyz(tower_xy[0], tower_xy[1], tower_yaw, lx, ly, lz)

    us, vs = [], []
    for dx in (-INSULATOR_HALF_W_M, INSULATOR_HALF_W_M):
        for dy in (-INSULATOR_HALF_W_M, INSULATOR_HALF_W_M):
            for dz in (-INSULATOR_HALF_H_M, INSULATOR_HALF_H_M):
                corner = center_w + np.array([dx, dy, dz], dtype=np.float64)
                proj = project_world_to_pixel(corner, cam_pos, rot_map_cam, k_mat)
                if proj is None:
                    return None
                us.append(proj[0])
                vs.append(proj[1])

    pad = 5
    u0 = max(0, int(math.floor(min(us))) - pad)
    u1 = min(w, int(math.ceil(max(us))) + pad)
    v0 = max(0, int(math.floor(min(vs))) - pad)
    v1 = min(h, int(math.ceil(max(vs))) + pad)
    if u1 <= u0 + 4 or v1 <= v0 + 4:
        return None

    roi_bgr = bgr[v0:v1, u0:u1]
    roi_hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    b_ch = roi_bgr[:, :, 0].astype(np.float32)
    g_ch = roi_bgr[:, :, 1].astype(np.float32)
    r_ch = roi_bgr[:, :, 2].astype(np.float32)
    h_ch = roi_hsv[:, :, 0]
    s_ch = roi_hsv[:, :, 1]
    v_ch = roi_hsv[:, :, 2]

    red_mask = (
        ((h_ch <= 7) | (h_ch >= 166))
        & (s_ch >= 80)
        & (v_ch >= 42)
        & (r_ch > 2.15 * g_ch)
        & (r_ch > 2.15 * b_ch)
    )
    brown_mask = (
        (h_ch >= 7)
        & (h_ch <= 28)
        & (s_ch >= 55)
        & (v_ch >= 28)
        & (v_ch <= 215)
        & (r_ch > 1.25 * g_ch)
        & (g_ch > 1.15 * b_ch)
    )
    black_mask = (s_ch <= 65) & (v_ch <= 62) & (~red_mask) & (~brown_mask)

    return (
        int(np.count_nonzero(red_mask)),
        int(np.count_nonzero(brown_mask)),
        int(np.count_nonzero(black_mask)),
    )


def decide_insulator_color(votes: List[Tuple[int, int, int]]) -> str:
    if not votes:
        return "black"
    reds = [v[0] for v in votes]
    browns = [v[1] for v in votes]
    r_score = float(np.percentile(reds, 70))
    b_score = float(np.percentile(browns, 70))

    if r_score >= 10.0 and r_score >= 0.75 * b_score:
        return "red"
    if b_score >= 10.0:
        return "brown"
    return "black"


class LepInspectorNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "lep_inspector_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self._cb_group = ReentrantCallbackGroup()
        self._bridge = CvBridge()

        self._fcu = FCUClient(self)
        self._offboard = OffboardClient(self)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_long_client = self.create_client(
            CommandLong, "/mavros/cmd/command", callback_group=self._cb_group
        )
        self._param_set_client = self.create_client(
            SetParameters, "/mavros/param/set_parameters", callback_group=self._cb_group
        )
        self._sitl_cbrk_set: bool = False

        self._img_lock = threading.Lock()
        self._latest_bgr: Optional[np.ndarray] = None
        self._latest_img_seq: int = 0
        self._front_k: Optional[np.ndarray] = None

        # калибровка z_bias по VIO
        self._z_bias_lock = threading.Lock()
        self._z_bias_samples: deque = deque(maxlen=25)
        self._z_bias: float = 0.0
        self._z_bias_jump_streak: int = 0
        self._vio_hist: deque = deque(maxlen=40)
        self._last_z_bias_stamp_ns: int = -1
        self._last_tf_fallback_ns: int = -1
        self._vio_tf_clock_matched: bool = False
        self._airborne_bias_reset: bool = False

        img_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/mavros/clover2_vio/pose_cov",
            self._on_vio_pose,
            img_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Image,
            "/front_camera/camera/image_raw",
            self._on_front_image,
            img_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            CameraInfo,
            "/front_camera/camera/camera_info",
            self._on_front_info,
            img_qos,
            callback_group=self._cb_group,
        )
        rel_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            Image,
            "/front_camera/camera/image_raw",
            self._on_front_image,
            rel_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            CameraInfo,
            "/front_camera/camera/camera_info",
            self._on_front_info,
            rel_qos,
            callback_group=self._cb_group,
        )

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._insulators_pub = self.create_publisher(String, "/insulators", latched_qos)
        self._status_pub = self.create_publisher(String, "/mission/status", latched_qos)

        self.create_service(
            Trigger, "/mission/start", self._srv_start, callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/stop", self._srv_stop, callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/kill", self._srv_kill, callback_group=self._cb_group
        )

        self._state_lock = threading.Lock()
        self._mission_state: str = "IDLE"
        self._mission_phase: str = "IDLE"
        self._mission_msg: str = "Ready to start inspection"
        self._abort_event = threading.Event()
        self._kill_event = threading.Event()
        self._active_nav_task: Any = None
        self._mission_thread: Optional[threading.Thread] = None
        self._takeoffs: int = 0
        self._landings: int = 0

        self._towers_reg: Dict[str, Dict[str, Any]] = {}
        self._insulators_reg: Dict[Tuple[str, int], Dict[str, Any]] = {}

        self.create_timer(0.5, self._publish_status, callback_group=self._cb_group)
        self._publish_status()
        self.get_logger().info("LepInspectorNode initialized (IDLE).")

    def _on_front_image(self, msg: Image) -> None:
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with self._img_lock:
            self._latest_bgr = bgr
            self._latest_img_seq += 1

    def _on_front_info(self, msg: CameraInfo) -> None:
        if len(msg.k) == 9 and msg.k[0] > 1.0:
            k_mat = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            with self._img_lock:
                self._front_k = k_mat

    def _on_vio_pose(self, msg: PoseWithCovarianceStamped) -> None:
        z_vio = float(msg.pose.pose.position.z)
        if not math.isfinite(z_vio) or not (-0.1 <= z_vio <= 5.0):
            return
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        with self._z_bias_lock:
            if self._vio_hist and stamp_ns <= self._vio_hist[-1][1]:
                return
            self._vio_hist.append((msg.header.stamp, stamp_ns, z_vio))
            hist_snapshot = list(self._vio_hist)
            last_used_ns = self._last_z_bias_stamp_ns
            clock_matched = self._vio_tf_clock_matched
            last_fb_ns = self._last_tf_fallback_ns

        matched_sample: Optional[float] = None
        matched_stamp_ns: int = -1
        z_sample_ref: float = z_vio
        for s_stamp, s_ns, z_s in reversed(hist_snapshot):
            if s_ns <= last_used_ns:
                break
            try:
                tf = self._tf_buffer.lookup_transform(
                    "map", "base_link", Time.from_msg(s_stamp)
                )
            except Exception:
                continue
            matched_sample = float(tf.transform.translation.z) - z_s
            matched_stamp_ns = s_ns
            z_sample_ref = z_s
            clock_matched = True
            break

        if matched_sample is None:
            if clock_matched or len(hist_snapshot) < 6:
                return
            recent_z = [item[2] for item in hist_snapshot[-6:]]
            if (max(recent_z) - min(recent_z)) > 0.015:
                return
            try:
                tf = self._tf_buffer.lookup_transform("map", "base_link", Time())
            except Exception:
                return
            tf_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
            if tf_ns <= last_fb_ns:
                return
            matched_sample = float(tf.transform.translation.z) - z_vio
            z_sample_ref = z_vio
            with self._z_bias_lock:
                self._last_tf_fallback_ns = tf_ns

        if not (-0.5 <= matched_sample <= 1.2):
            return

        recalibrated = False
        airborne_reset = False
        with self._z_bias_lock:
            if matched_stamp_ns > self._last_z_bias_stamp_ns:
                self._last_z_bias_stamp_ns = matched_stamp_ns
            if clock_matched:
                self._vio_tf_clock_matched = True
            if not self._airborne_bias_reset and z_sample_ref > 0.65:
                self._z_bias_samples.clear()
                self._z_bias_samples.append(matched_sample)
                self._z_bias = matched_sample
                self._z_bias_jump_streak = 0
                self._airborne_bias_reset = True
                airborne_reset = True
            elif len(self._z_bias_samples) >= 3 and abs(matched_sample - self._z_bias) > 0.12:
                self._z_bias_jump_streak += 1
                if self._z_bias_jump_streak >= 3:
                    self._z_bias_samples.clear()
                    self._z_bias_samples.append(matched_sample)
                    self._z_bias = matched_sample
                    self._z_bias_jump_streak = 0
                    recalibrated = True
                else:
                    return
            else:
                self._z_bias_jump_streak = 0
                self._z_bias_samples.append(matched_sample)
                self._z_bias = float(np.median(self._z_bias_samples))
        if airborne_reset:
            self.get_logger().info(
                f"Calibrated airborne map->odom Z bias: {matched_sample:+.3f}m"
            )
        elif recalibrated:
            self.get_logger().info(
                f"Recalibrated map->odom Z bias after VIO reset: {matched_sample:+.3f}m"
            )

    def _get_z_bias(self) -> float:
        with self._z_bias_lock:
            return self._z_bias

    def _set_state(self, state: str, phase: str, msg: str) -> None:
        with self._state_lock:
            self._mission_state = state
            self._mission_phase = phase
            self._mission_msg = msg
        self.get_logger().info(f"[{state}/{phase}] {msg}")
        self._publish_status()

    def _publish_status(self) -> None:
        pos = self._get_drone_pose_safe()
        with self._state_lock:
            payload = {
                "state": self._mission_state,
                "active": self._mission_state in ("RUNNING", "STOPPING"),
                "phase": self._mission_phase,
                "message": self._mission_msg,
                "drone_x": None if pos is None else round(pos[0], 4),
                "drone_y": None if pos is None else round(pos[1], 4),
                "drone_z": None if pos is None else round(pos[2], 4),
                "drone_yaw": None if pos is None else round(pos[3], 4),
                "is_armed": bool(self._fcu.is_armed()),
                "flight_mode": str(self._fcu.flight_mode()),
                "takeoffs": self._takeoffs,
                "landings": self._landings,
                "towers_found": len(self._towers_reg),
                "insulators_found": len(self._insulators_reg),
            }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _update_tower_and_publish(
        self,
        tower_id: str,
        x: float,
        y: float,
        front_yaw_rad: float,
        insulator_colors: Dict[int, str],
    ) -> None:
        rx = round(float(x), 4)
        ry = round(float(y), 4)
        fy_deg = round(math.degrees(front_yaw_rad), 2)

        with self._state_lock:
            self._towers_reg[tower_id] = {
                "tower_id": tower_id,
                "x": rx,
                "y": ry,
                "front_yaw_deg": fy_deg,
            }
            for pos_num, color_key in sorted(insulator_colors.items()):
                color_ru, state_ru = COLOR_MAP_RU[color_key]
                self._insulators_reg[(tower_id, int(pos_num))] = {
                    "tower_id": tower_id,
                    "x": rx,
                    "y": ry,
                    "insulator_number": int(pos_num),
                    "color": color_key,
                    "color_ru": color_ru,
                    "state": state_ru,
                }
            for (tid, _), rec in self._insulators_reg.items():
                if tid == tower_id:
                    rec["x"] = rx
                    rec["y"] = ry

            towers_list = [self._towers_reg[k] for k in sorted(self._towers_reg.keys())]
            ins_list = [
                self._insulators_reg[k]
                for k in sorted(self._insulators_reg.keys(), key=lambda p: (p[0], p[1]))
            ]
            state_str = self._mission_state

        now_sec = self.get_clock().now().nanoseconds / 1e9
        payload = {
            "frame_id": "map",
            "timestamp_sec": round(now_sec, 3),
            "mission_state": state_str,
            "towers_count": len(towers_list),
            "insulators_count": len(ins_list),
            "towers": towers_list,
            "insulators": ins_list,
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self._insulators_pub.publish(out)
        self._publish_status()
        self.get_logger().info(
            f"Published /insulators: {tower_id} at ({rx:+.3f}, {ry:+.3f}), "
            f"front={fy_deg:+.1f} deg, colors={insulator_colors}"
        )

    def start_mission(self) -> Tuple[bool, str]:
        with self._state_lock:
            if self._mission_thread is not None and self._mission_thread.is_alive():
                return False, "Mission is already running"
            self._abort_event.clear()
            self._kill_event.clear()
            self._towers_reg.clear()
            self._insulators_reg.clear()
            self._takeoffs = 0
            self._landings = 0
            with self._z_bias_lock:
                self._airborne_bias_reset = False
                self._z_bias_jump_streak = 0
            self._mission_state = "RUNNING"
            self._mission_phase = "INIT"
            self._mission_msg = "Starting autonomous LEP inspection"
            self._mission_thread = threading.Thread(target=self._run_mission_wrapper, daemon=True)
            self._mission_thread.start()
        self._publish_status()
        return True, "Mission started"

    def _srv_start(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        res.success, res.message = self.start_mission()
        return res

    def _srv_stop(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.get_logger().warning("STOP requested: aborting mission and landing!")
        self._abort_event.set()
        self._cancel_active_nav()
        with self._state_lock:
            self._mission_state = "STOPPING"
            self._mission_phase = "STOP_LAND"
            self._mission_msg = "Stop received: executing emergency landing"
        self._publish_status()
        try:
            self._offboard.land()
        except Exception as exc:
            self.get_logger().error(f"Land call error on stop: {exc}")
        res.success = True
        res.message = "Mission stopped, landing commanded"
        return res

    def _srv_kill(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.get_logger().error("KILL SWITCH triggered: cancelling flight and force-disarming!")
        self._kill_event.set()
        self._abort_event.set()
        self._cancel_active_nav()
        ok = self._force_disarm()
        with self._state_lock:
            self._mission_state = "KILLED"
            self._mission_phase = "KILL_SWITCH"
            self._mission_msg = f"Kill switch activated (force_disarm={ok})"
        self._publish_status()
        res.success = True
        res.message = f"Kill switch executed (force_disarm={ok})"
        return res

    def _cancel_task_safe(self, task: Any) -> None:
        if task is not None:
            try:
                task.cancel()
            except Exception:
                pass

    def _cancel_active_nav(self) -> None:
        self._cancel_task_safe(self._active_nav_task)

    def _force_disarm(self) -> bool:
        ok = False
        try:
            if self._cmd_long_client.wait_for_service(timeout_sec=1.0):
                req = CommandLong.Request()
                req.broadcast = False
                req.command = 400
                req.confirmation = 0
                req.param1 = 0.0
                req.param2 = 21196.0
                fut = self._cmd_long_client.call_async(req)
                t0 = time.monotonic()
                while not fut.done() and (time.monotonic() - t0) < 2.0:
                    time.sleep(0.05)
                if fut.done() and fut.result() is not None:
                    ok = bool(fut.result().success)
        except Exception as exc:
            self.get_logger().error(f"CommandLong force-disarm error: {exc}")
        try:
            self._fcu.disarm()
        except Exception:
            pass
        return ok

    def _ensure_px4_sitl_arming_params(self) -> None:
        # CBRK_SUPPLY_CHK = 894281 для SITL
        if self._sitl_cbrk_set:
            return
        try:
            if not self._param_set_client.wait_for_service(timeout_sec=1.5):
                self.get_logger().warning(
                    "Service /mavros/param/set_parameters unavailable; skipping CBRK_SUPPLY_CHK=894281"
                )
                return
            req = SetParameters.Request()
            req.parameters = [
                ParameterMsg(
                    name="CBRK_SUPPLY_CHK",
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_INTEGER,
                        integer_value=894281,
                    ),
                )
            ]
            fut = self._param_set_client.call_async(req)
            t0 = time.monotonic()
            while not fut.done() and (time.monotonic() - t0) < 2.0:
                if self._abort_event.is_set() or not rclpy.ok():
                    return
                time.sleep(0.05)
            if not fut.done() or fut.result() is None:
                self.get_logger().warning(
                    "Timed out setting CBRK_SUPPLY_CHK=894281 via /mavros/param/set_parameters"
                )
                return
            results = list(fut.result().results)
            if results and bool(results[0].successful):
                self._sitl_cbrk_set = True
                self.get_logger().info("Set PX4 SITL parameter CBRK_SUPPLY_CHK=894281")
            else:
                reason = results[0].reason if results else "empty response"
                self.get_logger().warning(
                    f"Failed to set CBRK_SUPPLY_CHK=894281: {reason}"
                )
        except Exception as exc:
            self.get_logger().warning(
                f"Error setting CBRK_SUPPLY_CHK=894281: {exc}"
            )

    def _sleep_check(self, duration_s: float) -> None:
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            if self._abort_event.is_set() or not rclpy.ok():
                raise MissionAbortedException("Mission aborted")
            time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    def _get_drone_pose_safe(self) -> Optional[Tuple[float, float, float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform("map", "base_link", Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            _, _, yaw = euler_from_quaternion((q.x, q.y, q.z, q.w))
            return (float(t.x), float(t.y), float(t.z) - self._get_z_bias(), float(yaw))
        except Exception:
            return None

    def _get_odom_pose_safe(self) -> Optional[Tuple[float, float, float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform("odom", "base_link", Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            _, _, yaw = euler_from_quaternion((q.x, q.y, q.z, q.w))
            return (float(t.x), float(t.y), float(t.z), float(yaw))
        except Exception:
            return None

    def _get_front_camera_pose(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        try:
            tf = self._tf_buffer.lookup_transform("map", "front_camera_link", Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            pos = np.array([t.x, t.y, t.z - self._get_z_bias()], dtype=np.float64)
            rot = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
            return (pos, rot)
        except Exception:
            return None

    def _capture_snapshot(self, wait_new_frame: bool = True, timeout_s: float = 3.0) -> Tuple[
        np.ndarray, np.ndarray, np.ndarray, np.ndarray
    ]:
        with self._img_lock:
            prev_seq = self._latest_img_seq
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                raise MissionAbortedException("Mission aborted")
            with self._img_lock:
                ready = (
                    self._latest_bgr is not None
                    and self._front_k is not None
                    and (not wait_new_frame or self._latest_img_seq > prev_seq)
                )
                if ready:
                    bgr = self._latest_bgr.copy()
                    k_mat = self._front_k.copy()
                    cam_tf = self._get_front_camera_pose()
                    if cam_tf is not None:
                        return bgr, cam_tf[0], cam_tf[1], k_mat
            time.sleep(0.03)
        raise RuntimeError("Timed out capturing synchronized front_camera frame + TF")

    def _navigate_and_settle(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        speed: float = CRUISE_SPEED_MPS,
        pos_tol: float = 0.24,
        yaw_tol: float = 0.11,
        settle_s: float = 0.45,
        nav_timeout: float = 35.0,
    ) -> None:
        if self._abort_event.is_set():
            raise MissionAbortedException("Mission aborted")

        tx, ty = clamp_to_map(x, y)
        tyaw = wrap_to_pi(yaw)

        for attempt in range(1, 4):
            if self._abort_event.is_set():
                raise MissionAbortedException("Mission aborted")
            z_cmd = z + self._get_z_bias()
            pose_now = self._get_drone_pose_safe()
            if pose_now is not None:
                dist = math.hypot(tx - pose_now[0], ty - pose_now[1]) + abs(z - pose_now[2])
                attempt_timeout = min(
                    nav_timeout, max(14.0, dist / max(speed, 0.35) * 2.8 + 10.0)
                )
            else:
                attempt_timeout = nav_timeout
            task = None
            try:
                task = self._offboard.navigate("map", x=tx, y=ty, z=z_cmd, yaw=tyaw, speed=speed)
                self._active_nav_task = task
                task.wait(timeout=attempt_timeout)
                break
            except NavigationCanceledError as exc:
                raise MissionAbortedException("Navigation canceled") from exc
            except NavigationError as exc:
                if self._abort_event.is_set():
                    raise MissionAbortedException("Mission aborted") from exc
                self._cancel_task_safe(task)
                self._active_nav_task = None
                self.get_logger().warning(
                    f"navigate_async attempt {attempt}/3 failed ({exc}); retrying after 1.6s"
                )
                if attempt == 3:
                    raise RuntimeError(f"Navigation failed after 3 attempts: {exc}") from exc
                self._sleep_check(1.6)
            finally:
                self._active_nav_task = None

        xy_tol = max(pos_tol, 0.38)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                raise MissionAbortedException("Mission aborted")
            pose = self._get_drone_pose_safe()
            if pose is not None:
                d_xy = math.hypot(pose[0] - tx, pose[1] - ty)
                d_z = abs(pose[2] - z)
                d_yaw = abs(wrap_to_pi(pose[3] - tyaw))
                if d_xy <= xy_tol and d_z <= 0.20 and d_yaw <= yaw_tol:
                    break
            time.sleep(0.08)

        self._sleep_check(settle_s)

    def _safe_takeoff(self, target_z: float = SCAN_ALT_M) -> None:
        self._ensure_px4_sitl_arming_params()
        self._set_state("RUNNING", "TAKEOFF", f"Waiting for TF & front_camera before takeoff to z={target_z:.2f}m")
        t_wait_start = time.monotonic()
        deadline = t_wait_start + 30.0
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                raise MissionAbortedException("Mission aborted")
            pose = self._get_drone_pose_safe()
            cam_tf = self._get_front_camera_pose()
            with self._img_lock:
                cam_ok = self._latest_bgr is not None and self._front_k is not None
            with self._z_bias_lock:
                n_bias = len(self._z_bias_samples)
                bias_val = self._z_bias
            bias_ok = (n_bias >= 3) or ((time.monotonic() - t_wait_start) >= 5.0 and n_bias >= 1)
            if pose is not None and cam_tf is not None and cam_ok and bias_ok:
                self.get_logger().info(
                    f"Calibrated map->odom Z bias: {bias_val:+.3f}m (samples={n_bias})"
                )
                break

            if (time.monotonic() - t_wait_start) >= 4.0 and pose is None and cam_ok:
                odom_pose = self._get_odom_pose_safe()
                if odom_pose is not None:
                    self.get_logger().info(
                        "map->base_link TF unavailable on ground (no ArUco in FOV); "
                        "taking off vertically in odom frame to acquire ArUco lock"
                    )
                    ox, oy, oz, oyaw = odom_pose
                    odom_target_z = oz + max(target_z - 0.10, 0.95)
                    taken_off_odom = False
                    for attempt in range(1, 5):
                        if self._abort_event.is_set():
                            raise MissionAbortedException("Mission aborted")
                        cur_odom = self._get_odom_pose_safe()
                        if cur_odom is not None:
                            ox, oy, _, oyaw = cur_odom
                        task = None
                        try:
                            task = self._offboard.navigate(
                                "odom", x=ox, y=oy, z=odom_target_z, yaw=oyaw, speed=0.55
                            )
                            self._active_nav_task = task
                            task.wait(timeout=20.0)
                            self._active_nav_task = None
                            self._takeoffs = 1
                            taken_off_odom = True
                            break
                        except NavigationCanceledError as exc:
                            self._active_nav_task = None
                            raise MissionAbortedException("Takeoff canceled") from exc
                        except NavigationError as exc:
                            self._cancel_task_safe(task)
                            self._active_nav_task = None
                            self.get_logger().warning(f"Odom takeoff attempt {attempt}/4 failed: {exc}")
                            self._sleep_check(1.6)
                            if self._fcu.is_armed():
                                cur_odom = self._get_odom_pose_safe()
                                if cur_odom is not None and abs(cur_odom[2] - odom_target_z) <= 0.25:
                                    self._takeoffs = 1
                                    taken_off_odom = True
                                    break
                    if not taken_off_odom:
                        raise RuntimeError("Odom takeoff failed after 4 attempts")

                    with self._z_bias_lock:
                        self._z_bias_samples.clear()
                        self._z_bias = 0.0
                        self._z_bias_jump_streak = 0

                    t_lock_start = time.monotonic()
                    lock_deadline = t_lock_start + 15.0
                    while time.monotonic() < lock_deadline:
                        if self._abort_event.is_set():
                            raise MissionAbortedException("Mission aborted")
                        pose = self._get_drone_pose_safe()
                        cam_tf = self._get_front_camera_pose()
                        with self._z_bias_lock:
                            n_bias = len(self._z_bias_samples)
                            bias_val = self._z_bias
                        bias_ok = (n_bias >= 3) or (
                            (time.monotonic() - t_lock_start) >= 5.0 and n_bias >= 1
                        )
                        if pose is not None and cam_tf is not None and bias_ok:
                            self.get_logger().info(
                                f"Calibrated map->odom Z bias: {bias_val:+.3f}m (samples={n_bias})"
                            )
                            return
                        time.sleep(0.2)

                    raise RuntimeError(
                        f"Timeout waiting for ArUco lock after odom takeoff "
                        f"(pose_ok={self._get_drone_pose_safe() is not None}, "
                        f"cam_tf_ok={self._get_front_camera_pose() is not None}, "
                        f"z_bias_samples={len(self._z_bias_samples)})"
                    )

            time.sleep(0.2)
        else:
            raise RuntimeError(
                f"Timeout waiting for map->base_link TF and front_camera "
                f"(pose_ok={pose is not None}, cam_tf_ok={cam_tf is not None}, "
                f"img_ok={self._latest_bgr is not None}, info_ok={self._front_k is not None}, "
                f"z_bias_samples={len(self._z_bias_samples)})"
            )

        for attempt in range(1, 5):
            if self._abort_event.is_set():
                raise MissionAbortedException("Mission aborted")
            pose = self._get_drone_pose_safe()
            start_x = 0.0 if pose is None else pose[0]
            start_y = 0.0 if pose is None else pose[1]
            start_yaw = 0.0 if pose is None else pose[3]
            task = None
            try:
                z_cmd = target_z + self._get_z_bias()
                task = self._offboard.navigate(
                    "map", x=start_x, y=start_y, z=z_cmd, yaw=start_yaw, speed=0.55
                )
                self._active_nav_task = task
                task.wait(timeout=20.0)
                self._active_nav_task = None
                self._takeoffs = 1
                self._sleep_check(0.8)
                post = self._get_drone_pose_safe()
                if post is not None and abs(post[2] - target_z) > 0.08:
                    self._navigate_and_settle(
                        start_x, start_y, target_z, start_yaw, speed=0.55, settle_s=0.35
                    )
                return
            except NavigationCanceledError as exc:
                self._active_nav_task = None
                raise MissionAbortedException("Takeoff canceled") from exc
            except NavigationError as exc:
                self._cancel_task_safe(task)
                self._active_nav_task = None
                self.get_logger().warning(f"Takeoff attempt {attempt}/4 failed: {exc}")
                self._sleep_check(1.6)
                if self._fcu.is_armed():
                    self._takeoffs = 1
                    self._navigate_and_settle(start_x, start_y, target_z, start_yaw, speed=0.55)
                    return
        raise RuntimeError("Takeoff failed after 4 attempts")

    def _safe_land(self) -> None:
        self._set_state("RUNNING", "LAND", "Landing at start point (0, 0)")
        self._offboard.land()
        self._landings = 1
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            if self._kill_event.is_set():
                return
            if not self._fcu.is_armed():
                break
            pose = self._get_drone_pose_safe()
            if pose is not None and pose[2] < 0.20:
                time.sleep(1.0)
                if not self._fcu.is_armed():
                    break
            time.sleep(0.25)

    def _scan_yaws_at_point(
        self,
        x: float,
        y: float,
        z: float,
        yaws: List[float],
    ) -> List[RayObservation]:
        collected: List[RayObservation] = []
        for yaw in yaws:
            self._navigate_and_settle(x, y, z, yaw, speed=CRUISE_SPEED_MPS, settle_s=0.35)
            yaw_obs: List[RayObservation] = []
            last_cam_pos: Optional[np.ndarray] = None
            last_rot: Optional[np.ndarray] = None
            for _ in range(2):
                bgr, cam_pos, rot, k_mat = self._capture_snapshot(wait_new_frame=True)
                obs = detect_horizon_towers(bgr, cam_pos, rot, k_mat)
                yaw_obs.extend(obs)
                last_cam_pos, last_rot = cam_pos, rot
                self._sleep_check(0.08)
            collected.extend(yaw_obs)
            if last_cam_pos is not None and last_rot is not None:
                pos_r = [round(float(v), 3) for v in last_cam_pos]
                r2_r = [round(float(v), 3) for v in last_rot[2, :]]
                self.get_logger().info(
                    f"Scan yaw={round(yaw, 3)} rad: cam_pos={pos_r}, rot[2,:]={r2_r}, rays={len(yaw_obs)}"
                )
        return collected

    def _cluster_observations(
        self, all_obs: List[RayObservation]
    ) -> Tuple[List[TowerCluster], List[ViewRay]]:
        raw_groups: List[List[RayObservation]] = []
        group_cams: List[Tuple[float, float]] = []
        group_bearings: List[float] = []
        for obs in all_obs:
            matched_idx = -1
            best_ang = math.radians(4.5)
            for idx, (gc, gb) in enumerate(zip(group_cams, group_bearings)):
                if math.hypot(obs.cam_xy[0] - gc[0], obs.cam_xy[1] - gc[1]) < 0.65:
                    ang_diff = abs(wrap_to_pi(obs.bearing - gb))
                    if ang_diff < best_ang:
                        best_ang = ang_diff
                        matched_idx = idx
            if matched_idx >= 0:
                grp = raw_groups[matched_idx]
                grp.append(obs)
                group_cams[matched_idx] = (
                    float(np.mean([o.cam_xy[0] for o in grp])),
                    float(np.mean([o.cam_xy[1] for o in grp])),
                )
                group_bearings[matched_idx] = math.atan2(
                    sum(math.sin(o.bearing) for o in grp),
                    sum(math.cos(o.bearing) for o in grp),
                )
            else:
                raw_groups.append([obs])
                group_cams.append(obs.cam_xy)
                group_bearings.append(obs.bearing)

        view_rays: List[ViewRay] = []
        for rid, grp in enumerate(raw_groups):
            cam_xy = (
                float(np.mean([o.cam_xy[0] for o in grp])),
                float(np.mean([o.cam_xy[1] for o in grp])),
            )
            bearing = math.atan2(
                sum(math.sin(o.bearing) for o in grp),
                sum(math.cos(o.bearing) for o in grp),
            )
            ests = [o.est_xy for o in grp if o.est_xy is not None]
            est_xy: Optional[Tuple[float, float]] = None
            if ests:
                est_xy = (
                    float(np.median([e[0] for e in ests])),
                    float(np.median([e[1] for e in ests])),
                )
            valid_bh = [
                o.bbox_h
                for o in grp
                if o.bbox_h is not None and o.bbox_h >= 6.0 and o.range_est is not None
            ]
            valid_ranges = [
                o.range_est
                for o in grp
                if o.bbox_h is not None and o.bbox_h >= 6.0 and o.range_est is not None
            ]
            view_rays.append(
                ViewRay(
                    rid=rid,
                    cam_xy=cam_xy,
                    bearing=bearing,
                    obs_list=grp,
                    est_xy=est_xy,
                    bbox_h=float(np.median(valid_bh)) if valid_bh else None,
                    range_est=float(np.median(valid_ranges)) if valid_ranges else None,
                )
            )
        ray_by_id: Dict[int, ViewRay] = {r.rid: r for r in view_rays}

        def _in_valid_zone(pt: Tuple[float, float]) -> bool:
            return (
                abs(pt[0]) <= 8.8
                and abs(pt[1]) <= 8.8
                and math.hypot(pt[0], pt[1]) > 1.2
            )

        tri_candidates: List[TowerCluster] = []
        seen_rid_sets: set[FrozenSet[int]] = set()
        for i in range(len(view_rays)):
            r1 = view_rays[i]
            for j in range(i + 1, len(view_rays)):
                r2 = view_rays[j]
                if math.hypot(r1.cam_xy[0] - r2.cam_xy[0], r1.cam_xy[1] - r2.cam_xy[1]) < 0.85:
                    continue
                diff = abs(wrap_to_pi(r1.bearing - r2.bearing))
                if min(diff, math.pi - diff) < math.radians(8.0):
                    continue

                pt = solve_ray_intersection(r1.obs_list + r2.obs_list, min_parallax_deg=8.0)
                if pt is None or not _in_valid_zone(pt):
                    continue
                # отсечение ложных пересечений по дальности
                if not (ray_range_consistent(r1, pt) and ray_range_consistent(r2, pt)):
                    continue

                supporting = [
                    r
                    for r in view_rays
                    if ray_distance_to_point(r, pt) < 0.45
                    and ray_angle_to_point(r, pt) <= math.radians(10.0)
                    and ray_range_consistent(r, pt)
                ]
                if len(supporting) < 2:
                    continue
                sup_rids = frozenset(r.rid for r in supporting)
                if sup_rids in seen_rid_sets:
                    continue

                sup_obs = [o for r in supporting for o in r.obs_list]
                pt_ref = solve_ray_intersection(sup_obs, min_parallax_deg=8.0)
                if pt_ref is None or not _in_valid_zone(pt_ref):
                    continue
                if not all(
                    ray_distance_to_point(r, pt_ref) <= 0.50
                    and ray_range_consistent(r, pt_ref)
                    for r in supporting
                ):
                    continue

                n_views = count_independent_views([r.cam_xy for r in supporting], 1.0)
                if n_views < 2:
                    continue

                seen_rid_sets.add(sup_rids)
                tri_candidates.append(
                    TowerCluster(
                        observations=sup_obs,
                        xy=pt_ref,
                        triangulated=True,
                        n_views=n_views,
                        view_ray_ids=sup_rids,
                    )
                )

        merged_tri: List[TowerCluster] = []
        tri_candidates.sort(
            key=lambda c: (c.n_views, len(c.view_ray_ids), len(c.observations)),
            reverse=True,
        )
        for cand in tri_candidates:
            joined = False
            for m in merged_tri:
                if math.hypot(cand.xy[0] - m.xy[0], cand.xy[1] - m.xy[1]) < 0.85:
                    new_rids = m.view_ray_ids | cand.view_ray_ids
                    new_obs = [o for rid in sorted(new_rids) for o in ray_by_id[rid].obs_list]
                    tri = solve_ray_intersection(new_obs, min_parallax_deg=8.0)
                    if (
                        tri is not None
                        and _in_valid_zone(tri)
                        and all(ray_range_consistent(ray_by_id[rid], tri) for rid in new_rids)
                    ):
                        m.xy = tri
                    m.view_ray_ids = new_rids
                    m.observations = new_obs
                    m.n_views = count_independent_views(
                        [ray_by_id[rid].cam_xy for rid in new_rids], 1.0
                    )
                    joined = True
                    break
            if not joined:
                merged_tri.append(cand)

        used_rids = {rid for m in merged_tri for rid in m.view_ray_ids}
        un_tri: List[TowerCluster] = []
        for r in sorted(view_rays, key=lambda vr: len(vr.obs_list), reverse=True):
            if r.rid in used_rids or r.est_xy is None or len(r.obs_list) < 2:
                continue
            if not _in_valid_zone(r.est_xy):
                continue
            joined = False
            for u in un_tri:
                if math.hypot(r.est_xy[0] - u.xy[0], r.est_xy[1] - u.xy[1]) < 1.05:
                    u.view_ray_ids = u.view_ray_ids | {r.rid}
                    u.observations = [
                        o for rid in sorted(u.view_ray_ids) for o in ray_by_id[rid].obs_list
                    ]
                    ests = [
                        ray_by_id[rid].est_xy
                        for rid in u.view_ray_ids
                        if ray_by_id[rid].est_xy is not None
                    ]
                    if ests:
                        u.xy = (
                            float(np.median([e[0] for e in ests])),
                            float(np.median([e[1] for e in ests])),
                        )
                    joined = True
                    break
            if not joined:
                un_tri.append(
                    TowerCluster(
                        observations=list(r.obs_list),
                        xy=r.est_xy,
                        triangulated=False,
                        n_views=1,
                        view_ray_ids=frozenset({r.rid}),
                    )
                )

        all_clusters = merged_tri + un_tri
        all_clusters.sort(
            key=lambda c: (c.triangulated, c.n_views, len(c.observations)),
            reverse=True,
        )
        return all_clusters, view_rays

    def _pick_safe_vantage(
        self,
        vx: float,
        vy: float,
        clusters: List[TowerCluster],
        visited: List[Tuple[float, float]],
    ) -> Optional[Tuple[float, float]]:
        def _ok(px: float, py: float) -> bool:
            if any(math.hypot(px - ux, py - uy) < 0.85 for ux, uy in visited):
                return False
            return all(
                math.hypot(px - c.xy[0], py - c.xy[1]) >= 1.35
                for c in clusters
                if c.triangulated or len(c.observations) >= 2
            )

        candidates = [
            clamp_to_map(vx, vy, 6.5),
            clamp_to_map(0.6 * vx, 0.6 * vy, 6.5),
            clamp_to_map(1.35 * vx, 1.35 * vy, 6.5),
            (2.2, 0.0),
            (0.0, 2.2),
            (-2.2, 0.0),
            (0.0, -2.2),
        ]
        for cx, cy in candidates:
            if _ok(cx, cy):
                return (cx, cy)
        return None

    def _discover_three_towers(self) -> List[Tuple[float, float]]:
        self._set_state("RUNNING", "DISCOVERY_SCAN", "Performing 360 deg horizon scan from (0, 0)")
        sweep_yaws = [wrap_to_pi(math.radians(a)) for a in (0, 60, 120, 180, -120, -60)]
        all_obs = self._scan_yaws_at_point(0.0, 0.0, SCAN_ALT_M, sweep_yaws)
        clusters, view_rays = self._cluster_observations(all_obs)
        self.get_logger().info(
            f"Initial scan found {len(all_obs)} raw rays -> {len(clusters)} cluster(s): "
            f"{[(round(c.xy[0], 2), round(c.xy[1], 2), c.n_views, len(c.observations)) for c in clusters]}"
        )

        # неколлинеарный порядок точек сканирования
        base_vantages = [(1.8, 1.8), (-1.8, 1.8), (-1.8, -1.8), (1.8, -1.8)]
        visited: List[Tuple[float, float]] = [(0.0, 0.0)]

        for v_idx, (raw_vx, raw_vy) in enumerate(base_vantages):
            safe_pt = self._pick_safe_vantage(raw_vx, raw_vy, clusters, visited)
            if safe_pt is None:
                continue
            vx, vy = safe_pt
            visited.append((vx, vy))
            self._set_state(
                "RUNNING",
                "DISCOVERY_TRIANGULATE",
                f"Moving to vantage {v_idx + 1} at ({vx:+.2f}, {vy:+.2f}) to resolve all 3 towers",
            )
            if clusters:
                mean_x = float(np.mean([c.xy[0] for c in clusters]))
                mean_y = float(np.mean([c.xy[1] for c in clusters]))
                center_yaw = math.atan2(mean_y - vy, mean_x - vx)
                scan_yaws = [
                    wrap_to_pi(center_yaw + math.radians(off))
                    for off in (-120, -60, 0, 60, 120, 180)
                ]
            else:
                scan_yaws = sweep_yaws

            new_obs = self._scan_yaws_at_point(vx, vy, SCAN_ALT_M, scan_yaws)
            all_obs.extend(new_obs)
            clusters, view_rays = self._cluster_observations(all_obs)
            self.get_logger().info(
                f"After vantage {v_idx + 1}: {len(clusters)} cluster(s): "
                f"{[(round(c.xy[0], 2), round(c.xy[1], 2), c.triangulated, c.n_views, len(c.observations)) for c in clusters]}"
            )
            if len(clusters) >= 3:
                _, valid_geom, min_views, all_cand_tri = self._select_best_triplet(
                    clusters, view_rays, strict_geom=True
                )
                if all_cand_tri and valid_geom and min_views >= 3:
                    break

        if len(clusters) < 3:
            raise RuntimeError(f"Could not discover 3 towers (found only {len(clusters)})")

        best_triplet, valid_geom, _, _ = self._select_best_triplet(
            clusters, view_rays, strict_geom=True
        )
        if not valid_geom:
            best_triplet, _, _, _ = self._select_best_triplet(
                clusters, view_rays, strict_geom=False
            )
        pose = self._get_drone_pose_safe()
        drone_xy = (0.0, 0.0) if pose is None else (pose[0], pose[1])
        ordered = order_three_towers(best_triplet, drone_xy)
        self.get_logger().info(
            f"Discovered & ordered 3 towers: {[(round(p[0], 3), round(p[1], 3)) for p in ordered]}"
        )
        return ordered

    def _select_best_triplet(
        self,
        clusters: List[TowerCluster],
        view_rays: List[ViewRay],
        strict_geom: bool = True,
    ) -> Tuple[List[Tuple[float, float]], bool, int, bool]:
        if len(clusters) < 3:
            return ([c.xy for c in clusters], False, 0, False)
        top = clusters[: min(16, len(clusters))]
        best_pts = [top[0].xy, top[1].xy, top[2].xy]
        best_score = -1e9
        found_valid = False
        best_min_views = 0
        best_all_tri = False
        for i in range(len(top)):
            for j in range(i + 1, len(top)):
                for k in range(j + 1, len(top)):
                    pts = [top[i].xy, top[j].xy, top[k].xy]
                    ordered = order_three_towers(pts, (0.0, 0.0))
                    d13 = math.hypot(ordered[2][0] - ordered[0][0], ordered[2][1] - ordered[0][1])
                    d12 = math.hypot(ordered[1][0] - ordered[0][0], ordered[1][1] - ordered[0][1])
                    d23 = math.hypot(ordered[2][0] - ordered[1][0], ordered[2][1] - ordered[1][1])
                    if strict_geom:
                        if not (4.5 <= d13 <= 11.0 and 2.3 <= d12 <= 6.8 and 2.3 <= d23 <= 6.8):
                            continue
                    else:
                        if not (4.0 <= d13 <= 11.2 and 1.6 <= d12 <= 6.8 and 1.6 <= d23 <= 6.8):
                            continue
                    dir1 = math.atan2(ordered[1][1] - ordered[0][1], ordered[1][0] - ordered[0][0])
                    dir2 = math.atan2(ordered[2][1] - ordered[1][1], ordered[2][0] - ordered[1][0])
                    bend = abs(wrap_to_pi(dir2 - dir1))
                    if bend > math.radians(50.0):
                        continue

                    # эксклюзивное назначение каждого луча ближайшей опоре
                    assigned: List[List[ViewRay]] = [[], [], []]
                    for r in view_rays:
                        best_m = -1
                        best_ang = math.radians(9.0)
                        for m in range(3):
                            if ray_distance_to_point(r, pts[m]) > 0.55:
                                continue
                            if not ray_range_consistent(r, pts[m]):
                                continue
                            ang = ray_angle_to_point(r, pts[m])
                            if ang < best_ang:
                                best_ang = ang
                                best_m = m
                        if best_m >= 0:
                            assigned[best_m].append(r)

                    excl_views = [
                        count_independent_views([r.cam_xy for r in assigned[m]], 1.0)
                        for m in range(3)
                    ]
                    refined_pts = list(pts)
                    is_tri = []
                    for m, idx_c in enumerate((i, j, k)):
                        tri_ok = bool(top[idx_c].triangulated and excl_views[m] >= 2)
                        if len(assigned[m]) >= 2 and excl_views[m] >= 2:
                            obs_m = [o for r in assigned[m] for o in r.obs_list]
                            tri_m = solve_ray_intersection(obs_m, min_parallax_deg=8.0)
                            if (
                                tri_m is not None
                                and abs(tri_m[0]) <= 8.8
                                and abs(tri_m[1]) <= 8.8
                                and math.hypot(tri_m[0], tri_m[1]) > 1.2
                                and all(ray_range_consistent(r, tri_m) for r in assigned[m])
                            ):
                                refined_pts[m] = tri_m
                                tri_ok = True
                        is_tri.append(tri_ok)

                    found_valid = True
                    min_views = min(excl_views)
                    n_triangulated = sum(1 for flag in is_tri if flag)
                    total_excl_rays = sum(len(assigned[m]) for m in range(3))
                    total_excl_obs = sum(len(r.obs_list) for m in range(3) for r in assigned[m])
                    score = (
                        120.0 * (1 if min_views >= 3 else 0)
                        + 70.0 * n_triangulated
                        + 45.0 * min_views
                        + 25.0 * sum(excl_views)
                        + 10.0 * total_excl_rays
                        + 1.0 * total_excl_obs
                        - 35.0 * bend
                    )
                    if score > best_score:
                        best_score = score
                        best_pts = refined_pts
                        best_min_views = min_views
                        best_all_tri = all(is_tri)
        return (best_pts, found_valid, best_min_views, best_all_tri)

    def _choose_corridor_side(
        self, towers: List[Tuple[float, float]]
    ) -> float:
        ux = towers[2][0] - towers[0][0]
        uy = towers[2][1] - towers[0][1]
        norm = max(math.hypot(ux, uy), 1e-6)
        ux, uy = ux / norm, uy / norm

        best_side = 1.0
        best_margin = -1e9
        for side in (1.0, -1.0):
            sx, sy = -side * uy, side * ux
            margins = []
            for tx, ty in towers:
                vx = tx + CORRIDOR_LAT_OFFSET_M * sx
                vy = ty + CORRIDOR_LAT_OFFSET_M * sy
                margins.append(MAP_SAFE_LIMIT_M - max(abs(vx), abs(vy)))
            min_margin = min(margins)
            if min_margin > best_margin:
                best_margin = min_margin
                best_side = side
        return best_side

    def _inspect_all_towers(self, approx_towers: List[Tuple[float, float]]) -> None:
        dir_12 = math.atan2(
            approx_towers[1][1] - approx_towers[0][1],
            approx_towers[1][0] - approx_towers[0][0],
        )
        dir_23 = math.atan2(
            approx_towers[2][1] - approx_towers[1][1],
            approx_towers[2][0] - approx_towers[1][0],
        )
        bisector = math.atan2(
            math.sin(dir_12) + math.sin(dir_23),
            math.cos(dir_12) + math.cos(dir_23),
        )
        local_dirs = [dir_12, bisector, dir_23]
        side = self._choose_corridor_side(approx_towers)

        u0x, u0y = math.cos(local_dirs[0]), math.sin(local_dirs[0])
        s0x, s0y = -side * u0y, side * u0x
        entry_x, entry_y = clamp_to_map(
            approx_towers[0][0] + CORRIDOR_LAT_OFFSET_M * s0x - CORRIDOR_LONG_OFFSET_M * u0x,
            approx_towers[0][1] + CORRIDOR_LAT_OFFSET_M * s0y - CORRIDOR_LONG_OFFSET_M * u0y,
        )
        self._set_state(
            "RUNNING",
            "ENTER_CORRIDOR",
            f"Climbing to {RETURN_ALT_M:.2f}m and entering safe inspection corridor at ({entry_x:+.2f}, {entry_y:+.2f})",
        )
        cur = self._get_drone_pose_safe()
        if cur is not None:
            self._navigate_and_settle(cur[0], cur[1], RETURN_ALT_M, cur[3], speed=0.75, settle_s=0.25)
        yaw_entry = math.atan2(approx_towers[0][1] - entry_y, approx_towers[0][0] - entry_x)
        self._navigate_and_settle(entry_x, entry_y, RETURN_ALT_M, yaw_entry, speed=CRUISE_SPEED_MPS, settle_s=0.25)

        tower_results: List[Dict[str, Any]] = []

        for idx in range(3):
            tid = f"tower_{idx + 1}"
            tx_approx, ty_approx = approx_towers[idx]
            ldir = local_dirs[idx]
            ux, uy = math.cos(ldir), math.sin(ldir)
            sx, sy = -side * uy, side * ux

            adj_min = 9.0
            if idx > 0:
                adj_min = min(adj_min, math.hypot(tx_approx - approx_towers[idx - 1][0], ty_approx - approx_towers[idx - 1][1]))
            if idx < 2:
                adj_min = min(adj_min, math.hypot(tx_approx - approx_towers[idx + 1][0], ty_approx - approx_towers[idx + 1][1]))
            long_off = min(CORRIDOR_LONG_OFFSET_M, max(0.85, 0.55 * adj_min))

            va = clamp_to_map(
                tx_approx + CORRIDOR_LAT_OFFSET_M * sx - long_off * ux,
                ty_approx + CORRIDOR_LAT_OFFSET_M * sy - long_off * uy,
            )
            vb = clamp_to_map(
                tx_approx + CORRIDOR_LAT_OFFSET_M * sx + long_off * ux,
                ty_approx + CORRIDOR_LAT_OFFSET_M * sy + long_off * uy,
            )

            self._set_state(
                "RUNNING",
                f"INSPECT_{tid.upper()}",
                f"Inspecting {tid} from two oblique views ({va[0]:+.2f},{va[1]:+.2f}) & ({vb[0]:+.2f},{vb[1]:+.2f})",
            )

            snapshots: List[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
            axis_rays: List[RayObservation] = []

            for vx, vy in (va, vb):
                yaw_to_tower = math.atan2(ty_approx - vy, tx_approx - vx)
                self._navigate_and_settle(
                    vx, vy, INSPECT_ALT_M, yaw_to_tower, speed=INSPECT_SPEED_MPS, settle_s=0.55
                )
                for _ in range(5):
                    bgr, cam_pos, rot, k_mat = self._capture_snapshot(wait_new_frame=True)
                    snapshots.append((bgr, cam_pos, rot, k_mat))
                    ray_obs = extract_closeup_tower_axis_ray(bgr, cam_pos, rot, k_mat, (tx_approx, ty_approx))
                    if ray_obs is not None:
                        axis_rays.append(ray_obs)
                    self._sleep_check(0.06)

            refined_xy = solve_ray_intersection(axis_rays)
            if refined_xy is None or math.hypot(refined_xy[0] - tx_approx, refined_xy[1] - ty_approx) > 0.85:
                self.get_logger().warning(
                    f"{tid}: closeup triangulation fallback to discovery estimate "
                    f"(rays={len(axis_rays)}, tri={refined_xy})"
                )
                refined_xy = (tx_approx, ty_approx)
            else:
                self.get_logger().info(
                    f"{tid}: refined base center=({refined_xy[0]:+.4f}, {refined_xy[1]:+.4f}) "
                    f"from {len(axis_rays)} closeup rays (shift={math.hypot(refined_xy[0]-tx_approx, refined_xy[1]-ty_approx):.3f}m)"
                )

            cand_front_plus = wrap_to_pi(ldir)
            cand_front_minus = wrap_to_pi(ldir + math.pi)
            scores_plus: List[int] = []
            scores_minus: List[int] = []
            for bgr, cam_pos, rot, k_mat in snapshots:
                sp = score_blue_plate(bgr, cam_pos, rot, k_mat, refined_xy, cand_front_plus)
                sm = score_blue_plate(bgr, cam_pos, rot, k_mat, refined_xy, cand_front_minus)
                if sp > 0:
                    scores_plus.append(sp)
                if sm > 0:
                    scores_minus.append(sm)

            med_plus = float(np.median(scores_plus)) if scores_plus else 0.0
            med_minus = float(np.median(scores_minus)) if scores_minus else 0.0
            self.get_logger().info(
                f"{tid}: blue plate scores -> +dir={med_plus:.1f} px, -dir={med_minus:.1f} px"
            )

            if med_plus >= med_minus:
                front_yaw = cand_front_plus
                face_sign = -1
                plate_conf = med_plus - med_minus
            else:
                front_yaw = cand_front_minus
                face_sign = +1
                plate_conf = med_minus - med_plus

            tower_yaw = wrap_to_pi(front_yaw + math.pi)

            ins_colors: Dict[int, str] = {}
            for pos_num in (1, 2, 3, 4):
                votes: List[Tuple[int, int, int]] = []
                for bgr, cam_pos, rot, k_mat in snapshots:
                    v = measure_insulator_color_votes(
                        bgr, cam_pos, rot, k_mat, refined_xy, tower_yaw, pos_num
                    )
                    if v is not None:
                        votes.append(v)
                ins_colors[pos_num] = decide_insulator_color(votes)

            tower_results.append(
                {
                    "tower_id": tid,
                    "xy": refined_xy,
                    "ldir": ldir,
                    "front_yaw": front_yaw,
                    "face_sign": face_sign,
                    "plate_conf": plate_conf,
                    "snapshots": snapshots,
                    "colors": ins_colors,
                }
            )
            self._update_tower_and_publish(tid, refined_xy[0], refined_xy[1], front_yaw, ins_colors)

        strong = [r["face_sign"] for r in tower_results if r["plate_conf"] >= 25.0]
        if strong:
            majority_sign = 1 if sum(strong) >= 0 else -1
            for r in tower_results:
                if r["plate_conf"] < 25.0 and r["face_sign"] != majority_sign:
                    self.get_logger().warning(
                        f"{r['tower_id']}: low plate confidence ({r['plate_conf']:.1f}); "
                        f"aligning face_sign to majority ({majority_sign}) and re-classifying"
                    )
                    front_yaw = wrap_to_pi(r["ldir"] + (math.pi if majority_sign == 1 else 0.0))
                    tower_yaw = wrap_to_pi(front_yaw + math.pi)
                    re_colors: Dict[int, str] = {}
                    for pos_num in (1, 2, 3, 4):
                        votes = []
                        for bgr, cam_pos, rot, k_mat in r["snapshots"]:
                            v = measure_insulator_color_votes(
                                bgr, cam_pos, rot, k_mat, r["xy"], tower_yaw, pos_num
                            )
                            if v is not None:
                                votes.append(v)
                        re_colors[pos_num] = decide_insulator_color(votes)
                    self._update_tower_and_publish(
                        r["tower_id"], r["xy"][0], r["xy"][1], front_yaw, re_colors
                    )

    def _run_mission_wrapper(self) -> None:
        try:
            self._execute_mission()
            with self._state_lock:
                self._mission_state = "COMPLETED"
                self._mission_phase = "DONE"
                self._mission_msg = (
                    f"Inspection complete: {len(self._towers_reg)} towers, "
                    f"{len(self._insulators_reg)} insulators"
                )
            if self._towers_reg:
                last_tid = sorted(self._towers_reg.keys())[-1]
                trec = self._towers_reg[last_tid]
                ins_c = {
                    p: self._insulators_reg[(last_tid, p)]["color"]
                    for p in (1, 2, 3, 4)
                    if (last_tid, p) in self._insulators_reg
                }
                self._update_tower_and_publish(
                    last_tid,
                    trec["x"],
                    trec["y"],
                    math.radians(trec["front_yaw_deg"]),
                    ins_c,
                )
            self._publish_status()
        except MissionAbortedException:
            if self._kill_event.is_set():
                self._set_state("KILLED", "KILL_SWITCH", "Mission killed by operator")
            else:
                self._set_state("STOPPED", "STOPPED", "Mission stopped and landed by operator")
        except Exception as exc:
            self.get_logger().error(f"Mission error: {exc}\n{traceback.format_exc()}")
            self._set_state("ERROR", "FAILSAFE_LAND", f"Error: {exc}")
            if not self._kill_event.is_set() and self._fcu.is_armed():
                try:
                    self._offboard.land()
                    self._landings += 1
                except Exception:
                    pass

    def _execute_mission(self) -> None:
        self._safe_takeoff(SCAN_ALT_M)
        ordered_towers = self._discover_three_towers()
        self._inspect_all_towers(ordered_towers)

        self._set_state("RUNNING", "RETURN_HOME", f"Climbing to {RETURN_ALT_M:.2f}m and returning to (0, 0)")
        cur = self._get_drone_pose_safe()
        if cur is not None:
            self._navigate_and_settle(cur[0], cur[1], RETURN_ALT_M, cur[3], speed=0.75, settle_s=0.25)
        yaw_home = 0.0 if cur is None else math.atan2(-cur[1], -cur[0])
        self._navigate_and_settle(0.0, 0.0, RETURN_ALT_M, yaw_home, speed=CRUISE_SPEED_MPS, settle_s=0.30)
        self._navigate_and_settle(0.0, 0.0, 0.95, yaw_home, speed=0.60, pos_tol=0.18, settle_s=0.40)
        self._safe_land()


def main() -> int:
    parser = argparse.ArgumentParser(description="Autonomous ROS 2 LEP inspection node (Klever 5).")
    parser.add_argument(
        "--auto-start",
        action="store_true",
        help="Immediately start the autonomous inspection mission on launch (no /mission/start needed).",
    )
    parser.add_argument(
        "--exit-on-complete",
        action="store_true",
        help="Exit process automatically once the mission reaches COMPLETED/STOPPED/KILLED/ERROR.",
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = LepInspectorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        if args.auto_start:
            time.sleep(1.0)
            ok, msg = node.start_mission()
            node.get_logger().info(f"Auto-start: ok={ok}, msg={msg}")

        while rclpy.ok():
            if args.exit_on_complete:
                with node._state_lock:
                    st = node._mission_state
                if st in ("COMPLETED", "STOPPED", "KILLED", "ERROR"):
                    time.sleep(2.0)
                    break
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node._abort_event.set()
        node._cancel_active_nav()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
