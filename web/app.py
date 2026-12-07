#!/usr/bin/env python3

from __future__ import annotations

import argparse
import asyncio
import collections
from contextlib import asynccontextmanager
from datetime import datetime
import inspect
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
import uvicorn
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
WEB_DIR = Path(__file__).resolve().parent
STATIC_DIR = WEB_DIR / "static"
MAP_YAML_PATH = REPO_ROOT / "config" / "nto_stage1_map.yaml"
WIRES_JSON_PATH = REPO_ROOT / "config" / "world_wires.json"
INSPECTOR_NODE_PATH = REPO_ROOT / "src" / "lep_inspector_node.py"
SPAWN_LOG_PATH = Path("/tmp/lep_inspector_web.log")

MAX_TRAIL_POINTS = 600
STATUS_ONLINE_TIMEOUT_S = 3.0
WS_PUSH_INTERVAL_S = 0.25

COLOR_MAP_RU: Dict[str, Tuple[str, str]] = {
    "black": ("Чёрный", "Исправен"),
    "brown": ("Коричневый", "Износ"),
    "red": ("Красный", "Дефект"),
}


def _now_iso_local() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _tower_sort_key(tower_id: str) -> Tuple[int, int, str]:
    m = re.search(r"(\d+)$", tower_id)
    if m:
        return (0, int(m.group(1)), tower_id)
    return (1, 0, tower_id)


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class WorldConfigLoader:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._cached_mtimes: Optional[Tuple[float, float]] = None
        self._cached_payload: Dict[str, Any] = {
            "frame_id": "map",
            "bounds": [-9.18, 9.18],
            "default_size": 0.36,
            "markers": [],
            "spans": [],
            "world_mtime": 0.0,
        }

    @staticmethod
    def _file_mtime(path: Path) -> float:
        try:
            return path.stat().st_mtime
        except OSError:
            return 0.0

    def get_world_mtime(self) -> float:
        m_map = self._file_mtime(MAP_YAML_PATH)
        m_wires = self._file_mtime(WIRES_JSON_PATH)
        return round(max(m_map, m_wires), 6)

    def get_world(self) -> Dict[str, Any]:
        with self._lock:
            m_map = self._file_mtime(MAP_YAML_PATH)
            m_wires = self._file_mtime(WIRES_JSON_PATH)
            key = (m_map, m_wires)
            if self._cached_mtimes == key:
                return self._cached_payload

            try:
                markers: List[Dict[str, Any]] = []
                default_size = 0.36
                frame_id = "map"

                if MAP_YAML_PATH.is_file():
                    map_raw = yaml.safe_load(MAP_YAML_PATH.read_text(encoding="utf-8")) or {}
                    default_size = float(map_raw.get("default_size", 0.36))
                    frame_id = str(map_raw.get("frame_id", "map"))
                    for item in map_raw.get("markers", []):
                        pose = item.get("pose", {})
                        size = float(item.get("size", default_size))
                        markers.append(
                            {
                                "id": int(item["id"]),
                                "x": float(pose["x"]),
                                "y": float(pose["y"]),
                                "size": size,
                            }
                        )

                if markers:
                    min_b = min(
                        min(m["x"] - 0.5 * m["size"] for m in markers),
                        min(m["y"] - 0.5 * m["size"] for m in markers),
                    )
                    max_b = max(
                        max(m["x"] + 0.5 * m["size"] for m in markers),
                        max(m["y"] + 0.5 * m["size"] for m in markers),
                    )
                    bounds = [round(min_b, 4), round(max_b, 4)]
                else:
                    bounds = [-9.18, 9.18]

                spans: List[Dict[str, Any]] = []
                if WIRES_JSON_PATH.is_file():
                    wires_raw = json.loads(WIRES_JSON_PATH.read_text(encoding="utf-8"))
                    if isinstance(wires_raw, dict):
                        frame_id = str(wires_raw.get("frame_id", frame_id))
                        if "aruco_map_bounds_m" in wires_raw:
                            bounds = [float(v) for v in wires_raw["aruco_map_bounds_m"]]
                        spans = list(wires_raw.get("spans", []))

                payload = {
                    "frame_id": frame_id,
                    "bounds": bounds,
                    "default_size": default_size,
                    "markers": markers,
                    "spans": spans,
                    "world_mtime": round(max(m_map, m_wires), 6),
                }
                self._cached_payload = payload
                self._cached_mtimes = key
            except (OSError, ValueError, KeyError, yaml.YAMLError, json.JSONDecodeError):
                pass

            return self._cached_payload


class MissionBridge:
    def __init__(self, ros_enabled: bool = True) -> None:
        self._lock = threading.Lock()
        self._ros_enabled = ros_enabled
        self._world_loader = WorldConfigLoader()

        self._status_data: Optional[Dict[str, Any]] = None
        self._last_status_mono: float = 0.0
        self._last_raw_state: Optional[str] = None
        self._starting: bool = False
        self._spawn_mono: float = 0.0
        self._local_state: str = "IDLE"
        self._local_phase: str = "IDLE"
        self._local_message: str = (
            "ROS 2 отключён (--no-ros)" if not ros_enabled else "Готов к запуску инспекции"
        )
        self._local_override_mono: float = 0.0
        self._mission_start_mono: Optional[float] = None
        self._mission_end_mono: Optional[float] = None

        self._status_pose: Optional[Tuple[float, float, float, float]] = None
        self._status_pose_mono: float = 0.0
        self._latest_tf: Optional[Tuple[float, float, float, float, int, float]] = None
        self._z_bias_est: float = 0.0
        self._has_z_bias: bool = False
        self._tf_pose_at_status: Optional[Tuple[float, float, float, float]] = None
        self._tf_stamp_at_status: int = -1
        self._trail: collections.deque = collections.deque(maxlen=MAX_TRAIL_POINTS)

        self._towers: List[Dict[str, Any]] = []
        self._insulators: List[Dict[str, Any]] = []
        self._counts: Dict[str, int] = {"ok": 0, "wear": 0, "defect": 0, "total": 0}
        self._insulators_raw: Optional[str] = None
        self._updated_at: Optional[str] = None
        self._last_insulators_mono: float = 0.0

        self._spawned_proc: Optional[subprocess.Popen] = None
        self._spawned_log_fh: Optional[Any] = None

        self._ros_node: Optional[Any] = None
        self._executor: Optional[Any] = None
        self._spin_thread: Optional[threading.Thread] = None
        self._notify_cb: Optional[Callable[[], None]] = None

    def set_notify_callback(self, cb: Optional[Callable[[], None]]) -> None:
        with self._lock:
            self._notify_cb = cb

    def _notify(self) -> None:
        cb = self._notify_cb
        if cb is not None:
            try:
                cb()
            except Exception:
                pass

    def start_ros(self) -> None:
        if not self._ros_enabled:
            return

        import rclpy
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from mavros_msgs.srv import CommandLong
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tf2_ros.buffer import Buffer
        from tf2_ros.transform_listener import TransformListener

        bridge = self

        class _LepWebRosNode(Node):
            def __init__(self) -> None:
                super().__init__("lep_web_ui")
                self._cb_group = ReentrantCallbackGroup()
                self._tf_buffer = Buffer()
                self._tf_listener = TransformListener(self._tf_buffer, self)

                latched_qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self.create_subscription(
                    String,
                    "/insulators",
                    self._on_insulators,
                    latched_qos,
                    callback_group=self._cb_group,
                )
                self.create_subscription(
                    String,
                    "/mission/status",
                    self._on_status,
                    latched_qos,
                    callback_group=self._cb_group,
                )

                self.srv_start = self.create_client(
                    Trigger, "/mission/start", callback_group=self._cb_group
                )
                self.srv_stop = self.create_client(
                    Trigger, "/mission/stop", callback_group=self._cb_group
                )
                self.srv_kill = self.create_client(
                    Trigger, "/mission/kill", callback_group=self._cb_group
                )
                self.srv_cmd_long = self.create_client(
                    CommandLong, "/mavros/cmd/command", callback_group=self._cb_group
                )
                self._poll_timer = self.create_timer(
                    0.15, self._on_poll_timer, callback_group=self._cb_group
                )

            def _on_insulators(self, msg: String) -> None:
                bridge.handle_insulators_message(msg.data)

            def _on_status(self, msg: String) -> None:
                bridge.handle_status_message(msg.data)

            def _on_poll_timer(self) -> None:
                tf_sample = self.lookup_base_link_pose()
                bridge.tick(tf_sample)

            def lookup_base_link_pose(
                self,
            ) -> Optional[Tuple[float, float, float, float, int]]:
                try:
                    tf = self._tf_buffer.lookup_transform("map", "base_link", Time())
                    t = tf.transform.translation
                    q = tf.transform.rotation
                    yaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
                    stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(
                        tf.header.stamp.nanosec
                    )
                    return (float(t.x), float(t.y), float(t.z), yaw, stamp_ns)
                except Exception:
                    return None

            def is_mission_service_ready(self) -> bool:
                try:
                    return bool(
                        self.srv_start.service_is_ready()
                        or self.srv_stop.service_is_ready()
                    )
                except Exception:
                    return False

            def call_trigger(
                self,
                client: Any,
                wait_timeout: float = 1.0,
                call_timeout: float = 5.0,
            ) -> Tuple[bool, bool, str]:
                if not client.wait_for_service(timeout_sec=wait_timeout):
                    return False, False, "Сервис недоступен"
                req = Trigger.Request()
                fut = client.call_async(req)
                ev = threading.Event()
                fut.add_done_callback(lambda _f: ev.set())
                if not ev.wait(timeout=call_timeout):
                    return True, False, "Превышено время ожидания ответа сервиса"
                try:
                    res = fut.result()
                except Exception as exc:
                    return True, False, f"Ошибка вызова сервиса: {exc}"
                if res is None:
                    return True, False, "Пустой ответ сервиса"
                return True, bool(res.success), str(res.message)

            def call_force_disarm(
                self, wait_timeout: float = 1.0, call_timeout: float = 2.0
            ) -> Tuple[bool, bool, str]:
                if not self.srv_cmd_long.wait_for_service(timeout_sec=wait_timeout):
                    return False, False, "Сервис /mavros/cmd/command недоступен"
                req = CommandLong.Request()
                req.broadcast = False
                req.command = 400
                req.confirmation = 0
                req.param1 = 0.0
                req.param2 = 21196.0
                fut = self.srv_cmd_long.call_async(req)
                ev = threading.Event()
                fut.add_done_callback(lambda _f: ev.set())
                if not ev.wait(timeout=call_timeout):
                    return True, False, "Таймаут /mavros/cmd/command"
                try:
                    res = fut.result()
                except Exception as exc:
                    return True, False, f"Ошибка /mavros/cmd/command: {exc}"
                if res is None:
                    return True, False, "Пустой ответ /mavros/cmd/command"
                return True, bool(res.success), f"CommandLong result={res.result}"

        if not rclpy.ok():
            rclpy.init()
        node = _LepWebRosNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        with self._lock:
            self._ros_node = node
            self._executor = executor
            self._spin_thread = spin_thread

    def shutdown(self) -> None:
        self._terminate_spawned_proc()

        with self._lock:
            node = self._ros_node
            executor = self._executor
            spin_thread = self._spin_thread
            self._ros_node = None
            self._executor = None
            self._spin_thread = None

        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if self._ros_enabled:
            try:
                import rclpy

                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass
        if spin_thread is not None and spin_thread.is_alive():
            spin_thread.join(timeout=1.5)

    def _close_spawn_log_locked(self) -> None:
        if self._spawned_log_fh is not None:
            try:
                self._spawned_log_fh.close()
            except Exception:
                pass
            self._spawned_log_fh = None

    def _terminate_spawned_proc(self) -> bool:
        with self._lock:
            proc = self._spawned_proc
        if proc is None:
            return False

        killed_or_stopped = False
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.5)
                killed_or_stopped = True
            except subprocess.TimeoutExpired:
                try:
                    proc.kill()
                    proc.wait(timeout=1.5)
                    killed_or_stopped = True
                except Exception:
                    pass
            except Exception:
                pass

        with self._lock:
            if self._spawned_proc is proc:
                self._spawned_proc = None
            self._close_spawn_log_locked()
        return killed_or_stopped

    def _clear_insulators_locked(self) -> None:
        self._towers = []
        self._insulators = []
        self._counts = {"ok": 0, "wear": 0, "defect": 0, "total": 0}
        self._insulators_raw = None
        self._updated_at = None

    def _append_trail_locked(self, x: float, y: float, z: float) -> None:
        pt = {"x": round(x, 4), "y": round(y, 4), "z": round(z, 4)}
        if not self._trail:
            self._trail.append(pt)
            return
        last = self._trail[-1]
        dist = math.sqrt(
            (pt["x"] - last["x"]) ** 2
            + (pt["y"] - last["y"]) ** 2
            + (pt["z"] - last["z"]) ** 2
        )
        if dist >= 0.025:
            self._trail.append(pt)

    def _refresh_spawned_proc_locked(self, now: float) -> None:
        if self._spawned_proc is None:
            return
        rc = self._spawned_proc.poll()
        if rc is None:
            return
        self._spawned_proc = None
        self._close_spawn_log_locked()
        if self._starting:
            self._starting = False
            self._local_state = "ERROR"
            self._local_phase = "SPAWN_FAILED"
            self._local_message = (
                f"Процесс lep_inspector_node.py завершился до старта (rc={rc}, лог: {SPAWN_LOG_PATH})"
            )
            self._local_override_mono = now
            self._mission_end_mono = now

    def _effective_status_locked(
        self, now: float
    ) -> Tuple[str, bool, bool, str, str]:
        if self._starting:
            return ("STARTING", True, True, self._local_phase, self._local_message)
        if (
            self._local_override_mono > 0.0
            and self._local_override_mono >= self._last_status_mono
        ):
            return (
                self._local_state,
                False,
                False,
                self._local_phase,
                self._local_message,
            )
        if self._status_data is not None:
            st = str(self._status_data.get("state", "IDLE")).upper()
            active = bool(
                self._status_data.get("active", st in ("RUNNING", "STOPPING"))
            )
            phase = str(self._status_data.get("phase", st))
            msg = str(self._status_data.get("message", ""))
            return (st, active, False, phase, msg)
        return (
            self._local_state,
            False,
            False,
            self._local_phase,
            self._local_message,
        )

    def _compute_pose_locked(
        self, now: float, state_str: str, starting: bool
    ) -> Optional[Tuple[float, float, float, float]]:
        cur_pose: Optional[Tuple[float, float, float, float]] = None

        # интерполяция по живому TF
        if self._status_pose is not None and (now - self._status_pose_mono) <= 0.75:
            tf = self._latest_tf
            if tf is not None and (now - tf[5]) <= 0.5:
                tf_advanced = tf[4] != self._tf_stamp_at_status and (
                    self._tf_pose_at_status is None
                    or math.hypot(
                        tf[0] - self._tf_pose_at_status[0],
                        tf[1] - self._tf_pose_at_status[1],
                    )
                    > 1e-4
                )
                if tf_advanced:
                    pz = (
                        tf[2] - self._z_bias_est
                        if self._has_z_bias
                        else self._status_pose[2]
                    )
                    cur_pose = (tf[0], tf[1], pz, tf[3])
                else:
                    cur_pose = self._status_pose
            else:
                cur_pose = self._status_pose
        elif self._latest_tf is not None and (now - self._latest_tf[5]) <= 1.5:
            tf = self._latest_tf
            pz = tf[2] - self._z_bias_est if self._has_z_bias else tf[2]
            cur_pose = (tf[0], tf[1], pz, tf[3])
        elif self._status_pose is not None:
            cur_pose = self._status_pose

        if (
            cur_pose is not None
            and not starting
            and state_str in ("RUNNING", "STOPPING")
        ):
            self._append_trail_locked(cur_pose[0], cur_pose[1], cur_pose[2])

        return cur_pose

    def tick(self, tf_sample: Optional[Tuple[float, float, float, float, int]]) -> None:
        now = time.monotonic()
        with self._lock:
            self._refresh_spawned_proc_locked(now)
            if tf_sample is not None:
                self._latest_tf = (
                    tf_sample[0],
                    tf_sample[1],
                    tf_sample[2],
                    tf_sample[3],
                    tf_sample[4],
                    now,
                )
            st, _, starting, _, _ = self._effective_status_locked(now)
            self._compute_pose_locked(now, st, starting)

    def handle_status_message(self, raw: str) -> None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return

        now = time.monotonic()
        with self._lock:
            raw_state = str(data.get("state", "IDLE")).upper()
            prev_state = self._last_raw_state
            self._status_data = data
            self._last_status_mono = now
            self._last_raw_state = raw_state

            if self._starting:
                if raw_state == "RUNNING":
                    self._starting = False
                    self._mission_start_mono = now
                    self._mission_end_mono = None
                elif raw_state in ("STOPPING", "KILLED", "ERROR") and (
                    now - self._spawn_mono
                ) > 0.5:
                    self._starting = False
                    if raw_state in ("KILLED", "ERROR"):
                        self._mission_end_mono = now
            else:
                if raw_state == "RUNNING" and prev_state != "RUNNING":
                    if prev_state in (
                        None,
                        "IDLE",
                        "COMPLETED",
                        "STOPPED",
                        "KILLED",
                        "ERROR",
                    ):
                        if (
                            self._mission_start_mono is None
                            or (now - self._mission_start_mono) > 1.0
                        ):
                            self._trail.clear()
                            if (
                                int(data.get("towers_found", 0)) == 0
                                and int(data.get("insulators_found", 0)) == 0
                                and (now - self._last_insulators_mono) > 1.0
                            ):
                                self._clear_insulators_locked()
                        self._mission_start_mono = now
                        self._mission_end_mono = None
                elif raw_state in ("COMPLETED", "STOPPED", "KILLED", "ERROR"):
                    if (
                        self._mission_start_mono is not None
                        and self._mission_end_mono is None
                    ):
                        self._mission_end_mono = now
                elif raw_state == "IDLE":
                    self._mission_start_mono = None
                    self._mission_end_mono = None

            dx = data.get("drone_x")
            dy = data.get("drone_y")
            dz = data.get("drone_z")
            dyaw = data.get("drone_yaw")
            if dx is not None and dy is not None and dz is not None:
                px, py, pz = float(dx), float(dy), float(dz)
                pyaw = 0.0 if dyaw is None else float(dyaw)
                self._status_pose = (px, py, pz, pyaw)
                self._status_pose_mono = now
                if self._latest_tf is not None and (now - self._latest_tf[5]) <= 1.0:
                    self._z_bias_est = self._latest_tf[2] - pz
                    self._has_z_bias = True
                    self._tf_pose_at_status = self._latest_tf[:4]
                    self._tf_stamp_at_status = self._latest_tf[4]
                if not self._starting and raw_state in ("RUNNING", "STOPPING"):
                    self._append_trail_locked(px, py, pz)

        self._notify()

    def handle_insulators_message(self, raw: str) -> None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return

        raw_ins = data.get("insulators", [])
        raw_towers = data.get("towers", [])

        norm_map: Dict[Tuple[str, int], Dict[str, Any]] = {}
        for rec in raw_ins:
            try:
                tid = str(rec.get("tower_id", ""))
                pnum = int(rec["insulator_number"])
                rx = round(float(rec["x"]), 4)
                ry = round(float(rec["y"]), 4)
            except (KeyError, TypeError, ValueError):
                continue
            color = str(rec.get("color", "black")).lower()
            def_ru, def_state = COLOR_MAP_RU.get(color, ("Чёрный", "Исправен"))
            color_ru = str(rec.get("color_ru") or def_ru)
            state_ru = str(rec.get("state") or def_state)
            norm_map[(tid, pnum)] = {
                "tower_id": tid,
                "x": rx,
                "y": ry,
                "insulator_number": pnum,
                "color": color,
                "color_ru": color_ru,
                "state": state_ru,
            }

        sorted_ins = [
            norm_map[k]
            for k in sorted(norm_map.keys(), key=lambda p: (_tower_sort_key(p[0]), p[1]))
        ]

        towers_by_id: Dict[str, Dict[str, Any]] = {}
        for t in raw_towers:
            try:
                tid = str(t.get("tower_id", ""))
                tx = round(float(t["x"]), 4)
                ty = round(float(t["y"]), 4)
            except (KeyError, TypeError, ValueError):
                continue
            fy = t.get("front_yaw_deg")
            towers_by_id[tid] = {
                "tower_id": tid,
                "x": tx,
                "y": ty,
                "front_yaw_deg": None if fy is None else round(float(fy), 2),
                "insulators": [],
            }

        for rec in sorted_ins:
            tid = rec["tower_id"]
            if tid not in towers_by_id:
                towers_by_id[tid] = {
                    "tower_id": tid,
                    "x": rec["x"],
                    "y": rec["y"],
                    "front_yaw_deg": None,
                    "insulators": [],
                }
            towers_by_id[tid]["insulators"].append(rec)

        towers_list = [
            towers_by_id[k]
            for k in sorted(towers_by_id.keys(), key=_tower_sort_key)
        ]

        ok_cnt = sum(
            1
            for r in sorted_ins
            if r["color"] == "black" or r["state"] == "Исправен"
        )
        wear_cnt = sum(
            1
            for r in sorted_ins
            if r["color"] == "brown" or r["state"] == "Износ"
        )
        defect_cnt = sum(
            1
            for r in sorted_ins
            if r["color"] == "red" or r["state"] == "Дефект"
        )

        now = time.monotonic()
        with self._lock:
            self._towers = towers_list
            self._insulators = sorted_ins
            self._counts = {
                "ok": ok_cnt,
                "wear": wear_cnt,
                "defect": defect_cnt,
                "total": len(sorted_ins),
            }
            self._insulators_raw = raw
            self._updated_at = _now_iso_local()
            self._last_insulators_mono = now

        self._notify()

    def get_world(self) -> Dict[str, Any]:
        return self._world_loader.get_world()

    def get_state(self) -> Dict[str, Any]:
        now = time.monotonic()
        world_mtime = self._world_loader.get_world_mtime()

        with self._lock:
            self._refresh_spawned_proc_locked(now)
            state_str, active, starting, phase, message = self._effective_status_locked(
                now
            )
            pose = self._compute_pose_locked(now, state_str, starting)

            if self._mission_start_mono is None:
                elapsed_s = 0.0
            elif self._mission_end_mono is not None:
                elapsed_s = round(
                    max(0.0, self._mission_end_mono - self._mission_start_mono), 1
                )
            else:
                elapsed_s = round(max(0.0, now - self._mission_start_mono), 1)

            status_fresh = (
                self._last_status_mono > 0.0
                and (now - self._last_status_mono) <= STATUS_ONLINE_TIMEOUT_S
            )
            svc_ready = (
                self._ros_node.is_mission_service_ready()
                if self._ros_node is not None
                else False
            )
            node_online = bool(self._ros_enabled and (status_fresh or svc_ready))

            sd = self._status_data or {}
            return {
                "state": state_str,
                "active": active,
                "starting": starting,
                "phase": phase,
                "message": message,
                "elapsed_s": elapsed_s,
                "drone_pose": (
                    None
                    if pose is None
                    else {
                        "x": round(pose[0], 4),
                        "y": round(pose[1], 4),
                        "z": round(pose[2], 4),
                        "yaw": round(pose[3], 4),
                    }
                ),
                "trail": list(self._trail),
                "node_online": node_online,
                "ros_enabled": self._ros_enabled,
                "is_armed": sd.get("is_armed"),
                "flight_mode": sd.get("flight_mode"),
                "takeoffs": int(sd.get("takeoffs", 0)),
                "landings": int(sd.get("landings", 0)),
                "towers_found": len(self._towers),
                "insulators_found": len(self._insulators),
                "towers": list(self._towers),
                "insulators": list(self._insulators),
                "counts": dict(self._counts),
                "insulators_raw": self._insulators_raw,
                "updated_at": self._updated_at,
                "world_mtime": world_mtime,
            }

    def start_mission(self) -> Tuple[int, Dict[str, Any]]:
        if not self._ros_enabled or self._ros_node is None:
            return 503, {"ok": False, "message": "ROS 2 отключён (--no-ros)"}

        now = time.monotonic()
        with self._lock:
            self._refresh_spawned_proc_locked(now)
            st, active, starting, _, _ = self._effective_status_locked(now)
            if starting or active or st in ("STARTING", "RUNNING", "STOPPING"):
                return 409, {"ok": False, "message": "Миссия уже выполняется"}
            node = self._ros_node

        avail, ok, msg = node.call_trigger(
            node.srv_start, wait_timeout=1.0, call_timeout=5.0
        )
        if avail:
            if ok:
                with self._lock:
                    self._trail.clear()
                    self._clear_insulators_locked()
                    self._local_override_mono = 0.0
                    self._mission_start_mono = time.monotonic()
                    self._mission_end_mono = None
                self._notify()
                return 200, {
                    "ok": True,
                    "message": msg or "Миссия запущена",
                    "spawned": False,
                }
            return 409, {
                "ok": False,
                "message": msg or "Миссия уже выполняется",
            }

        if not INSPECTOR_NODE_PATH.is_file():
            return 500, {
                "ok": False,
                "message": f"Не найден скрипт {INSPECTOR_NODE_PATH}",
            }

        with self._lock:
            self._refresh_spawned_proc_locked(time.monotonic())
            st, active, starting, _, _ = self._effective_status_locked(time.monotonic())
            if starting or active or st in ("STARTING", "RUNNING", "STOPPING"):
                return 409, {"ok": False, "message": "Миссия уже выполняется"}

            self._trail.clear()
            self._clear_insulators_locked()
            self._local_override_mono = 0.0
            try:
                log_fh = SPAWN_LOG_PATH.open("w", encoding="utf-8", buffering=1)
                proc = subprocess.Popen(
                    [sys.executable, str(INSPECTOR_NODE_PATH), "--auto-start"],
                    cwd=str(REPO_ROOT),
                    env=os.environ.copy(),
                    stdout=log_fh,
                    stderr=subprocess.STDOUT,
                )
            except Exception as exc:
                return 500, {
                    "ok": False,
                    "message": f"Не удалось запустить lep_inspector_node.py: {exc}",
                }

            spawn_now = time.monotonic()
            self._spawned_proc = proc
            self._spawned_log_fh = log_fh
            self._starting = True
            self._spawn_mono = spawn_now
            self._mission_start_mono = spawn_now
            self._mission_end_mono = None
            self._local_state = "STARTING"
            self._local_phase = "LAUNCHING"
            self._local_message = "Запуск ROS-ноды обследования (lep_inspector_node.py)..."

        self._notify()
        return 200, {
            "ok": True,
            "message": "Запущена ROS-нода обследования (lep_inspector_node.py)",
            "spawned": True,
        }

    def stop_mission(self) -> Tuple[int, Dict[str, Any]]:
        if not self._ros_enabled or self._ros_node is None:
            return 503, {"ok": False, "message": "ROS 2 отключён (--no-ros)"}

        node = self._ros_node
        avail, ok, msg = node.call_trigger(
            node.srv_stop, wait_timeout=1.0, call_timeout=5.0
        )
        if not avail:
            return 503, {
                "ok": False,
                "message": "Сервис /mission/stop недоступен",
            }
        with self._lock:
            self._starting = False
        self._notify()
        return (200 if ok else 500), {"ok": ok, "message": msg}

    def kill_mission(self) -> Tuple[int, Dict[str, Any]]:
        if not self._ros_enabled or self._ros_node is None:
            return 503, {"ok": False, "message": "ROS 2 отключён (--no-ros)"}

        node = self._ros_node
        avail, ok, msg = node.call_trigger(
            node.srv_kill, wait_timeout=1.0, call_timeout=3.0
        )
        if avail and ok:
            with self._lock:
                self._starting = False
            self._notify()
            return 200, {"ok": True, "message": msg, "fallback": False}

        cmd_avail, cmd_ok, cmd_msg = node.call_force_disarm(
            wait_timeout=1.0, call_timeout=2.0
        )
        proc_killed = self._terminate_spawned_proc()

        now = time.monotonic()
        with self._lock:
            self._starting = False
            self._local_state = "KILLED"
            self._local_phase = "KILL_SWITCH"
            self._local_message = (
                f"Аварийный Kill switch: force_disarm={cmd_ok} ({cmd_msg}), "
                f"process_terminated={proc_killed}"
            )
            self._local_override_mono = now
            if self._mission_start_mono is not None and self._mission_end_mono is None:
                self._mission_end_mono = now

        self._notify()
        fallback_ok = bool(cmd_ok or proc_killed)
        status_code = 200 if fallback_ok else (503 if not cmd_avail else 500)
        return status_code, {
            "ok": fallback_ok,
            "message": self._local_message,
            "fallback": True,
            "command_long_ok": cmd_ok,
            "process_terminated": proc_killed,
        }


def create_app(ros_enabled: bool = True) -> FastAPI:
    bridge = MissionBridge(ros_enabled=ros_enabled)
    ws_clients: Dict[WebSocket, asyncio.Event] = {}
    ws_lock = threading.Lock()
    shutdown_event: Optional[asyncio.Event] = None
    event_loop: Optional[asyncio.AbstractEventLoop] = None

    def _notify_all_ws() -> None:
        loop = event_loop
        if loop is None or loop.is_closed():
            return

        def _wake() -> None:
            with ws_lock:
                events = list(ws_clients.values())
            for ev in events:
                ev.set()

        try:
            loop.call_soon_threadsafe(_wake)
        except RuntimeError:
            pass

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        nonlocal event_loop, shutdown_event
        event_loop = asyncio.get_running_loop()
        shutdown_event = asyncio.Event()
        bridge.set_notify_callback(_notify_all_ws)
        bridge.start_ros()
        try:
            yield
        finally:
            if shutdown_event is not None:
                shutdown_event.set()
            _notify_all_ws()
            bridge.set_notify_callback(None)
            bridge.shutdown()

    app = FastAPI(title="LEP Inspector Web UI", lifespan=lifespan)
    app.state.bridge = bridge

    if STATIC_DIR.is_dir():
        app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(str(STATIC_DIR / "index.html"))

    @app.get("/api/world")
    async def api_world() -> JSONResponse:
        data = await asyncio.to_thread(bridge.get_world)
        return JSONResponse(content=data)

    @app.get("/api/state")
    async def api_state() -> JSONResponse:
        data = await asyncio.to_thread(bridge.get_state)
        return JSONResponse(content=data)

    @app.post("/api/mission/start")
    async def api_mission_start() -> JSONResponse:
        code, data = await asyncio.to_thread(bridge.start_mission)
        return JSONResponse(status_code=code, content=data)

    @app.post("/api/mission/stop")
    async def api_mission_stop() -> JSONResponse:
        code, data = await asyncio.to_thread(bridge.stop_mission)
        return JSONResponse(status_code=code, content=data)

    @app.post("/api/mission/kill")
    async def api_mission_kill() -> JSONResponse:
        code, data = await asyncio.to_thread(bridge.kill_mission)
        return JSONResponse(status_code=code, content=data)

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket) -> None:
        await websocket.accept()
        ev = asyncio.Event()
        with ws_lock:
            ws_clients[websocket] = ev

        async def _rx_drain() -> None:
            try:
                while True:
                    await websocket.receive()
            except Exception:
                pass

        rx_task = asyncio.create_task(_rx_drain())
        last_world_mtime: Optional[float] = None

        try:
            initial = await asyncio.to_thread(bridge.get_state)
            last_world_mtime = float(initial.get("world_mtime", 0.0))
            initial["world_updated"] = False
            await websocket.send_json(initial)

            while not (shutdown_event is not None and shutdown_event.is_set()):
                if rx_task.done():
                    break
                ev_task = asyncio.create_task(ev.wait())
                sd_task = (
                    asyncio.create_task(shutdown_event.wait())
                    if shutdown_event is not None
                    else None
                )
                wait_set = [rx_task, ev_task]
                if sd_task is not None:
                    wait_set.append(sd_task)

                done, pending = await asyncio.wait(
                    wait_set,
                    timeout=WS_PUSH_INTERVAL_S,
                    return_when=asyncio.FIRST_COMPLETED,
                )
                to_cancel = [p for p in pending if p is not rx_task]
                for p in to_cancel:
                    p.cancel()
                if to_cancel:
                    await asyncio.gather(*to_cancel, return_exceptions=True)

                if rx_task in done or (sd_task is not None and sd_task in done):
                    break

                ev.clear()
                payload = await asyncio.to_thread(bridge.get_state)
                cur_wm = float(payload.get("world_mtime", 0.0))
                payload["world_updated"] = (
                    last_world_mtime is not None and cur_wm != last_world_mtime
                )
                last_world_mtime = cur_wm
                await websocket.send_json(payload)
        except WebSocketDisconnect:
            pass
        except Exception:
            pass
        finally:
            if not rx_task.done():
                rx_task.cancel()
            with ws_lock:
                ws_clients.pop(websocket, None)

    return app


def main() -> int:
    parser = argparse.ArgumentParser(
        description="FastAPI + ROS 2 Web UI server for LEP inspection."
    )
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0).")
    parser.add_argument("--port", type=int, default=8080, help="Bind port (default: 8080).")
    parser.add_argument(
        "--no-ros",
        action="store_true",
        help="Run HTTP/static server without ROS 2 node (for static UI testing).",
    )
    args = parser.parse_args()

    app = create_app(ros_enabled=not args.no_ros)
    uvicorn_kwargs: Dict[str, Any] = {
        "host": args.host,
        "port": args.port,
        "log_level": "info",
    }
    if "timeout_graceful_shutdown" in inspect.signature(uvicorn.Config).parameters:
        uvicorn_kwargs["timeout_graceful_shutdown"] = 2

    uvicorn.run(app, **uvicorn_kwargs)
    return 0


if __name__ == "__main__":
    sys.exit(main())
