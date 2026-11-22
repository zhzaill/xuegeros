#!/usr/bin/env python3
"""Read-only telemetry + model + graph server for the operator console (guest side).

The console runs on the operator host and cannot open a ROS context; this node
runs on the guest as the runtime user and serves exactly these read-only things
over loopback HTTP:

    GET /health            liveness + URDF age
    GET /v1/model          the ROS robot model: the URDF text and mesh inventory
    GET /v1/meshes/<name>  one STL from the robot_description package
    GET /v1/state          odom pose/velocity, joint positions, wheel angles,
                           battery, cerebellum status snapshot
    GET /v1/graph          every node, topic, service and message type on the
                           ROS graph, with QoS and the host CPU budget
    GET /v1/host           just the /proc host sample (cores, quota, load, CPU %)

It never publishes, never subscribes to command topics, and never writes the
robot's state. The URDF and meshes are the ones ROS actually use
(``xuegecar_description``), not a MuJoCo/MJCF stand-in: the console renders the
same file ``robot_state_publisher`` publishes.

``/v1/graph`` deliberately reads rclpy's in-process graph cache instead of
shelling out to ``ros2 node list`` / ``ros2 topic hz``: one CLI burst was
measured at 31 % of a core on this 2-vCPU guest (2026-11-13), while one graph
snapshot costs ~7 ms of CPU and subscribes to nothing - the firmware never sees
a new endpoint. The payload is shaped by ``xuegeros_ros_graph`` (pure, tested on
the host); the /proc sample is taken by its ``HostSampler`` every 3 s.

Wheel angles: this robot's ``/joint_states`` carries ``left/right_wheel_joint``
with position 0.0 (a placeholder publisher, not encoders), so the angles are
integrated here from ``/odom`` twist and the differential-drive geometry:

    v_left  = (v - w * track / 2) / radius
    v_right = (v + w * track / 2) / radius

``track`` comes from the URDF wheel joint origins (0.162 m); ``radius`` is the
measured wheel radius (0.0325 m) and can be overridden by
``XUEGEROS_WHEEL_RADIUS_M``.
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import rclpy
import numpy as np
from PIL import Image
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, JointState, LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from xuegeros_ros_graph import HostSampler, build_graph_payload, build_message_index  # noqa: E402
from guest_map_png import render_map  # noqa: E402

try:  # message definitions are optional: the graph still lists types without them
    from rosidl_runtime_py.utilities import get_message as _get_message
except Exception:  # pragma: no cover - depends on the guest install
    _get_message = None

LISTEN_HOST = os.environ.get("XUEGEROS_TELEMETRY_HOST", "127.0.0.1")
LISTEN_PORT = int(os.environ.get("XUEGEROS_TELEMETRY_PORT", "18201"))
SHARE_ROOT = Path(
    os.environ.get(
        "XUEGEROS_DESCRIPTION_SHARE",
        "/home/chuyun/xuegeros_ws/install/xuegecar_description/share/xuegecar_description",
    )
)
URDF_PATH = Path(os.environ.get("XUEGEROS_URDF_PATH", str(SHARE_ROOT / "urdf" / "leap_ros.urdf")))
MESH_DIR = Path(os.environ.get("XUEGEROS_MESH_DIR", str(SHARE_ROOT / "meshes")))
WHEEL_RADIUS_M = float(os.environ.get("XUEGEROS_WHEEL_RADIUS_M", "0.0325"))
TRACK_M = float(os.environ.get("XUEGEROS_TRACK_M", "0.162"))
STATE_STALE_S = 2.0
MAX_MESH_BYTES = 24 * 1024 * 1024  # controller.stl is ~15 MB
GRAPH_TTL_S = float(os.environ.get("XUEGEROS_GRAPH_TTL_S", "2"))


def _yaw_of(orientation: Any) -> float:
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class Telemetry:
    """Latest read-only snapshot. Guarded by one lock; no ROS objects leak out."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state: dict[str, Any] = {
            "stamp": 0.0,
            "odom": None,
            "joints": {},
            "battery": None,
            "cerebellum": None,
            "wheel_angle": {"left": 0.0, "right": 0.0},
            "ages": {},
        }
        self._last_odom_at = 0.0
        self._last_odom_stamp = 0.0
        self._scan = None
        self._map = None
        self._render_lock = threading.Lock()
        self._rendered_map = None

    def on_scan(self, message: LaserScan) -> None:
        with self._lock:
            self._scan = (time.monotonic(), message)

    def on_map(self, message: OccupancyGrid) -> None:
        with self._lock:
            self._map = (time.monotonic(), message)

    def scan_snapshot(self) -> dict:
        with self._lock:
            entry = self._scan
        if not entry or time.monotonic() - entry[0] > 2.5:
            return {"ok": False, "error": "scan_unavailable"}
        arrival, scan = entry
        nearest = [None] * 12
        valid = 0
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = math.degrees(scan.angle_min + index * scan.angle_increment)
            sector = int(((angle + 180) % 360) // 30)
            if nearest[sector] is None or distance < nearest[sector]:
                nearest[sector] = distance
            valid += 1
        stamp = scan.header.stamp
        return {"ok": True, "scan": {"present": True, "age_s": round(time.monotonic() - arrival, 3),
                "sample": {"frame_id": scan.header.frame_id,
                           "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
                           "sample_count": len(scan.ranges), "valid_count": valid,
                           "sectors": [{"center_deg": -165 + i * 30, "min_m": round(d, 3) if d is not None else None}
                                       for i, d in enumerate(nearest)]}}}

    def map_snapshot(self) -> bytes | None:
        with self._render_lock:
            with self._lock:
                entry = self._map
            if not entry or time.monotonic() - entry[0] > 6:
                return None
            _, message = entry
            if not self._rendered_map or self._rendered_map[0] is not message:
                try:
                    png, _ = render_map(message, np, Image)
                except ValueError:
                    return None
                self._rendered_map = (message, png)
            return self._rendered_map[1]
        self._started = time.time()

    def on_odom(self, message: Odometry) -> None:
        now = time.time()
        pose = message.pose.pose
        twist = message.twist.twist
        yaw = _yaw_of(pose.orientation)
        dt = now - self._last_odom_at if self._last_odom_at else 0.0
        v = float(twist.linear.x)
        w = float(twist.angular.z)
        with self._lock:
            angles = self._state["wheel_angle"]
            if 0.0 < dt <= 0.5:
                left = (v - w * TRACK_M / 2.0) / WHEEL_RADIUS_M
                right = (v + w * TRACK_M / 2.0) / WHEEL_RADIUS_M
                angles["left"] = (angles["left"] + left * dt) % (2 * math.pi)
                angles["right"] = (angles["right"] + right * dt) % (2 * math.pi)
            stamp_message = message.header.stamp
            stamp = float(stamp_message.sec) + float(stamp_message.nanosec) / 1e9
            self._state["odom"] = {
                "x": round(float(pose.position.x), 4),
                "y": round(float(pose.position.y), 4),
                "yaw_rad": round(yaw, 5),
                "yaw_deg": round(math.degrees(yaw), 2),
                "v_mps": round(v, 4),
                "w_radps": round(w, 4),
                "stamp": stamp,
            }
            self._state["stamp"] = now
            self._last_odom_at = now
            self._last_odom_stamp = stamp

    def on_joints(self, message: JointState) -> None:
        with self._lock:
            self._state["joints"] = {
                name: round(float(position), 5) for name, position in zip(message.name, message.position)
            }

    def on_battery(self, message: BatteryState) -> None:
        with self._lock:
            self._state["battery"] = {
                "voltage": round(float(message.voltage), 3) if math.isfinite(message.voltage) else None,
                "percentage": round(float(message.percentage), 3) if math.isfinite(message.percentage) else None,
            }

    def on_cerebellum(self, message: String) -> None:
        try:
            value = json.loads(message.data)
        except json.JSONDecodeError:
            return
        if isinstance(value, dict):
            with self._lock:
                self._state["cerebellum"] = value

    def as_dict(self) -> dict[str, Any]:
        now = time.time()
        with self._lock:
            state = json.loads(json.dumps(self._state, ensure_ascii=False))
        odom = state.get("odom") or {}
        state["ages"] = {
            "odom_age_s": round(now - self._last_odom_at, 3) if self._last_odom_at else None,
            "stale": (not self._last_odom_at) or (now - self._last_odom_at) > STATE_STALE_S,
            "since_start_s": round(now - self._started, 1),
        }
        state["stamp"] = round(now, 3)
        state["wheel_radius_m"] = WHEEL_RADIUS_M
        state["track_m"] = TRACK_M
        return state


def _endpoint_info(info: Any) -> dict[str, Any]:
    """One rclpy TopicEndpointInfo -> the four facts the console needs."""

    qos = getattr(info, "qos_profile", None)
    reliability = getattr(getattr(qos, "reliability", None), "name", "unknown")
    durability = getattr(getattr(qos, "durability", None), "name", "unknown")
    return {
        "node": str(getattr(info, "node_name", "") or ""),
        "namespace": str(getattr(info, "node_namespace", "") or ""),
        "reliability": str(reliability),
        "durability": str(durability),
    }


class GraphCollector:
    """Cache the whole ROS graph behind one TTL.

    A snapshot is ~7 ms of CPU and touches no discovery state: the graph cache
    is already maintained by rclpy, so this cannot push the firmware into the
    endpoint churn that killed sessions on 2026-11-13.
    """

    def __init__(self, node: Node, sampler: HostSampler, ttl_s: float = GRAPH_TTL_S) -> None:
        self._node = node
        self._sampler = sampler
        self._ttl = max(0.5, float(ttl_s))
        self._lock = threading.Lock()
        self._cache: dict[str, Any] | None = None
        self._cache_at = 0.0
        self._defs: dict[str, dict[str, str] | None] = {}
        self._defs_ms: float | None = None

    # -- message definitions ---------------------------------------------
    def _lookup(self, type_name: str) -> dict[str, str] | None:
        if type_name in self._defs:
            return self._defs[type_name]
        value: dict[str, str] | None = None
        if _get_message is not None:
            try:
                value = dict(_get_message(type_name).get_fields_and_field_types())
            except Exception:
                value = None
        self._defs[type_name] = value
        return value

    # -- graph ------------------------------------------------------------
    def _collect(self) -> tuple[dict[str, Any], dict[str, Any]]:
        cpu0 = time.process_time()
        start = time.perf_counter()
        nodes = self._node.get_node_names_and_namespaces()
        topics = self._node.get_topic_names_and_types()
        topic_rows: list[dict[str, Any]] = []
        for name, types in topics:
            topic_rows.append(
                {
                    "name": name,
                    "type": types[0] if types else "",
                    "publishers": [
                        _endpoint_info(info) for info in self._node.get_publishers_info_by_topic(name)
                    ],
                    "subscribers": [
                        _endpoint_info(info) for info in self._node.get_subscriptions_info_by_topic(name)
                    ],
                }
            )
        services = self._node.get_service_names_and_types()
        graph_ms = round((time.perf_counter() - start) * 1000, 2)
        graph_cpu_ms = round((time.process_time() - cpu0) * 1000, 2)

        defs_start = time.perf_counter()
        messages = build_message_index(
            [row["type"] for row in topic_rows if row["type"]], self._lookup, depth=2
        )
        defs_ms = round((time.perf_counter() - defs_start) * 1000, 2)
        if self._defs_ms is None:
            self._defs_ms = defs_ms

        raw = {
            "nodes": [{"name": name, "namespace": namespace} for name, namespace in nodes],
            "topics": topic_rows,
            "services": services,
            "messages": messages,
        }
        budget = {
            "graph_ms": graph_ms,
            "graph_cpu_ms": graph_cpu_ms,
            "message_defs_ms": self._defs_ms,
            "ttl_s": self._ttl,
            "method": "rclpy graph cache（in-process，无 CLI、无新订阅）",
        }
        return raw, budget

    def snapshot(self) -> dict[str, Any]:
        now = time.time()
        with self._lock:
            if self._cache is not None and (now - self._cache_at) <= self._ttl:
                return self._cache
            try:
                raw, budget = self._collect()
                payload = build_graph_payload(raw, host=self._sampler.latest(), budget=budget)
            except Exception as exc:  # a graph bug must not take telemetry down
                payload = {"ok": False, "error": "graph_unavailable", "detail": str(exc)[:200]}
            self._cache, self._cache_at = payload, now
            return payload

    def host(self) -> dict[str, Any]:
        return {"ok": True, "stamp": round(time.time(), 3), "host": self._sampler.latest()}


class TelemetryNode(Node):
    def __init__(self, telemetry: Telemetry) -> None:
        super().__init__("xuegeros_telemetry")
        self.create_subscription(Odometry, "/odom", telemetry.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", telemetry.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", telemetry.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, "/joint_states", telemetry.on_joints, 10)
        self.create_subscription(BatteryState, "/battery_state", telemetry.on_battery, qos_profile_sensor_data)
        self.create_subscription(String, "/xuegeros/cerebellum_status", telemetry.on_cerebellum, 10)
        self.get_logger().info(f"telemetry ready: urdf={URDF_PATH} meshes={MESH_DIR}")


def _mesh_names() -> list[str]:
    try:
        return sorted(p.name for p in MESH_DIR.iterdir() if p.is_file() and p.suffix.lower() in (".stl", ".dae"))
    except OSError:
        return []


def _model_payload() -> dict[str, Any]:
    try:
        urdf = URDF_PATH.read_text(encoding="utf-8")
        age = round(time.time() - URDF_PATH.stat().st_mtime, 1)
    except OSError as exc:
        return {"ok": False, "error": "urdf_unavailable", "detail": str(exc)[:200]}
    return {
        "ok": True,
        "urdf": urdf,
        "urdf_path": str(URDF_PATH),
        "urdf_age_s": age,
        "meshes": _mesh_names(),
        "wheel_radius_m": WHEEL_RADIUS_M,
        "track_m": TRACK_M,
    }


def _read_mesh(name: str) -> bytes | None:
    base = os.path.basename(name)
    if base != name or not base.lower().endswith((".stl", ".dae")):
        return None
    path = MESH_DIR / base
    try:
        if not path.is_file():
            return None
        data = path.read_bytes()
    except OSError:
        return None
    return data if len(data) <= MAX_MESH_BYTES else None


def make_handler(telemetry: Telemetry, graph: GraphCollector):
    class Handler(BaseHTTPRequestHandler):
        server_version = "XuegerosTelemetry/1.0"

        def log_message(self, fmt: str, *args: object) -> None:
            print(f"{self.address_string()} - {fmt % args}", flush=True)

        def _send(self, status: int, body: bytes, content_type: str) -> None:
            self.send_response(status)
            self.send_header("content-type", content_type)
            self.send_header("cache-control", "no-store")
            self.send_header("content-length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _json(self, status: int, value: Any) -> None:
            self._send(
                status,
                json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode("utf-8"),
                "application/json; charset=utf-8",
            )

        def do_GET(self) -> None:  # noqa: N802
            path = urlparse(self.path).path
            if path == "/health":
                self._json(200, {"ok": True, "urdf": str(URDF_PATH), "meshes": len(_mesh_names())})
                return
            if path == "/v1/model":
                payload = _model_payload()
                self._json(200 if payload.get("ok") else 503, payload)
                return
            if path.startswith("/v1/meshes/"):
                data = _read_mesh(path[len("/v1/meshes/"):])
                if data is None:
                    self._json(404, {"ok": False, "error": "mesh_not_found"})
                    return
                self._send(200, data, "model/stl")
                return
            if path == "/v1/state":
                self._json(200, telemetry.as_dict())
                return
            if path == "/v1/scan":
                scan = telemetry.scan_snapshot()
                self._json(200 if scan["ok"] else 503, scan)
                return
            if path == "/v1/map.png":
                png = telemetry.map_snapshot()
                if png is None:
                    self._json(503, {"ok": False, "error": "map_unavailable"})
                else:
                    self._send(200, png, "image/png")
                return
            if path == "/v1/graph":
                self._json(200, graph.snapshot())
                return
            if path == "/v1/host":
                self._json(200, graph.host())
                return
            self._json(404, {"ok": False, "error": "not_found"})

    return Handler


def main() -> int:
    rclpy.init()
    telemetry = Telemetry()
    node = TelemetryNode(telemetry)
    sampler = HostSampler()
    graph = GraphCollector(node, sampler)
    server = ThreadingHTTPServer((LISTEN_HOST, LISTEN_PORT), make_handler(telemetry, graph))
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, name="telemetry-http", daemon=True)
    thread.start()
    print(f"xuegeros_telemetry listening on http://{LISTEN_HOST}:{LISTEN_PORT}", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        sampler.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
