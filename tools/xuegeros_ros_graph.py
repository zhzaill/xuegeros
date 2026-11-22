#!/usr/bin/env python3
"""Pure helpers behind the console's full-graph view (``/v1/graph``).

The guest telemetry service is the only place that can read the ROS graph, but
the shaping rules (which endpoint is the MCU, which QoS pairing silently drops
messages, what a topic means for the firmware) are ordinary logic and must be
testable on the operator host without ROS. This module holds that logic:

``HostSampler``      a 3 s /proc sampler: cores, quota, load, CPU %, top procs
``build_message_index``  recursive message-field index (depth-limited)
``build_graph_payload``  raw rclpy graph data -> the console payload

Nothing here imports rclpy. The telemetry node converts rclpy objects to plain
dicts (see ``xuegeros_telemetry.GraphCollector``) and calls in.

CPU budget is the reason this module exists at all: the graph is read from
rclpy's in-process cache (~7 ms CPU per snapshot, measured 2026-11-13) instead
of shelling out to ``ros2 node list``/``ros2 topic hz`` (one CLI burst was
measured at 31 % of a core). Nothing here subscribes, publishes or creates a
ROS entity, so the firmware never sees new endpoints.
"""

from __future__ import annotations

import os
import threading
import time
from typing import Any, Callable, Iterable, Mapping

# ---------------------------------------------------------------------------
# Host sampling: the "CPU ceiling" the console must stay inside.
# ---------------------------------------------------------------------------

CLK_TCK = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
DEFAULT_INTERVAL_S = 3.0


def _read_first(path: str) -> str | None:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return handle.read()
    except OSError:
        return None


def read_cpu_times(proc_root: str = "/proc") -> tuple[int, int, list[tuple[int, int]]] | None:
    """Return ``(busy_ticks, total_ticks, [(busy, total)] per core)``."""

    text = _read_first(os.path.join(proc_root, "stat"))
    if not text:
        return None
    busy_total = 0
    total_total = 0
    per_core: list[tuple[int, int]] = []
    for line in text.splitlines():
        if not line.startswith("cpu"):
            continue
        fields = line.split()
        if len(fields) < 9:
            continue
        # user nice system idle iowait irq softirq steal guest guest_nice
        values = [int(value) for value in fields[1:9]]
        idle = values[3] + values[4]
        total = sum(values)
        if fields[0] == "cpu":
            busy_total, total_total = total - idle, total
        else:
            per_core.append((total - idle, total))
    if not total_total:
        return None
    return busy_total, total_total, per_core


def read_process_ticks(proc_root: str = "/proc") -> dict[int, tuple[str, int]]:
    """``pid -> (comm, utime+stime ticks)`` for every readable process."""

    ticks: dict[int, tuple[str, int]] = {}
    try:
        entries = os.listdir(proc_root)
    except OSError:
        return ticks
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            with open(os.path.join(proc_root, entry, "stat"), "r", encoding="utf-8", errors="replace") as handle:
                stat = handle.read()
        except OSError:
            continue
        # comm may contain spaces/parentheses: split after the last ')'
        try:
            comm = stat[stat.index("(") + 1:stat.rindex(")")]
            rest = stat[stat.rindex(")") + 2:].split()
            ticks[pid] = (comm, int(rest[11]) + int(rest[12]))
        except (ValueError, IndexError):
            continue
    return ticks


def read_unit_of(pid: int, proc_root: str = "/proc") -> str | None:
    """The systemd unit owning ``pid`` (``xuegeros-gmapping.service``)."""

    text = _read_first(os.path.join(proc_root, str(pid), "cgroup"))
    if not text:
        return None
    for line in text.splitlines():
        parts = line.split(":", 2)
        if len(parts) == 3 and "/" in parts[2]:
            path = parts[2].strip().rstrip("/")
            if path:
                return path.rsplit("/", 1)[-1]
    return None


def read_cpu_model(proc_root: str = "/proc") -> str | None:
    text = _read_first(os.path.join(proc_root, "cpuinfo")) or ""
    for line in text.splitlines():
        if line.startswith("model name"):
            return line.split(":", 1)[1].strip()
    return None


def read_cpu_quota() -> float | None:
    """Effective CPU cores from a cgroup quota, or ``None`` when uncapped."""

    text = _read_first("/sys/fs/cgroup/cpu.max")
    if text:
        quota, _, period = text.split()
        if quota != "max":
            try:
                return round(int(quota) / int(period), 3)
            except (ValueError, ZeroDivisionError):
                pass
    quota = _read_first("/sys/fs/cgroup/cpu/cpu.cfs_quota_us")
    period = _read_first("/sys/fs/cgroup/cpu/cpu.cfs_period_us")
    if quota and period:
        try:
            value = int(quota.strip())
            if value > 0:
                return round(value / int(period.strip()), 3)
        except (ValueError, ZeroDivisionError):
            pass
    return None


def read_meminfo(proc_root: str = "/proc") -> dict[str, Any] | None:
    text = _read_first(os.path.join(proc_root, "meminfo"))
    if not text:
        return None
    values: dict[str, int] = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[1].isdigit():
            values[parts[0].rstrip(":")] = int(parts[1])
    total = values.get("MemTotal")
    available = values.get("MemAvailable")
    if not total:
        return None
    used = total - available if available is not None else None
    return {
        "total_mb": round(total / 1024),
        "available_mb": round(available / 1024) if available else None,
        "used_pct": round(100.0 * used / total, 1) if used else None,
    }


class HostSampler:
    """Two-tier /proc sampler: totals every 3 s, the process ranking on demand.

    A full process scan measured 43.75 ms on this guest (2026-11-13), so it must
    not run on every tick. The totals (one /proc/stat read plus loadavg/meminfo)
    are sampled by a thread and cost well under a millisecond; the ranking is
    computed only when somebody asks for a snapshot and at most every
    ``top_interval_s`` - the console polls the graph every 5 s, so this is the
    whole host-side CPU budget: ~44 ms per 15 s while somebody is looking, zero
    when nobody is.
    """

    def __init__(
        self,
        proc_root: str = "/proc",
        interval_s: float = DEFAULT_INTERVAL_S,
        top_n: int = 6,
        top_interval_s: float = 15.0,
        *,
        autostart: bool = True,
    ) -> None:
        self._proc = proc_root
        self._interval = max(1.0, float(interval_s))
        self._top_n = top_n
        self._top_interval = max(self._interval, float(top_interval_s))
        self._lock = threading.Lock()
        self._rank_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._prev: tuple[float, int, int, list[tuple[int, int]]] | None = None
        self._proc_prev: tuple[float, dict[int, tuple[str, int]]] | None = None
        self._top: list[dict[str, Any]] = []
        self._top_at = 0.0
        self._top_ms: float | None = None
        self._sample_ms: float | None = None
        self._latest: dict[str, Any] = {
            "stamp": 0.0,
            "age_s": None,
            "interval_s": self._interval,
            "top_interval_s": self._top_interval,
            "cores": os.cpu_count() or 1,
            "cpu_model": read_cpu_model(proc_root),
            "quota_cores": read_cpu_quota(),
            "cpu_pct": None,
            "per_core_pct": [],
            "load": None,
            "mem": None,
            "top": [],
        }
        if autostart:
            self._thread = threading.Thread(target=self._run, name="host-sampler", daemon=True)
            self._thread.start()

    # -- totals (cheap, sampled) -----------------------------------------
    def _sample(self, now: float | None = None) -> dict[str, Any]:
        started = time.perf_counter()
        now = time.time() if now is None else now
        cpu = read_cpu_times(self._proc)
        load = None
        text = _read_first(os.path.join(self._proc, "loadavg"))
        if text:
            load = [float(value) for value in text.split()[:3]]
        snapshot: dict[str, Any] = {
            "stamp": now,
            "age_s": 0.0,
            "interval_s": self._interval,
            "top_interval_s": self._top_interval,
            "cores": os.cpu_count() or 1,
            "cpu_model": self._latest.get("cpu_model"),
            "quota_cores": read_cpu_quota(),
            "cpu_pct": None,
            "per_core_pct": [],
            "load": load,
            "mem": read_meminfo(self._proc),
            "top": [],
            "sample_ms": None,
            "top_ms": self._top_ms,
        }
        if cpu is not None:
            busy, total, per_core = cpu
            if self._prev is not None:
                pnow, pbusy, ptotal, pper_core = self._prev
                dtotal = total - ptotal
                if dtotal > 0:
                    snapshot["cpu_pct"] = round(100.0 * (busy - pbusy) / dtotal, 1)
                per_core_pct = []
                for (busy_i, total_i), (pbusy_i, ptotal_i) in zip(per_core, pper_core):
                    delta = total_i - ptotal_i
                    per_core_pct.append(round(100.0 * (busy_i - pbusy_i) / delta, 1) if delta > 0 else None)
                snapshot["per_core_pct"] = per_core_pct
            self._prev = (now, busy, total, per_core)
        self._sample_ms = round((time.perf_counter() - started) * 1000, 2)
        snapshot["sample_ms"] = self._sample_ms
        return snapshot

    # -- process ranking (expensive, on demand) --------------------------
    def _rank(self, now: float | None = None) -> None:
        now = time.time() if now is None else now
        with self._rank_lock:
            started = time.perf_counter()
            procs = read_process_ticks(self._proc)
            ranked: list[dict[str, Any]] = []
            if self._proc_prev is not None:
                pnow, pprocs = self._proc_prev
                dt = max(1e-6, now - pnow)
                for pid, (comm, ticks) in procs.items():
                    before = pprocs.get(pid)
                    if before is None or before[0] != comm:
                        continue
                    delta = ticks - before[1]
                    if delta <= 0:
                        continue
                    ranked.append(
                        {
                            "pid": pid,
                            "name": comm[:32],
                            "cpu_pct": round(100.0 * delta / (dt * CLK_TCK), 1),
                        }
                    )
                ranked.sort(key=lambda item: item["cpu_pct"], reverse=True)
                for item in ranked[: self._top_n]:
                    item["unit"] = read_unit_of(item["pid"], self._proc)
            self._proc_prev = (now, procs)
            self._top = ranked[: self._top_n]
            self._top_at = now
            self._top_ms = round((time.perf_counter() - started) * 1000, 2)
            with self._lock:
                self._latest["top"] = self._top
                self._latest["top_ms"] = self._top_ms

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                value = self._sample()
            except Exception:  # a sampler bug must never kill telemetry
                value = None
            if value is not None:
                value["top"] = self._top
                with self._lock:
                    self._latest = value
            self._stop.wait(self._interval)

    # -- reading ----------------------------------------------------------
    def latest(self) -> dict[str, Any]:
        now = time.time()
        if self._top_at == 0.0 or (now - self._top_at) >= self._top_interval:
            try:
                self._rank(now)
            except Exception:
                pass
        with self._lock:
            value = dict(self._latest)
            value["top"] = list(self._latest.get("top") or [])
        stamp = value.get("stamp") or 0.0
        value["age_s"] = round(now - stamp, 1) if stamp else None
        if self._top_at:
            value["top_age_s"] = round(now - self._top_at, 1)
            value["top_ms"] = self._top_ms
        return value

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)


# ---------------------------------------------------------------------------
# Message definitions: every type on the graph plus the types it nests.
# ---------------------------------------------------------------------------

def strip_type(type_name: str) -> str:
    """``sequence<std_msgs/Header>`` / ``geometry_msgs/Vector3[2]`` -> element."""

    value = type_name.strip()
    for prefix in ("sequence<", "bounded_sequence<"):
        if value.startswith(prefix):
            value = value[len(prefix):]
            if value.endswith(">"):
                value = value[:-1]
            return strip_type(value)
    if value.endswith("]"):
        value = value.rsplit("[", 1)[0]
    return value.strip()


def normalize_type(type_name: str) -> str:
    """``std_msgs/Header`` and ``std_msgs/msg/Header`` both -> the ``/msg/`` form.

    rclpy's ``get_fields_and_field_types()`` omits ``/msg/`` on nested fields
    (``std_msgs/Header``) while the graph reports topic types with it, so both
    spellings have to meet in one index.
    """

    value = strip_type(type_name)
    if "/msg/" in value:
        return value
    parts = value.split("/")
    if len(parts) == 2 and all(parts):
        return f"{parts[0]}/msg/{parts[1]}"
    return value


def is_message_type(type_name: str) -> bool:
    return "/msg/" in normalize_type(type_name)


def build_message_index(
    type_names: Iterable[str],
    lookup: Callable[[str], Mapping[str, str] | None],
    *,
    depth: int = 2,
) -> dict[str, dict[str, Any]]:
    """Walk every type (and what it nests) into ``{type: {fields, nested}}``.

    ``lookup`` returns the ``field -> type`` mapping for one message type, or
    ``None`` when this installation cannot describe it. Both are kept as facts:
    an unknown nested type is recorded rather than silently dropped.
    """

    index: dict[str, dict[str, Any]] = {}
    queue: list[tuple[str, int]] = [(normalize_type(name), 0) for name in type_names if name and name.strip()]
    while queue:
        name, level = queue.pop(0)
        if name in index or not is_message_type(name):
            continue
        fields = lookup(name)
        if fields is None:
            index[name] = {"fields": {}, "nested": [], "error": "type_unavailable"}
            continue
        fields = dict(fields)
        nested: list[str] = []
        if level < depth:
            for value in fields.values():
                nested_type = normalize_type(value)
                if is_message_type(nested_type) and nested_type not in index:
                    nested.append(nested_type)
                    queue.append((nested_type, level + 1))
        index[name] = {"fields": fields, "nested": sorted(set(nested))}
    return index


# ---------------------------------------------------------------------------
# Graph shaping.
# ---------------------------------------------------------------------------

#: facts an operator should not have to rediscover from logs
TOPIC_NOTES: dict[str, str] = {
    "/cmd_vel": "MCU 入站口：固件单任务，高频 RELIABLE 会把发布循环拖到超时",
    "/cmd_vel_nav": "小脑的期望速度（twist_mux 输入）",
    "/cmd_vel_safe_raw": "watchdog 200 ms 输出，随后才到 /cmd_vel",
    "/cmd_vel_teleop": "人工遥控输入（当前无发布者）",
    "/cmd_vel_autonomy": "自主输入（网关/小脑）",
    "/scan": "激光雷达；曾是会话自毁的 RELIABLE 来源（2026-11-13 日志）",
    "/odom": "里程计；14 Hz 常态",
    "/map": "GMapping 输出；静止也更新（1.5 s 间隔）",
    "/map_metadata": "地图几何，无订阅者",
    "/entropy": "GMapping 粒子熵（诊断用）",
    "/motion/lease": "命令桥的运动租约，lease 过期即停",
    "/xuegeros/goal": "桥 → 小脑的唯一目标入口（有界意图）",
    "/xuegeros/priority": "扇区/优先级透传",
    "/xuegeros/cerebellum_status": "小脑状态 JSON，遥测与控制台都读它",
    "/ultrasonic": "超声测距",
    "/imu": "IMU（当前无订阅者）",
    "/battery_state": "电池；9.9 V 是 USB 轨，2S 动力包未接时门禁会误放行",
    "/tf": "动态 TF",
    "/tf_static": "静态 TF，只在启动时发",
}

TOOLING_MARKERS = ("probe", "daemon", "_ros2cli", "listener_impl", "watchdog")
SERVICE_MARKERS = ("telemetry", "bridge", "bringup", "safety", "gateway", "cerebellum", "driver")

#: The ESP32 is reached through this driver node; micro-ROS sometimes reports no
#: node name at all, so both spellings count as the MCU side.
MCU_NODE_MARKERS = ("leap_low_driver", "mcu", "端点不可见")


def _node_kind(name: str) -> str:
    lowered = name.lower()
    if any(marker in lowered for marker in TOOLING_MARKERS):
        return "tooling"
    if any(marker in lowered for marker in SERVICE_MARKERS):
        return "service"
    return "ros"


def _reliability(endpoints: list[Mapping[str, Any]]) -> str:
    values = {str(endpoint.get("reliability") or "").upper() for endpoint in endpoints}
    values.discard("")
    if not values:
        return "unknown"
    if values == {"RELIABLE"}:
        return "reliable"
    if values == {"BEST_EFFORT"}:
        return "best_effort"
    return "mixed"


def _incompatible(publishers: list[Mapping[str, Any]], subscribers: list[Mapping[str, Any]]) -> bool:
    """BEST_EFFORT publisher + RELIABLE subscriber delivers nothing."""

    pub_best = any(str(item.get("reliability", "")).upper() == "BEST_EFFORT" for item in publishers)
    sub_reliable = any(str(item.get("reliability", "")).upper() == "RELIABLE" for item in subscribers)
    return bool(pub_best and sub_reliable)


def _is_mcu(node: str) -> bool:
    lowered = node.lower()
    return any(marker in lowered for marker in MCU_NODE_MARKERS)


def _endpoint_name(endpoint: Mapping[str, Any]) -> str:
    node = str(endpoint.get("node") or "").strip()
    if not node or node in {"_NODE_NAME_UNKNOWN_", "unknown"}:
        return "MCU/端点不可见"
    return node if node.startswith("/") else "/" + node


def build_graph_payload(
    raw: Mapping[str, Any],
    *,
    host: Mapping[str, Any] | None = None,
    budget: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Shape one raw graph snapshot into the payload the console renders."""

    topics_in = list(raw.get("topics") or [])
    nodes_in = [item for item in (raw.get("nodes") or []) if item]
    services_in = list(raw.get("services") or [])
    messages = raw.get("messages") or {}

    publishes: dict[str, list[str]] = {}
    subscribes: dict[str, list[str]] = {}
    topics: list[dict[str, Any]] = []
    for topic in topics_in:
        name = str(topic.get("name") or "")
        publishers = list(topic.get("publishers") or [])
        subscribers = list(topic.get("subscribers") or [])
        for endpoint in publishers:
            node = str(endpoint.get("node") or "").strip().lstrip("/")
            if node and node != "_NODE_NAME_UNKNOWN_":
                publishes.setdefault(node, []).append(name)
        for endpoint in subscribers:
            node = str(endpoint.get("node") or "").strip().lstrip("/")
            if node and node != "_NODE_NAME_UNKNOWN_":
                subscribes.setdefault(node, []).append(name)
        notes: list[str] = []
        note = TOPIC_NOTES.get(name)
        if note:
            notes.append(note)
        if not publishers:
            notes.append("无发布者（仅注册，或 micro-ROS 端点不可见）")
        reliability = _reliability(publishers + subscribers)
        if reliability == "reliable" and name.startswith(("/cmd_vel", "/scan", "/odom", "/map", "/tf")):
            notes.append("RELIABLE：ACK 成本会压 MCU 发布循环")
        endpoints = [dict(item, node=_endpoint_name(item)) for item in publishers + subscribers]
        mcu = [item for item in endpoints if _is_mcu(item["node"])]
        topics.append(
            {
                "name": name,
                "type": str(topic.get("type") or ""),
                "publishers": [
                    {
                        "node": _endpoint_name(item),
                        "reliability": str(item.get("reliability") or "unknown").lower(),
                        "durability": str(item.get("durability") or "unknown").lower(),
                    }
                    for item in publishers
                ],
                "subscribers": [
                    {
                        "node": _endpoint_name(item),
                        "reliability": str(item.get("reliability") or "unknown").lower(),
                        "durability": str(item.get("durability") or "unknown").lower(),
                    }
                    for item in subscribers
                ],
                "reliability": reliability,
                "mcu": bool(mcu),
                "mcu_reliability": _reliability(mcu) if mcu else None,
                "incompatible_qos": _incompatible(publishers, subscribers),
                "notes": notes,
            }
        )
    topics.sort(key=lambda item: item["name"])

    nodes: list[dict[str, Any]] = []
    for item in nodes_in:
        if isinstance(item, Mapping):
            name, namespace = str(item.get("name") or ""), str(item.get("namespace") or "/")
        else:  # rclpy returns (name, namespace) tuples
            try:
                name, namespace = str(item[0]), str(item[1])
            except (TypeError, IndexError):
                continue
        if not name:
            continue
        full = f"/{name}" if namespace in ("", "/") else f"{namespace.rstrip('/')}/{name}"
        nodes.append(
            {
                "name": full,
                "kind": _node_kind(name),
                "publishes": sorted(set(publishes.get(name, []))),
                "subscribes": sorted(set(subscribes.get(name, []))),
            }
        )
    nodes.sort(key=lambda item: item["name"])

    topic_types = sorted({item["type"] for item in topics if item["type"]})
    message_rows: list[dict[str, Any]] = []
    for type_name in sorted(set(topic_types) | set(messages)):
        entry = messages.get(type_name) or {}
        message_rows.append(
            {
                "type": type_name,
                "fields": [[field, value] for field, value in (entry.get("fields") or {}).items()],
                "nested": list(entry.get("nested") or []),
                "error": entry.get("error"),
                "on_topics": [item["name"] for item in topics if item["type"] == type_name],
                "nested_only": type_name not in topic_types,
            }
        )

    services = sorted(
        [
            {"name": str(item[0]), "types": list(item[1]) if len(item) > 1 else []}
            for item in services_in
        ],
        key=lambda item: item["name"],
    )

    return {
        "ok": True,
        "stamp": round(time.time(), 3),
        "counts": {
            "nodes": len(nodes),
            "topics": len(topics),
            "messages": len(message_rows),
            "services": len(services),
        },
        "host": dict(host or {}),
        "budget": dict(budget or {}),
        "nodes": nodes,
        "topics": topics,
        "messages": message_rows,
        "services": services,
        "risk": {
            "incompatible_qos": [item["name"] for item in topics if item["incompatible_qos"]],
            "no_publisher": [item["name"] for item in topics if not item["publishers"]],
            "reliable_to_mcu": [
                item["name"]
                for item in topics
                if item["mcu"] and item["mcu_reliability"] == "reliable"
            ],
            "mcu_topics": [item["name"] for item in topics if item["mcu"]],
        },
    }
