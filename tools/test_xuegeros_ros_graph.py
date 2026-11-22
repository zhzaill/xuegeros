"""Offline tests for the console's graph shaping and /proc sampling.

These run on the operator host (no rclpy): the guest only converts rclpy objects
to plain dicts, so the interesting rules - MCU endpoints, QoS pairing, the
message index, the CPU budget - are all testable here.
"""

from __future__ import annotations

import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import xuegeros_ros_graph as graph


PROC_STAT = """cpu  100 0 100 800 0 0 0 0 0 0
cpu0 50 0 50 400 0 0 0 0 0 0
cpu1 50 0 50 400 0 0 0 0 0 0
intr 0
"""

# pid 4242 = slam_gmapping, 4243 = ros2 cli burst, 1 = init (systemd)
PROC_4242_STAT = "4242 (slam_gmapping) S 1 4242 4242 0 -1 4194560 0 0 0 0 30 10 0 0 20 0 1 0 100 1000 0 0\n"
PROC_4243_STAT = "4243 (ros2) S 1 4243 4243 0 -1 4194560 0 0 0 0 60 20 0 0 20 0 1 0 200 1000 0 0\n"
PROC_1_STAT = "1 (systemd) S 0 1 1 0 -1 4194560 0 0 0 0 5 5 0 0 20 0 1 0 1 1000 0 0\n"


def build_proc(root: Path, ticks: dict[int, tuple[str, int]], stat_text: str = PROC_STAT) -> None:
    """Materialise a fake /proc: stat, loadavg, meminfo, cpuinfo, per-pid stat."""

    (root / "stat").write_text(stat_text, encoding="utf-8")
    (root / "loadavg").write_text("1.42 1.30 1.10 1/250 999\n", encoding="utf-8")
    (root / "meminfo").write_text(
        "MemTotal:       8092000 kB\nMemFree:        1000000 kB\nMemAvailable:   4000000 kB\n",
        encoding="utf-8",
    )
    (root / "cpuinfo").write_text("model name\t: Intel(R) Xeon(R) CPU E3-1226 v3\n", encoding="utf-8")
    for pid, (comm, total_ticks) in ticks.items():
        pdir = root / str(pid)
        pdir.mkdir(parents=True, exist_ok=True)
        utime, stime = total_ticks - 1, 1
        (pdir / "stat").write_text(
            f"{pid} ({comm}) S 1 {pid} {pid} 0 -1 4194560 0 0 0 0 {utime} {stime} 0 0 20 0 1 0 100 1000 0 0\n",
            encoding="utf-8",
        )
        unit = "system.slice/xuegeros-gmapping.service" if comm == "slam_gmapping" else "system.slice/ssh.service"
        (pdir / "cgroup").write_text(f"0::/{unit}\n", encoding="utf-8")


class GraphModuleTests(unittest.TestCase):
    def test_topic_notes_reliability_and_mcu_endpoints(self) -> None:
        raw = {
            "nodes": [("slam_gmapping", "/"), ("xuegeros_telemetry", "/")],
            "topics": [
                {
                    "name": "/scan",
                    "type": "sensor_msgs/msg/LaserScan",
                    "publishers": [{"node": "_NODE_NAME_UNKNOWN_", "reliability": "RELIABLE"}],
                    "subscribers": [{"node": "slam_gmapping", "reliability": "BEST_EFFORT"}],
                },
                {
                    "name": "/cmd_vel",
                    "type": "geometry_msgs/msg/Twist",
                    "publishers": [{"node": "xuegeros_cmd_vel_watchdog", "reliability": "RELIABLE"}],
                    "subscribers": [{"node": "leap_low_driver", "reliability": "RELIABLE"}],
                },
            ],
            "services": [["/telemetry/get_state", ["std_srvs/srv/Trigger"]]],
            "messages": {},
        }
        payload = graph.build_graph_payload(raw, host={"cores": 2}, budget={"graph_ms": 7.0})
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["counts"]["topics"], 2)
        self.assertEqual(payload["host"], {"cores": 2})
        self.assertEqual(payload["budget"], {"graph_ms": 7.0})
        scan = next(item for item in payload["topics"] if item["name"] == "/scan")
        self.assertEqual(scan["reliability"], "mixed")
        self.assertEqual(scan["publishers"][0]["node"], "MCU/端点不可见")
        self.assertTrue(scan["mcu"])
        cmd = next(item for item in payload["topics"] if item["name"] == "/cmd_vel")
        self.assertEqual(cmd["mcu_reliability"], "reliable")
        self.assertIn("/cmd_vel", payload["risk"]["reliable_to_mcu"])
        self.assertIn("/scan", payload["risk"]["reliable_to_mcu"])
        self.assertEqual(sorted(payload["risk"]["mcu_topics"]), ["/cmd_vel", "/scan"])
        self.assertTrue(any("MCU 入站口" in note for note in cmd["notes"]))
        self.assertTrue(any("RELIABLE" in note for note in cmd["notes"]))
        nodes = {item["name"]: item for item in payload["nodes"]}
        self.assertIn("/slam_gmapping", nodes)
        self.assertEqual(nodes["/xuegeros_telemetry"]["kind"], "service")
        self.assertEqual(payload["services"][0]["name"], "/telemetry/get_state")

    def test_dead_topic_and_incompatible_qos_are_named(self) -> None:
        raw = {
            "nodes": [],
            "topics": [
                {
                    "name": "/cmd_vel_teleop",
                    "type": "geometry_msgs/msg/Twist",
                    "publishers": [{"node": "pad", "reliability": "BEST_EFFORT"}],
                    "subscribers": [{"node": "twist_mux", "reliability": "RELIABLE"}],
                },
                {
                    "name": "/imu",
                    "type": "sensor_msgs/msg/Imu",
                    "publishers": [],
                    "subscribers": [],
                },
            ],
            "services": [],
            "messages": {},
        }
        payload = graph.build_graph_payload(raw)
        self.assertEqual(payload["risk"]["incompatible_qos"], ["/cmd_vel_teleop"])
        self.assertEqual(payload["risk"]["no_publisher"], ["/imu"])
        self.assertEqual(payload["risk"]["reliable_to_mcu"], [])
        dead = next(item for item in payload["topics"] if item["name"] == "/imu")
        self.assertEqual(dead["reliability"], "unknown")
        self.assertTrue(any("无发布者" in note for note in dead["notes"]))

    def test_message_index_resolves_nested_types_without_msg_segment(self) -> None:
        definitions = {
            "sensor_msgs/msg/LaserScan": {"header": "std_msgs/Header", "ranges": "sequence<float>"},
            "std_msgs/msg/Header": {"stamp": "builtin_interfaces/Time", "frame_id": "string"},
            "builtin_interfaces/msg/Time": {"sec": "int32", "nanosec": "uint32"},
        }

        def lookup(name: str):
            return definitions.get(name)

        index = graph.build_message_index(["sensor_msgs/msg/LaserScan"], lookup, depth=2)
        self.assertIn("sensor_msgs/msg/LaserScan", index)
        self.assertEqual(index["sensor_msgs/msg/LaserScan"]["nested"], ["std_msgs/msg/Header"])
        self.assertIn("std_msgs/msg/Header", index)
        self.assertEqual(index["std_msgs/msg/Header"]["nested"], ["builtin_interfaces/msg/Time"])
        self.assertEqual(index["builtin_interfaces/msg/Time"]["fields"]["nanosec"], "uint32")
        self.assertNotIn("stamp", index["sensor_msgs/msg/LaserScan"]["fields"])

    def test_unknown_message_type_is_a_recorded_fact(self) -> None:
        index = graph.build_message_index(["custom_msgs/msg/Thing"], lambda name: None)
        self.assertEqual(index["custom_msgs/msg/Thing"]["error"], "type_unavailable")

    def test_messages_include_nested_types_marked_nested_only(self) -> None:
        raw = {
            "nodes": [],
            "topics": [
                {
                    "name": "/battery_state",
                    "type": "sensor_msgs/msg/BatteryState",
                    "publishers": [{"node": "leap_low_driver", "reliability": "BEST_EFFORT"}],
                    "subscribers": [],
                }
            ],
            "services": [],
            "messages": {
                "sensor_msgs/msg/BatteryState": {"fields": {"voltage": "float"}, "nested": ["std_msgs/msg/Header"]},
                "std_msgs/msg/Header": {"fields": {"frame_id": "string"}, "nested": []},
            },
        }
        payload = graph.build_graph_payload(raw)
        rows = {item["type"]: item for item in payload["messages"]}
        self.assertFalse(rows["sensor_msgs/msg/BatteryState"]["nested_only"])
        self.assertEqual(rows["sensor_msgs/msg/BatteryState"]["on_topics"], ["/battery_state"])
        self.assertTrue(rows["std_msgs/msg/Header"]["nested_only"])
        self.assertEqual(rows["std_msgs/msg/Header"]["fields"], [["frame_id", "string"]])

    def test_strip_and_normalize_type_handles_sequences_and_arrays(self) -> None:
        self.assertEqual(graph.strip_type("sequence<std_msgs/Header>"), "std_msgs/Header")
        self.assertEqual(graph.strip_type("geometry_msgs/Vector3[3]"), "geometry_msgs/Vector3")
        self.assertEqual(graph.normalize_type("std_msgs/Header"), "std_msgs/msg/Header")
        self.assertEqual(graph.normalize_type("std_msgs/msg/Header"), "std_msgs/msg/Header")
        self.assertEqual(graph.normalize_type("float"), "float")


class HostSamplerTests(unittest.TestCase):
    def test_totals_come_from_two_cheap_samples(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            # baseline: each core has 500 ticks of which 100 busy (sum 1000/200)
            build_proc(root, {4242: ("slam_gmapping", 40), 4243: ("ros2", 80), 1: ("systemd", 10)})
            sampler = graph.HostSampler(proc_root=str(root), interval_s=60.0, top_n=2, autostart=False)
            first = sampler._sample(now=1000.0)
            self.assertIsNone(first["cpu_pct"])  # no delta yet, honest null
            # one second later: +150 ticks per core, +50 busy each -> 33.3 % of the box
            advanced = """cpu  150 0 150 1000 0 0 0 0 0 0
cpu0 75 0 75 500 0 0 0 0 0 0
cpu1 75 0 75 500 0 0 0 0 0 0
intr 0
"""
            build_proc(root, {4242: ("slam_gmapping", 70), 4243: ("ros2", 140), 1: ("systemd", 10)}, stat_text=advanced)
            second = sampler._sample(now=1001.0)
            self.assertEqual(second["load"], [1.42, 1.3, 1.1])
            self.assertEqual(second["mem"]["total_mb"], 7902)
            self.assertEqual(second["mem"]["used_pct"], 50.6)
            self.assertEqual(second["cpu_model"], "Intel(R) Xeon(R) CPU E3-1226 v3")
            self.assertAlmostEqual(second["cpu_pct"], 33.3, places=1)
            self.assertEqual(second["per_core_pct"], [33.3, 33.3])
            self.assertIsNotNone(second["sample_ms"])

    def test_process_ranking_is_on_demand_and_keeps_units(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            build_proc(root, {4242: ("slam_gmapping", 40), 4243: ("ros2", 80), 1: ("systemd", 10)})
            sampler = graph.HostSampler(proc_root=str(root), interval_s=60.0, top_n=2, top_interval_s=15.0, autostart=False)
            sampler._rank(now=1000.0)  # baseline snapshot only: no deltas yet
            self.assertEqual(sampler._top, [])
            build_proc(root, {4242: ("slam_gmapping", 70), 4243: ("ros2", 140), 1: ("systemd", 10)})
            sampler._rank(now=1001.0)
            top = sampler._top
            self.assertEqual(top[0]["name"], "ros2")
            self.assertAlmostEqual(top[0]["cpu_pct"], 60.0, places=1)
            self.assertAlmostEqual(top[1]["cpu_pct"], 30.0, places=1)
            self.assertEqual(top[0]["unit"], "ssh.service")
            gmapping = next(item for item in top if item["name"] == "slam_gmapping")
            self.assertEqual(gmapping["unit"], "xuegeros-gmapping.service")
            self.assertIsNotNone(sampler._top_ms)
            sampler._top_at = time.time()  # do not let latest() re-rank in this test
            value = sampler.latest()
            self.assertEqual(value["top"][0]["name"], "ros2")
            self.assertIsNotNone(value["top_age_s"])

    def test_sampler_survives_a_missing_proc_tree(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            sampler = graph.HostSampler(proc_root=str(Path(temp) / "nope"), interval_s=60.0, autostart=False)
            value = sampler.latest()
            self.assertIsNone(value["cpu_pct"])
            self.assertEqual(value["top"], [])
            self.assertIsNone(value["cpu_model"])


if __name__ == "__main__":
    unittest.main()
