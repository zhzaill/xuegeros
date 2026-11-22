from __future__ import annotations

import json
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parent))

import xuegeros_motion_gateway as gateway
from xuegeros_body_adapter import (
    LatestFrame,
    VisionState,
    build_world,
    extract_mjpeg_frames,
    get_observation,
    normalize_status,
    normalize_detections,
    summarize_mapping,
    summarize_navigation,
)
from xuegeros_motion_gateway import MotionState


def local_opener():
    """Bypass the Windows system proxy for loopback test servers (see test_plugin)."""

    return urllib.request.build_opener(urllib.request.ProxyHandler({}))


class BodyAdapterTests(unittest.TestCase):
    def test_latest_frame_overwrites_old_frame_and_counts_drops(self) -> None:
        frames = LatestFrame()
        first = frames.publish(b"first", observed_at=10.0)
        second = frames.publish(b"second", observed_at=11.0)
        self.assertEqual(second, first + 1)
        self.assertEqual(frames.dropped_frames, 1)
        self.assertEqual(frames.take_newest(0, timeout=0), (second, 11.0, b"second"))
        frames.publish(b"third", observed_at=12.0)
        self.assertEqual(frames.dropped_frames, 1)

    def test_recent_frames_are_retrievable_by_sequence(self) -> None:
        frames = LatestFrame()
        seqs = [frames.publish(f"frame-{index}".encode(), observed_at=float(index)) for index in range(5)]
        self.assertEqual(frames.get(seqs[-1])[2], b"frame-4")
        self.assertEqual(frames.get(seqs[0])[2], b"frame-0")
        self.assertIsNone(frames.get(9999))
        for _ in range(30):
            frames.publish(b"x", observed_at=0.0)
        self.assertIsNone(frames.get(seqs[0]))

    def test_mjpeg_parser_yields_only_complete_bounded_jpegs(self) -> None:
        class Stream:
            def iter_content(self, chunk_size):
                yield b"boundary\xff\xd8frame\xff\xd9tail\xff\xd8unfinished"

        self.assertEqual(list(extract_mjpeg_frames(Stream(), max_frame_bytes=32)), [b"\xff\xd8frame\xff\xd9"])

    def test_detections_are_normalized_and_capped_at_twenty(self) -> None:
        class Value:
            def __init__(self, value):
                self.value = value

            def tolist(self):
                return self.value

            def item(self):
                return self.value

        class Box:
            def __init__(self, index):
                self.xyxy = [Value([-10, 20, 50, 120])]
                self.cls = [Value(index)]
                self.conf = [Value(0.9)]

        class Result:
            boxes = [Box(index) for index in range(25)]
            names = {index: f"class-{index}" for index in range(25)}

        detections = normalize_detections(Result(), width=100, height=100)
        self.assertEqual(len(detections), 20)
        self.assertEqual(detections[0]["bbox"], [0.0, 0.2, 0.5, 1.0])
        self.assertEqual(detections[0]["class"], "class-0")

    def test_disconnected_camera_fails_closed_without_stale_detections(self) -> None:
        frames = LatestFrame()
        state = VisionState()
        state.publish({
            "device_id": "xuegeros-car-01",
            "camera_state": "streaming",
            "frame_seq": 1,
            "frame_timestamp": time.time() - 10,
            "observed_at": time.time(),
            "detection_count": 1,
            "detections": [{"class": "person"}],
        })
        frames.set_state("disconnected", "offline")
        result = state.snapshot(frames)
        self.assertEqual(result["camera_state"], "disconnected")
        self.assertEqual(result["detections"], [])
        self.assertFalse(result["raw_frame_available"])
        self.assertFalse(result["autonomous_motion_allowed"])

    def test_snapshot_uses_latest_camera_sequence_when_detector_is_disabled(self) -> None:
        frames = LatestFrame()
        state = VisionState()
        state.set_inference_state("disabled")
        seq = frames.publish(b"\xff\xd8frame\xff\xd9", observed_at=time.time())

        result = state.snapshot(frames)

        self.assertEqual(result["camera_state"], "streaming")
        self.assertEqual(result["inference_state"], "disabled")
        self.assertEqual(result["frame_seq"], seq)
        self.assertIsNotNone(result["frame_age_ms"])
        self.assertFalse(result["raw_frame_available"])

    def test_old_frame_timestamp_fails_closed_even_after_recent_inference(self) -> None:
        frames = LatestFrame()
        frames.set_state("streaming")
        state = VisionState()
        state.publish({
            "device_id": "xuegeros-car-01",
            "camera_state": "streaming",
            "frame_seq": 2,
            "frame_timestamp": time.time() - 10,
            "observed_at": time.time(),
            "detection_count": 1,
            "detections": [{"class": "person"}],
        })
        result = state.snapshot(frames)
        self.assertGreater(result["frame_age_ms"], 3000)
        self.assertEqual(result["detections"], [])
        self.assertEqual(result["detection_count"], 0)

    def test_status_is_bounded_and_marks_motion_disallowed(self) -> None:
        payload = {
            "host": {
                "vmRunning": True,
                "vmCount": 1,
                "toolsState": "running",
                "udpEndpoints": [
                    {"LocalPort": 8888},
                    {"LocalPort": 8889},
                ],
            },
            "guest": (
                "NETWORK\nens33 inet 192.168.253.128/24\n"
                "PROCESSES\n2055 micro_ros_agent\n2500 http_video_publisher\n"
                "UDP\n0.0.0.0:8888\n"
                "AGENT_LOG\nrunning port 8888"
            ),
        }
        status = normalize_status(payload)
        self.assertEqual(status["device_id"], "xuegeros-car-01")
        self.assertTrue(status["vm"]["running"])
        self.assertTrue(status["network"]["udp_8888_listening"])
        self.assertTrue(status["micro_ros"]["agent_running"])
        self.assertTrue(status["camera"]["ros_node_running"])
        self.assertFalse(status["autonomous_motion_allowed"])
        self.assertFalse(status["raw_logs_included"])

    def test_mapping_requires_scan_map_and_tf(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": False,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": False,
                "raw": "bounded",
            }
        )
        self.assertTrue(summary["scan"]["present"])
        self.assertTrue(summary["map"]["present"])
        self.assertFalse(summary["tf"]["present"])
        self.assertFalse(summary["tf"]["map_to_odom"])
        self.assertFalse(summary["mapping_healthy"])
        self.assertIn("tf_topic_missing", summary["blockers"])
        self.assertIn("map_to_odom_tf_missing", summary["blockers"])
        self.assertNotIn("summary", summary)

    def test_mapping_is_unhealthy_when_topics_remain_without_gmapping(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": False,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {"scan_age_s": 0.2, "odom_age_s": 0.2, "map_age_s": 0.3, "tf_age_s": 0.1},
            }
        )

        self.assertFalse(summary["mapping_healthy"])
        self.assertEqual(summary["blockers"], ["gmapping_not_running"])

    def test_mapping_requires_live_scan_map_and_map_to_odom_transform(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": False,
                "map_rate_observed": False,
                "map_to_odom_tf": False,
                "freshness": {"scan_age_s": 0.2, "odom_age_s": 0.2, "map_age_s": 0.3, "tf_age_s": 0.1},
            }
        )

        self.assertFalse(summary["mapping_healthy"])
        # Fresh source stamps now outrank a missed rate probe (2026-11-12), so the
        # only remaining evidence of an unhealthy graph is the missing transform.
        self.assertEqual(summary["blockers"], ["map_to_odom_tf_missing"])

    def test_mapping_is_healthy_only_with_live_graph_and_gmapping(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {"scan_age_s": 0.2, "odom_age_s": 0.2, "map_age_s": 0.3, "tf_age_s": 0.1},
            }
        )

        self.assertTrue(summary["mapping_healthy"])
        self.assertEqual(summary["blockers"], [])

    def test_mapping_preserves_sensor_freshness_evidence(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {
                    "scan_age_s": 0.4,
                    "odom_age_s": 0.03,
                    "map_age_s": 0.2,
                    "tf_age_s": 0.1,
                },
            }
        )
        self.assertEqual(summary["scan"]["age_s"], 0.4)
        self.assertEqual(summary["odom"]["age_s"], 0.03)
        self.assertEqual(summary["map"]["age_s"], 0.2)

    def test_mapping_is_unhealthy_without_source_freshness(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
            }
        )
        self.assertFalse(summary["mapping_healthy"])
        self.assertEqual(
            summary["blockers"],
            ["scan_freshness_unknown", "odom_freshness_unknown", "map_freshness_unknown", "tf_freshness_unknown"],
        )

    def test_mapping_carries_clock_skew_as_evidence_without_gating_on_it(self) -> None:
        # Measured 2026-11-20: the micro-ROS session was established before
        # systemd-timesyncd stepped the guest clock, so MCU stamps led by
        # ~1.7 s. The guest probe reports arrival age (0.06 s) plus the lead;
        # the gate must judge the arrival age and still publish the skew.
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {
                    "scan_age_s": 0.06,
                    "odom_age_s": 0.05,
                    "map_age_s": 1.7,
                    "tf_age_s": 0.04,
                    "scan_skew_s": 1.62,
                    "odom_skew_s": 1.71,
                    "tf_skew_s": None,
                },
            }
        )
        self.assertTrue(summary["mapping_healthy"])
        self.assertEqual(summary["blockers"], [])
        self.assertEqual(summary["clock_skew_s"], {"scan": 1.62, "odom": 1.71})

    def test_mapping_ignores_a_negative_or_missing_skew(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {
                    "scan_age_s": 0.2,
                    "odom_age_s": 0.2,
                    "map_age_s": 0.3,
                    "tf_age_s": 0.1,
                    "scan_skew_s": -0.5,
                    "odom_skew_s": "n/a",
                },
            }
        )
        self.assertTrue(summary["mapping_healthy"])
        self.assertEqual(summary["clock_skew_s"], {})

    def test_fresh_source_stamps_are_authoritative_over_a_missed_rate_probe(self) -> None:
        # Measured 2026-11-12: `ros2 topic hz` missed both windows while every
        # source stamp was fresh. The rate probe is supporting evidence only.
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": False,
                "map_rate_observed": False,
                "map_to_odom_tf": True,
                "freshness": {"scan_age_s": 0.19, "odom_age_s": 0.04, "map_age_s": 0.70, "tf_age_s": 0.02},
            }
        )
        self.assertTrue(summary["mapping_healthy"])
        self.assertEqual(summary["blockers"], [])
        self.assertEqual(summary["rates"], {"scan_observed": False, "map_observed": False})

    def test_missed_rate_probe_still_blocks_when_the_age_is_unknown(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": False,
                "map_rate_observed": False,
                "map_to_odom_tf": True,
                "freshness": {"odom_age_s": 0.2, "tf_age_s": 0.1},
            }
        )
        self.assertFalse(summary["mapping_healthy"])
        self.assertIn("scan_not_updating", summary["blockers"])
        self.assertIn("map_not_updating", summary["blockers"])
        self.assertIn("scan_freshness_unknown", summary["blockers"])

    def test_mapping_rejects_stale_map_even_when_rate_is_observed(self) -> None:
        summary = summarize_mapping(
            {
                "scan_present": True,
                "map_present": True,
                "tf_present": True,
                "gmapping_running": True,
                "scan_rate_observed": True,
                "map_rate_observed": True,
                "map_to_odom_tf": True,
                "freshness": {"scan_age_s": 0.2, "odom_age_s": 0.2, "map_age_s": 8.0, "tf_age_s": 0.1},
            }
        )
        self.assertFalse(summary["mapping_healthy"])
        self.assertIn("map_stale", summary["blockers"])

    def test_nonzero_micro_ros_client_key_marks_session_observed(self) -> None:
        payload = {
            "host": {"vmRunning": True, "vmCount": 1, "udpEndpoints": []},
            "guest": (
                "PROCESSES\nmicro_ros_agent\n"
                "AGENT_LOG\nclient_key: 0x272A4A6B, len: 332"
            ),
        }
        status = normalize_status(payload)
        self.assertTrue(status["micro_ros"]["session_observed"])

    def test_navigation_requires_nav2_even_when_sensor_graph_is_healthy(self) -> None:
        status = {
            "vm": {"running": True},
            "micro_ros": {"session_observed": True},
            "navigation": {"nav2_running": False},
        }
        mapping = {
            "scan": {"present": True},
            "map": {"present": True},
            "tf": {"present": True},
        }
        result = summarize_navigation(status, mapping)
        self.assertFalse(result["navigation_ready"])
        self.assertIn("nav2_not_running", result["blockers"])

    def test_world_keeps_vision_available_when_robot_status_is_offline(self) -> None:
        vision = {
            "device_id": "xuegeros-car-01",
            "camera_state": "streaming",
            "detection_count": 1,
            "detections": [{"class": "person"}],
            "raw_frame_available": False,
        }
        world = build_world(None, None, vision)
        self.assertFalse(world["status_available"])
        self.assertFalse(world["mapping_available"])
        self.assertEqual(world["vision"]["detections"], [{"class": "person"}])
        self.assertFalse(world["autonomous_motion_allowed"])


class MotionGatewayTests(unittest.TestCase):
    def make_state(self) -> MotionState:
        return MotionState(
            enabled=True,
            shadow_mode=True,
            operator_token="human-only-token",
            lease_max_ms=1000,
            watchdog_timeout_ms=200,
            max_linear=0.1,
            max_angular=0.5,
        )

    def test_operator_token_is_required(self) -> None:
        state = self.make_state()
        self.assertFalse(state.authorized(None))
        self.assertFalse(state.authorized("wrong"))
        self.assertTrue(state.authorized("human-only-token"))

    def test_only_one_short_lease_can_be_active(self) -> None:
        state = self.make_state()
        first = state.issue_lease(500, "test", now=10.0)
        self.assertTrue(first["ok"])
        second = state.issue_lease(500, "test", now=10.1)
        self.assertFalse(second["ok"])
        self.assertEqual(second["error"], "lease_already_active")

    def test_velocity_limits_and_shadow_mode(self) -> None:
        state = self.make_state()
        lease = state.issue_lease(500, "test", now=20.0)
        lease_id = lease["lease_id"]
        too_fast = state.command(lease_id, 0.2, 0.0, now=20.1)
        self.assertFalse(too_fast["ok"])
        self.assertEqual(too_fast["error"], "velocity_limit")
        accepted = state.command(lease_id, 0.05, 0.1, now=20.2)
        self.assertTrue(accepted["ok"])
        self.assertFalse(accepted["published"])
        self.assertTrue(accepted["shadow_mode"])

    def test_watchdog_clears_stale_command(self) -> None:
        state = self.make_state()
        lease = state.issue_lease(1000, "test", now=30.0)
        lease_id = lease["lease_id"]
        self.assertTrue(state.command(lease_id, 0.05, 0.0, now=30.05)["ok"])
        self.assertFalse(state.tick(now=30.20))
        self.assertTrue(state.tick(now=30.26))
        status = state.status(now=30.3)
        self.assertIsNone(status["active_lease"])
        self.assertEqual(status["safe_stop_events"], 1)


if __name__ == "__main__":
    unittest.main()
