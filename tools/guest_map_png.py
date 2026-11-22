#!/usr/bin/env python3
"""Render the live /map OccupancyGrid to a PNG the cockpit can display.

Runs on the guest (ROS side). Subscribes to /map, converts the occupancy grid
to a colourised PNG with PIL, and prints a single JSON object on stdout:

    {"ok": true, "width": 384, "height": 384, "resolution": 0.05,
     "origin": {...}, "png_b64": "...", "cells_known": 12345, ...}

Why an image and not the raw grid: the sidebar needs something a human can
look at. 384x384 @ 0.05 m/px is a 19 m square; shipping the int8 array just
moves the rendering problem to the host. The guest already has ROS + numpy +
PIL, so it renders once and sends ~20-60 KB of PNG.

Colour convention (matches RViz closely enough for a human to read):
  unknown (-1)  -> dark slate
  free    (0)   -> light
  occupied (100)-> near black
  intermediate  -> interpolated grey

The grid is row-major with the first row at the origin corner (bottom-left in
ROS), so the image is vertically flipped to display north-up.

Only one message is needed (gmapping republishes the whole map), so this exits
as soon as it has one, with a hard timeout so a dead graph cannot hang the
caller.
"""
from __future__ import annotations

import base64
import io
import json
import sys

TIMEOUT_S = 12.0


def fail(reason: str, **extra) -> None:
    print(json.dumps({"ok": False, "error": reason, **extra}), flush=True)
    sys.exit(0)


def main() -> None:
    try:
        import numpy as np
        from PIL import Image
    except Exception as exc:  # pragma: no cover - environment guard
        fail("python_deps_missing", detail=str(exc)[:200])
        return

    try:
        import rclpy
        from rclpy.node import Node
        from nav_msgs.msg import OccupancyGrid
    except Exception as exc:  # pragma: no cover - environment guard
        fail("ros_import_failed", detail=str(exc)[:200])
        return

    rclpy.init()
    node = Node("xuegeros_map_render")
    received: list = []
    node.create_subscription(OccupancyGrid, "/map", lambda msg: received.append(msg), 10)

    import time

    deadline = time.time() + TIMEOUT_S
    while time.time() < deadline and not received:
        # sping_once-style loop keeps this single-threaded and predictable.
        rclpy.spin_once(node, timeout_sec=0.3)

    if not received:
        node.destroy_node()
        rclpy.shutdown()
        fail("no_map_message", timeout_s=TIMEOUT_S)
        return

    msg = received[0]
    node.destroy_node()
    rclpy.shutdown()
    try:
        png, meta = render_map(msg, np, Image)
    except ValueError as exc:
        fail(str(exc))
    print(json.dumps({**meta, "png_b64": base64.b64encode(png).decode("ascii")}), flush=True)


def render_map(msg, np, Image) -> tuple[bytes, dict]:
    info = msg.info
    width, height = int(info.width), int(info.height)
    if width <= 0 or height <= 0:
        raise ValueError("empty_map")

    raw = np.asarray(msg.data, dtype=np.int16).reshape(height, width)

    # Colourise: map occupancy 0..100 onto light..near-black, unknown to slate.
    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    known = raw >= 0
    occ = np.clip(raw, 0, 100).astype(np.float32) / 100.0

    # Free = light grey-blue, occupied = near black. Blend on the occupancy
    # fraction so partial cells read as grey rather than binary noise.
    free_rgb = np.array([214, 216, 222], dtype=np.float32)
    occ_rgb = np.array([26, 28, 34], dtype=np.float32)
    blended = free_rgb[None, None, :] * (1.0 - occ[..., None]) + occ_rgb[None, None, :] * occ[..., None]
    rgb[known] = blended[known].astype(np.uint8)
    unknown_rgb = np.array([58, 62, 70], dtype=np.uint8)
    rgb[~known] = unknown_rgb

    # ROS grids put the origin corner at the first row; flip so north is up.
    rgb = np.flipud(rgb)
    known_flipped = np.flipud(known)

    # Crop to what has actually been explored. gmapping publishes a fixed-size
    # grid (here 384x384 = 19 m square) and only a small part is known, so the
    # raw image is ~97% unknown slate with the real map as a speck in the
    # middle. Cropping to the known bounding box with a margin makes the panel
    # show the survey rather than the emptiness.
    rows = np.any(known_flipped, axis=1)
    cols = np.any(known_flipped, axis=0)
    cropped = False
    crop_box = None
    if rows.any() and cols.any():
        r0, r1 = int(np.argmax(rows)), int(len(rows) - np.argmax(rows[::-1]))
        c0, c1 = int(np.argmax(cols)), int(len(cols) - np.argmax(cols[::-1]))
        margin = 12  # cells
        r0, c0 = max(0, r0 - margin), max(0, c0 - margin)
        r1 = min(rgb.shape[0], r1 + margin)
        c1 = min(rgb.shape[1], c1 + margin)
        if (r1 - r0) >= 8 and (c1 - c0) >= 8:
            crop_box = (c0, r0, c1, r1)
            rgb = rgb[r0:r1, c0:c1]
            cropped = True

    image = Image.fromarray(rgb, mode="RGB")
    # Upscale so the sidebar shows usable detail without shipping a huge PNG;
    # nearest keeps cell edges crisp (a blurred occupancy grid is unreadable).
    target = 640
    span = max(image.width, image.height)
    scale = max(1, min(6, target // span or 1))
    if scale > 1:
        image = image.resize((image.width * scale, image.height * scale), Image.NEAREST)

    buf = io.BytesIO()
    image.save(buf, format="PNG", optimize=True)
    png = buf.getvalue()

    origin = info.origin
    return png, {
        "ok": True,
        "width": width,
        "height": height,
        "scale": scale,
        "cropped": cropped,
        "crop_box": crop_box,
        "resolution": float(info.resolution),
        "origin": {
            "x": float(origin.position.x),
            "y": float(origin.position.y),
            "yaw": float(origin.orientation.z),
        },
        "cells_known": int(known.sum()),
        "cells_occupied": int((raw >= 65).sum()),
        "explored_ratio": round(float(known.sum()) / float(width * height), 4),
        "png_bytes": len(png),
        "stamp": {"sec": int(msg.header.stamp.sec), "nanosec": int(msg.header.stamp.nanosec)},
    }


if __name__ == "__main__":
    main()
