# Handoff: xuegeros_body_adapter.py

This is the read-only Host projection for vehicle status, mapping freshness,
camera observations, and World JSON at `/v1/world`. Camera capture is started
by `main()` and uses the configured single MJPEG connection; do not launch a
second production adapter while the existing process owns the camera stream.

`summarize_mapping()` now requires explicit source ages for scan, odom, map,
and TF (limits 2.5/1/2/1 seconds respectively) in addition to publishers,
rates, GMapping, and `map -> odom`. Unknown or stale ages block health.
Never infer source freshness from publisher presence or poll time.

A negative age stays unknown: it cannot grow, so it cannot detect staleness.
When the source clock LEADS the ROS clock the probe therefore reports arrival
age and a separate `*_skew_s`, and this module carries those into
`/v1/mapping` as `clock_skew_s` (measured 2026-11-20: MCU stamps led by
1.65–1.73 s after the micro-ROS session was established before a
systemd-timesyncd clock step). Skew is evidence, not a gate: scanning,
odometry, and map freshness are still judged by the age limits above.

`/v1/mapping` passes through the probe's scan summary as `scan.sample`. The rendered map cache starts aging when rendering finishes. `/v1/map` metadata also retains the source stamp.

`mapping-status` is one Guest rclpy probe since 2026-11-13 (no `ros2` CLI), and
`MAPPING_CACHE_SECONDS` defaults to 10 so that probe runs at most every 10 s.
The probe also returns publisher counts: seeing two identical
`/leap_low_driver` publishers on `/scan` or `/odom` is duplicate-endpoint
evidence, not a display bug.

Run `python -m unittest tools.test_xuegeros_adapters -v` from the repository
root. The running adapter is process-loaded; source edits do not change its
behavior until a deliberate restart. The current process must not be restarted
casually because that interrupts its camera session.
