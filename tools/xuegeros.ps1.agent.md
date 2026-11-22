# Handoff: xuegeros.ps1

`xuegeros.ps1` is the Windows operator CLI for observing and managing the
VMware Guest ROS workspace. The `mapping-status` action runs one Guest rclpy
probe (5 s window) that returns publisher counts, rates, source ages,
map→odom TF, and map dimensions in a single `PROBE_JSON=` line.

Since 2026-11-13 it no longer calls `ros2 node/topic list`, `ros2 topic info`,
`ros2 topic hz`, `ros2 topic echo` or `tf2_echo`: each of those CLI calls cost
~31% of one core for up to 8 s on the 2-vCPU guest and left `/_ros2cli_*`
nodes in the graph. Do not reintroduce them; extend the one probe instead.
Rates are measured as `(count - 1) / (last - first)` inside the window, so a
topic slower than ~0.2 Hz reports no rate and is judged by source age.

The map publisher uses transient-local durability. The embedded freshness
subscriber must use compatible reliable/transient-local QoS or its map age is
unknown even while `/map` is publishing. Do not weaken readiness when an age is
missing.

Two measured conventions were added on 2026-11-20, both in the probe:

- The MCU clock is not a stable reference, so a stamp-based age is only used
  when it is the honest answer. Measured: stamps led the guest clock by
  1.65–1.73 s after the session was established before a timesyncd clock step
  (13:18), and lagged by ~11.7 s right after a session rebuild (13:55:16).
  The probe therefore compares how fast the source stamp advances against the
  wall clock inside its own window: a source that keeps up has a clock offset
  only, so the age is the in-window arrival age and the offset is published as
  `source_skew_s` (positive = source leads). A publisher that re-sends one
  stamp does not keep up, and keeps the conservative `max()` age. A single
  sample cannot tell the difference, so it also keeps `max()`.
- When `map -> odom` is missing but `/scan`, `/map` and GMapping are present, the
  probe samples a **second** 5 s window before reporting it missing. Measured:
  a 30 s timeline saw `map -> odom` at 18.9 Hz with a 64 ms worst gap while
  about one in three single windows saw nothing. Both windows must miss.
  `probe_attempts` in the JSON says how many windows were used, so a doubled
  `mapping-status` call time is explainable rather than surprising.

A probe window with no `/map` messages is not a lost window: check GMapping and
`/tf_static` (a silent `robot_state_publisher` leaves GMapping unable to
transform `/scan`, and `/map` stops while the process stays alive).

`mapping-status -Json` includes `scan_sample` from the last `/scan` in the probe window. It carries the frame, source stamp, sample counts and twelve 30° sector minima in the scan frame. Empty sectors have `null` distances.

Use `. .\config\xuegeros.env.ps1` before guest actions. `mapping-status` is
read-only. It does not publish velocity or restart services. Verify it with
`tools/test_xuegeros_adapters.py` and a Guest `mapping-status` read after
deployment.

The Body Adapter invokes this script fresh on every call, so probe edits apply
immediately; the adapter's own `MAPPING_CACHE_SECONDS` (default 10 since
2026-11-13) is what caps how often the probe runs. A running adapter still needs
a restart to pick up Python-side changes, only in a planned window.
