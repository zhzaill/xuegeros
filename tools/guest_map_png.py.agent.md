# Handoff: guest_map_png.py

Runs inside the ROS Guest, subscribes once to transient-local `/map`, and emits
a PNG plus OccupancyGrid geometry as one JSON line. It is read-only and exits
after one message or a 12-second timeout. The Host PowerShell CLI invokes it
for the cockpit map proxy.

The renderer flips ROS row order for north-up display and crops to known cells;
that image is for operator visualization, not a metric localization source.
Keep stdout limited to the JSON envelope because the Host parses it.

`xuegeros_telemetry.py` also calls `render_map()` with its latest `/map` message. Deploy the two files together to keep the same rendering for both entry points.
