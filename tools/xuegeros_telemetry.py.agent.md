# Handoff: xuegeros_telemetry.py

## 用途 / 入口

guest 侧的**只读**遥测与模型服务，供本机中控（`mcp-xuegeros` 的 `/api/model`、
`/api/robot-state`、`/api/mesh/*`、`/api/graph`、`/api/host`）通过 SSH 隧道读取。
它不发布、不订阅命令话题、不写车辆状态。

```
GET  /health            liveness + URDF 路径 + mesh 数
GET  /v1/model          {urdf, urdf_path, urdf_age_s, meshes[], wheel_radius_m, track_m}
GET  /v1/meshes/<name>  一个 STL（仅 basename，白名单后缀 .stl/.dae）
GET  /v1/state          {odom{x,y,yaw_rad,yaw_deg,v_mps,w_radps,stamp}, joints, wheel_angle{left,right}, battery, cerebellum, ages{odom_age_s,stale}}
GET  /v1/scan           最近一帧 /scan 的 12 扇区摘要和接收龄，2.5 秒无新帧返回 503
GET  /v1/map.png        最近一帧 /map 渲染的 PNG，6 秒无新帧返回 503
GET  /v1/graph          全图：{counts, nodes[], topics[](类型/QoS/MCU 标记/备注), messages[](字段+嵌套), services[], host, budget, risk}
GET  /v1/host           仅 /proc 采样：{cores, cpu_model, quota_cores, cpu_pct, per_core_pct, load, mem, top[], sample_ms, top_ms}
```

`/v1/graph` 读 **rclpy 进程内图缓存**（`get_node_names_and_namespaces` / `get_topic_names_and_types` /
`get_publishers_info_by_topic` / `get_subscriptions_info_by_topic`），不订阅、不发布、不起 `ros2` CLI：
单次 4–30 ms CPU（典型 ≈15 ms），第一次还要 10.5 ms 载入 29 个消息定义（之后进程内缓存）。
payload 由 `tools/xuegeros_ros_graph.py` 塑形（纯逻辑，可离线测试）；`/proc` 采样在
`HostSampler`：总量 3 s 一采（0.5 ms），进程榜按需 15 s 一扫（20–44 ms）。
**不要把它改成 CLI 探针**：`mapping-status` 里的 `ros2 topic hz /scan` 实测 31 % 单核 × 8 s，
按 5 s 缓存就等于每 5 s 烧掉约 0.5 s 单核，还会留下 `_ros2cli_*` 瞬态节点（端点 churn 的来源）。

启动（guest，必须 `runuser -u chuyun`；root 的 ROS 订阅者在这台机器上收不到数据）：

```bash
runuser -u chuyun -- bash -lc 'source /opt/ros/humble/setup.bash; \
  source /home/chuyun/xuegeros_ws/install/setup.bash; export ROS_DOMAIN_ID=0; \
  setsid nohup python3 /home/chuyun/xuegeros_ws/tools/xuegeros_telemetry.py \
  > /home/chuyun/telemetry.log 2>&1 &'
```

已装为 systemd 单元 `xuegeros-telemetry`（User=chuyun、Restart=always；只读，开机自启安全）。
部署时同时更新同目录的 `guest_map_png.py`。PNG 渲染依赖 NumPy 和 Pillow。ROS 回调只保存最新消息，HTTP 请求按需渲染，并复用同一帧的 PNG。
本机隧道：`xuegeros_mcp_enable.ps1 -Bridge` 会同时建 `-L 18200` 与 `-L 18201`。

## 输入 / 输出与影响范围

- 输入：`/odom`、`/joint_states`、`/battery_state`、`/xuegeros/cerebellum_status`、URDF/STL 文件。
- 输出：只读 JSON 与 STL 字节；无写端点。
- 影响范围：一个 rclpy 节点 + 一个回环 HTTP；订阅都是 sensor QoS（`/odom`、`/battery`）或默认 QoS。

## 必须知道的坑

1. **轮角不是编码器**：`/joint_states` 的 `left/right_wheel_joint` 是占位 0。这里按
   `v ∓ w·track/2` 除以轮半径（0.0325 m）对时间积分；`track` 来自 URDF 关节原点（0.162 m）。
   积分只在 odom 间隔 ≤0.5 s 时推进；`ages.stale` 超过 2 s 就是遥测陈旧（会话重建时会这样）。
2. **mesh 是符号链接**：`install/.../meshes/*.stl -> src/.../meshes/*.stl`；
   `controller.stl` 15 MB、`tt_motor.stl` 11 MB，上限设 24 MB（原来是 8 MB，导致这两个 404）。
3. **URDF 是 Z-up**：浏览器里必须 `THREE.Object3D.DefaultUp = (0,0,1)`（r128 的属性名是
   `DefaultUp`，不是 `DEFAULT_UP`），否则模型会躺倒。
4. **不要从 root 排查**：root 的 rclpy 订阅看不到数据，表现为“NO_MESSAGES”假阴性。
5. **`robot_description` 话题存在但不必用**：直接读包里的 `leap_ros.urdf` 更稳（话题可能不 latched）。

## 验证方法

```bash
# guest
curl -s http://127.0.0.1:18201/health
curl -s http://127.0.0.1:18201/v1/model | head -c 200
curl -s http://127.0.0.1:18201/v1/state | head -c 300
curl -s http://127.0.0.1:18201/v1/host
curl -s http://127.0.0.1:18201/v1/graph | head -c 400
# 本机（隧道开着）
Invoke-RestMethod http://127.0.0.1:18201/v1/state
Invoke-RestMethod http://127.0.0.1:18112/api/graph -Headers @{'X-Console-Token'=...}
```

期望：`health.ok=true`、模型 5970 B / 9 个 mesh、`state.odom.yaw_deg` 有值；车端会话掉线时
`ages.stale=true` 且 odom 可能为 null——这是事实，不补值。
`/v1/graph` 期望 `counts ≈ {nodes:11–12, topics:24, messages:29, services:51}`；
`risk.reliable_to_mcu` 应列出 `/odom`、`/scan`（固件会话自毁诱因）；`host.cpu_pct` 首次为 null
（还没有两个采样点），3 s 后才有值——这是设计，不是错误。

## 已知限制 / 未决项

- 轮角积分依赖 odom 的 `v/w`；**odom 是轮速推算**，打滑时会漂（可视化用途足够，不能当年里程）。
- 车端会话 16–25 s 自毁一次，遥测会周期性地 `stale`；3D 的朝向会停在最后一帧。
- 3D 里 `drive_wheels_link` 的合并 STL 被跳过（两轮同轴转不对），改用关节原点+半径的两个轮子。
- 没有 `/scan` 可视化（扇区在页面 2D 区域里）；要加的话订阅 `/scan` 即可。
