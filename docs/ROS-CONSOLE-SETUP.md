# Cortico 真车观测控制台

本页对应仓库源码中的真车观测面板。公开 npm `0.3.7` 提供独立仿真和 ROS 状态查询，本文的新版面板需要从源码打包并安装到 Cortico。生产环境继续使用现有 ROS 2 配置和 SSH 跳板。

1. 在运行 ROS 2 的 Linux 主机，将 `tools/xuegeros_telemetry.py`、`tools/xuegeros_ros_graph.py` 和 `tools/guest_map_png.py` 放在同一个目录。ROS Humble 环境需要 `rclpy`、NumPy 和 Pillow。用现有 ROS 运行用户加载 ROS 和工作空间的 `setup.bash`，启动 `python3 tools/xuegeros_telemetry.py`。已有 `xuegeros-telemetry` 服务的安装只需更新这些文件并重启该服务。
2. 从 Cortico 主机将本机回环的 `18201` 转发至 ROS 主机的 `127.0.0.1:18201`。Windows 项目可复制 `config/xuegeros.env.example.ps1` 成未跟踪的 `config/xuegeros.env.ps1`，填好自己的 SSH 主机、用户和密钥路径后运行 `tools/xuegeros_telemetry_tunnel.ps1`。Linux 主机可在已有 SSH 命令里加入 `-N -o ExitOnForwardFailure=yes -L 127.0.0.1:18201:127.0.0.1:18201`。
3. 在 Cortico 主机启动现有的 Body Adapter，使用自己的相机源。默认 `18110` 提供 `/v1/frames/latest.jpg`。在 `coo-world-xuegeros` 目录运行 `npm pack`，把生成的 tgz 安装到 Cortico 的扩展依赖目录，重启并启用 XuegerOS World。
4. 在 XuegerOS 设置中将运行目标设为 `physical`。使用默认的 `stateUrl` 和 `graphUrl`（本机 `18201`），并核对 `frameUrl`（默认本机 `18110`）。打开「XuegerOS 小车 → 动作面板 → 真车观测」，点击「更新观测」读取地图、前视相机和雷达扇区。

验证时可先读 `18201/health`，再读 `/v1/scan` 和 `/v1/map.png`。`/v1/scan` 以 12 个扇区报告最近有效距离。`/v1/map.png` 来自 ROS `/map`。数据过旧时遥测服务返回 503。观察过程只需要遥测和相机接口。

在一台已部署的真车上，改用常驻 ROS 遥测后，雷达两次读取耗时 98 和 254 ms，地图两次为 130 和 215 ms。Cortico 面板从点击刷新到三路都显示，三次为 1.34、2.06 和 2.09 秒。
