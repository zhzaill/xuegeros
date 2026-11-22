# XuegerOS 只读遥测隧道

运行 `tools/xuegeros_telemetry_tunnel.ps1`，使用未入库的 `config/xuegeros.env.ps1`、现有 SSH 跳板以及 guest 密钥。只在本机回环建立 `18201` 转发，供 Cortico 读取 guest 的 ROS 遥测。进程在断连后重试。Windows 登录任务 `XuegerosTelemetryTunnel` 使用 `pythonw.exe tools/xuegeros_telemetry_tunnel_launch.py` 启动 PowerShell，避免它随终端关闭而退出。错误记入 `tmp/telemetry-ssh.log`。

用 `http://127.0.0.1:18201/health`、`/v1/state` 和 `/v1/graph` 验证 guest 数据。地图和相机由本机 Body Adapter 的 `18110` 提供。
