# 真狗探测包（S1–S3 同步进行）

目标：在不改动机器人的前提下，摸清真狗的 **位姿 / 深度 / MID-360** 三条数据链路，为后续适配层（`RobotBackend`）选路线。全程只读，不主动让狗运动（位姿漂移测试由人工用遥控器/App 完成，会更安全）。

## 顺序清单

1. **固件与 App（2 分钟）**
   - 记录固件/App 版本；翻一遍 App 有没有「建图 / 定位 / 导航 / 巡检」入口。
   - 手册第 11 页写"后续 OTA"，第 17 页规格表写"支持"，以设备实际为准。

2. **网络连通**（优先 WiFi 热点，省去有线折腾）
   - 热点：连 `Rover-*`（密码 `12345678`），`ping 192.168.1.6` → 高层 gRPC（位姿/状态/运动指令/视频流）可用。
   - 有线（后续取深度/MID-360 再用）：开发机设 `192.168.5.xxx/24`（虚拟机桥接），`ping 192.168.5.2`。
   - 记住：**低层 DDS（`camera2/3` 深度流等）按官方文档只有有线网可用**；WiFi 下先做高层只读探测。

3. **高层 SDK（只读）** — `probe_sdk_state.py`
   ```bash
   # Ubuntu 主机
   cd dobot_quad_sdk/high_level/python && pip install -e .
   python probe_sdk_state.py --robot 192.168.1.6:50051   # WiFi 热点（优先）
   python probe_sdk_state.py --robot 192.168.5.2:50051   # 有线
   ```
   看 `robot_type`（应为 `miniQuad`）、FSM 状态、`get_state()` 的 `pos_body/ori_body` 是否可读。

   **位姿漂移测试（人工，场地清出半径 2 m，急停就绪）**：站起 → 原地转 90° → 直行 1 m → 反向回起点；期间每 0.5 s 用脚本查一次 `pos_body/ori_body`，记录回起点后的误差与 yaw 零点。

4. **深度相机（只读）** — `probe_depth_stream.py`（需要低层 DDS）
   ```bash
   cd dobot_quad_sdk/dist && pip install dds_middleware_python-*.whl
   cd .. && export CYCLONEDDS_URI=file://$(pwd)/cyclonedds.xml   # 把 <USER_PORT_INTERFACE> 改成有线网卡名
   python scripts/probe/probe_depth_stream.py --camera camera2 --frames 3 --out depth_probe
   ```
   记录：分辨率、编码（应为 16UC1）、raw→米 标定（1 m 处的典型 raw 值）、有效量程、水平视场角（用左右边缘估算或相机内参）。

5. **MID-360 取数探测**（决定定位路线）
   - 手册第 16 页：LAN0/LAN1 用于 "Livox MID-360 激光雷达与主板通信，也可与局域网内所有设备通信"。
   - 把 Ubuntu 主机接到同一网段（或镜像交换机端口），用 `tcpdump -i <网卡> udp` / `tshark` 看是否有 Livox UDP 点云包；若雷达 IP 可达（Livox 常见 `192.168.1.1xx`），尝试用官方 `livox_sdk2` / `livox_ros_driver2` 直接订阅。
   - **结论二选一**：拿得到 → 真狗定位走 MID-360 LIO；拿不到 → 用 `camera2/3` 深度图做 RGB-D 里程计（漂移大、限速、短程）。

6. 把结果填进 [PROBE_RESULTS.md](PROBE_RESULTS.md)。

## 安全边界

- 不要 `kill_robot`、不要碰 `rt/lower/cmd`；本探测包只做读取。
- 需要机器人站起/行走时，用 App/遥控器人工操作，人保持 2 m 以上距离并握住软急停。
- 2.4G 遥控器 LB+B 是最终兜底。
