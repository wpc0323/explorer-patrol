# 「机械狗巡迹」项目交接文档（HANDOVER）

> 仓库：<https://github.com/wpc0323/explorer-patrol>　｜　适用对象：准备接手 / 参与开发的同学
>
> 先读 [README.md](../README.md) 了解功能与原理；本文件是**上手与交接手册**，回答「环境怎么搭、代码怎么看、真机怎么跑、坏了怎么查、接下来做什么」。

---

## 1. 一句话认识项目

**「机械狗巡迹」** 是给越疆 DOBOT Explorer 四足机器人做的**自主建图、动态标点、导航与循环巡检系统**，一套代码同时支持：

- **MuJoCo 仿真**：Windows 上就能完整跑通（官方四足模型 + ONNX 行走策略 + 虚拟激光/深度相机 + 网页）；
- **真机**：在机械狗 Orin（Ubuntu 22.04 aarch64）上运行，浏览器走局域网访问。

**最重要的原则（务必遵守）**：

> 上真机时必须用**我们自己的项目**做建图、定位、标定、导航、避障与网页；**不使用官方导航栈**（`dobot_nav`、50052、`/opt/dobot-quad-navinterface`、官方 `~/maps`、FAST-LIO）。官方产品只当两种「硬件接口」：
> 1. 本体 SDK `dobot_quad`（gRPC `192.168.5.2:50051`）——读位姿、下发速度；
> 2. 官方 ROS2 激光雷达驱动（`/livox_Lidar_node/xyz/pointcloud`）——只读点云。

旧仓库 `wpc0323/embody-mujoco`（LIMO 四轮）**只作思路参考，不要修改它**；标定功能按它的 `scripts/annotate_waypoints.py` 在本项目完整重写（`patrol/annotation.py`）。

### 已实现的功能（当前状态）

| 模块 | 状态 | 说明 |
|---|---|---|
| 单页 Web（导航/标定/建图三模式） | ✅ 仿真 + 真机 | 一个页面 `/`，`0.0.0.0:8765`，`/annotate` 自动跳回主页 |
| 手动建图（仿真虚拟激光 + 真机 MID-360） | ✅ 仿真 + 真机 | log-odds 占据栅格；保存 ROS `map_server` 格式 `PGM+YAML`；**保存后热切换**，不用重启 |
| 标定（完整移植旧仓库） | ✅ 仿真 + 真机 | 点击吸附、A* 邻接与闭环校验、`start/turn/pass` 分类、唯一标签、撤销/清空/保存 YAML+audit、保存锁定/重载 |
| 任意点前往 / 巡检队列 / 循环巡检 | ✅ 仿真 + 真机代码 | A* + 视线压缩 + 纯追踪；多目标顺序队列；`loop` 模式按轮回队首，直到停止 |
| 动态障碍红点 + 视野扇形 | ✅ 仿真 + 真机 | 仿真 86°/4m/81 线深度射线；真机 360 格激光 + 已有地图差分；编号 `1..N`；离开约 0.8 s 消失 |
| 动态避障 + 影子 rollout 安全防护（仿真） | ✅ | 近距硬停 0.78 m；禁行圆 A* 绕行；五级降级防护；真机主要靠距离/速度限幅与看门狗 |
| 真机本体后端 + 网页遥控 | ✅ 已在真机验证 | 位姿读取、分块速度、看门狗、只读模式、WALK 自动切换、最小线速度抬升；**「只偏不走」已修** |
| 真机激光雷达 ROS2 桥 | ✅ 已在真机验证 | 自定义消息 `custom_msg/msg/LivoxPointcloud` → 360 格 2D 扫描 → HTTP 注入 |
| 3D 点云 / 高度图 / z·yaw 标定 | ✅ 仿真 + 真机代码（待现场验证） | 网页「3D 点云」视图（Three.js 离线）、`/api/map3d`、建图时累积 3D 点云并存 `maps/<name>.3d.npz`、标定表格 z/yaw 可编辑 + 「采当前位姿」；真机桥把 MID-360 点云降采样后 POST `/api/sensor/cloud`，`run_real.py` 用 `cloud_to_world` 变到世界系后喂 `mapping.map3d` |
| 导航平滑（仿真 + 真机后端） | ✅ 已实现 | 路径 Chaikin 圆角 + 连续曲率转向（大角度才原地转）；真机后端块内多段平滑速度序列 |
| 3D 地形场景（坡道/台阶/拱门）+ 2.5D 地形感知规划（仿真） | ✅ 仿真完成 | `python scripts/run_server.py --scene terrain`；`Map3D` 高度/坡度/台阶/净高分类 + 坡度/台阶/净高约束 A* + 3D 路径 `path3d`（z）+ 坡道减速（仅仿真）；仿真真狗沿规划穿过拱门已实测；**真机上下斜坡不需特殊控制，直接前进即可**（仿真坡度减速已用 `not real_units` 屏蔽真机） |
| 自动测试 | ✅ 84 passed | 无需真机；真机后端用假 SDK 注入测试 |
| RealSense 深度相机接入真机红点 | ⏳ 未做 | ROS2 话题 `/camera/camera2/image_depth` 存在，暂未使用 |
| 真机位姿纠偏 / 回环 / SLAM | ⏳ 未做 | 目前完全用 SDK `pos_body/ori_body`，长时间行走会漂移 |

### 界面预览

| 单页三模式（仿真） | 真机自建图（建图模式，已知覆盖 33.2%） |
|---|---|
| ![单页主界面](images/ui_main_page.png) | ![真机建图模式](images/real_mapping_mode.png) |

| 真机 | 系统架构 |
|---|---|
| ![机械狗](images/real_dog.jpg) | ![总体架构](images/architecture_overview.png) |

---

## 2. 客户端（Windows 仿真）快速上手

### 2.1 环境

- Windows 10/11（或 Linux），Python 3.11，建议独立虚拟环境 `.venv`（项目目录 `explorer-patrol/.venv`）。
- 依赖见 `requirements.txt`：`mujoco`、`onnxruntime`、`numpy`、`pyyaml`、`pytest` 等；**服务端本身无第三方 Web 框架**（标准库 `http.server`）。

```powershell
cd explorer-patrol
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt

# 生成示例地图（仓库里已提交 maps/demo_map.*，改了 arena.py 才需要重跑）
python scripts/make_demo_map.py

# 启动仿真 + 网页（默认 0.0.0.0:8765）
python scripts/run_server.py
# 打开终端打印的地址：本机 http://127.0.0.1:8765/ ，局域网 http://<主机IP>:8765/
```

常用参数：

```powershell
python scripts/run_server.py --port 8765 --viewer     # 同时打开 MuJoCo 窗口
python scripts/run_server.py --fast --duration 30     # 不按墙钟限速（跑批用）
python scripts/run_server.py --no-browser             # 不自动开浏览器
python scripts/run_server.py --no-guard               # 关闭影子 rollout 防护对比
python scripts/run_server.py --map maps/xxx.yaml --waypoints maps/real_waypoints.yaml
```

### 2.2 页面怎么用（三模式）

右上角切换「导航模式 / 标定模式 / 建图模式」：

- **导航模式**：点击地图已知空闲区 → 候选圈 → 「前往此处」；右侧「循环巡检队列」勾选过程点、可勾选「循环执行」后「开始巡检」；红色「立即停止」随时停。
- **标定模式**：点击地图依次添加过程点（自动吸附 + A* 校验 + 分类）；表格改标签、查看转角/净距；快捷键 `Z` 撤销、`C` 清空、`S` 保存、重新载入；保存后草稿锁定。
- **建图模式**：键盘 `W/S/A/D` 前后/转向、`Q/E` 横移、`空格` 急停，或按住屏幕方向按钮；实时占据栅格 + 覆盖率；点「保存地图」→ 写 `maps/<name>.pgm/.yaml` **并立即热切换**（其他标签页、标定/导航模式直接变新图，自动前往解锁）。

### 2.3 跑测试（重要：Windows 内存注意）

```powershell
python -m pytest -q tests
# 期望：84 passed
```

- `tests/conftest.py` 是 `session` 级共享同一个仿真 `robot`，节省内存；**不要**并发开多个 MuJoCo 仿真或同时跑多份 pytest。
- Windows 内存紧张时 MuJoCo 可能报 `could not allocate memory`：先关虚拟机/多余浏览器，并把 pytest 输出重定向到文件再读：
  `python -m pytest -q tests *> pytest_out.txt; Get-Content pytest_out.txt -Tail 20`。
- 测试不需要真机：`test_real_backend.py` 注入假 `dobot_quad`；`test_real_sensors.py` 用离线点云/扫描样本；`test_safety.py` 与 `test_navigator.py` 在仿真上跑（部分用轻量假机器人）。

---

## 3. 真机快速上手（Orin）

### 3.1 真机环境事实（先核对，少踩坑）

| 项目 | 值 / 说明 |
|---|---|
| 主机 | `nano-super-2204`，用户 `robot`，Ubuntu 22.04.5 aarch64（Orin），**无外网** |
| **狗本机地址** | **`192.168.1.20`**（网线直连 Windows 用；scp/SSH/浏览器都用它）。`enP8p1s0` 同时有 `192.168.1.20/24` 与 `192.168.5.20/24` |
| 本体控制服务 | `192.168.5.2:50051`（`dobot_quad.RobotClient`）。**注意 192.168.5.2 不是狗本机地址**，早期踩过 scp 超时的坑 |
| 激光雷达 | Livox MID-360，地址 `192.168.1.116`；官方 `robot-sensors.service` 起 ROS2 驱动 |
| 雷达话题 | `/livox_Lidar_node/xyz/pointcloud`，类型是**自定义** `custom_msg/msg/LivoxPointcloud`（~5.3 Hz），不是 PointCloud2；`rt/camera/...` DDS 话题无发布者 |
| 真机服务 Python | `~/wrc_sdk/venv/bin/python3`（3.10.12）：`dobot_quad`、`grpcio`、`PyYAML`、`numpy 1.26.4`（离线装）；**没有 scipy/mujoco** |
| 雷达桥 Python | 系统 `/usr/bin/python3`（3.10.12）+ ROS2 Humble：先 `source /opt/ros/humble/setup.bash` 与 `source ~/robot_controller_release/ros2_packages/setup.bash` |
| 部署位置 | `~/explorer-patrol-linux/explorer-patrol`（由本地 `explorer-patrol-linux.zip` 解压） |
| 网页端口 | `0.0.0.0:8765` |

首次准备（只需做一次）：

```bash
# 离线补 numpy（从狗上已有的 vision wheels）
~/wrc_sdk/venv/bin/python3 -m pip install --no-index --find-links ~/explorer-vision/wheels numpy==1.26.4
~/wrc_sdk/venv/bin/python3 -c "import numpy, grpc, dobot_quad, yaml; print('deps ok', numpy.__version__)"
```

从 Windows 传新包（PowerShell，在项目上级目录）：

```powershell
scp C:\Users\MECHREVO\Desktop\机械狗\explorer-patrol-linux.zip robot@192.168.1.20:~/
```

狗上更新：

```bash
pkill -f scripts/run_real.py; pkill -f real_sensor_bridge.py
unzip -o ~/explorer-patrol-linux.zip -d ~/explorer-patrol-linux
```

### 3.2 启动：服务 + 雷达桥（推荐 nohup 后台）

```bash
cd ~/explorer-patrol-linux/explorer-patrol

# 1) 真机服务：先只读（绝不发运动指令），先确认位姿和页面
nohup ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only \
      > ~/run_real.log 2>&1 &

# 2) 雷达桥：系统 python3 + ROS2 环境
nohup bash -c 'source /opt/ros/humble/setup.bash && \
  source ~/robot_controller_release/ros2_packages/setup.bash && \
  exec /usr/bin/python3 ~/explorer-patrol-linux/explorer-patrol/scripts/real_sensor_bridge.py \
  --url http://127.0.0.1:8765/api/sensor/scan' > ~/bridge.log 2>&1 &

sleep 2
pgrep -af "run_real.py|real_sensor_bridge.py"
ss -ltnp | grep 8765
tail -n 5 ~/run_real.log
tail -n 3 ~/bridge.log        # 每 2 秒打印 frames/posted/errors/last_xyz/valid_bins 与 cloud_posts/cloud_pts/cloud_errors
```

- Windows 浏览器打开 `http://192.168.1.20:8765/`。
- 只读模式下：`motion_enabled=False`，只显示位姿/状态，建图模式方向按钮不会让狗动（可配合物理遥控器建图）。
- 想用网页按钮遥控：去掉 `--read-only`，并保持手握物理遥控器：

```bash
pkill -f scripts/run_real.py
nohup ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser \
      --speed 0.35 --speed-ratio 70 > ~/run_real.log 2>&1 &
```

- 桥先验证可加 `--dry-run` 只打印统计不发 HTTP：正常应看到约 `xyz≈16194`、`valid≈270/360`、距离约 `0.17~7.8 m`、中位 `1.6 m`；新版还会打印 `cloud_pts≈数百~6000`。
- 真机 3D 点云链路：桥默认每 0.35 s 把体素抽稀后的 3D 点云（含地面，−0.05~1.6 m，≤6000 点）POST 到 `/api/sensor/cloud`（`--no-cloud` 可关；`--cloud-url` 默认由 `--url` 推导）。只在网页处于「建图模式」时 `run_real.py` 才把点云经 `robot.cloud_to_world()` 变到世界系并 `mapping.map3d.integrate()`，保存地图时同时写 `maps/<name>.3d.npz`；热切换会同步加载 `.3d.npz` 并让导航空图绑定 `map3d`。现场核对项：网页建图模式切「3D 点云」应看到狗周围点云；点云方向/高度与 2D 墙对齐（若方向反或高度不对，核对 SDK `ori_body` 的 roll/pitch 约定与 `BASE_LINK_GROUND_Z=-0.40`）；`/api/sensor/cloud` GET 返回 `has_cloud:true,count>0`。
- 停止：`pkill -INT -f scripts/run_real.py`（温和，让它收尾停狗）、`pkill -f real_sensor_bridge.py`；带 `-INT` 没停掉再 `pkill -f`。

### 3.3 首次真机全流程（建图 → 热切换 → 标定 → 巡检）

1. **空白未知图启动**：不带 `--map` 时，`run_real.py` 不会加载仿真 `demo_map`，而是从 160×160 全未知栅格开始——**没有图之前无法标定/前往，也不会出红点**。
2. **建图模式**：网页切到「建图模式」→ 用**物理遥控器**（稳妥）或去掉 `--read-only` 后网页方向按钮（小步点动）带狗走一圈；页面上看已知覆盖率、空闲面积、障碍栅格、扫描帧增长。
3. **保存地图**：输入名字点「保存地图」→ 写 `maps/<name>.pgm/.yaml` 并**当场热切换**：`map_version` 自增、标定草稿按新图重校验、导航器重绑定且自动前往解锁、红点感知器重建、前端 `refreshMap()` 重建画布。**不用重启**。
4. **标定模式**：在新图上点过程点、校验、改标签、保存（写 `real_waypoints.yaml` 或启动时 `--waypoints` 指定文件）。
5. **导航模式**：点击任意安全点「前往此处」，或在「循环巡检队列」里按顺序加入过程点并勾选「循环执行」开始巡检；随时「立即停止」。
6. **下次启动**：直接带上次保存的图（仍默认只读，确认无误再开运动）：

```bash
~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser \
    --map maps/<name>.yaml --speed 0.35 --speed-ratio 70
# 需要自动前往时再加 --allow-goto（保存地图热切换后本次运行内会自动解锁）
```

### 3.4 真机安全守则（必读）

- **默认只读** `--read-only`；运动模式先小步试，周围 ≥2 m 空旷，手握物理遥控器可随时急停。
- **自动前往默认关闭**（`--allow-goto` 才开）；保存建图结果热切换后自动解锁（新图就是刚扫的现场）。
- 速度限幅 `vx ±0.35 m/s、vy ±0.30 m/s、wz ±0.6 rad/s`；指令 0.6 s 不刷新自动停（网页遥控 150 ms 心跳）；网页「立即停止」最多在当前 0.8 s 速度块结束后生效，**紧急情况用物理遥控器**。
- 机器狗需站稳（WALK）；`RealQuadruped` 运动前会自动尝试 `walk()`。急停后状态可能变为 `PASSIVE`，需要先恢复站立/WALK 再测试。
- 真机 `velocity_sequence` 是**阻塞调用**（流式返回直到 `is_final`），因此每个 0.8 s 速度块期间后台线程不轮询位姿，这是正常现象。

### 3.5 网页遥控「只偏不走」——已修复，别再改回去

真机实测（`gait="walk"`，状态 WALK，单条指令 1.0 s）：

| vx | speed_ratio | 1 s 实测位移 | 现象 |
|---|---|---|---|
| 0.25 m/s | 40 | 0.011 m | 只做重心偏移，不迈步 |
| 0.35 m/s | 60 | 0.125 m | 正常迈步，约 0.125 m/s |
| 0.50 m/s | 80 | 0.260 m | 明显行走，约 0.26 m/s |

![速度标定](images/real_speed_calibration.png)

根因：① 速度低于 RL 步态起步阈值；② `speed_ratio` 太低；③ 每块 0.25 s 太短，刚起步就被重置；④ 非 WALK 状态不迈步。
当前实现（`patrol/real_backend.py`）：默认 `speed_ratio=70`、`chunk_s=0.8`、`min_linear=0.30 m/s`（非零平移指令按方向抬到 0.30）、`_ensure_walk()` 自动切 WALK；`run_real.py` 默认 `--speed 0.35 --speed-ratio 70`。**调整运动参数前先看这几条实测约束。**

### 3.6 网络：网线、WiFi、拔网线

- **有线**：Windows ↔ 狗只能靠网线时，浏览器/SSH/scp 全用 `192.168.1.20`。**网页是客户端，拔网线后网页必然失联**（按钮无效、页面不刷新）；但狗上已经 `nohup` 启动的服务与雷达桥不会因 SSH 掉线而退出。
- **WiFi（摆脱网线）**：狗有 `wlP1p1s0`（初始 DOWN），用 `nmcli` 连手机热点/路由器（注意：路由器网段不要与 `192.168.1.x` 冲突，手机热点最稳）：

```bash
nmcli device status
sudo nmcli device wifi connect "<WiFi名>" password "<密码>" ifname wlP1p1s0
ip -br addr show wlP1p1s0           # 记下 WiFi IP，例如 10.154.27.112
sudo nmcli connection modify "<WiFi名>" wifi.powersave 2 connection.autoconnect yes
```

  之后 Windows 连同一 WiFi，打开 `http://<WiFi IP>:8765/`，SSH 也可 `ssh robot@<WiFi IP>`。若打不开：先 `ping`，再在狗上 `sudo ufw status`（active 则 `sudo ufw allow 8765/tcp`）。
- **无线建图/拔网线建图**：拔线前**必须先在网页切到建图模式**（`active_mode == "mapping"` 才会把扫描喂给建图）；无 WiFi 时拔线后网页看不见，用物理遥控器带狗走，服务端仍在后台累积地图，走完插回网线刷新页面再「保存地图」。
- **隐私/安全**：`nmcli device wifi connect` 会把 WiFi 密码保存在狗本机 `/etc/NetworkManager/system-connections/`。测试用的校园网/个人热点用完请清理：

```bash
nmcli -f NAME,UUID,TYPE,FILENAME connection show
sudo nmcli connection delete <对应UUID>        # 只删狗本机配置，不影响校园网/其他设备
sed -i '/nmcli.*wifi connect/d' ~/.bash_history  # 可选：清掉历史里的密码
```

  不要把 WiFi 密码、个人账号、学校网络配置写进仓库或文档。

---

## 4. 代码地图（从哪看起）

```
explorer-patrol/
├─ README.md                    # 项目总览与详细原理（先读）
├─ docs/HANDOVER.md             # 本文档
├─ docs/images/                 # README/文档用图
├─ assets/dobot_quad/           # 官方四足 MuJoCo 模型 + STL + ONNX 策略（勿随意改）
├─ maps/                        # demo_map.pgm/.yaml、waypoints.yaml（仿真）；真机保存的地图也写这里
├─ patrol/                      # 核心 Python 包（纯代码、可单测）
│  ├─ config.py                 # 全局常量（几何/感知/遥控超时）
│  ├─ arena.py                  # 仿真场地：静态墙/柱/桌 + 动态行人轨迹 + 起终点/相机
│  ├─ scene.py                  # 运行时拼装 MuJoCo 场景（assets/.../runtime_scene.xml，不入库）
│  ├─ robot.py                  # 仿真四足：ONNX 速度策略 + PD + pose/camera_pose
│  ├─ gridmap.py                # OccupancyMap：PGM/YAML 读写、膨胀、净距(EDT/回退)、A*(avoid)、吸附、shortcut
│  ├─ mapping.py                # MappingSession：仿真 scan() / 真机 integrate_scan()、log-odds、保存
│  ├─ annotation.py             # AnnotationSession：完整标定（吸附/A*/分类/标签/锁定/审计）
│  ├─ waypoints.py              # Waypoint、WaypointStore、normalize_label
│  ├─ navigator.py              # Navigator：请求队列、状态机、纯追踪、动态避障、巡检队列/循环、rebind_map
│  ├─ safety.py                 # QuadrupedSafetyGuard：影子 MjData rollout，五级降级
│  ├─ perception.py             # DepthCameraPerception：仿真深度射线 + 红点跟踪 + FOV
│  ├─ real_sensors.py           # 真机：lidar_points_to_scan() + ScanPerception（地图差分红点）
│  ├─ map3d.py                  # 3D 点云 + 2.5D 高度图/坡度/地形分类、MuJoCo 3D 射线、npz 存取
│  ├─ real_backend.py           # RealQuadruped：dobot_quad 包装（只读/分块/看门狗/WALK/抬升）
│  └─ server.py                 # PatrolRuntime + ThreadingHTTPServer + 全部 JSON 接口
├─ web/
│  ├─ control.html              # 单页三模式 + 2D/3D 视图切换
│  ├─ common.js                 # PatrolMap 渲染（四态/膨胀/路径/红点/FOV）、fetch、refreshMap
│  ├─ view3d.js                 # Three.js 3D 点云/高度图/路径/航点/机械狗视图
│  ├─ vendor/                   # three.min.js、OrbitControls.js（离线）
│  └─ style.css
├─ scripts/
│  ├─ run_server.py             # 仿真入口（MuJoCo + ONNX，CLI 解析、主循环）
│  ├─ run_real.py               # 真机入口（本体 SDK + 雷达扫描，无 MuJoCo）
│  ├─ real_sensor_bridge.py     # ROS2 雷达桥（系统 python3；--dry-run）
│  ├─ make_demo_map.py          # 生成 maps/demo_map.*
│  ├─ make_terrain_map.py       # 生成 3D 地形演示地图 maps/demo_terrain.*（坡道/台阶/拱门）
│  └─ probe/                    # 早期真机探测脚本与记录（历史资料，可不改）
└─ tests/                       # 84 个 pytest（仿真/假 SDK/离线数据/3D 地形/真机点云链路）
```

### 建议阅读顺序（半天上手）

1. `patrol/config.py` → `patrol/arena.py`：知道世界多大、坐标和参数。
2. `patrol/gridmap.py`：地图、净距、膨胀、A*（所有模块的基础）。
3. `patrol/mapping.py` + `patrol/annotation.py`：建图与标定（对照 `web/control.html` 面板）。
4. `patrol/navigator.py`：请求怎么进来、状态机怎么走、纯追踪怎么算。
5. `patrol/server.py`：HTTP 接口与 `PatrolRuntime` 共享状态、热切换 `reload_map`。
6. `patrol/real_backend.py` + `scripts/run_real.py` + `scripts/real_sensor_bridge.py`：真机链路。
7. 跑一遍 `pytest -q tests`，再启动仿真在浏览器点一遍。

---

## 5. 关键机制与约定（改代码前必读）

### 5.1 地图与坐标

- 栅格 `160×160`、`resolution=0.05 m`、`origin=(-4,-4)`（场地 8 m×8 m）。**第 0 行在北（y 最大）**，第 0 列在西（x 最小），与页面方向一致。
- 数组：`occ`（已占用）、`unknown`（未知）；空闲 = `~occ & ~unknown`。原始字节 `occ_b64`：0 空闲 / 1 占用 / 2 未知。
- 净距 `clearance`：空闲格到最近占用/未知格的距离（m）。有 scipy 用 EDT；真机无 scipy 自动退化为 Dijkstra 八邻域（测试要求误差 <12%）。
- 安全掩码 `free_mask(radius, extra) = (~occ) & (~unknown) & (clearance ≥ radius+extra)`。
- **当前膨胀参数**：`ROBOT_RADIUS=0.15`、`PATH_PADDING=0.02` → 膨胀带 **0.17 m**（原来 0.30+0.03=0.33 m，按用户要求缩小一半；`safety.min_clearance` 同步为 0.13 m）。改这三个值会同时影响：页面粉红禁区、A* 可通行区、标定吸附、导航净距兜底、仿真安全防护，记得同步测试。
- 地图保存：`maps/<name>.pgm`（254 空闲 / 205 未知 / 0 占用）+ `.yaml`（`resolution 0.05, origin [-4,-4,0], occupied_thresh 0.65, free_thresh 0.196`），与 ROS `map_server` 兼容。文件名白名单 `[A-Za-z0-9_-]{1,32}`，空图拒绝保存。

### 5.2 建图参数（`patrol/mapping.py`）

- log-odds：命中 `+0.85`、穿越 `-0.35`、裁剪 `±4.0`、判定占用阈值 `0.35`；机身足迹 `CLEAR_DISC_M=0.38 m` 扫为空闲；最大距离 `6.0 m`。
- 仿真：`scan(robot, model, data)` 虚拟 2D 激光 181 线/360°/6 m/0.55 m 高/约 8 Hz；动态行人透明跳过；只统计 `arena_*` 静态几何。
- 真机：`integrate_scan(x,y,yaw,ranges,angle_min,angle_increment,range_max)`，纯 numpy 向量化（`np.unique` 计数穿越）；扫描由雷达桥推送。
- 雷达桥（`scripts/real_sensor_bridge.py` + `real_sensors.lidar_points_to_scan`）：
  - 自动识别 `PointCloud2` / Livox `CustomMsg` / `custom_msg/msg/LivoxPointcloud`；双 QoS（sensor_data + reliable）；mm→m 自动判定（中位范数 >100）。
  - 静态 TF `base_link→laser_link`：`x=0.08418, y=0.0005, z=0.17608, roll=-0.34906585, pitch=0, yaw=-1.57079633`。
  - 高度带：离地 **0.20~1.4 m**（`BASE_LINK_GROUND_Z=-0.40`）；下限别再降到 0.06，会漏地面回波。
  - 360 格（1°）每格最近距离（`min_range=0.15, range_max=8.0`），无回波 NaN（JSON `null`）；最小间隔 `0.12 s`；`POST /api/sensor/scan`。
  - 3D 点云（同一路点云，底座系）：`lidar_points_to_base()` → `base_points_to_scan()` 与 `base_points_to_cloud()`（`range_max=6.0, min_height=-0.05, max_height=1.6, ground_z=-0.40, voxel=0.08, max_points=6000`，质心体素抽稀）；桥 `POST /api/sensor/cloud`：`{"points_b64": base64("<f4" N×3), "count", "frame":"base_link", "source":"livox_mid360"}`；服务端 `PatrolRuntime.update_cloud()` 存 0.8 s 新鲜点云，`latest_cloud()` 给 `run_real.py`；`RealQuadruped.cloud_to_world(points_base)` 按当前位姿（roll/pitch 取 `ori_body`，yaw 去初始偏移，z 用 `ground_z` 修正到地面）转到世界系；`mapping.map3d.integrate(pts_w)`（0.08 m 体素，≤80000 体素）。

### 5.3 动态障碍红点（`perception.py` / `real_sensors.py`）

**语义**：红点 = 「已有地图的已知空闲区域里出现的、不属于静态地图的物体」。**没有图 / 未知区域不出红点**。

- 仿真 `DepthCameraPerception`：81 线、HFOV 86°、量程 4 m、相机在车体 `(0.33, 0, 0.05)`；`mj_ray` 只认 `robot.dyn_geom_ids`；同物体最近回波 + 半径 0.18 m 估中心；最近邻关联 `match_dist=0.6`；位置 EMA `0.4/0.6`；`memory_s=0.8 s` 删除；`age>0.12 s` 标记淡出；输出编号按内部 id 排序压缩为 `1..N`。
- 真机 `ScanPerception`（全部可调参数在构造函数）：
  - 无图/已知空闲掩码为空 → 直接返回 `[]`；
  - 已知空闲区先**向内腐蚀** `free_margin_m=0.15 m`，边界与未知区不算；
  - 端点距任一地图占用格 `≤ map_tol_m=0.35 m` → 视为地图像素/噪点，不算动态；
  - 候选按 `cluster_gap_m=0.45 m` 聚类，簇点数 `< min_cluster_points=2` 丢弃；
  - 最近邻关联 `match_dist_m=0.7 m`，平滑 `0.4/0.6`；连续 `min_hits=3` 帧（约 0.5 s）才显示；`memory_s=0.8 s` 消失；
  - 显示编号恒为 `1..N`（有红点消失则重排，全消失后新出现从 `#1` 开始）；
  - 保存地图热切换后 `run_real.py` 检测 `map_version` 变化会用新图重建感知器并清空旧轨迹。
- FOV：仿真 86°/4 m；真机 `RealFov` 360°/6 m。

### 5.4 标定（`annotation.py`）

- 顺次追加模型；吸附 `snap_radius=0.12 m`：安全格 → 本格中心；不安全 → 0.12 m 内最近安全格（同距取净距大者）；否则拒绝。
- 每次 `add` 校验 `上一点→新点` 与 `loop` 闭环 `新点→起点` 的 A*；失败回滚。
- `kind`：首点 `start`；其余按转角 `≥30°` 为 `turn` 否则 `pass`（loop 时末点看向首点）。
- 标签 1~32 字符、禁止控制字符、不区分大小写唯一，且与点名 `W1..` 共用命名空间。
- 保存：≥2 点、全安全、全段（含闭环）A* 可达；写 `waypoints.yaml`（含 `kind/turn_deg/clearance_m`）与 `.audit.json`；保存后锁定，`reload` 解锁。
- 每次成功修改 `runtime.sync_store()` 同步 `WaypointStore`，右侧「前往」与 `/api/mission` 立即生效。
- 热切换：`session.reset_for_map()` 重新校验已保存点，不适用则清空并返回 `load_warning`。

### 5.5 导航与循环巡检（`navigator.py`）

- 请求—执行分离：HTTP 线程只写 `_pending` + `revision`，主循环 `update()` 消费；`/api/stop` 下一拍生效。
- 规划：`OccupancyMap.astar(start, goal, radius=0.15, extra=0.02, avoid=[(x,y,r)])`，8 邻域不切角、视线压缩、最多 200000 扩展；`extra>0` 失败会退 `extra=0` 重试。
- 纯追踪（平滑版）：前视 `min(0.75, 0.45+0.45·min(speed,0.5))`、进度单调；`|err|>0.95 rad` 才原地转向，否则 `vx = v·(0.35+0.65·max(0,cos(err)))`、`wz = clamp(1.8·err, ±max(steer_cmd, turn_cmd·0.75))`（`|err|<0.02` 归零）；距目标 `<0.7 m` 减速；到达半径 `0.22 m`；单段超时 `150 s`；净距 `< radius×0.75` 重规划最多 4 次。规划路径经 `OccupancyMap.smooth_path()`（Chaikin 圆角 + free_mask 校验 + 弧长重采样，避障路径不平滑）。
- 2.5D 地形规划（`Navigator(map3d=...)`，仿真 terrain 场景启用）：`Map3D.to_occupancy(max_slope_deg=30, max_step_m=0.16, min_ceiling_m=0.55)` 得到「平地/坡道/台阶可通行、障碍/陡坡/低净空阻挡」的地形栅格；`plan()` 先在地形图 A*，失败回退 2D 图；`snapshot()` 输出 `path3d`（每点 `[x,y,z]`）与 `terrain` 统计。坡度减速（`terrain_slow`）**仅仿真**（`not real_units`），真机直接前进即可上下坡。真机 `run_real.py` 的 `Navigator` 不强制绑定 `map3d`（2D 规划为准）。
- 速度单位：仿真 `real_units=False` 用校准 `speed_to_cmd(v)=(v+0.13)/0.92`（上限 0.62），`TURN_CMD=0.60`、`STEER_CMD=0.40`；真机 `real_units=True` 直接物理量（`run_real.py` 传 `--turn-cmd 0.4 --steer-cmd 0.3`）。换模型/策略要重标仿真常量。
- 动态障碍：最近 `< hard_stop_dist=0.78 m` 停车等待；障碍到剩余路径 `< path_block_dist=0.72 m` 时以每障碍 `detour_circle_r=0.78 m` 画禁行圆重规划（位置签名变化或 `0.7 s` 重规划）；绕不了停车等待；障碍离开恢复直达路径。
- 巡检队列：`/api/mission {names, loop}`；状态字段 `mission.{index,total,cycles,completed_legs,names,targets}`；到达末点 `loop=true` → `index=0, cycles+=1` 继续；`stop` 清空队列与循环。
- 真机默认 `goto_enabled=False`，`_reject_goto()` 返回明确原因；`reload_map()` 热切换会 `rebind_map(..., goto_enabled=True)` 自动解锁。

### 5.6 地图热切换（端到端）

1. `POST /api/mapping/save {name}` → `MappingSession.save()` 写 PGM/YAML，返回 `saved_to`；
2. `PatrolRuntime.reload_map(saved_to, allow_goto=True)`：`OccupancyMap.load()` → `session.omap=新图; session.reset_for_map()` → `nav.rebind_map(新图, goto_enabled=True)`（清空 pending/任务/队列/路径，状态 idle）→ `map_version += 1`、`map_name` 更新 → 重建 `_map_payload`；
3. `/api/map` 与 `/api/state` 都带 `map_version / map_name`；
4. 前端 `poll()`（120 ms）发现 `state.map_version != mapMeta.map_version` → `refreshMap()`：重新拉 `/api/map` + `/api/annotate/state`、重建 `PatrolMap`、清候选/队列/勾选、重绘；保存按钮处理函数也会直接调一次（当前标签页即时生效，其他标签页下一拍跟随）；
5. `run_real.py` 主循环检测 `runtime.map_version != last_map_version` → 重建 `ScanPerception(runtime.omap)`、`tracks=[]`。

改保存/地图相关逻辑时，这 5 处要一起考虑；`tests/test_server.py` 有热切换断言。

### 5.7 影子 rollout 安全防护（仅仿真）

`QuadrupedSafetyGuard(robot, omap, horizon_steps=10, min_clearance=0.13, min_height=0.20)`：复制 `MjData` 到影子数据，按真实控制分频（`decimation=4` 个 5 ms 物理步 + 一次 ONNX 策略）向前预测 10 个控制块（0.2 s）；出现接触 `arena_*/dyn_*` 几何、`qpos[2] < 0.20`、净距 `< 0.13` 即不安全；不安全时按 `1.0 → 0.65 → 0.40 → 0.20 → (0,0,wz) → (0,0,0)` 取首个安全候选；`events` 按连续干预片段计一次，页面「安全防护：N 次」。`run_server.py --no-guard` 可关闭对比。真机 `guard=None`（真机未接影子防护，靠限幅/看门狗/物理急停）。

### 5.8 真机后端参数（`real_backend.py`）

`robot_addr=192.168.5.2:50051`、`speed_ratio=70`、`chunk_s=0.8`、`cmd_timeout_s=0.6`、`motion_enabled`（`--read-only` 时 False）、`max_vx=0.35`、`max_vy=0.30`、`max_wz=0.6`、`min_linear=0.30`、`pose_offset=True`（初始位姿归零）。

- 后台线程 ~10 Hz `_poll_state()` 读 `pos_body/ori_body/vel_body`（yaw 归一化 ±π，速度旋到世界系）；
- 有新鲜指令且运动使能 → `_ensure_walk()`（非 WALK 时 `walk(show_progress=False)`，2 s 节流）→ `_send_chunk()`：`velocity_sequence([(vx,vy,wz,0.8)], gait="walk", speed_ratio=70, stand_down_after=False, show_progress=False)`；
- 从运动转停 → 补发 0.2 s 零速度块；静止 → 每 0.08 s 轮询；
- `_shape_linear`：非零但 `hypot(vx,vy) < 0.30` 按方向等比抬到 0.30（再限幅）；
- 平滑过渡：`_send_chunk()` 在前后都在运动且 `dur≥0.25 s` 时生成多段 smoothstep 过渡序列（`substep_s≈0.1, ramp_frac=0.4`），否则单段；
- `pose_z()`：`raw_z - z_offset`（`z_offset = raw_z + (R0@[0,0,BASE_LINK_GROUND_Z])[2]`，平地即初始 `raw_z-0.40`，初始≈0.40）；`cloud_to_world(points_base)` 用 `yaw-off[2]` 与 roll/pitch 旋转到世界系，z 同样减 `z_offset`；
- 异常打印节流 2 s 一次；`close()` 关线程与服务。

### 5.9 HTTP 接口速查（`patrol/server.py`）

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/`（`/annotate` → 302） | 单页三模式 |
| GET | `/api/map` | 地图元数据 + `occ_b64`/`inflated_b64` + 参数 + `map_version`/`map_name` |
| GET | `/api/state` | 位姿/速度/`obstacles`/`fov`/`nav`/`waypoints`/`mode`/`teleop_active`/`map_version` |
| GET | `/api/annotate/state` | 标定草稿：`waypoints`、`legs`（含 A* 路径）、`total_length_m`、`saved`、`load_warning` |
| GET | `/api/mapping/state` | 建图统计 + `map_b64` PNG |
| POST | `/api/mode {mode}` | `nav` / `annotate` / `mapping`（离开 mapping 清遥控） |
| POST | `/api/teleop {vx,vy,wz}` | 仅 `mapping` 模式有效；0.6 s 无心跳自动停 |
| POST | `/api/sensor/scan` | 雷达桥注入 360 格扫描（`ranges`、`angle_min`、`angle_increment`、`range_max`） |
| GET/POST | `/api/sensor/cloud` | 真机 3D 点云：GET 返回 `{ok,has_cloud,seq,count}`（5 s 新鲜）；POST 接收 `points_b64`（base64 `<f4` N×3，≤20000 点）或 `points` 列表，返回 `{ok,seq,count}` |
| GET | `/api/map3d` | 当前 3D 点云/高度图/坡度/分类载荷（`cloud_b64`/`height_b64`/`slope_b64`/`class_b64`/`clearance_b64`，`map_version`/`map_name`） |
| POST | `/api/mapping/save {name}` / `clear` | 保存 + 热切换（返回 `map_version/map_name/saved_to`）/ 清空建图 |
| POST | `/api/annotate/add {x,y}`、`set_label {name,label}`、`undo`、`clear`、`save`、`reload` | 标定操作（错误返回 400/409 + 完整草稿） |
| POST | `/api/goto_point {x,y}`、`goto_waypoint {name}`、`mission {names,loop}`、`stop` | 导航与巡检 |
| POST | `/api/shutdown` | 停服务 |

> 局域网**无登录鉴权**，只在可信网络使用；不要把 8765 暴露到公网。

### 5.10 遥控交互

- 前端：`poll()` 每 120 ms；按住建图方向按钮立即发 `/api/teleop` 并以 150 ms 心跳续发；松开/失焦发零速度；键位 `W/S/A/D`、`Q/E`、`空格`。
- 服务端：`TELEOP_TIMEOUT_S=0.6`；`runtime.teleop_command()` 过期自动返 None；仅 `active_mode=="mapping"` 时 `run_real.py` 消费 teleop，否则走 `nav.update()`。
- 遥操作去向：仿真 `run_server.py` 中建图模式的遥控会先经过 `guard.approve(*tele)`（除非 `--no-guard`）再 `robot.set_command()`；真机 `guard=None`，`run_real.py` 直接 `robot.set_command()`，依靠速度限幅、0.6 s 看门狗、0.8 s 分块与物理遥控急停。改遥控逻辑时注意区分仿真与真机。

---

## 6. 常见改动指南（How to）

| 想改什么 | 改哪里 | 注意 |
|---|---|---|
| 仿真速度/转向手感 | `patrol/navigator.py` 顶部 `TURN_CMD/STEER_CMD/SPEED_SLOPE/SPEED_OFFSET`；`config.py` `DEFAULT_SPEED` | 换 ONNX 策略/模型要重新实测标定 |
| 真机速度/转向 | `run_real.py` `--speed/--speed-ratio/--turn-cmd/--steer-cmd`；`real_backend.py` 限幅与 `min_linear/chunk_s` | 先看 3.5 节实测表，别把速度降到 0.30 以下或 ratio <50 |
| 安全屏障大小 | `config.py` `ROBOT_RADIUS/PATH_PADDING`；`safety.py` `min_clearance` | 三处口径一致；同步改 `tests/` 并全跑 |
| 仿真场地/障碍 | `patrol/arena.py`；改后 `python scripts/make_demo_map.py` | 旧 `maps/demo_map.*` 可能不匹配新墙 |
| 真机红点灵敏度/误报 | `ScanPerception` 构造参数（`real_sensors.py`）；雷达桥 `--min-height`/`lidar_points_to_scan` | 调高灵敏度前先确认不会在空房间/未知边界误报；改完跑 `test_real_sensors.py` |
| 地图尺寸/分辨率 | `patrol/arena.py` `MAP_ORIGIN/MAP_SIZE/MAP_RESOLUTION`、`mapping.py` 默认、`run_real.py` 空白图构造 | 三处要一致；真机 `real_waypoints.yaml` 也要重新标 |
| 新增 HTTP 接口 | `patrol/server.py` `do_GET/do_POST`；前端 `web/common.js` / `control.html` | 返回 JSON + 合适状态码；同步 `tests/test_server.py` |
| 新增前端显示元素 | `web/common.js`（绘制函数）、`web/control.html`、`web/style.css` | 保持 `poll()` 刷新、`refreshMap()` 清旧状态 |
| 接真机深度相机 | 新写 ROS2 桥或扩 `real_sensor_bridge.py`，订阅 `/camera/camera2/image_depth`；在 `ScanPerception` 或新感知类融合 | 注意深度话题类型/FOV/单位；协议沿用 `obstacles[]` 即可复用前端与导航 |
| 让狗开机自启 | 新建 systemd service 跑 `run_real.py` 与 `real_sensor_bridge.py` | 未做；记得 `After=network-online`、日志轮转、先只读验证 |
| 网页加鉴权 | `patrol/server.py` 校验 token/cookie；`control.html` 登录页 | 未做；局域网内才可裸奔 |

---

## 7. 排障手册（Troubleshooting）

| 现象 | 可能原因 | 处理 |
|---|---|---|
| **仿真** `ValueError/FatalError: could not allocate memory` | Windows 内存不足（MuJoCo+浏览器+虚拟机） | 关虚拟机/浏览器标签；测试依赖 `tests/conftest.py` 共享 robot；一次只跑一份仿真/测试；pytest 输出重定向到文件再看 |
| `pytest` 很慢/卡死 | 多进程或重复建模 | 只跑 `python -m pytest -q tests` 单进程；不要并发 |
| 仿真页面打不开 | 服务没起/防火墙/端口 | 看终端打印地址；`--host 0.0.0.0`；Windows 防火墙允许 8765 |
| 标定点击被拒「不可站立的空闲格」 | 点在墙/未知/膨胀区且 0.12 m 内无安全格 | 点近一点的安全位置；看 `load_warning` 是否旧图不匹配 |
| 保存标定返回 409 | ≥2 点、A* 不可达、标签冲突、草稿已锁定 | 看返回 `message`；保存锁定后点「重新载入已保存」再改 |
| 建图保存后标定点没了 | 热切换后旧点在新图不适用，`reset_for_map` 清空并给 `load_warning` | 在新图上重新标定即可；这是预期行为 |
| **真机** scp/SSH 超时 | 用错地址 `192.168.5.2`（那是本体服务） | 统一用 `192.168.1.20`（有线）或 `ip -br addr show wlP1p1s0` 的 WiFi IP |
| 真机网页打不开但 SSH 正常 | 端口未监听/ufw/服务退出 | `ss -ltnp \| grep 8765`；`tail -n 30 ~/run_real.log`；`sudo ufw allow 8765/tcp` |
| `run_real.py` 启动报连接失败 | 本体服务未起/地址不对 | 先确认 `192.168.5.2:50051` 可达、狗已上电稳定；`get_state()` 失败会直接抛错 |
| 雷达桥 `frames=0` | 没 source ROS 环境 / 话题类型或 QoS 不匹配 / 雷达没起 | 先 source 两个 setup；看 `ros2 topic list`、`ros2 topic type /livox_Lidar_node/xyz/pointcloud`；桥已自动识别类型与双 QoS；用 `--dry-run` 看统计 |
| 桥退出打印 `RCLError`/scipy 警告 | 旧版重复 `rclpy.shutdown()` 或桥进程误导入 scipy | 已修（`if rclpy.ok()`；`real_sensors` 延迟导入）；确认运行的是最新 zip |
| 网页方向按钮只偏不走 | 速度低/ratio 低/chunk 短/非 WALK | 确认默认 `--speed 0.35 --speed-ratio 70` 且是新版 `real_backend.py`（0.8 s 分块、0.30 抬升、自动 WALK）；见 3.5 节 |
| 网页点「前往」被拒绝（真机） | `goto_enabled=False`（默认安全） | 确认地图与现场一致：保存建图（热切换自动解锁）或启动加 `--allow-goto` |
| 真机空房间莫名红点 / 满屏红点 / 编号一直涨 | 旧版逻辑；地面回波；编号未压缩 | 已修：仅已知空闲内部 + 边界内缩 0.15 m + 占用格容差 0.35 m + 簇≥2 + 连续 3 帧 + 编号 1..N；高度带 0.20 m。确认跑的是最新代码并重启了桥（吃新默认高度带）；仍偶发则看红点位置实际物体并调参 |
| 拔网线后 SSH/网页断 | 只有网线一条链路；前台进程可能被 SIGHUP 带走 | 用 nohup 启动服务与桥；WiFi 方案见 3.6；拔线建图先在页面切 mapping 模式 |
| 拔线后地图不再增长 | 没在建图模式 / 雷达桥也依赖那根线 | 拔线前切 mapping 模式；看 `~/bridge.log` 的 frames 是否增长；若桥停，检查雷达接线/网络后插回 |
| 急停后无法运动 | 机器人状态 `PASSIVE` 等非 WALK | 先恢复站立/WALK（物理遥控器或让服务调 `walk()`）；重新测试注意周围空旷 |
| 热切换后前端仍是旧图 | 浏览器缓存/轮询断/版本没变 | 页面 Ctrl+F5；看 `/api/state` 的 `map_version` 是否变化；确认保存接口返回了新版本 |

---

## 8. 测试与验证现状

```bash
python -m pytest -q tests        # 84 passed
```

测试分布（改哪块先跑对应文件）：

| 文件 | 关注点 |
|---|---|
| `tests/test_gridmap.py` | PGM/YAML 往返、坐标、EDT 与无 scipy 回退、A* 安全/绕行/禁行圆/视线压缩、吸附 |
| `tests/test_mapping.py` | 单帧建图、动态透明、多帧保存重载、清空、保存校验、热切换持久化 |
| `tests/test_annotation.py` | 吸附、A* 邻接/闭环拒绝、转角分类、标签规范化与冲突、路点校验/命名空间、保存锁定/重载、坏文件回退、重置 |
| `tests/test_navigator.py` | 单点/真机单位/禁用前往、队列与循环计数、停止、动态绕行/等待/恢复、超时、rebind_map |
| `tests/test_safety.py` | 影子防护放行/降级/停车/事件计数/候选去重 |
| `tests/test_perception.py` | 深度射线检测、多目标/ID 保持/遮挡/离开淡出、编号连续、FOV |
| `tests/test_real_sensors.py` | 点云→扫描、TF、高度带、PointCloud2/Livox 解析 mm→m、真机扫描建图、红点地图差分/无图不报/编号 |
| `tests/test_real_backend.py` | 假 SDK：位姿归零、限幅、只读不发指令、看门狗、参数、min_linear 抬升、WALK 调用、平滑序列、`cloud_to_world`（平地/俯仰）、close |
| `tests/test_real_cloud.py` | 真机 3D 点云：`voxel_downsample`/`base_points_to_cloud`、base TF 高度带、`/api/sensor/cloud` GET/POST（b64 与列表、过期、非法拒绝） |
| `tests/test_server.py` | 所有 HTTP 接口、teleop 过期、mission、扫描、标定、保存热切换与导航解锁、scan 过期与地图热切换 |

自动测试全部不依赖真机。真机侧已做过的验证：只读位姿与页面、直连 SDK 速度标定、雷达桥 `--dry-run` 与真实建图（18.7% → 33.2%，空闲 18.94 m²，914 障碍格）、保存热切换、网页遥控行走、保存后标定/导航可用。**待现场验证（本轮新增）**：真机桥 `/api/sensor/cloud` 推送、3D 点云在网页 3D 视图可见且方向/高度与 2D 图对齐、建图保存生成 `.3d.npz`、真机 `cloud_to_world` 的 roll/pitch 约定与 `BASE_LINK_GROUND_Z` 参考面。

---

## 9. 已知限制与后续 TODO（交接时请知情）

**已有明确限制**

1. **真机定位只有 SDK 里程计**（`pos_body/ori_body`），没有激光匹配/回环检测，长时间行走会漂移；建图与导航精度受此限制。
2. **真机红点只靠 MID-360 2D 扫描差分**：没有高度/语义信息，对玻璃、透明、低矮、严重遮挡物检出有限；RealSense 435i 深度图尚未接入。
3. **地图范围固定 8 m×8 m**（160×160 @0.05 m）；不支持在已有地图上增量延伸；真机地图散点没有形态学清理（靠容差与高度带压制）。
4. **真机未启用影子防护**（`guard=None`），安全依赖：只读默认、`goto` 默认关、速度限幅、0.6 s 看门狗、0.8 s 分块、物理遥控器急停。
5. **真机服务需手动 nohup 启动**，无 systemd 自启；网页无鉴权；WiFi 为临时配置（用完删凭据），校园网 192.168.1.x 可能与雷达网段冲突。
6. **标定只支持顺序追加/撤销/清空/重载**，不支持中间插入、拖拽排序或拖动改坐标；巡检队列运行中不支持插入新点。
7. **仿真速度常量按当前 ONNX 策略标定**；换模型/策略需重新实测 `navigator.py` 顶部常量与 `real_backend.py` 的 `min_linear/speed_ratio/chunk_s`。
8. **真机 `velocity_sequence` 阻塞**：每个 0.8 s 分块执行期间位姿轮询暂停、停止指令也要等当前块结束（紧急停用物理遥控器）。
9. 网页与地图**没有访问控制**；`maps/` 中真机保存的图不要提交到仓库（避免污染 demo）。
10. **真机 3D 点云刚接入、尚未上机实测**：`cloud_to_world` 的 roll/pitch 旋转方向、`ori_body` 字段顺序与 `BASE_LINK_GROUND_Z=-0.40` 参考面需现场核对；当前每帧 0.08 m 体素抽稀≤6000 点、0.35 s 间隔，真机建图模式下 CPU 占用需观察。
11. **真机上下斜坡直接前进即可**，不需要额外斜坡控制代码；仿真的 `terrain_slow` 坡度减速只作用于 `not real_units`，不要误改成真机生效。

**建议的下一步（按优先级）**

- [ ] 真机接入 RealSense 深度（`/camera/camera2/image_depth`）做第二感知源 / 三维红点，先写 ROS2 探针确认消息类型、FOV、单位与帧率。
- [ ] 真机定位增强：激光扫描匹配（ICP/相关性扫描匹配）或轻量 SLAM 后端，至少做里程计漂移在线校正；有条件加回环。
- [ ] 真机安全增强：速度随障碍距离自适应减速；把影子 rollout 的思想做成真机速度包络/预测停车；把「立即停止」改为可中断当前速度块（若 SDK 支持取消/分段更短）。
- [ ] systemd 自启 + 日志轮转 + 看门狗重启；开机先只读，页面确认后再切运动模式。
- [ ] 网页加简单口令/Token；支持多地图、多套路线命名与切换；标定点拖拽/插入排序；巡检队列运行中编辑。
- [ ] 真机地图后处理去噪（孤立占用格清理）；建图支持更大范围或分块拼接。

---

## 10. 协作约定与交接检查单

### 10.1 Git 与提交

- 仓库：`https://github.com/wpc0323/explorer-patrol`（默认分支 `main`）；本地开发目录示例 `C:\Users\MECHREVO\Desktop\机械狗\explorer-patrol`。
- **不要提交**：`.venv/`、`__pycache__/`、`assets/dobot_quad/runtime_scene.xml`、日志、真机保存的地图/路点（除非有意共享）、WiFi 密码/校园网配置、`explorer-patrol-linux.zip`（传输包在仓库外）。`.gitignore` 已覆盖常见项。
- **课程设计报告不在本仓库**（放在本地 `课程设计报告/`，按要求不上传 GitHub）；本仓库只放代码、README、`docs/HANDOVER.md` 与文档插图 `docs/images/`。
- 提交信息建议中文或英文简述「改了什么、为什么」，如 `fix: real teleop only tilts (raise min_linear, chunk 0.8s, ensure WALK)`；改完先 `python -m pytest -q tests` 通过再提交。
- 改代码后如需给狗更新：重新打 `explorer-patrol-linux.zip`（仅打包 `explorer-patrol` 内容，排除 `.venv`/缓存/测试临时）→ `scp` → `unzip -o` → 重启 `run_real.py` 与雷达桥。

### 10.2 接手第一天检查单

- [ ] 能独立在 Windows 起仿真、打开页面、完成一次「建图模式走两步 → 保存地图（热切换）→ 标定两个点 → 导航前往 → 循环巡检」。
- [ ] 知道 `maps/` 下文件结构、知道 `map_version` 热切换的 5 个联动点。
- [ ] 能说清红点语义与真机过滤的 5 个条件（已知空闲内部、边界内缩 0.15、占用格容差 0.35、簇≥2、连续 3 帧、编号 1..N、0.8 s 消失）。
- [ ] 能在狗上（有线 `192.168.1.20`）只读启动服务 + 雷达桥，看到 `frames` 增长与自建图刷新。
- [ ] 知道真机速度实测表与「只偏不走」的原因，不会把默认 `--speed 0.35 --speed-ratio 70` 改回 0.12 / 30。
- [ ] 知道拔网线后网页必断、`nohup` 保进程、拔线建图先切 mapping 模式、WiFi 凭据用完清理。
- [ ] 知道不要碰官方 `dobot_nav` / 50052 / 官方地图 / FAST-LIO；所有功能走本项目代码。

### 10.3 参考

- 项目总览与原理：[README.md](../README.md)
- 旧仓库（只读参考，不要改）：<https://github.com/wpc0323/embody-mujoco>
- 官方资源（仅模型/策略/SDK 参考）：`Dobot-Team/dobot_rover_simulation`、`Dobot-Team/dobot_quad_sdk`
- 硬件手册：《DOBOT Explorer 四足机器人用户手册 V1.2（2026-05-19）》
- 早期真机探测笔记：`scripts/probe/README.md`、`scripts/probe/PROBE_RESULTS.md`

---

*交接文档随代码维护：如果修改了关键参数（膨胀半径、速度标定、红点过滤、端口/IP、启动步骤），请顺手更新 README 与本文档。*
