# 「机械狗巡迹」 explorer-patrol

DOBOT Explorer 四足机器人的**动态建图、标点导航与循环巡检**项目（MuJoCo 仿真 + 真机 + 局域网单页网页）。

> 本项目是全新仓库。旧的 `wpc0323/embody-mujoco`（LIMO 四轮巡检）只作为思路参考，没有修改其代码；
> 标定功能按该仓库 `scripts/annotate_waypoints.py` 的完整能力在新项目中重写（见 `patrol/annotation.py`）。
> 四足模型与行走策略来自越疆官方仓库 `Dobot-Team/dobot_rover_simulation`（详见文末致谢）。
>
> **新成员上手 / 交接请先读 [`docs/HANDOVER.md`](docs/HANDOVER.md)**（环境、真机流程、代码地图、排障手册与 TODO）；本 README 主要介绍功能与原理。

## 界面预览

| 单页 Web 三模式（仿真：导航 / 标定 / 建图） | 真机自建图（建图模式，已知覆盖 33.2%） |
|---|---|
| ![单页主界面](docs/images/ui_main_page.png) | ![真机建图模式](docs/images/real_mapping_mode.png) |

| 真机 DOBOT Explorer | 系统总体架构 |
|---|---|
| ![机械狗](docs/images/real_dog.jpg) | ![总体架构](docs/images/architecture_overview.png) |

## 这个项目现在能做什么（仿真 + 真机）

| 功能 | 状态 | 说明 |
|---|---|---|
| **3D 点云 / 高度图 / z·yaw 标定**（仿真先行） | ✅ 仿真完成（真机点云桥后续接入） | 网页顶栏可切「2D 地图 / 3D 点云」：3D 视图用 Three.js 显示按高度着色的点云、2.5D 高度网格（平地/坡面/凸起分类）、路径、航点（含 yaw 指向与标签）、机械狗与红点，支持鼠标旋转/平移/缩放；建图模式实时累积 3D 点云并随地图保存为 `maps/<name>.3d.npz`（热切换一起加载）；标定表格新增 **z [m] / yaw [°]** 可编辑列，新增「采当前位姿」按钮；`/api/map3d` 提供点云/高度图/坡度/分类数据 |
| **3D 地形场景 + 2.5D 地形感知导航**（仿真） | ✅ 仿真完成 | `python scripts/run_server.py --scene terrain` 进入「拱门 + 10° 坡道（14 级 2.5 cm 微台阶）+ 5 级 0.11 m 台阶（总高 0.55 m）+ 高障碍块」场景；`maps/demo_terrain.yaml/.pgm/.3d.npz` 由 `scripts/make_terrain_map.py` 生成。`Map3D` 计算高度/坡度/台阶高/上方净高（拱门净高约 0.95 m → 可通行；矮横梁/墙面被遮挡），分类 平地/坡面/障碍/台阶；`Navigator` 在该 2.5D 可通行栅格上规划（默认约束：坡度 ≤ 30°、台阶 ≤ 0.16 m、净高 ≥ 0.55 m），并在 `path3d` 中携带每个路径点的 z；控制器按坡度自动减速；建图模式在 terrain 场景用 3D 扫描结果反推 2D 可通行栅格。实测仿真真狗可沿该规划路线穿过拱门到达东侧（约 10 s 到达，误差 0.21 m），到坡道顶/台阶顶会生成 z 上升到 0.30 / 0.55 m 的 3D 路径 |
| **导航平滑**（连续曲率控制） | ✅ 仿真 + 真机后端已实现 | A* 路径经 Chaikin 圆角平滑并按 8 cm 重采样（每步校验不进入障碍）；中等航向误差改为连续比例转向 + 速度平滑衰减，只有大角度（>0.95 rad）才原地转向；接近目标减速不再触发真机 `min_linear` 抬速；真机后端把 0.8 s 单段速度块改为块内多段平滑过渡序列（减少拐弯/直行顿挫） |
| **S1** 单页网页：控制 + 标定在同一页，局域网访问，实时显示狗位姿 | ✅ 仿真 + 真机 | 一个页面 `/`：顶栏切换「导航模式 / 标定模式 / 建图模式」；服务默认监听 `0.0.0.0:8765`，同一局域网的电脑用浏览器即可访问（真机走有线 `192.168.1.20` 或 WiFi）；`/annotate` 自动跳回主页 |
| **S2** 地图任意选点 →「前往」+ 循环巡检队列 | ✅ 仿真完成 | 导航模式下点击地图任意安全位置或标定点 → A* 规划 → 四足闭环行走 → 到点停稳（误差约 0.22 m），支持「立即停止」、动态障碍绕行/停车等待、预测式安全防护；右侧「循环巡检队列」可勾选/按顺序加入多个标定点（允许重复），勾上「循环执行」后到末尾自动回到第一个继续，直到「立即停止」，并显示当前第几个 / 已完成段数 / 第几轮（按旧仓库多目标队列循环模式实现） |
| **S3** 动态障碍红点 + 深度相机视野扇形 | ✅ 仿真完成 | 移动障碍物（人形圆柱）在场景中走动；仿真深度相机按 86° FOV / 4 m 做射线扫描，只把「不属于静态地图的物体」跟踪成红点；离开视野约 0.8 s 后消失；网页画出随狗朝向转动的扇形 |
| **避障与安全防护**（参考旧仓库思路移植） | ✅ 仿真完成（真机有基本限幅/看门狗） | ① 影子 rollout 安全防护 `QuadrupedSafetyGuard`（源自旧仓库 `RolloutSafetyGuard`）：把真实 MuJoCo 状态复制到影子 `MjData`，连同 PD 与 ONNX 策略试跑 10 个控制步（0.2 s），若撞静态/动态几何、净距 < 0.13 m（与 0.17 m 膨胀带配套）、机身过低或出界就依次降速 65%→40%→20%→原地转向→停车；② 动态障碍不再只是停等：挡路时用 A* 在障碍周围画出临时禁行圆绕行，绕不过或贴近 < 0.78 m 才停车等待，障碍离开后自动回到原路线；③ 真机侧：速度限幅、0.6 s 指令超时看门狗、0.8 s 速度分块、只读模式与默认关闭自动前往 |
| **标定工具**（按旧仓库 `annotate_waypoints.py` 完整移植） | ✅ 仿真完成 | 膨胀禁区粉色图层 + 世界网格；点击顺序加点、安全格吸附（`snap_radius=0.12`）；每步 A* 连通 + 闭环校验并画出 A* 路径；自动分类 `start / turn / pass`（默认转角阈值 30°）、显示转角与净距；标签唯一性校验；撤销(Z)/清空(C)/保存(S) 快捷键；保存写入 YAML + `.audit.json` 并锁定草稿，可「重新载入已保存」继续编辑 |
| **手动建图（建图模式）**（按旧仓库 Gazebo 建图流程在本项目内重写） | ✅ 仿真 + 真机 | 顶栏「建图模式」：WASD/方向键（或屏幕方向按钮）手动遥控四足，Q/E 横移、空格急停；仿真用机器人顶部虚拟 360° 激光（181 线/6 m/8 Hz），真机用 MID-360 雷达 360 格扫描，按 log-odds 累积成占据栅格（空闲/障碍/未知，动态行人按透明忽略，机身足迹扫为空闲）；网页实时显示增量地图、轨迹与覆盖率；保存为 ROS 格式 `maps/<name>.pgm/.yaml` 后**立即热切换为当前地图**（无需重启，标定/导航直接可用），下次启动也可加 `--map maps/<name>.yaml` 载入 |
| 历史资料：真狗探测脚本 | 🗂 仅作参考 | `scripts/probe/`：早期只读探测高层 SDK 位姿、DDS 深度与 MID-360 的脚本与记录；现已被 `run_real.py` + `real_sensor_bridge.py` 取代 |
| **实机模式**（`scripts/run_real.py` + `patrol/real_backend.py`） | ✅ 已在真机验证 | 只使用官方本体 SDK `dobot_quad`（gRPC `192.168.5.2:50051`）：`get_state()` 读位姿、`velocity_sequence` 分块下发速度；**不使用**官方导航服务(50052)/官方地图/FAST-LIO。我们自己的网页、标定、A*、导航全部复用。`--read-only` 只读位姿；自动前往默认关闭（`--allow-goto` 才开，保存地图热切换后自动解锁）；实测标定后修复了网页遥控「只偏不走」（默认 `--speed 0.35 --speed-ratio 70`，0.8 s 分块，最小线速度 0.30，自动确保 WALK） |
| 真机 3D 点云建图（`/api/sensor/cloud`） | ✅ 代码完成，待上机验证 | 雷达桥 `real_sensor_bridge.py` 除 360 格 2D 扫描外，还把点云按 8 cm 体素抽稀（含地面点，约 3 Hz、≤6000 点/帧）POST 到 `/api/sensor/cloud`；`run_real.py` 用 `RealQuadruped.cloud_to_world()`（x/y 相对位置、相对 yaw、原始 roll/pitch、开机地面 z 归零）转到世界系并累积到 `MappingSession.map3d`；建图模式网页切「3D 点云」实时可见，保存地图同时写 `maps/<name>.3d.npz`，热切换一起加载。真机 2D 地图/红点链路不变 |
| 真机激光建图 + 红点 + 热切换 | ✅ 已在真机验证 | `scripts/real_sensor_bridge.py` 把 MID-360 自定义点云（`custom_msg/msg/LivoxPointcloud`）投影为 360 格扫描 → 自有 `MappingSession.integrate_scan()` 建图（真机实测 136 帧 18.7% → 33.2%、空闲 18.94 m²、914 障碍格）→ 保存后立即热切换；`ScanPerception` 只在已有地图的已知空闲区内部检测动态障碍红点（无图/未知区域不出红点，编号恒为 `1..N`） |

## 快速开始

环境：Windows / Linux 均可，Python 3.11（建议独立 venv）。

```bash
# 1. 安装依赖
python -m venv .venv && .venv/Scripts/activate      # Linux: source .venv/bin/activate
pip install -r requirements.txt                      # 或 uv pip install -r requirements.txt

# 2. 生成示例地图（已随仓库提交，可跳过；改了 arena.py 才需要重跑）
python scripts/make_demo_map.py

# 3. 启动仿真 + 网页服务（默认 0.0.0.0:8765，按真实时间运行）
python scripts/run_server.py
#    启动后终端会打印本机 / 局域网地址，例如：
#    http://192.168.x.x:8765/   （控制 + 标定同一个页面）

# 3D 地形场景（拱门 / 坡道 / 台阶，2.5D 地形感知规划）
python scripts/run_server.py --scene terrain
#    地图由 scripts/make_terrain_map.py 生成：maps/demo_terrain.yaml/.pgm/.3d.npz（已随仓库提交）

# 可选参数
python scripts/run_server.py --port 8765 --viewer        # 同时打开 MuJoCo 窗口
python scripts/run_server.py --fast --duration 30        # 不按墙钟限速（跑批测试用）
python scripts/run_server.py --host 127.0.0.1            # 仅本机访问
```

另一台电脑（同一局域网）直接打开 `http://<主机IP>:8765/`，**所有功能都在这一页上**，用右上角切换「导航模式 / 标定模式 / 建图模式」：

- **导航模式（默认）**：地图上显示机械狗位姿箭头、深度相机视野扇形、动态障碍红点（带 `#ID` 和淡出）、按类型着色的过程点（起点绿 / 转弯橙 / 过程点蓝）、A* 路径预览；点击地图选点 → 紫色候选圈 →「前往此处」；右侧有导航状态、标定点「前往」按钮、任务日志、红色「立即停止」。
- **标定模式**：点地图按顺序添加过程点（与旧 `annotate_waypoints.py` 一致：安全区点吸附到本格中心，不安全处点只在 0.12 m 内吸附安全格，过远拒绝；立即做 A* 相邻段与闭环校验；自动算 `start / turn / pass`、转角、净距）。
  - 右侧表格：点名、可编辑标签（唯一性校验）、类型、坐标、转角、净距、「前往」；A* 校验表列出每段连通的路径长度与点数。
  - 按钮 / 快捷键：撤销上一点 `Z/Backspace`、清空 `C`、校验并保存 `S`、重新载入已保存。
  - 保存写入 `maps/waypoints.yaml`（含 `kind / turn_deg / clearance_m / label`）并生成 `maps/waypoints.audit.json`；保存后草稿锁定，点「重新载入已保存」可继续改。机器人仿真一直在运行，标定模式下同样能看到实时位姿、红点与扇形。
- **建图模式**：手动遥控四足在场地里走一圈，实时生成占据栅格地图（白=空闲、深=障碍、灰=未知），右侧显示已知覆盖率/空闲面积/障碍栅格/扫描帧/轨迹长度。
  - 键盘：`W/↑` 前进、`S/↓` 后退、`A/←` 左转、`D/→` 右转、`Q/E` 左右横移、`空格` 急停；也可以按住屏幕方向按钮（松手或失焦自动停，服务端 0.6 s 看门狗兜底，所有遥控指令同样过影子 rollout 安全防护）。
  - 点「保存地图」写出 `maps/<名字>.pgm/.yaml`，并**立即热切换为当前地图**：不用重启，切到标定/导航模式（或其他已打开的浏览器标签页）直接就是这张新图，自动前往也随即解锁；标定草稿会按新图重新校验（旧点不适用时清空并提示）。「清空重建」可重来。

> 网页轮询 `/api/state`（约 8 Hz），标定操作走 `/api/annotate/*`；局域网内**没有登录鉴权**，请在可信网络使用。

## 仿真怎么工作

```
              ┌─────────────── 仿真主循环（scripts/run_server.py）───────────────┐
  移动障碍物 → │ 孪生脚本轨迹 → mocap 圆柱 → MuJoCo 200 Hz 物理（官方四足模型）      │
              │        ↓ 50 Hz ONNX 速度策略：cmd(vx, vy, yaw_rate) → 12 关节 PD  │
              │        ↓ 12.5 Hz 深度相机射线感知 → 聚类 → 最近邻跟踪 → 红点         │
              │ 导航器（A* + 纯追踪 + 障碍停车）→ 速度指令                          │
              └───────────────────────────┬──────────────────────────────────────┘
                                          │ 共享状态（RLock）
                                  HTTP 服务线程 0.0.0.0:8765
                         单页：导航模式 / 标定模式 / 建图模式
```

### 四足机器人（`patrol/robot.py`）

- 模型：`assets/dobot_quad/dobot_quad.xml` + 5 个 STL 网格（官方 Dobot 四足 URDF 对应的 MuJoCo 模型，仅把 `meshdir` 改为 `meshes/` 以匹配本仓库目录）。
- 行走：官方 ONNX 速度跟踪策略（`assets/dobot_quad/policy_1.onnx`，48 维观测 / 12 维动作，50 Hz 推理 + 200 Hz PD），本质上是一个**全向速度控制器**：
  - 前进 `vx`、侧移 `vy`、原地转向 `yaw_rate` 都能跟踪；
  - 速度指令有 `0.2 m/s` 死区（来自官方部署配置），`|yaw_rate| < 0.25` 几乎不转、`0.6 rad/s` 约转 0.55 rad/s（已实测标定，写在 `patrol/navigator.py`）；
  - 从静止起步、停止时站姿稳定在 `z ≈ 0.39 m`。
- 场景：`patrol/scene.py` 在运行时把 `patrol/arena.py` 里的外墙/隔墙/柱子/桌子（静态，进地图）和 2 个移动障碍物（mocap 圆柱，不进地图）注入到机器人 XML 生成 `assets/dobot_quad/runtime_scene.xml`（不入库）。
- 机器人重置位姿、`camera_pose()`、与静态/动态障碍接触检测都有接口，便于写测试。

### 地图与导航（`patrol/gridmap.py` / `patrol/waypoints.py` / `patrol/navigator.py`）

- 地图采用 ROS `map_server` 的 `PGM + YAML` 约定（`maps/demo_map.pgm|yaml`，0.05 m/格，160×160，8 m×8 m），可直接替换成真狗建图产出的栅格图。
- 机器人半径 0.15 m + 额外余量 0.02 m 做障碍膨胀（膨胀禁区 0.17 m）；`A*` 8 邻域且禁止切角，视线压缩；航点校验包含「点必须安全 + 相邻段 A* 可达 + 首尾闭环」。
- 导航：纯追踪（0.45 m 前视）；航向误差大时原地转向，否则边走边修正；距目标 0.7 m 内减速；距目标 0.22 m 判定到达；偏出安全区自动重规划（最多 4 次）；超时 150 s 失败。
- 动态障碍处理（`Navigator.update`）：
  - 最近障碍 `< 0.78 m`（硬停距离）→ 立即停车等待并记任务日志；障碍离开后继续；
  - 障碍在剩余路径 `0.72 m` 以内但还够远 → 以每个障碍为中心生成半径 `0.78 m` 的临时禁行圆（`OccupancyMap.astar(..., avoid=[(x,y,r)])`，LOS 压缩同样用带禁行圆的掩码校验），A* 重新规划绕行路径并跟着走；行驶中每 0.7 s 或障碍位置明显变化时重算；状态 `avoiding`，网页显示「动态绕行中」；
  - 绕不出路径（如目标被挡住/走廊被堵）→ 回到停车等待，每 0.7 s 重试；
  - 障碍不再挡路 → 自动规划回原路线，状态回到 `running`；
  - 所有速度指令都先过预测式安全防护（见下节），`guard_events` 记录每条任务中防护介入的「连续段」次数。
- 参考旧仓库后未直接照搬的部分：旧 `planning/DWA.py` 是给差速车 `(v, w)` 用的速度采样器，而本项目的四足策略已原生跟踪全向速度指令，用「A* 临时禁行圆绕行 + 影子 rollout 防护」更贴合当前控制接口，也已在测试里量化验证。

### 预测式安全防护（`patrol/safety.py`，源自旧仓库 `RolloutSafetyGuard`）

- `QuadrupedSafetyGuard(robot, omap, horizon_steps=10, min_clearance=0.13, min_height=0.20)`：
  - 每个控制周期把真实 `MjData` 用 `mj_copyData` 复制到影子数据，保存真实策略的 `action / target_mj / counter`；
  - 影子中按与真实机器人完全一致的循环推进：`decimation=4` 个 5 ms 物理步（PD 力矩）+ 一次 ONNX 策略推理，共 `horizon_steps` 个控制步（0.2 s）；
  - 任一物理子步出现以下情况判为不安全：与 `arena_*` / `dyn_*` 几何接触、机身 `z < 0.20 m`、位置净距 `< 0.13 m`；
  - 期望指令不安全时按阶梯回退：平移 ×0.65 / ×0.40 / ×0.20（保持转向）→ 原地转向 `(0,0,wz)` → 停车 `(0,0,0)`，返回第一个安全候选；`events` 按「连续介入段」计数，不按 tick 膨胀；
  - 实测开销：正常巡航约 76× 实时，贴着墙被连续拦截时约 11.7× 实时（实时服务只需 1×）。`scripts/run_server.py --no-guard` 可关闭对比。

### 动态障碍与深度相机视野（`patrol/perception.py`）

- 两个 mocap 圆柱（半径 0.18 m、高 1.2 m）按 `arena.py` 里的往返轨迹行走（速度 0.30–0.35 m/s）。
- 感知：从机头深度相机安装点（车体前方 0.33 m、高约 0.44 m）在水平面内发射 81 条射线（86° FOV、量程 4 m），使用 MuJoCo `mj_ray`：
  - 命中静态墙体/柱子/机器人自身 → 忽略（它们是地图里已有的）；
  - 命中动态圆柱 → 按物体聚合，用「最近回波距离 + 估计半径」估计地面中心；
  - 最近邻关联跟踪 ID（EMA 平滑），未再看到的轨迹在 `OBSTACLE_MEMORY_S=0.8 s` 后删除；0.12 s 后在网页上变淡/虚线，表示即将消失。
- 视野扇形：以相机实际位置为顶点、朝向为轴、86° 张角、4 m 半径的半透明扇形，随狗的位置与朝向实时变化。
- 说明：这是**几何射线**模拟的「理想深度相机」，没有噪声和误检；真机接深度图后只需替换感知源，`obstacles[]` / `fov` 协议与网页不变。

### 标定会话（`patrol/annotation.py`）

把旧仓库 `scripts/annotate_waypoints.py` 的 `AnnotationState` 完整移植到新项目，并在服务端作为唯一草稿状态：

- 4 态显示图层：空闲 / 占用 / 未知 / 安全膨胀禁区（半径 0.15 m + 余量 0.02 m，由 `/api/map` 下发原始栅格字节，前端按旧配色渲染并叠加 1 m 网格与刻度）。
- 吸附规则：点在安全格 → 吸附到本格中心；点在占用/未知/膨胀区 → 仅在 `snap_radius`（0.12 m）内找最近安全格（同距取净距更大者），否则拒绝并提示。
- 每次添加都校验「上一点 → 新点」与「新点 → 起点（loop 闭环）」的 A*；不通过则回滚并返回原文提示。
- 点类型：第 1 点 `start`；其余按相邻段夹角（loop 时末点也看向起点）与 `turn_threshold_deg=30°` 判 `turn / pass`，并记录 `turn_deg` 与 `clearance_m`。
- 标签：空/控制字符/超过 32 字符拒绝；与所有点名、标签不区分大小写唯一。
- 保存：≥2 点、全部安全、全部连通才写入 `maps/waypoints.yaml`（`frame_id / loop / turn_threshold_deg / waypoints`）与 `maps/waypoints.audit.json`（含每条 A* 路径），保存后草稿锁定；`reload` 重新载入已保存文件并解锁。
- 每次成功的标定修改都会同步到 `PatrolRuntime.store`，所以右侧「前往」、导航 `/api/goto_waypoint` 与 `/api/state` 的 `waypoints` 立即生效。

### 手动建图（`patrol/mapping.py`）

- 交互与旧仓库的「Gazebo + slam_toolbox + teleop_twist_keyboard + map_saver」流程一致，但**不依赖 ROS/Gazebo**，直接在 MuJoCo 场景里做：网页手动遥控 → 机器人位姿 + 虚拟激光扫描 → 在线占据栅格 → 保存 ROS `map_server` 格式 `pgm+yaml`。
- 感知模型：车体中心上方 0.55 m 的虚拟 2D 激光（181 线、360°、量程 6 m、最小 0.22 m），只把 `arena_*` 静态几何计入障碍；命中的动态行人按透明跳过继续打到后面的墙（等价 SLAM 前端滤掉移动物体）；每次扫描还把机身足迹半径 0.38 m 扫为空闲。
- 栅格更新：标准 log-odds（命中 +0.85、穿越 −0.35、上限 ±4，`occ > 0.35` 判占据；未命中过为未知；其余已扫为自由）。尺寸与 demo 地图一致：160×160 @ 0.05 m，origin (-4,-4)。
- 网页实时显示：`/api/mapping/state` 返回覆盖率统计、轨迹与 base64 PNG 地图；建图模式下画布切到增量地图并画轨迹。遥控指令通过 `/api/teleop` 以 150 ms 心跳发送，服务端 0.6 s 无更新自动停车，且先经过 `QuadrupedSafetyGuard`。
- 保存：`POST /api/mapping/save {name}` 写 `maps/<name>.pgm/.yaml`（文件名白名单 `[A-Za-z0-9_-]`）；空图/非法名拒绝。保存成功后服务端立刻 `reload_map()` 热切换：`PatrolRuntime.omap` / `AnnotationSession` / `Navigator`（`rebind_map`，同时解锁自动前往）全部切到新栅格，`map_version` 自增并通过 `/api/map`、`/api/state` 通知前端重建画布，无需重启。
- 已知边界：位姿直接取 MuJoCo 真值，没有里程计漂移/回环检测（仿真足够；真狗需要位姿来源）；建图只支持同一块 8 m×8 m 场地范围；不支持从已有地图继续增量更新。

### 真机传感器链路（ROS2 雷达驱动 → 我们自己的建图/红点）

这台机器人的传感器（Livox MID-360 点云 5.3 Hz、RealSense 435i 深度/RGB）是 **ROS2 Humble 话题**（`/livox_Lidar_node/xyz/pointcloud`、`/camera/camera2/image_depth` 等），SDK 文档里的 `rt/camera/...` DDS 话题在当前镜像上没有发布者（`cyclonedds ps` 为 0）。我们自己实现了一条传感器桥：

1. `scripts/real_sensor_bridge.py`（系统 python3 + ROS2，只读原始雷达点云）：PointCloud2 → 按机器人静态 TF `base_link→laser_link`（x=0.08418, y=0.0005, z=0.17608, roll=-0.34907, pitch=0, yaw=-1.5708）转到 base_link；按高度带（地面之上 0.20~1.4 m，抬高下限避免机身俯仰/晃动把地面回波漏进来产生噪点和假障碍）滤掉地面，投影成 **360 格（1°）2D 距离扫描**（每格取最近点，8 m 上限）→ `POST /api/sensor/scan`。
2. `patrol/mapping.py::MappingSession.integrate_scan()`：用我们自己的 log-odds 占据栅格消化真实扫描（同一套 `MappingSession`、同一套保存 PGM/YAML 与网页显示）；
3. `patrol/real_sensors.py::ScanPerception`：扫描端点靠近地图已占用格（容差 `map_tol_m=0.35 m`，兼容建图噪点/散点）→ 静态墙/家具忽略；**只有落在已有地图「已知空闲格且距未知边界 ≥0.15 m」里的端点**、且所在簇至少 2 个角度格、且连续 `min_hits=3` 帧（约 0.5 s）都能看到，才会被聚类 + 最近邻跟踪成我们自己的红点（0.8 s 未再看到消失），显示编号始终为 `1..N`，协议与仿真感知一致。空白地图（还没建图）或未知区域里**不会出红点**——红点只表示「在已有地图的基础上持续存在的、不属于静态地图的东西」。保存新地图后 `ScanPerception` 会按新图重建。

真机运行步骤（两个 SSH 标签页）：
```bash
# 标签页 1：我们自己的服务（真机模式）
cd ~/explorer-patrol-linux/explorer-patrol
~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only   # 或去掉 --read-only 低速遥控

# 标签页 2：雷达桥（系统 python3 + ROS2 环境）
source /opt/ros/humble/setup.bash
source ~/robot_controller_release/ros2_packages/setup.bash
/usr/bin/python3 ~/explorer-patrol-linux/explorer-patrol/scripts/real_sensor_bridge.py \
    --url http://127.0.0.1:8765/api/sensor/scan
# 先看桥是否收到点云/扫描格数：可加 --dry-run 只打印统计不发 HTTP
```
流程：`run_real.py` 不传 `--map` 启动空白未知地图 → 网页切「建图模式」手动低速遥控（或用物理遥控器）走一圈（我们的栅格实时增长；图还是空白/未知时不出红点，已知空闲区里出现非地图物体才会出红点）→ 点「保存地图」写 `maps/<name>.pgm/.yaml` 并**立即热切换**（无需重启，自动前往解锁）→ 切到标定模式在自建图上标点 → 切到导航模式/循环巡检。下次启动可加 `--map maps/<name>.yaml` 直接载入。

### 网页与接口（`patrol/server.py`、`web/`）

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 单页（导航模式 + 标定模式） |
| GET | `/annotate` | 302 跳转到 `/`（兼容旧链接） |
| GET | `/api/map` | 地图元数据 + 原始栅格（`occ_b64`：0 空闲/1 占用/2 未知；`inflated_b64`：膨胀禁区）+ 相机/吸附/阈值参数 + `map_version` / `map_name`（热切换后自增，前端据此自动刷新） |
| GET | `/api/state` | 位姿、速度、`obstacles[]`、`fov`、`nav`、`waypoints`、`map_version`、`map_name` |
| GET | `/api/annotate/state` | 当前标定草稿：`waypoints[]`、`legs[]`（含 A* 路径）、`total_length_m`、`saved` 等 |
| GET | `/api/mapping/state` | 建图统计（覆盖率、空闲面积、障碍栅格、扫描帧、轨迹、3D 点云统计）+ base64 PNG 地图 |
| GET | `/api/map3d` | 3D 点云 base64（`cloud_b64`）、2.5D 高度图（`height_b64`）、坡度/地形分类（`slope_b64`/`class_b64`）、`stats` 与 `map_version`；建图模式返回实时累积的 3D 地图 |
| POST | `/api/mode {mode}` | 切换服务端模式 `nav / annotate / mapping`（离开 mapping 清除遥控） |
| POST | `/api/teleop {vx,vy,wz}` | 建图模式手动遥控（0.6 s 看门狗；仅 mapping 模式允许；全零即停） |
| POST | `/api/mapping/save {name}` / `clear` | 保存 `maps/<name>.pgm/.yaml` 并热切换为新地图（返回 `map_version / map_name`）/ 清空当前建图 |
| POST | `/api/sensor/scan {ranges,angle_min,angle_increment,range_max}` | 真机雷达桥提交 360 格 2D 扫描（null=无回波），供真机建图与红点感知消费 |
| POST/GET | `/api/sensor/cloud` | 真机雷达桥提交 3D 点云（`points_b64` = base_link 坐标系 float32 N×3 的 base64，或 `points` JSON 数组；`frame/source`）；GET 返回最近一帧的点数与序号。`run_real.py` 转世界系后喂给 `Map3D` |
| POST | `/api/goto_point {x,y}` | 前往地图任意点 |
| POST | `/api/goto_waypoint {name}` | 前往已标定点（点名或标签均可） |
| POST | `/api/mission {names:[...], loop:bool}` | 提交巡检队列（按顺序逐点前往；`loop=true` 循环执行直到 `/api/stop`；点名为点名或标签，可重复） |
| POST | `/api/stop` | 立即停止 |
| POST | `/api/annotate/add {x,y,z?,yaw?}` | 添加过程点（吸附 + A* 校验；z 不传时取 3D 高度图地面高度；失败返回 400/409 与完整草稿） |
| POST | `/api/annotate/set_label {name,label}` | 修改标签（唯一性校验；锁定后 409） |
| POST | `/api/annotate/set_pose {name,z?,yaw?}` | 修改过程点的 z / yaw（标定锁定后 409） |
| POST | `/api/annotate/capture` | 采当前位姿：把机械狗当前 (x, y, z, yaw) 保存为新过程点（z 取高度图地面高度） |
| POST | `/api/annotate/undo` / `clear` | 撤销上一点 / 清空草稿（锁定后 409） |
| POST | `/api/annotate/save` / `reload` | 校验并保存（写 YAML + 审计 JSON 并锁定）/ 重新载入已保存并解锁 |
| POST | `/api/shutdown` | 停止服务 |

## 真机模式（在机械狗 Ubuntu 上运行本项目）

前置：机械狗 Orin 上的 Ubuntu（`robot@192.168.1.20`，Python 3.10 aarch64）已经自带 `/opt/ros/humble` 与官方 `~/wrc_sdk`（其中有本体 SDK `dobot_quad` 的 venv）。**我们不调用官方 `dobot_nav` / 50052 / `~/maps`**，只把 `~/wrc_sdk/venv` 当作「能 import `dobot_quad` 的 Python 环境」。

```bash
# 1) 给 SDK venv 离线补一个 numpy（从狗上已有的 vision wheels 安装；项目不再依赖 scipy/mujoco）
~/wrc_sdk/venv/bin/python3 -m pip install --no-index --find-links ~/explorer-vision/wheels numpy==1.26.4
~/wrc_sdk/venv/bin/python3 -c "import numpy, grpc, dobot_quad, yaml; print('deps ok', numpy.__version__)"

# 2) 把本项目放到狗上（比如 ~/explorer-patrol-linux/explorer-patrol），Windows 端传文件：
#    scp explorer-patrol-linux.zip robot@192.168.1.20:~/
#    unzip -o explorer-patrol-linux.zip -d ~/explorer-patrol-linux

# 3) 先只读运行（只显示位姿/状态，绝不下发运动指令）；不传 --map 时从空白未知地图启动，
#    不会加载仿真 demo_map（真实环境必须先建图；保存后会自动热切换，无需重启；
#    下次启动也可用 --map maps/<name>.yaml 直接载入上次保存的图）
cd ~/explorer-patrol-linux/explorer-patrol
~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only
#    Windows 浏览器打开 http://192.168.1.20:8765/ ，能看到机械狗位姿箭头与状态

# 4) 低速运动（先确认狗在 WALK 站稳、周围 2 m 空旷、遥控器 LT+B 就绪）
#    实测 vx=0.25/ratio=40 几乎不动，0.35/60 约 0.12 m/s，0.5/80 约 0.26 m/s
~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --speed 0.35 --speed-ratio 70
#    在网页「建图模式」里用 WASD / 方向按钮点动（同样 0.6 s 看门狗，松手即停）
```

说明：
- `patrol/real_backend.py::RealQuadruped` 启动时把 SDK 初始 `pos_body/ori_body` 归零到我们地图原点；后台线程约 10 Hz 读 `get_state()`，把最新速度指令按 0.8 s 的 `velocity_sequence(..., stand_down_after=False)` 分块下发；运动前若状态不是 WALK 会先调用 `walk()`；RL 步态对很小的速度指令只做重心偏移不迈步，所以非零平移指令会被抬到下限 `min_linear=0.30 m/s`（保持方向）；默认 `speed_ratio=70`；命令超过 0.6 s 未更新就发零速度块原地站立；速度限幅 vx ±0.35 m/s、vy ±0.30 m/s、wz ±0.6 rad/s。
- `Navigator(real_units=True)` 直接用物理单位（m/s、rad/s）下指令；`goto_enabled=False` 时所有「前往」请求直接拒绝并提示（因为当前加载的地图必须先和真实场地一致）。
- 真机建图与红点已接入 MID-360 雷达：`scripts/real_sensor_bridge.py` 把 360 格 2D 扫描 POST 到 `/api/sensor/scan`，`run_real.py` 在建图模式下喂给 `MappingSession.integrate_scan()`，同时喂给 `ScanPerception` 检测红点；保存地图后自动热切换并重建感知器。桥同时把 3D 点云（base_link 系，8 cm 体素抽稀，含地面）POST 到 `/api/sensor/cloud`，`run_real.py` 用 `RealQuadruped.cloud_to_world()`（含 roll/pitch 姿态与开机地面 z 归零）转换后喂给 `MappingSession.map3d`，保存时写 `maps/<name>.3d.npz`。**RealSense 深度相机（`/camera/camera2/image_depth`）尚未接入真机红点感知**，目前真机红点仅依赖激光扫描差分。
- 真机模式只依赖 `numpy / PyYAML / grpcio / dobot_quad`，不会 import `mujoco / onnxruntime / scipy`（`gridmap` 在无 scipy 时自动用内置 Dijkstra 距离变换）。详细真机环境、启动命令、拔网线/WiFi 流程、速度标定与排障见 [`docs/HANDOVER.md`](docs/HANDOVER.md)。

## 自动测试

```bash
python -m pytest -q tests
# 84 passed —— 覆盖：地图读写/坐标换算/膨胀/A*/临时禁行圆绕行/路径圆角平滑/校验/无 scipy 距离变换回退、
# 标定会话（吸附/转角分类/撤销清空/保存格式与审计/锁定与重载/标签冲突）、
# 手动建图（单帧扫图/动态障碍透明/多帧成图并保存重载/A* 可用/清空/保存校验）、
# 真机传感器（雷达点云→2D扫描条带/安装TF/PointCloud2 解析/真实扫描建图保存/扫描红点跟踪消失）、
# 深度感知检测/跟踪/遮挡/离开视野淡出消失、导航状态机/动态障碍绕行与停车/到达/立即停止/
# 巡检队列顺序执行/循环巡检按轮计数与停止/真机禁用自动前往、影子 rollout 安全防护（安全放行/
# 危险降速停车/介入段计数）、带防护的仿真端到端绕墙进左房间 + 停车、真机后端（假 SDK：位姿归零/
# 速度限幅与看门狗/只读模式不发指令/真机单位导航）、单页 HTTP 全部接口（含建图/遥控/巡检/扫描）。
```

## 目录结构

```
explorer-patrol/
├─ README.md               项目总览与原理
├─ docs/
│  ├─ HANDOVER.md          交接 / 上手手册（环境、真机流程、代码地图、排障、TODO）
│  └─ images/              README 与文档用截图 / 架构图
├─ assets/dobot_quad/      官方四足 MuJoCo 模型 + STL + ONNX 策略 + 原始 yaml
├─ patrol/
│  ├─ arena.py             场地（静态墙/柱 + 动态障碍轨迹 + 起点 + 相机参数）
│  ├─ config.py            路径与常量
│  ├─ gridmap.py           PGM/YAML、膨胀、净距、A*(禁行圆)、视线压缩、路径平滑、吸附
│  ├─ map3d.py             3D 点云 + 2.5D 高度图/坡度/地形分类、npz 存取、MuJoCo 3D 射线
│  ├─ waypoints.py         标定点数据结构、标签规范化、WaypointStore
│  ├─ annotation.py        标定会话（旧 annotate_waypoints 完整逻辑）+ YAML/审计导出
│  ├─ scene.py             运行时 MuJoCo 场景拼装
│  ├─ robot.py             四足仿真 + ONNX 策略封装
│  ├─ perception.py        深度相机射线感知 + 红点跟踪/消失 + 视野扇形
│  ├─ mapping.py           手动建图会话：仿真虚拟激光 / 真实 2D 扫描 + log-odds 占据栅格 + 保存 pgm/yaml
│  ├─ real_sensors.py      真机传感器：MID-360 点云→2D 扫描 + 扫描红点感知（纯 numpy）
│  ├─ safety.py            影子 rollout 预测式安全防护（四足版 RolloutSafetyGuard）
│  ├─ real_backend.py      真机后端：dobot_quad 本体 SDK 读位姿 + 分块 velocity_sequence
│  ├─ navigator.py         任务状态机 + 纯追踪 + 动态绕行/停车 + 防护接入 + 真机单位/禁用前往
│  └─ server.py            HTTP 服务、PatrolRuntime、地图热切换 reload_map
├─ web/                    control.html（三模式单页 + 2D/3D 视图切换）/ common.js / view3d.js / style.css
│  └─ vendor/              three.min.js、OrbitControls.js（离线 3D 视图依赖）
├─ maps/                   demo_map.pgm|yaml、demo_terrain.pgm|yaml|3d.npz、waypoints.yaml（真机保存的地图也写这里）
├─ scripts/
│  ├─ make_demo_map.py
│  ├─ make_terrain_map.py  生成 3D 地形演示地图（坡道/台阶/拱门）
│  ├─ run_server.py        仿真模式（MuJoCo + ONNX，--scene flat|terrain）
│  ├─ run_real.py          真机模式（本体 SDK + 雷达扫描，无 MuJoCo）
│  ├─ real_sensor_bridge.py 真机雷达桥（ROS2 Livox 点云 → /api/sensor/scan，系统 python3）
│  └─ probe/               早期真狗探测脚本、清单、结果模板
└─ tests/                  84 个自动测试（仿真 / 假 SDK / 离线点云 / 3D 地形 / 真机 3D 点云）
```

## 已知限制与下一步

- 真机 3D 点云建图链路（桥 `/api/sensor/cloud` → `run_real.py` → `Map3D` → `.3d.npz`）代码已就绪并做了假 SDK / 接口单测，但**尚未在真机上实测**；上机后需核对点云方向、高度 z 参考面与 2D 地图是否对齐（可调 `RealQuadruped` 的 roll/pitch 约定与 `BASE_LINK_GROUND_Z`）。真机 2.5D 地形规划（坡度/台阶/净高约束）目前只在仿真验证；实机上下斜坡不需要特殊控制代码，机械狗直接前进即可，真机模式下也已关闭仿真用的坡度减速逻辑。
- 真机坡度/台阶阈值需按实机能力（Explorer 标称坡度 30~35°、越障约 16 cm）现场校核；仿真里穿越拱门已验证，实际爬坡/上台阶需实机验证。
- 真机定位目前只来自本体 SDK 里程计（`pos_body/ori_body`），没有扫描匹配 / 回环检测，长时间行走会漂移；建图范围固定 8 m×8 m（160×160 @0.05 m），不支持在已有地图上增量延伸。
- 真机红点只依赖 MID-360 二维扫描与地图差分，缺少高度与语义信息；RealSense 435i 深度相机（`/camera/camera2/image_depth`）尚未接入；低矮、透明、严重遮挡物体的检出能力有限。
- 真机未启用影子 rollout 防护（`guard=None`），安全依靠只读默认、`goto` 默认关闭、速度限幅、0.6 s 看门狗、0.8 s 分块与物理遥控器急停；`velocity_sequence` 为阻塞调用，紧急停止需用物理遥控器。
- 仿真感知用几何射线模拟理想深度相机，没有噪声与误检；动态避障是「当前障碍位置画禁行圆 A* 绕行 + 近距停车等待 + 影子 rollout 兜底」，暂未做对未来轨迹的预测。
- 标定遵循旧 `annotate_waypoints.py` 的顺序追加模型（撤销/清空/重载）；不支持把点插到序列中间、拖拽排序或拖动改位置；巡检队列运行中不支持插入新点。
- 真机服务需手动 nohup 启动（无 systemd 自启）；网页无登录鉴权（仅限可信局域网）；WiFi 为临时配置，用完应在狗上删除本机保存的连接配置。真机地图散点尚未做形态学清理。
- 真机模式：不传 `--map` 时用空白未知地图启动（**不会**默认加载仿真 demo_map），未知环境必须先建图；保存地图后立即热切换并自动解锁自动前往；`RealQuadruped` 假定 `velocity_sequence` 为阻塞调用（已核对本机 SDK `execute` 为流式阻塞到 `is_final`，成立）。
- 仿真速度标定基于官方 ONNX 策略在当前模型上的实测，换策略/换模型需要重新标定 `patrol/navigator.py` 顶部常量；真机速度参数依据实测（见 `docs/HANDOVER.md` 第 3.5 节）不要随意降回低值。
- 更完整的限制清单与建议 TODO 见 [`docs/HANDOVER.md`](docs/HANDOVER.md) 第 9 节。

## 致谢与许可

- 四足模型 `dobot_quad.xml` / STL / `policy_1.onnx` / 默认参数来自越疆官方仓库 [`Dobot-Team/dobot_rover_simulation`](https://github.com/Dobot-Team/dobot_rover_simulation)（`dobot_rl_gym`，原仓库未附许可证文件，此处仅作教学/科研引用，请遵守原仓库要求）；相对原文件只修改了 `meshdir`。
- SDK 资料参考 [`Dobot-Team/dobot_quad_sdk`](https://github.com/Dobot-Team/dobot_quad_sdk)（MIT）。
- 硬件能力与手册页码依据《DOBOT Explorer 四足机器人用户手册 V1.2（2026-05-19）》。
