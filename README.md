# explorer-patrol

DOBOT Explorer 四足机器人的**动态标点导航**项目（仿真 + 局域网网页）。

> 本项目是全新仓库。旧的 `wpc0323/embody-mujoco`（LIMO 四轮巡检）只作为思路参考，没有修改，也没有拷贝其代码。
> 四足模型与行走策略来自越疆官方仓库 `Dobot-Team/dobot_rover_simulation`（详见文末致谢）。

## 这个项目现在能做什么（S1–S3 仿真闭环）

| 功能 | 状态 | 说明 |
|---|---|---|
| **S1** 局域网标定页 + 控制页，实时显示狗位姿 | ✅ 仿真完成 | 新网页，两个页面：`/annotate` 标定、`/` 控制；服务默认监听 `0.0.0.0:8765`，同一局域网的电脑用浏览器即可访问 |
| **S2** 地图任意选点 →「前往」 | ✅ 仿真完成 | 点击地图任意安全位置或标定点 → A* 规划 → 四足闭环行走 → 到点停稳（误差约 0.22 m），支持「立即停止」、动态障碍停车等待 |
| **S3** 动态障碍红点 + 深度相机视野扇形 | ✅ 仿真完成 | 移动障碍物（人形圆柱）在场景中走动；仿真深度相机按 86° FOV / 4 m 做射线扫描，只把「不属于静态地图的物体」跟踪成红点；离开视野约 0.8 s 后消失；网页画出随狗朝向转动的扇形 |
| **S5 前哨** 真狗探测包 | ✅ 脚本/清单就绪，待上机 | `scripts/probe/`：只读探测高层 SDK 位姿、低层 DDS 深度流、MID-360 取数路线 |
| 真狗适配（定位/导航/深度实车） | ⏳ 待探测结论 | 见 `scripts/probe/README.md` |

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
#    启动后终端会打印本机局域网地址，例如：
#    控制页 http://192.168.x.x:8765/
#    标定页 http://192.168.x.x:8765/annotate

# 可选参数
python scripts/run_server.py --port 8765 --viewer        # 同时打开 MuJoCo 窗口
python scripts/run_server.py --fast --duration 30        # 不按墙钟限速（跑批测试用）
python scripts/run_server.py --host 127.0.0.1            # 仅本机访问
```

另一台电脑（同一局域网）直接打开 `http://<主机IP>:8765/` 即可：

- **控制页 `/`**：地图、机械狗位姿箭头、深度相机视野扇形、动态障碍红点（带 `#ID` 和淡出）、标定点列表、点击地图选点（紫色候选圈）→「前往此处」、任务日志、红色「立即停止」。
- **标定页 `/annotate`**：点击地图新增标定点（服务端自动吸附安全格 + 校验 A* 连通性与闭环）、编辑标签/删除、保存到 `maps/waypoints.yaml`；保存后控制页立即生效。

> 网页只轮询 `/api/state`（约 8 Hz）；标定页与控制页是两个独立页面，共用同一份标定文件。局域网内**没有登录鉴权**，请在可信网络使用。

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
                              / 控制页    /annotate 标定页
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
- 机器人半径 0.38 m + 额外余量 0.05 m 做障碍膨胀；`A*` 8 邻域且禁止切角，视线压缩；航点校验包含「点必须安全 + 相邻段 A* 可达 + 首尾闭环」。
- 导航：纯追踪（0.45 m 前视）；航向误差大时原地转向，否则边走边修正；距目标 0.7 m 内减速；距目标 0.22 m 判定到达；偏出安全区自动重规划（最多 4 次）；动态障碍进入 0.85 m 内**停车等待**，离开后继续；超时 150 s 失败。

### 动态障碍与深度相机视野（`patrol/perception.py`）

- 两个 mocap 圆柱（半径 0.18 m、高 1.2 m）按 `arena.py` 里的往返轨迹行走（速度 0.30–0.35 m/s）。
- 感知：从机头深度相机安装点（车体前方 0.33 m、高约 0.44 m）在水平面内发射 81 条射线（86° FOV、量程 4 m），使用 MuJoCo `mj_ray`：
  - 命中静态墙体/柱子/机器人自身 → 忽略（它们是地图里已有的）；
  - 命中动态圆柱 → 按物体聚合，用「最近回波距离 + 估计半径」估计地面中心；
  - 最近邻关联跟踪 ID（EMA 平滑），未再看到的轨迹在 `OBSTACLE_MEMORY_S=0.8 s` 后删除；0.12 s 后在网页上变淡/虚线，表示即将消失。
- 视野扇形：以相机实际位置为顶点、朝向为轴、86° 张角、4 m 半径的半透明扇形，随狗的位置与朝向实时变化。
- 说明：这是**几何射线**模拟的「理想深度相机」，没有噪声和误检；真机接深度图后只需替换感知源，`obstacles[]` / `fov` 协议与网页不变。

### 网页与接口（`patrol/server.py`、`web/`）

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/` | 控制页 |
| GET | `/annotate` | 标定页 |
| GET | `/api/map` / `/api/map.png` | 地图元数据/校验结果；PNG 栅格图（服务端纯 zlib 生成） |
| GET | `/api/state` | 位姿、速度、`obstacles[]`、`fov`、`nav`、`waypoints` |
| GET | `/api/annotate/data` | 标定页初始数据 |
| POST | `/api/goto_point {x,y}` | 前往地图任意点 |
| POST | `/api/goto_waypoint {name}` | 前往已标定点（点名或标签均可） |
| POST | `/api/stop` | 立即停止 |
| POST | `/api/annotate/add {x,y,label?}` | 新增标定点（吸附 + A* 校验，非法返回 400） |
| POST | `/api/annotate/update {name,label?,new_name?,x?,y?}` | 改标签/改名/微调位置 |
| POST | `/api/annotate/delete {name}` | 删除（校验失败会回滚） |
| POST | `/api/annotate/save` / `/api/annotate/reset` | 保存到 `maps/waypoints.yaml` / 恢复为已保存版本 |
| POST | `/api/shutdown` | 停止服务 |

## 自动测试

```bash
python -m pytest -q tests
# 27 passed —— 覆盖：地图读写/坐标换算/膨胀/A*/校验、标定增删改与回滚、
# 深度感知检测/跟踪/遮挡/离开视野淡出消失、导航状态机/障碍停车/到达/立即停止、
# 仿真端到端绕墙进左房间 + 停车、HTTP 全部接口。
```

## 目录结构

```
explorer-patrol/
├─ assets/dobot_quad/      官方四足 MuJoCo 模型 + STL + ONNX 策略 + 原始 yaml
├─ patrol/
│  ├─ arena.py             场地（静态墙/柱 + 动态障碍轨迹 + 起点 + 相机参数）
│  ├─ config.py            路径与常量
│  ├─ gridmap.py           PGM/YAML/PNG、膨胀、A*、视线压缩
│  ├─ waypoints.py         标定点存储与校验
│  ├─ scene.py             运行时 MuJoCo 场景拼装
│  ├─ robot.py             四足仿真 + ONNX 策略封装
│  ├─ perception.py        深度相机射线感知 + 红点跟踪/消失 + 视野扇形
│  ├─ navigator.py         任务状态机 + 纯追踪 + 停车等待 + 停止
│  └─ server.py            HTTP 服务与 API
├─ web/                    control.html / annotate.html / common.js / style.css
├─ maps/                   demo_map.pgm|yaml、waypoints.yaml
├─ scripts/
│  ├─ make_demo_map.py
│  ├─ run_server.py
│  └─ probe/               真狗探测脚本、清单、结果模板
└─ tests/
```

## 已知限制与下一步

- 这是**仿真**版本：真狗适配层（SDK 运动 / 位姿 / 深度流）尚未实现，等 `scripts/probe/` 的探测结论（位姿漂移、深度可用性、MID-360 能否从 LAN 取数）再定路线。
- 仿真感知用几何射线模拟理想深度相机，没有噪声、误检；真狗深度图需要标定 raw→米 与真实 FOV（`patrol/config.py` 改 `CAM_*` 即可）。
- 移动障碍物由脚本驱动、几何为 mocap 圆柱；S4 真机级动态避障（绕行/局部规划）尚未做，目前是「停车等待」策略。
- 标定期间新点会被立即校验；若想把点插到序列中间或调整顺序，目前只能删除后重加。
- 速度标定基于官方 ONNX 策略在当前模型上的实测，换策略/换模型需要重新标 `patrol/navigator.py` 顶部常量。

## 致谢与许可

- 四足模型 `dobot_quad.xml` / STL / `policy_1.onnx` / 默认参数来自越疆官方仓库 [`Dobot-Team/dobot_rover_simulation`](https://github.com/Dobot-Team/dobot_rover_simulation)（`dobot_rl_gym`，原仓库未附许可证文件，此处仅作教学/科研引用，请遵守原仓库要求）；相对原文件只修改了 `meshdir`。
- SDK 资料参考 [`Dobot-Team/dobot_quad_sdk`](https://github.com/Dobot-Team/dobot_quad_sdk)（MIT）。
- 硬件能力与手册页码依据《DOBOT Explorer 四足机器人用户手册 V1.2（2026-05-19）》。
