# Gazebo 全局节点 + DeepSeek 指令导航（迁移到 ROS2 GO2）设计

> 日期：2026-12-07
> 场景：`mp3d_8194nk5LbLH`（已通过 MP3D→Gazebo G1–G7 验收）
> 运行机：租赁服务器（ROS2 Humble + Gazebo Classic 11 + RTX 3090，无头 xvfb/llvmpipe）
> 本机只做编排与看结果；不跑 Gazebo（沿用既有约定，避免占用本机）

---

## 0 一句话

用**离线构建的场景级全局节点图**作为地图，用 **DeepSeek（多模态）** 在每一步从节点图中选下一个节点/转向/停止，先在一个**平面 probe 底盘**上把当前 Gazebo 场景的一条 R2R-CE 指令真正跑成功；再把同一个决策核接到 **ROS2 + GO2 外观（平面底盘）** 上，用同一世界、同一条指令完成“自然语言指令 → 机器人到目的地”的闭环。

---

## 1 意图与为什么

- 用户已有：MP3D→Gazebo 场景转换（G1–G7 通过）、R2R-CE episode 的 Gazebo 坐标、HSGM 的“全局节点图 + VLM 选 waypoint”思路、可用的 DeepSeek 端点。
- 用户要：**(1)** 在当前 Gazebo 场景里找到一条能成功导航的指令并留下证据；**(2)** 把导航方案迁到 ROS2 的 GO2 机器人导航，实现真实的、由指令驱动机器人到达目的地。
- 价值：把 HSGM 的“全局节点 + LLM 决策”从 Habitat 离线评测推进到 Gazebo/ROS2 闭环，形成可演示、可复现的全链路片段，而不是只停留在离线指标。

---

## 2 目标 / 非目标 / 反目标

### 目标

1. 为 `8194nk5LbLH` 生成一份**全局节点图**（可通行节点 + A* 边 + 房间/门户属性），离线可复现。
2. 实现一个**独立于 ROS 的决策核**：DeepSeek 根据指令、当前位姿、节点表、前视 RGB，选择下一节点/转向/停止；带合法性校验、重试、卡住恢复、停止确认。
3. **Stage A**：在同一 Gazebo 世界里，用平面 probe 底盘跑平层候选指令，找出一条**稳定成功**（≥2/3 次，终点距 goal ≤1.5 m 且显式 STOP）的指令，留存轨迹、截图、决策日志、指标。
4. **Stage B**：把同一决策核封装为 ROS2 包，在 GO2 外观 + 平面底盘的机器人上，用同一世界、同一条指令完成导航到目的地，留存 rosbag/视频/指标。
5. 全流程可复现：graph hash、prompt hash、模型名、run manifest、逐次决策与 token 用量。

### 非目标

- 不做 R2R-CE 基准 SR 复现或与论文数字比较；这是一次工程闭环演示。
- 不做真四足步态（用户已选 GO2 外观 + 简化底盘）。
- 不做多场景批量；只做 `8194nk5LbLH`。
- 不复刻 HSGM 的在线 RGB-D/YOLOE mapper；节点图是离线场景拓扑。
- 不做真实硬件部署；GO2 是 Gazebo 仿真。

### 反目标（即使技术上跑通也算失败）

- **运行时偷看** episode 的 `reference_path_xyz` 或 `goals_xyz` 来做决策；它们只用于评测与选指令。
- **瞬移**机器人（直接改模型位姿）来“到达”；必须由 `cmd_vel` 驱动、`/odom` 连续。
- 用规则把指令硬编码成坐标（例如“这条指令就是去 (x,y)”），绕过 DeepSeek 决策。
- 为了让一条指令通过而放宽阈值、改成功口径、或隐藏失败 run。
- 只给终局截图、不给逐节点决策与轨迹。

---

## 3 现状与约束

### 场景与数据

- `out/worlds/mp3d_8194nk5LbLH.world`：静态 MP3D 网格，包围盒约 20.12 × 13.68 × 5.49 m，碰撞网格 99,999 面；G1–G7 通过，相机/3D 雷达 RTF≈0.95（本机与服务器均有记录）。
- `out/episodes/8194nk5LbLH.jsonl`：39 条 R2R-CE episode；其中 **18 条 reference path 高度变化 <0.4 m（平层）**；其余 21 条含楼梯。
- 坐标：Gazebo 世界系，起点 `start_xyz_yaw`，终点 `goals_xyz`，`goal_radii=3.0`。
- 每层地面高度可由 episode 起点的 z 确定；场景是多层，但平层指令只需起点所在层。

### 运行环境

- 租赁服务器：18 核 / 47 GB / RTX 3090；Ubuntu 22.04；ROS2 Humble；Gazebo Classic 11.10.2；`libgazebo_ros_planar_move.so`、nav2、`slam_toolbox`、`nav2_amcl` 均已安装；`xvfb-run` 可用；已跑通过 Unitree GO1 的 ROS2+Gazebo（无头 llvmpipe 下步态不稳）。
- **服务器上没有 GO2 包**；需要获取/构造 GO2 外观模型（官方 `go2_description` 优先，取不到则用 GO1 描述改 GO2 尺寸/外观并记录）。
- DeepSeek：`https://api.deepseek.com/v1`，模型 `deepseek-flash`（多模态 text+image）；key 沿用环境里的 `ANTHROPIC_AUTH_TOKEN`（HSGM 的 DeepSeek 后端就是这么接的）。**已实测**：小图 data URL 调用 1.6 s 返回且描述正确；reasoning tokens 计入 completion，`max_tokens` 低于 ~1000 时 content 可能为空。
- 该 token 在租赁机的非交互 SSH 环境里默认不存在；运行时通过环境变量传入或写入 `umask 077` 的临时 secret 文件，不提交、不写进日志。
- 服务器上残留 12/4 的 12 个 rviz2 + junior_ctrl 进程（约 10 核），正式跑 Gazebo 前清理；不动 HSGM 数据。
- 本机：Ubuntu 22.04 / 16 核 / 15 GB / RTX 3070，**无 ROS2**；按既有约定不跑 Gazebo。

### 约束

- 所有 Gazebo/ROS2 重型运行放租赁服务器；本机只做文件编辑、编排、结果查看。
- 长跑走资源护栏（`task_guard.sh`/`memwatch.py` 思路），记录内存/时长。
- 相机渲染走无头 xvfb + llvmpipe；分辨率优先 320×240 或 640×480、2–5 Hz，先测 RTF 再定。
- 路径全 ASCII；输出写实验目录，不删除原始数据；不修改 HSGM checkout。
- 结果记录：模型名、prompt hash、graph hash、episode id、每次决策、token、wall time、失败原因。

---

## 4 方案选择

### A. 独立决策核 + ROS2 执行层（**已选**）

- `navcore`（纯 Python）：全局节点图构建/加载、DeepSeek 调用、状态机、停止/恢复逻辑；可离线单测。
- ROS2 只做执行与消息：节点图服务/可视化、planner 节点、**Nav2 执行（A* 全局规划 + DWA/DWB 局部规划）**、instruction 入口。
- Stage A 用平面 probe 底盘；Stage B 只换 GO2 外观 + 平面底盘，决策核与图不变。
- 理由：决策逻辑只写一遍；DeepSeek/图算法可离线测；两个阶段只换执行适配；最符合“先证明指令→目的地，再迁 GO2”。

### B. 全 ROS2 单栈

- planner 直接写在 ROS2 节点里，少一个包；但 DeepSeek 调用、图逻辑与 ROS 生命周期绑死，SSH 调试慢、单测难。不选。

### C. 复刻 HSGM 在线 mapper

- RGB-D + YOLOE + 在线节点图，最接近研究方案；但与已选的“离线拓扑”冲突，且 Gazebo 传感器一致性未验证、llvmpipe 下视觉检测不稳，周期与风险最高。不选。

---

## 5 架构总览

```
                    ┌─────────────────────────────┐
                    │  navcore (pure Python)      │
                    │  graph_build / planner /    │
                    │  state_machine / stopping   │
                    └──────────────┬──────────────┘
                                   │ import
                    ┌──────────────▼──────────────┐
                    │  ROS2: go2_llm_nav          │
                    │  planner_node (选节点)       │
                    │  instruction_node           │
                    │  graph/marker publisher     │
                    └──────────────┬──────────────┘
                                   │ NavigateToPose(节点位姿)
                    ┌──────────────▼──────────────┐
                    │  Nav2                       │
                    │  global: A* (NavFn/Smac)    │
                    │  local:  DWA/DWB            │
                    └──────────────┬──────────────┘
                                   │ /cmd_vel
                    ┌──────────────▼──────────────┐
                    │  Gazebo Classic + ROS2       │
                    │  world: mp3d_8194nk5LbLH     │
                    │  Stage A: probe planar base  │
                    │  Stage B: GO2 visual planar  │
                    └─────────────────────────────┘
                    ↑ /odom /scan /camera （回传给 planner_node）
```

- Stage A 与 Stage B 共用：`global_nodes.json`、`navcore`、DeepSeek prompt、Nav2 参数、评测脚本。
- 差异只在机器人模型/底盘插件与 spawn 高度/footprint。
- 评测脚本从 `odom` 与决策日志计算终点误差、路径长度、是否瞬移、是否碰撞/卡住。

---

## 6 全局节点图

### 6.1 构建输入

- `out/models/mp3d_8194nk5LbLH/meshes/collision.stl`（碰撞网格；与物理一致）。
- `out/episodes/8194nk5LbLH.jsonl`（只用于确定楼层带与候选起点；**不**把 reference path 写进图）。
- 场景包围盒与楼层高度从碰撞网格 + 起点 z 统计得到。

### 6.2 构建方法（离线，一次性）

1. **楼层带**：取所有平层 episode 起点 z 的聚类（±0.15 m），得到若干楼层高度；每条 episode 用其起点所在层。
2. **2D 栅格**：0.05 m 分辨率覆盖包围盒（与 Nav2 静态地图同分辨率；若建图太慢可退 0.10 m，但**图与地图必须同分辨率**）；对每个格子从 `z_floor+1.2 m` 向下投射射线：
   - 首个命中在 `z_floor±0.15 m` 内 → 该格有地板；
   - 否则视为非地板/障碍。
3. **水平净空**：先在 `floor` 掩码上做 2D 距离变换 `distance_transform_edt(floor) × res`，得到每个自由格到最近非地板格的水平距离；`clearance` 用它，`free = floor & clearance >= robot_radius`。**不要**用单点 `compute_distance`——实测在 0.45 m 高处它主要测到的是地板距离，会把贴墙/贴家具的格子误判为自由。向下射线从 `floor+1.2 m` 起，首个命中必须在 `floor±0.15` 内；低矮家具/桌面/门楣会被判为障碍。
4. **自由栅格**：地板 + 净空都通过的格子。做 4/8 连通，得到每层可通行区域。
5. **房间/门户**：
   - 对自由栅格做距离变换，局部极大值/分水岭得到房间区域；
   - 距离变换的局部极小值（窄口）标为 `portal` 候选；
   - 房间区域质心、面积写入 `rooms`。
6. **节点采样**：
   - 每个房间质心一个节点；
   - 每个 `portal` 一个节点；
   - 房间内按 **0.8–1.5 m** 最小间距做 Poisson 采样补点（以“episode 起点/终点吸附 ≤0.6 m”为目标调；本次实测 1.35 m 只有 3/18 达标，0.8 m + 半步候选网格后 18/18 达标）；
   - 合并距离 <0.5 m 的节点。
7. **边**：在自由栅格上做 A*；对每个节点连接最近的 K 个节点（K=8）以及所有 portal 节点；若 A* 路径长度 ≤ 1.5× 直线距离且路径不穿墙，则建边；保存路径折线与长度。反向边独立验证（同一自由栅格，A* 对称，但仍显式检查）。边用于图结构、候选筛选与可视化；**执行路径由 Nav2 在静态地图上重新做 A* 全局规划**，不直接消费预存折线。
8. **图校验**：
   - 对每条平层 episode：起点/终点各吸附到最近节点，A* 必须连通；报告路径长度与吸附误差（≤0.6 m）。
   - 报告节点数、边数、房间数、平均度、最小净空。
   - 若某 episode 不连通，先调净空/栅格；仍不连通则从候选指令中剔除并记录。
9. **Nav2 静态地图**：把同一自由栅格导出为 `occupancy.pgm` + `occupancy.yaml`。PGM 值：**254 = 可通行（clearance ≥ robot_radius）**、**205 = 地板但在净空缓冲（unknown）**、**0 = 非地板障碍**。不要把缓冲带写成 0：否则 Nav2 inflation 会与建图净空双重计入，把图节点判成 lethal。静态地图供 `map_server`/可视化和图 A* 使用；实际 Stage A 的 global costmap 采用滚动 scan（见 8.4）。

### 6.3 图格式（`global_nodes.json`）

```json
{
  "scene": "8194nk5LbLH",
  "grid": {"origin": [x0, y0], "res": 0.05, "nx": 0, "ny": 0},
  "floors": [{"id": 0, "z": 0.0986}],
  "rooms": [{"id": 3, "centroid": [x, y, z], "area": 12.4, "floor": 0}],
  "nodes": [
    {"id": 1, "xyz": [x, y, z], "floor": 0, "room": 3,
     "clearance": 0.62, "portal": false, "neighbors": [2, 5]}
  ],
  "edges": [
    {"a": 1, "b": 2, "length": 1.34, "path": [[x, y, z], ...]}
  ],
  "meta": {"built_at": "...", "collision_sha256": "...", "robot_radius": 0.40,
           "spacing_m": 1.35, "knn": 8},
  "nav2_map": {"pgm": "occupancy.pgm", "yaml": "occupancy.yaml",
               "resolution": 0.05, "origin": [x0, y0, 0.0]}
}
```

### 6.4 运行时给 LLM 的节点表（不含坐标，只有相对量）

**候选 = 当前楼层上 A* 可达的节点**：`一跳邻居 ∪ 房间/门户节点 ∪ 半径 8 m 内节点`，去重后最多 15 个。每个候选都带 `a_star_reachable` 与 `a_star_len_m`（在同一张 Nav2 静态地图上算）——**LLM 给出的节点是提前有 A* 确认可达的**。每个候选一行：

`id, rel_forward_m, rel_right_m, dist_m, bearing_deg, turn_class, room, clearance, portal, visited, visits, a_star_reachable, a_star_len_m`

- `rel_forward/right` 相对机器人当前朝向（米）；`bearing_deg` 0=前，+90=右。
- `a_star_len_m` 是 A* 路径长度（不是直线距离），LLM 可据此判断绕路。
- 不把绝对坐标给 LLM，减少它“背地图”与泄漏风险。
- LLM 选定节点后，执行层用 **Nav2 A* 全局规划 + DWA/DWB 局部规划**到该节点（见 8.2）；候选可达性与执行用同一张地图。

### 6.5 定位与建图（SLAM）：已确认方案

**已确认：本次 Stage A 与 Stage B 都保持“无 SLAM / 无 AMCL”**：

- 地图：碰撞网格离线构建的静态 `occupancy.pgm/yaml`。
- 定位：Gazebo 真值 `/odom`（世界系），`map→odom` 恒等。
- 理由：Stage A 要隔离“全局节点 + DeepSeek”决策层，定位/建图噪声不应混入；场景是已知静态世界，在线 SLAM 会多一个建图阶段并引入漂移；GO2 阶段先证明“指令→目的地”的闭环，不把 SLAM 误差混进来。
- 可选扩展（**不在本次范围**）：A. AMCL + 静态地图；B. slam_toolbox 离线建图 + localization；D. slam_toolbox 在线建图。`slam_toolbox` 与 `nav2_amcl` 已在租赁机安装，后续可加。

---

## 7 DeepSeek 决策层

### 7.1 三次调用类型

1. **指令分解（一次，纯文本）**：把 instruction 拆成 2–5 个有序子目标（每条一句，含可观察的地标/方向），输出 JSON 列表。失败则退化为单子目标=原指令。
2. **节点决策（每个节点一次，多模态）**：输入 instruction + 当前子目标 + 节点表 + 最近决策/结果 + **前视 RGB**；输出：
   ```json
   {"action": "goto", "node_id": 7, "reason": "...", "subgoal_done": false}
   ```
   或 `{"action":"stop","reason":"..."}`。
3. **停止确认（stop 时一次，多模态）**：输入 instruction + 当前图像 + 当前子目标；输出 `{"at_destination": true/false, "reason":"..."}`。只有确认 true 才真正 stop；否则回到节点决策。

- 模型：`deepseek-flash`；温度 0.2；max_tokens 1200；JSON 输出；超时 120 s，重试 2 次。
- 已实测多模态可用；reasoning tokens 也占 completion，必须给足 max_tokens（≥1000），否则 content 为空。
- 历史：只保留文本决策历史（选了什么节点、结果、失败原因），不重复发送历史图片（对齐 HSGM 的 text-only history，省 token）。
- 图像：默认 1 张前视 640×480（或 320×240 若延迟高）。若视觉 grounding 不足，可扩展到前/左/右三视图；这是实现者可调项。

### 7.2 输出校验与回退

- `node_id` 必须在本轮**候选集**内、`a_star_reachable=true`、不是当前站立节点、访问次数未超限；否则带错误信息重试一次。
- 仍无效 → **几何回退**（deterministic、可单测）：
  1. 若存在上一次有效模型决策的 heading：在候选集内选沿该 heading 前进分量最大、未访问、未封锁的节点；
  2. 否则在候选集内选未访问、未封锁、净空最大的节点；
  3. 都没有 → 停止并记 `failed`。
  回退不读取 goal/subgoal 坐标，只用地缘几何 + 上一次模型方向；记 `planner_fallback=true`。
- `stop` 必须经过停止确认；确认失败则继续（见 7.4）。
- 连续 3 次无效/无进展 → 本 episode 判失败（不无限烧 API）。
- **禁止**把非候选或不可达节点作为目标；执行层用 Nav2 A* 全局规划 + DWA/DWB 局部规划到该节点（见 8.2），不自己做“直线飞点”。

### 7.3 停止与成功

- 规划器 stop + 确认 true → 机器人停止，记录最终位姿。
- 评测（只在外部使用）：最终位置到 `goals_xyz` 的距离；`≤3.0 m` 记 R2R-CE 成功；`≤1.5 m` 记“严格到达”；两者都要求显式 STOP。
- 不在运行时把 goal 坐标交给 LLM 或控制器。

### 7.4 状态机、访问策略与预算（实现契约）

**子目标状态机**

- 指令分解得到 `subgoals[0..n-1]`，当前 `i=0`。
- 决策返回 `subgoal_done: true`：
  - `i < n-1` → `i += 1`，继续；
  - `i == n-1` → 标记 `final_subgoal_reached=true`，但**不自动停**；必须等 `action=stop`。
- `action=stop` 只在 `i == n-1`（或 `n == 1`）时合法；提前 stop 视为非法，带错误重试一次，仍非法则记 `invalid_early_stop` 并继续。
- stop 确认 true → 终止，`outcome=success_stop`；确认 false → 记 `stop_rejected`，继续，且随后 1 次决策内不再重复同一个 stop。
- 若 `final_subgoal_reached` 后连续 3 次仍在 `goto` 且未 stop → 强制一次停止确认；拒绝则加一句“到达描述地点时应 stop”的提醒后继续。

**访问策略**

- 硬禁止：当前站立节点。
- 允许回访，但仅用于 `blocked`/`stuck` 后的恢复；每次 run 内同一节点最多进入 2 次、同一条边最多走 2 次，超过则临时封锁该边。
- 节点表带 `visited` 与 `visits`；prompt 要求优先未访问，但恢复时允许回访。
- 循环检测：最近 4 个节点 id 形成重复环 → 封锁该环的边，至少 2 次决策内不得重走。

**预算**

- 单 episode：最多 20 个节点决策；总 wall-clock 15 min（含 API 时间）；单次 API 120 s × 2 重试；超过即 `timeout`。
- API：最多 30 次调用（分解 + 决策 + 确认 + 重试），记录 token；超过即失败。
- 运动：无位移 20 s 记 `stuck`，连续 3 次失败；总运动时间 10 min。
- Stage A 候选预算：按**路线**计（18 条平层 = 6 条路线 × 3 条改写），每路线最多试 2 条改写；总结里路线失败就是失败，换改写成功不改变路线计数。

---

## 8 执行层（ROS2）

### 8.1 话题与帧

- 订阅：`/odom`（世界系真值，来自 `gazebo_ros_p3d` 或 `ModelStates` 桥）、`/scan`（2D 雷达）、`/camera/image_raw`、`/map`。
- 发布：`planner_node` → `/nav_status`（JSON）、`/nav_markers`（可视化）、决策日志；`Nav2` → `/cmd_vel`；`instruction_node` 订阅 `/nav_instruction`。
- `planner_node` 与 Nav2 的接口：`NavigateToPose` action（目标 = LLM 选中节点的 `(x,y,yaw)`）。
- 指令入口：`/nav_instruction`（`std_msgs/String`）或 launch 参数 `instruction:=...`。
- 坐标系：节点图、静态地图、odom 都在 Gazebo 世界系；spawn 时把机器人放在**离 episode 起点最近的自由节点**（本次偏移约 0.14 m），避免原始起点贴低矮家具/机身；`/odom` 由 `planar_move` 插件直接发布模型的世界位姿，`map→odom` 恒等。

### 8.2 Nav2 执行：A* 全局 + DWA/DWB 局部

- **全局规划**：Nav2 `nav2_smac_planner/SmacPlanner2D`（显式 A* 栅格搜索）在 static map + inflation 的 global costmap 上规划到 LLM 选中的节点位姿；若兼容性/参数有问题，退回 `nav2_navfn_planner/NavfnPlanner`（A*/Dijkstra）并记录。
- **局部规划**：Nav2 `nav2_dwb_controller`（DWB 是 DWA 在 ROS2 的实现）在 local costmap（`/scan` 障碍层 + inflation）上执行，发布 `/cmd_vel`。
- **目标执行**：`planner_node` 用 `NavigateToPose` action 把节点位姿发给 Nav2 `bt_navigator`；等待 result：
  - `SUCCEEDED` → 到达节点，触发下一次 DeepSeek 决策；
  - `ABORTED`/`CANCELED` → 标记该节点/边 blocked，带失败原因重决策；
  - 单节点超过 60 s → 取消 goal，记 `nav_timeout`，重决策。
- **地图/TF**：`map_server` 加载 `occupancy.pgm/yaml`；`map→odom` 静态恒等（`/odom` 是 `planar_move` 插件发布的世界系模型位姿）；`odom→base_footprint` 由同一插件发布；footprint 与 inflation 按 probe 0.30 m / GO2 0.35 m 配置。不再单独跑 `gt_odom` 节点（FastRTPS 发现/SHM 下不稳定）。
- **安全**：global costmap 的 inflation + local costmap 的 `/scan` 障碍层；DWB critics 含 obstacle footprint；Nav2 的 recovery（清除代价地图/旋转/后退）保留，但每次 recovery 记日志。
- **卡住/失败**：Nav2 action 失败 → `planner_node` 将该节点加入 `blocked` 并重选；连续 3 次 → 失败。
- **预算**：单 episode 15 min wall-clock、20 个节点决策；单节点 Nav2 目标 60 s 超时。

### 8.3 底盘

- **Stage A（probe）**：简单平面底盘（盒子 + 4 轮外观可选），`libgazebo_ros_planar_move.so` 接收 `/cmd_vel`；相机 1.2 m 高、2D 雷达 0.35 m；footprint 半径 0.30 m。
- **Stage B（GO2 外观）**：GO2 描述 + 平面底盘插件；腿部固定在站立姿态（可选简单正弦摆动做视觉，不影响导航）；相机/雷达安装位置与 probe 接近；footprint 半径 0.35 m。
- 两个阶段共用相机参数与图像话题名，换机器人不改 planner。

### 8.4 Nav2 运动参数与膨胀（初值，按实测调）

| 项 | Stage A probe | Stage B GO2 |
|---|---|---|
| footprint | 圆 r=0.30 m | 矩形 0.74 × 0.35 m（0.70×0.32 + 2 cm padding） |
| inflation_radius（global/local） | 0.45 / 0.40 m | 0.45 / 0.40 m |
| cost_scaling_factor | 3.0 | 3.0 |
| max_vel_x / max_vel_theta | 0.35 m/s / 0.8 rad/s | 0.35 m/s / 0.8 rad/s |
| acc_lim_x / acc_lim_theta | 0.5 m/s² / 1.0 rad/s² | 0.5 m/s² / 1.0 rad/s² |
| xy_goal_tolerance / yaw_goal_tolerance | 0.20 m / 0.20 rad | 0.20 m / 0.20 rad |
| controller_frequency / planner_frequency | 15 Hz / 1.5 Hz | 15 Hz / 1.5 Hz |
| local costmap | 3 × 3 m @0.05 m, rolling | 3 × 3 m @0.05 m, rolling |
| global costmap | 0.05 m, static layer + inflation | 0.05 m, static layer + inflation |
| use_sim_time | true | true |

- DWB critics 初值：PathAlign 32、PathDist 32、GoalAlign 24、GoalDist 24、BaseObstacle 0.02、ObstacleFootprint 0.01、PreferForward 10、RotateToGoal 32；`trans_stopped_velocity=0.05`。
- **场景净空事实**：R2R 路点水平净空 min 0.48 m、p05 0.48 m、p50 0.634 m；但沿直线插值的采样可低于 0.2 m（拐角/贴墙），所以必须靠 Nav2 的 A* + inflation 绕行，不能直线走。GO2 0.35 m footprint 在 0.48 m 净空处只剩约 0.13 m；因此初值取 **0.45/0.40 m**（而不是常见的 0.55 m），先保证窄口可过；若实测门/通道过不去，再降到 0.40/0.35 m 或按矩形 footprint 的宽度重算，并在图构建时把净空阈值从 0.40 m 提到 0.45 m 后重验，不能靠放宽成功口径。
- `map→odom`：本次无 SLAM/AMCL，恒等；`/odom` 由 `planar_move` 插件发布世界系模型位姿，与 Gazebo `gz model -p` 偏差 ≤0.2 m。
- `bt_navigator.wait_for_service_timeout` 取 **10000 ms**；默认 1000 ms 在慢发现下会报 `follow_path` action 不可用、bt_navigator 停在 inactive。
- probe 的 2D 雷达装在 `base_link +0.30 m`（世界约 0.50 m），高于机身顶 0.325 m；早期 z=0.35 时雷达被机身遮挡，scan 出现 0.1–0.3 m 的自身点，DWB 报 `No valid trajectories`。
- **实测偏差（Stage A）**：静态图 + inflation 下，部分 episode 起点被 Smac 报 `Starting point in lethal space`（节点 15/33）。因此 global costmap 改为**滚动 scan**：`global_frame: odom`、25×25 m、`voxel_layer` + `inflation_layer`、`track_unknown_space: false`；静态 `map_server` 保留给图/可视化。graph 的候选 A* 仍用 PGM 的 254 可通行栅格。代价：全局规划依赖 12 m 雷达覆盖，超出靠滚动窗口。
- **DWB critics 收回标准 7 项**（`RotateToGoal/Oscillation/BaseObstacle/GoalAlign/PathAlign/PathDist/GoalDist`）；`PreferForward`/`ObstacleFootprint` 在本场景起点导致 `No valid trajectories out of 419`。`progress_checker` 改为 `required_movement_radius: 0.2`、`movement_time_allowance: 30`，给原地转向留时间。global `robot_radius` 0.20 / inflation 0.30，local 0.25 / 0.30（窄口与起点 lethal 的折中，按实测；不是最初的 0.30/0.45）。

### 8.5 定位/SLAM 参数（本次不用，留作扩展）

- 本次确认无 SLAM/AMCL；Stage A 与 Stage B 都用 GT odom + 静态地图。
- 若后续启用：AMCL 参数见原方案（laser_max_range 12.0、max_particles 2000、update_min_d 0.1 等）；slam_toolbox 参数（resolution 0.05、max_laser_range 12.0、minimum_travel_distance 0.2 等）。

---

## 9 Stage A：找一条成功指令

### 9.1 候选筛选

18 条平层 episode 实际是 **6 条路线 × 3 条改写**（289–291、730–732、919–921、1078–1080、1147–1149、1591–1593；其中两条路线共用起点）。候选按**路线**组织，不把改写当独立尝试：

1. 起点/终点吸附到节点图并 A* 连通；
2. A* 路径长度 3–12 m；
3. 指令含可观察地标（door/exit/couch/island/windows/fireplace 等）——每条路线选 1–2 条改写，避免纯抽象方向；
4. 记录候选表（route_id、episode_id、instruction、A* 长度、起终点距离）。

### 9.2 运行

每条候选：spawn probe 到**离起点最近的自由节点** → 设置 instruction → 跑到 stop/失败/超时 → 记录：
- 逐节点决策 JSONL（输入节点表摘要、DeepSeek 原始输出、校验结果、token、耗时）；
- `/odom` 轨迹（10 Hz）、`/cmd_vel`、最终位姿；
- 决策时刻的前视截图；
- 指标：最终距 goal、R2R 成功、严格到达、路径长度、决策次数、API 调用数、token、wall time、失败原因；Nav2 每次 action 的结果、全局 A* 路径长度、recovery 次数。

### 9.3 选定与复现

- 选一条在首轮成功的候选；对同一条重复 3 次，要求 **≥2/3 次** 满足“严格到达 ≤1.5 m + STOP”。
- 若某路线不达标，最多换 1 条同路线改写再试；仍不达标则记该路线失败，换下一条路线。
- 总共 6 条路线；报告按路线汇总（路线成功 = 该路线至少一条改写 3 次中 ≥2 次严格到达），不把改写成功算成新路线。
- 产出 `stage_a_summary.json` 与 `stage_a_report.md`；保留全部 run（包括失败），不只留成功。

---

## 10 Stage B：ROS2 GO2

### 10.1 GO2 模型

- 优先：Unitree 官方 `go2_description`（URDF/xacro）转 ROS2；**已确认** `unitreerobotics/unitree_ros/robots/go2_description` 存在（含 xacro/urdf/meshes），本机可访问 GitHub，取回后 scp 到租赁机。
- 退路：用现有 GO1 描述改 GO2 尺寸/外观（记录来源与差异）。
- 腿部：固定站立姿态（`fixed` 或位置保持），底盘用 `gazebo_ros_planar_move`；相机 + 2D 雷达。
- 目的：满足“GO2 外观 + 简化底盘”，不承诺真步态。

### 10.2 ROS2 包

```
ros2_ws/src/go2_llm_nav/
  package.xml
  setup.py
  go2_llm_nav/
    planner_node.py       # 调 navcore；用 NavigateToPose 调 Nav2；发布 /nav_markers、决策日志
    instruction_node.py   # /nav_instruction → planner
    status_node.py        # /nav_status、成功判定（仅评测用 goal）
  launch/
    nav_demo.launch.py    # world + spawn + Nav2 (map_server/planner/controller/bt_navigator) + 三节点
  config/
    nav.yaml              # 图路径、模型、超时、候选半径
    nav2_params.yaml      # SmacPlanner2D A* 全局 + DWB(DWA) 局部 + costmap inflation
  maps/
    occupancy.pgm/.yaml   # 由 Stage A 图构建导出，Nav2 与候选 A* 共用
  urdf/                   # GO2 描述
  worlds/                 # 复制 mp3d_8194nk5LbLH.world
```

- 启动示例：
  ```bash
  ros2 launch go2_llm_nav nav_demo.launch.py \
    instruction:="Walk to the other end of the lobby and wait near the exit."
  ```
- 也可运行中发：
  ```bash
  ros2 topic pub --once /nav_instruction std_msgs/String "{data: '...'}"
  ```
- Nav2 侧：`map_server`（静态地图）+ global costmap（static layer + inflation）+ `nav2_smac_planner`（A*）+ `nav2_dwb_controller`（DWA）+ `bt_navigator`；不用 AMCL（`map→odom` 恒等，odom 为世界系真值）。

### 10.3 运行与证据

- 用 Stage A 选定的同一条指令、同一 episode 起点最近的自由节点；GO2 footprint 0.35 m，重新检查图的净空与连通。
- 跑 3 次，要求 ≥2/3 严格到达 ≤1.5 m + STOP。
- 记录 rosbag（`/odom /cmd_vel /scan /camera/image_raw /nav_status`）、决策 JSONL、Gazebo 相机截图、最终位姿；录制 20–30 s 视频（可用 `gz camera` 或逐帧截图合成）。
- 校验“非瞬移”：`/odom` 连续、`/cmd_vel` 有非零段、Gazebo `gz model -p` 位姿与 odom 一致（±0.2 m）。

---

## 11 成功判据

| 层级 | 判据 |
|---|---|
| 图 | 18 条平层 episode 中 ≥ 15 条起点/终点 A* 连通；吸附误差 ≤0.6 m；Nav2 静态地图与节点图同源 |
| Stage A 单条 | 最终距 goal ≤1.5 m 且显式 STOP；轨迹连续、无瞬移；3 次中 ≥2 次 |
| Stage A 对照 | 同时报告 R2R-CE 口径（≤3.0 m + STOP） |
| Stage B 单条 | 同一指令，最终距 goal ≤1.5 m 且 STOP；3 次中 ≥2 次；rosbag/视频完整 |
| Nav2 执行 | LLM 选中节点均为 A* 可达；`NavigateToPose` 成功；全局 A* 路径存在；DWB 无碰撞 |
| 决策质量 | 每次决策有合法 JSON；回退率、无效重试率、token/决策、wall time 记录 |
| 安全 | 运行中前向 0.45 m 内无碰撞（scan 最小距离不低于 0.35 m 的采样占比 ≥95%）；无穿墙 |

---

## 12 验证计划

1. **navcore 单测**（本机，纯 Python）：图加载/连通性、节点表相对坐标、输出校验、回退、停止确认、状态机超时/卡住。
2. **图验收**（本机或服务器）：18 条平层 A* 连通；净空/房间/门户统计；与 collision STL 的距离抽检；Nav2 静态地图与图的坐标/分辨率一致。
3. **Nav2 冒烟**（服务器）：`map_server` + global/local costmap + `NavigateToPose` 到已知节点成功；DWB 发布 `/cmd_vel`；TF `map→odom→base_link` 连通。
4. **定位冒烟**：本次选“无 SLAM / GT odom”，只校验 `/odom` 与 Gazebo `gz model -p` 位姿偏差 ≤0.2 m；AMCL/SLAM 不启用。
5. **Stage A 冒烟**（服务器）：spawn probe、相机/雷达/odom 正常、Nav2 能动、RTF≥0.8；跑 1 条候选的短片段。
6. **Stage A 全量候选**：6 条路线（每路线 1–2 条改写）；选定路线 + 3 次复现。
7. **Stage B 冒烟**：GO2 spawn、传感器、Nav2、footprint 连通；跑选定指令。
8. **Stage B 全量**：3 次复现 + rosbag 校验 + 非瞬移校验。
9. **报告**：结果表、失败 run、已知限制、复现命令。

---

## 13 风险与缓解

| 风险 | 影响 | 缓解 |
|---|---|---|
| DeepSeek 视觉 grounding 弱 | 选错节点、绕路 | 选地标清晰的指令；前/左/右视图；指令分解；非法动作重试；几何回退 |
| API 延迟/成本 | 单条几分钟到十几分钟 | 只在节点到达时调用；text-only 历史；温度 0.2；超时/重试上限 |
| 无头 llvmpipe 渲染慢/不稳 | RTF 低、图像差 | 320×240 或 640×480、2–5 Hz；先测 RTF；必要时降低分辨率 |
| GO2 描述取不到 | 无法加载 GO2 | 本机取回再 scp；退路用 GO1 描述改 GO2 外观并记录 |
| 图的净空过严/过松 | 不连通或撞墙 | 以 0.40 m 保守净空建图；Nav2 inflation + scan 安全层；必要时调图并重验 |
| Nav2 地图/代价地图/TF 不一致 | 规划到墙里或动作失败 | 静态地图与节点图同源同分辨率；`map→odom` 恒等并校验；先跑 Nav2 冒烟 |
| DWB/DWA 参数不适配 | 贴墙、震荡、走不动 | 调 inflation、DWB critics、速度上限；用短路径冒烟；保留 Smac/NavFn 默认参数起点 |
| Nav2 recovery 反复触发 | 卡住、超时 | 记录每次 recovery；连续失败即标记节点 blocked 并重决策，不无限重试 |
| 服务器残留进程 | 抢占 CPU | 先清理 12/4 的 rviz/junior_ctrl；用 task_guard 跑 Gazebo |
| odom 帧不一致 | 节点/位姿对不上 | 用世界系真值 odom；spawn 即世界位姿；`gz model -p` 校验 |
| 选不到成功指令 | Stage B 没有输入 | 6 条路线、每路线最多 2 条改写；仍失败则降级为 R2R 3 m 口径并明确报告 |

---

## 14 交付物与目录

```
matterport3D2world/
  navcore/                          # 纯 Python 决策核 + 单测
  ros2_ws/src/go2_llm_nav/          # ROS2 包（Stage A/B 共用执行层）
  scripts/
    build_global_nodes.py
    run_stage_a.py
    run_stage_b.py
  out/experiments/global_node_deepseek_<timestamp>/
    global_nodes.json
    maps/occupancy.pgm, occupancy.yaml
    candidate_table.json
    stage_a/runs/<episode>/<run>/   # decisions.jsonl, odom.csv, nav_paths/, frames/, metrics.json
    stage_b/runs/<run>/             # rosbag, decisions.jsonl, nav_paths/, frames/, metrics.json, video
    summary.json
    report.md
  docs/superpowers/specs/2026-12-07-gazebo-global-node-deepseek-go2-design.md
```

- 服务器运行目录与本地归档同步沿用现有 `sync.sh` 思路（只传证据，不传数据集/凭证）。

---

## 15 留给实现者的决定

- 节点采样间距、KNN、净空阈值、房间分割参数；以 A* 连通与真实跑通为准调。
- **定位/SLAM 模式：已定 C（无 SLAM / GT odom）**；A/B/D 不在本次范围。
- Nav2 参数微调：SmacPlanner2D vs NavFn、DWB critics 权重、inflation 0.40–0.50 m、速度上限、recovery 行为（初值见 8.4）。
- DeepSeek prompt 的具体措辞、是否加左/右视图、图像分辨率。
- GO2 描述来源与腿部是否做简单摆动。
- 候选指令的最终 6 条路线清单（按 9.1 筛选）。
- 是否在 Stage B 增加简单的 Gazebo 相机录制视频（不改变导航逻辑）。

---

## 16 附录：关键数据契约

- `navcore` 输入：`global_nodes.json`、`instruction: str`、`pose: {x,y,z,yaw}`、`visited: set[int]`、`image: path/jpeg`。
- `navcore` 输出（每次决策）：
  ```json
  {"action":"goto","node_id":7,"node_xyz":[x,y,z],"subgoal":"...","reason":"...",
   "raw_model":"deepseek-flash","tokens":1234,"latency_s":4.2,"fallback":false}
  ```
- 执行层把 `node_xyz` 作为 `NavigateToPose` 目标；Nav2 返回的全局路径与结果写入 `nav_paths/`，用于复盘“A* 全局 + DWA 局部”是否按预期执行。
- 决策日志每行一条，包含输入节点表摘要（id/bearing/dist/visited/a_star_len）与模型原始输出，便于复盘。
- 评测只读：`goals_xyz`、`goal_radii`、`reference_path_xyz`（用于计算 SE/路径长度/是否经过参考路径，不反馈给 planner）。
