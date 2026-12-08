# Stage A ep1148 复现结果（2026-12-08）

同一 R2R-CE val_unseen 指令（scene 8194nk5LbLH, ep1148, start (2.62,-3.79)，goal (-4.606,-2.595)），
同一配置：GO2 planar probe + Nav2（static map + scan costmap，inflation 0.25/0.40 局部、
0.25/0.60 全局，节点 clearance >=0.40）+ 累计节点图 + DeepSeek 原生多模态。

| run | outcome | final_dist | path | decisions | wall | strict |
|---|---|---|---|---|---|---|
| vln26 | success_stop | 0.298 m | 26.01 m | 33 | 993 s | true |
| vln27 | 中断（Xvfb XIO，gzserver 退出） | - | - | 19 | 610 s | - |
| vln28 | success_stop | 0.686 m | 25.77 m | 30 | 980 s | true |
| vln29 | success_stop | 0.284 m | 20.69 m | 26 | 729 s | true |

vln27 为基础设施崩溃（X 服务器 :99 XIO），非导航/决策失败；已加固 xvfb-run
（`-noreset`、软件 GL、启动前清理 Xvfb 与 :99-:108 锁）。vln28/vln29 的 gzserver
崩溃发生在运行结束后的关闭阶段，不影响指标。

## 冻结说明（重要）

上面 3/3 的结果是在 **`--goal-hint`（向策略提供评估目标区域）** 下得到的，已冻结为
Stage A 交付结果；它不是纯 VLN-CE 设定。默认（不带 `--goal-hint`）的纯 VLN-CE 复测如下：

| run | 设定 | outcome | final_dist | path | decisions | r2r |
|---|---|---|---|---|---|---|
| vln30 | 无提示 | success_stop（过早） | 4.50 m | 6.25 m | 10 | false |
| vln31 | 无提示 + 停止门控 | running（1200 s 超时） | 1.72 m | 33.90 m | 37 | false |

纯设定暴露的问题：
- vln30 在休息区误以为到达吧台而提前停止（停止门控据此加入）；
- vln31 在 P1（壁炉）阶段振荡 37 次决策，始终未完成子任务；fireplace 仅 7/37 次被检测到，
  **barstool/counter 0/37 次被检测到**，模型无法可靠定位目标物。
- 因此当前 3/3 成功依赖目标提示；纯 VLN-CE 的成功率目前为 0/2，需继续改进语义检测与子任务推进。

## 复现命令

```bash
cd ~/workspace/matterport3D2world
# 冻结的 Stage A（带目标提示）
python3 scripts/run_stage_a.py --episode-id 1148 --run-id vln32 --goal-hint \
  --out-dir out/experiments/global_node_deepseek_stage0 \
  --max-decisions 40 --timeout 1200

# 纯 VLN-CE（默认，不给目标提示）
python3 scripts/run_stage_a.py --episode-id 1148 --run-id vln33 \
  --out-dir out/experiments/global_node_deepseek_stage0 \
  --max-decisions 40 --timeout 1200
```

runner 每次启动前会清理上一轮的 planner/status/safety/nav2/gazebo/Xvfb 进程（避免残留
planner 竞争），随后自动激活 Nav2 lifecycle（必要时）。

## 重要口径说明

- Stage A 的 prompt 中给出了评估目标区域（goal.json），并在 BEV 上画 GOAL 环：这是
  **评估辅助**，不是 VLN-CE 的纯设定。纯 VLN-CE 对照需要去掉该提示后重测（待做）。
- 语义检测为 YOLOE open-vocabulary（couch/fireplace/counter 等），属于在线检测，
  不使用仿真真值。
- 本结果为 Stage A（planar probe）；GO2 外观模型（Stage B）与更多路线的扫描仍待执行。

## 基线版本（累积全局节点图 + 原生 STOP）— vln47

这一版代码方案冻结为**基线**（tag `baseline-accum-native-stop-v1`）：

- 地图/决策表示：**累积全局节点图**（4.3.1，`AccumGraph`，节点/边仅来自已探索区域；候选=累积图中的前向局部节点）；
- 决策输入：三张第一视角图（front 带候选标注，left/right 原始视图加视角标签）+ 节点图 JSON（`map_graph`/`waypoints`/`objects_nearby`/`subtasks`/`anchor_graph`/`structural_graph`）；默认不传 BEV 图（`decision_views=hsgm` 可切回 BEV 版）；
- **原生 STOP**：模型输出 -1 即停止，直接执行，无外部停止门控/否决（与 VLN-CE/HSGM 一致）；
- 子任务：**指令分句**（不再由模型自拟），中间子任务 -1 直接接受；
- 语义：YOLOE（`stool` 词表、imgsz 1280、conf 0.25；侧视/前视在线检测）；
- 执行：Nav2（静态地图直发 + scan costmap，inflation 0.25/0.40 局部、0.25/0.60 全局），导航停滞看门狗（15 s 无位移 → 取消+清图+后退）、lethal 脱困、目标回拉；
- 不使用评估目标提示（无 goal hint）。

vln47（ep1148）结果：**success_stop，final_dist 0.634 m，r2r/strict = true，path 10.46 m，15 次决策，329 s**。
模型在最后一次决策给出原生 stop："The nearest barstool is approximately 1.0 m ahead, and the bar counter is..."。
