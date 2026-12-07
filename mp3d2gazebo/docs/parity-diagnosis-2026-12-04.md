# MP3D→Gazebo 纹理/渲染一致性诊断（2026-12-04）

> 目标：先修复一个模型（8194nk5LbLH），使 Gazebo 相机画面与 Habitat 纹理/颜色/几何高度一致，碰撞属性一致，再谈批量与全链路。
> 约束：模型生成/渲染任务不影响 HSGM 主线；本次全部在本地机器、HSGM 本地无运行任务时进行，租赁机 B0/R/E 未受影响。

## 1. 现象

同一 episode 起点（ep220）的 Habitat 与 Gazebo 相机画面：

- Habitat：房间结构、橙色墙面、地面纹理正常；
- Gazebo：几何大体存在，但墙面/地面纹理严重拉伸、条带化；地板缺失或发灰；与 Habitat 亮度差 40–50（Gazebo 93.7 vs Habitat 140.2）。

不是单纯光照问题。

## 2. 已排除

| 假设 | 实验 | 结论 |
|---|---|---|
| 双面复制导致 | 单面 `visual_singlesided.obj` vs 双面 `visual.obj` | 两者都异常，排除 |
| >65k 顶点索引溢出 | 按 34 个 primitive 拆分为 <28k 顶点的 chunk OBJ，多 visual 加载 | 仍异常，排除单 mesh 索引溢出 |
| 几何/索引损坏 | 检查 OBJ：v=220,837、f=216,611；边长 p99 0.27 m、max 0.57 m；无 >5 m 边 | 几何干净 |
| UV 损坏 | vt 全部在 [0,1]；UV 边长分布与几何一致；无 >0.5 UV 跨度 | UV 数据本身一致 |
| 坐标系/pose 错 | 顶点 z 范围 -0.1–5.39 m（Z-up），agent 处 z=0.098、相机 1.35 m；overhead 图为平面图 | Z-up/pose 基本正确 |
| 多材质数量 | 将所有 chunk 改为单一材质 + tex_000 | **渲染变 coherent**（几何/房间正确） |
| Atlas 机制 | 3072² atlas 全部填 tex_000，UV 重映射 | 与单材质 tex_000 几乎一致（mean abs diff 1.1） |

## 3. 关键结论

- **几何、UV、坐标、索引都不是主因**；
- 单一材质 + 单一纹理可以正常渲染；
- 34 个真实材质/纹理（或真实 atlas）会触发严重纹理条带化；
- 因此问题在 **per-material 纹理分配 / 真实 texture atlas 的 UV 语义**，不是 Gazebo 几何加载。

## 4. 下一步（单变量）

1. **逐材质隔离**：保留所有 chunk，但一次只让一个 chunk 使用其真实材质纹理，其余用 tex_000；找出哪些材质/纹理触发异常。
2. **检查 GLB 纹理语义**：确认每个 primitive 的 `TEXCOORD_0` 是否对应其 material 的 baseColorTexture；是否存在共享 UV atlas / occlusionTexture 混用。
3. **建立真正的单 atlas**：若 UV 是 per-material [0,1]，则按材质打包 atlas 后重映射；当前 `bake_atlas.py` 的公式已用 atlas0 验证可用，剩余问题是材质→tile 的映射或纹理内容。
4. **渲染基线**：固定 20–30 位姿，输出 RGB PSNR/SSIM/ΔE、深度 MAE、点云 Chamfer、碰撞射线误差；当前 G7 只有梯度相关，不作为 parity 证据。
5. **碰撞一致性**：在同一位姿做 Habitat/Gazebo 射线投射对比（距离/命中率），以及 navmesh/碰撞网格的 walkable 区域覆盖率。

## 5. 资源与隔离

- 本地：Gazebo 测试期间 HSGM 本地无运行任务；测试已停止（gzserver/gzclient 退出）。
- 租赁机：HSGM B0/R/E 继续，未运行 Gazebo。2026-12-04 18:09 已用 sudo 安装 Gazebo 11.10.2 + Xvfb；headless 相机 smoke 成功（640×480，mean 121.86/std 66.53，与本地同模型一致）。Gazebo 进程测试后已停止，无残留；后续批量/parity 用 `task_guard --class gazebo`。
- 后续批量/parity 建议在租赁机安装 Gazebo 后进行；本地只做单场景调试/GUI。

## 6. 产物

- 工具：`tools/split_visual_obj.py`、`tools/bake_atlas.py`、`tools/habitat_render.py`、`tools/gz_capture.py`
- 诊断截图：`/tmp/gz_*`、`/tmp/hab_pose220.png`
- 当前状态：**未完成高质量修复**；已定位到多材质/纹理映射，几何与坐标可用。
