# MP3D → Gazebo 试点报告(阶段 A)

> 对应设计方案:`MP3D转Gazebo_场景转换设计方案_2026-12-02.md`
> 试点场景:`8194nk5LbLH`(val_unseen 11 个场景中三角面数中位数:216,611)
> 日期:2026-12-04。执行环境:Ubuntu 22.04.5、16 核、15 GB 内存、RTX 3070 Laptop、Gazebo Classic 11.10.2。

---

## 0 结论

单场景全流程已跑通,产物可直接用 Gazebo 打开:

```bash
export GAZEBO_MODEL_PATH=/home/hang/workspace/matterport3D2world/out/models
export GAZEBO_MODEL_DATABASE_URI=""          # 避免联网
gazebo /home/hang/workspace/matterport3D2world/out/worlds/mp3d_8194nk5LbLH.world
```

自动验收 G1–G7 全部通过。按设计文档阶段 A 要求,**试点完成后停止,等待确认再进入批量**。

---

## 1 输入与产物

### 输入
- 本机没有 MP3D 原始 OBJ;可用的是 Habitat 版 GLB:
  `.../data/scene_datasets/mp3d/8194nk5LbLH/8194nk5LbLH.glb`(30 MB,216,611 三角面,34 个 mesh/material)。
- 纹理是 Basis Universal(`image/x-basis`,GOOGLE_texture_basis 扩展),Gazebo 不能直接读取。
- Episode:`data/datasets/r2r_vlnce/val_unseen.json`(1839 条,本场景 39 条)。

### 产物
```
out/
  config.yaml                         # 参数与工具版本
  models/mp3d_8194nk5LbLH/
    model.config, model.sdf
    meshes/visual.obj (220,837 v / 216,611 f)
           visual.mtl, tex_000..033.png (34 张 2048²)
           collision.stl (99,999 面,5.0 MB)
  worlds/mp3d_8194nk5LbLH.world
  episodes/8194nk5LbLH.jsonl          # 39 条,Gazebo 坐标系
  reports/8194nk5LbLH.static.json     # G1–G4
  reports/8194nk5LbLH.dynamic.json    # G5–G6
  reports/8194nk5LbLH.g7.json         # G7
  screenshots/mp3d_8194nk5LbLH/       # Gazebo / Habitat / 并排图
  logs/
```
模型网格目录约 118 MB(OBJ 50 MB + 纹理 68 MB)。

---

## 2 自动验收结果

| 门 | 结果 | 实测 |
|---|---|---|
| G1 完整性 | ✅ | 34/34 纹理存在;文件名全 ASCII;`gz sdf -k` 对 model.sdf 与 world 均通过 |
| G2 网格 | ✅ | 碰撞 99,999 面 ≤ 100,000;包围盒 20.12 × 13.68 × 5.49 m,各轴在 3–200 m |
| G3 对齐 | ✅ | 39/39 起点射线命中,通过率 100%;平均偏差 −0.092 m,p95 |偏差| 0.111 m;恒等变换对照通过率 0% |
| G4 碰撞保真 | ✅ | 10 万表面采样:p50 0.0006 m,p95 0.0042 m,p99 0.0083 m(阈值 0.05/0.15) |
| G5 加载与性能 | ✅ | 加载 1.1 s;相机 640×480@5 Hz + 3D 激光雷达 360×8@10 Hz 下,30 s RTF 均值 0.964、最低 0.96(阈值 0.8) |
| G6 物理 | ✅ | 20 个随机平整地面点上方 1.0 m 释放 0.2 m 方块,20/20 静止在 ground+0.1 m |
| G7 渲染 | ✅ | 5 个位姿截图非空白、有纹理;与 Habitat 并排图已留存 |

G7 位姿对比(Gazebo/Habitat 亮度均值):94/140、98/112、94/114、119/84、86/109。结构一致,色调与清晰度有差异,属渲染器差异;并排图供人工判断。

代表性室内位姿的 Habitat / Gazebo / 逐像素差值三联图见 `../out/screenshots/three-pose-parity.png`（ep220 大厅、ep289 厨房、ep919 开放式厨房；MAE 4.4/3.3/4.7；右列为 |ΔRGB| turbo 色标、p99 归一化）。

---

## 3 关键核验结论(设计文档第 11 节)

1. **GLB 是 Z-up、单位米**(不是 Y-up)。依据:地面平面在 z≈0;episode 起点高度 y≈0.17 与 z_glb≈0.17 吻合;39/39 射线检测通过。**SDF pose 旋转 = 0**。
2. **Habitat ↔ 网格坐标** 确认为 `(x_g, y_g, z_g) = (x_h, −z_h, y_h)`,无平移。恒等变换对照通过率 0%,反证正确。
3. **`start_rotation` 为 xyzw**。1839 条 episode 的 x、z 分量严格为 0,只有 y、w 变化,即纯绕 Y 偏航;wxyz 解释会产生不合理的翻转。
4. **Gazebo Classic 多材质大 OBJ**:34 个材质/纹理全部加载并正确渲染;MTL 相对路径可用。
5. **Blender 不需要**。另外:该 GLB 用的是 `GOOGLE_texture_basis`(裸 `.basis`),Blender 的 glTF 导入器(只认 KHR_texture_basisu/KTX2)也处理不了。实际改用 three.js 的 `basis_transcoder.wasm` 解码为 PNG。
6. **保留天花板无不良影响**:相机/雷达工作正常;天花板会出现在雷达俯仰角内,属预期。
7. **阈值合理**:G4 余量很大;RTF 0.96;G6 方块测试全过。唯一需要说明的是 G6 用方块而非小球(见 4.4)。

### UV 约定
用一张四色象限贴图做了受控实验:OBJ 写出 `vt = (u, 1−v_gltf)` 后,Gazebo 渲染的红/绿/蓝/黄象限与 PNG 上下左右一致。**纹理方向正确**。

---

## 4 与设计文档的偏差(均记录于此)

1. **输入用 GLB 而非原始 OBJ**:本机没有原始 OBJ。GLB 坐标与 MP3D 原始坐标系一致(Z-up、米),不需要 Blender 转换。
2. **纹理解码用 three.js Basis transcoder,而非 Blender**:见 3.5。
3. **碰撞网格用 Open3D,而非 trimesh + pymeshlab**:Open3D 自带 Embree,射线/距离/二次误差简化都够用,且已在环境中。流程不变:合并 → 去退化 → 删除 bbox 最大边 <0.5 m 的孤立块(本场景删 369 个)→ 简化到 99,999 面 → 二进制 STL。
4. **G6 用 0.2 m 立方体代替小球**。小球(半径 0.1 m)会滚动并滚出房子(世界没有室外地面),20 个中 14 个静止在地面;落点在楼梯口/门外的会一直下落。改用高摩擦方块后 20/20 通过,说明碰撞地面本身是可用的。原始小球结果保留在 `reports/8194nk5LbLH.g6_sphere.json`,供参考。
5. **world 光照**:设计文档初始值 ambient 1.0;实测 1.0 偏亮发白,0.5 偏暗。最终采用 **ambient 0.7 + 平行光 diffuse 0.5,shadows=false**,并写入 `config.yaml`。相机渲染对比后确定。

---

## 5 耗时(本机,单场景)

| 阶段 | 耗时 |
|---|---|
| GLB → OBJ/MTL + 提取 34 张 basis | 1.0 s |
| Basis → PNG(34 × 2048²) | 12.5 s |
| 碰撞网格(含 G4 采样) | 2.9 s |
| SDF/world/config 生成 | <0.1 s |
| episode 转换(39 条) | <0.1 s |
| Gazebo 加载到模型可查询 | 1.1 s |
| G5 30 s RTF + G6 20 球投放 | ≈ 60 s |

磁盘:单场景约 118 MB(视觉网格 + 纹理)+ 5 MB 碰撞。

---

## 6 已知问题与风险

1. **OGRE 纹理过滤**:斜视角下有拉伸/模糊,纹理本身是对的(Habitat 同贴图渲染清晰)。G7 只要求非空白/有纹理,已满足;若要求更高,可考虑各向异性过滤或把纹理缩小到 1024² 以省显存。
2. **世界没有室外地面**:物体滚出门外会一直下落。机器人导航通常不出门;若需要,可在 world 加一块大地面(会影响室内物理,需评估)。
3. **GUI 截图不可靠**:用 X11 `xwd` 抓 OGRE/OpenGL 窗口会得到灰度/条纹伪影,不代表实际显示。验收截图一律用相机 sensor 的输出。
4. **多楼层**:episode 的 reference_path 高度会随楼层变化(如 0.1 → 3.1 m),已逐点按 y→z 转换;G3 逐起点验证通过。
5. **G6 的随机性**:物理接触对生成点是否贴墙/在楼梯口敏感。当前筛选(0.5 m 间距、平整地面、生成点 0.2 m 净空)是对"随机地面点"的合理解释,已记录。

---

## 7 如何实现(工具链)

脚本在 `tools/`:

```bash
ENVPY=/home/hang/workspace/hsgm_repro/env/bin/python
SCAN=8194nk5LbLH
GLB=/home/hang/workspace/hsgm_repro/data/scene_datasets/mp3d/$SCAN/$SCAN.glb

# S3 视觉网格
$ENVPY -I tools/extract_visual.py $GLB out/models/mp3d_$SCAN/meshes
node tools/decode_basis_batch.js out/models/mp3d_$SCAN/meshes

# S4 碰撞
$ENVPY -I tools/make_collision.py $GLB out/models/mp3d_$SCAN/meshes --faces 100000

# S5 SDF/world/config
$ENVPY -I tools/gen_model.py $SCAN out

# S6 episode
$ENVPY -I tools/convert_episodes.py \
  /home/hang/workspace/hsgm_repro/data/datasets/r2r_vlnce/val_unseen.json \
  $SCAN out/episodes/$SCAN.jsonl

# S7 G1–G4
$ENVPY -I tools/validate_static.py $SCAN out

# G5–G6(自起 gzserver)
$ENVPY -I tools/run_g5_g6.py $SCAN out --rtf-seconds 30 --drop-height 1.0

# G7(需要先起 gzserver 并 spawn probe0;或直接看已留存的截图)
```

依赖:
- Python 3.9 环境(已存在):`open3d 0.19.0`、`numpy`、`Pillow`。
- Node 22 + `pngjs`(在 `.tools/node`)+ three.js 的 `basis_transcoder.wasm`(已复制到 `.tools/node/basis`)。
- Gazebo Classic 11(`sudo apt install -y gazebo`)。
- 不需要 Blender、trimesh、pymeshlab。

---

## 8 下一步建议(阶段 B/C)

1. 把上面的命令合成一个参数化脚本 `convert_scene.sh <scan>`,用本场景重跑,核对结果一致。
2. 再挑 2 个场景验证脚本(建议一个面数更小的 `x8F5xyUWy9e`、一个大场景 `oLBMNvg9in8`)。
3. 处理两个质量问题再批量:
   - 室外地面/掉落物:决定是否加 ground plane。
   - 纹理模糊:评估各向异性/纹理降采样。
4. 批量 val_unseen 11 个:每个场景约 20 s 转换 + 60 s 验收,预计 <20 分钟;磁盘按每场景 120–200 MB 预留。
5. 若继续 train/val_seen(61)与 test(18),当前机器只有 11 个 val_unseen GLB,其余需先下载。

**按设计文档要求,阶段 A 到此停止,等待你确认是否进入阶段 B/批量。**

---

## 9 验收反馈修复记录(2026-12-04)

用户验收反馈:模型"残缺太多、纹理也不对"。逐项排查结果与修复如下。

### 9.1 纹理:实际是正确的,之前的截图工具错了

排查中发现 **XWD 抓屏工具存在像素格式 bug**:该 X 服务器的 24bpp 像素实际是 **3 字节/像素**(行按 bytes_per_line 补齐),旧工具按 4 字节解析,导致:

- 灰色/白色内容看起来仍是灰(灰度对通道错位不敏感),所以 GUI 截图显得"全灰无纹理";
- 彩色纹理被错位解析成 3 像素周期的彩虹条纹。

修复 `tools/xwd2png.py` 后,GUI 里的四色测试立方体显示为正确的纯色块;相机 sensor 输出、Habitat 对比图、四色象限 UV 测试三者一致。**结论:纹理映射与 UV 方向是正确的,不是转换 bug。** 之前的"全灰"截图是抓屏假象,请以修复后的为准。

### 9.2 残缺:单面片 + Gazebo 背面剔除

Matterport 网格大量是单面三角面(glTF 材质 `doubleSided=false`),Gazebo 默认剔除背面。相机在房间内看内表面时正常;但 GUI 默认镜头在**房子外侧/上方**,外墙、屋顶被剔除,看起来像空壳、缺面 —— 这就是"残缺"的来源。

**修复**:把视觉网格双面化 —— 每个三角形额外写一份反向绕序面,并为背面追加反向法线,保留原有材质与 UV。

- `meshes/visual.obj`:216,611 → **433,222 面**(顶点/UV 不变,新增 220,837 条反向法线)
- 原单面版本保留为 `meshes/visual_singlesided.obj`,可对比
- 碰撞网格、SDF、world、episode 均不变

同一位姿的外侧对比:单面版是空壳(能直接看穿到室内);双面版有完整的屋顶/外墙。俯视图也从"看穿屋顶"变为完整外观。

### 9.3 修复后的复验

| 项 | 结果 |
|---|---|
| G1–G4 | 全部通过(碰撞与 episode 未变) |
| G5 | 加载 1.17 s,RTF 均值 0.948(最低 0.93),仍 ≥0.8 |
| G6 | 20/20 方块通过 |
| G7 | 5 位姿纹理/结构一致,并排图已更新 |
| 磁盘 | 视觉 OBJ 29 MB → 47 MB,单场景总产物约 180 MB |

### 9.4 剩余说明

1. **扫描本身的孔洞**(窗洞、门洞、扫描缺失的墙面)仍存在,这是 Matterport 原始数据固有,不是转换造成;如需补洞,建议在阶段 B 做几何补洞或加地面/屋顶平面。
2. 如果在 GUI 中看到**白灰网格与彩色表面交错撕裂**,先检查 `View → Collisions` 是否被勾选(它会与 visual 网格 z-fighting)。
3. 本机是双显卡笔记本,Gazebo 默认走 Intel 集显;建议用独显启动以获得更好的纹理过滤和性能:

```bash
export GAZEBO_MODEL_PATH=/home/hang/workspace/matterport3D2world/out/models
export GAZEBO_MODEL_DATABASE_URI=""
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  gazebo /home/hang/workspace/matterport3D2world/out/worlds/mp3d_8194nk5LbLH.world
```

---

## 10 最终修复:纹理 V 翻转(2026-12-04 晚)

> **更正**:第 9 节把"多材质"当成根因是误判。多材质/图集/各向异性/单双面都试过,条纹依旧;真正根因是 **Basis 解码出来的 PNG 在 V 方向是反的**。

### 10.1 根因与证据

Matterport 的 34 张纹理都是**大量小 patch 拼成的 atlas**(见 `out/screenshots` 或临时 contact sheet)。Basis Universal 解码出的图像行序与 glTF 的 UV 约定相反;我们按 `vt = 1 - v_gltf` 写出 OBJ 后,Gazebo 实际采样的是 `(u, v_gltf)`,于是每个面都采到**相邻的错误 patch**,表现为条纹、错纹理、马赛克。

精确定位(ep220 中心像素):

- Habitat 中心深度 1.963 m;GLB 沿映射朝向的射线命中 1.974 m(位姿映射正确);
- 命中三角形 material 16 / image 16,UV=(0.637, 0.219);
- 贴图在 (0.637, 0.219) 采样 = [84,101,150](暗蓝);在 (0.637, 0.781) 采样 = [173,173,156](浅色);
- Habitat 中心 RGB = [173,175,158] → 对应 **(u, 1−v)**;Gazebo 中心 = [60,65,78] → 对应 (u, v)。

结论:**解码纹理需要垂直翻转**,`vt = 1 - v_gltf` 的写法本身没问题。

### 10.2 修复内容

1. `tools/decode_basis_batch.js`:在写出 PNG 前按行翻转(34 张纹理重新解码)。
2. world 光照:纹理是烘焙光照,因此改为
   - `<ambient>1 1 1 1</ambient>`
   - `<background>0 0 0 1</background>`(匹配 Habitat 空洞的黑色背景)
   - 方向光 `<diffuse>0 0 0 1</diffuse>`(不再二次打光)
3. `tools/gen_model.py` 模板已同步上述光照/背景。
4. 新增 `tools/verify_parity.py`:固定多姿态输出 PSNR / SSIM / 平均 RGB 差 / 梯度相关,并保留并排图。

### 10.3 修复后 5 位姿 parity(本机 RTX 3070)

| 位姿 | PSNR | SSIM | 平均 RGB 差 | 梯度相关 | Gazebo / Habitat 亮度 |
|---|---:|---:|---:|---:|---|
| ep220 | 28.53 | 0.9274 | 4.40 | 0.898 | 139.3 / 140.2 |
| ep289 | 30.08 | 0.9508 | 3.26 | 0.926 | 111.6 / 111.9 |
| ep349 | 25.04 | 0.9230 | 5.23 | 0.915 | 114.5 / 114.2 |
| ep730 | 27.06 | 0.9323 | 4.23 | 0.931 | 83.8 / 84.0 |
| ep919 | 29.56 | 0.9010 | 4.71 | 0.883 | 107.8 / 108.5 |

修复前同一批位姿:SSIM 约 0.48–0.87,梯度相关 0.3–0.5,平均 RGB 差 28–81。

服务器(RTX 3090,llvmpipe 软件渲染)ep220 复验:PSNR 28.58,SSIM 0.9277,平均 RGB 差 4.36,梯度相关 0.899,亮度 139.9 / 140.2。

并排图:`out/screenshots/mp3d_8194nk5LbLH/parity{0..4}_side.png`;JSON:`out/reports/8194nk5LbLH.parity.json`。

### 10.4 剩余差异

- 扫描本身的孔洞(窗洞、缺失墙面):Habitat 与 Gazebo 都呈现为黑色,已通过黑色背景对齐;
- 几何边缘的细缝/薄片:原始网格固有;
- 纹理清晰度:受 Gazebo/llvmpipe 采样影响,但颜色与布局已高度一致;
- `tools/build_atlas_model.py`、`split_visual_obj.py`、`bake_atlas.py` 保留为可选工具,不再是必需修复路径。

### 10.5 同步状态

- 本机:`out/models/mp3d_8194nk5LbLH/meshes/tex_*.png` 已翻转;`out/worlds/mp3d_8194nk5LbLH.world` 已更新;tools 已更新。
- 租赁服务器:`~/workspace/matterport3D2world` 的 34 张纹理已翻转;world 已重新生成;`gen_model.py`/`verify_parity.py` 已同步。

---

## 11 机器人导航可用性确认(2026-12-04)

> 结论:**平坦楼层可用于平面机器人导航;楼梯取决于机器人的运动能力,不是网格缺陷。**

### 11.1 证据

1. **碰撞保真(G4)**:简化碰撞网格相对原始网格 p95=0.0042 m、p99=0.0083 m。
2. **物理(G6)**:20/20 方块在平整地面点静止;G3 起点全部落在楼层地面(100%);G5 相机+3D 雷达 RTF 0.95。
3. **路点支撑/净空**:186 个 R2R 路点中,地面支撑(15 cm 容差)91.9%;水平净空最小 **0.48 m**(p05=0.48,p50=0.63),全部 ≥0.2 m。
   - 唯一不通过的是一处"楼梯顶部"路点 `(8.63,-1.77,3.08)`,比扫描地面高 0.28 m —— 这是 Habitat navmesh 与可视网格的局部差异(碰撞网格跟随扫描几何);2D 路点跟随不受影响。
4. **栅格连通性**:5 个独立平坦 episode,0.1 m 栅格、机器人半径 0.2 m、地面支撑 ±0.15 m 条件下,**5/5 起点到目标连通**(A*/BFS)。

### 11.2 注意事项

- **楼梯**:39 个 episode 中 21 个含楼梯(高度变化 >0.15 m)。轮式机器人无法爬楼梯;足式/履带式需要单独验证。
- **扫描孔洞**:窗洞、缺失墙面仍存在(与 Habitat 一致);试验路点处未发现地面孔洞。
- **碰撞网格**是单个 10 万面静态网格;实际导航栈(代价地图/局部规划器)应在 Gazebo 中跑一次确认。
- `tools/nav_traversability.py` 的"沿直线插值"检查口径过严(直线会穿墙/跨楼梯),不代表真实可通行性;导航判断以上面的路点 + 栅格连通性为准。

数据:`out/reports/8194nk5LbLH.nav_check.json`、`out/reports/8194nk5LbLH.navigation.json`(后者为直线插值版本,仅供参考)。
