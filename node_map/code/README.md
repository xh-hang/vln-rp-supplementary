# 节点图核心源码与测试

本目录是累计节点地图的可测试核心实现。依赖：Python 3.9+、numpy、Pillow、scipy。

| 文件 | 作用 |
|---|---|
| `scene_node_store.py` | 节点/区域/10 cm 体素/因果查询 |
| `native_node_memory.py` | 候选与节点绑定、物体/门/障碍格 |
| `dual_bev.py` | 双尺度图渲染（全局概览 + 16 m 局部） |
| `inspect_scene_nodes.py` | 轨迹/渲染辅助 |
| `global_node_atlas.py` | 离线指令图归档与查询 |
| `map_adapter.py` | 原生决策挂接；不改候选、A*、编号与 STOP |
| `node_model_input.py` | 离线请求构建；不访问网络 |

## 测试

```bash
cd node_map/code
PYTHONPATH=. /home/hang/workspace/hsgm_repro/env/bin/python -B -m unittest test_scene_node_store test_dual_bev -v
```

当前 5 项测试全部通过：因果查询、体素合并、世界坐标投影、双尺度局部尺度、请求附带完整 PNG 而非预览图。

`map_adapter.py` 是嵌入原生 HSGM 的挂接层，完整运行需要上游 HSGM 环境；本目录测试只覆盖不依赖模拟器的核心表示与渲染。
