import json, os, shutil, math
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXP = os.path.join(ROOT, "out", "experiments", "global_node_deepseek_stage0")
RUN = os.path.join(EXP, "stage_a", "runs", "1148", "chain3")
OUT = os.path.join(ROOT, "out", "demo_bev")
os.makedirs(os.path.join(OUT, "frames"), exist_ok=True)

# map
img = Image.open(os.path.join(EXP, "occupancy.pgm")).convert("L")
img.save(os.path.join(OUT, "map.png"))
g = json.load(open(os.path.join(EXP, "global_nodes.json")))
grid = g["grid"]

# graph (nodes + undirected edge pairs)
nodes = [
    {"id": n["id"], "x": n["xyz"][0], "y": n["xyz"][1],
     "portal": bool(n["portal"]), "room": n["room"],
     "clear": n["clearance"]}
    for n in g["nodes"]
]
edges = [[e["a"], e["b"]] for e in g["edges"]]

# odom
odom = []
with open(os.path.join(RUN, "odom.csv")) as f:
    next(f, None)
    for line in f:
        p = line.strip().split(",")
        if len(p) == 4:
            odom.append([float(v) for v in p])

# decisions
decisions = [json.loads(l) for l in open(os.path.join(RUN, "decisions.jsonl"))]
meta = json.load(open(os.path.join(RUN, "run_meta.json")))
goal = json.load(open(os.path.join(RUN, "goal.json")))

# frames + timestamps -> approximate sim time by frame mtime fraction
frame_files = sorted(os.listdir(os.path.join(RUN, "frames")))
frames = []
for i, fn in enumerate(frame_files):
    src = os.path.join(RUN, "frames", fn)
    shutil.copyfile(src, os.path.join(OUT, "frames", fn))
    frames.append({"file": "frames/" + fn, "mtime": os.path.getmtime(src), "decision": i})
if frames and odom:
    t0, t1 = frames[0]["mtime"], frames[-1]["mtime"]
    tl = odom[-1][0]
    for fr in frames:
        fr["sim"] = 0.0 if t1 <= t0 else (fr["mtime"] - t0) / (t1 - t0) * tl

# nav path for the first goal, if present
nav_path = None
np_path = os.path.join(RUN, "nav_paths", "001.json")
if os.path.exists(np_path):
    nav_path = [[p["x"], p["y"]] for p in json.load(open(np_path))["poses"]]

# metrics
final = odom[-1][1:4] if odom else None
gx, gy, gz = goal["goal_xyz"]
final_dist = math.hypot(final[0] - gx, final[1] - gy) if final else None
path_len = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(odom, odom[1:]))
maxv = 0.0
for (ta, xa, ya, _), (tb, xb, yb, _) in zip(odom, odom[1:]):
    dt = tb - ta
    if dt > 1e-9:
        maxv = max(maxv, math.hypot(xb - xa, yb - ya) / dt)

data = {
    "episode": 1148,
    "instruction": meta.get("instruction", ""),
    "subgoals": meta.get("config", {}).get("subgoals", []),
    "start": meta.get("start_pose"),
    "goal": [gx, gy],
    "goal_radius": goal.get("goal_radius", 3.0),
    "map": {"png": "map.png", "origin": grid["origin"],
            "res": grid["res"], "nx": grid["nx"], "ny": grid["ny"]},
    "graph": {"nodes": nodes, "edges": edges},
    "odom": odom,
    "decisions": decisions,
    "frames": frames,
    "nav_path": nav_path,
    "final": final,
    "final_dist": final_dist,
    "path_len": path_len,
    "max_speed": maxv,
    "elapsed": odom[-1][0] if odom else 0.0,
    "outcome": "stopped",
    "decisions_count": len(decisions),
}
json.dump(data, open(os.path.join(OUT, "data.json"), "w"))
print(json.dumps({
    "out": OUT, "nodes": len(nodes), "edges": len(edges),
    "odom": len(odom), "decisions": len(decisions), "frames": len(frames),
    "final_dist": round(final_dist, 2) if final_dist else None,
    "path_len": round(path_len, 2), "elapsed": round(data["elapsed"], 1),
    "sizes": {k: os.path.getsize(os.path.join(OUT, k)) for k in ("data.json", "map.png")}
}, indent=2))
