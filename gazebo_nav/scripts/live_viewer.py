#!/usr/bin/env python3
"""Live Gazebo + BEV viewer: MJPEG streams and a small live page.

Run on the rental server with ROS2 sourced. The page is served on --port;
tunnel it locally, e.g.:
  ssh -N -L 8090:localhost:8090 -p 15288 ajifang@183.220.246.35
then open http://localhost:8090/
"""

from __future__ import annotations

import argparse
import io
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage, LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2

W, H = 640, 445
LOCK = threading.Lock()
FRAMES = {"bev": None, "navmap": None,
          "front": None, "left": None, "right": None}
STATUS = {}
POSE = None
GRAPH = {}
MAP_IMG = None
RUN_DIR = ""
GOAL = None
GOAL_RADIUS = 3.0
INSTRUCTION = ""
SUBGOALS = []
COSTMAPS = {}   # "global"/"local" -> {"info", "data", "t"}
SCAN = None
PLAN_XY = []
LOCAL_PLAN_XY = []


def colorize_map(pgm_path):
    img = Image.open(pgm_path).convert("L").resize((W, H), Image.NEAREST)
    a = np.array(img)
    rgb = np.zeros((H, W, 3), dtype=np.uint8)
    rgb[a >= 240] = (22, 42, 38)
    rgb[(a < 240) & (a >= 180)] = (34, 58, 53)
    rgb[a < 180] = (6, 11, 12)
    return Image.fromarray(rgb)


def px(wx, wy):
    ox, oy = GRAPH["grid"]["origin"]
    res = GRAPH["grid"]["res"]
    nx, ny = GRAPH["grid"]["nx"], GRAPH["grid"]["ny"]
    return (
        (wx - ox) / res * (W / nx),
        (oy + ny * res - wy) / res * (H / ny),
    )


def read_odom_csv():
    pts = []
    path = os.path.join(RUN_DIR, "odom.csv")
    try:
        with open(path) as f:
            next(f, None)
            for line in f:
                p = line.strip().split(",")
                if len(p) == 4:
                    pts.append((float(p[0]), float(p[1]), float(p[2]), float(p[3])))
    except OSError:
        pass
    return pts


def last_decision():
    path = os.path.join(RUN_DIR, "decisions.jsonl")
    row = None
    try:
        with open(path) as f:
            for line in f:
                try:
                    row = json.loads(line)
                except Exception:
                    pass
    except OSError:
        pass
    return row


def render_bev():
    global MAP_IMG
    if MAP_IMG is None:
        return None
    img = MAP_IMG.copy()
    d = ImageDraw.Draw(img)
    by_id = {n["id"]: n for n in GRAPH.get("nodes", [])}
    for e in GRAPH.get("edges", []):
        a, b = by_id.get(e["a"]), by_id.get(e["b"])
        if not a or not b:
            continue
        x1, y1 = px(a["xyz"][0], a["xyz"][1])
        x2, y2 = px(b["xyz"][0], b["xyz"][1])
        d.line([x1, y1, x2, y2], fill=(44, 76, 73), width=1)
    for n in GRAPH.get("nodes", []):
        x, y = px(n["xyz"][0], n["xyz"][1])
        c = (242, 180, 90) if n.get("portal") else (61, 102, 97)
        d.ellipse([x - 1.5, y - 1.5, x + 1.5, y + 1.5], fill=c)
    odom = read_odom_csv()
    if len(odom) > 1:
        pts = [px(o[1], o[2]) for o in odom]
        d.line(pts, fill=(70, 200, 200), width=2)
    if GOAL:
        gx, gy = px(GOAL[0], GOAL[1])
        r = GOAL_RADIUS / GRAPH["grid"]["res"] * (W / GRAPH["grid"]["nx"])
        d.ellipse([gx - r, gy - r, gx + r, gy + r], outline=(239, 107, 90), width=1)
        d.line([gx - 6, gy, gx + 6, gy], fill=(239, 107, 90), width=1)
        d.line([gx, gy - 6, gx, gy + 6], fill=(239, 107, 90), width=1)
        d.text((gx + 8, gy - 14), "GOAL", fill=(239, 107, 90))
    dec = last_decision()
    pose = POSE
    if pose is None and odom:
        pose = (odom[-1][1], odom[-1][2], odom[-1][3])
    if dec and dec.get("node_xyz"):
        tx, ty = px(dec["node_xyz"][0], dec["node_xyz"][1])
        d.ellipse([tx - 7, ty - 7, tx + 7, ty + 7], outline=(242, 180, 90), width=2)
        d.text((tx + 9, ty - 14), "TARGET %s" % dec.get("node_id"), fill=(242, 180, 90))
    if pose:
        x, y = px(pose[0], pose[1])
        yaw = pose[2]
        fx, fy = math.cos(yaw), -math.sin(yaw)
        nx, ny = -fy, fx
        d.polygon(
            [(x + fx * 9, y + fy * 9),
             (x - fx * 5 + nx * 5, y - fy * 5 + ny * 5),
             (x - fx * 5 - nx * 5, y - fy * 5 - ny * 5)],
            fill=(47, 212, 176),
        )
    d.rectangle([10, H - 20, 10 + 2 / GRAPH["grid"]["res"] * (W / GRAPH["grid"]["nx"]), H - 17],
                fill=(139, 160, 162))
    d.text((14, H - 36), "2 m", fill=(139, 160, 162))
    return img


def _costmap_rgb(cm):
    """OccupancyGrid costmap -> RGB (row 0 = y_min, flipped for display)."""
    info = cm["info"]
    data = cm["data"]
    gw, gh = info.width, info.height
    rgb = np.zeros((gh, gw, 3), dtype=np.uint8)
    d = data.astype(np.int16)
    free = d == 0
    unk = d < 0
    lethal = d >= 99
    infl = (d > 0) & (d < 99)
    rgb[unk] = (9, 13, 15)
    rgb[free] = (30, 72, 60)
    if infl.any():
        t = np.clip(d.astype(np.float32) / 98.0, 0.0, 1.0)[infl]
        lo = np.array([38, 80, 66], dtype=np.float32)
        hi = np.array([214, 150, 78], dtype=np.float32)
        rgb[infl] = (lo * (1.0 - t[:, None]) + hi * t[:, None]).astype(np.uint8)
    # Only paint obstacles near navigable space; the huge non-floor exterior
    # of the scene would otherwise flood the map in red.
    near = free.copy()
    if free.any():
        for _ in range(6):
            near[1:, :] |= near[:-1, :]
            near[:-1, :] |= near[1:, :]
            near[:, 1:] |= near[:, :-1]
            near[:, :-1] |= near[:, 1:]
    rgb[lethal & ~near] = (26, 30, 32)
    rgb[lethal & near] = (233, 93, 75)
    # Row 0 of an OccupancyGrid is at the minimum y (origin), so flip for
    # an image whose top is +y.
    return Image.fromarray(np.ascontiguousarray(rgb[::-1]))


def _cm_metrics(cm):
    d = cm["data"].astype(np.int16)
    total = max(1, d.size)
    return {
        "free_pct": round(float((d == 0).sum()) / total * 100.0, 1),
        "lethal_pct": round(float((d >= 99).sum()) / total * 100.0, 1),
        "inflated_pct": round(float(((d > 0) & (d < 99)).sum()) / total * 100.0, 1),
    }


def render_static_navmap():
    """Fallback when the global costmap is not published (lifecycle/TF issue):
    show the offline static map with the navigation overlays, never the green
    local-costmap-only view."""
    if MAP_IMG is None:
        img = Image.new("RGB", (W, H), (9, 15, 18))
        d = ImageDraw.Draw(img)
        d.text((16, 16), "waiting for navigation map ...", fill=(139, 160, 162))
        return img
    img = MAP_IMG.copy()
    d = ImageDraw.Draw(img)
    with LOCK:
        scan = SCAN
        plan = list(PLAN_XY)
        local_plan = list(LOCAL_PLAN_XY)
        pose = POSE
    if pose is not None and scan is not None:
        px0 = pose[0] + 0.15 * math.cos(pose[2])
        py0 = pose[1] + 0.15 * math.sin(pose[2])
        for i in range(0, min(len(scan["ranges"]), 720)):
            r = scan["ranges"][i]
            if not math.isfinite(r) or r < 0.14 or r > scan["range_max"] * 0.995:
                continue
            a = pose[2] + scan["angle_min"] + i * scan["angle_inc"]
            d.point(px(px0 + r * math.cos(a), py0 + r * math.sin(a)),
                    fill=(74, 224, 212))
    if len(plan) > 1:
        d.line([px(x, y) for x, y in plan], fill=(242, 180, 90), width=2)
    if len(local_plan) > 1:
        d.line([px(x, y) for x, y in local_plan], fill=(255, 96, 220), width=2)
    if GOAL:
        gx, gy = px(GOAL[0], GOAL[1])
        r = GOAL_RADIUS / GRAPH["grid"]["res"] * (W / GRAPH["grid"]["nx"])
        d.ellipse([gx - r, gy - r, gx + r, gy + r],
                  outline=(239, 107, 90), width=1)
    dec = last_decision()
    if dec and dec.get("target_xyz"):
        tx, ty = px(dec["target_xyz"][0], dec["target_xyz"][1])
        d.ellipse([tx - 6, ty - 6, tx + 6, ty + 6],
                  outline=(242, 180, 90), width=2)
    if pose is not None:
        x, y = px(pose[0], pose[1])
        yaw = pose[2]
        fx, fy = math.cos(yaw), -math.sin(yaw)
        nx, ny = -fy, fx
        d.polygon([(x + fx * 9, y + fy * 9),
                   (x - fx * 5 + nx * 5, y - fy * 5 + ny * 5),
                   (x - fx * 5 - nx * 5, y - fy * 5 - ny * 5)],
                  fill=(47, 212, 176))
    d.rectangle([8, 8, 330, 32], fill=(20, 22, 24))
    d.text((12, 12), "STATIC MAP · global costmap unavailable",
           fill=(240, 200, 80))
    return img


def render_navmap():
    """The live navigation map: rolling costmap + lidar scan + global plan."""
    with LOCK:
        cm = COSTMAPS.get("global") or COSTMAPS.get("local")
        lcm = COSTMAPS.get("local")
        scan = SCAN
        plan = list(PLAN_XY)
        local_plan = list(LOCAL_PLAN_XY)
        pose = POSE
    if cm is None:
        img = Image.new("RGB", (W, H), (9, 15, 18))
        d = ImageDraw.Draw(img)
        d.text((16, 16), "waiting for /global_costmap/costmap ...",
               fill=(139, 160, 162))
        d.text((16, 38), "SLAM nav map = live costmap + /scan + /plan",
               fill=(74, 92, 94))
        return img

    if COSTMAPS.get("global") is None:
        return render_static_navmap()
    info = cm["info"]
    gw, gh = info.width, info.height
    res = info.resolution
    ox = info.origin.position.x
    oy = info.origin.position.y
    scale = min(W / float(gw), H / float(gh))
    dw = max(1, int(round(gw * scale)))
    dh = max(1, int(round(gh * scale)))
    offx = (W - dw) // 2
    offy = (H - dh) // 2

    img = Image.new("RGB", (W, H), (7, 11, 13))
    img.paste(_costmap_rgb(cm).resize((dw, dh), Image.NEAREST), (offx, offy))
    d = ImageDraw.Draw(img)

    def cm_px(wx, wy):
        cx = (wx - ox) / res * scale
        cy = (wy - oy) / res * scale
        return offx + cx, offy + dh - cy

    # Lidar scan (lidar is 0.15 m ahead of base_footprint at z=0.50).
    if scan is not None and pose is not None:
        px0 = pose[0] + 0.15 * math.cos(pose[2])
        py0 = pose[1] + 0.15 * math.sin(pose[2])
        rng = scan["ranges"]
        rmax = scan["range_max"]
        for i in range(0, min(len(rng), 720), 1):
            r = rng[i]
            if not math.isfinite(r) or r < 0.14 or r > rmax * 0.995:
                continue
            a = pose[2] + scan["angle_min"] + i * scan["angle_inc"]
            d.point(cm_px(px0 + r * math.cos(a), py0 + r * math.sin(a)),
                    fill=(74, 224, 212))

    # Global plan from Nav2's SmacPlanner2D.
    if len(plan) > 1:
        d.line([cm_px(x, y) for x, y in plan], fill=(242, 180, 90), width=2)

    # Local plan from DWB (the trajectory the controller is actually following).
    if len(local_plan) > 1:
        lpts = [cm_px(x, y) for x, y in local_plan]
        d.line(lpts, fill=(8, 8, 10), width=5)
        d.line(lpts, fill=(255, 96, 220), width=3)
        ex, ey = lpts[-1]
        d.ellipse([ex - 4, ey - 4, ex + 4, ey + 4], fill=(255, 96, 220))

    # Goal (R2R 3 m radius) and the LLM's current target node.
    if GOAL:
        gx, gy = cm_px(GOAL[0], GOAL[1])
        r = GOAL_RADIUS / res * scale
        d.ellipse([gx - r, gy - r, gx + r, gy + r],
                  outline=(239, 107, 90), width=1)
        d.line([gx - 5, gy, gx + 5, gy], fill=(239, 107, 90), width=1)
        d.line([gx, gy - 5, gx, gy + 5], fill=(239, 107, 90), width=1)
        if 0 <= gx <= W and 0 <= gy <= H:
            d.text((gx + 7, gy - 13), "GOAL", fill=(239, 107, 90))

    dec = last_decision()
    tgt = dec.get("target_xyz") if dec else None
    if tgt is None and dec:
        tgt = dec.get("node_xyz")
    if tgt:
        tx, ty = cm_px(tgt[0], tgt[1])
        d.ellipse([tx - 6, ty - 6, tx + 6, ty + 6],
                  outline=(242, 180, 90), width=2)
        if 0 <= tx <= W and 0 <= ty <= H:
            tid = dec.get("waypoint_id", dec.get("node_id"))
            d.text((tx + 8, ty - 13), "TARGET %s" % tid,
                   fill=(242, 180, 90))

    # Robot triangle.
    if pose:
        x, y = cm_px(pose[0], pose[1])
        yaw = pose[2]
        fx, fy = math.cos(yaw), -math.sin(yaw)
        nx, ny = -fy, fx
        d.polygon(
            [(x + fx * 8, y + fy * 8),
             (x - fx * 4 + nx * 4, y - fy * 4 + ny * 4),
             (x - fx * 4 - nx * 4, y - fy * 4 - ny * 4)],
            fill=(47, 212, 176),
        )

    # Local costmap inset (the window the DWB controller actually sees).
    if lcm is not None:
        isz = 132
        ins = _costmap_rgb(lcm).resize((isz, isz), Image.NEAREST)
        ix, iy = W - isz - 10, H - isz - 10
        img.paste(ins, (ix, iy))
        d.rectangle([ix - 1, iy - 1, ix + isz, iy + isz],
                    outline=(63, 96, 96))
        li = lcm["info"]
        lr = li.resolution
        lox = li.origin.position.x
        loy = li.origin.position.y
        lw = li.width
        lh = li.height
        d.text((ix + 4, iy + 3), "local %.1f m" % (lw * lr),
               fill=(150, 170, 170))
        # Local plan inside the inset.
        if len(local_plan) > 1:
            lpts = []
            for x, y in local_plan:
                pxi = (x - lox) / lr / lw * isz
                pyi = (y - loy) / lr / lh * isz
                if 0 <= pxi <= isz and 0 <= pyi <= isz:
                    lpts.append((ix + pxi, iy + isz - pyi))
            if len(lpts) > 1:
                d.line(lpts, fill=(12, 12, 14), width=3)
                d.line(lpts, fill=(255, 96, 220), width=2)
        if pose:
            lx, ly = pose[0], pose[1]
            px_ = (lx - lox) / lr / lw * isz
            py_ = (ly - loy) / lr / lh * isz
            if 0 <= px_ <= isz and 0 <= py_ <= isz:
                cx_ = ix + px_
                cy_ = iy + isz - py_
                fr = 0.20 / lr / lw * isz
                d.ellipse([cx_ - fr, cy_ - fr, cx_ + fr, cy_ + fr],
                          outline=(47, 212, 176))
                d.polygon(
                    [(cx_, cy_ - 4),
                     (cx_ - 3, cy_ + 3),
                     (cx_ + 3, cy_ + 3)],
                    fill=(47, 212, 176),
                )

    d.rectangle([offx, offy, offx + dw, offy + dh],
                outline=(34, 54, 56))
    bar = 2.0 / res * scale
    d.rectangle([12, H - 14, 12 + bar, H - 11], fill=(139, 160, 162))
    d.text((16, H - 30), "2 m", fill=(139, 160, 162))
    d.rectangle([10, 10, 12 + 110, 34], fill=(8, 14, 16))
    d.text((15, 14), "SLAM nav map", fill=(210, 228, 226))
    d.text((15, 24), "costmap + scan + plan", fill=(110, 134, 136))
    return img


def bev_loop():
    global FRAMES
    while True:
        try:
            img = render_bev()
            if img is not None:
                buf = io.BytesIO()
                img.save(buf, format="JPEG", quality=82)
                with LOCK:
                    FRAMES["bev"] = buf.getvalue()
            nm = render_navmap()
            if nm is not None:
                buf = io.BytesIO()
                nm.save(buf, format="JPEG", quality=82)
                with LOCK:
                    FRAMES["navmap"] = buf.getvalue()
        except Exception as exc:
            print("bev error", exc, flush=True)
        time.sleep(0.2)


class LiveNode(Node):
    def __init__(self):
        super().__init__("live_viewer")
        self.bridge = CvBridge()
        for topic, key in (
            ("/camera/image_raw", "front"),
            ("/camera_left/image_raw", "left"),
            ("/camera_right/image_raw", "right"),
        ):
            self.create_subscription(
                RosImage, topic, lambda msg, k=key: self.on_img(msg, k), 10
            )
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/nav_status", self.on_status, 10)

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for topic, key in (
            ("/global_costmap/costmap", "global"),
            ("/local_costmap/costmap", "local"),
        ):
            self.create_subscription(
                OccupancyGrid,
                topic,
                lambda msg, k=key: self.on_costmap(msg, k),
                latched,
            )
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(Path, "/local_plan", self.on_local_plan, 10)

    def on_costmap(self, msg, key):
        try:
            info = msg.info
            data = np.frombuffer(msg.data, dtype=np.int8).reshape(
                info.height, info.width
            )
        except Exception:
            return
        with LOCK:
            COSTMAPS[key] = {"info": info, "data": data, "t": time.time()}

    def on_scan(self, msg):
        global SCAN
        try:
            ranges = np.asarray(msg.ranges, dtype=np.float32)
        except Exception:
            return
        with LOCK:
            SCAN = {
                "angle_min": msg.angle_min,
                "angle_inc": msg.angle_increment,
                "ranges": ranges,
                "range_max": msg.range_max,
                "t": time.time(),
            }

    def on_plan(self, msg):
        global PLAN_XY
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with LOCK:
            PLAN_XY = pts[-800:]

    def on_local_plan(self, msg):
        global LOCAL_PLAN_XY
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts and not getattr(self, "_lp_logged", False):
            self._lp_logged = True
            print("local_plan received %d poses" % len(pts), flush=True)
        with LOCK:
            LOCAL_PLAN_XY = pts[-300:]

    def on_img(self, msg, key):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                with LOCK:
                    FRAMES[key] = enc.tobytes()
        except Exception:
            pass

    def on_odom(self, msg):
        global POSE
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        with LOCK:
            POSE = (p.x, p.y, yaw)

    def on_status(self, msg):
        global STATUS
        try:
            with LOCK:
                STATUS = json.loads(msg.data)
        except Exception:
            pass


def state_json():
    odom = read_odom_csv()
    dec = last_decision()
    with LOCK:
        status = dict(STATUS)
        pose = POSE
        gcm = COSTMAPS.get("global")
        lcm = COSTMAPS.get("local")
        scan = SCAN
        lplan_n = len(LOCAL_PLAN_XY)
    if pose is None and odom:
        pose = (odom[-1][1], odom[-1][2], odom[-1][3])
    final_dist = None
    if pose and GOAL:
        final_dist = math.hypot(pose[0] - GOAL[0], pose[1] - GOAL[1])
    target_dist = None
    target_bearing = None
    tgt = dec.get("target_xyz") if dec else None
    if tgt is None and dec:
        tgt = dec.get("node_xyz")
    if pose and tgt:
        tx, ty = tgt[0], tgt[1]
        target_dist = math.hypot(tx - pose[0], ty - pose[1])
        target_bearing = math.degrees(
            math.atan2(ty - pose[1], tx - pose[0]) - pose[2]
        )
        target_bearing = (target_bearing + 180.0) % 360.0 - 180.0
    path_len = 0.0
    for a, b in zip(odom, odom[1:]):
        path_len += math.hypot(b[1] - a[1], b[2] - a[2])
    now = time.time()
    navmap = {"local_plan_pts": lplan_n}
    if gcm is not None:
        navmap.update(_cm_metrics(gcm))
        navmap["age_s"] = round(now - gcm["t"], 2)
    if lcm is not None:
        navmap["local_age_s"] = round(now - lcm["t"], 2)
        navmap["local_res"] = lcm["info"].resolution
        navmap["local_w"] = lcm["info"].width
    if scan is not None:
        navmap["scan_age_s"] = round(now - scan["t"], 2)
    return {
        "pose": list(pose) if pose else None,
        "goal": GOAL,
        "final_dist": final_dist,
        "target_dist": target_dist,
        "target_bearing_deg": target_bearing,
        "path_len": path_len,
        "decisions": len(open(os.path.join(RUN_DIR, "decisions.jsonl")).read().splitlines())
        if os.path.exists(os.path.join(RUN_DIR, "decisions.jsonl")) else 0,
        "last_decision": dec,
        "status": status,
        "instruction": INSTRUCTION,
        "subgoals": SUBGOALS,
        "run": os.path.basename(os.path.normpath(RUN_DIR)),
        "navmap": navmap,
    }


PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Live Gazebo BEV</title>
<style>
:root{--bg:#090f12;--panel:#0e181d;--line:#1f353b;--fg:#e7f0f0;--muted:#8ba0a2;--accent:#2fd4b0;--warn:#f2b45a}
*{box-sizing:border-box}body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font:14px/1.5 Inter,system-ui,sans-serif}
.top{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;margin-bottom:12px}
h1{font:600 26px "Space Grotesk",Inter,sans-serif;margin:0;letter-spacing:-.02em}
.chip{border:1px solid var(--line);border-radius:999px;padding:3px 9px;font:11px ui-monospace,monospace;color:var(--muted)}
.live{color:var(--accent);border-color:var(--accent)}
.grid{display:grid;grid-template-columns:1.4fr 1fr;gap:14px}
.stack{display:flex;flex-direction:column;gap:14px;min-width:0}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:12px;overflow:hidden;min-width:0}
.panel h2{font:11px ui-monospace,monospace;letter-spacing:.08em;text-transform:uppercase;color:var(--muted);margin:0;padding:9px 12px;border-bottom:1px solid var(--line)}
.panel img{display:block;width:100%;height:auto;background:#0a1519}
.cams{display:grid;grid-template-columns:1fr;gap:10px}
.cams .panel img{aspect-ratio:4/3;object-fit:cover}
.side{display:flex;flex-direction:column;gap:10px}
.body{padding:10px 12px;font:12px/1.55 ui-monospace,monospace;color:var(--muted);white-space:pre-wrap;word-break:break-word}
.body b{color:var(--fg);font-weight:500}
.instruction{font:15px/1.5 Inter,sans-serif;color:var(--fg)}
@media(max-width:900px){.grid{grid-template-columns:1fr}}
</style></head><body>
<div class="top"><div><span class="chip live">● LIVE</span> <span class="chip" id="ep">ep1148</span></div>
<h1>Live Gazebo BEV</h1><span class="chip" id="status">connecting…</span></div>
<div class="grid">
 <div class="stack">
  <div class="panel"><h2>SLAM 导航图 · costmap + scan + plan</h2><img src="/stream/navmap.mjpg"></div>
  <div class="panel"><h2>离线场景图 · occupancy + global nodes</h2><img src="/stream/bev.mjpg"></div>
 </div>
 <div class="side">
  <div class="panel"><h2>Gazebo · front</h2><img src="/stream/front.mjpg"></div>
  <div class="panel"><h2>Gazebo · left</h2><img src="/stream/left.mjpg"></div>
  <div class="panel"><h2>Gazebo · right</h2><img src="/stream/right.mjpg"></div>
 </div>
</div>
<div class="grid" style="margin-top:14px">
 <div class="panel"><h2>Instruction</h2><div class="body instruction" id="instr">—</div></div>
 <div class="panel"><h2>State</h2><div class="body" id="state">—</div></div>
</div>
<script>
async function tick(){
 try{
  const r=await fetch('/state.json',{cache:'no-store'}); const s=await r.json();
  document.getElementById('instr').textContent=s.instruction||'—';
  const d=s.last_decision||{}; const st=s.status||{}; const nm=s.navmap||{};
  const p=s.pose||[];
  document.getElementById('state').innerHTML=
   'outcome: <b>'+(st.outcome||st.state||'running')+'</b>\\n'+
   'decisions: <b>'+(s.decisions||0)+'</b>\\n'+
   'pose: <b>'+(p.length?p[0].toFixed(2)+', '+p[1].toFixed(2):'—')+'</b>\\n'+
   'action: <b>'+(d.action||'—')+(d.turn?' '+d.turn:'')+'</b>\n'+
   'target: <b>'+((d.waypoint_id??d.node_id)??'—')+'</b> '+(s.target_dist==null?'':'dist '+s.target_dist.toFixed(2)+' m, bearing '+s.target_bearing_deg.toFixed(0)+'°')+'\\n'+
   'reason: '+(d.reason||'—')+'\\n'+
   'fallback: <b>'+(d.fallback?'yes':'no')+'</b>\\n'+
   'path: <b>'+(s.path_len??0).toFixed(2)+' m</b>\\n'+
   'goal dist: <b>'+(s.final_dist==null?'—':s.final_dist.toFixed(2)+' m')+'</b>\\n'+
   'costmap: '+(nm.age_s==null?'—':nm.age_s.toFixed(1)+' s ago')+'  free <b>'+(nm.free_pct??'—')+'%</b>  lethal <b>'+(nm.lethal_pct??'—')+'%</b>\\n'+
   'local: '+(nm.local_age_s==null?'—':nm.local_age_s.toFixed(1)+' s, '+(nm.local_w&&nm.local_res?(nm.local_w*nm.local_res).toFixed(2):'—')+' m')+'  scan: '+(nm.scan_age_s==null?'—':nm.scan_age_s.toFixed(1)+' s');
  document.getElementById('status').textContent=st.outcome||st.state||'running';
 }catch(e){document.getElementById('status').textContent='offline';}
}
setInterval(tick,1000); tick();
</script></body></html>"""

# The editable, drag-and-drop page lives in its own file so it can be
# changed without touching the Python string above (kept as fallback).
_PAGE_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "live_viewer_page.html"
)
if os.path.exists(_PAGE_FILE):
    with open(_PAGE_FILE, encoding="utf-8") as _f:
        PAGE = _f.read()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        super().end_headers()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            data = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/state.json":
            try:
                data = json.dumps(state_json()).encode()
            except Exception as exc:
                data = json.dumps({"error": str(exc)}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/llm_bev.jpg":
            frames_dir = os.path.join(RUN_DIR, "frames")
            latest = None
            try:
                for name in os.listdir(frames_dir):
                    if name.endswith("_bev.jpg"):
                        if latest is None or name > latest:
                            latest = name
            except OSError:
                pass
            if latest is None:
                self.send_error(404)
                return
            try:
                with open(os.path.join(frames_dir, latest), "rb") as f:
                    data = f.read()
            except OSError:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path.startswith("/frame/") and path.endswith(".jpg"):
            key = path[len("/frame/"):-len(".jpg")]
            with LOCK:
                frame = FRAMES.get(key)
            if not frame:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            self.wfile.write(frame)
            return
        if path.startswith("/stream/") and path.endswith(".mjpg"):
            key = path[len("/stream/"):-len(".mjpg")]
            if key not in FRAMES:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    with LOCK:
                        frame = FRAMES.get(key)
                    if frame:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                         str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                    time.sleep(0.15)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        self.send_error(404)


def main():
    global MAP_IMG, GRAPH, RUN_DIR, GOAL, GOAL_RADIUS, INSTRUCTION, SUBGOALS
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--graph", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--port", type=int, default=8090)
    args = ap.parse_args()
    RUN_DIR = args.run_dir
    GRAPH = json.load(open(args.graph))
    MAP_IMG = colorize_map(args.map)
    goal_path = os.path.join(RUN_DIR, "goal.json")
    if os.path.exists(goal_path):
        g = json.load(open(goal_path))
        GOAL = [g["goal_xyz"][0], g["goal_xyz"][1]]
        GOAL_RADIUS = g.get("goal_radius", 3.0)
    meta_path = os.path.join(RUN_DIR, "run_meta.json")
    if os.path.exists(meta_path):
        meta = json.load(open(meta_path))
        INSTRUCTION = meta.get("instruction", "")
        SUBGOALS = meta.get("config", {}).get("subgoals", [])

    rclpy.init()
    node = LiveNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    threading.Thread(target=bev_loop, daemon=True).start()
    print("live viewer on http://0.0.0.0:%d" % args.port, flush=True)
    ThreadingHTTPServer(("0.0.0.0", args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
