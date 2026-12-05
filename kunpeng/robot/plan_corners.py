#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线规划：找出 4 个「把靶标推到画面四角」的姿态，并做安全过滤。

坐标/单位约定（踩过坑，写死在这里）
------------------------------------
* kin.fk_positions() 返回 4x4，平移单位是 **cm**；本脚本一律先 /100 转米。
* 图像有效区（1920x1080）：u∈[140,1780]、v∈[140,860]。
  v 上限 860 = 夹爪上沿线（GRIPPER_TOP_Y=434 在 960 基准 ×2），板底不得越过。
* 靶标位姿取 2026-12-05 实测板心 + 实测 yaw，法线朝下（y 轴取反）。

安全过滤
--------
* 爪尖 z ≥ −9cm（桌面 −11.95，留 3cm）
* 爪尖 r < 15cm（在车体上方）时，z ≥ +2cm
* 单轴变化限幅，避免一次大跨步
"""

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import handeye_collect as hc

C_B = np.array([-0.00593, 0.23747, -0.11069], float)
YAW = math.radians(-179.66)
X_DIR = np.array([math.cos(YAW), math.sin(YAW), 0.0])
Y_DIR = np.array([-math.sin(YAW), math.cos(YAW), 0.0]) * -1.0
HW, HH = 0.0891, 0.0594
CUR = [367, 679, 912, 431, 331, 362]

U_LO, U_HI = 140.0, 1780.0
V_LO, V_HI = 140.0, 860.0
TARGETS = {"左上": (0.18, 0.24), "右上": (0.82, 0.24),
           "左下": (0.18, 0.72), "右下": (0.82, 0.72)}
STEP = (200, 150, 150, 120)


def main():
    X = np.eye(4)
    with open(os.path.join(HERE, "handeye_X.json"), encoding="utf-8") as f:
        M = np.asarray(json.load(f)["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]

    kin = hc.load_kin()
    K = np.asarray(json.load(open(os.path.join(HERE, "camera_intrinsics.json"),
                                  encoding="utf-8"))["camera_matrix"], float)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    corners = [C_B + sx * HW * X_DIR + sy * HH * Y_DIR
               for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    normal = np.cross(X_DIR, Y_DIR)

    def ev(pos):
        T = np.asarray(kin.fk_positions(pos), float)
        bTg = np.eye(4)
        bTg[:3, :3] = T[:3, :3]
        bTg[:3, 3] = T[:3, 3] / 100.0
        bTc = bTg @ X
        us, vs = [], []
        for c in corners:
            p = bTc[:3, :3].T @ (c - bTc[:3, 3])
            if p[2] <= 0.05:
                return None
            us.append(fx * p[0] / p[2] + cx)
            vs.append(fy * p[1] / p[2] + cy)
        if min(us) < U_LO or max(us) > U_HI or min(vs) < V_LO or max(vs) > V_HI:
            return None
        w = max(us) - min(us)
        obl = math.degrees(math.acos(min(1.0, abs(
            float(np.dot(bTc[:3, :3][:, 2], normal))))))
        if obl > 50.0:
            return None
        tz, r = float(bTg[2, 3]) * 100.0, float(np.hypot(bTg[0, 3], bTg[1, 3])) * 100.0
        if tz < -9.0:
            return None
        if r < 15.0 and tz < 2.0:
            return None
        if any(abs(a - b) > s for a, b, s in zip(pos[:4], CUR[:4], STEP)):
            return None
        return {"pos": pos, "u": (min(us) + max(us)) / 2, "v": (min(vs) + max(vs)) / 2,
                "w": w, "h": max(vs) - min(vs), "obl": obl, "tz": tz, "r": r,
                "dist": float(np.linalg.norm(bTc[:3, 3] - C_B)) * 100.0}

    grid = []
    E = hc.PRE_ENV
    for j1 in range(E[0][0], E[0][1] + 1, 10):
        for j2 in range(E[1][0], E[1][1] + 1, 10):
            for j3 in range(E[2][0], E[2][1] + 1, 10):
                for j4 in range(E[3][0], E[3][1] + 1, 10):
                    pos = [j1, j2, j3, j4, CUR[4], CUR[5]]
                    g = ev(pos)
                    if g:
                        grid.append(g)
    print("框内 + 安全合格姿态 %d 个" % len(grid))
    if not grid:
        return 1
    w = np.array([g["w"] for g in grid])
    print("板宽 %.0f~%.0f（中位 %.0f），取最窄那批做候选" % (w.min(), w.max(), np.median(w)))
    lim = float(np.percentile(w, 12))
    grid = [g for g in grid if g["w"] <= lim]
    print("候选 %d 个（板宽 ≤ %.0fpx）\n" % (len(grid), lim))

    out = {}
    for name, (fu, fv) in TARGETS.items():
        tu, tv = U_LO + fu * (U_HI - U_LO), V_LO + fv * (V_HI - V_LO)
        best = min(grid, key=lambda g: math.hypot(g["u"] - tu, g["v"] - tv))
        out[name] = best
        print("【%s】目标像素 (%.0f, %.0f)" % (name, tu, tv))
        print("  位置 %s" % (best["pos"],))
        print("  靶标中心 (%.0f, %.0f)  板 %.0fx%.0fpx  距离 %.0fmm  斜视 %.1f°"
              % (best["u"], best["v"], best["w"], best["h"], best["dist"], best["obl"]))
        print("  爪尖 z=%.1fcm r=%.1fcm\n" % (best["tz"], best["r"]))
    with open(os.path.join(HERE, "corner_poses.json"), "w", encoding="utf-8") as f:
        json.dump({k: v["pos"] for k, v in out.items()}, f, ensure_ascii=False, indent=1)
    print("已写 corner_poses.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
