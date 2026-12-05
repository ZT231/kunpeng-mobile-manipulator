#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""逐站重算板心：把「板框原点」和「板心」分开，量出跨姿态漂移。

用途
----
1. 校准口径：之前 `center_m` 存的其实是 solvePnP 的 t = 板框原点，不是板心。
   板心在板内 (89.1, 59.4) mm，换算到基座系最多差 107mm —— 拿它比卷尺必然错。
2. 量化跨姿态：同一块板上，若 X 和 FK 都对，任何姿态重算的板心必须重合。
   逐站算一遍，σ 就是「这套 X + 这套 FK」的真实跨姿态一致度。

用法
----
  python3 -u analyze_stations.py --samples handeye_samples.15站-5次平均-20261205.json

🔴 默认 samples 指向真实存在的 15 站数据（15 站剔除 --drop 的 4 站 = 11 站定稿）。
   原来写死 handeye_samples.合并15站-20261205.json，该文件磁盘上并不存在，
   不带参数跑会直接 FileNotFoundError（2026-12-05 静态复查发现并改）。
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import handeye_collect as hc


def orth_X(path):
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    M = np.asarray(d["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]
    return X, d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", default="handeye_samples.15站-5次平均-20261205.json")
    ap.add_argument("--x", default="handeye_X.json")
    ap.add_argument("--drop", default="2,6,7,8",
                    help="被剔除的站（1 基），默认 2/6/7/8；传空串表示不剔除")
    args = ap.parse_args()

    X, dx = orth_X(args.x)
    d = json.load(open(args.samples, encoding="utf-8"))
    samples = d["samples"]
    center_b = np.asarray(hc.CHARUCO_BOARD.getChessboardCorners(), float).mean(axis=0)

    # 单位自适应：t_bg 可能是米也可能是厘米，看模长判断
    n0 = float(np.linalg.norm(np.asarray(samples[0]["t_bg"], float)))
    unit = 1.0 if n0 < 5.0 else 0.01

    drop = set()
    if args.drop.strip():
        drop = set(int(v) for v in args.drop.split(",") if v.strip())
    print("样本 %s  n=%d" % (args.samples, len(samples)))
    print("X.t = (%.3f, %.3f, %.3f) cm, |t| = %.3f cm"
          % (X[0, 3] * 100, X[1, 3] * 100, X[2, 3] * 100,
             float(np.linalg.norm(X[:3, 3])) * 100))
    print("板框原点->板心 = (%.2f, %.2f) mm\n"
          % (center_b[0] * 1000, center_b[1] * 1000))
    print("站  位置                          tilt   r_org   r_cen   z_cen  法线  用")
    print("-" * 88)

    rows = []
    for k, s in enumerate(samples):
        idx = int(s.get("idx", k))
        pos = s.get("positions")
        bTg = np.eye(4)
        bTg[:3, :3] = np.asarray(s["R_bg"], float)
        bTg[:3, 3] = np.asarray(s["t_bg"], float) * unit
        cTt = np.eye(4)
        cTt[:3, :3] = np.asarray(s["R_t2c"], float)
        cTt[:3, 3] = np.asarray(s["t_t2c"], float)
        bTt = bTg @ X @ cTt
        cc = bTt[:3, :3] @ center_b + bTt[:3, 3]

        tilt = float(s.get("tilt", float("nan")))
        r_o = float(np.hypot(bTt[0, 3], bTt[1, 3])) * 1000
        r_c = float(np.hypot(cc[0], cc[1])) * 1000
        nrm = bTt[:3, :3][:, 2]
        dev = math.degrees(math.acos(min(1.0, abs(nrm[2]))))
        used = "✓" if (idx + 1) not in drop else "×"
        rows.append({"idx": idx + 1, "pos": pos, "tilt": tilt, "r_o": r_o,
                     "r_c": r_c, "z_c": float(cc[2]) * 100, "dev": dev,
                     "used": used,
                     "center": (cc * 100).tolist()})
        print("%-3d %-29s %5.1f %7.2f %7.2f %7.2f %5.2f  %s"
              % (idx + 1, str(pos), tilt, r_o, r_c, cc[2] * 100, dev, used))

    def stats(key, used_only=True):
        v = np.asarray([r[key] for r in rows
                        if (r["used"] == "✓" or not used_only)], float)
        return v.mean(), v.std(ddof=1), v.max() - v.min(), len(v)

    print("\n=== 统计 ===")
    for key, name, unit_note in (("r_o", "板框原点 r", "mm"),
                                 ("r_c", "板 心 r", "mm"),
                                 ("z_c", "板心 z", "cm")):
        for only, lab in ((True, "11 站"), (False, "全 15 站")):
            if len([r for r in rows if r["used"] == "✓" or not only]) < 2:
                continue
            m, sd, rg, n = stats(key, only)
            print("  %-10s %-8s n=%2d  均值 %8.3f  σ %6.3f  极差 %6.3f  (%s)"
                  % (name, lab, n, m, sd, rg, unit_note))

    m, sd, rg, n = stats("r_c", True)
    print("\n=== 与卷尺 240mm 比（板心，11 站）===")
    print("  站表均值 %.2f mm（σ %.2f，极差 %.2f）→ 与 240 差 %+.2f mm"
          % (m, sd, rg, m - 240.0))
    print("\n=== 板心在基座系的逐站值 ===")
    for r in rows:
        if r["used"] == "✓":
            print("  站%-2d (%7.3f, %7.3f, %7.3f) cm"
                  % (r["idx"], r["center"][0], r["center"][1], r["center"][2]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
