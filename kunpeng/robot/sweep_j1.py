#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""小幅度 J1 扫描：回答「板心 r 是不是随姿态漂」。

为什么只扫 J1
-------------
当前姿态爪尖在 r≈0.1cm（收在底座正上方），转 J1 时末端几乎不动，
扫掠范围趋近于零 —— 这是能用最小风险验证「跨姿态一致性」的唯一动作。

判读
----
同一块板、同一个 X、同一套 FK，J1 转 ±2.4° 后 r 若变化 >1mm，
说明 FK 的方位角链（J1 零位 / 连杆偏心）有与姿态相关的误差；
若稳定在 <0.5mm，则刚才那个 230.5mm 的偏差来自大幅构型差（J2/J3/J4），
不是 jitter。

用法
----
  python3 -u sweep_j1.py --delta 10 --frames 6
"""

import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import handeye_collect as hc
import measure_board as mb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--delta", type=int, default=10)
    ap.add_argument("--frames", type=int, default=6)
    args = ap.parse_args()

    X = None
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "handeye_X.json"), encoding="utf-8") as f:
        M = np.asarray(json.load(f)["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]

    kin = hc.load_kin()
    center_b = np.asarray(hc.CHARUCO_BOARD.getChessboardCorners(), float).mean(axis=0)
    bus = hc.Bus()
    p0 = hc.read_positions(bus)
    if p0 is None:
        print("🔴 读不到位置")
        return 2
    print("起始 %s" % (p0,))

    det = mb.make_detector()
    cam = hc.Cam()
    recs = []
    try:
        for dj in (args.delta, 0, -args.delta, 0):
            tgt = list(p0)
            tgt[0] = p0[0] + dj
            r = bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in tgt), timeout=4.0)
            pos, el = hc.wait_stable(bus, timeout=30.0)
            if pos is None:
                print("🔴 走位后读不到位置")
                return 3
            cam.flush(12)
            rs, zs, ds, rp = [], [], [], []
            for _ in range(args.frames):
                bgr, _sh = cam.grab_best(n=3, gap=0.05, flush=4)
                cTt, d = mb.solve_one(det, bgr)
                if cTt is None:
                    continue
                bTg = np.asarray(kin.fk_positions(pos), float).copy()
                bTg[:3, 3] /= 100.0
                bTt = bTg @ X @ cTt
                cc = bTt[:3, :3] @ center_b + bTt[:3, 3]
                rs.append(float(np.hypot(cc[0], cc[1])) * 1000)
                zs.append(float(cc[2]) * 100)
                ds.append(float(np.linalg.norm(cTt[:3, 3])) * 1000)
                rp.append(d["reproj_rms_px"])
            if not rs:
                print("  J1%+4d  一帧都没解出" % dj)
                continue
            print("  J1%+4d 实测%s tilt=%6.2f  r_cen %8.3f ± %.3f  z %7.3f  相机距 %7.2f  重投影 %.3fpx"
                  % (dj, pos, float(hc.load_ik().tilt_from_positions(pos)),
                     float(np.mean(rs)), float(np.std(rs, ddof=1)),
                     float(np.mean(zs)), float(np.mean(ds)), float(np.mean(rp))))
            recs.append({"dj": dj, "pos": pos, "r": rs, "z": zs, "d": ds})
    finally:
        cam.close()
        bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in p0), timeout=4.0)
        hc.wait_stable(bus, timeout=30.0)
        print("已回原位 %s" % (hc.read_positions(bus),))

    if len(recs) >= 2:
        allr = [v for r in recs for v in r["r"]]
        m = float(np.mean(allr))
        print("\n全部 %d 次：r_cen 均值 %.3f mm  σ %.3f  极差 %.3f"
              % (len(allr), m, float(np.std(allr, ddof=1)),
                 float(max(allr) - min(allr))))
        print("与卷尺 240mm 差 %+.2f mm" % (m - 240.0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
