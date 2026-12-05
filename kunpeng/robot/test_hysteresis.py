#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""回差实验：同一个目标姿态，从「下方」和「上方」各逼近 8 次，看落点是否可复现。

为什么这个实验是决定性的
------------------------
文献把定位误差分成两类（engineerunderground 误差预算 / ABB IRB4600 那篇）：
  * **双向回差（backlash / hysteresis）**：`0.05~0.5mm，load/pose-dependent`，
    标准对策是「始终从同一方向逼近」+ 回差补偿，实测能把 1.53mm 压到 0.07mm；
  * **单向随机**：换任何算法都压不下去，只能靠闭环（视觉伺服）。
两者的处置完全相反，所以必须先分清。判据：
  * 同向 8 次的 σ 小、两向均值差大 ⇒ 回差 ⇒ **可补偿**；
  * 同向 8 次的 σ 就已经几毫米 ⇒ 单向随机 ⇒ 只能闭环。

同时记录每次的 J2 回读值：
  * 回读每次都一样、r 却变 ⇒ 误差在编码器**下游**（舵盘/支架柔性），FK 看不见；
  * 回读本身就在变 ⇒ 舵机没回到同一位置，是可标定的关节级误差。

用法
----
  python3 -u test_hysteresis.py --cycles 6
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

TARGET = [575, 697, 880, 436, 469, 361]   # 右下（tilt≈21°，板 40 角点全检出）
DELTA = 22                                 # 逼近前的偏移量（单位）= 5.3°
FRAMES = 4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cycles", type=int, default=6)
    ap.add_argument("--delta", type=int, default=DELTA)
    args = ap.parse_args()

    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "handeye_X.json"), encoding="utf-8") as f:
        M = np.asarray(json.load(f)["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]

    kin = hc.load_kin()
    cb = hc.board_center_offset()
    bus = hc.Bus()
    print("起始 %s" % (hc.read_positions(bus),))
    det = mb.make_detector()
    cam = hc.Cam()

    def goto(pos, label=""):
        bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in pos), timeout=5.0)
        p, el = hc.wait_stable(bus, timeout=40.0)
        if label:
            print("    %s -> %s（%.1fs）" % (label, p, el))
        return p

    def measure(pos):
        cam.flush(14)
        rs, rp, nc = [], [], []
        for _ in range(FRAMES):
            bgr, _sh = cam.grab_best(n=3, gap=0.05, flush=4)
            cTt, d = mb.solve_one(det, bgr)
            if cTt is None:
                continue
            T = np.asarray(kin.fk_positions(pos), float)
            bTg = np.eye(4)
            bTg[:3, :3] = T[:3, :3]
            bTg[:3, 3] = T[:3, 3] / 100.0
            bTt = bTg @ X @ cTt
            cc = bTt[:3, :3] @ cb + bTt[:3, 3]
            rs.append(float(np.hypot(cc[0], cc[1])) * 1000.0)
            rp.append(d["reproj_rms_px"])
            nc.append(d["n_corner"])
            time.sleep(0.04)
        if not rs:
            return None
        return float(np.mean(rs)), float(np.mean(rp)), min(nc)

    groups = {}
    try:
        for name, sign in (("从下方逼近(J2 先退后进)", -1), ("从上方逼近(J2 先退后进)", +1)):
            print("\n=== %s ===" % name)
            vals, reads = [], []
            for k in range(args.cycles):
                off = list(TARGET)
                off[1] = TARGET[1] + sign * args.delta
                goto(off)
                p = goto(TARGET)
                if p is None:
                    continue
                m = measure(p)
                if m is None:
                    print("    第%d次：没解出" % (k + 1))
                    continue
                vals.append(m[0])
                reads.append(p[1])
                print("    第%d次  J2回读=%d  r=%.3f mm  重投影%.3fpx  角点%d"
                      % (k + 1, p[1], m[0], m[1], m[2]))
            if vals:
                v = np.asarray(vals)
                groups[name] = {"vals": vals, "j2": reads,
                                "mean": float(v.mean()), "std": float(v.std(ddof=1)),
                                "range": float(v.max() - v.min())}
                print("    均值 %.3f   σ %.3f   极差 %.3f   J2 回读 %d~%d"
                      % (v.mean(), v.std(ddof=1), v.max() - v.min(),
                         min(reads), max(reads)))
    finally:
        cam.close()
        bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in TARGET), timeout=5.0)
        hc.wait_stable(bus, timeout=40.0)

    if len(groups) == 2:
        a, b = list(groups.values())
        wa = sum(a["vals"]) / len(a["vals"])
        wb = sum(b["vals"]) / len(b["vals"])
        print("\n" + "=" * 66)
        print("同向重复性 σ（并合）：%.3f mm" % math.sqrt((a["std"] ** 2 + b["std"] ** 2) / 2))
        print("两向均值差（回差量）：%.3f mm" % abs(wa - wb))
        print("J2 回读是否复现：下方 %d~%d，上方 %d~%d"
              % (min(a["j2"]), max(a["j2"]), min(b["j2"]), max(b["j2"])))
        print("\n判读：")
        print("  σ 小(<0.5) 且 两向差大(>1) ⇒ 回差，可用「单向逼近 + 回差补偿」消掉")
        print("  σ 本身几毫米                ⇒ 单向随机，只能靠闭环（视觉伺服）")
    with open("/tmp/hysteresis.json", "w", encoding="utf-8") as f:
        json.dump(groups, f, ensure_ascii=False, indent=1)
    print("\n已写 /tmp/hysteresis.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
