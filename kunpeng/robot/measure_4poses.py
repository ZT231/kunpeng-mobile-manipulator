#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按给定姿态逐个走位，测靶标板心到 J1 转轴的距离（X/Y/Z 三分量）。

用户已手动把这 4 个姿态试通（板在画面内），本脚本只做回放 + 测量：
  [575, 309, 514, 312, 469, 362]   右上（J1 大 / J2 小）
  [375, 309, 515, 312, 468, 361]   左上
  [575, 697, 880, 436, 469, 361]   右下（J2/J3 大）
  [375, 694, 880, 436, 469, 361]   左下

口径
----
* 「标靶最中心」= 40 个内角点三维点均值（板心），不是 solvePnP 的 t（板框原点）；
* r = hypot(x, y) 是到 J1 转轴的**水平**距离；z 是相对安装面（小车顶板面）的高度；
* 每站独立解 X 的位置，逐帧看重复性，再看跨站一致性。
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

POSES = [
    ("右上", [575, 309, 514, 312, 469, 362]),
    ("左上", [375, 309, 515, 312, 468, 361]),
    ("右下", [575, 697, 880, 436, 469, 361]),
    ("左下", [375, 694, 880, 436, 469, 361]),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=10)
    ap.add_argument("--out", default="/tmp/board_4poses.json")
    args = ap.parse_args()

    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "handeye_X.json"), encoding="utf-8") as f:
        M = np.asarray(json.load(f)["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]

    kin = hc.load_kin()
    ik = hc.load_ik()
    cb = hc.board_center_offset()

    bus = hc.Bus()
    p_start = hc.read_positions(bus)
    print("起始 %s" % (p_start,))
    det = mb.make_detector()
    cam = hc.Cam()

    recs = []
    try:
        for name, tgt in POSES:
            print("\n=== %s 走位 %s ===" % (name, tgt))
            r = bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in tgt), timeout=5.0)
            print("  指令回帧: %s" % (r or "(无)"))
            pos, el = hc.wait_stable(bus, timeout=40.0)
            if pos is None:
                print("  🔴 读不到位置，跳过")
                continue
            print("  停稳 %s（%.1fs），tilt=%.2f°" % (pos, el, float(ik.tilt_from_positions(pos))))
            cam.flush(14)
            rows = []
            for k in range(args.frames):
                bgr, sh = cam.grab_best(n=3, gap=0.05, flush=4)
                cTt, d = mb.solve_one(det, bgr)
                if cTt is None:
                    continue
                bTg = np.asarray(kin.fk_positions(pos), float)
                bTg = np.vstack([np.hstack([bTg[:3, :3], bTg[:3, 3:4] / 100.0]),
                                 [0, 0, 0, 1]])
                bTt = bTg @ X @ cTt
                cc = bTt[:3, :3] @ cb + bTt[:3, 3]
                n = bTt[:3, :3][:, 2]
                rows.append({
                    "c": (cc * 100).tolist(),
                    "r": float(np.hypot(cc[0], cc[1])) * 1000.0,
                    "az": math.degrees(math.atan2(cc[1], cc[0])),
                    "dev": math.degrees(math.acos(min(1.0, abs(float(n[2]))))),
                    "dist": d["dist_mm"], "rp": d["reproj_rms_px"],
                    "ncorner": d["n_corner"],
                })
                time.sleep(0.04)
            if not rows:
                print("  🔴 一帧都没解出")
                continue
            c = np.asarray([q["c"] for q in rows])
            rr = np.asarray([q["r"] for q in rows])
            print("  帧数 %d  角点 %d~%d  重投影 %.3fpx  相机距 %.1fmm"
                  % (len(rows), min(q["ncorner"] for q in rows),
                     max(q["ncorner"] for q in rows),
                     float(np.mean([q["rp"] for q in rows])),
                     float(np.mean([q["dist"] for q in rows]))))
            print("  板心 X=%+8.3f  Y=%+8.3f  Z=%+8.3f cm   r=%8.3f mm  (σr %.3f)"
                  % (c[:, 0].mean(), c[:, 1].mean(), c[:, 2].mean(),
                     rr.mean(), rr.std(ddof=1)))
            print("  方位角 %.2f°  法线偏竖直 %.2f°" %
                  (float(np.mean([q["az"] for q in rows])),
                   float(np.mean([q["dev"] for q in rows]))))
            recs.append({"name": name, "pos": pos, "rows": rows,
                         "c": c.mean(axis=0).tolist(), "r": float(rr.mean()),
                         "sigma": float(rr.std(ddof=1))})
    finally:
        cam.close()
        bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in POSES[-1][1]), timeout=5.0)
        hc.wait_stable(bus, timeout=40.0)
        print("\n已回最后一组姿态 %s" % (hc.read_positions(bus),))

    if len(recs) < 2:
        return 1
    C = np.asarray([q["c"] for q in recs])
    R = np.asarray([q["r"] for q in recs])
    print("\n" + "=" * 74)
    print("姿态      X(cm)     Y(cm)     Z(cm)     r(mm)   σr(mm)")
    for q in recs:
        print("%-6s %+9.3f %+9.3f %+9.3f %8.2f %7.3f"
              % (q["name"], q["c"][0], q["c"][1], q["c"][2], q["r"], q["sigma"]))
    print("-" * 74)
    print("均值  %+9.3f %+9.3f %+9.3f %8.2f" % (C[:, 0].mean(), C[:, 1].mean(),
                                                C[:, 2].mean(), R.mean()))
    print("σ     %9.3f %9.3f %9.3f %8.2f" % (C[:, 0].std(ddof=1), C[:, 1].std(ddof=1),
                                              C[:, 2].std(ddof=1), R.std(ddof=1)))
    print("极差  %9.3f %9.3f %9.3f %8.2f" % (np.ptp(C[:, 0]), np.ptp(C[:, 1]),
                                              np.ptp(C[:, 2]), np.ptp(R)))
    print("\n到 J1 轴的水平距离 r：均值 %.2f mm，极差 %.2f mm；与卷尺 240mm 差 %+.2f mm"
          % (R.mean(), np.ptp(R), R.mean() - 240.0))
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(recs, f, ensure_ascii=False, indent=1)
    print("已写 %s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
