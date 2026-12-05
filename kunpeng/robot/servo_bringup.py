#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""⛔ 已废弃（2026-12-05）：这是**旧的三维相机系闭环**（BoardServo.correct）。

它在本机构上验证失败过三次：纯平移增益被 J1 随方位旋转放大、模型雅可比被
~1cm 落位偏差带偏、实测雅可比条件数 20.7 且 pinv 挑的路是"往下压"。
现在请用 **`align_bringup.py`**（像素双 SISO：u→J1、v→J2，已在真机收敛到
0.61/0.88mm）。本文件保留只为追溯当时的做法与判据，不要再拿来跑。

---- 以下为原始说明 ----
上板bring-up：自己把臂摆回能看见板的位置 → 录参考 → 故意偏 12mm → 闭环拉回。

为什么要"自己找板"
------------------
相机原本对着墙（`look.jpg` 实证），说明臂被移动过。这里按已知安全姿态逐个试，
第一个能检出 ≥28 个角点的姿态就用它，不靠人摆。

安全约束
--------
候选姿态全部取自 2026-12-05 实测过的四角姿态（用户在真机上摆通过），不做外推；
每次走位都走 `BoardServo.move()` 的单向逼近（先 J2+14 抬高再进），
抬高方向已用 FK 验证过（+14 → 爪尖 +0.75cm）。
"""

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import handeye_collect as hc
import eye_servo as es

# 已知能看见板的姿态（2026-12-05 实测）。顺序按「J3 行程余量」排：
# 🔴 右下那组命令 J3=880 实测会沉到 936（离软限位 940 只剩 4 个单位），
#    补差一推就顶死、板出画——2026-12-05 栽过一次，所以放到最后。
CANDIDATES = [
    ("右上", [575, 309, 514, 312, 469, 362]),   # J3≈527，余量 400+
    ("左上", [375, 309, 515, 312, 468, 361]),
    ("左下", [375, 694, 880, 436, 469, 361]),   # J3≈890，余量 50
    ("右下", [575, 697, 880, 436, 469, 361]),   # J3≈936，余量 4（仅兜底）
    ("扫J1-430", [430, 309, 514, 312, 469, 362]),
    ("扫J1-520", [520, 309, 514, 312, 469, 362]),
    ("扫J1-620", [620, 309, 514, 312, 469, 362]),
]
J3_HEADROOM = 30          # J3 至少留这么多单位余量，否则换下一个姿态


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--perturb-j1", type=int, default=12,
                    help="故意偏开多少 J1 单位（只转 J1，其余关节不动）")
    ap.add_argument("--iter", type=int, default=5)
    ap.add_argument("--tol", type=float, default=1.0)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--out", default="/tmp/servo_bringup.jpg")
    args = ap.parse_args()

    s = es.BoardServo(frames=args.frames)
    try:
        p0 = s.joints()
        print("起始位置 %s" % (p0,))

        found = None
        for name, pose in CANDIDATES:
            print("\n--- 试 %s %s ---" % (name, pose))
            s.move(pose, label="到位")
            pj = s.joints()
            if pj is not None and pj[2] > (940 - J3_HEADROOM):
                print("    ⏭ J3 落位 %d，离软限位 940 只剩 %d 单位，换下一个"
                      % (pj[2], 940 - pj[2]))
                continue
            cTt, d = s.measure()
            n = d.get("n_corner", 0)
            print("    角点 %s  重投影 %s"
                  % (n, ("%.3fpx" % d["reproj_rms_px"]) if "reproj_rms_px" in d
                     else d.get("reason")))
            if cTt is not None and n >= 28:
                found = (name, pose, cTt, d)
                break

        if found is None:
            print("\n🔴 所有候选姿态都看不到板。存一帧供查看：%s" % args.out)
            bgr, _ = s.cam.grab_best(n=3, gap=0.05, flush=6)
            import cv2
            cv2.imwrite(args.out, cv2.resize(bgr, (960, 540)))
            return 2

        name, pose, cTt, d = found
        print("\n✅ 在【%s】找到板：角点 %d，重投影 %.3fpx"
              % (name, d["n_corner"], d["reproj_rms_px"]))

        ref = s.record_ref()
        if ref is None:
            return 3

        # 故意偏开：只转 J1（J2/J3/J4 一个不动），这样负载不变、不会把 J3 顶到限位。
        # 2026-12-05 用笛卡尔 +x 偏 12mm，把 J2/J3 推进了堵转区，这里改掉。
        q = s.joints()
        q2 = list(q)
        q2[0] = q[0] + args.perturb_j1
        print("\n故意把 J1 偏 %+d 单位（%.1f°），J2~J6 不动 →"
              % (args.perturb_j1, args.perturb_j1 * 0.24))
        s.move(q2)

        hist = s.correct(ref, max_iter=args.iter, tol_mm=args.tol)
        if len(hist) >= 2:
            print("\n收敛过程：%s mm" % " → ".join("%.2f" % v for v in hist))
            print("首次 %.2f → 末次 %.2f，压掉 %.0f%%"
                  % (hist[0], hist[-1], 100.0 * (1 - hist[-1] / max(hist[0], 1e-9))))
        ok = hist and hist[-1] <= args.tol
        print("\n结论：%s" % ("✅ 真机闭环成立（≤%.1fmm）" % args.tol if ok
                             else "🔴 未收敛，需查"))
        return 0 if ok else 4
    finally:
        s.close()


if __name__ == "__main__":
    sys.exit(main())
