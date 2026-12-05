#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线仿真：验证 PixelServo（像素双 SISO）在真机上能不能收敛。

仿真台架 = 真 FK/IK + 真 X + 真内参投影 + 真机的"落位沉偏"，
只把相机和串口换掉。跑的是 PixelServo.align() 的真代码。
"""

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import handeye_collect as hc
import eye_servo as es

P = np.array([-0.00593, 0.23747, -0.11069])       # 靶标板心（基座系，实测）
Q0 = [575, 309, 514, 312, 469, 362]               # 右上：J3≈527，余量充足


class SimPixel(es.PixelServo):
    def __init__(self, X_true, q0=Q0, settle=(0, 2, 14, 2, 0, 0)):
        self.X_true = X_true
        self.X = X_true
        self.kin = hc.load_kin()
        self.ik = hc.load_ik()
        self.cb = hc.board_center_offset()
        self.v = True
        self.q = list(q0)
        self.settle = list(settle)
        self.n_move = 0
        K = np.asarray(json.load(open(os.path.join(HERE, "camera_intrinsics.json"),
                                     encoding="utf-8"))["camera_matrix"], float)
        self.K = K

    def joints(self):
        return list(self.q)

    def uv(self):
        T = np.asarray(self.kin.fk_positions(self.q), float)
        bTg = np.eye(4)
        bTg[:3, :3] = T[:3, :3]
        bTg[:3, 3] = T[:3, 3] / 100.0
        bTc = bTg @ self.X_true
        p = np.linalg.inv(bTc) @ np.append(P, 1.0)
        if p[2] <= 0.01:
            return None, {"reason": "板在相机后方"}
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        return [fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy], {
            "n_corner": 40, "reproj_rms_px": 0.3,
            "dist_mm": float(np.linalg.norm(p)) * 1000.0}

    def move(self, q, back=14, label=""):
        q = [int(round(v)) for v in q]
        self.check_safe(q, "目标")                 # 和真机同一道护栏
        self.q = [round(v + s) for v, s in zip(q, self.settle)]   # 指令≠到位
        self.n_move += 1
        return self.q


def main():
    k = es.load_X()
    X = np.eye(4)
    X[:3, :3] = k[:3, :3]
    X[:3, 3] = k[:3, 3]

    s = SimPixel(X)
    ref = s.record_uv("sim_ref_uv.json")
    if ref is None:
        return 1

    # 故意把 J1 偏 12 单位（2.9°）
    q = s.joints()
    q[0] += 12
    s.move(q)
    print("\n已把 J1 偏 +12 单位，开始双 SISO 对准")

    hist, g = s.align(ref, max_iter=8, tol_px=2.0, kp=0.9, max_step=10)
    print("\n增益：J1→u %+.2f px/单位，J%d→v %+.2f px/单位"
          % (g["gu"] or 0, g["jv"] + 1, g["gv"] or 0))
    print("像素误差历史：%s" % " → ".join("%.2f" % v for v in hist))
    print("补差动作次数 %d" % s.n_move)
    ok = bool(hist) and hist[-1] <= 2.0
    if hist:
        print("首次 %.2fpx → 末次 %.2fpx，压掉 %.0f%%"
              % (hist[0], hist[-1], 100.0 * (1 - hist[-1] / max(hist[0], 1e-9))))
    print("结论：%s" % ("✅ 双 SISO 收敛到 2px 内" if ok else "🔴 未收敛，别上硬件"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
