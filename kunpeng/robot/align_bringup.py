#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上板：像素双 SISO 对准（u→J1，v→J2）。

流程：自己走到能看见板的姿态 → 录参考像素 → 故意把 J1 偏 12 单位
     → 双 SISO 拉回 → 报像素误差与折算毫米。

安全：全部走 BoardServo.move()，内置 SAFE_BOX + 爪尖 z 护栏。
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

CANDIDATES = [
    # 🔴 J3 用 527/528 而不是 514/515：实测这台臂 J3 指令 514 物理上稳定停在 527
    #    （+13 单位 = 3.1° 的舵机位置偏置，FK 用回读已算进去），每次重发 514 都会被
    #    固件判「在线但没动」回 ERR,7。直接发能落到的值，省掉一次无谓的异常。
    ("右上", [575, 309, 527, 312, 469, 362]),   # 离软限位余量最大
    ("左上", [375, 309, 528, 312, 468, 361]),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--perturb-j1", type=int, default=12)
    ap.add_argument("--tol-px", type=float, default=2.0)
    ap.add_argument("--iter", type=int, default=8)
    ap.add_argument("--kp", type=float, default=0.9)
    ap.add_argument("--max-step", type=int, default=10)
    ap.add_argument("--probe", type=int, default=6)
    ap.add_argument("--cool-to", type=float, default=52.0,
                    help="开跑前先降到这个温度（固件 70 起降速，必须留余量）")
    ap.add_argument("--no-cool", action="store_true", help="不等降温，直接跑")
    ap.add_argument("--no-park", action="store_true", help="跑完不回散热位")
    args = ap.parse_args()

    s = es.PixelServo(frames=5)
    try:
        t0 = s.temp()
        print("起始 %s  温度 %s" % (s.joints(), t0))
        if not args.no_cool:
            s.cool_down(args.cool_to)
        print("起始 %s  温度 %s" % (s.joints(), s.temp()))

        found = None
        cmd_pose = None
        for name, pose in CANDIDATES:
            print("\n--- 试 %s %s ---" % (name, pose))
            s.move(pose, label="到位")
            p = s.joints()
            if p and p[2] > 880:
                print("    ⏭ J3 落位 %d 余量不足，换下一个" % p[2])
                continue
            uv, d = s.uv()
            if uv:
                print("    板心像素 (%.1f, %.1f)  角点 %d  重投影 %.3fpx"
                      % (uv[0], uv[1], d["n_corner"], d["reproj_rms_px"]))
                found = (name, uv, d)
                cmd_pose = list(pose)
                break
            print("    ✗ %s" % d.get("reason"))

        if not found:
            print("🔴 两个基准姿态都没拿到，扫 J1 找整块板可见的姿态")
            # 同样用命令值作扫描基线，避免沉降累积（见下面的说明）
            base = list(s._last_cmd or s.joints())
            best = None
            for k in range(0, 31, 6):
                for d in ([0] if k == 0 else [k, -k]):
                    q = list(base)
                    q[0] += d
                    try:
                        s.move(q)
                    except Exception as e:
                        print("    J1%+d 出盒：%s" % (d, e))
                        continue
                    uv, dd = s.uv()
                    if uv is None:
                        print("    J1%+d ✗ %s" % (d, dd.get("reason")))
                        continue
                    score = abs(uv[0] - 960) + abs(uv[1] - 540)
                    print("    J1%+d ✓ u=%.0f v=%.0f 评分 %.0f" % (d, uv[0], uv[1], score))
                    if best is None or score < best[0]:
                        best = (score, q, uv, dd)
            if best is None:
                print("🔴 扫遍也没找到整块板可见的姿态")
                return 2
            score, q, uv, dd = best
            print("  → 选 J1 偏移后的姿态 %s（评分 %.0f）" % (q[:4], score))
            s.move(q)
            cmd_pose = list(q)
            found = ("扫J1", uv, dd)

        name, uv, d = found
        ref = s.record_uv()
        if ref is None:
            return 3

        q = s.joints()
        # 🔴 扰动必须基于**命令值**而不是实测值。
        #    这台臂每次落位都比命令低 7~13 单位，若用实测值 + 10 当新命令，
        #    等于把沉降又叠一次，之后每次 move() 复现同一命令都会再叠一次，
        #    三次就把板顶出画面（2026-12-05 现场：「基线没解出」×3）。
        q2 = list(cmd_pose)
        # 🔴 扰动方向朝画面内侧：板在 u>960 就往小的方向偏，否则往大的偏。
        #    朝外偏会把板推成切边，像素中心就不再是板心（已踩过一次）。
        sign = -1 if uv[0] > 960 else 1
        q2[0] += sign * args.perturb_j1
        print("\n故意把 J1 偏 %+d 单位（朝画面内侧）→" % (sign * args.perturb_j1))
        s.move(q2)
        uv2, _ = s.uv()
        if uv2:
            print("    偏开后板心 (%.1f, %.1f)，偏了 %.1f px"
                  % (uv2[0], uv2[1], math.hypot(uv2[0] - uv[0], uv2[1] - uv[1])))

        hist, g = s.align(ref, q_base=q2, max_iter=args.iter, tol_px=args.tol_px,
                          kp=args.kp, max_step=args.max_step)
        print("\n增益：J1→u %s px/单位，J%d→v %s px/单位"
              % (("%+.2f" % g["gu"]) if g["gu"] else "n/a", g["jv"] + 1,
                 ("%+.2f" % g["gv"]) if g["gv"] else "n/a"))
        if hist:
            print("像素误差：%s" % " → ".join("%.2f" % v for v in hist))
            dist_mm = (ref.get("dist_mm") or 250.0)
            print("首次 %.1fpx → 末次 %.1fpx，压掉 %.0f%%"
                  % (hist[0], hist[-1], 100.0 * (1 - hist[-1] / max(hist[0], 1e-9))))
            print("末次折算 ≈ %.2f mm（距离 %.0fmm，1075px 焦距）"
                  % (hist[-1] * dist_mm / 1075.0, dist_mm))
        # 判据：要么残差进 tol，要么已经到命令量化下限（s.converged）。
        # 后者不是放宽标准 —— 1 个位置单位 = 0.24°，本机构实测 5.2~5.5 px/单位，
        # 换到 281mm 处就是 1.18mm，低于它物理上命令不出来。
        ok = bool(hist) and (hist[-1] <= args.tol_px or s.converged)
        print("\n结论：%s" % ("✅ 真机双 SISO 收敛" if ok else "🔴 未收敛"))
        return 0 if ok else 4
    except Exception as e:
        # 温度护栏、固件拒绝、安全盒都从这里出来，不要把整段 traceback 当结果
        print("\n🔴 中止：%s" % e)
        return 5
    finally:
        # 🔴 不管成功失败都必须离开高温姿态：这台臂在 J2≈310 水平前伸时，
        #    光是"保持不动"就以约 4℃/min 的速度升温（实测 41→74℃/9min）。
        if not args.no_park:
            try:
                print("\n→ 回散热位 %s（折叠，力矩最小）" % (es.PARK_POSE,))
                s.move(es.PARK_POSE, back=0, label="散热位", guard=False)
                print("  温度 %s" % (s.temp(),))
            except Exception as e:
                print("  ⚠ 回散热位失败：%s" % e)
        s.close()


if __name__ == "__main__":
    sys.exit(main())
