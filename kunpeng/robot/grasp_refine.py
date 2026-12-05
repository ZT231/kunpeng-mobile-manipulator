#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""物体级像素闭环：把任意颜色/形状目标拉回参考像素。

为什么需要它
------------
标定板闭环（`eye_servo.py`）证明的是"臂能回到某个相机位姿"；抓取要的是
"目标回到爪尖下面"。这两件事在数学上是同一件——只要参考像素是在
**爪尖正好压住目标**那一刻录的：

    参考像素 (u_ref, v_ref) = 爪尖压住目标时，目标在画面里的位置
    ⇒ 把目标拉回 (u_ref, v_ref)，爪尖就重新压住它

而且**这个参考与 X 无关**：它直接描述"相机看到什么 ⇒ 爪尖在哪"，
把手眼、连杆、背隙全部合成进一个二维测量里。X 只在"把相机系位移转成
关节增量"这一步用到，转错只影响收敛快慢。

两种用法
--------
1) 示教（一次即可）
       python3 grasp_refine.py --teach --color red --shape square
   把爪尖摆到目标正上方（或压住它），运行；脚本记录当时的像素 + 关节角。
   参考存 `grasp_ref_<color>.json`，之后所有抓取复用。

2) 运行时（每次抓之前）
       python3 grasp_refine.py --run --color red --shape square
   脚本走到参考姿态 → 检测目标 → 用 J1/J2 把目标拉回参考像素。
   典型残差 ≈1 个位置单位（0.24°，281mm 处 1.2mm），见 MEMORY 的实测记录。

还有一个 `--tip-pixel u,v`：只测「目标中心离这个像素多远」，
用来在照片里量爪尖位置、反推参考像素（不用手眼 X）。
"""

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "vision"))

import eye_servo as es
from color_shape_detector import ColorShapeDetector


def ref_path(color, shape):
    tag = "%s_%s" % (color, shape or "any")
    return os.path.join(HERE, "grasp_ref_%s.json" % tag)


class ObjectPixelServo(es.PixelServo):
    """在 PixelServo 上换掉"像素从哪来"：从颜色/形状检测而不是 ChArUco。

    只重写 uv()，控制律（J1→u、J2→v 的双 SISO + 实测增益 + 量化地板判据）
    完全复用 —— 那套已经在真机上验过 0.61/0.88mm。
    """

    def __init__(self, color, shape=None, config_path=None,
                 anchor=None, dist_mm=None, **kw):
        super(ObjectPixelServo, self).__init__(**kw)
        self.det = ColorShapeDetector(config_path) if config_path else ColorShapeDetector()
        self.obj_color = color
        self.obj_shape = shape
        self.anchor = anchor          # (u,v)：多个同类目标时，选离它最近的那个
        self._dist_mm = dist_mm

    def _pick(self, targets):
        """多个候选里选一个：优先离 anchor 最近的（防止在两颗同样颜色目标间来回跳）。"""
        if self.anchor is not None:
            return min(targets, key=lambda t: (t.cx - self.anchor[0]) ** 2
                                             + (t.cy - self.anchor[1]) ** 2)
        return max(targets, key=lambda t: t.area)

    def uv(self):
        """返回 (板心像素, 诊断信息)。这里"板心"= 目标轮廓中心 (cx, cy)。"""
        best = None
        self.cam.flush(10)
        for _ in range(self.frames):
            bgr, _sh = self.cam.grab_best(n=3, gap=0.05, flush=3)
            if bgr is None:
                continue
            ts = self.det.find(bgr, color=self.obj_color, shape=self.obj_shape)
            if not ts:
                continue
            t = self._pick(ts)
            if best is None or t.area > best.area:
                best = t
        if best is None:
            return None, {"reason": "没找到 %s/%s 目标"
                                    % (self.obj_color, self.obj_shape or "任意形状")}
        return ([float(best.cx), float(best.cy)],
                {"n_corner": 0, "reproj_rms_px": 0.0,
                 "dist_mm": self._dist_mm,
                 "area": float(best.area), "shape": best.shape,
                 "color": best.color, "bbox_wh": [float(best.w), float(best.h)],
                 "fill": float(best.confidence)})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--color", default="red")
    ap.add_argument("--shape", default=None,
                    help="square/rectangle/diamond/circle/triangle/polygon；不填=不限")
    ap.add_argument("--config", default=None, help="颜色阈值 json（默认用 vision/ 下那份）")
    ap.add_argument("--dist-mm", type=float, default=280.0,
                    help="相机到目标的近似距离，只用来把像素误差折算成 mm")

    ap.add_argument("--teach", action="store_true", help="在当前姿态录参考像素")
    ap.add_argument("--run", action="store_true", help="走到参考姿态并对准")
    ap.add_argument("--tip-pixel", default=None, metavar="U,V",
                    help="只测目标离这个像素多远（用来从照片量爪尖位置）")
    ap.add_argument("--target", default=None, metavar="U,V",
                    help="把目标直接伺服到这个绝对像素（不需要参考文件）")
    ap.add_argument("--anchor", default=None, metavar="U,V",
                    help="多个同类目标时锁定离它最近的那个；--target 模式下默认=目标像素")
    ap.add_argument("--shot", default=None, help="对准结束后存一张图再回位（看图验收）")

    ap.add_argument("--perturb-j1", type=int, default=0)
    ap.add_argument("--perturb-j2", type=int, default=0)
    ap.add_argument("--iter", type=int, default=8)
    ap.add_argument("--tol-px", type=float, default=2.0)
    ap.add_argument("--kp", type=float, default=0.9)
    ap.add_argument("--max-step", type=int, default=10)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--pose", default=None,
                    help="示教前先走到的姿态（逗号分隔 6 个），不填=留在原地")
    ap.add_argument("--cool-to", type=float, default=58.0)
    ap.add_argument("--no-cool", action="store_true")
    ap.add_argument("--no-park", action="store_true")
    ap.add_argument("--no-approach", action="store_true",
                    help="不做单向逼近（不先退 J2）；闭环每步重新测量，回差会被下一步吃掉，省一半动作与发热")
    args = ap.parse_args()

    if args.no_approach:
        es.APPROACH_BACK = 0

    rp = ref_path(args.color, args.shape)
    ref = None
    if args.run or args.tip_pixel:
        if os.path.exists(rp):
            with open(rp, encoding="utf-8") as f:
                ref = json.load(f)
            print("参考 %s：u=%.1f v=%.1f（%s）"
                  % (rp, ref["uv"][0], ref["uv"][1], ref.get("created", "?")))
        elif args.run:
            print("🔴 没有 %s，先跑 --teach" % rp)
            return 2
    if args.tip_pixel:
        tip = [float(v) for v in args.tip_pixel.split(",")]

    if args.anchor:
        anchor = [float(v) for v in args.anchor.split(",")]
    elif args.target:
        anchor = [float(v) for v in args.target.split(",")]
    else:
        anchor = ref["uv"] if ref else None

    s = ObjectPixelServo(args.color, args.shape, args.config,
                         anchor=anchor,
                         dist_mm=args.dist_mm, frames=args.frames)
    try:
        print("起始 %s 温度 %s" % (s.joints(), s.temp()))
        if not args.no_cool:
            s.cool_down(args.cool_to)

        # ---------------------------------------------------------- 只测偏移
        if args.tip_pixel:
            uv, d = s.uv()
            if uv is None:
                print("🔴 %s" % d.get("reason"))
                return 3
            du, dv = uv[0] - tip[0], uv[1] - tip[1]
            print("目标 (%0.1f, %.1f)  爪尖像素 (%.1f, %.1f)  偏差 (%+.1f, %+.1f) = %.1fpx"
                  % (uv[0], uv[1], tip[0], tip[1], du, dv, math.hypot(du, dv)))
            print("  → 用 J1 %+d、J2 %+d 可把目标挪到爪尖下方（增益按 5.5px/单位估）"
                  % (round(-du / 5.5), round(-dv / 5.5)))
            return 0

        # ---------------------------------------------------------- 直接伺服到像素
        if args.target:
            tgt = [float(v) for v in args.target.split(",")]
            print("目标像素 (%.1f, %.1f)，锚点 %s" % (tgt[0], tgt[1], anchor))
            if args.pose:
                s.move([int(v) for v in args.pose.split(",")], label="起始位")
            else:
                # 🔴 不给 --pose 就是从**当前姿态**开始；而 cool_down() 会先把臂折到散热位，
                #    那里 J1/J2 的像素增益只有 3.07/2.13（观察位是 6.5/7.5），
                #    而且目标常常不在视野里 —— 2026-12-05 就这样白跑过一轮。
                print("  ⚠ 未给 --pose：将从当前姿态（通常是散热位）开始；"
                      "若目标不在视野或增益<1，请补 --pose")
            hist, g = s.align({"uv": tgt, "dist_mm": args.dist_mm},
                              q_base=list(s._last_cmd or s.joints()),
                              max_iter=args.iter, tol_px=args.tol_px,
                              kp=args.kp, max_step=args.max_step)
            print("\n增益：J1→u %s，J%d→v %s px/单位"
                  % (("%+.2f" % g["gu"]) if g["gu"] else "n/a", g["jv"] + 1,
                     ("%+.2f" % g["gv"]) if g["gv"] else "n/a"))
            if hist:
                print("像素误差：%s" % " → ".join("%.2f" % v for v in hist))
                print("末次 %.1fpx ≈ %.2f mm（按 %.0fmm、1075px）"
                      % (hist[-1], hist[-1] * args.dist_mm / 1075.0, args.dist_mm))
            print("关节 %s" % (s.joints(),))
            if args.shot:
                s.cam.flush(10)
                bgr, _sh = s.cam.grab_best(n=4, gap=0.05, flush=4)
                if bgr is not None:
                    import cv2
                    cv2.imwrite(args.shot, bgr)
                    print("已存 %s" % args.shot)
            ok = bool(hist) and (hist[-1] <= args.tol_px or s.converged)
            print("\n结论：%s" % ("✅ 已把目标伺服到目标像素" if ok else "🔴 未收敛"))
            return 0 if ok else 4

        # ---------------------------------------------------------- 录参考
        if args.teach:
            if args.pose:
                pose = [int(v) for v in args.pose.split(",")]
                print("→ 示教姿态 %s" % (pose,))
                s.move(pose, label="示教位")
            uv, d = s.uv()
            if uv is None:
                print("🔴 %s" % d.get("reason"))
                return 3
            j = s.joints()
            out = {"uv": [round(uv[0], 2), round(uv[1], 2)],
                   "joints_actual": list(j),
                   "joints_cmd": list(s._last_cmd or j),
                   "tilt_deg": round(s.tilt(j), 3),
                   "dist_mm": args.dist_mm,
                   "color": args.color, "shape": args.shape,
                   "area": d.get("area"), "bbox_wh": d.get("bbox_wh"),
                   "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "note": "爪尖压住目标那一刻的目标中心像素；抓取时把目标拉回这里"}
            with open(rp, "w", encoding="utf-8") as f:
                json.dump(out, f, ensure_ascii=False, indent=1)
            print("已录参考 %s" % rp)
            print("  u=%.1f v=%.1f  面积 %.0f  外接 %.1fx%.1f  关节 %s"
                  % (uv[0], uv[1], d.get("area") or 0,
                     (d.get("bbox_wh") or [0, 0])[0], (d.get("bbox_wh") or [0, 0])[1], j))
            return 0

        # ---------------------------------------------------------- 对准
        if not ref:
            print("🔴 需要 --teach / --run / --tip-pixel 之一")
            return 2

        # 老参考文件可能只有 joints_actual（没有 joints_cmd），回退一下，
        # 否则 --run 会抛 KeyError。
        q_base = list(ref.get("joints_cmd") or ref.get("joints_actual") or [])
        if len(q_base) != 6:
            print("🔴 参考文件里没有可用的关节值（joints_cmd/joints_actual）：%s" % rp)
            return 2
        print("→ 参考姿态 %s" % (q_base,))
        s.move(q_base, label="参考位")

        if args.perturb_j1 or args.perturb_j2:
            q2 = list(q_base)
            q2[0] += args.perturb_j1
            q2[1] += args.perturb_j2
            print("故意偏开 J1%+d J2%+d →" % (args.perturb_j1, args.perturb_j2))
            s.move(q2, label="偏开")
            uv2, _ = s.uv()
            if uv2:
                print("  偏开后目标 (%.1f, %.1f)，离参考 %.1f px"
                      % (uv2[0], uv2[1],
                         math.hypot(uv2[0] - ref["uv"][0], uv2[1] - ref["uv"][1])))
            q_base = q2

        hist, g = s.align({"uv": ref["uv"], "dist_mm": args.dist_mm},
                          q_base=q_base, max_iter=args.iter,
                          tol_px=args.tol_px, kp=args.kp, max_step=args.max_step)
        print("\n增益：J1→u %s px/单位，J%d→v %s px/单位"
              % (("%+.2f" % g["gu"]) if g["gu"] else "n/a", g["jv"] + 1,
                 ("%+.2f" % g["gv"]) if g["gv"] else "n/a"))
        if hist:
            print("像素误差：%s" % " → ".join("%.2f" % v for v in hist))
            print("首次 %.1fpx → 末次 %.1fpx，压掉 %.0f%%"
                  % (hist[0], hist[-1], 100.0 * (1 - hist[-1] / max(hist[0], 1e-9))))
            print("末次折算 ≈ %.2f mm（按 %.0fmm 距离、1075px 焦距）"
                  % (hist[-1] * args.dist_mm / 1075.0, args.dist_mm))
        ok = bool(hist) and (hist[-1] <= args.tol_px or s.converged)
        print("\n结论：%s" % ("✅ 物体级闭环收敛" if ok else "🔴 未收敛"))
        return 0 if ok else 4
    except Exception as e:
        print("\n🔴 中止：%s" % e)
        return 5
    finally:
        if not args.no_park:
            try:
                print("\n→ 回散热位 %s" % (es.PARK_POSE,))
                s.move(es.PARK_POSE, back=0, label="散热位", guard=False)
                print("  温度 %s" % (s.temp(),))
            except Exception as e:
                print("  ⚠ 回散热位失败：%s" % e)
        s.close()


if __name__ == "__main__":
    sys.exit(main())
