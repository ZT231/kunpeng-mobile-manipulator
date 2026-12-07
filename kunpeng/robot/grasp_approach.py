#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""走到「目标正上方某个高度」并拍照 —— 抓取前的悬停检查。

为什么单独一个脚本
------------------
像素闭环只能消**横向**误差（u,v 两维），**高度和进深是它管不到的**。
所以抓取链路必须分工：
    1) 像素闭环 → 横向对准（已验证 0.64mm）
    2) 几何（相机射线 ∩ 桌面平面 / 已知高度） → 定高度
    3) 本脚本 → 按 (x, y, z) 走位，并在接触前拍照确认夹爪朝向
分工清楚才不会互相掩盖问题。

用法
----
    python3 grasp_approach.py --xy "-5.2,12.3" --z -8.0 --shot /tmp/hover.jpg
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import handeye_collect as hc
import eye_servo as es
import arm_ik
import action_primitives as ap


def _serial_reader(servo):
    """合爪用的读位置（直连串口，不经过 Flask）。"""
    def read6():
        p = hc.read_positions(servo.bus)
        if p is None:
            raise RuntimeError("合爪时 ARM,READ 读不到位置")
        return p
    return read6


def _serial_sender(servo):
    """合爪用的下发（直连串口）。

    为什么不用 action_primitives.send_joint：那条走 HTTP→Flask，
    而本脚本为了独占相机/串口**必须把 Flask 停掉**（见文件头）。
    Flask 没起时 HTTP 版会直接抛「连不上 /api/state」，合爪永远走不到。

    返回语义与 send_joint 一致：True=固件回 OK；False=ERR,7（推不动=堵转信号）；
    其它错误抛异常。ERR,5（过温锁存）先清一次再重试一次。
    """
    def send6(target):
        cmd = "ARM,POS,%s,2000" % ",".join(str(int(v)) for v in target)
        r = (servo.bus.ask(cmd, timeout=8.0) or "")
        if r.startswith("OK"):
            return True
        if r.startswith("ERR,5"):
            servo.clear_fault()
            r = (servo.bus.ask(cmd, timeout=8.0) or "")
            if r.startswith("OK"):
                return True
        if r.startswith("ERR,7"):
            return False
        raise RuntimeError("合爪指令被固件拒绝：%s" % (r or "无回帧"))
    return send6


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("--xy", required=True, metavar="X,Y", help="目标水平坐标（基座系 cm）")
    ap_.add_argument("--z", type=float, required=True, help="爪尖目标高度（cm，基座系）")
    ap_.add_argument("--prefer", type=float, default=90.0,
                     help="首选 tilt（90=爪指最接近水平，即侧向抓）")
    ap_.add_argument("--floor", type=float, default=-60.0)
    ap_.add_argument("--pose", default=None, help="先走到的姿态")
    ap_.add_argument("--cool-to", type=float, default=58.0)
    ap_.add_argument("--shot", default=None)
    ap_.add_argument("--grip", action="store_true",
                     help="到位后用 action_primitives.grip_until_stall 分步合爪（推荐）")
    ap_.add_argument("--grip-max", type=int, default=ap.GRIP_MAX_JAW,
                     help="合爪上限指令值（默认 %d=实测空载上限）" % ap.GRIP_MAX_JAW)
    ap_.add_argument("--close-j6", type=int, default=None,
                     help="⚠ 旧做法：直接发 ARM,J,6,<v>。夹住后指令与实测差上百单位，"
                          "舵机会持续大电流顶住（发热、伤爪）。只在调试时用。")
    ap_.add_argument("--lift", type=float, default=0.0,
                     help="合爪后垂直抬起多少 cm（保持 x/y 与 tilt）")
    ap_.add_argument("--no-park", action="store_true")
    ap_.add_argument("--j4-max", type=int, default=None,
                     help="覆盖 J4 上限（默认不覆盖，直接用 eye_servo.SAFE_BOX 里的 690）。"
                          "2026-12-07 实测：手掰到 643、带力矩走到 588 无堵转、零位 677；"
                          "旧记录里的「堵转 552」是安全盒卡住时的误判。")
    args = ap_.parse_args()

    x, y = [float(v) for v in args.xy.split(",")]
    if args.j4_max is not None:
        print("⚠ J4 上限从 SAFE_BOX 的 %d 改成 %d（手掰实测 643，零位 677）"
              % (es.SAFE_BOX[3][1], args.j4_max))
        es.SAFE_BOX[3] = (es.SAFE_BOX[3][0], args.j4_max)
    s = es.PixelServo(frames=3, verbose=True)
    try:
        print("起始 %s 温度 %s" % (s.joints(), s.temp()))
        s.cool_down(args.cool_to)
        if args.pose:
            s.move([int(v) for v in args.pose.split(",")], label="起始位")

        # 自己扫 tilt 而不是用 action_primitives.best_tilt：
        # 后者的 SAFE_LIMITS 是「机械限位」，不含我这份由堵转实测得到的 SAFE_BOX，
        # 会给出 J2=250 之类的解（低于安全盒）。这里每一档都过 SAFE_BOX。
        pos0 = s.joints()
        sa = s.ik.positions_to_solve_angles(pos0)
        wrist, claw = float(sa[4]), float(sa[5])
        got = None
        t = float(args.prefer)
        while t >= float(args.floor) - 1e-9:
            try:
                ang = s.ik.solve(x, y, args.z, wrist=wrist, claw=claw, tilt=t)
                q = [int(round(v)) for v in s.ik.to_positions(ang)]
                s.check_safe(q, "候选")
                T = np.asarray(s.kin.fk_positions(q), float)
                # 必须查**三维**，不能只查 z：IK 静默夹紧时也可能改掉 J1，
                # 那样 z 对了、x/y 偏几厘米，夹爪会擦着目标过去。
                miss = float(np.linalg.norm(np.asarray(T[:3, 3], float)
                                            - np.array([x, y, args.z], float)))
                if miss > 3.0:
                    t -= 4.0
                    continue          # IK 静默夹紧到别的点，不可信
                got = (t, q)
                break
            except Exception:
                pass
            t -= 4.0
        if got is None:
            print("🔴 (%.2f, %.2f, %.2f) 在安全盒内找不到可行 tilt" % (x, y, args.z))
            return 3
        tilt, q = got
        print("选 tilt=%.1f → 关节 %s" % (tilt, list(q)))
        # 先算一遍 FK 看会落到哪，别盲发
        T = np.asarray(s.kin.fk_positions(list(q)), float)
        print("  预计爪尖 (%.2f, %.2f, %.2f) cm  r=%.2f"
              % (T[0, 3], T[1, 3], T[2, 3], float(np.hypot(T[0, 3], T[1, 3]))))
        s.move(list(q), label="悬停位")
        T2 = np.asarray(s.kin.fk_positions(s.joints()), float)
        print("  实到爪尖 (%.2f, %.2f, %.2f) cm  关节 %s"
              % (T2[0, 3], T2[1, 3], T2[2, 3], s.joints()))

        # ---- 合爪：用项目自带的「位置堵转引导」分步合爪（不要硬发 681）
        #     硬发 681 的后果：位置环一直朝 681 顶，夹住后指令与实测相差上百单位
        #     ⇒ 舵机持续大电流（发热、伤爪）。这正是「J6 一直在用力」的原因。
        #     grip_until_stall 分步合（每步 10 单位）、判到堵转后把指令收到「实测+10」，
        #     只留约 1.3mm 预压 —— 夹得住但不硬顶。
        #     判据：堵转点 ≥ GRIP_EMPTY_POS(665) ⇒ 夹空，返回 None，绝不抬臂。
        gripped = None
        if args.grip:
            j5 = (s.joints() or [None] * 6)[:5]
            if any(v is None for v in j5):
                print("  🔴 读不到 J1~J5，跳过合爪")
            else:
                print("  → 分步合爪（上限 %d，直连串口）" % args.grip_max)
                got = ap.grip_until_stall(list(j5), max_jaw=args.grip_max,
                                          read_fn=_serial_reader(s),
                                          send_fn=_serial_sender(s))
                if got is None:
                    print("  ⚠ 判为「夹空」——不抬臂（grip_until_stall 的硬规则）")
                    return 6
                jaw_cmd, lag, start = got
                gripped = jaw_cmd
                print("  ✅ 夹住：J6 指令收到 %d（堵转滞后 %d，起始 %d）"
                      % (jaw_cmd, lag, start))

        # ---- 旧的硬发方式：只调试用，会持续用力
        if args.close_j6 is not None:
            print("  ⚠ 硬发 J6=%d（会持续顶住，仅调试）" % args.close_j6)
            r = s.bus.ask("ARM,J,6,%d,1500" % args.close_j6, timeout=15.0)
            print("    回帧 %s  回读 %s" % (r, (s.joints() or [None] * 6)[5]))
            gripped = (s.joints() or [None] * 6)[5]

        # ---- 抬起：保持 x/y/tilt，只把 z 抬高
        #     没夹住就不抬（把物体带走一半再掉下去更糟）
        if args.lift and ((not args.grip) or gripped is not None):
            ok2 = None
            t2 = tilt
            step = 0.0
            while step <= abs(args.lift) + 1e-9:
                zt = args.z + (step if args.lift > 0 else -step)
                try:
                    ang = s.ik.solve(x, y, zt, wrist=wrist, claw=claw, tilt=t2)
                    qq = [int(round(v)) for v in s.ik.to_positions(ang)]
                    s.check_safe(qq, "抬升")
                    ok2 = qq
                except Exception as e:
                    print("  ⚠ 抬升 z=%.1f 无解（%s）" % (zt, e))
                    break
                step += 1.0
            if ok2:
                s.move(ok2, label="抬起")
                T3 = np.asarray(s.kin.fk_positions(s.joints()), float)
                print("  抬起后爪尖 (%.2f, %.2f, %.2f) cm" % (T3[0, 3], T3[1, 3], T3[2, 3]))

        if args.shot:
            import cv2
            s.cam.flush(10)
            bgr, _ = s.cam.grab_best(n=4, gap=0.05, flush=4)
            if bgr is not None:
                cv2.imwrite(args.shot, bgr)
                print("已存 %s" % args.shot)
        print("  温度 %s" % (s.temp(),))
        return 0
    except Exception as e:
        print("\n🔴 中止：%s" % e)
        return 5
    finally:
        if not args.no_park:
            try:
                print("→ 回散热位")
                s.move(es.PARK_POSE, back=0, label="散热位", guard=False)
                print("  温度 %s" % (s.temp(),))
            except Exception as e:
                print("  ⚠ 回散热位失败：%s" % e)
        s.close()


if __name__ == "__main__":
    sys.exit(main())
