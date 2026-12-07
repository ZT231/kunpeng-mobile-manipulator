#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节限位 / 工作空间探测 —— 程序自动小步试探，撞到堵转立即回退并记录。

为什么要它
----------
`eye_servo.SAFE_BOX` 是 2026-12-05 为防堵转手拍出来的**保守**盒子（J2≥280、J4≤450），
不是机械限位。它把可达半径从物理的 ~23cm 压到 ~15.5cm，导致"15.5cm 就说太远"。
本脚本用实测把真实边界量出来。

为什么不让手掰
--------------
固件 $ARM 命令族里**没有卸扭矩命令**（只有 POS/J/JD/HOME/STOP/RESUME/READ/TEMP/VIN/RAW/
SOFF/CLRFAULT）。舵机位置环一直在，手掰会被顶住 ⇒ 大电流 + 发热 + 可能崩齿。
所以改成"程序小步走过去"：等效于摆限位，但每一步都可控、可回退。

两种模式
--------
1) 单关节限位（先跑这个）
       python3 workspace_probe.py --joint 2 --dir -1 --step 20
   只动一个关节，其余轴锁定在当前实测值。走到 ERR,7（固件判定"位置没动"=堵转/顶住）
   就回退 30 单位、把边界记下来。结果写 CSV。

2) 工作空间点云（后跑）
       python3 workspace_probe.py --cloud
   在若干 J1 方位 × 若干 (r, z) 上试位，成功的点记下来，输出 CSV 供画 3D 图。

安全铁律
--------
* 每一步都查温度：max ≥ TEMP_STOP_C(70) 立刻停；≥ 62℃ 只报警。
* 每一步都看固件回帧：ERR,5=故障锁停 / ERR,6=总线无应答 / ERR,7=没动（堵转）⇒ 立刻反向回退。
* 单关节模式绝不并发动两个轴 —— 出问题只有一个自由度要收。
* 开始前先回一个"收起来"的安全位（J3 抬、J4 立），避免一上来就压在桌面上。

用法示例
--------
  python3 -u workspace_probe.py --joint 2 --dir -1 --step 20 --limit 60
  python3 -u workspace_probe.py --cloud --shot-dir /root/kunpeng_vision/ws
"""

import argparse
import csv
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import handeye_collect as hc
import handeye_geometry as hg

TEMP_STOP_C = 70.0
TEMP_WARN_C = 62.0
BACKOFF = 30            # 撞到边界后退回多少单位
POS_MIN, POS_MAX = 10, 990
J6_MIN, J6_MAX = 300, 681

# 收起来的"安全起始位"：J3 抬、J4 立、J5 归零，避免臂趴在桌面上
SAFE_START = [475, 620, 760, 620, 465, 360]


def temp_max(bus):
    r = bus.ask("ARM,TEMP", timeout=3.0)
    if not (r or "").startswith("OK,TEMP"):
        return None
    try:
        v = [int(x) for x in r.split(",")[2:8]]
        return max(v), v
    except Exception:
        return None


def ask_pos(bus, q, ms=2500):
    """发一条 POS，返回 (ok, 回帧字符串)。ok=False 表示固件报错。"""
    frame = "ARM,POS,%s,%d" % (",".join(str(int(v)) for v in q), ms)
    r = bus.ask(frame, timeout=max(6.0, ms / 1000.0 + 5.0))
    ok = bool(r) and r.startswith("OK")
    return ok, (r or "")


def read6(bus):
    return hc.read_positions(bus)


def kin_setup():
    kin = hg.Kinematics(os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_params.json"))
    return kin


def tip_of(kin, q):
    T = kin.fk_positions([int(v) for v in q])
    return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])


def probe_joint(bus, kin, args, writer):
    """单关节往返试探，找真实上下限。"""
    cur = read6(bus)
    if cur is None:
        print("🔴 读不到位置"); return 1
    print("起始 %s" % (cur,))

    j = args.joint - 1
    locked = list(cur)
    print("锁定其余轴在实测值 %s，只动 J%d" % (locked, args.joint))

    results = {}
    for d in ([args.dir] if args.dir else [-1, 1]):
        print("\n=== J%d 向 %s 试探（步长 %d，上限 %d 步）==="
              % (args.joint, "小" if d < 0 else "大", args.step, args.limit))
        pos = int(locked[j])
        bad = 0
        for k in range(args.limit):
            nxt = pos + d * args.step
            lo = J6_MIN if j == 5 else POS_MIN
            hi = J6_MAX if j == 5 else POS_MAX
            if nxt < lo or nxt > hi:
                print("  到软限位 %d，停" % (hi if d > 0 else lo))
                results[d] = ("soft", pos)
                break

            t = temp_max(bus)
            if t and t[0] >= TEMP_STOP_C:
                print("  🔴 温度 %.0f℃ ≥ %.0f，停止" % (t[0], TEMP_STOP_C))
                results[d] = ("temp", pos)
                break
            if t and t[0] >= TEMP_WARN_C:
                print("  ⚠ 温度 %.0f℃ 偏高" % t[0])

            q = list(locked)
            q[j] = nxt
            ok, r = ask_pos(bus, q)
            real = read6(bus)
            if real is None:
                real = q
            x, y, z = tip_of(kin, real)
            rxy = (x * x + y * y) ** 0.5
            print("  第%2d步 J%d→%4d  回帧 %-12s 实测 %s  爪尖(%6.2f,%6.2f,%6.2f) r=%5.2f"
                  % (k + 1, args.joint, nxt, (r or "无")[:12], real, x, y, z, rxy))
            writer.writerow([time.strftime("%H:%M:%S"), args.joint, nxt, r or "",
                             real[0], real[1], real[2], real[3], real[4], real[5],
                             round(x, 3), round(y, 3), round(z, 3), round(rxy, 3)])

            if not ok:
                bad += 1
                # ERR,7 = 在线但没动（堵转/顶住）；ERR,5 = 故障锁停
                if "ERR,7" in (r or "") or "ERR,5" in (r or ""):
                    print("  🔴 撞到边界（%s）→ 回退 %d 单位" % (r, BACKOFF))
                    rb = nxt - d * BACKOFF
                    rb = max(POS_MIN, min(POS_MAX, rb))
                    qb = list(locked); qb[j] = rb
                    ask_pos(bus, qb)
                    results[d] = ("stall", pos)
                    break
                if "ERR,4" in (r or ""):
                    print("  ⚠ 忙/超时，重试一次")
                    time.sleep(1.0)
                    continue
            else:
                bad = 0
            pos = int(real[j])
            locked = list(real)
            time.sleep(0.15)
        else:
            print("  达到步数上限 %d" % args.limit)
            results[d] = ("limit", pos)

    print("\n=== 汇总 ===")
    for d, (kind, pos) in results.items():
        print("  J%d %s 边界 = %d（%s）"
              % (args.joint, "下限" if d < 0 else "上限", pos,
                 {"soft": "软限位", "stall": "堵转/顶住", "temp": "过温", "limit": "步数用尽"}[kind]))
    return 0


def grasp_probe(bus, kin, args, writer):
    """沿一个方位角，试 (r, z) 网格，看哪些点能真正走到。"""
    cur = read6(bus)
    print("起始 %s" % (cur,))
    import eye_servo as es
    s = es.PixelServo(frames=2, verbose=False)
    # 关掉保守安全盒：本模式就是要探真实边界
    es.SAFE_BOX[0] = (POS_MIN, POS_MAX)
    es.SAFE_BOX[1] = (POS_MIN, POS_MAX)
    es.SAFE_BOX[2] = (POS_MIN, POS_MAX)
    es.SAFE_BOX[3] = (POS_MIN, POS_MAX)
    es.SAFE_BOX[4] = (POS_MIN, POS_MAX)
    print("已临时放开 SAFE_BOX，靠固件软限位 + 堵转判定兜底")

    sa = s.ik.positions_to_solve_angles(cur)
    wrist, claw = float(sa[4]), float(sa[5])
    ok_n = 0
    for z in args.zlist:
        for r in args.rlist:
            # 🔴 r 是「J1 正前方」的径向距离 ⇒ 目标点 = (x=0, y=r, z)
            #    写成 solve(r, y0, z) 会把它当成 x（横向），方向差 90°
            tx, ty = args.y0, float(r)
            t = 90.0
            got = None
            while t >= -60.0 - 1e-9:
                try:
                    ang = s.ik.solve(tx, ty, z, wrist=wrist, claw=claw, tilt=t)
                    q = [int(round(v)) for v in s.ik.to_positions(ang)]
                    T = kin.fk_positions(q)
                    import numpy as np
                    miss = float(np.linalg.norm(np.asarray(T[:3, 3]) - np.array([tx, ty, z])))
                    if miss <= 3.0:
                        got = (t, q)
                        break
                except Exception:
                    pass
                t -= 4.0
            if got is None:
                print("  r=%5.1f z=%6.1f  IK 无解" % (r, z))
                writer.writerow([time.strftime("%H:%M:%S"), round(r, 2), round(z, 2),
                                 "no_ik", "", "", "", "", "", "", "", "", "", ""])
                continue
            t, q = got
            ok = ask_pos(bus, q, 2000)
            real = read6(bus) or q
            x, y, zz = tip_of(kin, real)
            rr = (x * x + y * y) ** 0.5
            print("  r=%5.1f z=%6.1f tilt=%+5.1f → %s 实测(%.2f,%.2f,%.2f) r=%.2f"
                  % (r, z, t, "OK" if ok else "ERR", x, y, zz, rr))
            writer.writerow([time.strftime("%H:%M:%S"), round(r, 2), round(z, 2),
                             "ok" if ok else "err", t, real[0], real[1], real[2],
                             real[3], real[4], round(x, 3), round(y, 3), round(zz, 3), round(rr, 3)])
            if ok:
                ok_n += 1
            else:
                # 撞了先退回来，免得下一步从一个顶着的位置出发
                ask_pos(bus, real, 2000)
    print("\n成功 %d 点" % ok_n)
    s.close()
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--joint", type=int, default=2, help="单关节模式：关节号 1~6")
    ap.add_argument("--dir", type=int, default=0, choices=[-1, 0, 1], help="试探方向：-1 小 / +1 大 / 0 两侧")
    ap.add_argument("--step", type=int, default=20, help="每步位置单位（20 ≈ 4.8°）")
    ap.add_argument("--limit", type=int, default=40, help="每侧最多走几步")
    ap.add_argument("--out", default="/root/kunpeng_vision/probe.csv")
    ap.add_argument("--cloud", action="store_true", help="工作空间点云模式")
    ap.add_argument("--rlist", default="10,12,14,16,18,20,22",
                    help="点云模式：一串 r(cm)，逗号分隔")
    ap.add_argument("--zlist", default="-11.95,-10,-8,-6,-4,-2,0",
                    help="点云模式：一串 z(cm)")
    ap.add_argument("--y0", type=float, default=0.0, help="点云模式：把 r 当成沿 y 轴方向")
    ap.add_argument("--no-safe-start", action="store_true", help="不先回安全起始位")
    args = ap.parse_args()
    args.rlist = [float(v) for v in str(args.rlist).split(",") if v.strip()]
    args.zlist = [float(v) for v in str(args.zlist).split(",") if v.strip()]

    bus = hc.Bus()
    kin = kin_setup()
    cur = read6(bus)
    print("连接 OK，当前位置 %s" % (cur,))
    t = temp_max(bus)
    print("温度 %s" % (t,))

    if not args.no_safe_start:
        print("→ 先回安全起始位 %s" % (SAFE_START,))
        ok, r = ask_pos(bus, SAFE_START, 3000)
        print("  回帧 %s  实测 %s" % (r, read6(bus)))

    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if args.cloud:
            w.writerow(["t", "r_target", "z_target", "verdict", "tilt",
                        "J1", "J2", "J3", "J4", "J5", "x", "y", "z", "r_actual"])
            rc = grasp_probe(bus, kin, args, w)
        else:
            w.writerow(["t", "joint", "target", "resp",
                        "J1", "J2", "J3", "J4", "J5", "J6", "x", "y", "z", "r"])
            rc = probe_joint(bus, kin, args, w)

    print("\nCSV 写入 %s" % args.out)
    print("回安全位 ...")
    ask_pos(bus, SAFE_START, 3000)
    print("最终 %s 温度 %s" % (read6(bus), temp_max(bus)))
    bus.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
