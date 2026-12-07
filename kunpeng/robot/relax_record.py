#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""卸力手掰采样：$ARM,RELAX 卸掉六轴力矩 → 定时读 $ARM,READ → 存 CSV → 上力。

为什么需要它
------------
标定「真实机械限位」和「J6 舵机-云台干涉边界」时，最准的传感器就是你的手：
把臂掰到刚好顶住的位置，程序把那一点记录下来。但舵机带位置环时手掰会被顶住
（输出轴不动、电机持续大电流、发热、可能崩齿），所以必须先发 CMD 31 卸力矩。

🔴 安全（按顺序看，别跳）
------------------------
1. **卸力瞬间重力就把臂拉下来，J2 最狠**。运行前先用手托住大臂，或让臂处在
   低位/贴桌姿态。脚本会先打印当前姿态和温度，给你 3 秒准备（--no-countdown 可关）。
2. 卸力期间**不要**再发 POS / J / JD —— 舵机会记住新目标，上力时一并冲过去。
   本脚本只发 READ，安全。
3. 手掰到「顶住」就停，不要硬压：舵机内部是齿轮，掰过头会崩齿。
4. 结束时脚本会**先逐轴把目标写成当前位置、再上力**（固件里做的），所以不会
   朝卸力前的旧目标猛冲。但上力瞬间仍会有一次小幅收紧，手别抽太快。

用法
----
  python3 -u relax_record.py                          # 卸力，20Hz 采样，Ctrl-C 结束
  python3 -u relax_record.py --out /root/x.csv --hz 30
  python3 -u relax_record.py --duration 60            # 采 60 秒自动结束
  python3 -u relax_record.py --fk                     # 同时算爪尖 (x,y,z) 便于画 3D

产物
----
CSV：t, J1..J6, x, y, z, r（--fk 时才有后四列）
"""

import argparse
import csv
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import handeye_collect as hc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/root/kunpeng_vision/relax_record.csv")
    ap.add_argument("--hz", type=float, default=20.0, help="采样频率 Hz（上限约 20，受总线往返限制）")
    ap.add_argument("--duration", type=float, default=0.0, help="采样时长秒；0 = 直到 Ctrl-C")
    ap.add_argument("--fk", action="store_true", help="同时算爪尖 x/y/z（基座系 cm）")
    ap.add_argument("--no-countdown", action="store_true", help="跳过 3 秒准备倒计时")
    ap.add_argument("--keep-load", action="store_true",
                    help="结束时**不**上力（危险：臂会一直软着）")
    args = ap.parse_args()

    bus = hc.Bus()
    kin = None
    if args.fk:
        import handeye_geometry as hg
        kin = hg.Kinematics(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                         "arm_params.json"))

    pos = hc.read_positions(bus)
    print("当前姿态 %s" % (pos,))
    r = bus.ask("ARM,TEMP", timeout=3.0)
    print("温度 %s" % (r,))
    print()
    print("=" * 66)
    print("即将卸力（六轴无力矩）。")
    print("  ⚠ 先用手托住大臂！卸力瞬间 J2 会因重力往下掉。")
    print("  ⚠ 掰到顶住就停，别硬压（齿轮会崩）。")
    if not args.no_countdown:
        for k in (3, 2, 1):
            print("  %d ..." % k)
            time.sleep(1.0)
    print("=" * 66)

    resp = bus.ask("ARM,RELAX", timeout=6.0)
    print("ARM,RELAX -> %s" % (resp or "无回帧"))
    if not (resp or "").startswith("OK"):
        print("🔴 固件没认这条命令（是不是还没烧新固件？）—— 中止，不上力也不采样")
        bus.close()
        return 2

    time.sleep(0.3)
    # 卸力自检：读一次位置，若与卸力前完全一致不说明问题（手还没动），
    # 真正的判据是「掰一下读数会变」—— 提示用户先轻推一下确认。
    print("请轻推一下大臂，确认舵机真的松了（读数会变）…")

    period = 1.0 / max(1.0, args.hz)
    t0 = time.time()
    n = 0
    rows = []
    try:
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            head = ["t", "J1", "J2", "J3", "J4", "J5", "J6"]
            if kin is not None:
                head += ["x", "y", "z", "r"]
            w.writerow(head)
            print("\n开始采样（Ctrl-C 结束）…")
            while True:
                if args.duration > 0 and (time.time() - t0) >= args.duration:
                    break
                q = hc.read_positions(bus)
                if q is None:
                    time.sleep(period)
                    continue
                ts = time.time() - t0
                row = [round(ts, 3)] + list(q)
                if kin is not None:
                    T = kin.fk_positions(q)
                    x, y, z = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
                    row += [round(x, 2), round(y, 2), round(z, 2),
                            round((x * x + y * y) ** 0.5, 2)]
                w.writerow(row)
                rows.append(row)
                n += 1
                if n % 20 == 0:
                    print("  %6.1fs  %s" % (ts, q))
                    f.flush()
                dt = period - (time.time() - t0 - ts)
                if dt > 0:
                    time.sleep(dt)
    except KeyboardInterrupt:
        print("\n\n用户中断采样")

    print("\n共 %d 个采样点 → %s" % (n, args.out))

    if args.keep_load:
        print("⚠ --keep-load：不上力，臂保持软着。想恢复请手动发 $ARM,RELAX,1")
    else:
        print("\n即将上力（目标会先写成当前位置，不会朝旧目标冲）…")
        print("  ⚠ 手离开夹爪，但先别走远")
        time.sleep(1.0)
        resp = bus.ask("ARM,RELAX,1", timeout=8.0)
        print("ARM,RELAX,1 -> %s" % (resp or "无回帧"))
        time.sleep(0.8)
        print("上力后姿态 %s" % (hc.read_positions(bus),))
        print("温度 %s" % (bus.ask("ARM,TEMP", timeout=3.0),))

    bus.close()

    # 简单统计，方便判断这段数据有没有用
    if rows:
        import statistics as st
        print("\n各轴范围（位置单位）：")
        for i in range(6):
            vals = [r[i + 1] for r in rows]
            print("  J%d  min %4d  max %4d  跨度 %3d" % (i + 1, min(vals), max(vals), max(vals) - min(vals)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
