#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""J5（腕滚）落位重复性 + 双向回读差 实测 —— 纯舵机回读，不需相机、不动其他轴。

为什么单独测 J5
----------------
J5 是腕滚，只带动夹爪旋转；它**不进 FK、相机不随 J5 转**（相机装 J4，J5 在下游）。
所以 J5 的问题只影响「夹爪旋转对齐」，不影响手眼/视觉闭环。它实测背隙 3.6°(15 单位)、
是二手替换件，固件已对它做「越过目标 24 单位→停 150ms→反向慢速逼近」的单侧逼近补偿。

🔴 关键测量原理（先看懂再跑，否则会误判）
----------------------------------------
幻尔舵机位置回读是**输出轴**电位器（高精度电位器回报输出轴角度），位置环以输出轴为
反馈 ⇒ 稳态时舵机会把齿轮背隙**补偿掉**，回读恒等于目标（只差死区 ~0.3°）。
所以：
  * 3.6° 那个**真实背隙**是「换向空程」（电机转、输出轴不动的那段），**稳态回读看不见**；
  * 本脚本测的是**落位重复性**（同向多次逼近，回读稳不稳）和**双向回读差**（含死区，
    不是背隙），它回答的是「J5 定位可不可复现」，不是「背隙多大」。
要测**真背隙**必须用**外部基准**（相机看夹爪实际转角，正反向逼近看夹爪角差），
不受舵机闭环影响 —— 方法见脚本末尾 print 的说明。

用法
----
  python3 -u test_j5_backlash.py --j5 465 --cycles 6
  （先确认夹爪周围无障碍：J5 会让夹爪转动 ~14°）
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import handeye_collect as hc

SAFE_OTHERS = [475, 514, 289, 677, 465]   # J1~J5 零位（J5 会被覆盖）；J6 另给


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--j5", type=int, default=465, help="J5 目标位置（零位 465，范围 10~990）")
    ap.add_argument("--delta", type=int, default=60, help="逼近前的偏移量（单位，60≈14°）")
    ap.add_argument("--cycles", type=int, default=6, help="每个方向逼近几次")
    ap.add_argument("--j6", type=int, default=681, help="J6 保持值（681=全闭）")
    args = ap.parse_args()

    bus = hc.Bus()
    cur = hc.read_positions(bus)
    print("起始 %s" % (cur,))
    if cur is None:
        print("🔴 读不到位置，检查串口/上电")
        return 4

    # 锁住 J1~J4、J6 不动，只动 J5
    base = [int(cur[0]), int(cur[1]), int(cur[2]), int(cur[3]), int(args.j5), int(args.j6)]

    def goto(target5):
        """只改 J5 到 target5，其余轴保持 base。走 A 位路径（会经过 J5 单侧逼近补偿）。"""
        pos = list(base)
        pos[4] = int(target5)
        bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in pos), timeout=5.0)
        p, el = hc.wait_stable(bus, timeout=30.0)
        return p

    groups = {}
    try:
        for name, sign in (("正向逼近(从低往高)", -1), ("反向逼近(从高往低)", +1)):
            print("\n=== %s ===" % name)
            reads = []
            for k in range(args.cycles):
                # 先退到偏移位，再从这个方向逼近目标
                goto(args.j5 + sign * args.delta)
                p = goto(args.j5)
                if p is None:
                    print("    第%d次：没读到落位" % (k + 1))
                    continue
                r = int(p[4])
                reads.append(r)
                print("    第%d次  J5 回读 = %d（目标 %d，偏差 %+d）"
                      % (k + 1, r, args.j5, r - args.j5))
                time.sleep(0.15)
            if reads:
                v = np.asarray(reads, float)
                groups[name] = {"reads": reads,
                                "mean": float(v.mean()), "std": float(v.std(ddof=1)),
                                "range": float(v.max() - v.min())}
                print("    均值 %.2f  σ %.3f  极差 %.1f  单位" % (v.mean(), v.std(ddof=1),
                                                              v.max() - v.min()))
    finally:
        # 回到 J5 目标位（夹爪摆正）
        try:
            goto(args.j5)
        except Exception:
            pass

    if len(groups) == 2:
        a, b = list(groups.values())
        pool_std = float(np.sqrt((a["std"] ** 2 + b["std"] ** 2) / 2))
        diff = abs(a["mean"] - b["mean"])
        print("\n" + "=" * 62)
        print("单向重复性 σ（并合）  : %.3f 单位 ≈ %.2f°" % (pool_std, pool_std * 0.24))
        print("双向均值差           : %.2f 单位 ≈ %.2f°（含死区，不是背隙）"
              % (diff, diff * 0.24))
        print("J5 死区规格           : 0.3° ≈ 1.25 单位")
        print("\n判读：")
        print("  • σ 小(≲2单位≈0.5°) ⇒ 补偿后落位可复现，J5 定位够用")
        print("  • 双向差接近死区(1.25单位) ⇒ 稳态回读看不出背隙（正常，闭环已补偿）")
        print("  • 双向差远大于死区 ⇒ 回读有跟随误差，值得查舵机/供电")

    print("\n" + "-" * 62)
    print("【想测真背隙 3.6°？必须用外部基准，本脚本测不到】方法：")
    print("  1. 夹爪上贴视觉标记（或利用爪的不对称形状），相机对准夹爪；")
    print("  2. J5 从正/反两个方向逼近同一指令位置（各 N 次）；")
    print("  3. 每次用视觉测「夹爪实际旋转角」（不经舵机闭环，是真实输出角）；")
    print("  4. 正/反向夹爪角的均值差 = 真实背隙；单向 σ = 补偿后的残余。")
    print("  这正是 test_hysteresis.py 测板心的思路，改成测夹爪角即可。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
