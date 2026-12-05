# -*- coding: utf-8 -*-
"""arm_move.py —— 带"到位校验"的走位模块（手眼采集 / 抓取共用）。

【为什么需要这个模块】（2026-12-05 实测结论，不是推测）
    总线舵机在大幅走位后会**欠冲**：命令 J3=825，实际停在 836（11 个单位 = 2.64°）；
    再发同一条指令，它原地不动——位置环死区把误差吃掉了。
    同时实测：同一站位重复 3 次，靶标位姿只差 0.04mm，回读本身非常准。
    ⇒ 所以问题**不是"回读位姿 ≠ 真实位姿"，而是"指令位姿 ≠ 到位位姿"**。
    后果：同一张站位表跑两遍，相机会停在两个地方，倾角从 12.96° 漂到 7.20°，
          构图余量忽过忽不过（此前"站 3 昨天 86px、今天 17px"就是这个）。

【本模块的做法】
    走位 → 等稳 → 读回 → 误差 ≤ tol 就收工；
    否则"过冲一截再回来"逼近一次，最多 tries 轮。
    实测能把 11 个单位压到 2~4 个单位（舵机死区 + 摩擦的物理下限，软件榨不干了，
    所以 tol 默认给 2、不要试图压到 0）。

【用法】
    import handeye_collect as hc, arm_move
    bus = hc.Bus()
    r = arm_move.goto(bus, [475, 500, 825, 530, 474, 362])
    r["ok"], r["pos"], r["err"], r["tries"]

    命令行：
    python3 arm_move.py --read                          # 只读当前六路位置
    python3 arm_move.py 475,500,825,530,474,362         # 走位并校验
    python3 arm_move.py 475,500,825,530,474,362 --repeat 5   # 重复 5 次看重复性
"""

from __future__ import annotations

import sys
import time

import handeye_collect as hc

# ---------------------------------------------------------------- 参数
# 6 路软限位（None 表示该关节不在本层收紧，交给固件）。
# J3 / J4 / J6 来自固件 servo_bus.h 的软限位，必须与固件保持一致，否则这里会先撞。
LIMITS = [
    (None, None),   # J1
    (None, None),   # J2
    (10, 940),      # J3 2026-12-05 收到 10~940（前伸到底会顶，别再放大）
    (100, 940),     # J4 支架结构 <90 会堵转（2026-12-03 实测）
    (None, None),   # J5
    (300, 681),     # J6 全张 300 / 全闭 681
]

TOL_UNITS = 2       # 到位判据（单位=0.24°，2 单位≈0.48°）
MAX_TRIES = 3       # 最多补几次过冲逼近
OVER_GAIN = 3.0     # 过冲量 = 误差×3（实验最稳的一档：误差 12 → 过冲 36 再回）
MAX_OVER = 60       # 过冲幅度上限，防止大误差时猛冲（60 单位≈14.4°）
TEMP_WARN = 70.0    # ≥70℃ 只告警
TEMP_STOP = 78.0    # ≥78℃ 直接拒绝走位（固件本身也会限速到 40%）
DUR_MS = 2000       # 走位时长参数，与 handeye_collect 保持一致
SETTLE_TIMEOUT = 40.0


# ---------------------------------------------------------------- 基础
def clamp(target):
    """按软限位裁剪；返回 (裁剪后的目标, 被裁剪的关节说明列表)。"""
    q, notes = [], []
    for i, v in enumerate(target):
        lo, hi = LIMITS[i]
        v = int(round(float(v)))
        if lo is not None and v < lo:
            notes.append("J%d %d→%d(下限)" % (i + 1, v, lo))
            v = lo
        if hi is not None and v > hi:
            notes.append("J%d %d→%d(上限)" % (i + 1, v, hi))
            v = hi
        q.append(v)
    return q, notes


def send(bus, q, dur=DUR_MS, timeout=4.0):
    """下发一条走位指令，返回固件是否回 OK。"""
    r = bus.ask("ARM,POS,%s,%d" % (",".join(str(int(v)) for v in q), dur), timeout=timeout)
    return bool(r) and r.startswith("OK")


def read(bus):
    """读六路当前位置；失败返回 None。"""
    return hc.read_positions(bus)


def max_temp(bus):
    """六路舵机最高温度；读不到返回 None。"""
    r = bus.ask("ARM,TEMP", timeout=1.5)
    if not r.startswith("OK,TEMP,"):
        return None
    try:
        vals = [float(v) for v in r.split(",")[2:8]]
    except ValueError:
        return None
    return max(vals) if vals else None


def err_of(target, pos):
    """逐关节误差（目标 − 实际），单位：位置单位。"""
    return [int(target[i]) - int(pos[i]) for i in range(6)]


def _fmt(q):
    return "[" + ",".join("%d" % v for v in q) + "]"


# ---------------------------------------------------------------- 主入口
def goto(bus, target, tol=TOL_UNITS, tries=MAX_TRIES, dur=DUR_MS,
         check_temp=True, settle_timeout=SETTLE_TIMEOUT, verbose=True, log=print):
    """走到 target 并校验到位。

    返回 dict：
        ok      最终是否把每个关节都压进 tol
        pos     到位后的六路实测位置
        err     target − pos
        tries   实际补了几轮过冲（0 表示一次就走到了）
        elapsed 耗时（秒）
        reason  失败原因（成功时为 ""）
    """
    if len(target) != 6:
        raise ValueError("target 必须是 6 个位置值，收到 %r" % (target,))
    target, notes = clamp(target)
    if notes:
        log("  ⚠ 目标被软限位裁剪：%s" % "；".join(notes))

    if check_temp:
        t = max_temp(bus)
        if t is not None and t >= TEMP_STOP:
            return dict(ok=False, pos=None, err=None, tries=0, elapsed=0.0,
                        reason="舵机 %.0f℃ ≥ %.0f℃，拒绝走位" % (t, TEMP_STOP))
        if t is not None and t >= TEMP_WARN:
            log("  ⚠ 舵机 %.0f℃ 偏高，走位会被固件限速" % t)

    t0 = time.time()
    if not send(bus, target, dur):
        return dict(ok=False, pos=None, err=None, tries=0,
                    elapsed=time.time() - t0, reason="固件未回 OK（串口/指令异常）")

    pos, _dt = hc.wait_stable(bus, timeout=settle_timeout)
    if pos is None:
        pos = read(bus)
    if pos is None:
        return dict(ok=False, pos=None, err=None, tries=0,
                    elapsed=time.time() - t0, reason="到位后读不到位置")

    n = 0
    while True:
        e = err_of(target, pos)
        if max(abs(v) for v in e) <= tol:
            break
        if n >= tries:
            break
        # 过冲一截再回来：先走到"越过目标 2 倍误差"的位置，再退回目标，
        # 让每个关节都从同一个方向落到目标上，把齿隙/死区甩在背后。
        over = [int(round(pos[i] + e[i] * OVER_GAIN)) for i in range(6)]
        over = [min(max(over[i], pos[i] - MAX_OVER), pos[i] + MAX_OVER) for i in range(6)]
        over, _c = clamp(over)
        if over == list(pos):          # 已经顶到限位，没法再逼近
            break
        n += 1
        if verbose:
            log("  ↻ 第%d次逼近：误差 %s → 过冲 %s" % (n, e, _fmt(over)))
        if not send(bus, over, dur):
            return dict(ok=False, pos=pos, err=e, tries=n,
                        elapsed=time.time() - t0, reason="过冲指令未回 OK")
        hc.wait_stable(bus, timeout=settle_timeout)
        if not send(bus, target, dur):
            return dict(ok=False, pos=pos, err=e, tries=n,
                        elapsed=time.time() - t0, reason="回位指令未回 OK")
        p2, _dt = hc.wait_stable(bus, timeout=settle_timeout)
        if p2 is None:
            p2 = read(bus)
        if p2 is None:
            break
        pos = p2

    e = err_of(target, pos)
    ok = max(abs(v) for v in e) <= tol
    res = dict(ok=ok, pos=list(pos), err=e, tries=n,
               elapsed=time.time() - t0,
               reason="" if ok else "误差超出 tol=%d：%s" % (tol, e))
    if verbose:
        log("  → 到位 %s | 误差 %s | 补 %d 轮 | %.1fs %s"
            % (_fmt(pos), e, n, res["elapsed"], "" if ok else "（未进 tol）"))
    return res


# ---------------------------------------------------------------- CLI
def _main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    opts = {}
    for a in argv[1:]:
        if a.startswith("--"):
            k, _, v = a[2:].partition("=")
            opts[k] = v if v != "" else True

    bus = hc.Bus()
    try:
        if "read" in opts:
            p = read(bus)
            print("当前位置 %s" % (_fmt(p) if p else "读取失败"))
            return 0 if p else 1
        if not args:
            print(__doc__)
            return 2
        target = [int(v) for v in args[0].split(",")]
        tol = int(opts.get("tol", TOL_UNITS))
        tries = int(opts.get("tries", MAX_TRIES))
        dur = int(opts.get("dur", DUR_MS))
        rep = int(opts.get("repeat", 1))
        print("目标 %s  tol=%d  tries=%d  dur=%dms  重复 %d 次" % (_fmt(target), tol, tries, dur, rep))
        allpos = []
        for i in range(rep):
            print("[%d/%d]" % (i + 1, rep))
            r = goto(bus, target, tol=tol, tries=tries, dur=dur)
            print("     ok=%s  err=%s  补%d轮  %.1fs  %s"
                  % (r["ok"], r["err"], r["tries"], r["elapsed"], r["reason"]))
            if r["pos"]:
                allpos.append(r["pos"])
        if len(allpos) > 1:
            print("\n重复性（六路极差）：")
            for j in range(6):
                vs = [p[j] for p in allpos]
                print("  J%d: %d ~ %d  极差 %d 单位 (%.2f°)"
                      % (j + 1, min(vs), max(vs), max(vs) - min(vs), (max(vs) - min(vs)) * 0.24))
        return 0
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(_main(sys.argv))
