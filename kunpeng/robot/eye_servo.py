#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉闭环对齐（一次到位 → 拍帧 → 补差 → 再确认）。

为什么这样设计（关键，别改）
--------------------------
普通「look-then-move」的误差是**串起来**的：相机测角误差 + 手眼 X 误差 + FK 误差 +
机械臂定位误差。它们相加，所以标定再好也压不到毫米以下。

本模块把控制量换成**相机自己看到的位置**：
    误差 ε = t_now − t_ref        （都在相机坐标系里，只需要 PnP，不需要 X、不需要 FK）
    相机需要平移 δ_base = R_bTc · ε
每补一次，误差就被"重新测量"一次，而不是被"推算"一次。于是：

    ★ 闭环的不动点是「目标回到参考相机位姿」，由测量**直接定义**，
      与 X 准不准、FK 准不准**无关**；模型误差只改变收敛快慢，不改变最终精度。

这正是视觉伺服相对开环的收益来源（文献里 look-then-move ±3.7mm → 伺服 ±0.5mm）。
反过来说：**如果只重算 bTt 再比较，那是自洽性检查，什么也修不了**——这点必须先分清。

参考位姿 t_ref 怎么来
--------------------
在"爪尖正好在目标上"的那次示教里录一次（`--record`），或者用标定板中心当参考。
之后任何一次运行，都只是把目标"摆回"那个相对位置。

用法
----
  python3 -u eye_servo.py --record                 # 录参考（爪尖当前就在参考点上）
  python3 -u eye_servo.py --run                    # 直接对齐到参考
  python3 -u eye_servo.py --run --perturb 12 0 0    # 先故意偏 12mm，再让闭环拉回来
"""

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import handeye_collect as hc
import measure_board as mb
import arm_move as am

REF_PATH = os.path.join(HERE, "eye_ref.json")

# 🔴 安全盒（2026-12-07 全面重测后重写，优先级高于 arm_move.LIMITS）
#    arm_move.LIMITS 里 J1/J2/J5 是 None（不管），J3/J4 只到固件的 940，
#    结果补差把 J2 推到 914、J3 顶到 948 堵转。所以要有一层"比固件更紧"的盒。
#
#    【2026-12-05 的旧盒为什么被推翻】
#      旧值 J1 340~650 / J2 280~740 / J3 480~895 / J4 285~450 是"从几次堵转事故
#      反推的中点"，只保证"安全"，完全没测过机械极限。实测结果显示它把行程砍了一半：
#      J2≥280 直接把工作半径限制在 r≈15cm，而带力矩实测能稳定走到 r=31.7cm。
#
#    【新值的来源：两层实测，缺一不可】
#      ① 机械极限（2026-12-07 手掰采样，固件 $ARM,RELAX 卸力后手掰到底，2340 点）：
#           J1 199~777 / J2 70~909 / J3 272~923 / J4 226~643（J4 后仰段未掰到）
#      ② 带力矩复验（2026-12-07 reach_verify.py，8 个半径 16~32cm 全部走通）：
#           零 ERR,7、最高温 51℃；r=32 时 J2=91、J4=588 仍有余量
#
#    【取法】机械极限内缩 30 单位（≈7.2°）作为带力矩边界——和复验时用的余量一致。
#      三个必须偏离"纯内缩 30"的地方，原因是**零位不在实测区间正中**：
#        · J3 零位 289，低于 272+30=302 ⇒ 下限收到 280（否则 HOME 会被自己拒掉）
#        · J4 零位 677，高于手掰上限 643（后仰段没测到）⇒ 上限取 690（零位 +13），
#          且**绝不能按 643 收**，否则整臂回零会失败
#        · J2 下限用 90 而不是 100：r=32 的命令姿态是 J2=97，复验时实测 J2=91
#          仍无堵转（手掰极限 70），所以 90 是有实测支撑的边界，不是随手放宽
#        · J5/J6 这轮没测（手掰只到 433~519、J6 未掰）⇒ 保持旧值不动
#    ⇒ 改这里之前，先看有没有新的实测记录；也可以写 safe_box.json 覆盖，不改代码。
SAFE_BOX = [
    (229, 747),   # J1  手掰 199~777 内缩 30
    (90, 879),    # J2  手掰 70~909；下限 90 由 r=32 实测 J2=91 支撑
    (280, 893),   # J3  手掰 272~923；下限受零位 289 约束，只能到 280
    (256, 690),   # J4  手掰 226~643 内缩（下限 256）；上限受零位 677 约束，取 690
    (300, 700),   # J5  本轮未测，保持旧值
    (300, 681),   # J6  本轮未测，保持旧值（681 = 全闭）
]
# 爪尖最低允许高度（cm，基座系；z=0 是安装面/小车顶板面）。
# 🔴 旧值 -6.0 是早期猜的，装车后桌面在 z=-11.95，-6.0 会把「悬停在方块上方 9cm」
#    这种完全合法的动作判成压太深（2026-12-05 现场拦下了一次正常下降）。
#    现在按真实桌面定：桌面 -11.95，留 1.5mm 余量 → -11.80。
TIP_Z_MIN_CM = -11.80

# 🔴 温度护栏（2026-12-05 反复过热两次后加）
#    固件阈值（Core/Inc/servo_bus.h）：<70 全速 / 70~75 降到 70% / ≥75 降到 40% / ≥80 锁停。
#    降到 70% 之后，18 单位的行程在落位窗口里只走 2 单位 → 固件判「没动」回 ERR,7，
#    看起来像通信故障，实际是热的。所以必须在 70 之前就自己收手。
#    热源不是运动而是**保持力矩**：J2≈310 水平前伸（r=17cm）时 9 分钟就从 41℃ 涨到 74℃；
#    折叠位 PARK（r≈5cm）力矩最小，是散热位。
TEMP_STOP_C = 70.0      # 超过就拒绝继续（= 固件开始降速的 70℃ 本身）
#   为什么不设 62：实测折叠位下 J2 会稳在 64℃ 不降（那个姿态对 J2 仍是高力矩），
#   设 62 会永远开不了工。64℃ 在固件里仍是 NORMAL 档（<70 全速），可以测。
TOL_ERR7 = 30           # ERR,7 容忍带（位置单位）：实测 J3 有 +13 的固定偏置
APPROACH_BACK = 14      # 单向逼近时 J2 先退多少单位；0=不退（闭环里可关，省一半动作/发热）
                        #   为什么闭环里能关：单向逼近是为了消除开环回差，
                        #   而像素闭环每步都重新测量，回差会被下一次补差吃掉。
PARK_POSE = [499, 653, 857, 331, 469, 359]   # 折叠散热位：实测 tip r≈5cm，力矩最小

_SAFE_JSON = os.path.join(HERE, "safe_box.json")
if os.path.exists(_SAFE_JSON):
    try:
        with open(_SAFE_JSON, encoding="utf-8") as _f:
            _sb = json.load(_f)
        SAFE_BOX = [tuple(v) for v in _sb["box"]]
        TIP_Z_MIN_CM = float(_sb.get("tip_z_min_cm", TIP_Z_MIN_CM))
        print("已加载 safe_box.json：%s" % (SAFE_BOX,))
    except Exception as _e:
        print("⚠ safe_box.json 读不了，用内置值：%s" % _e)


def load_X(path=None):
    path = path or os.path.join(HERE, "handeye_X.json")
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    M = np.asarray(d["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]
    return X


class BoardServo(object):
    """以 ChArUco 板为目标的视觉闭环。

    只依赖：相机（测量）+ 串口（走位）。不需要 X 来算控制量 —— X 只用来把
    "相机系的小位移"转到"基座系的小位移"，转错只会让收敛慢一点。
    """

    def __init__(self, frames=5, x_path=None, verbose=True):
        self.X = load_X(x_path)
        self.kin = hc.load_kin()
        self.ik = hc.load_ik()
        self.cb = hc.board_center_offset()
        self.det = mb.make_detector()
        self.bus = hc.Bus()
        self.cam = hc.Cam()
        self.frames = frames
        self.v = verbose
        self._last_cmd = None       # 上一次真正下发过的命令值（见 move 里的说明）
        self.converged = False      # align() 是否真的收敛（含"到量化地板"也算）

    # ------------------------------------------------------------ 测量
    def measure(self):
        """连拍几帧取重投影最小的那帧，返回 (cTt 4x4, info)。"""
        best = None
        self.cam.flush(12)
        for _ in range(self.frames):
            bgr, _sh = self.cam.grab_best(n=3, gap=0.05, flush=3)
            cTt, d = mb.solve_one(self.det, bgr)
            if cTt is None:
                continue
            if best is None or d["reproj_rms_px"] < best[1]["reproj_rms_px"]:
                best = (cTt, d)
        return best if best else (None, {"reason": "没解出"})

    def joints(self):
        return hc.read_positions(self.bus)

    def tilt(self, pos=None):
        return float(self.ik.tilt_from_positions(pos or self.joints()))

    def tip_cmd(self, pos=None):
        """当前爪尖位置（cm，IK 输入口径）。用 FK 作初值，之后靠增量累积。"""
        T = np.asarray(self.kin.fk_positions(pos or self.joints()), float)
        return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3])]

    # ------------------------------------------------------------ 温度
    def temp(self):
        """读六轴温度（℃）。读不到返回 None。"""
        r = self.bus.ask("ARM,TEMP", timeout=4.0)
        if not (r or "").startswith("OK"):
            return None
        try:
            t = [int(v) for v in r.split(",")[2:8]]
        except Exception:
            return None
        return t if len(t) == 6 else None

    def temp_max(self):
        t = self.temp()
        return None if t is None else max(t)

    def guard_temp(self, limit=None, where="走位"):
        """温度超限直接抛错。宁可失败，不要在半速状态下测出一堆假精度。"""
        t = self.temp()
        if t is None:
            return
        lim = TEMP_STOP_C if limit is None else limit
        if max(t) >= lim:
            raise RuntimeError(
                "%s前温度过高 %s（max %d℃ ≥ %.0f℃；固件 70 降速 / 75 降到 40%% / 80 锁停）"
                % (where, t, max(t), lim))
        if self.v:
            print("    温度 %s（max %d℃）" % (t, max(t)))

    def cool_down(self, target_c=52.0, timeout_s=900.0, park=True):
        """先回折叠散热位，再等降温到 target_c。

        🔴 顺序不能反（2026-12-05 现场踩到）：
           这台臂的热源不是运动而是**保持力矩**。J2≈310 水平前伸（r=17cm）时，
           光是静止保持就以约 4℃/min 升温，实测在 72~75℃ 卡了 109s 一度没降。
           所以必须**先回折叠位**（r≈5cm，力矩最小）再等温度；
           先等温度再回位，等于在火炉边上等凉快。
        """
        t0 = time.time()

        def wait_until(cond, note, stall_below=68.0):
            """等到 cond 成立。

            stall_below：若温度已经不再下降（连续 3 次极差 ≤1℃）且低于此值，
            就不再死等 —— 实测折叠位下 J2 会稳在 64℃ 不降（那姿态对 J2 仍是
            高力矩），死等目标温度等于永远开不了工。64℃ 在固件里仍属 NORMAL(<70)。

            🔴 这个值必须 > 观测到的平台温度(64)、< 固件降速线(70)。
               曾经写成 62.0 —— 于是 64℃ 的平台「不低于 62」，逃生分支永远不触发，
               只能干等满 timeout_s(900s)。2026-12-06 静态复查发现并改回 68。
            """
            hist = []
            while True:
                t = self.temp()
                if t is None:
                    print("  ⚠ 读不到温度，直接继续")
                    return None
                mx = max(t)
                el = time.time() - t0
                hist.append(mx)
                print("  [%4.0fs] 温度 %s  max %d℃%s"
                      % (el, t, mx, "  ✅" if cond(mx) else ""))
                if cond(mx):
                    return t
                if (stall_below is not None and len(hist) >= 4
                        and max(hist[-3:]) - min(hist[-3:]) <= 1 and mx < stall_below):
                    print("  温度进入平台期（%d℃ 不再下降），按现状继续" % mx)
                    return t
                if el >= timeout_s:
                    print("  ⚠ 等 %.0fs 仍未满足「%s」，按现状继续" % (el, note))
                    return t
                time.sleep(12.0)

        # ① 先回散热位。此时可能还在 HOT 档（75~80℃）——那是 40% 速度，仍能动；
        #    真被 ERR,5 挡住时才需要清故障（≥80℃ 会立刻重新锁上，所以要等它掉下来）。
        if park:
            print("→ 先回散热位 %s（折叠，力矩最小）→ 再降到 %.0f℃" % (PARK_POSE, target_c))
            try:
                self.move(PARK_POSE, back=0, label="散热位", guard=False)
            except Exception as e:
                print("  ⚠ 回散热位失败：%s" % e)
                t = self.temp()
                if t and max(t) < 78:
                    try:
                        self.clear_fault()
                        self.move(PARK_POSE, back=0, label="散热位", guard=False)
                    except Exception as e2:
                        print("  ⚠ 清了故障仍回不去：%s" % e2)

        # ② 在散热位等降温
        return wait_until(lambda mx: mx <= target_c, "降到 %.0f℃" % target_c)

    # ------------------------------------------------------------ 走位
    def check_safe(self, q, where=""):
        """出安全盒就抛异常——所有走位都必须先过这一关。"""
        bad = []
        for i, v in enumerate(q):
            lo, hi = SAFE_BOX[i]
            if v < lo or v > hi:
                bad.append("J%d=%d∉[%d,%d]" % (i + 1, v, lo, hi))
        if bad:
            raise RuntimeError("%s超出安全盒：%s" % (where, " ".join(bad)))
        return True

    def clear_fault(self):
        """清固件故障锁存。返回回帧。"""
        r = self.bus.ask("ARM,CLRFAULT", timeout=5.0)
        if self.v:
            print("    清故障 ARM,CLRFAULT -> %s" % (r or "无回帧"))
        return r

    def _pos(self, q, timeout=6.0, where="走位", tolerant=False):
        """发多轴 POS 并检查回帧。

        🔴 ERR,5 = 故障锁停。固件的过温故障是**锁存**的：
           `servo_bus.c:370` 的 SB_TEMP_FAULT 分支只累加 cool_ms，没有任何回退分支，
           温度自己降下来也不会解除，唯一出口是 $ARM,CLRFAULT。
           2026-12-05 实测：撞到 80℃ 锁存之后，即使降到 58℃ 仍然每条都回 ERR,5。
           所以这里遇 ERR,5 自动清一次再重试一次（清之前必须已经降温，
           否则清完立刻又会被 80℃ 重新锁上）。

        🔴 tolerant=True 时容忍 ERR,7（在线但没动）。
           原因不是"迁就硬件"，而是**闭环控制下关节数值本身不重要**：
           实测 J3 指令 514 物理上稳定停在 527（+13 单位 = 3.1°，舵机位置偏置，
           FK 用回读已经算进去了），于是每次重发 514 都会被固件判"没动"。
           像素伺服只关心"板心落在哪个像素"，关节差 13 单位完全不影响，
           所以这里读回落位、偏差在 TOL_ERR7 以内就继续。
        """
        cmd = "ARM,POS,%s,2000" % ",".join(str(v) for v in q)
        r = self.bus.ask(cmd, timeout=timeout)
        if (r or "").startswith("OK"):
            return r
        if (r or "").startswith("ERR,5"):
            print("    ⚠ %s 遇故障锁停（ERR,5），清一次再重试" % where)
            self.clear_fault()
            r = self.bus.ask(cmd, timeout=timeout)
            if (r or "").startswith("OK"):
                return r
        if (r or "").startswith("ERR,7") and tolerant:
            pos = hc.read_positions(self.bus)
            if pos is not None:
                dev = max(abs(a - b) for a, b in zip(q, pos))
                if dev <= TOL_ERR7:
                    print("    ⚠ %s 回 ERR,7（有轴没动），落位 %s 偏差 %d 单位 ≤ %d"
                          " → 闭环不需要精确关节值，继续" % (where, pos, dev, TOL_ERR7))
                    return r
        raise RuntimeError("%s被固件拒绝：%s（3=参数/越限 4=忙 5=故障锁停 6=总线无应答 "
                           "7=在线但没动；过温锁存需 ARM,CLRFAULT）" % (where, r or "无回帧"))

    def move(self, q, back=None, label="", guard=True):
        """单向逼近：先从同一侧退一点，再进到目标。

        为什么必须这样：实测同一目标从 J2 下方逼近 r=236.5、从上方逼近 r=234.5，
        差 1.98mm 全是回差；每次都从同一侧进，这 2mm 就不进账。

        guard=True 时先查温度：≥TEMP_STOP_C 直接抛错 —— 过温状态下舵机会降速，
        行程走不完就被固件判「没动」回 ERR,7，测出来的全是假数据。
        回散热位（降低力矩）时传 guard=False，因为那一步本身就是降温手段。
        """
        if back is None:
            back = APPROACH_BACK
        q = [int(round(v)) for v in q]
        self.check_safe(q, "目标")
        # 🔴 两条"要不要发"的判据，缺一不可：
        #   ① 与**上一次命令值**相同 → 肯定不用再发。
        #      为什么不能只看实测值：这台臂每次落位都比命令低 7~13 单位（J3 尤其稳定 +13），
        #      于是"命令 527 / 实测 539"永远差 12，用实测判"到位"永远判不出来，
        #      每调一次 move() 就重发一次、再沉 12 —— 三次就把板顶出画面。
        #      2026-12-05 现场踩到：连续 3 次「增益探测：基线没解出」。
        #   ② 实测值离目标 ≤1 → 本来就在那儿，也没必要发（避免固件回 ERR,7）。
        if self._last_cmd is not None and list(q) == list(self._last_cmd):
            # 但缓存不能盲信：如果臂被外部挪过（另一个脚本、手动摆位、或者上次
            # 走位其实没落到位），只凭"命令值相同"就跳过会**静默不动**。
            # 所以再看一眼实测：仍在同一条命令附近（≤TOL_ERR7，实测沉降 7~13 单位）
            # 才跳过；差得远说明缓存过期，老老实实重发。
            cur = hc.read_positions(self.bus)
            if cur is None or max(abs(a - b) for a, b in zip(q, cur)) <= TOL_ERR7:
                if self.v and label:
                    print("    %s -> 命令未变 %s（跳过下发，实测 %s）"
                          % (label, q, cur))
                return cur
        cur = hc.read_positions(self.bus)
        if cur is not None and max(abs(a - b) for a, b in zip(q, cur)) <= 1:
            if self.v and label:
                print("    %s -> 已在目标位 %s（跳过下发）" % (label, cur))
            self._last_cmd = list(q)
            return cur
        if guard:
            self.guard_temp(where=(label or "走位"))
        if back > 0:
            bk = list(q)
            bk[1] = bk[1] + back
            bk, notes2 = am.clamp(bk)      # 后退位也要过一遍限位，别把越界目标发出去
            try:
                self.check_safe(bk, "后退位")
            except RuntimeError:
                bk = list(q)               # 后退位出盒就不退，直接进（回差少一点，安全优先）
                notes2 = []
            if notes2 and self.v:
                print("    ⚠ 后退位裁剪: %s" % notes2)
            self._pos(bk, where="后退位", tolerant=True)
            hc.wait_stable(self.bus, timeout=40.0)
        self._pos(q, where="走位", tolerant=True)
        self._last_cmd = list(q)      # 记住"这条命令已经下发过"，别重复发（见函数开头说明）
        pos, el = hc.wait_stable(self.bus, timeout=40.0)
        # 落位检查：读回可能是运动刚开始的瞬时值（尤其从很远的姿态过来）。
        # 连续读几次还不进盒才判失败，避免"读早了"把可恢复的情况直接掐死。
        for _try in range(3):
            if pos is None:
                break
            try:
                self.check_safe(pos, "落位")
                break
            except RuntimeError:
                if _try == 2:
                    raise
                time.sleep(0.9)
                pos = hc.read_positions(self.bus)
        if pos is not None:
            # 落位也可能被重力拖出盒：这一步必须查，否则下一帧还在越界位姿上补差
            self.check_safe(pos, "落位")
            T = np.asarray(self.kin.fk_positions(pos), float)
            if float(T[2, 3]) < TIP_Z_MIN_CM:
                raise RuntimeError("落位爪尖 z=%.2fcm < %.1f，压得太深" % (T[2, 3], TIP_Z_MIN_CM))
        if self.v and label:
            print("    %s -> %s（%.1fs）" % (label, pos, el))
        return pos

    def goto_tip(self, p, tilt, wrist, claw, back=14):
        ang = self.ik.solve(p[0], p[1], p[2], wrist=wrist, claw=claw, tilt=tilt)
        q = self.ik.to_positions(ang)
        return self.move(q, back=back), q

    # ------------------------------------------------------------ 参考
    def record_ref(self, path=REF_PATH):
        cTt, d = self.measure()
        if cTt is None:
            print("🔴 录参考失败：%s" % d.get("reason"))
            return None
        pos = self.joints()
        ref = {
            "cTt": cTt.tolist(),
            "t_ct_mm": (cTt[:3, 3] * 1000.0).tolist(),
            "joints": pos,
            "tilt_deg": self.tilt(pos),
            "tip_cmd_cm": self.tip_cmd(pos),
            "reproj_px": d["reproj_rms_px"],
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "note": "aruco 板中心在相机系的位姿；爪尖正对板心的那次示教",
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(ref, f, ensure_ascii=False, indent=1)
        print("已录参考 %s" % path)
        print("  t_ct = %.2f, %.2f, %.2f mm（相机系）  重投影 %.3fpx"
              % tuple(ref["t_ct_mm"] + [ref["reproj_px"]]))
        return ref

    # ------------------------------------------------------------ 闭环
    def _model_tct(self, p, tilt, wrist, claw, P):
        """用模型算「IK 目标 p 时，靶标在相机系的位置」。纯计算，不动臂。"""
        ang = self.ik.solve(p[0], p[1], p[2], wrist=wrist, claw=claw, tilt=tilt)
        q = self.ik.to_positions(ang)
        T = np.asarray(self.kin.fk_positions(q), float)
        bTg = np.eye(4)
        bTg[:3, :3] = T[:3, :3]
        bTg[:3, 3] = T[:3, 3] / 100.0
        bTc = bTg @ self.X
        return (np.linalg.inv(bTc) @ np.append(P, 1.0))[:3]

    def estimate_jacobian(self, p, tilt, wrist, claw, P, h=0.5):
        """∂t_ct / ∂p（3x3，单位 m/cm）。

        🔴 为什么必须有这一步：直觉上「命令爪尖平移 δ，相机也平移 δ」，
           但这台机构的 IK 会让 J1 跟着目标方位一起转，相机挂在 17.5cm 力臂上，
           于是平移被放大成「平移 + 绕基座轴旋转」。2026-12-05 真机实测：
           命令 12mm 实际让靶标移动了 31mm ⇒ 纯平移增益会让闭环越补越偏。
           这里用模型做中心差分，把耦合项（含姿态转动）一起算进去。
        """
        J = np.zeros((3, 3))
        t0 = self._model_tct(p, tilt, wrist, claw, P)
        for i in range(3):
            dp = np.zeros(3)
            dp[i] = h
            dJ = None
            try:                                   # 中心差分（优先）
                tp = self._model_tct(p + dp, tilt, wrist, claw, P)
                tm = self._model_tct(p - dp, tilt, wrist, claw, P)
                dJ = (tp - tm) / (2.0 * h)
            except Exception:
                try:                               # 一侧越界就退单边
                    tp = self._model_tct(p + dp, tilt, wrist, claw, P)
                    dJ = (tp - t0) / h
                except Exception:
                    try:
                        tm = self._model_tct(p - dp, tilt, wrist, claw, P)
                        dJ = (t0 - tm) / h
                    except Exception:
                        dJ = np.zeros(3)
            J[:, i] = dJ
        return J

    def correct(self, ref, max_iter=6, tol_mm=1.0, gain=1.0, max_step_mm=20.0,
                min_step_mm=1.5, empirical=True, lateral_only=True):
        """把目标拉回参考相机位姿。返回历次误差(mm)。

        🔴 为什么不能只用模型雅可比（2026-12-05 真机两次失败换来的）：
           这台臂的**落位偏差本身就有 ~1cm**（命令 J3=514 实际停 527，沉 13 单位 = 3.1°），
           跟一次补差量（17mm）同量级。于是「命令 p ⇒ 到位 p」的假设不成立，
           模型算出来的补差方向会被落位偏差整个带偏，越补越远。
           对策：把每一步的**实测响应**拿来修正雅可比（Broyden 拟牛顿），
           相当于在线学「我发这个命令，靶标实际移动了多少」，不再依赖模型的绝对增益。
        """
        t_ref = np.asarray(ref["t_ct_mm"], float) / 1000.0
        pos = self.joints()
        p_cmd = self.tip_cmd(pos)                       # cm
        tilt = float(ref.get("tilt_deg", self.tilt(pos)))
        ang0 = self.ik.to_angles(pos)
        wrist, claw = ang0[4], ang0[5]

        cTt0, _d0 = self.measure()
        if cTt0 is None:
            print("  🔴 起步测量失败：%s" % _d0.get("reason"))
            return []
        T0 = np.asarray(self.kin.fk_positions(pos), float)
        bTg0 = np.eye(4)
        bTg0[:3, :3] = T0[:3, :3]
        bTg0[:3, 3] = T0[:3, 3] / 100.0
        P_est = (bTg0 @ self.X @ np.append(cTt0[:3, 3], 1.0))[:3]
        if empirical:
            J = self.empirical_jacobian(p_cmd, tilt, wrist, claw)
        else:
            J = self.estimate_jacobian(p_cmd, tilt, wrist, claw, P_est)

        hist = []
        eps = cTt0[:3, 3] - t_ref                        # 相机系，米
        for it in range(max_iter + 1):
            err_mm = float(np.linalg.norm(eps)) * 1000.0
            lat_mm = float(np.linalg.norm(eps[:2])) * 1000.0
            hist.append(lat_mm if lateral_only else err_mm)
            print("  迭代%d  横向 %.3f mm（总 %.3f，轴向 %.3f）"
                  % (it, lat_mm, err_mm, eps[2] * 1000.0))
            if (lat_mm if lateral_only else err_mm) <= tol_mm:
                print("  ✅ 收敛（%s ≤ %.2fmm）"
                      % ("横向" if lateral_only else "三维", tol_mm))
                return hist
            if it == max_iter:
                break
            # 🔴 只闭环横向（相机 x/y）。
            #    实测雅可比在 右上 姿态是 [0.034, 0.0076, 0.0025]，最弱方向 1cm→2.5mm，
            #    想连轴向一起压就得移动 3cm 以上，正好把爪尖压穿（撞到 z 护栏）。
            #    抓取真正要的是「爪尖对准目标」的横向对准；接近距离由下压那一步单独给。
            if lateral_only:
                # 只允许在水平面内补差（dp_z=0）：
                # 用 2×3 的 pinv 会挑一条"最省力"的路，实测那条路主要是往下压
                # （−17.6mm），爪尖直接被压到 z=−6.8cm。横向对准没有理由动高度。
                Jc, ec = J[:2, :2], eps[:2]
                try:
                    dp2 = -np.linalg.solve(Jc, ec)
                except np.linalg.LinAlgError:
                    dp2 = -np.linalg.pinv(Jc).dot(ec)
                dp = np.array([dp2[0], dp2[1], 0.0])
            else:
                Jc, ec = J, eps
                try:
                    dp = -np.linalg.solve(Jc, ec)
                except np.linalg.LinAlgError:
                    dp = -np.linalg.pinv(Jc).dot(ec)
            dp = np.asarray(dp, float).reshape(3)
            step_mm = float(np.linalg.norm(dp)) * 10.0
            if step_mm < min_step_mm:
                print("  ⏹ 需补 %.2fmm < %.1fmm（低于 1 个位置单位≈1.2mm），停"
                      % (step_mm, min_step_mm))
                return hist
            if step_mm > max_step_mm:
                dp *= max_step_mm / step_mm
                print("    ⚠ 单步 %.1fmm 超限，按 %.0fmm 走" % (step_mm, max_step_mm))

            # 可行性回退：目标姿态出安全盒就把步长减半，而不是硬撞限位
            moved = False
            for k in range(4):
                p_try = [p_cmd[i] + gain * dp[i] for i in range(3)]
                try:
                    self.check_target(p_try, tilt, wrist, claw)
                    moved = True
                    break
                except Exception as e:
                    print("    ↺ 步长减半（%s）" % e)
                    dp = [v * 0.5 for v in dp]
            if not moved:
                print("  🔴 补差方向不可行，停")
                return hist
            p_cmd = [p_cmd[i] + gain * dp[i] for i in range(3)]
            print("    补差 (%.2f, %.2f, %.2f) mm → 目标 (%.2f, %.2f, %.2f)cm"
                  % (dp[0] * 10, dp[1] * 10, dp[2] * 10, p_cmd[0], p_cmd[1], p_cmd[2]))
            try:
                self.goto_tip(p_cmd, tilt, wrist, claw)
            except Exception as e:
                print("  🔴 走位失败：%s" % e)
                return hist

            cTt2, d2 = self.measure()
            if cTt2 is None:
                print("  🔴 补差后测量失败：%s" % d2.get("reason"))
                return hist
            eps_new = cTt2[:3, 3] - t_ref
            # Broyden 更新：用实测响应修正雅可比（这才是真机的有效增益）
            y = eps_new - eps
            dpv = np.asarray(dp, float)
            den = float(dpv.dot(dpv))
            if den > 1e-9:
                J = J + np.outer(y - J.dot(dpv), dpv) / den
            eps = eps_new
        if hist:
            print("  最终残差 %.3f mm（共 %d 次）" % (hist[-1], len(hist)))
        return hist

    def empirical_jacobian(self, p, tilt, wrist, claw, h_cm=0.8):
        """实测雅可比：发 h 的位移，量靶标在相机系实际动了多少。

        为什么要实测而不是用模型（2026-12-05 真机三次失败）：
        这台臂命令 J3=514 实际停 527（沉 13 单位 = 3.1°），落位偏差 ≈1cm，
        跟补差量同量级 ⇒「命令 p ⇒ 到位 p」不成立，模型算的方向会被带偏。
        实测增益把「IK + 伺服沉偏 + 连杆柔顺」全包进去，不需要知道它们各自多少。
        代价是 3 个方向各 2 次走位（去 + 回），约 6 次动作。
        """
        t0, _ = self.measure()
        if t0 is None:
            raise RuntimeError("实测雅可比：基线测量失败")
        base = t0[:3, 3].copy()
        J = np.zeros((3, 3))
        for i in range(3):
            d = np.zeros(3)
            d[i] = h_cm
            self.goto_tip([p[0] + d[0], p[1] + d[1], p[2] + d[2]], tilt, wrist, claw)
            tp, _ = self.measure()
            self.goto_tip(list(p), tilt, wrist, claw)          # 回原位再测下一个方向
            if tp is None:
                raise RuntimeError("实测雅可比：第 %d 轴测量失败" % (i + 1))
            J[:, i] = (tp[:3, 3] - base) / h_cm
        u, s, vt = np.linalg.svd(J)
        print("    实测雅可比奇异值 %s（条件数 %.2f）"
              % ([round(float(v), 4) for v in s], float(s[0] / max(s[-1], 1e-9))))
        return J

    def check_target(self, p, tilt, wrist, claw):
        """不发指令，先算这个目标姿态会不会出安全盒。"""
        ang = self.ik.solve(p[0], p[1], p[2], wrist=wrist, claw=claw, tilt=tilt)
        q = self.ik.to_positions(ang)
        return self.check_safe(q, "试算目标")

    def close(self):
        try:
            self.cam.close()
        except Exception:
            pass


UV_REF_PATH = os.path.join(HERE, "eye_ref_uv.json")


class PixelServo(BoardServo):
    """像素双 SISO：图像 u 驱动 J1（yaw），v 驱动 J2（俯仰）。

    为什么换成这个结构（2026-12-05 三次失败之后）
    --------------------------------------------
    前一套是「相机系误差 ε → 基座系位移 → IK」，要过三层换算：
      ε 的符号、R_bTc 的口径、IK 的雅可比。实测条件数 20.7，
      最弱方向 1cm 位移只换 1.4mm，pinv 又偏偏挑"往下压"那条路 —— 越补越偏。
    这里干脆把中间全砍掉：
      靶标板心落在同一像素 (u,v) ⇒ 相机相对靶标的位姿相同（与 X、FK 无关）；
      哪个关节能让 u 变，就用哪个关节把 u 拉回去；v 同理。
    每个通道单独实测增益（px/单位），单独限幅，互不干扰。
    好处：不需要 IK、不需要求逆、不需要条件数，出错时能一眼看出是哪一路坏了。
    """

    def uv(self):
        """板心像素 = 用 PnP 位姿把「板的已知三维中心」投影到像素。

        🔴 不能用"检出角点的像素均值"（2026-12-05 踩过）：
           板被切掉一角时只检出 39 个，均值就不再是板心，会凭空跳 ~9px，
           伺服会把这个跳变当成真实误差去追。投影法只用位姿，与检出几个角点无关，
           所以板切边、遮挡都能继续用（只要 PnP 解得出）。
        """
        cTt, d = self.measure()
        if cTt is None:
            return None, d
        c = cTt[:3, :3] @ self.cb + cTt[:3, 3]       # 板心在相机系
        if c[2] <= 0.01:
            return None, {"reason": "板心在相机后方"}
        K = hc.CFG["K"]
        return ([float(K[0, 0] * c[0] / c[2] + K[0, 2]),
                 float(K[1, 1] * c[1] / c[2] + K[1, 2])], d)

    def record_uv(self, path=UV_REF_PATH):
        uv, d = self.uv()
        if uv is None:
            print("🔴 录参考失败：%s" % d.get("reason"))
            return None
        ref = {"uv": uv, "joints": self.joints(),
               "dist_mm": d.get("dist_mm"), "reproj_px": d.get("reproj_rms_px"),
               "created": time.strftime("%Y-%m-%d %H:%M:%S")}
        with open(path, "w", encoding="utf-8") as f:
            json.dump(ref, f, ensure_ascii=False, indent=1)
        print("已录像素参考 %s：u=%.1f v=%.1f（距离 %.1fmm，重投影 %.3fpx）"
              % (path, uv[0], uv[1], ref["dist_mm"] or -1, ref["reproj_px"] or -1))
        return ref

    def measure_gain(self, q_base, jidx, comp, probe=6):
        """在**同一个命令基线**上量「动 1 个单位，像素变多少 px」。

        🔴 基线必须固定：uv0 与 uv1 的"落位沉降"要一样，差出来的才是关节的真实影响。
           之前先测 uv0 再命令 q+probe，两帧对应的静止姿态不同（沉降不同），
           测出来的增益被沉降污染，符号都可能反 —— 仿真里出现过 u 该减反而增。
        """
        self.move(list(q_base))                 # 回到同一基线再测
        uv0, d0 = self.uv()
        if uv0 is None:
            print("    ⚠ 增益探测：基线没解出（%s）" % d0.get("reason"))
            return None
        # 先试 +probe，出盒（或撞限位）再试 -probe。
        # 只试一个方向会让"恰好靠近安全盒边界"的姿态被误判成"通道没有增益"，
        # 整个 align 直接放弃 —— 而反方向其实是好的。
        for pr in (int(probe), -int(probe)):
            q = list(q_base)
            q[jidx] += pr
            try:
                self.move(q)
            except Exception as e:
                print("    ⚠ 增益探测 J%d%+d 出盒：%s" % (jidx + 1, pr, e))
                try:
                    self.move(list(q_base))
                except Exception:
                    pass
                continue
            uv1, _d1 = self.uv()
            try:
                self.move(list(q_base))
            except Exception as e:
                print("    ⚠ 增益探测回位失败：%s" % e)
                return None
            if uv1 is None:
                continue
            g = (uv1[comp] - uv0[comp]) / float(pr)
            print("    J%d → %s 增益 %+.2f px/单位（探%+d 单位，Δ%+.1fpx）"
                  % (jidx + 1, "u" if comp == 0 else "v", g, pr, uv1[comp] - uv0[comp]))
            return g
        print("    ⚠ 增益探测 J%d 两个方向都不可行" % (jidx + 1))
        return None

    def align(self, ref, q_base=None, max_iter=8, tol_px=2.0, kp=0.9, max_step=10):
        """把板心拉回参考像素。返回 (历次像素误差, 增益表)。

        q_base 必须传**上一次真正下发过的命令值**（不是实测值）：
        舵机每次落位都往下沉一个固定量，拿实测值当地址再发一次，会再沉一次，
        板直接被顶出画面（2026-12-05 现场踩到）。
        """
        uvt = ref["uv"]
        q_base = list(q_base) if q_base is not None else list(self.joints())
        self.move(q_base)                          # 统一到这条命令上再开始
        gu = self.measure_gain(q_base, 0, 0)       # J1 -> u
        gv = self.measure_gain(q_base, 1, 1)       # J2 -> v
        jv = 1
        if gv is None or abs(gv) < 1.0:
            print("    J2 对 v 不敏感，改用 J3")
            gv = self.measure_gain(q_base, 2, 1)
            jv = 2
        if gu is None or abs(gu) < 1.0 or gv is None or abs(gv) < 1.0:
            print("  🔴 通道增益不足（gu=%s gv=%s），放弃" % (gu, gv))
            return [], {"gu": gu, "gv": gv, "jv": jv}

        self.converged = False
        hist = []
        q_cmd = list(q_base)
        for it in range(max_iter + 1):
            uv, d = self.uv()
            if uv is None:
                print("  🔴 第%d次测量失败：%s" % (it, d.get("reason")))
                break
            du, dv = uv[0] - uvt[0], uv[1] - uvt[1]
            err = math.hypot(du, dv)
            hist.append(err)
            print("  迭代%d  u=%7.1f v=%7.1f  du=%+6.1f dv=%+6.1f  误差 %.2f px"
                  % (it, uv[0], uv[1], du, dv, err))
            if err <= tol_px:
                print("  ✅ 收敛（%.2fpx ≤ %.1fpx，≈%.2fmm@%.0fcm）"
                      % (err, tol_px, err * (d.get("dist_mm") or 250) / 1075.0,
                         (d.get("dist_mm") or 250) / 10.0))
                self.converged = True
                return hist, {"gu": gu, "gv": gv, "jv": jv}
            if it == max_iter:
                break
            d1 = -kp * du / gu
            d2 = -kp * dv / gv
            d1 = max(-max_step, min(max_step, d1))
            d2 = max(-max_step, min(max_step, d2))
            n1, n2 = int(round(d1)), int(round(d2))
            if n1 == 0 and n2 == 0:
                # 两路补差都小于半个位置单位 ⇒ 已经到命令量化地板。
                # 这不是"没收敛"，是这套机构的物理分辨率到头了：
                #   1 个位置单位 = 0.24°，实测增益 5.2~5.5 px/单位（281mm 处）
                #   ⇒ 最小可分辨位移 ≈ 5.5px ≈ 1.18mm
                # 判断标准：残差 ≤ 1.5 个单位对应的像素，就算到了地板。
                unit_px = max(abs(gu), abs(gv))
                if err <= max(tol_px, 1.5 * unit_px):
                    print("  ✅ 已达命令量化下限：残差 %.2fpx ≤ 1.5×单步 %.1fpx（≈%.2fmm）"
                          % (err, unit_px, err * (d.get("dist_mm") or 250) / 1075.0))
                    self.converged = True
                    return hist, {"gu": gu, "gv": gv, "jv": jv}
                print("  ⏹ 两路都算出 0 个单位（已在量化地板），停")
                return hist, {"gu": gu, "gv": gv, "jv": jv}
            q_cmd = list(q_cmd)
            q_cmd[0] += n1
            q_cmd[jv] += n2
            print("    J1%+d  J%d%+d  → 命令 %s" % (n1, jv + 1, n2, q_cmd[:4]))
            try:
                self.move(q_cmd)
            except Exception as e:
                print("  🔴 走位被安全盒拦下：%s" % e)
                return hist, {"gu": gu, "gv": gv, "jv": jv}
        return hist, {"gu": gu, "gv": gv, "jv": jv}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--ref", default=REF_PATH)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--iter", type=int, default=4)
    ap.add_argument("--tol", type=float, default=0.4)
    ap.add_argument("--gain", type=float, default=0.9)
    ap.add_argument("--perturb", type=float, nargs=3, metavar=("DX", "DY", "DZ"),
                    help="先故意把爪尖偏开这么多 mm（基座系），再让闭环拉回")
    args = ap.parse_args()

    s = BoardServo(frames=args.frames)
    try:
        if args.record:
            s.record_ref(args.ref)
            return 0
        with open(args.ref, encoding="utf-8") as f:
            ref = json.load(f)
        print("参考 t_ct = %s mm（%s）"
              % ([round(v, 2) for v in ref["t_ct_mm"]], ref.get("created", "?")))

        if args.perturb:
            p = s.tip_cmd()
            p2 = [p[0] + args.perturb[0] / 10.0, p[1] + args.perturb[1] / 10.0,
                  p[2] + args.perturb[2] / 10.0]
            ang0 = s.ik.to_angles(s.joints())
            print("故意偏开 (%.0f, %.0f, %.0f) mm →" % tuple(args.perturb))
            s.goto_tip(p2, float(ref["tilt_deg"]), ang0[4], ang0[5])

        hist = s.correct(ref, max_iter=args.iter, tol_mm=args.tol, gain=args.gain)
        if len(hist) >= 2:
            print("\n收敛过程：%s" % " → ".join("%.2f" % v for v in hist))
            print("首次 %.2f mm → 末次 %.2f mm，压掉 %.1f%%"
                  % (hist[0], hist[-1], 100.0 * (1 - hist[-1] / max(hist[0], 1e-9))))
        return 0 if hist and hist[-1] <= args.tol else 1
    finally:
        s.close()


if __name__ == "__main__":
    sys.exit(main())
