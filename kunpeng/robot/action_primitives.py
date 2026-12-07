#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
action_primitives.py —— 具身智能的「动作原语层」：把一次抓取拆成可校验的原子步骤

大白话：以前网页上点一下，只发一条 JOINT 就完事，臂动到哪算哪。
       但「抓一个东西」其实是好几步：先张开爪、移到物体正上方、降下去、
       合爪、再抬起来。每一步都必须**确认真的到了**再走下一步，
       否则臂跑到一半就开始合爪，抓到的是空气。
       这个文件就是把这套步骤写死、写全、每步都回读关节角核对。

规范定义：动作原语（action primitives）是机器人技能的最小可复用单元，
         在分层式具身架构里位于「决策层（大模型/规划器）」与
         「执行层（伺服控制）」之间，通常实现为带前置条件与后置校验的
         参数化技能（parameterized skills）—— 对应本文的 pick()/place()/home()。

🔴 诚实边界（README 里也写一份，别越线）：
  1) 本文件**不产生任何决策**。抓哪里、抓哪个，全部由调用方给定。
     有它 ≠ 有具身智能，它只是「行动」那一环的地基。
  2) 抓取是**俯视平面抓取**：夹爪始终竖直向下（tilt=0），只适用于躺在
     桌面上的单个物体。堆叠、侧躺、需要侧向接近的场景一概不支持。
  3) 到位判据靠 $ARM,READ 回读位置（总线舵机有位置闭环）。夹到东西后 J6 可能
     到不了目标值（堵转），所以 J6 不参与到位判据。
  4) 没有力控、没有碰撞检测。下降高度靠调用方给对 z，给低了会撞桌子。

为什么单独一个文件，而不是塞进 web_control.py：
  和 intent_parser.py 同一个道理 —— 5000 网页服务是已实机验证过的主链路，
  改它就要 scp + 重启 Flask，重启会清掉 _IK_MAP 标定值、打断现场。
  这里只通过 HTTP 调它已有的 /api/cmd 与 /api/state，主链路一行不碰，
  删掉这个文件就是完整回滚。

用法（全部零第三方依赖，只要标准库 + 同目录 arm_ik.py）：
  python3 action_primitives.py --self-test            # 纯逻辑自检，不联网不动臂
  python3 action_primitives.py --dry-run pick 20 25   # 只算位置并打印，不发命令
  python3 action_primitives.py state                  # 读当前 6 路位置
  python3 action_primitives.py home                   # 回初始位
  python3 action_primitives.py pick 20 25 --z 2 --yes  # 真的抓（z 显式给：深度相机或 --z）
  python3 action_primitives.py place 10 30 --yes      # 真的放
"""

import argparse
import dataclasses
import json
import os
import sys
import time
import urllib.error
import urllib.request


# ---------------------------------------------------------------------------
# 常量：全部集中在这里，别散到函数里
# ---------------------------------------------------------------------------
BASE_URL = "http://127.0.0.1:5000"

JOINT_NAMES = ("J1", "J2", "J3", "J4", "J5", "J6")

# 🔴 总线舵机机械限位（位置 0~1000）。
#    2026-12-07 手掰采样（固件 $ARM,RELAX 卸力后掰到底，2340 点）实测机械行程：
#      J1 199~777 / J2 70~909 / J3 272~923 / J4 226~643（J4 后仰段没掰到）
#    本层语义是「机械边界本身」，所以不内缩；真正下发前的余量由
#    eye_servo.SAFE_BOX 负责（那边统一内缩 30，并处理"零位不在区间正中"的特例）。
#    J4 保持结构约束 100~990：零位 677 高于手掰上限 643，按 643 收会让回零失败。
#    J5 本轮未测（手掰只到 433~519）；J6 实测全张 300 / 全闭 681。
SAFE_LIMITS = (
    (199, 777),   # J1 基座回转（2026-12-07 手掰实测）
    (70, 909),    # J2 大臂（2026-12-07 手掰实测）
    (272, 923),   # J3 小臂（2026-12-07 手掰实测；旧上限 940 是堵转后退让值）
    (100, 990),   # J4 腕俯仰（结构下限 100，<90 会堵转；零位 677）
    (10, 990),    # J5 腕回转（待标定）
    (300, 681),   # J6 夹爪（2026-12-01 换齿位后实测：全张=300，全闭=681）
)

# 初始位 = 六轴零位（pos_zero）。2026-12-01 第二次换齿位后重标，来源 $ARM,READ 回包
#   OK,POS,475,514,289,677,465,681（整臂摆到完全直立后读回）。
#   J1 475（2026-11-30 二次修正）、J2 514（竖直）、J3 289、J4 677、J5 465、J6 681。
#   ⚠️ 舵机内部角度偏差方案（CMD 17 / $ARM,SOFF）已于 2026-12-01 证伪并废弃：
#      写 J3 +125 / J4 -125 后两次断电重启都被清零，该命令只写 RAM、不落 EEPROM。
#      现所有轴偏差保持 0（J5 历史 -10 除外），零位一律靠物理换齿位得到。
#      必须与 servo_bus.h 的 SB_HOME_POS_LIST、web_control.py 的 POS_RANGES、arm_params.json 同步。
HOME_POSITIONS = (475, 514, 289, 677, 465, 681)

# J6 夹爪工作点（总线舵机，位置 0~1000）：
#   JAW_OPEN=300 全张；JAW_CLOSED_MAX=681 全闭（软限位实测值）。
#   ⚠️ 旧 PWM 臂的「固定抓取闭合点 1550（≈3.8cm 瓶）」已作废：总线柔性夹爪按物体宽度
#   动态决定闭合点（$ARM,J,6,<目标> 走位置堵转自适应），不再预设固定 JAW_CLOSE。
JAW_OPEN = 300
JAW_CLOSE = 681          # 仅作「默认全闭」占位；真实抓取闭合点由调用方按物体宽度给
JAW_CLOSED_MAX = 681     # 完全闭合（软限位上限）

# 到位判据：6 路位置与目标的差都 ≤ 这个值就算到了（8 位置单位 ≈ 2°）。
ARRIVE_TOL_POS = 8

# 开合爪到位后再停一下，让舵机扭矩建立/释放。
# 有 wait_jaw 兜着，这里只需很短 —— 0.6 s 是 wait_jaw 之前留下的旧值，
# 当时靠它硬等，现在等到位已经是精确的，0.2 s 够扭矩稳住。
SETTLE_AFTER_JAW_S = 0.2


# ---------------------------------------------------------------------------
# 数据结构：把「一步动作」写成一个带名字的袋子
# ---------------------------------------------------------------------------
@dataclasses.dataclass
class Step:
    """一个原子步骤：名字 + 目标 6 路位置 + 人话说明。

    为什么用 dataclass 而不是裸 tuple：plan_pick() 返回一串步骤，
    dry-run 时要逐条打印给人看，字段有名字才读得懂；
    写错字段名也会立刻 AttributeError，不会静默出错。
    """
    name: str
    positions: tuple
    note: str = ""

    def as_dict(self):
        return {"name": self.name, "positions": list(self.positions), "note": self.note}


@dataclasses.dataclass
class Plan:
    """整段动作计划：步骤列表 + 所有需要人注意的警告。

    🔴 warnings 不静默：目标被软限位裁过、某步根本没解出来，
    都必须让调用方看到，而不是「发下去了就假装成功」。
    """
    steps: list = dataclasses.field(default_factory=list)
    warnings: list = dataclasses.field(default_factory=list)


# ---------------------------------------------------------------------------
# HTTP 层：只和 Flask 已有的两个接口说话
# ---------------------------------------------------------------------------
def _post_json(path, obj, timeout=5.0):
    """POST 一个 JSON 到 Flask，返回解析后的 dict（失败抛 RuntimeError）。

    为什么用标准库 urllib 而不是 requests：板上环境是「不擅自装包」的，
    urllib 一定在；这一层只有 10 行，不值得为它引入依赖。
    """
    body = json.dumps(obj).encode("utf-8")
    req = urllib.request.Request(
        BASE_URL + path, data=body,
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except urllib.error.URLError as e:
        raise RuntimeError("连不上 %s（Flask 没起？）：%s" % (path, e))


def read_state(timeout=5.0, retry=0, retry_gap=0.12):
    """读当前 6 路实际位置，返回 tuple[int x6]。

    🔴 这是全文件唯一的「真实状态来源」。任何一步动作之后都必须靠它确认，
    不能假设「发下去了就是到位了」—— 那正是开环控制的经典谎报。

    retry：遇到「机械臂正在执行上一条命令」（/api/state 回 ok=False, busy=True）
    时重试几次再放弃。合爪循环要连读二十多次，浏览器那边还有每秒一次的轮询会
    短暂占住 cmd_lock；没有重试的话，任何一次撞车都会把整段合爪判成通信失败。
    默认 0 = 保持原来的「一次不成就抛」，其它调用点行为不变。
    """
    last = None
    for k in range(int(retry) + 1):
        got = _post_json("/api/state", {}, timeout=timeout)
        if got.get("ok"):
            positions = got.get("positions")
            if not (isinstance(positions, list) and len(positions) == 6):
                raise RuntimeError("状态格式异常：%r" % (positions,))
            return tuple(int(p) for p in positions)
        last = RuntimeError("读状态失败：%s" % got.get("error", got))
        if k < int(retry) and got.get("busy"):
            time.sleep(retry_gap)
            continue
        break
    raise last


def _is_err_no_move(resp):
    """判断固件回执是不是 ERR,7（在线但位置没动）。"""
    parts = [x.strip() for x in (resp or "").split(",")]
    return len(parts) >= 2 and parts[0] == "ERR" and parts[1] == "7"


def send_joint(target, timeout=5.0, allow_no_move=False):
    """发一条 $ARM,POS（6 路位置）并检查固件回执是否为 OK。

    🔴 为什么必须看 resp：/api/cmd 的 ok:true 只代表「串口写进去了」，
    固件真正执行结果在 resp 里。固件成功回的是 `OK,ARM,POS,<ms>`（不是裸 `OK`），
    所以只能判前缀；失败是 `ERR,<code>[,<请求原文>]`（v2 起带命令回显，一眼能对上是谁那条）：
      4=忙/超时  5=故障/过温锁停  6=总线无应答  7=在线但位置没动
    只判 ok 不看 resp，就会把「帧格式写错」当成「执行成功」。

    allow_no_move=True 时，`ERR,7` 不再抛异常，改为**返回 False**。
    🔴 这个开关是给合爪循环用的：夹爪顶着物体时舵机本来就推不动，固件必然回 ERR,7
       （判据见固件 arm_verify_joint：起点离目标 >10 单位、回读没到目标、实际位移 <3
       单位 ⇒ ERR,7）。若这里把它当故障抛出去，合爪会在「该判堵转的那一步」直接失败，
       永远夹不到 —— 堵转本来就是我们要找的信号，不是故障。

    返回 True=固件回 OK；False=allow_no_move 且回 ERR,7；异常=其它失败。
    """
    payload = "ARM,POS," + ",".join(str(int(p)) for p in target)
    got = _post_json("/api/cmd", {"payload": payload}, timeout=timeout)
    if not got.get("ok"):
        raise RuntimeError("下发失败：%s" % got.get("error", got))
    resp = (got.get("resp") or "").strip()
    if resp.startswith("OK"):
        return True
    if allow_no_move and _is_err_no_move(resp):
        return False
    raise RuntimeError("固件拒绝执行（resp=%r），6 路目标 = %s"
                       % (resp, list(target)))


# ---------------------------------------------------------------------------
# 纯函数层：只算不发，可以离线单测、可以 dry-run
# ---------------------------------------------------------------------------
def clip_positions(raw, limits=SAFE_LIMITS):
    """把 6 路总线位置裁到软限位内，返回 (裁剪后的 tuple, 被裁的关节名列表)。

    🔴 为什么不交给固件自动裁：固件侧裁剪是**静默**的，
    裁完照样回 OK。人会以为「到目标位置了」，实际差了十几度。
    这里显式裁并回报，调用方才能决定是报错还是接受。
    """
    out, clamped = [], []
    for i, p in enumerate(raw):
        lo, hi = limits[i]
        q = int(round(float(p)))
        q = max(lo, min(hi, q))
        if q != int(round(float(p))):
            clamped.append(JOINT_NAMES[i])
        out.append(q)
    return tuple(out), clamped


def jaw_for_width(width_cm, grip_ref_positions=681, ref_cm=0.0,
                  pos_per_cm=None, margin_pos=10):
    """按物体宽度估 J6 夹持位置（两个实测点线性插值）。

    🔴 总线舵机下此标定失效、待实机重录：旧 PWM 臂标定是
      J6=950↔开口 6.8cm、J6=1500↔约 3.8cm、斜率 185 µs/cm，
      与总线位置 300（全张）~681（全闭）无对应关系。
    方向一致：J6 位置越大＝越闭合。
    重录后调用：jaw_for_width(width, grip_ref_positions=<闭合点位置>,
                              ref_cm=<闭合点开口 cm>, pos_per_cm=<位置/cm>)
    """
    if pos_per_cm is None:
        raise NotImplementedError("总线舵机 J6 开口标定未完成，需实机量两点后重录")
    return int(round(grip_ref_positions + margin_pos
                     + (float(ref_cm) - float(width_cm)) * pos_per_cm))


def best_tilt(x, y, z, ik=None, prefer=90.0, floor=0.0, step=2.0,
              j3_margin=60):
    """给一个目标点，找「最接近水平、且 6 路都不越软限位」的 tilt。

    为什么需要它：抓竖直圆柱时爪指越接近水平越稳，但 J4 有软限位。
    扫描上界取 90°（爪指恰好水平，纯物理含义）；**旧 PWM 臂的 96°/41° 端点已作废**，
    那两个数来自旧舵机脉宽实测（tilt=41→J4=1230µs、96→2257µs），既不是新臂的机械极限，
    也不该拿来当搜索边界 —— 41° 曾经把「近处目标的竖直抓取」直接排除在搜索之外
    （r 小的时候 tilt=0 的 r_w=r 明明够得着）。可行与否一律由 SAFE_LIMITS 判定。
    所以「最平可用姿态」是随目标点变的，必须每个点重扫，不能写死。

    参数 j3_margin：J3 要留多少 位置单位 余量（默认 60）。🔴 为什么要留：
      旧 PWM 臂曾因不留余量导致 J3 顶死软限位（旧值 2500/2320µs，已作废）。
      顶在软限位上虽然「不算越界」，但固件走到限位就走不动了，实际末端会偏，
      而且长时间顶住会堵转发热。留 60位置单位 换一个略斜一点的姿态，比顶死划算。

    返回 (tilt, positions)；实在没有可行解则返回 None。
    🔴 扫描从大到小：先试最平的，不行才往斜了退，保证「尽可能水平」。
    """
    ik = ik or _get_ik()
    tx, ty, tz = float(x), float(y), float(z)
    j3_hi = SAFE_LIMITS[2][1] - int(j3_margin)
    t = float(prefer)
    while t >= float(floor) - 1e-9:
        try:
            ang = ik.solve(tx, ty, z=tz, tilt=t)
            positions, clamped = clip_positions(ik.to_positions(ang))
        except Exception:
            t -= step          # 这个倾角解不出来（不可达 / 数值问题），退一档再试
            continue
        # 6 路都在软限位内、且 J3 还留了余量 —— 就是它
        if not clamped and positions[2] <= j3_hi:
            return float(t), tuple(int(round(v)) for v in positions)
        t -= step
    return None


def plan_move(x, y, z, jaw=None, ik=None, tilt=0.0):
    """工作台坐标 (x,y,z) → 一个「移过去」的 Step（纯函数，不发命令）。

    参数 jaw：不为 None 时用它覆盖 J6（夹爪），因为 IK 解出来的 J6 是
    「claw 角」对应的位置，而抓取序列要独立控制爪子开合。

    参数 tilt：夹爪前倾角(度)。🔴 必须与「拍照那一刻」的真实姿态一致：
      solve() 里 r_w = r − L3·sin(tilt)，用错 tilt 会让可达判定与落点都偏。
      tilt=0（默认）只适用于真的垂直抓取；眼在手链路应由调用方用
      `ik.tilt_from_positions(positions)` 从当前位置反算后传入。
      历史坑：默认 0 曾让 24cm 的目标报「超出可达范围 d=28.0」。
    """
    ik = ik or _get_ik()
    tx, ty, tz = float(x), float(y), float(z)
    angles = ik.solve(tx, ty, z=tz, tilt=tilt)
    raw = ik.to_positions(angles)
    positions, clamped = clip_positions(raw)
    if jaw is not None:
        position_list = list(positions)
        position_list[5] = int(jaw)
        positions, clamped2 = clip_positions(position_list)
        clamped = clamped + clamped2
    note = "工作台 (%.1f, %.1f, %.1f) cm" % (x, y, z)
    if clamped:
        note += "；⚠ 被软限位裁：%s" % "/".join(clamped)
    return Step(name="move", positions=positions, note=note), clamped


def plan_pick(x, y, z=None, hover=4.0, jaw_open=JAW_OPEN, jaw_close=JAW_CLOSE,
              ik=None, tilt=0.0, auto_tilt=False):
    """规划一次抓取：移到上方 → 下降 → 合爪 → 抬起（纯函数）。

    hover = 在目标上方多少 cm 处开始下降。4 cm 是经验值：
    太矮会撞到相邻物体，太高则下降段长、耗时且更容易在途中蹭到东西。

    🔴 为什么是 4 步而不是 5 步：最初写的是「张开爪子 → 移到上方 → …」，
    dry-run 打出来发现前两步的 6 路位置**一模一样** —— 因为第一步的目标
    也是「上方 + 张爪」，第二步就没活干了。合并成一步：移动时就把 J6
    定在张开值，落到上方时爪已经是开的，下降段不会顶到物体。

    参数 auto_tilt：True 时不用调用方给的 tilt，而是对**抓取点**扫出
      「最接近水平且不越软限位」的那个（见 best_tilt）。这是「物体放到
      别的点也能抓」的关键 —— 写死 41° 爪指斜着夹不稳，写死 96° 又 J4 超限。
    """
    ik = ik or _get_ik()
    if z is None:
        raise ValueError("需要显式 z（抓取高度 cm）；已取消 grab_height 默认值")
    if auto_tilt:
        got = best_tilt(x, y, z, ik=ik)
        if got is None:
            # 🔴 别写死角度区间：best_tilt 现在从 prefer(默认 90°) 扫到 floor(默认 0°)，
            #    旧 PWM 臂的「41~96°」是作废口径，写在这里会误导排障。用不含数字的表述。
            raise ValueError("目标 (%.2f, %.2f, %.2f) 自动扫描 tilt 后仍找不到"
                             "不越软限位的姿态（默认扫描 90°→0°）" % (x, y, z))
        tilt = got[0]
    z_top = z + hover

    plan = Plan()
    seq = (
        ("移到上方", z_top, jaw_open, "移动时即张爪，高于目标 %.1f cm" % hover),
        ("下降到抓取高度", z, jaw_open, "这里是唯一可能撞到物体的时刻"),
        ("合爪", z, jaw_close, "停 %.1f s 等扭矩建立" % SETTLE_AFTER_JAW_S),
        ("抬起", z_top, jaw_close, "带着物体回到安全高度"),
    )
    for name, zz, jaw, note in seq:
        step, clamped = plan_move(x, y, zz, jaw=jaw, ik=ik, tilt=tilt)
        step.name = name
        step.note = note + "｜" + step.note
        plan.steps.append(step)
        if clamped:
            plan.warnings.append("%s：目标越界，已裁 %s" % (name, "/".join(clamped)))

    # 🔴 关键校验：如果任何一步被裁过，抓取位置就和预期不符，
    #    整个 pick 的可信度都要打问号 —— 必须让调用方知道。
    if plan.warnings:
        plan.warnings.append("有步骤被软限位裁剪，本次抓取的落点可能不准")
    return plan


def plan_place(x, y, z=None, hover=4.0, jaw_open=JAW_OPEN,
               jaw_close=JAW_CLOSE, ik=None, tilt=0.0,
               auto_tilt=False):
    """规划一次放置：移到上方 → 下降 → 张爪 → 抬起（纯函数）。

    tilt / auto_tilt 语义同 plan_pick：前倾角要么显式给、
    要么对目标点扫出「最平可用」的那个。
    """
    ik = ik or _get_ik()
    if z is None:
        raise ValueError("需要显式 z（抓取高度 cm）；已取消 grab_height 默认值")
    if auto_tilt:
        got = best_tilt(x, y, z, ik=ik)
        if got is not None:
            tilt = got[0]
    z_top = z + hover

    plan = Plan()
    seq = (
        ("移到上方", z_top, jaw_close, "保持夹紧，别在半路掉东西"),
        ("下降到放置高度", z, jaw_close, "降到目标平面"),
        ("张爪", z, jaw_open, "停 %.1f s 等物体脱离" % SETTLE_AFTER_JAW_S),
        ("抬起", z_top, jaw_open, "空爪回到安全高度"),
    )
    for name, zz, jaw, note in seq:
        step, clamped = plan_move(x, y, zz, jaw=jaw, ik=ik, tilt=tilt)
        step.name = name
        step.note = note + "｜" + step.note
        plan.steps.append(step)
        if clamped:
            plan.warnings.append("%s：目标越界，已裁 %s" % (name, "/".join(clamped)))
    return plan


def plan_home():
    """回初始位（纯函数，不读硬件）。"""
    return Plan(steps=[Step(name="回初始位", positions=tuple(HOME_POSITIONS),
                            note="6 路拉回 Arm_Init() 的 INIT 值")])


# ---------------------------------------------------------------------------
# 执行层：这里才开始真的动臂
# ---------------------------------------------------------------------------
def move_to(target, timeout=25.0):
    """下发 6 路位置并**闭环纠偏**，返回 (实际位置 tuple, 是否收敛)。

    为什么不能再用 send_joint + wait_arrive：wait_arrive 只会"等"，等到的是
    带偏置的结果 —— 总线舵机的实际落位与指令之间有一个随姿态变化的偏置
    （实测 J2 每次少 5~9、J3 有时多 11；1 个位置单位 ≈0.24°，在 25cm 半径上
    就是 1mm，几个关节叠加就是 1~2cm）。这正是"定位没差、抓取却差 2cm"的根因。

    纠偏逻辑只有一份，在 web_control._move_verified 里，本函数通过 /api/move
    走那条路（HTTP 层只跟 Flask 说话，与 send_joint 同一套约定）。
    """
    got = _post_json("/api/move", {"positions": [int(p) for p in target]},
                     timeout=timeout)
    actual = got.get("got") or got.get("state_positions") or []
    if not (isinstance(actual, list) and len(actual) == 6):
        raise RuntimeError("闭环下发返回的实际位置异常：%r" % (got,))
    return tuple(int(p) for p in actual), bool(got.get("ok"))


def wait_arrive(target, timeout=None, tol=ARRIVE_TOL_POS, check_j6=False,
                poll=0.1):
    """轮询 /api/state 直到 6 路位置都接近 target，返回实际读数。

    🔴 check_j6=False 是有意为之：夹爪夹住物体后舵机堵转，
    位置可能永远到不了全闭 681。若把 J6 计入判据，
    每次成功抓取都会被判成「超时失败」。

    返回 (实际位置 tuple, 是否在超时前到位)。
    🔴 超时**不抛异常**，返回 False 让调用方自己决定（比如继续往下走、
    还是中止整段动作）。抓取途中抛异常会把臂留在半路，比继续更危险。
    """
    if timeout is None:
        # 总线舵机运动时间由 $ARM 命令的 ms 参数决定（默认 800ms），
        # 这里只给一个宽松的兜底超时，实际到位与否由回读位置判定。
        timeout = 10.0

    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        last = read_state()
        idx = range(5) if not check_j6 else range(6)
        if all(abs(last[i] - int(target[i])) <= tol for i in idx):
            return last, True
        time.sleep(poll)
    return last, False


def wait_jaw(target, timeout=None, tol=60, poll=0.08):
    """等夹爪走到目标位置，返回 (实际位置, 是否接近目标)。

    🔴 这个函数**不判失败**，因为到不了是正常的：夹住物体后舵机堵转，
    J6 会停在半路（比如目标全闭 681 实际停在半路）。所以它的职责只是
    「确保爪子真的动过、且给了它足够时间」，而不是精确校验到位。

    容差 60 位置单位 比关节的 8 位置单位 宽得多，同理 —— 夹爪本来就不该被当成
    精密定位轴来要求。

    🔴 为什么必须有它：J6 从全张 300 合到全闭 681 有一段行程，
    运动时间由 $ARM 命令的 ms 参数决定。如果只靠 wait_arrive（跳过 J6）
    加一个固定 sleep，sleep 短了就会「爪还没夹紧就抬走」，物体直接滑掉。
    """
    src = read_state()
    if timeout is None:
        # J6 运动时间由 $ARM 命令的 ms 参数决定，这里给兜底超时。
        timeout = 5.0
    deadline = time.time() + timeout
    last = src[5]
    while time.time() < deadline:
        last = read_state()[5]
        if abs(last - int(target)) <= tol:
            return last, True
        time.sleep(poll)
    return last, False


# ---------------------------------------------------------------------------
# 位置堵转引导的分步合爪（夹到「快堵转」就停）—— 是「接触检测」，不是「力控」
# ---------------------------------------------------------------------------
# 🔴 判据演进史（别退回老方案）：
#    ① 最早用 ACS712 电流（$CUR，mA）——随总线舵机固件一起删了。
#    ② 迁到 $ARM,VIN 电压（mV）——2026-12-02 实测证伪：VIN 回的是母线电压，
#       J6 全行程只晃 60mV/11.1V = 0.5%，空载全闭时反而更低，判不出接触。
#    ③ 现在用**位置堵转**：分步合爪 + 回读，滞后持续变大且实测不再前进 ⇒ 顶住了。
#       不预估物体尺寸、不依赖负载传感器，普通总线舵机就能跑。
GRIP_STEP_POS        = 10     # 每步合爪的位置单位（0.24°/单位，10 单位≈2.4°）
GRIP_STALL_LAG       = 8      # 「指令 - 实测」滞后超过它 + 实测不再前进 ⇒ 判堵转
GRIP_STALL_STILL     = 3      # 实测相邻两步变化小于它 ⇒ 认为爪子已经走不动了
GRIP_BACKOFF         = 10     # 判到堵转后把指令收到「实测值+这么多」：保持一个固定的位置误差
                              # （≈1.3mm），靠它持续给出夹持力，而不是继续往物体里加码
GRIP_DWELL_S         = 0.55   # 每步下发后等多久再回读（必须大于舵机斜坡时间）
GRIP_EMPTY_POS       = 665    # 堵转点 ≥ 它的按「夹空」处理：爪子是自己合到底了
GRIP_MAX_JAW         = 675    # 🔴 实测空载上限：指令 700 实测只到 675（差 -25）

# 🔴 2026-12-02 作废「电压判据」：$ARM,VIN 回的是**母线电压**，不是电流。
#   实测 J6 从 309 走到 657，六路里 J6 那一路只在 11043~11167 mV 之间晃（60mV，0.5%），
#   而且全闭（无负载最轻）时反而更低。0.5% 的摆幅全在噪声里，拿它判「接触/夹住」
#   必然误判。要真做力控得往固件加电流采样（INA219/ACS712 那一类），不是软件能补的。
#   旧的 read_j6_vin_mv()/_median() 已随之删除，别再往回加。
#
# 现在用的是**位置式堵转判据**——不依赖任何负载传感器，也不预估物体尺寸：
#   一步下发 10 单位，回读实际位置；当「指令-实测」的滞后达到 8 单位、并且实测
#   相邻两步几乎不再前进（或固件连续两次回 ERR,7 推不动），就说明爪子顶到物体了
#   ⇒ 再把指令收到「实测 + 10」，留 10 单位位置误差当作夹持预压停住。
#   这正是「一直夹到快堵转之前就停」的物理含义：夹持力来自最后那点预压，
#   而不是来自把物体夹扁（夹爪是柔性的，靠这点预压贴合变形）。


def grip_until_stall(pose5, start=None, max_jaw=GRIP_MAX_JAW,
                     step=GRIP_STEP_POS, lag_tol=GRIP_STALL_LAG,
                     still_tol=GRIP_STALL_STILL, backoff=GRIP_BACKOFF,
                     dwell=GRIP_DWELL_S, verbose=True,
                     read_fn=None, send_fn=None):
    """分步合爪，靠**位置堵转**判断「夹到了」，不预估物体尺寸、不依赖负载传感器。

    返回 (jaw, lag, start)：
        jaw   = 停住的 J6 **指令值**（= 堵转实测 + backoff）
        lag   = 停下时「指令-实测」的滞后，越大说明压得越死
        start = 起始位置（调用方算开口用）
    判为夹空返回 None —— 调用方**绝不能抬臂**。

    判据（两条同时满足才停）：
      ① 滞后 = 指令 - 实测 ≥ lag_tol
      ② 实测相邻两步前进量 < still_tol（已经走不动了），或固件连续两次回 ERR,7

    🔴 为什么必须容忍 ERR,7（别改回去）：固件的 arm_verify_joint 规定「起点离目标
       >10 单位、回读没到目标、实际位移 <3 单位 ⇒ ERR,7」。夹爪顶住物体时正好满足，
       于是每推进一步固件都回 ERR,7。若 send_joint 把它当异常抛出，合爪会在该判堵转
       的那一步直接中断，永远夹不到 —— 堵转本来就是判据要的信号。

    🔴 为什么不再用电压：$ARM,VIN 回的是母线电压，实测全行程摆幅只有 0.5%
       （11043~11167mV），而且空载全闭时更低，无法区分「夹住」和「夹空」。

    pose5 = 前 5 路位置（J1~J5），只用来校验入参；真正下发的保持点是**实测值**
            （见下面 hold 的说明），本函数只改 J6。
    """
    pose5 = tuple(int(p) for p in pose5)
    if len(pose5) != 5:
        raise ValueError("pose5 必须是 5 个位置（J1~J5），收到 %d 个" % len(pose5))

    # 🔴 通信层可注入（2026-12-06 修）：本模块默认走 HTTP→Flask，但视觉闭环脚本
    #    （grasp_approach.py）为了独占相机/串口，运行前必须把 Flask 停掉 ——
    #    那种场景下 HTTP 版必然报「连不上 /api/state」，合爪永远走不到。
    #    调用方可以传 read_fn()/send_fn(target)，直接用串口；判据、步长、回退
    #    全部复用这一份实现，不另抄一套。
    read = read_fn if read_fn is not None else (lambda: read_state(retry=4))
    send = send_fn if send_fn is not None else (
        lambda tgt: send_joint(tgt, allow_no_move=True))

    real6 = read()
    real = int(real6[5])
    # 🔴 前 5 路用**实测值**当保持点，不用调用方给的 pose5（那是闭环目标）。
    #    _move_verified 收敛判据是 ±3 单位，指令和实际本来就差几单位；若照 pose5 下发，
    #    合爪过程中臂还会再挪这 3 单位（25cm 半径上约 3mm），足以把刚对好的方块推歪。
    #    取实测值 = 这条命令下发后前 5 路位移为 0，臂一动不动。
    hold = [int(v) for v in real6[:5]]
    start = int(start) if start is not None else real
    if start > real:
        # 只许往里收，不许先张开再收：先张会把已经到位的物体放跑
        start = real
    if start != real:
        # 张开途中被挡住也会回 ERR,7，这里同上，属正常，不当中断
        send(hold + [start])
        time.sleep(dwell)

    prev = None
    no_move = 0          # 连续几次「固件回 ERR,7（推不动）」
    p = start
    while p <= max_jaw:
        moved = send(hold + [p])
        no_move = 0 if moved else (no_move + 1)
        time.sleep(dwell)
        got = int(read()[5])
        lag = p - got
        if verbose:
            print("    J6 指令 %-4d → 实测 %-4d  滞后 %+3d%s"
                  % (p, got, lag, "" if moved else "   [推不动]"))

        # 判堵转：滞后够大，且「实测不再前进」或「连续两次推不动」。
        # 🔴 为什么要加 no_move>=2：固件的 ERR,7 阈值是 10 单位，而判据是 8，
        #    物体停下的位置若正好落在两个指令点之间，第一次「推不动」时滞后已经
        #    超过 10，光靠「相邻两步差 <3」这一条会漏判。连续两次推不动是硬证据。
        if lag >= lag_tol and ((prev is not None and (got - prev) < still_tol)
                               or no_move >= 2):
            if got >= GRIP_EMPTY_POS:
                if verbose:
                    print("  ⚠ 停到 J6=%d 才停住（≥%d）⇒ 爪子自己合到底，判「夹空」"
                          % (got, GRIP_EMPTY_POS))
                return None
            back = min(max_jaw, got + int(backoff))
            send(hold + [back])
            time.sleep(dwell)
            if verbose:
                print("  ✅ 夹住：堵转于 J6=%d（滞后 %d），指令收到 %d 保持夹持力"
                      % (got, lag, back))
            return back, lag, start

        prev = got
        p += int(step)

    if verbose:
        print("  ⚠ 合到 J6=%d 都没有阻挡 ⇒ 判「夹空」" % max_jaw)
    return None


# 兼容旧名：外部还有按 grip_until_contact 调的代码/文档
grip_until_contact = grip_until_stall


def run_plan(plan, yes=False, dry_run=False, dynamic_grip=False):
    """依次执行计划里的每一步，每步都等到位再走下一步。

    dynamic_grip=True 时，「合爪」那一步不再发计划里的固定位置，而是调用
    grip_until_stall() 用**位置堵转**判据当场决定夹持位置（不预估物体尺寸、
    不依赖负载传感器）；判为夹空则**不抬臂**、返回 7。

    返回 0 = 全部到位；2 = 有步骤超时（已在 stderr 说明）；3 = 被限位警告拦下；
    4 = 通信失败；7 = 合爪判为夹空（爪里没有东西，停在原处）。
    """
    for i, step in enumerate(plan.steps, 1):
        print("[%d/%d] %s → %s" % (i, len(plan.steps), step.name,
                                   "/".join(str(p) for p in step.positions)))
        if step.note:
            print("        %s" % step.note)
        if dynamic_grip and "合爪" in step.name:
            print("        （J6 由位置堵转判据动态决定，上面的 %d 只是占位）"
                  % step.positions[5])

    if plan.warnings:
        print("\n⚠ 警告：")
        for w in plan.warnings:
            print("  - " + w)

    if dry_run:
        print("\n[dry-run] 以上命令一条都没有发出去。")
        return 0

    if not yes:
        print("\n加 --yes 才会真的动臂（现在什么都没发）。")
        return 3

    for i, step in enumerate(plan.steps, 1):
        # 🔴 动态合爪：不发那条写死的位置，改用**位置堵转**判据当场算出夹持位置。
        #    为什么放在 send_joint 之前：一旦先发了全闭位置，爪子已经夹上去了，
        #    再"动态"就没意义了（而且可能已经过夹）。
        if dynamic_grip and "合爪" in step.name:
            try:
                got = grip_until_contact(step.positions[:5])
            except RuntimeError as exc:
                print("❌ 第 %d 步「%s」合爪失败：%s"
                      % (i, step.name, exc), file=sys.stderr)
                print("   爪的状态未知，先跑一次 state 看位置，再决定手动松开还是重试。",
                      file=sys.stderr)
                return 4
            if got is None:
                print("❌ 第 %d 步「%s」判为夹空（J6 一路合到 %d 都没有阻滞）。"
                      % (i, step.name, GRIP_MAX_JAW), file=sys.stderr)
                print("   **不要抬臂**：爪里没有东西，抬起来就是空抓。"
                      "先确认物体还在原位、有没有被推偏。", file=sys.stderr)
                return 7
            jaw, lag, start_pos = got
            # 后续「保持夹紧」的步骤同步成实际夹持值；
            # 张爪步骤（J6=JAW_OPEN）不能动，否则会把东西半路丢掉。
            for later in plan.steps[i:]:
                if later.positions[5] == step.positions[5]:
                    later.positions = tuple(later.positions[:5]) + (jaw,)
            print("    ✓ 夹住 J6=%d（从 %d 起扫，堵转滞后 %d 单位，保持值 %d）"
                  % (jaw, start_pos, lag, jaw))
            continue

        # 🔴 通信异常必须单独接住：串口中途掉线（CH341 被 USB 复位）时
        #    read_state() 会抛 RuntimeError。如果不接住，进程直接退出，
        #    而臂**正停在半路**，人看到的是「程序崩了」而不是「臂停在哪」。
        try:
            # 闭环：不是"发完就等"，而是发下去 -> 回读 -> 把残差补回指令 -> 再发。
            # 只补 J1~J5（夹爪夹住物体会堵转，硬补会往物体里顶）。
            actual, ok = move_to(step.positions)
        except RuntimeError as exc:
            print("❌ 第 %d 步「%s」通信失败：%s" % (i, step.name, exc), file=sys.stderr)
            print("   臂可能停在半路。先单独跑一次 `state` 看实际位置，"
                  "串口断了就先 POST /api/open。", file=sys.stderr)
            return 4

        # 1) 先确认前 5 路真的到位（爪步骤时这 5 路通常不变，会秒返回）
        if not ok:
            print("❌ 第 %d 步「%s」超时未到位：实际 %s / 目标 %s"
                  % (i, step.name, list(actual), list(step.positions)),
                  file=sys.stderr)
            print("   臂停在半路。先 `state` 看一眼实际位置，再决定手动摆回还是重发。",
                  file=sys.stderr)
            return 2

        # 2) 🔴 爪步骤要单独等 J6：wait_arrive 故意跳过 J6（堵转永远到不了），
        #    但「合爪没合紧就抬起」会直接把物体甩掉，所以这里补一段
        #    按斜坡时间算的超时等待。到不了不算失败（夹住东西就该到不了）。
        if "爪" in step.name:
            # 🔴 这里必须单独接住通信异常：20:1x 实机就是在这一步崩的 ——
            #    send_joint/wait_arrive 在外层 try 里，但 wait_jaw 又会自己
            #    read_state()，那一下超时直接把整个进程崩掉，臂停在半路，
            #    人看到的是 traceback 而不是「第几步失败的」。
            try:
                jaw_got, jaw_ok = wait_jaw(step.positions[5])
            except RuntimeError as exc:
                print("❌ 第 %d 步「%s」等爪时通信失败：%s"
                      % (i, step.name, exc), file=sys.stderr)
                print("   爪可能停在半路（物体也许已松、也许还夹着）。"
                      "先 POST /api/open 重连，再跑一次 state 看实际位置。",
                      file=sys.stderr)
                return 4
            if jaw_ok:
                print("    ✓ 爪到位 %d" % jaw_got)
            else:
                print("    · 爪停在 %d（目标 %d）——夹住物体时到不了目标值，属正常"
                      % (jaw_got, step.positions[5]))
            time.sleep(SETTLE_AFTER_JAW_S)
            # 爪等完再读一次完整状态打印，否则打出来的是「爪还在动」时的中途值，
            # 看起来像没到位（夹住物体时 J6 停在半路、到不了全闭目标值，属正常）。
            # 🔴 这次读取也必须接异常：它和 wait_jaw 一样是「臂停在半路时的
            #    追加读」，只是为了让日志好看，读挂了不值得把进程崩掉。
            try:
                print("    ✓ 到位 %s" % (list(read_state()),))
            except RuntimeError as exc:
                print("    ✓ 前五路到位 %s（补读完整状态失败：%s）"
                      % (list(actual), exc))
        else:
            print("    ✓ 到位 %s" % (list(actual),))

    print("\n✅ %d 步全部到位" % len(plan.steps))
    return 0


# ---------------------------------------------------------------------------
# IK 实例：延迟创建，避免 --self-test / state 也要求 arm_params.json 存在
# ---------------------------------------------------------------------------
_IK_CACHE = None


def _get_ik():
    """拿一个 ArmIK 实例（懒加载 + 缓存）。

    为什么不写在模块顶层：`state` 子命令只读位置，不需要 IK；
    顶层 import 会让它因为没有 arm_params.json 而直接崩掉。
    """
    global _IK_CACHE
    if _IK_CACHE is None:
        from arm_ik import ArmIK          # 同目录，用相对导入会要求它是包
        _IK_CACHE = ArmIK()
    return _IK_CACHE


# ---------------------------------------------------------------------------
# 自检：不联网、不动臂，只验纯函数
# ---------------------------------------------------------------------------
def self_test():
    """纯逻辑自检：验证计划结构、限位裁剪、步骤顺序。"""
    ik = _get_ik()

    # 1) pick 必须是 4 步，且 J6 先开、后合
    # 坐标选 (8, 12)：hover 后腕高 d≈20 cm < L1+L2 = 23.55 cm，可达。
    # 别用太远的点：hover 抬高会让水平可达半径变小，solve() 会抛「超出可达范围」。
    plan = plan_pick(8.0, 12.0, z=2.0)
    assert len(plan.steps) == 4, len(plan.steps)
    names = [s.name for s in plan.steps]
    assert names[0] == "移到上方" and names[-1] == "抬起", names
    assert plan.steps[0].positions[5] == JAW_OPEN, plan.steps[0].positions
    assert plan.steps[-1].positions[5] == JAW_CLOSE, plan.steps[-1].positions
    # 前两步必须用同一个张开值（下降段爪不能合），后两步必须用闭合值
    assert plan.steps[1].positions[5] == JAW_OPEN, plan.steps[1].positions
    assert plan.steps[2].positions[5] == JAW_CLOSE, plan.steps[2].positions

    # 2) 每步都必须是 6 路，且都落在软限位内
    for s in plan.steps:
        assert len(s.positions) == 6, s
        for i, p in enumerate(s.positions):
            lo, hi = SAFE_LIMITS[i]
            assert lo <= p <= hi, (s.name, JOINT_NAMES[i], p, lo, hi)

    # 3) 高度必须变过：抬升点 ≠ 下降点
    #    用 J4 位置间接看高度变化（J4 是腕俯仰，高度不同它必然不同）
    zs = [s.positions[3] for s in plan.steps]
    assert zs[0] != zs[1], "接近点和下降点应该不同（高度变了）"
    # 合爪点必须和下降点同高（不能边合边动）
    assert zs[1] == zs[2], (zs[1], zs[2])

    # 4) place 必须是 4 步，且 J6 先合后开
    p2 = plan_place(5.0, 12.0, z=2.0)
    assert len(p2.steps) == 4, len(p2.steps)
    assert p2.steps[0].positions[5] == JAW_CLOSE, p2.steps[0].positions
    assert p2.steps[-1].positions[5] == JAW_OPEN, p2.steps[-1].positions

    # 5) 限位裁剪必须生效且被报告。
    #    这里直接测 clip_positions 而不是造一个「可达但超限位」的坐标 ——
    #    后者极难构造（越界的目标点通常先被 solve 以「不可达」拦掉），
    #    而 clip_positions 才是真正干活的那一层，测它更直接。
    raw = (-50, 500, 500, 1200, 500, 800)   # 越界：J1 低于下限、J4/J6 高于上限
    clipped, names = clip_positions(raw)
    assert clipped == (10, 500, 500, 990, 500, 681), clipped
    assert names == ["J1", "J4", "J6"], names
    # 不越界的输入必须原样返回、且不报任何裁剪
    same, none_clipped = clip_positions(HOME_POSITIONS)
    assert same == HOME_POSITIONS and none_clipped == [], (same, none_clipped)

    # 6) home 的 6 路必须与固件 INIT 一致
    h = plan_home().steps[0]
    assert h.positions == HOME_POSITIONS, h.positions

    # 7) 🔴 闭环自检：solve() → to_positions() → fk_positions() 必须回到原坐标。
    #    这一步能抓住「IK 和 FK 各写各的」—— 那种错在纸上永远看不出来，
    #    只有真把臂开过去才会发现差几厘米。
    #    实测：多数点 0.02~0.03 cm（位置 25 位置单位 量化极限）；
    #    J1 接近 0° 的点 0.71 cm（J1 map 伪折点，见 README 的 s=0.7549 一节）。
    #    ⇒ 阈值取 1.0 cm：放得过已知问题，又能抓住真正的错。
    try:
        from handeye_geometry import Kinematics
        kin = Kinematics(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                      "arm_params.json"), ik=ik)
        loop_worst = 0.0
        for (px, py) in ((8.0, 12.0), (5.0, 12.0), (12.0, 12.0), (6.0, 15.0)):
            ang = ik.solve(px, py, z=2.0)
            T = kin.fk_positions(ik.to_positions(ang))
            err = ((T[0][3] - px) ** 2 + (T[1][3] - py) ** 2
                   + (T[2][3] - 2.0) ** 2) ** 0.5
            loop_worst = max(loop_worst, err)
            assert err < 1.0, "IK→FK 闭环误差 %.2f cm 超标 @ (%.0f,%.0f)" % (err, px, py)
    except ImportError:
        loop_worst = None
        print("（跳过第 7 组：没装 numpy，无法跑 IK→FK 闭环）")

    # 8) 🔴 姿态自适应：best_tilt 必须返回「6 路都不越软限位」的解，且比竖直抓取更平。
    got = best_tilt(-5.0, 25.0, 2.0)
    assert got is not None, "(-5, 25) 在 0~90° 内找不到可行姿态"
    bt, bp = got
    assert 0.0 <= bt <= 90.0, "best_tilt 应落在搜索区间 0~90°，实际 %.1f°" % bt
    assert bt > 0.0, "该点应能找到比竖直抓取更平的姿态，实际 %.1f°" % bt
    for i, v in enumerate(bp):
        lo, hi = SAFE_LIMITS[i]
        assert lo <= v <= hi, ("best_tilt 越限", JOINT_NAMES[i], v, lo, hi)
    best_tilt_deg = bt
    best_tilt_positions = bp

    print("SELF_TEST PASS（8 组断言全过，未联网、未动臂）")
    if loop_worst is not None:
        print("  IK→FK 闭环最大误差 %.2f cm（阈值 1.0，J1 折点区是已知偏差）" % loop_worst)
    print("  best_tilt(-5, 25) = %.0f°（不越软限位的最平姿态）→ %s"
          % (best_tilt_deg, list(best_tilt_positions)))
    print("\npick(8, 12) 的计划（纯结构演示）：")
    for s in plan.steps:
        print("  %-12s %s" % (s.name, s.positions))
    return 0


# ---------------------------------------------------------------------------
# 命令行外壳
# ---------------------------------------------------------------------------
def main():
    # 🔴 global 必须在函数体第一句之前声明：Python 只要看到函数里出现
    # global X，就整个函数都把 X 当全局变量；而一旦在声明之前读取它，
    # 就会报「name is used prior to global declaration」（这里踩过）。
    global BASE_URL

    ap = argparse.ArgumentParser(
        description="动作原语层：pick / place / home（每步都回读关节角确认）")
    ap.add_argument("--self-test", action="store_true", help="纯逻辑自检，不联网不动臂")
    ap.add_argument("--dry-run", action="store_true", help="只打印计划，不发命令")
    ap.add_argument("--yes", action="store_true", help="确认真的动臂（不加只打印）")
    ap.add_argument("--hover", type=float, default=4.0, help="上方接近高度 cm，默认 4")
    ap.add_argument("--z", type=float, default=None, help="抓取高度 cm（必填；已取消 grab_height 默认值）")
    ap.add_argument("--tilt", type=float, default=None,
                    help="夹爪前倾角(度)。不给就从当前 STATE 位置自动反算；"
                         "显式给则用它覆盖。"
                         "写死 0 会让远处目标误报「超出可达范围」")
    ap.add_argument("--auto-tilt", action="store_true",
                    help="对抓取点自动扫「最接近水平且不越软限位」的 tilt（换位置抓取推荐）")
    ap.add_argument("--base-url", default=BASE_URL, help="Flask 地址")

    sub = ap.add_subparsers(dest="cmd")
    p_state = sub.add_parser("state", help="读当前 6 路位置")
    p_home = sub.add_parser("home", help="回初始位")
    p_grip = sub.add_parser("grip", help="位置堵转分步合爪：夹到快堵转就停")
    p_grip.add_argument("--from", dest="from_pos", type=int, default=None,
                        help="起始 J6 位置，默认当前实际值")
    p_grip.add_argument("--max", dest="max_jaw", type=int, default=GRIP_MAX_JAW,
                        help="扫到这里仍未堵转就判夹空，默认 %d（空载实测上限）"
                             % GRIP_MAX_JAW)
    p_grip.add_argument("--step", dest="step", type=int, default=GRIP_STEP_POS,
                        help="每步位置单位，默认 %d" % GRIP_STEP_POS)
    p_grip.add_argument("--lag", dest="lag_tol", type=int, default=GRIP_STALL_LAG,
                        help="判堵转的滞后阈值（指令-实测），默认 %d" % GRIP_STALL_LAG)
    p_grip.add_argument("--lift", dest="lift_dj2", type=int, default=0,
                        help="夹住后把 J2 抬多少 位置单位（+60 为经验值），0=不抬，默认 0")
    for nm in ("pick", "place"):
        p = sub.add_parser(nm, help="在 (x,y) 处%s" % ("抓取" if nm == "pick" else "放置"))
        p.add_argument("x", type=float, help="工作台 x，cm")
        p.add_argument("y", type=float, help="工作台 y，cm")

    args = ap.parse_args()

    BASE_URL = args.base_url.rstrip("/")

    if args.self_test:
        return self_test()

    if args.cmd is None:
        ap.print_help()
        return 1

    if args.cmd == "state":
        positions = read_state()
        print("当前位置：" + "  ".join(
            "%s=%d" % (JOINT_NAMES[i], p) for i, p in enumerate(positions)))
        return 0

    if args.cmd == "grip":
        # 🔴 先读一次真实姿态：J1~J5 全程保持不动，只动 J6。
        #    如果臂还没摆到抓取位（比如还在初始位），grip 强行合爪是没意义的，
        #    所以把当前位置打出来让人核对，而不是悄悄按「以为的位置」去动。
        try:
            positions = read_state()
        except RuntimeError as exc:
            print("❌ %s" % exc, file=sys.stderr)
            return 4
        print("  当前位置 %s" % (list(positions),))

        if args.dry_run:
            print("  判据：位置堵转（指令-实测滞后 ≥ %d 且实测不再前进）"
                  % args.lag_tol)
            print("  J6 %s → %d｜步长 %d位置单位｜堵转后把指令收到「实测+%d」保持夹持力"
                  % (args.from_pos or positions[5], args.max_jaw,
                     args.step, GRIP_BACKOFF))
            print("\n[dry-run] 一条动作命令都没有发出去。")
            return 0

        if not args.yes:
            print("\n加 --yes 才会真的合爪（现在什么都没发）。")
            return 3

        got = grip_until_stall(positions[:5], start=args.from_pos,
                               max_jaw=args.max_jaw, step=args.step,
                               lag_tol=args.lag_tol)

        if got is None:
            print("❌ 没夹到东西（一路合到底都没堵转）。**别抬臂**——"
                  "先确认物体还在爪间、位置有没有偏。", file=sys.stderr)
            return 6

        jaw, lag, start_pos = got
        print("\n✅ 停在 J6=%d（从 %d 起扫，堵转滞后 %d 单位）"
              % (jaw, start_pos, lag))

        def _curl(positions6):
            """把一条 JOINT 直接渲染成可粘贴的 curl。

            🔴 为什么要在工具里生成：19:1x 我在聊天里写了
            `ARM,POS,...,<上一步打印的J6>` 这种带占位符的命令，用户照贴 ⇒
            中文字节进了 payload ⇒ Flask 回 `'ascii' codec can't encode`。
            数字由程序填好，就不会再有占位符这回事。
            """
            body = ",".join(str(int(v)) for v in positions6)
            return ("  curl -s -X POST %s/api/cmd -H \"Content-Type: application/json\" "
                    "-d '{\"payload\":\"ARM,POS,%s\"}'; echo" % (BASE_URL, body))

        pose5 = list(positions[:5])
        if args.lift_dj2:
            up = list(pose5)
            up[1] += int(args.lift_dj2)
            up_c, cut = clip_positions(up + [jaw])
            try:
                send_joint(up_c)
                actual, arrived = wait_arrive(up_c)
            except RuntimeError as exc:
                print("❌ 抬起失败：%s" % exc, file=sys.stderr)
                print("   🔴 爪还夹着东西，别手动松爪、也别再发命令；"
                      "先跑一次 state 看实际位置。", file=sys.stderr)
                return 4
            print("  抬起：J2 %+d位置单位 → %s" % (args.lift_dj2, list(up_c)))
            if cut:
                print("  ⚠ 抬起目标越界已裁 %s ⇒ 实际抬升不到 %d位置单位"
                      % ("/".join(cut), args.lift_dj2))
            print("  实际 %s%s" % (list(actual),
                                 "" if arrived else "（未全部到位，先看一眼再动手）"))
            print("  可粘贴放回（两步，别一次到位——半空张爪会掉一段）：")
            print("   ① 降回抓取位（仍夹紧）：")
            print(_curl(pose5 + [jaw]))
            print("   ② 张爪放下：")
            print(_curl(pose5 + [JAW_OPEN]))
        else:
            sug = list(pose5)
            sug[1] += 60
            sug_c, cut = clip_positions(sug + [jaw])
            print("  两条可直接粘贴（数字已填好，不用改）：")
            print("   ① 抬起（J2 +60位置单位）：")
            print(_curl(sug_c))
            if cut:
                print("      ⚠ J2 +60 越界已裁 %s" % "/".join(cut))
            print("   ② 放回（两步，别一次到位——半空张爪会掉一段）：")
            print(_curl(pose5 + [jaw]))
            print(_curl(pose5 + [JAW_OPEN]))
        return 0

    if args.cmd == "home":
        return run_plan(plan_home(), yes=args.yes, dry_run=args.dry_run)

    # ---- tilt：不显式给就从当前真实位置反算（与拍照/定位那一刻的姿态一致）----
    # 🔴 为什么不能默认写死 0：solve() 里 r_w = r − L3·sin(tilt)，
    #    用 0 会让 r_w 少扣约 11cm，远处目标被误判「超出可达范围」。
    tilt = args.tilt
    if tilt is None and not args.auto_tilt:
        try:
            _cur = read_state()
            tilt = _get_ik().tilt_from_positions(_cur)
            print("  tilt 自动反算：%.2f°（当前位置 %s）"
                  % (tilt, ",".join(str(p) for p in _cur)))
        except Exception as e:
            tilt = 0.0
            print("  ⚠ 读不到当前姿态，tilt 退回 0（远目标可能误报不可达）：%s" % e)
    if tilt is None:
        tilt = 0.0          # --auto-tilt 时用不到它，给个占位满足签名

    try:
        if args.cmd == "pick":
            plan = plan_pick(args.x, args.y, z=args.z, hover=args.hover,
                             tilt=tilt, auto_tilt=args.auto_tilt)
        else:
            plan = plan_place(args.x, args.y, z=args.z, hover=args.hover,
                              tilt=tilt, auto_tilt=args.auto_tilt)
    except ValueError as exc:
        print("❌ %s" % exc, file=sys.stderr)
        return 5
    return run_plan(plan, yes=args.yes, dry_run=args.dry_run)


if __name__ == "__main__":
    sys.exit(main())
