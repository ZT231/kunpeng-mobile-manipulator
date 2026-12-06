# -*- coding: utf-8 -*-
"""
手机网页遥控（S5，W 模式 Web 控制）

手机浏览器 --WiFi--> 本服务(Flask) --通道--> STM32F407
通道二选一：
  * 串口：USB-TTL/USART1（PC 串口）
  * WiFi：ESP-01S TCP server（手机/电脑连 ESP 自建热点后直连 192.168.4.1:9000）

帧格式与固件一致：$<CMD>[,<ARG>...]*<CK><CR><LF>，CK 为 $ 与 * 之间所有字节的 XOR（2 位大写十六进制）
机械臂命令已迁 $ARM 协议（$ARM,POS/$ARM,READ/$ARM,J/$ARM,JD/$ARM,HOME/$ARM,STOP/$ARM,RESUME）。
其中 $ARM,JD 只给滑杆拖动用：只登记目标、不验证，运动由固件按 20ms 节拍限速跟随。

依赖：
  pip install flask pyserial

用法：
  python web_control.py COM7 --baud 115200          # Windows 经 PC 串口控制
  python web_control.py /dev/ttyUSB0                 # Linux（鲲鹏板）经串口控制
  python web_control.py COM7 --camera 0             # PC 阶段：顺便开本地摄像头出 MJPEG 画面
  python web_control.py --video-url http://127.0.0.1:8080/video
                                                    # 鲲鹏阶段：画面来自 detector_service.py
                                                    # 不写串口号 = 自动探测（by-id 优先，
                                                    # ttyUSB0/1 互换都不影响），启动即连接
  python web_control.py /dev/ttyUSB0 --video-url http://127.0.0.1:8080/video
                                                    # 也可以显式指定端口（编号变了就得改）
  python web_control.py --wifi 192.168.4.1:9000     # 经 WiFi TCP 控制（ESP 自建热点）
  python web_control.py --host 0.0.0.0 --port 5000  # 让手机通过同一 WiFi 访问

视频是「另一条链路」：摄像头 --> MJPEG --> 浏览器 <img>，和 STM32 串口的
PING/$ARM 完全独立。所以页面怎么改都不会影响已经跑通的控制链路。

注意（2026-11-04 适配鲲鹏项目）：本项目 STM32 执行端经串口直连鲲鹏（默认 serial 模式即可，
端口传 /dev/ttyXXX，如 /dev/ttyUSB0 或板载 UART）；旧项目的 ESP-01S WiFi 模式在本项目由
ESP32-S3 替代（语音+联网），此处 wifi / tcp-server 模式仅作旧项目兼容保留，新项目请走 serial。
2026-11-12 起：串口号可整段省略 —— 自动探测 /dev/serial/by-id/usb-1a86_*（CH341 稳定别名），
所以 CH341 被 USB 复位、编号在 ttyUSB0/ttyUSB1 之间来回翻都不影响，启动时也会自动连接。
位置范围已对齐固件 servo_bus.h 的总线舵机软限位（J1/J2/J5 暂用驱动安全限位 10~990 占位，J3 已按 2026-12-04 实测收到 940；
J4 因支架结构实测下限 100，低于 90 会堵转；J6 为 2026-12-01 换齿位后实测 300~681：
全张=300、全闭=681、零位=完全闭合）。
"""

import argparse
import json
import logging
import math
import os
import re
import socket
import sys
import threading
import time
import urllib.request

try:
    import serial
except ImportError:
    print("缺少依赖 pyserial，请先执行： pip install pyserial")
    sys.exit(1)

try:
    from flask import Flask, Response, jsonify, render_template_string, request
except ImportError:
    print("缺少依赖 flask，请先执行： pip install flask")
    sys.exit(1)

# OpenCV 是「可选」依赖：只有 --camera 本地预览时才需要。
# 为什么不放在最上面硬 import：鲲鹏阶段画面由 detector_service.py 提供，
# 本机可能没装 cv2，不能因为一个可选功能让整个网页起不来。
try:
    import cv2
except ImportError:
    cv2 = None

CHANNEL_COUNT = 6
JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6"]

# 页面滑杆位置范围：(MIN, MAX, 初始位=零位)。单位：总线舵机位置 0~1000（0~240°，1 单位=0.24°）。
# 🔴 零位必须与 servo_bus.h 的 SB_HOME_POS_LIST 逐路一致，这里不做二次换算。
#    2026-12-01 第二次换齿位后重标，零位取自 $ARM,READ 回包
#    OK,POS,475,514,289,677,465,681（整臂摆到完全直立后读回）。
#    ⚠️ 历史上的舵机内部角度偏差方案（CMD 17 / $ARM,SOFF）已于 2026-12-01 证伪并废弃：
#    写 J3 +125 / J4 -125 后两次断电重启都被清零，该命令只写 RAM、不落 EEPROM。
#    现所有轴偏差保持 0（J5 历史 -10 除外），零位一律靠物理换齿位得到。
#    ⚠️ J6 全闭 681（实测），软限位与之同值，否则零位会被钳掉。
#    ⚠️ 第二次换齿位把余量挪到了伸展侧：J3 前伸 651 单位≈156.2°（2026-12-04 上限收到 940），J4 前倾 667 单位≈160°。
#    J1/J2/J5 仍用驱动安全限位 10~990 占位（servo_bus.h SB_POS_SAFE_MIN/MAX），装车实测后收紧；J3 已按实测收到 940。
#    J4 例外：支架结构在 <90 时堵转，2026-12-03 实测把下限收到 100；100~990 与固件
#    servo_bus.c 的 j[3].pos_min=SB_J4_POS_MIN 同口径。
POS_RANGES = [
    (10, 990, 475),   # J1 底座回转（零位 475 = 正前方，2026-11-30 二次修正；软限位待实测）
    (10, 990, 514),   # J2 大臂（零位 514 = 竖直；软限位待实测）
    (10, 940, 289),   # J3 小臂（零位 289 = 与大臂成直线；2026-12-04 前伸堵转实测，上限收到 940，余 651 单位≈156.2°）
    (100, 990, 677),  # J4 腕俯仰（零位 677 = 与小臂成直线；前倾到 100 余 577 单位≈138.5°）
                      #   ⚠️ 下限 100 是结构硬约束：<90 会堵转。IK 抓取位 J4≈260 仍远高于 100。
                      #   手柄 gp_teleop 的 J4 lo=425 只是遥控防撞保守值，不用于 IK 下发。
    (10, 990, 465),   # J5 腕回转（零位 465 = 夹爪朝前）
    (300, 681, 681),  # J6 夹爪（实测：全张=300，全闭=681；零位=完全闭合）
]

# 夹爪两个端点（位置单位）。判定"夹住了没有"就靠它：合爪后 J6 若回到 681，
# 说明两片爪子直接对上了、里面没东西。（681 为全闭实测读数）
CLAW_OPEN = 300
CLAW_CLOSED = 681

JOINT_LIMITS = {
    JOINT_NAMES[i]: POS_RANGES[i] for i in range(CHANNEL_COUNT)
}

# 🔴 目标位置缓存（2026-11-28）：只用于「回读失败时的兜底显示」。
#    背景：舵机总线只要回读不通（$ARM,READ 回 ERR,6），/api/state 就永远拿不到真实位置，
#    滑杆会一直停在 HTML 默认值，看起来像「界面坏了」。但此时写命令其实是通的、臂真的在动。
#    ⇒ 记下每条 J/JD/POS/HOME 下发过的目标，回读失败时**标注着**「目标值（未回读）」回填，
#    既不假装成真实位置，也不让界面彻底失联。
#    初值取零位只是为了「第一帧就有数可显示」，不代表真实位置。
_LAST_TARGET = [r[2] for r in POS_RANGES]
_TARGET_TAG = ""           # 最近一次更新目标的时间戳文本，方便排查


# ---------------------------------------------------------------------------
# A 方案：点击画面取点 -> 逆解 -> 六路位置 -> $ARM,POS 下发（可选功能）
#
# ① 用了什么语法：模块级可选 import + 字典配置 + 纯函数（不碰任何已有全局状态）。
# ② 为什么这么设计：逆解依赖 arm_ik.py / arm_params.json 两个文件，鲲鹏板最小上传集
#    本来不含它们；做成「找不到就 _IK=None、接口返回明确原因」的软降级，不传文件
#    也不会影响已跑通的 PING/$ARM/视频/检测框链路，删掉文件即可回滚。
# ③ 不这么写会怎样：若在模块顶部硬 import，板上缺文件会让整个 Flask 起不来，
#    连网页都打不开 —— 一个可选功能拖垮主链路，是典型的耦合事故。
# ---------------------------------------------------------------------------
_IK = None                 # ArmIK 实例；None = 未就绪
_IK_ERROR = ""             # 未就绪原因，给页面看
# 工具姿态常量（不是标定值）：J5 夹爪朝向、J6 抓取时闭合。
# 🔴 2026-12-03 整段删除「画面→桌面」手工映射 span_x/span_y/center_x/center_y/z：
#    旧值 30 / 22.5 / 0 / 18 / 2 无实测出处，且 z=2.0 是基座系高度、与当时桌面口径 −0.50cm 差 2.5cm（历史；现测桌面 −0.67cm）。
#    点选现在只走眼在手（深度定 3D + 手眼 X），没有深度就拒绝，不再用平面假设计算坐标。
_IK_MAP = {
    "wrist": 0.0,          # J5 夹爪朝向（度），0 = 正前方
    "claw": 0.0,           # J6 夹爪（度），0 → 位置 681（全闭）
}

# 观察位（固定姿态，一键回到）：J2 后仰 + J3 前伸 + J4 前倾，夹爪半张（J6=360）。
# 2026-12-03 实机标定，不是估算：
#   目标 [475,620,430,104,470,360]；实际回读 [475,620,429,104,471,360]（J4=104，离下限 100 留 4 单位）。
#   arm_ik.positions_to_solve_angles → J1 0.0°, J2 25.44°, J3 −8.40°, J4 34.08°, J5 1.20°, J6 77.04°；
#   tilt_from_positions = 34.08°；forward() → 爪尖 (x≈−0.79, y=6.95, z=17.42) cm。
#   1920×1080 实拍质量门（handeye_collect --verify-only / --sweep）：
#     J4=104 时 40/40 角点、27/27 marker、四边最小余量 221px、重投影 RMS 0.17px → 通过；
#     J4=106/108 时板底离夹爪只剩 19/17px → 不通过；J4=102/104 是通过窗口的两档，取 104 留余量。
#   J2 扫描：600/620 通过（620 时余量 216px），640 只剩 8px → 不通过；J3 固定在 430。
# 为什么不是 45°：45° 候选 [475,650,430,120,470,360] 虽然 40/40 角点，但板底离夹爪 −41px；
#   旧 45° 臂姿 + 开爪 [475,514,289,114,465,360] 更是 −123px。34.08° 的 221px 才是能过质量门的实测解。
# 省力：J4 力臂上界 L3·sin34.08° = 9.59cm，比 45° 的 12.09cm 小 20.7%；
#   J3 角 −8.40°，重力力臂 L2·|sin(−8.40°)| = 1.90cm（不是零位时的 0，但很小）。
OBSERVE_TILT_DEG = 34.08
OBSERVE_POSITIONS = [475, 620, 430, 104, 470, 360]


def init_ik(ik_dir):
    """尝试加载逆解模块；失败只记原因、绝不抛异常拖垮网页服务。"""
    global _IK, _IK_ERROR
    d = os.path.expanduser(ik_dir or "~/kunpeng_vision")
    try:
        if d not in sys.path:
            sys.path.insert(0, d)
        from arm_ik import ArmIK
        _IK = ArmIK()          # 默认读同目录 arm_params.json；标定文件全程只读
        _IK_ERROR = ""
        return True
    except Exception as e:
        _IK = None
        _IK_ERROR = "未找到逆解模块（%s）：%s" % (d, e)
        return False


# 🔴 2026-12-03 删除 pixel_to_table() / solve_to_positions()：
#   它们是「5 个手工常量 + 假设拍照姿态固定」的平面退化解，换任何姿态立刻失真。
#   现在像素 → 3D 只有一条路：_pick_by_eye()（深度 + 手眼 X）。留着它就是留一条
#   「看起来能算、其实拿旧常量」的假算路，见总表第 16 组与方案 §5 ⑤。



# ---------------------------------------------------------------------------
# A+ 方案：眼在手定位（手眼矩阵 X 的真正消费者）
#
# ① 用了什么语法：模块级可选 import（try/except ImportError）+ 全局配置字典
#    + 惰性加载（第一次用到才读 JSON，避免启动时因文件缺失拖慢/拖垮服务）。
# ② 为什么这么设计：像素 → 3D 只保留一条算路 ——「内参 K + 手眼矩阵 X + 当前关节角
#    + 该像素实测深度」。2026-12-03 起旧的平面映射（5 个手工常量）已整段删除，
#    没有深度就明确拒绝，不再给出「看似精确、实则拿旧常量」的坐标。
# ③ 不这么写会怎样：默认开启 + X 是占位数据 = 页面给出看似精确、实则错的坐标，
#    比明确报错更危险；而硬 import 会让缺 numpy 的板子连 5000 都起不来。
#    X 的占位/有效状态由 CalibData.flag_text() 显示在页面上，不靠人记。
# ---------------------------------------------------------------------------
_EYE = None                # EyeInHandLocalizer 实例；None = 未启用
# J3 参考值（仅用于提示，不阻断下发）：历史上 826 以上出现过落不到位的情况，
# 但同一固件 838→841、840→正常，说明那不是硬限位。真正该拦的是"目标低于桌面"，
# 见 TIP_MIN_Z。这条留作信息阈值，别再把合法位姿挡掉。
# 🔴 这个数与零位强耦合：旧零位口径是 820，2026-12-01 换齿位后 J3 零位 516→289，
#    同一物理位置的新读数是 820 − 227 = 593。改零位不跟着改这里，提示会永远不触发。
J3_MECH_MAX = 593
# 桌面高度（cm，基座系）。🔴 2026-12-04 机械臂改到小车顶板后：
# 桌面 → 安装面 = 119.5mm，所以桌面 = −11.95cm（参数表 v3 §1 z_table）。
# 这是**唯一来源**：X-11 绝对高度门也从它读（见 init_eye_in_hand），
# 不许再在门口写死 −0.67 —— 那个值会让装车后的每一份 X 都误报差 10cm。
# 点选默认不用它：深度拿不到就拒绝，避免把 19mm 方块顶面当成桌面。
TABLE_Z_CM = -11.95
# 抓取点允许的最低高度（cm，基座系）。
# 🔴 必须**由 TABLE_Z_CM 推导**，不能再写绝对值（2026-12-06 静态复查发现）：
#    原来写死 TIP_MIN_Z = 0.8，注释里还写着"桌面在 −0.67，所以 0.8 = 离桌 1.47cm"——
#    装车后桌面已经是 −11.95，于是**桌上任何一次点选都满足 z < 0.8**，
#    被 hard_warn 判成"会撞桌面"，/api/ik/solve 一律拒绝下发。
#    这就是典型的"改了主常量、忘了跟着改派生常量"。
# 取值：桌面 + 1.5mm（夹爪指片厚 6~8mm，但指片是水平/向上延伸的，
#    真正会先碰桌的是爪尖本身；1.5mm 与 eye_servo.TIP_Z_MIN_CM 保持一致）。
TIP_MIN_Z = TABLE_Z_CM + 0.15
_EYE_ERROR = ""            # 未启用原因，给页面看
_EYE_INFO = {              # 给页面显示的元数据（是否占位、文件路径等）
    "enabled": False,
    "placeholder": False,
    "flag": "",
    "x_path": "",
    "k_path": "",
}
_EYE_PLANE_Z_CM = None      # 抓取平面高度 cm；None = TABLE_Z_CM（装车后 −11.95，仅离线/兜底用）

# 定位径向系统偏差修正系数。**默认 1.0 = 不修正**，只留作「实测有残余偏差时」的临时旋钮。
#
# 🔴 2026-11-27 作废旧值 1.091（保留机制、清掉数值）：
#   1.091 是在**旧开环 PWM 臂**上量的（2026-11-12 定位 25.72 / 钢尺 28.70 ⇒ 1.116；
#   11-14 定位 27.54 / 钢尺 30.04 ⇒ 1.091）。它的物理起因是「舵机被自身和前臂重量压下
#   约 6.5°，相机骑在腕上被放大成坐标系统性算近」。现在换总线舵机（磁编码位置闭环、
#   不过载就不丢角）＋臂长重标（L1 10.55 / L2 13.0 / H 9.2），**这个起因已不存在**，
#   再乘 1.091 只会把每个定位点无依据地往外推 9%，属于过期标定值。
#
# 正确做法：换 Orbbec Gemini E 重标手眼 X 后，若仍测出稳定的径向系统偏差（同一姿态
#   多点、钢尺对照），再用 --radial-fix / 请求字段 radial_fix 临时给系数；
#   一次标定只对一套「相机安装角 + 臂长 + 抓取平面高度」有效，任何一项变了都要重测。
# ⚠️ 只修径向、**不修横向**：横向偏差属于手眼 X 旋转 / J1 比例，别拿 k 去凑。
_EYE_RADIAL_K = 1.0

# 径向平移偏置（cm），沿方位角向外为正、向内(往 J1 方向)为负。
#
# 🔴 2026-12-03 清零：旧值 -0.50 是 2026-12-02 在**当时那套相机安装 + 当时那份 X**
#   上实抓出来的（正前方 y≈13cm 抓 19mm 红块，只吃到前缘，用户现场判定往后 0.5cm）。
#   现在相机已拆装、旧 19 站 X 整体作废，本轮要从零重标 —— 这个 -0.50 的适用前提没了，
#   再留着就是「拿旧安装的平移去修新安装」。总表 E-03 已标「⛔ 清零重测」，代码照此执行。
#
# 重标 X 后若仍测出稳定的径向系统偏差（同一姿态多点、钢尺/靶标对照），再用
#   --radial-bias 或请求字段 radial_bias 临时给值；一次标定只对一套「相机安装角 +
#   臂长 + 抓取平面高度」有效，任何一项变了都要重测。
_EYE_RADIAL_BIAS_CM = 0.0


def _radial_fix_xy(x, y, k, bias_cm=0.0):
    """把工作台坐标沿径向缩放 k、再平移 bias_cm，方位角保持不变。

    只改半径、不改方向：偏差来自「光轴俯仰角错了 δ」时射线沿自身方向前后滑，
    横向（方位角）几乎不动。所以径向修正才是"照着物理原因开的药"，
    而不是随手在 x/y 上各乘一个数。

    k    ：比例项，修「越远偏得越多」的那种误差（俯仰角、径向标定系数）。
    bias ：常数项，修「不管多远都偏同样多」的那种误差（基座系整体平移、
           手眼标定看不见的那部分）。两者物理起因不同，必须分开给。
    """
    r = math.hypot(x, y)
    if r < 1e-9:
        return x, y
    r_new = r * k + float(bias_cm)
    if r_new <= 0.0:
        # 偏置把点推到底座后面去了 —— 物理上无意义，按"不动"处理并让上层拒绝
        return x, y
    s = r_new / r
    return x * s, y * s



def init_eye_in_hand(robot_dir, x_path, k_path, plane_z_cm=None):
    """尝试加载眼在手链路；失败只记原因、绝不抛异常拖垮网页服务。

    大白话：给程序装上"会算 3D 的两只眼睛"，装不上就明确说装不上，别硬撑。
    规范定义：惰性构造 EyeInHandLocalizer（含 CalibData + Kinematics），
             失败只让「点选」不可用，不影响已跑通的 PING/$ARM/视频/检测框链路。
    🔴 单位：plane_z_cm 是 cm（CLI --plane-z 传进来的也是 cm，字段名属外部契约不改）。
    """
    global _EYE, _EYE_ERROR, _EYE_PLANE_Z_CM
    d = os.path.expanduser(robot_dir or "~/kunpeng_vision")
    xp = os.path.expanduser(x_path or os.path.join(d, "handeye_X.json"))
    kp = os.path.expanduser(k_path or os.path.join(d, "camera_intrinsics.json"))
    _EYE_INFO.update(x_path=xp, k_path=kp)
    if not os.path.exists(xp):
        # 2026-12-03 相机拆装：旧 19 站 X 已归档为 handeye_X.作废-旧19站-20261202.json。
        # 没有活动 X 就绝不启用点选 —— 宁可整块报「未标定」，也不拿旧安装的矩阵算坐标。
        _EYE = None
        _EYE_ERROR = ("手眼 X 未标定：%s 不存在（旧 X 已作废归档）。"
                      "先跑 handeye_collect.py --from-json ... --write 生成新 X。" % xp)
        _EYE_INFO.update(enabled=False, placeholder=False, flag="")
        return False
    _x11_dz = None
    try:
        # X-11 绝对高度门：统计五项（std/dev/rot/holdout/reproj）全过，只说明
        # 「各站自洽」，不说明靶标在基座系里的绝对高度对。2026-12-03 的 12 站解
        # 把平铺桌面的靶标重建到 z=-2.99cm，而当时桌面复测 -0.67cm，差 -2.33cm；
        # 这种 X 一旦点选，抓取会整体低 2.3cm。所以在这里直接拒绝，而不是等
        # 操作者记得「别点」。
        # 🔴 2026-12-05：参考面必须用 TABLE_Z_CM（装车后 −11.95），不许写死 −0.67。
        #    以前门口写死 −0.67，装车后每一份 X 都误报差 10.5cm（真差其实是 7.7mm）。
        #    判据已从 0.2cm 放宽到 1.0cm（见下），7.7mm 那笔账见参数表 v3 §5/§11。
        import json as _json
        with open(xp, "r", encoding="utf-8") as _f:
            _meta = _json.load(_f)
        _z = (_meta.get("target_pose_in_base") or {}).get("center_m", [None, None, None])[2]
        if _z is not None:
            _dz_cm = (float(_z) - TABLE_Z_CM / 100.0) * 100.0
            _x11_dz = _dz_cm
            # 🔴 2026-12-05 改判：0.2cm 是旧口径（当时桌面≈安装面、H 可信）。
            # 装车后 H 与 X.t_z 完全简并（参数表 v3 §1），桌面又相对基座倾斜 1.2~1.9°，
            # 所以这个差里混着「H 偏大 / 桌面倾斜 / X.t_z 偏」三样东西，分不开（一方程三未知）。
            # 且两种主要可能都不影响抓取：H 的常数偏置在「相机算目标→IK 执行」里一阶自抵消；
            # 桌面倾斜时板确实就在那个高度，重建是对的。⇒ 它不能当「X 错」的门。
            # 改成 1.0cm 异常上限：超过才拦；0.2~1.0 放行，把数值记进 /api/ik/eye 供人看。
            # 真正判 X 对不对看留一（旋转中位 0.114° / 平移中位 0.554mm）与板面法线 1.195°。
            if abs(_dz_cm) > 1.0:
                _EYE = None
                _EYE_ERROR = ("手眼 X 的 X-11 高度差超 1.0cm 硬上限：靶标重建 z=%.3fcm，"
                              "桌面 %.2fcm，差 %+.3fcm；禁止点选/抓取，先查 H/桌面/X。" %
                              (float(_z) * 100.0, TABLE_Z_CM, _dz_cm))
                _EYE_INFO.update(enabled=False, placeholder=False, flag="")
                return False
    except Exception:
        pass
    try:
        if d not in sys.path:
            sys.path.insert(0, d)
        from handeye_geometry import load_calib, Kinematics, EyeInHandLocalizer
        cal = load_calib(xp, kp)
        # 复用已经加载好的 ArmIK 实例，保证「位置->角度」用的是同一份标定表；
        # 若逆解模块没就绪（_IK is None），Kinematics 会自己新建一个。
        kin = Kinematics(os.path.join(d, "arm_params.json"), ik=_IK)
        _EYE = EyeInHandLocalizer(cal, kin)
        _EYE_ERROR = ""
        _EYE_PLANE_Z_CM = float(plane_z_cm) if plane_z_cm is not None else None
        _EYE_INFO.update(enabled=True, placeholder=cal.placeholder,
                         flag=cal.flag_text(), x11_dz_cm=_x11_dz)
        return True
    except Exception as e:
        _EYE = None
        _EYE_ERROR = "眼在手链路未启用（%s）：%s" % (d, e)
        _EYE_INFO.update(enabled=False, placeholder=False, flag="")
        return False


# ---------------------------------------------------------------------------
# 协议层（$<CMD>,...*<CK><CR><LF>，机械臂走 $ARM 子命令）
# ---------------------------------------------------------------------------
def compute_ck(payload: str) -> int:
    ck = 0
    for ch in payload:
        ck ^= ord(ch)
    return ck & 0xFF


def make_frame(payload: str) -> bytes:
    ck = compute_ck(payload)
    return ("$%s*%02X\r\n" % (payload, ck)).encode("ascii")


# 拖动命令（$ARM,JD）走 fire 只写不读，其回帧会迟到，
# 可能排在下一条命令的应答前面。send() 若不剔除，会把「J1 动成功」当成「POS 下发成功」。
#   注意 "OK,ARM,J," 与 "OK,ARM,JD," 互不为前缀（第 10 个字符是 ',' 还是 'D'），
#   两者处理不同（见 _reply_matches）：JD 的回帧只由「同一轴号的 JD 命令」认，
#   J 的回帧只由「同一轴号的实名 J 命令」认。
_MOVE_CMDS = ("ARM,POS", "ARM,J", "ARM,HOME", "ARM,RESUME")   # 走「回读验证、需长超时」的运动命令（ARM,JD 被 "ARM,J" 前缀覆盖）
# 运动命令的应答上限（具体取值见 _cmd_timeout）。
#   · $ARM,J：固件等 ms+150ms（封顶 3s）后回读验证，六轴最坏 6×30ms ⇒ 约 3.9s；给 6s。
#   · $ARM,POS / $ARM,HOME：2026-12-01 起固件改成**流式五次多项式轨迹**（每 20ms 一帧），
#     协议任务要等整段轨迹走完才回帧。名义时长 = max(请求 ms, 速度校核下限)，
#     速度上限 500 单位/s ⇒ 980 单位满行程 = 3.68s，再加 150ms 尾段与六轴回读。
#     撞上过温 40% 降档时，帧周期与帧 time 同步放大 2.5× ⇒ 最坏 3.68×2.5+0.6 ≈ 9.8s。
#     6s 已经盖不住（会「臂还在走、上位机先弃权」报假超时；那条迟到的 OK,ARM,POS
#     还可能被下一条 POS 认成自己的结果 —— 假成功比超时危险得多）。见 _POS_* 三个常量。
# $ARM,J,5 的背隙两段式还要再等 ms，所以它按 ms 单独放长。
_MOVE_TIMEOUT_S = 6.0
# POS/HOME 的等待：名义最坏 3.7s × 最坏降档 2.5 倍 + 尾段/回读余量。
_POS_NOMINAL_WORST_S = 3.7
_POS_SCALE_WORST = 2.5
_POS_MARGIN_S = 0.6
# $ARM,RESUME 单独一档：它**不带 ms**，没法像 POS 那样按显式毫秒放宽，而最坏行程与 POS 相同
# （980 单位满行程 → 3.675s，×2.5 降档 ≈9.19s，+150ms 尾段 +六轴回读 ≈9.5s），
# 9.85s 只剩 ~0.3s 余量；而起读位置可能落在软限位之外（sb_pos_valid 的有效窗 0~1200，
# 最坏跨 1190 单位 ⇒ ≈11.5s），那一档 9.85s 会先弃权（臂还在走、上位机报超时）。
# 所以固定给 12s，与语音网关的 HTTP_TIMEOUT_MOVE_S 同值。放宽只影响「固件真卡死」时的报错延迟，
# 急停 $ARM,STOP 走 cmd_urgent 不排这把锁，等久了也不耽误停。
_RESUME_TIMEOUT_S = 12.0
# $ARM,J,5 的上位机等待必须 ≥ 固件自己的等待，否则「臂还在走、固件还没回」时上位机先弃权，
# 报出一个假的「应答超时」。固件那次等待是 ms 按**最坏 40% 过温降速档**折算（2.5×ms）+ 固定余量，
# 所以这里同样取 2.5 倍，再补 2.5s（覆盖固件自身的超时上限 2.5×ms+2.5s）。
_J5_SCALE_WORST = 2.5
_J5_BL_MARGIN_S = 2.5


def _cmd_timeout(payload: str) -> float:
    """一条命令该等多久，三个 Host 类共用这一份口径（以前三处各写一遍，改一处会漏两处）。

    · 查询/其它命令：600ms（正常应答 10~50ms，60 倍余量足够）
    · $ARM,J（非 J5）：6s（ms+150ms 封顶 3s，再等六轴回读验证）
    · $ARM,POS / $ARM,HOME：按「名义最坏 3.7s × 过温 2.5 倍 + 0.6s」给，约 9.8s
      （流式轨迹要等整段走完；详见上方 _POS_* 的说明）
    · $ARM,RESUME：固定 12s（它不带 ms，没法按显式毫秒放宽；最坏 ≈11.5s，见 _RESUME_TIMEOUT_S）
    · $ARM,J,5：固件在 SB_MovePos 里**先走越过段、再 HAL_Delay(ms+150)、再反向逼近**，
      回帧时刻 ≈ ms + 150ms（常温档）。ms 一过 ~3.8s，4s 就不够；撞上过温降档还要 ×2.5。
      这里按「固件最坏耗时」给，宁可等久一点，也不许把「正在走」误报成「超时」。
    """
    u = (payload or "").upper()
    if not u.startswith(_MOVE_CMDS):
        return 0.6
    parts = u.split(",")
    t = _MOVE_TIMEOUT_S
    if len(parts) >= 3 and parts[0] == "ARM" and parts[1] == "J" and parts[2] == "5":
        try:
            ms = int(parts[4]) if len(parts) >= 5 else 500
        except ValueError:
            ms = 500
        t = max(t, ms / 1000.0 * _J5_SCALE_WORST + _J5_BL_MARGIN_S)
    elif len(parts) >= 2 and parts[0] == "ARM" and parts[1] == "RESUME":
        t = max(t, _RESUME_TIMEOUT_S)        # 不带 ms，固定 12s（理由见 _RESUME_TIMEOUT_S）
    elif len(parts) >= 2 and parts[0] == "ARM" and parts[1] in ("POS", "HOME"):
        ms = 0
        if len(parts) >= 9:                  # ARM,POS,p1..p6,<ms>
            try:
                ms = int(parts[8])
            except ValueError:
                ms = 0
        nominal = max(ms / 1000.0, _POS_NOMINAL_WORST_S)
        t = max(t, nominal * _POS_SCALE_WORST + _POS_MARGIN_S)
    return t


_REAL_J_PAYLOAD_RE  = re.compile(r"^ARM,J,(\d+)(?:,|$)")         # 实名 J 命令：ARM,J,<轴>,<位>[,<ms>]
_REAL_JD_PAYLOAD_RE = re.compile(r"^ARM,JD,(\d+)(?:,|$)")        # 拖动命令：ARM,JD,<轴>,<位>（只登记目标，不带 ms）

# 每条命令唯一可能收到的 $OK,... 应答前缀（对固件 proto_send_frame / ARM_Exec 的实测回帧逐条抄下）。
# 前缀按**字段边界**比（见 _starts_field），所以 "OK,ARM,HOME" 不会被 "OK,ARM,HOMEBAKE" 蒙混。
_OK_BY_PAYLOAD = {
    "PING":          ("OK,PONG",),          # $PING          → $OK,PONG
    "ARM,READ":      ("OK,POS",),           # $ARM,READ      → $OK,POS,p1..p6
    "ARM,TEMP":      ("OK,TEMP",),          # $ARM,TEMP      → $OK,TEMP,t1..t6
    "ARM,VIN":       ("OK,VIN",),           # $ARM,VIN       → $OK,VIN,v1..v6
    "ARM,POS":       ("OK,ARM,POS",),       # $ARM,POS,...   → $OK,ARM,POS,<ms>
    "ARM,HOME":      ("OK,ARM,HOME",),      # $ARM,HOME      → $OK,ARM,HOME,<ms>
    "ARM,STOP":      ("OK,ARM,STOP",),      # $ARM,STOP      → $OK,ARM,STOP
    "ARM,RESUME":    ("OK,ARM,RESUME",),    # $ARM,RESUME    → $OK,ARM,RESUME,1,<ms>（走完）/ ,0（没有可恢复的目标）
    "ARM,CLRFAULT":  ("OK,ARM,CLR",),        # $ARM,CLRFAULT  → $OK,ARM,CLR
    # 底盘/协议类里带「专属数据前缀」的几条
    "CAR,ODOM":      ("OK,ODOM",),          # $CAR,ODOM      → $OK,ODOM,x,y,yaw,online
    "CAR,WHEEL":     ("OK,WHEEL",),         # $CAR,WHEEL     → $OK,WHEEL,12 个整数
    "CAR,ENC":       ("OK,ENC",),           # $CAR,ENC       → $OK,ENC,4 个计数
    "PROTO,VER":     ("OK,PROTO,VER",),     # $PROTO,VER     → $OK,PROTO,VER,2
    "PROTO,NC":      ("OK,PROTO,NC",),      # $PROTO,NC,x    → $OK,PROTO,NC,x
    # 只回**裸 OK** 的那些：值写 "OK" 表示「整行必须正好等于 OK」（见 _reply_matches 的判法）。
    # 为什么必须收紧：这些命令的 OK 不带任何子命令名，一条别人的 `OK,POS,…` 若被宽松放行，
    # 就会变成「底盘停了」的假成功 —— 和 $ERR,4 被误认是同一类错。
    "LOG":           ("OK",),
    "STOP":          ("OK",),
    "CAR,VEL":       ("OK",),
    "CAR,STOP":      ("OK",),
    "CAR,RESET":     ("OK",),
    "CAR,RAW":       ("OK",),
    "CAR,GAIN":      ("OK",),
    "CAR,CLRFAULT":  ("OK",),
}
# 注意 "OK,ARM,J,…" 与 "OK,ARM,JD,…" 互不为前缀（第 10 个字符是 ',' 还是 'D'），
# 两者都要**连轴号一起比**：固件照命令里的轴号回显，"ARM,J,5" 不可能回出 "OK,ARM,J,4"。


def _starts_field(line: str, prefix: str) -> bool:
    """line 是否以 prefix 开头且 prefix 之后是字段边界（结束或逗号）。"""
    return line == prefix or line.startswith(prefix + ",")


# ---------------------------------------------------------------------------
# 协议 v2：回帧归属
# ---------------------------------------------------------------------------
# 一条链路上可能同时有多个控制源（网页 / 语音网关 / 串口助手 / ESP32）。v1 的
# $ERR,<code> 不带任何命令信息，于是「别人命令的失败」会被「我正在等应答的那条
# 命令」认领 —— 臂在正常运动，界面却显示「被中断」。v2 把它改成
# $ERR,<code>,<请求原文>，本模块按「回显 == 我发的」归属，别人发的自然不认。
#
# _proto_v2 是进程级的版本闩锁：
#   None = 还没见过带回显的 $ERR（对端可能是 v1 固件）
#   True = 已确认 v2，此后严格模式（裸 $ERR 一律不认，并按提示打一条日志）
# 🔴 为什么留 None 这一档：v1 固件回裸 $ERR，严格模式会把所有真实错误都变成
#    「应答超时」，排障方向直接被带偏（比误报更难查）。一旦见到 v2 就再也回不去，
#    所以升级过程中「先刷固件、后传脚本」或反过来都不会误伤。
_proto_v2 = None
_proto_notes = set()


def _note_once(key: str, msg: str) -> None:
    """同一类兼容性提示只打一次，避免 1 秒一条刷屏（服务端日志，不是页面）。"""
    if key in _proto_notes:
        return
    _proto_notes.add(key)
    print("[proto] " + msg)


def _norm_cmd(text: str) -> str:
    """命令文本归一：去掉所有空白、统一大写再比。

    $ERR 的回显是固件收到的原文；手工敲命令常带空格（`ARM, J, 1, 500`），
    逐字节比会假失败，所以两边都归一化后再逐字比较。
    """
    return re.sub(r"\s+", "", (text or "").upper())


def _is_reply_shape(line: str) -> bool:
    """这一行是不是「应答」的形态（v2 规则：链路上只允许 OK / ERR / EVT 三类行）。

    🔴 为什么必须有这道闸：_reply_matches 对「未登记命令」是宽松放行的，
    一条 `EVT,BUS,ST=…`（温度上报）、printf 的裸文本、或 boot banner 里被 `$` 重同步
    切出来的碎片，就会顶替成某条命令的应答。这与 `$ERR,4` 被误认是同一类错误 ——
    都属于「这一帧根本不是我等的答案」。
    """
    return line == "OK" or line.startswith("OK,") or line.startswith("ERR,")


def _reply_matches(line: str, payload: str) -> bool:
    """这一帧能不能算作 payload 的应答？

    🔴 规则：**回帧必须与发出它的命令对得上**，对不上的一律丢弃、继续等自己的。
      认错了就是假成功 —— 而假成功比超时危险得多（上层会继续抓取、继续下一步）。

    · 先判形态：只有 `OK…` / `ERR…` 是应答；`EVT,…`、裸文本一律不认（见 _is_reply_shape）。
    · `ERR,<code>,<请求原文>`（v2）：回显归一后必须**逐字等于**我发的 payload。
      这是「多控制源串扰」的根治手段：语音网关/串口助手/ESP32 那条 ERR,4 的回显
      是它们自己的命令，我这边自然认不上，不会把「臂正在运动」显示成「被中断」。
    · `ERR,<code>`（v1 旧固件）：只在还没见过 v2 时接受（否则所有错误变超时），
      见过 v2 之后一律不认并提示一次 —— 那说明是别的设备/旧进程发的。
    · `ARM,J,<轴>` / `ARM,JD,<轴>`：轴号必须一致（`OK,ARM,J,4,…` 不能当成 `ARM,J,5` 的答案）。
      拖动的回帧是 `OK,ARM,JD,<轴>,…`，第 9 个字符是 'D' —— 结构上就不可能被实名 `OK,ARM,J,<轴>`
      认领，哪怕它正好排在别人那条 `$ARM,J` 的回帧之前。轴号校验防的是「另一条轴的 J 回帧」。
    · 其余命令按 _OK_BY_PAYLOAD 查表（前缀 + 字段边界；值写 "OK" 表示只可能回裸 OK）。
      表里没有的命令（舵机直控、临时调试命令等）在「形态合法」的前提下放行，不给未知命令添堵。
      注意这条宽松规则能成立，靠的就是 v2 的形态闸：固件里所有应答都以 OK/ERR 开头。
      也正因此，固件里**不能再有** `WHEEL,…` / `ENC,…` / `ODOM,…` 这类裸首 token 的应答
      （v2 已统一成 `OK,WHEEL,…` / `OK,ENC,…` / `OK,ODOM,…`）—— 否则会被这道理闸整条丢掉。
    """
    global _proto_v2

    if not line:
        return False
    if not _is_reply_shape(line):
        return False

    if line.startswith("ERR,"):
        parts = line.split(",", 2)
        if len(parts) == 3 and parts[2] != "":
            _proto_v2 = True          # 见过带回显的 ERR：之后一直是严格模式
            return _norm_cmd(parts[2]) == _norm_cmd(payload)
        if _proto_v2 is True:
            # 严格模式下出现裸 ERR：不是本机 v2 固件回的（旧固件/别的控制源），不能认。
            _note_once("bare-err",
                       "收到不带命令回显的 $ERR（旧固件或其它控制源），已按 v2 规则忽略")
            return False
        _note_once("legacy",
                   "对端仍是 v1 回帧（$ERR 不带命令回显）：错误无法归属，"
                   "烧录 v2 固件并重启本服务后即根治")
        return True

    p = (payload or "").upper()
    mp = _REAL_JD_PAYLOAD_RE.match(p)
    if mp:
        return _starts_field(line, "OK,ARM,JD," + mp.group(1))
    mp = _REAL_J_PAYLOAD_RE.match(p)
    if mp:
        return _starts_field(line, "OK,ARM,J," + mp.group(1))
    for key, prefix in _OK_BY_PAYLOAD.items():
        if p == key or p.startswith(key + ","):
            for pre in prefix:
                # 值写 "OK" = 这条命令只可能出现**裸 OK**（不带数据段）：整行必须正好是 OK。
                # 不能写成 _starts_field(line,"OK") —— 那会把 "OK,POS,…" 也放进来。
                if pre == "OK":
                    if line == "OK":
                        return True
                elif _starts_field(line, pre):
                    return True
            return False
    return True


# $ERR,<code> → 「下一步查哪里」。存在的理由：以前所有失败都写「查供电」，可 4/5/7 都不是供电问题，
# 会把人往错方向带（尤其 5 = 过温保护，摸一下舵机就知道）。
_ERR_HINT = {
    "1": "帧/校验错：手工敲命令时字段写坏或带了空格（免校验写法不要带 *）",
    "2": "未知命令：命令字写错（ARM 只认 POS/J/JD/HOME/STOP/RESUME/READ/TEMP/VIN/RAW/CLRFAULT，"
         "PROTO 只认 NC/VER，另有 PING/LOG/STOP/CAR:…）",
    "3": "参数错：轴号/位置/ms 超范围（位置 0~1000、ms 1~60000）",
    "4": "被中断/忙：上一条运动还在跑（臂动作期间只放行 ARM,STOP / CAR / PING / STOP，"
         "其它命令直接回 4），或刚被 $ARM,STOP 急停打断 —— 等它收尾再发，不是故障",
    "5": "设备故障/过温锁停：摸舵机温度，降到 55℃ 以下再发 $ARM,CLRFAULT；读数落在轨道缺口也报 5",
    # 6 有两种完全不同的现场，混在一句话里会把人往错方向带（2026-11-28 实测踩到）：
    #   ① 读写都不通 → 电池没电 / DVG 没接 / 转接板没供电，整条总线死
    #   ② 写通读不通（臂真的动了、只是回读校验失败）→ 基本就是 STM32 的 RX 那根线
    #       （PB11 ← 转接板 RX，同名相接）没接实，别再让人去查电池（电池有电臂才动得起来）
    "6": "舵机总线无应答。先看是不是偶发：单次 6 多半是撞帧（轮询与运动命令挨太近），"
         "重发即好，连续多次才是真故障。写通读不通 → 查 STM32 PB11 ← 转接板 RX 这根收线"
         "（同名相接：PB10→板TX、PB11→板RX，绝不能交叉）；完全不动 → 查 11.2V 电池、"
         "转接板供电与 DVG 菊花链；再确认跳线在 A 位（UART 模式）。"
         "定位用 $ARM,RAW,<轴>（回 n= 字节数与十六进制原文，n=0 说明线上确实没数据）",
    "7": "舵机在线但位置没动：查堵转/夹爪卡住，或这一帧没进总线",
}


def _err_hint(resp: str) -> str:
    """把 $ERR,<code> 翻成「下一步查哪里」；不是错误帧就返回「未回 OK」。"""
    parts = (resp or "").split(",")
    if len(parts) < 2 or parts[0] != "ERR":
        return "未回 OK，原因不明"
    return _ERR_HINT.get(parts[1].strip(), "未知错误码 %s" % parts[1].strip())


_TGT_J_RE = re.compile(r"^ARM,(?:J|JD),(\d+),(\d+)")     # ARM,J/ARM,JD,<轴>,<位置>
_TGT_POS_RE = re.compile(r"^ARM,POS,([0-9,]+)")          # ARM,POS,p1..p6
_TGT_HOME_PREFIX = "ARM,HOME"                           # 回零位 = 各轴 POS_RANGES 的初始位


def _note_target(payload: str) -> None:
    """记下这条命令下发过的目标位置，供回读失败时兜底显示（见 _LAST_TARGET）。

    只认「会改变目标」的三种形态：ARM,J/ARM,JD（单轴）、ARM,POS（六轴）、ARM,HOME（零位）。
    其它命令（READ/TEMP/VIN/JD 之外）一个字节都不动这份缓存。
    """
    global _TARGET_TAG
    u = _norm_cmd(payload)

    m = _TGT_J_RE.match(u)
    if m:
        idx = int(m.group(1)) - 1
        if 0 <= idx < CHANNEL_COUNT:
            _LAST_TARGET[idx] = int(m.group(2))
            _TARGET_TAG = time.strftime("%H:%M:%S")
        return

    if u.startswith(_TGT_HOME_PREFIX):
        for i, r in enumerate(POS_RANGES):
            _LAST_TARGET[i] = r[2]
        _TARGET_TAG = time.strftime("%H:%M:%S")
        return

    m = _TGT_POS_RE.match(u)
    if m:
        try:
            vals = [int(x) for x in m.group(1).split(",")][:CHANNEL_COUNT]
        except ValueError:
            return
        if len(vals) == CHANNEL_COUNT:
            for i, v in enumerate(vals):
                _LAST_TARGET[i] = v
            _TARGET_TAG = time.strftime("%H:%M:%S")



# ---------------------------------------------------------------------------
# 串口封装（后台读取线程；拖动类 $ARM,JD 只写不等，避免被应答阻塞卡顿）
# ---------------------------------------------------------------------------
# 单行字节上限。正常协议帧最长约 40 字节（"OK,POS,475,514,..."），512 宽松到
# 不可能误伤；设上限只为防「噪声里一直没有换行符」时 line 无界增长吃内存。
_RX_LINE_MAX = 512


# ---------------------------------------------------------------------------
# 串口自动探测：让「这次枚举成 ttyUSB0、下次成 ttyUSB1」不再影响任何命令
# ---------------------------------------------------------------------------
# ① 用了什么语法：模块级常量 + 只读探测函数（os.listdir / open 读 sysfs）。
# ② 为什么这么设计：CH341 每次被 USB 复位都会重新枚举，内核分给它的 ttyUSB 编号
#    可能从 0 变成 1（本项目实测来回翻过）。但 /dev/serial/by-id/ 下的名字是按
#    芯片里的厂商串生成的，编号怎么变它都指向同一台设备 —— 所以优先用 by-id；
#    by-id 不存在时再退一步，按 USB 身份 1a86:7523 从 /sys 里把 CH341 认出来。
# ③ 不这么写会怎样：每换一次编号，所有 curl / 脚本里写死的 /dev/ttyUSB0 全失效，
#    现象是「串口打不开」或「命令发出去没反应」，每次都得先 ls 一遍再改命令。
SERIAL_AUTO = "auto"
_BY_ID_DIR = "/dev/serial/by-id"
_SYS_TTY_DIR = "/sys/class/tty"
_CH341_VID = "1a86"
_CH341_PID = "7523"


def detect_serial_port():
    """返回当前可用的串口路径；一个都找不到时返回 ""。

    Linux：① /dev/serial/by-id/usb-1a86*（稳定别名，首选）
           ② /sys 里 idVendor:idProduct = 1a86:7523 的 ttyUSBn
           ③ 兜底：任意一个 ttyUSBn
    Windows：serial.tools.list_ports 里 VID:PID 匹配 CH341 的 COMx
    """
    if os.name == "nt":
        try:
            from serial.tools import list_ports
        except Exception:
            return ""
        others = []
        for info in list_ports.comports():
            if info.vid == 0x1A86 and info.pid == 0x7523:
                return info.device
            if info.device:
                others.append(info.device)
        return others[0] if others else ""

    # ① 稳定别名。名字形如 usb-1a86_USB_Serial-if00-port0
    try:
        for name in sorted(os.listdir(_BY_ID_DIR)):
            if name.startswith("usb-" + _CH341_VID):
                return os.path.join(_BY_ID_DIR, name)
    except OSError:
        pass

    # ② 按 VID:PID 认设备。/sys/class/tty/ttyUSBn/device 指向 usb interface，
    #    往上一级（..）才是 usb device 目录，idVendor / idProduct 在那里。
    try:
        names = sorted(n for n in os.listdir(_SYS_TTY_DIR) if n.startswith("ttyUSB"))
    except OSError:
        names = []
    fallback = ""
    for name in names:
        dev_dir = os.path.join(_SYS_TTY_DIR, name, "device", "..")
        vid = pid = ""
        try:
            with open(dev_dir + "/idVendor") as f:
                vid = f.read().strip().lower()
            with open(dev_dir + "/idProduct") as f:
                pid = f.read().strip().lower()
        except OSError:
            pass
        if vid == _CH341_VID and pid == _CH341_PID:
            return "/dev/" + name
        if not fallback:
            fallback = "/dev/" + name
    return fallback


class _HostBusy(RuntimeError):
    """上一条命令还在等回帧（轮询类调用用 cmd(wait=…) 拿不到锁时抛它）。"""


class _CmdLockMixin:
    """三条链路（串口 / WiFi 客户端 / TCP server）共用的「同一时刻只让一条命令等应答」锁。

    🔴 为什么必须有：rxq 是所有请求共享的 FIFO，谁先醒谁 pop。前端每 1s 轮询 /api/state，
       若此刻正好有一条 $ARM,POS 在等回读验证（≈350ms），轮询线程会把 POS 那帧 pop 走
       （即便按 _reply_matches 认不上而丢弃，POS 也永远等不到自己的答案了）→ 假超时。
       概率 ≈ 命令时长 / 轮询周期，POS 约 1/3，属于「用一会儿就会遇到」。
       加锁后轮询要么排在后面读、要么（wait 到点）直接跳过，绝不抢走别人的回帧。
    """

    def _init_cmd_lock(self):
        self.cmd_lock = threading.Lock()
        self._proto_probed = False
        # 每条新链路都重新判一次对端固件版本（见 _proto_v2 的说明）：
        # 换板子/重烧旧固件后，如果还沿用上一条链路的「v2 已确认」，裸 $ERR 会被永久忽略，
        # 真实错误全变成「应答超时」—— 排障方向直接被带偏。重置只影响第一次回帧，代价为零。
        global _proto_v2
        _proto_v2 = None

    def cmd(self, payload, wait=None, timeout=None):
        """发命令并等应答。

        wait=None：一直排队 —— 人手点的命令必须真的发出去，不能因为轮询在跑就丢掉。
        wait=秒数：排队超过这个时间就抛 _HostBusy —— 轮询用：宁可这拍不读，
                   也不去抢一条正在验证的运动命令的回帧。
        timeout：本命令的应答上限，默认按 _cmd_timeout(payload) 算；
                 轮询会传更短的 0.3s（见 api_state），免得占着门让别人等。
        """
        if wait is None:
            self.cmd_lock.acquire()
        elif not self.cmd_lock.acquire(timeout=wait):
            raise _HostBusy("上一条命令还在等回帧（机械臂在动），本次不读位置")
        try:
            return self.send(payload, timeout=_cmd_timeout(payload) if timeout is None else timeout)
        finally:
            self.cmd_lock.release()

    # 注：没有 cmd_busy()（2026-12-02 删）。它只服务「拖动帧有人等回帧就不发」那套逻辑，
    # 而那条逻辑 2026-11-28 就已撤销（拖动改为一律 fire，见 api_cmd 的拖动分支），
    # 之后它再没有任何调用者。留着一个没人调的方法只会误导后来者。

    def cmd_urgent(self, payload):
        """急停专用：**不排 cmd_lock**，只把字节写出去，不等回帧。

        🔴 为什么必须绕开 cmd_lock：它是「同一时刻只让一条命令等应答」的锁，
           一条 $ARM,J,5,60000 正在等回帧时，STOP 会排在它后面几十秒 ——
           急停被自己的锁挡住，等于没有急停。
        🔴 为什么敢不等回帧：固件侧 arm_wait_job 每 20ms 泵一次收帧队列，STOP 会被
           立刻执行（最坏 ~20ms + 一帧停帧时间）。它回的 $OK,ARM,STOP 由「正在等回帧」
           那条命令的线程收到，_reply_matches 认不上会丢弃，不会污染任何结果。
           代价：这里只能保证「帧确实写进了串口」，不能保证「舵机已经停」——
           所以前端文案必须写成「已发送急停」，不能写成「已停止」。
        """
        self.fire(payload)

    def _probe_proto_version(self, timeout=0.5, fresh=False):
        """连上就问一句 $PROTO,VER，把「对端是 v1 还是 v2」在开机时定下来。

        🔴 为什么值得多发这一条：严格模式原本靠「首次见到带回显的 $ERR」触发，而错误
           本来就是偶发的 —— 在第一条错误出现之前，别源的一条裸 $ERR 仍可能被误认。
           探一次版本就把这个窗口清零：v2 立刻严格，v1 明确按 v1 兼容并提示升级。
           臂正忙时它回的是 $ERR,4,PROTO,VER —— 带回显本身就证明是 v2，一样定得下来。
        超时/链路没通不动闩锁：保持「未判定」，后续仍由首条 ERR 兜底。
        fresh=True：这条链路是刚建立的（TCP server 重连），先清掉上一条链路的判定再探。
        """
        global _proto_v2
        if fresh:
            _proto_v2 = None
            self._proto_probed = False
        if getattr(self, "_proto_probed", False):
            return
        self._proto_probed = True
        try:
            # 用 cmd()（走 cmd_lock）而不是 send()：探版本绝不能和用户的第一条命令
            # 同时读同一个 rxq —— 那会把对方刚到的回帧 pop 走（假超时）。
            resp = self.cmd("PROTO,VER", timeout=timeout)
        except Exception:
            return
        if resp.startswith("OK,PROTO,VER"):
            _proto_v2 = True
            print("[proto] 对端固件 = v2（$ERR 带回显，回帧按归属认领）")
            return
        if resp.startswith("ERR,"):
            # 分两种：带回显的（臂正忙被拒，ERR,4,PROTO,VER）本身就证明是 v2；
            # 裸的（ERR,2/ERR,4）说明是 v1 —— 两种都能在这一步定下来。
            if len(resp.split(",", 2)) == 3 and resp.split(",", 2)[2] != "":
                _proto_v2 = True
                print("[proto] 对端固件 = v2（臂忙时被拒，但 ERR 带回显）")
            else:
                _proto_v2 = False
                print("[proto] 对端固件 = v1（$ERR 不带回显）：多控制源时错误无法归属，"
                      "烧 v2 固件即根治")


class SerialHost(_CmdLockMixin):
    def __init__(self, port, baud=115200):
        self.port = port
        try:
            self.ser = serial.Serial(port, baud, timeout=0.2)
        except Exception as e:
            raise RuntimeError("无法打开串口 %s：%s" % (port, e))
        self._init_cmd_lock()      # 命令互斥锁：必须先于任何 cmd()/轮询
        self.wlock = threading.Lock()
        self.rlock = threading.Lock()
        self.rxq = []            # 后台线程解析出的完整应答行（FIFO）
        self._reader_alive = True
        # 非空 = 这条链路已经不可用，原因写在这里。send/fire 会据此显式报错。
        # 为什么必须有它：pyserial 不感知 USB 节点被删除，ser.is_open 仍返回 True、
        # write() 也不报错，数据全进废弃的 fd。没有这个标记时，上层只能看到
        # "命令发出去了、响应是空串"，会误判成 STM32 没应答（2026-11-10 实测踩到）。
        self._dead_reason = ""
        # 打开时记下「这个设备节点是谁」（inode + 创建时间）。为什么需要：CH341 被 USB
        # 复位/重新枚举后 /dev/ttyUSB0 会被销毁重建，而旧 fd 依旧 is_open=True、write()
        # 也不报错 —— 只有比对节点身份，才能识破「名字还叫 ttyUSB0、其实已经是另一个
        # 设备」这种假活（2026-11-11 实测：命令全进黑洞，接口却回 ok:true / resp:""）。
        self._dev_id = self._read_dev_id()
        self._reader = threading.Thread(target=self._rx_loop, daemon=True)
        self._reader.start()
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        try:
            self.send("LOG,0")   # 关闭周期遥测，保持 request-response 干净
        except Exception:
            pass
        self._probe_proto_version()   # 开机即定版本：v2 严格 / v1 兼容（见方法内说明）

    def _read_dev_id(self):
        """取设备节点的身份 (st_dev, st_ino, st_ctime)。

        不是设备文件 / 平台不支持（如 Windows 的 COM7）时返回 None，
        表示「本平台不做这项检测」，调用方按 False 处理。
        """
        try:
            st = os.stat(self.port)
            return (st.st_dev, st.st_ino, int(st.st_ctime))
        except OSError:
            return None

    def port_replaced(self):
        """True = 现在的设备节点已经不是打开时那一个（被重枚举，或被拔掉）。

        为什么要主动比对：USB 串口掉线后 read() 不抛异常，只会一直返回 b''（EOF 语义），
        所以「读线程还活着」完全不代表「链路还活着」—— 必须看节点本身还是不是原来那个。
        """
        if self._dev_id is None:
            return False          # 平台不支持检测（Windows COMx），不做判断
        now = self._read_dev_id()
        if now is None:
            return True           # 节点消失 = 设备已被拔掉
        return now != self._dev_id

    def _rx_loop(self):
        """后台不断收字节，按 \\r\\n 组装成行放入 rxq。"""
        line = bytearray()
        last_check = time.time()   # 节点身份巡检时间戳（循环里每秒体检一次）
        while self._reader_alive:
            try:
                ch = self.ser.read(1)
            except Exception as e:
                # 只有"非主动关闭"的异常才算链路故障。close() 会先把 _reader_alive
                # 置 False（此时 ser 可能已是 None），那种情况不该记成断开原因。
                if self._reader_alive:
                    self._dead_reason = "串口读取线程异常退出（%s）" % e
                break
            # 每秒体检一次「节点还是不是打开时那一个」：USB 复位/拔插后 read() 只会永远
            # 返回 b''（EOF 语义），不抛异常，光靠上面的 except 抓不到，链路会一直"假活"。
            if time.time() - last_check >= 1.0:
                last_check = time.time()
                if self.port_replaced():
                    self._dead_reason = ("串口设备节点已重建或消失（CH341 被 USB 复位/拔插？），"
                                         "底层链路已失效")
                    break
            if not ch:
                continue
            # ① 帧头重同步：一见到 "$" 就把之前攒下的残渣整个丢掉，从这一帧重新起算。
            # 为什么需要：printf 重定向到 huart1，与协议共用同一条链路，一旦混进一段
            # 没有换行符的裸文本（噪声、被截断的提示语），它就会和下一帧粘成一行；
            # 而下面要求「整行以 $ 开头」，于是那一帧被整条丢弃，上层只能看到
            # "600 ms 内未收到任何字节"。2026-11-12 实测：PING 正常、紧随其后的
            # $ARM,READ 偶发超时，原样重发即恢复 —— 就是这一帧被吃掉。
            # 安全性：协议里 "$" 只作帧头，载荷字符集是 A-Z/0-9/逗号/负号/点/冒号，
            # 不含 "$"，所以「见到 $ 就重来」不会切坏正常帧。
            if ch == b"$":
                line = bytearray(ch)
                continue
            if ch in (b"\r", b"\n"):
                if line:
                    s = bytes(line).decode("ascii", errors="replace").strip()
                    # 只收 "$" 开头的协议帧。printf 重定向到 huart1 与协议共用链路，
                    # 上电 banner / RC522·KEY0 提示 / 周期状态打印（非协议帧的裸文本）
                    # 及 ESP AT 回显都是裸文本；必须丢弃，否则 send() 会误取为应答导致解析失败。
                    if s.startswith("$"):
                        s = s[1:]                 # 去掉帧头 $
                        if "*" in s:
                            s = s.split("*")[0]   # 去掉 *CK 校验段
                        with self.rlock:
                            self.rxq.append(s)
                    line = bytearray()
                continue
            # ② 超长行一定不是协议帧：直接丢掉、等下一个 "$" 重新同步。
            # 不加这条，噪声持续没有换行符时 line 会一路涨下去（无界）。
            if len(line) >= _RX_LINE_MAX:
                line = bytearray()
                continue
            line += ch

    def close(self):
        self._reader_alive = False
        self._dead_reason = "串口已关闭"
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        finally:
            self.ser = None
            self._reader = None

    def _write(self, payload):
        # 链路已死就直接报错，别往废弃的 fd 里灌数据装成功 —— 详见 __init__ 里的注释。
        if self._dead_reason:
            raise RuntimeError("%s；请重新 POST /api/open 连串口" % self._dead_reason)
        if not self.ser or not self.ser.is_open:
            raise RuntimeError("串口已断开")
        # 写之前再确认一次节点身份：读线程可能还没来得及体检（最多晚 1 秒），
        # 这一句能保证「绝不把命令写进已经废弃的 fd」。
        if self.port_replaced():
            self._dead_reason = ("串口设备节点已重建或消失（CH341 被 USB 复位/拔插？），"
                                 "底层链路已失效")
            raise RuntimeError("%s；请重新 POST /api/open 连串口" % self._dead_reason)
        self.ser.write(make_frame(payload))

    def send(self, payload, timeout=0.6):
        """写帧并等待一条新应答（拖动类 $ARM,JD 走 fire 不读应答，其回帧会迟到）。"""
        with self.wlock:
            with self.rlock:
                self.rxq.clear()          # 丢弃「已到达」的历史残留
            self._write(payload)
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._dead_reason:
                # 等待期间读线程死了（USB 热拔/复位）：立刻报错。
                # 若继续等满 timeout，上层只会拿到空串，误判成"STM32 没应答"。
                raise RuntimeError("%s；请重新 POST /api/open 连串口" % self._dead_reason)
            with self.rlock:
                if self.rxq:
                    line = self.rxq.pop(0)
                    # 拖动是 fire-and-forget，它的 $OK,ARM,JD,… 可能正好排在本次应答之前；
                    # 不认领规则（命令原文/轴号/专属数据前缀）会把对不上的那帧丢掉，
                    # 不会把「别人那条 OK」当成自己的结果 —— 假成功比超时危险得多。
                    # 详见 _reply_matches。
                    if not _reply_matches(line, payload):
                        continue
                    return line
            time.sleep(0.005)
        # 超时不再返回空串：空串会被上层当成"STM32 没说话"而继续走成功分支，
        # 这正是 2026-11-11「ok:true + resp:''」假成功的来源。分不清就干脆报错。
        # 🔴 固件已改成「深度 4 队列 + 臂阻塞期间每 20ms 泵一次」：运动期间发来的普通命令
        #    会**直接回 $ERR,4（正在执行上一条）**，不再是「这一帧被丢掉、等到超时」。
        #    所以超时基本只剩链路和帧格式两类真原因，别再往「臂在动」上引（会误导去查供电）。
        raise RuntimeError("应答超时：%d ms 内未收到任何字节。可能是："
                           "①串口掉线（CH341 被 USB 复位/设备节点被重建）→ POST /api/open 重连；"
                           "②STM32 没在跑或串口方向不对 → 查 Type-C 供电、BOOT0、TX/RX 是否交叉接；"
                           "③帧没被判帧结束（免校验帧必须带换行）或校验码算错 → 试一条 "
                           "$PING\\r\\n 看有没有 $OK,PONG"
                           % int(timeout * 1000))

    def fire(self, payload):
        """只写不等应答：供 $ARM,JD 拖动用，绝不阻塞。"""
        with self.wlock:
            self._write(payload)


# ---------------------------------------------------------------------------
# WiFi TCP 封装（ESP-01S CIPSERVER，接口与 SerialHost 一致）
# 注意：ESP 非透传模式，STM32->手机 方向应答由 ESP 自动转发到 TCP 连接
# ---------------------------------------------------------------------------
class TcpHost(_CmdLockMixin):
    def __init__(self, host, port, timeout=0.2):
        self.addr = "%s:%d" % (host, port)
        self._init_cmd_lock()      # 命令互斥锁：必须先于任何 cmd()/轮询
        try:
            self.sock = socket.create_connection((host, port), timeout=3.0)
        except Exception as e:
            raise RuntimeError("无法连接 WiFi TCP %s：%s" % (self.addr, e))
        self.sock.settimeout(timeout)
        self.buf = b""
        self.wlock = threading.Lock()
        self.rlock = threading.Lock()
        self.rxq = []            # 后台线程解析出的完整应答行（FIFO）
        self._reader_alive = True
        self._reader = threading.Thread(target=self._rx_loop, daemon=True)
        self._reader.start()
        try:
            self.send("LOG,0")   # 关闭周期遥测，保持 request-response 干净
        except Exception:
            pass
        self._probe_proto_version()   # 开机即定版本：v2 严格 / v1 兼容

    def _rx_loop(self):
        """后台不断收字节，按 \\r\\n 组装成行放入 rxq。"""
        while self._reader_alive:
            try:
                data = self.sock.recv(256)
            except socket.timeout:
                continue
            except Exception:
                break
            if not data:
                continue
            self.buf += data
            while b"\n" in self.buf:
                line, _, self.buf = self.buf.partition(b"\n")
                s = line.decode("ascii", errors="replace").strip().strip("\r")
                # 只收 "$" 开头的协议帧。printf 重定向到 huart1 与协议共用链路，
                # 上电 banner / RC522·KEY0 提示 / 周期状态打印（非协议帧的裸文本）
                # 及 ESP AT 回显都是裸文本；必须丢弃，否则 send() 会误取为应答导致解析失败。
                if s.startswith("$"):
                    s = s[1:]                 # 去掉帧头 $
                    if "*" in s:
                        s = s.split("*")[0]   # 去掉 *CK 校验段
                    with self.rlock:
                        self.rxq.append(s)

    def close(self):
        self._reader_alive = False
        try:
            self.sock.close()
        except Exception:
            pass

    def _write(self, payload):
        if not self.sock:
            raise RuntimeError("连接已断开")
        self.sock.sendall(make_frame(payload))

    def send(self, payload, timeout=0.6):
        """写帧并等待一条新应答（拖动类 $ARM,JD 走 fire 不读应答，其回帧会迟到）。"""
        with self.wlock:
            with self.rlock:
                self.rxq.clear()
            self._write(payload)
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.rlock:
                if self.rxq:
                    line = self.rxq.pop(0)
                    if not _reply_matches(line, payload):
                        continue
                    return line
            time.sleep(0.005)
        # 与 SerialHost.send 同一约定：超时抛异常，绝不返回空串（空串 = 假成功）。
        # 固件运动期间会直接回 ERR,4（不再丢帧），所以超时基本只剩链路问题。
        raise RuntimeError("应答超时：%d ms 内未收到任何字节。可能是："
                           "①WiFi/ESP 链路断开；②STM32 没在跑；"
                           "③帧没带换行（免校验帧必须 \\r\\n 收尾）"
                           % int(timeout * 1000))

    def fire(self, payload):
        """只写不等应答：拖动每 45ms 一发，等应答会卡住跟手（回帧留给 send 剔除）。"""
        with self.wlock:
            self._write(payload)


class TcpServerHost(_CmdLockMixin):
    """电脑做 TCP server：监听端口，接受 ESP-01S 主动连入，接口与 SerialHost/TcpHost 一致。

    架构：ESP(AP 热点) --CIPSTART--> 本机 TCP server --透传--> UART 双向往来。
    透传模式下 ESP 会把 TCP 收到的字节原样发到 STM32，STM32 的应答原样回发 TCP。
    """

    def __init__(self, listen_port, timeout=1.0):
        self.addr = "0.0.0.0:%d" % listen_port
        self._init_cmd_lock()      # 命令互斥锁：必须先于任何 cmd()/轮询
        self._port = listen_port
        self._timeout = timeout      # 存成实例属性：_accept_loop 是另一个线程，取不到构造函数的局部参数
        self.sock = None
        self.buf = b""
        self.wlock = threading.Lock()
        self.rlock = threading.Lock()
        self.rxq = []            # 后台线程解析出的完整应答行（FIFO）
        self._reader_alive = False
        self._reader = None
        # 监听 socket 与 accept 线程：ESP 起来后会自动连入
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.settimeout(1.0)
        self.srv.bind(("0.0.0.0", listen_port))
        self.srv.listen(1)
        self._acc_alive = True
        self._acc = threading.Thread(target=self._accept_loop, daemon=True)
        self._acc.start()

    def _accept_loop(self):
        """后台接受 ESP 连入；连上后启动读线程，并把响应行放进 rxq。"""
        while self._acc_alive:
            try:
                conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            except Exception:
                break
            if not self._acc_alive:
                conn.close()
                break
            with self.wlock:
                if self.sock is not None:
                    try:
                        self.sock.close()
                    except Exception:
                        pass
                self.sock = conn
                self.sock.settimeout(self._timeout)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._reader_alive = True
            self._reader = threading.Thread(target=self._rx_loop, daemon=True)
            self._reader.start()
            # 链路刚建立：异步探一次协议版本（不阻塞 accept 线程，也不和下一次 accept 抢锁）
            threading.Thread(target=self._probe_proto_version,
                             kwargs={"fresh": True}, daemon=True).start()

    def _rx_loop(self):
        """后台不断收字节，按 \\r\\n 组装成行放入 rxq。"""
        while self._reader_alive:
            try:
                data = self.sock.recv(512)
            except socket.timeout:
                continue
            except Exception:
                break
            if not data:
                break
            self.buf += data
            while b"\n" in self.buf:
                line, _, self.buf = self.buf.partition(b"\n")
                s = line.decode("ascii", errors="replace").strip().strip("\r")
                # 只收 "$" 开头的协议帧。printf 重定向到 huart1 与协议共用链路，
                # 上电 banner / RC522·KEY0 提示 / 周期状态打印（非协议帧的裸文本）
                # 及 ESP AT 回显都是裸文本；必须丢弃，否则 send() 会误取为应答导致解析失败。
                if s.startswith("$"):
                    s = s[1:]                 # 去掉帧头 $
                    if "*" in s:
                        s = s.split("*")[0]   # 去掉 *CK 校验段
                    with self.rlock:
                        self.rxq.append(s)

    def _write(self, payload):
        if not self.sock:
            raise RuntimeError("无设备连入")
        self.sock.sendall(make_frame(payload))

    def send(self, payload, timeout=0.6):
        """写帧并等待一条**认得上**的应答（口径与 SerialHost.send 完全一致）。"""
        with self.wlock:
            with self.rlock:
                self.rxq.clear()
            self._write(payload)
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.rlock:
                if self.rxq:
                    line = self.rxq.pop(0)
                    if not _reply_matches(line, payload):
                        continue          # 迟到/别处产生的帧，不能当本命令的答案
                    return line
            time.sleep(0.005)
        # 与 SerialHost.send 同一约定：超时抛异常，绝不返回空串（空串 = 假成功）。
        # 固件运动期间会直接回 ERR,4（不再丢帧），所以超时基本只剩链路问题。
        raise RuntimeError("应答超时：%d ms 内未收到任何字节。可能是："
                           "①WiFi/ESP 链路断开；②STM32 没在跑；"
                           "③帧没带换行（免校验帧必须 \\r\\n 收尾）"
                           % int(timeout * 1000))

    def fire(self, payload):
        with self.wlock:
            self._write(payload)

    def close(self):
        self._acc_alive = False
        self._reader_alive = False
        try:
            self.srv.close()
        except Exception:
            pass
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
        self.sock = None


_HOST = None
_HOST_STATE = {"connected": False, "port": "", "error": ""}
_MODE = "serial"          # "serial" / "wifi" / "wifi_server"
_WIFI_ADDR = ""


def auto_reconnect():
    """串口链路已经死掉时，按自动探测重连一次；真的重连了才返回 True。

    为什么允许「自动」：CH341 被 USB 复位后 ttyUSB 编号会变，旧 fd 只会静默返回
    b''。设备全场只有一台，重连的目标没有任何歧义，让人再手打一次端口号毫无意义。
    为什么必须限定条件：只有「根本没连」或「读线程已判定链路失效（_dead_reason）」
    才重连。普通 600ms 应答超时可能只是 STM32 正在运动，乱重连会把命令打断。
    """
    global _HOST
    if _MODE != "serial":
        return False                      # WiFi 通道没有「节点重建」这回事
    if _HOST is not None:
        if not getattr(_HOST, "_dead_reason", ""):
            return False
        try:
            _HOST.close()
        except Exception:
            pass
        _HOST = None
    port = detect_serial_port()
    if not port:
        return False
    try:
        _HOST = SerialHost(port)
    except Exception as e:
        _HOST_STATE.update(connected=False, error=str(e))
        return False
    _HOST_STATE.update(connected=True, port=port, error="")
    return True


# 视频链路的全局配置（与串口链路完全隔离，改这些不会影响控制）
_CAM = None               # 本地摄像头推流器（仅 --camera 时创建）
_CAM_SRC = None           # 本地摄像头的设备号；预览关掉后靠它重新打开
_VIDEO_URL = ""           # 页面 <img> 实际用的地址："/video" 或外部 MJPEG 地址
_DETECTIONS_URL = ""      # 识别结果 JSON 地址；由本服务代理转发，避免浏览器跨域


class CameraStream:
    """本地摄像头 MJPEG 推流器（PC 阶段 --camera 用）。

    小白视角：摄像头每秒吐很多张「照片」，我们开一个后台线程不停地取最新一张、
    压成 JPEG 存起来；网页来要画面时，就把最新那张送出去。这样即使有 3 个浏览器
    同时看，也只开了一个摄像头（摄像头是独占设备，开两次会失败）。

    规范定义：线程间共享 self._jpeg 用 threading.Lock 做互斥（避免读线程读到写了一半
    的字节）；数据生产/消费解耦为「最新帧快照」模型，消费慢时自动丢旧帧，不堆积延迟。
    """

    def __init__(self, source, width=1920, height=1080, fps=15, out_width=960):
        if cv2 is None:
            raise RuntimeError("未安装 opencv-python，无法启用 --camera")
        self.source = int(source) if str(source).isdigit() else source
        self.width, self.height = width, height
        self.out_width = out_width          # 推流宽度：1080p 原始帧直接推会被 WiFi 拖垮
        self._lock = threading.Lock()
        self._jpeg = None
        self._alive = True
        self._period = 1.0 / max(1, fps)
        self.cap = None
        self._open()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _open(self):
        self.cap = cv2.VideoCapture(self.source)
        if not self.cap.isOpened():
            raise RuntimeError("打不开摄像头 %s（检查是否被别的程序占用）" % self.source)
        # UVC 必须显式要 MJPG：不指定时默认协商成 YUYV，1080p 带宽不够会掉到个位数帧率，
        # 有些机型干脆给黑帧。Gemini E 的 RGB 只支持 MJPG/YUYV，走 MJPG 才稳。
        try:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        except Exception:
            pass
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        # 打开成功 ≠ 能出帧。索引指错节点（元数据节点、或多出来的 interface）时
        # isOpened() 照样是 True，但 read() 永远 False，页面就成了「已启用却全黑」的假象。
        # 所以这里试读一帧，拿不到就当场失败，让启动日志说人话。
        # 🔴 必须给几次机会：UVC 刚 open 时首帧常常还没就绪，一次 read 失败就判死
        #    会把「只是慢了一拍」误报成「设备坏了」。
        ok = False
        for _try in range(6):
            ok, _frame = self.cap.read()
            if ok:
                break
            time.sleep(0.15)
        if not ok:
            self.cap.release()
            raise RuntimeError(
                "摄像头 %s 打开了但取不到画面（索引可能指到错误节点，"
                "先 `ls -l /dev/video*` 对照，彩色口两个节点通常都是 2bc5:055c）" % (self.source,))

    def _loop(self):
        while self._alive:
            try:
                ok, frame = self.cap.read()
            except Exception:
                break
            if not ok:
                time.sleep(0.1)      # 摄像头暂时没帧，别空转烧 CPU
                continue
            # 缩放：内参标定用的是 1920×1080，预览缩到 960 宽只影响观感，
            # 点选取点走的是 rect/naturalWidth 比例换算，不受缩放影响。
            if self.out_width and frame.shape[1] > self.out_width:
                hh = int(round(frame.shape[0] * self.out_width / frame.shape[1]))
                frame = cv2.resize(frame, (self.out_width, hh), interpolation=cv2.INTER_AREA)
            # 压缩成 JPEG：MJPEG 就是「一串连续的 JPEG 图片」，不需要视频编码器
            ret, buf = cv2.imencode(".jpg", frame,
                                    [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ret:
                with self._lock:
                    self._jpeg = buf.tobytes()
            time.sleep(self._period)

    def get_jpeg(self):
        with self._lock:
            return self._jpeg

    def stop(self):
        self._alive = False
        try:
            if self.cap:
                self.cap.release()
        except Exception:
            pass


class OrbbecStream(CameraStream):
    """奥比中光 Gemini E 一体化取流：**一条 pipeline 同时出彩色和已对齐深度**。

    为什么另起一个类而不是继续用 cv2.VideoCapture：
      · 设备有两个 USB 接口（2bc5:055c 走 UVC 出彩色、2bc5:065c 走厂商协议出深度）。
        两路同时开在 USB2.0 上会互相抢带宽，彩色掉帧、深度掉帧，而且两路不是同一时刻曝光，
        "点选看到的像素"和"深度那一帧"根本不是同一画面 —— 对抓取是硬伤。
      · 用 SDK 的 AlignFilter 做 D2C 对齐后，深度像素与彩色像素一一对应，
        点哪个像素就能读那个像素的真实距离，不再需要"抓取平面 z=2cm"这种假设。
      · 内参也不再靠 1920 那组除 3 推算：SDK 直接上报当前档位的内参。

    对外接口与 CameraStream 保持一致（get_jpeg / stop），另加 latest() 取深度与内参。
    """

    def __init__(self, width=640, height=360, fps=30, out_width=0):
        if cv2 is None:
            raise RuntimeError("未安装 opencv-python，无法推流")
        self.source = "orbbec"
        self.width, self.height = width, height
        self.out_width = out_width          # 640 已是原生档位，默认不缩放
        self._lock = threading.Lock()
        self._jpeg = None
        self._alive = True
        self._period = 1.0 / max(1, fps)
        self.cap = None
        self._dev = None
        self._depth = None                  # 最近一帧对齐后的深度（uint16 mm）
        self._k = None                      # 当前档位内参 dict
        self._t = 0.0
        self._open()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _open(self):
        sys.path.insert(0, "/opt/pyorbbecsdk/install/lib")
        try:
            import pyorbbecsdk as _ob
            # SDK 的 info/warning 会按帧率刷屏（Align 的 pFrame is nullptr 一秒几十条），
            # 一条常驻服务一天能写出几百 MB。只留 ERROR，出问题仍然看得见。
            for _fn in ("set_logger_level", "set_log_level", "set_logger_console_level"):
                _f = getattr(_ob, _fn, None)
                if _f:
                    try:
                        _f(_ob.OBLogLevel.ERROR)
                        break
                    except Exception:
                        continue
        except Exception:
            pass
        try:
            from orbbec.source import DepthCamera
        except Exception as e:
            raise RuntimeError("深度取流模块不可用（%s）：确认 /opt/pyorbbecsdk/install/lib 在 "
                               "PYTHONPATH 且 /root/kunpeng_vision/orbbec 存在" % e)
        self._dev = DepthCamera(color_w=self.width, color_h=self.height,
                                depth_w=self.width, depth_h=self.height, fps=int(1.0 / self._period))
        ok = False
        for _try in range(20):
            f = self._dev.read(drop_stale=2)
            if f.get("ok") and f.get("color_bgr") is not None and f.get("depth_mm") is not None:
                self._depth = f["depth_mm"]
                self._k = f["K"]
                ok = True
                break
            time.sleep(0.15)
        if not ok:
            raise RuntimeError("Gemini E 打开成功但取不到彩色+深度同帧（检查 USB 与 udev 规则）")

    def _loop(self):
        while self._alive:
            try:
                f = self._dev.read(drop_stale=1)
            except Exception:
                break
            if not f.get("ok"):
                time.sleep(0.05)
                continue
            frame = f["color_bgr"]
            if frame is None:
                continue
            if self.out_width and frame.shape[1] > self.out_width:
                hh = int(round(frame.shape[0] * self.out_width / frame.shape[1]))
                frame = cv2.resize(frame, (self.out_width, hh), interpolation=cv2.INTER_AREA)
            ret, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            with self._lock:
                if ret:
                    self._jpeg = buf.tobytes()
                self._depth = f["depth_mm"]
                self._k = f["K"]
                self._t = time.time()
            time.sleep(self._period * 0.5)

    def latest(self):
        """(depth_mm, K, 时间戳)。深度与彩色来自同一帧，点选时像素是对得上的。"""
        with self._lock:
            return self._depth, self._k, self._t

    def stop(self):
        self._alive = False
        try:
            if self._dev:
                self._dev.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Flask
# ---------------------------------------------------------------------------
app = Flask(__name__)


# ---------------------------------------------------------------------------
# 日志过滤：只挡「访问日志」，保留启动提示与错误日志
# ---------------------------------------------------------------------------
# 为什么不用 setLevel(logging.ERROR)（旧写法）：
#   大白话：level 是「把整个喇叭音量拧到只报错误」——Werkzeug 启动时那句
#          "Running on http://...:5000" 也是用普通音量喊的，会被一起按没声。
#          Filter 是「给喇叭加个筛子」，只漏掉带 " - - [" 的访问日志那类句子。
#   规范定义：logging.Logger.level 是该 logger 的全局阈值，低于它的记录会被
#          isEnabledFor() 判 False 丢弃；logging.Filter.filter() 按单条
#          LogRecord 的 getMessage() 返回 bool，粒度是消息级、不改变 level，
#          故启动 banner（INFO）、开发服务器 WARNING、真错误（ERROR）都保留。
class _NoAccessLog(logging.Filter):
    """前端 1s 轮询 /api/state + 拖动 45ms 节流发 $ARM,JD，会把终端刷满
    "POST /api/... 200"；这里只丢这一类访问日志，其余原样打印。"""

    def filter(self, record):
        # 访问日志形如：127.0.0.1 - - [06/Nov/2026 16:20:00] "GET /api/state HTTP/1.1" 200 -
        # 启动提示 / WARNING / ERROR / traceback 都不含这个特征串，会正常打印。
        return " - - [" not in record.getMessage()


# 模块导入时就挂上（用 WSGI 或测试导入也生效），不是只在 main() 里加。
logging.getLogger("werkzeug").addFilter(_NoAccessLog())

PAGE = r"""
<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>机械臂遥控</title>
<style>
  :root{--bg:#0b0f1a;--sur:#151b2e;--sur2:#1c2340;--line:#2a3352;--tx:#e9ecf7;--muted:#8a94b8;--ac:#ffa940;--ok:#35d07f;--bad:#ff6262;--info:#7fd3ff;}
  *{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;}
  body{background:var(--bg);color:var(--tx);font-family:-apple-system,"PingFang SC",Roboto,"Microsoft YaHei",sans-serif;padding:0 0 28px;}
  button,input,select{font-family:inherit;}
  .topbar{position:sticky;top:0;z-index:20;display:flex;align-items:center;gap:9px;flex-wrap:wrap;padding:10px 16px;background:#111726;border-bottom:1px solid var(--line);}
  .brand{font-size:15px;font-weight:600;display:flex;align-items:center;gap:8px;}
  .dot{width:9px;height:9px;border-radius:50%;background:#555;display:inline-block;flex:none;}
  .dot.on{background:var(--ok);}
  .pill{font-size:11px;padding:3px 9px;border-radius:20px;background:#1d2b45;color:var(--info);white-space:nowrap;}
  .pill.warn{background:#3a2a18;color:#ffc37a;}
  .spacer{flex:1;}
  .clk{font-family:ui-monospace,Menlo,monospace;font-size:12px;color:var(--muted);}
  .wrap{max-width:1520px;margin:0 auto;padding:14px 16px;}
  .grid{display:grid;grid-template-columns:minmax(0,1.35fr) minmax(0,1fr);gap:14px;align-items:start;}
  @media(max-width:980px){.grid{grid-template-columns:1fr;}}
  .panel{background:var(--sur);border:1px solid var(--line);border-radius:12px;padding:12px;margin-bottom:14px;}
  .panel h2{font-size:12px;color:var(--muted);letter-spacing:.5px;margin-bottom:10px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;}
  .tip{font-size:11px;color:#6f7aa0;font-weight:400;letter-spacing:0;}
  .row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;}
  input[type=text],select{background:#0e1424;border:1px solid var(--line);color:var(--tx);border-radius:8px;padding:9px 10px;font-size:13px;flex:1;min-width:110px;}
  button{background:#232c4d;color:var(--tx);border:1px solid #33406b;border-radius:9px;padding:9px 12px;font-size:13px;font-weight:500;cursor:pointer;min-height:38px;flex:1;}
  button:active{filter:brightness(1.25);transform:scale(.98);}
  button.sm{min-height:32px;padding:6px 9px;font-size:12px;flex:none;}
  .ac{background:var(--ac);color:#111;border-color:var(--ac);}
  .ok{background:#1d4a2e;color:#b6ffcf;border-color:#2c6b44;}
  .bad{background:#4a1d1d;color:#ffb8b8;border-color:#7a3030;}
  .g{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px;}
  /* 标定预设：整块常驻，不折叠。列表用滚动区限高，组多了也不把页面撑长。 */
  .pbox{margin-top:10px;padding-top:9px;border-top:1px dashed var(--line);}
  .pbox .ph{font-size:12px;color:var(--muted);}
  .vwrap{position:relative;aspect-ratio:16/9;background:#070b14;border:1px solid var(--line);border-radius:10px;overflow:hidden;display:flex;align-items:center;justify-content:center;}
  .vwrap img{width:100%;height:100%;object-fit:fill;display:block;}
  .vph{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:8px;color:var(--muted);font-size:13px;text-align:center;padding:20px;}
  .vph .ic{width:46px;height:34px;border:2px solid #3a456b;border-radius:6px;position:relative;}
  .vph .ic::after{content:"";position:absolute;width:12px;height:12px;border:2px solid #3a456b;border-radius:50%;left:15px;top:9px;}
  .overlay{position:absolute;inset:0;pointer-events:none;}
  .dbox{position:absolute;border:2px solid var(--ac);border-radius:3px;}
  .dbox b{position:absolute;top:-19px;left:-2px;background:var(--ac);color:#111;font-size:11px;font-weight:500;padding:1px 5px;border-radius:3px;white-space:nowrap;}
  .cross{position:absolute;background:#ffffff33;pointer-events:none;}
  .vwrap.pickable img{cursor:crosshair;}
  .pick{position:absolute;width:14px;height:14px;border:2px solid var(--ok);border-radius:50%;transform:translate(-50%,-50%);box-shadow:0 0 0 1px #0009;pointer-events:none;display:none;}
  .badge{position:absolute;top:8px;left:8px;font-size:11px;padding:3px 9px;border-radius:20px;background:#3a1d1d;color:#ffb0b0;}
  .badge.live{background:#12402a;color:#8ff0bd;}
  .vmeta{position:absolute;right:8px;bottom:8px;font-size:11px;color:#c3cbe8;background:#0009;padding:2px 7px;border-radius:4px;}
  .vtools{display:flex;gap:6px;align-items:center;flex-wrap:wrap;margin-top:9px;}
  .vtools input{flex:1;min-width:180px;font-family:ui-monospace,Menlo,monospace;font-size:11px;}
  .chips{display:flex;gap:6px;flex-wrap:wrap;margin-top:9px;min-height:24px;}
  .chip{font-size:11px;padding:3px 9px;border-radius:20px;background:#1d2b45;color:var(--info);}
  .chip.hot{background:#3a2a18;color:#ffc37a;}
  .jcard{background:var(--sur2);border:1px solid var(--line);border-radius:9px;padding:9px 11px;margin-bottom:8px;}
  .jtop{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:4px;}
  .jname{font-size:13px;font-weight:600;}
  .jlim{font-size:11px;color:var(--muted);}
  .jval{font-family:ui-monospace,Menlo,monospace;font-size:16px;color:var(--ac);}
  /* 每轴温度/电压状态：颜色直接对固件的温度档位（70/75/80），不用人去记阈值 */
  .jstat{font-size:11px;font-family:ui-monospace,Menlo,monospace;color:var(--muted);
         margin-bottom:6px;font-variant-numeric:tabular-nums;}
  .jstat.t-ok{color:#5fd08a;}
  .jstat.t-warn{color:#e0c24a;}
  .jstat.t-hot{color:#e08a3c;}
  .jstat.t-lock{color:#e2574c;font-weight:700;}
  input[type=range]{width:100%;accent-color:var(--ac);height:22px;}
  .jbtns{display:flex;gap:6px;margin-top:2px;}
  .jbtns button{min-height:30px;padding:4px 8px;font-size:12px;}
  .metrics{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;margin-bottom:14px;}
  @media(max-width:640px){.metrics{grid-template-columns:repeat(2,minmax(0,1fr));}.g{grid-template-columns:repeat(2,minmax(0,1fr));}}
  .metric{background:var(--sur);border:1px solid var(--line);border-radius:10px;padding:10px 12px;}
  .metric .lb{font-size:11px;color:var(--muted);margin-bottom:4px;}
  .metric .vl{font-size:21px;font-weight:600;font-family:ui-monospace,Menlo,monospace;}
  .estop{background:#4a1717;border:1px solid #a33838;color:#ffd0d0;border-radius:10px;min-height:100%;font-size:14px;font-weight:600;letter-spacing:1px;}
  .estop:active{background:#6b1f1f;}
  .logbox summary{cursor:pointer;font-size:12px;color:var(--muted);letter-spacing:.5px;list-style:none;}
  .logbox summary::before{content:"▸ ";color:var(--ac);}
  .logbox[open] summary::before{content:"▾ ";}
  #log{font-family:ui-monospace,Menlo,monospace;font-size:11px;line-height:1.6;white-space:pre-wrap;word-break:break-all;background:#080c17;border-radius:8px;padding:10px;max-height:190px;overflow:auto;margin-top:10px;color:#a9c6e8;}
  /* 手输命令条：日志面板原来只读，标定时要反复摆姿态，必须能直接敲 $ARM,POS */
  .cmdbar{display:flex;gap:8px;margin-top:10px;}
  .cmdbar input{flex:1;min-width:0;background:#0e1730;color:var(--tx);border:1px solid #2a3558;border-radius:9px;padding:9px 12px;font-size:13px;font-family:ui-monospace,Menlo,monospace;}
  .cmdbar button{flex:none;padding:9px 16px;min-height:38px;}
</style>
</head>
<body>

<div class="topbar">
  <span class="dot on" id="led"></span>
  <span class="brand">鲲鹏机械臂控制台</span>
  <span class="pill" id="pillChan">串口 {{port}}</span>
  <span class="pill warn" id="sub">未连接</span>
  <span class="pill" id="pillMode">指令态</span>
  <span class="pill" id="pillCam">视频 未接入</span>
  <span class="spacer"></span>
  <span class="clk" id="clock">--:--:--</span>
</div>

<div class="wrap">
<div class="grid">

  <div>
    <section class="panel">
      <h2><span>眼在手相机 · Orbbec Gemini E</span><span class="tip">MJPEG 实时流 · 检测框由识别服务叠加</span></h2>
      <div class="vwrap" id="vwrap">
        <img id="camImg" alt="摄像头实时画面">
        <div class="vph" id="camPh">
          <div class="ic"></div>
          <div>摄像头未接入</div>
          <div style="font-size:11px;color:#6f7aa0">本地：加 --camera &lt;索引或 by-id 路径&gt; ｜ 外部流：加 --video-url</div>
        </div>
        <div class="cross" style="left:50%;top:0;bottom:0;width:1px"></div>
        <div class="cross" style="top:50%;left:0;right:0;height:1px"></div>
        <div class="overlay" id="overlay"></div>
        <div class="pick" id="pickMark"></div>
        <div class="badge" id="camBadge">OFFLINE</div>
        <div class="vmeta" id="vsize">--</div>
      </div>
      <div class="vtools">
        <button class="sm" onclick="shot()">截图</button>
        <button class="sm" onclick="fullscreen()">全屏</button>
        <button class="sm" id="btnOverlay" onclick="toggleOverlay()">叠加：开</button>
        <button class="sm" id="btnCamPrev" title="UVC 摄像头一次只能被一个进程占用；标定脚本 collect 跑之前必须先关掉预览" onclick="toggleCamPrev()">预览：开</button>
        <input type="text" id="streamUrl" placeholder="视频流地址，改完回车生效">
      </div>
      <div class="chips" id="detChips"><span class="chip">检测服务未配置</span></div>
    </section>

    <section class="panel">
      <h2><span>眼在手 · 点选抓取</span><span class="tip">深度定 3D · 手眼 X · 闭环下发</span></h2>
      <div class="row">
        <label style="font-size:12px;display:flex;align-items:center;gap:6px;flex:none;color:#c3cbe8">
          <input type="checkbox" id="ikPickOn" style="flex:none;width:auto"> 允许点击画面取点
        </label>
        <span class="pill warn" id="ikState">检测中…</span>
      </div>
      <div style="font-size:11px;color:#ffc37a;margin-top:8px;line-height:1.6">
        ⚠ 点击点用<b>该像素的实测深度</b>定 3D，再经手眼矩阵 X 变换到基座系求逆解；
        取不到深度会直接拒绝，<b>不再用平面假设</b>。确认下发是六路关节空间闭环（回读补偿），
        舵机会同时运动，请先确认臂周围无人、无障碍物。
      </div>
      <div class="row" style="margin-top:8px">
        <button class="sm" id="btnIkDry" onclick="ikSolve(false)" disabled>① 试算（不动臂）</button>
        <button class="sm ac" id="btnIkApply" onclick="ikSolve(true)" disabled>② 确认下发</button>
        <button class="sm" onclick="ikClear()">清除取点</button>
      </div>
      <div id="ikOut" style="font-family:ui-monospace,Menlo,monospace;font-size:11px;line-height:1.7;color:#a9c6e8;margin-top:9px;white-space:pre-wrap">(未取点)</div>
      <div class="pbox">
        <div class="ph">观察位（J2 后仰 + J3 前伸 + J4 前倾 + 夹爪半张）</div>
        <div class="tip" style="margin-top:8px;line-height:1.6">
          目标 <b>[475,620,430,104,470,360]</b>；实测 tilt <b>34.08°</b>，爪尖 (−0.79, 6.95, 17.42)cm。
          J3 角 −8.40°，重力力臂 L2·|sin(−8.40°)| = 1.90cm；J4 力臂上界 L3·sin34.08° = 9.59cm，
          比 45° 的 12.09cm 小 20.7%。1920 实拍 40/40 角点、四边最小余量 221px、重投影 0.17px。
          相机标称视野 83.5°×53.3°（由 1920×1080 内参算出）；改任一关节后必须重跑
          <code>handeye_collect.py --verify-only</code>，不能按旧 45° 的余量推算。
        </div>
        <div class="row" style="margin-top:8px">
          <button class="sm ac" onclick="goObserve()">回到观察位</button>
          <span class="tip" id="obsTip"></span>
        </div>
      </div>
    </section>

  </div>

  <div>
    <section class="panel">
      <h2><span>连接</span><span class="tip">串口被串口助手占用时会报「拒绝访问」</span></h2>
      {% if mode == 'wifi' %}
      <div class="row">
        <div style="flex:1;font-size:12px;color:#aab0d8">WiFi TCP：{{wifi_addr}}<br><span style="font-size:11px">手机/电脑需连接 ESP 自建热点</span></div>
        <button class="ac" id="btnConn" onclick="toggleConn()">连接</button>
      </div>
      {% elif mode == 'wifi_server' %}
      <div class="row">
        <div style="flex:1;font-size:12px;color:#aab0d8">TCP server：{{wifi_addr}}<br><span style="font-size:11px">ESP 上电后会自动连入本电脑，点「连接」接管通道</span></div>
        <button class="ac" id="btnConn" onclick="toggleConn()">连接</button>
      </div>
      {% else %}
      <div class="row">
        <input type="text" id="port" placeholder="/dev/ttyUSB0 或 COM7" value="{{port}}">
        <button class="ac" id="btnConn" onclick="toggleConn()">连接</button>
      </div>
      {% endif %}
      <div class="row" style="margin-top:8px">
        <button onclick="api('PING')">PING</button>
        <button onclick="api('ARM,READ')">读位置</button>
        <button onclick="api('ARM,HOME')">回零位</button>
      </div>
    </section>

    <section class="panel">
      <h2><span>关节控制 · 6 路</span><span class="tip" id="posTip">实际值 1s 回填，滑杆即真实位置</span></h2>
      {% for i in range(6) %}
      <div class="jcard" data-i="{{i}}">
        <div class="jtop">
          <span class="jname">{{names[i]}} <span class="jlim">{{mins[i]}} ~ {{maxs[i]}}</span></span>
          <span class="jval" id="v{{i}}">{{inits[i]}}</span>
        </div>
        <div class="jstat" id="st{{i}}">温度 -- · -- V</div>
        <input type="range" id="s{{i}}" min="{{mins[i]}}" max="{{maxs[i]}}" value="{{inits[i]}}"
               data-init="{{inits[i]}}"
               oninput="drag({{i}}, this)"
               onchange="endDrag({{i}}, this)">
        <div class="jbtns">
          <button onclick="step({{i}},-20)">−20</button>
          <button onclick="step({{i}},20)">+20</button>
          <button onclick="goInit({{i}})">初始位</button>
        </div>
      </div>
      {% endfor %}
    </section>

    <section class="panel">
      <h2><span>夹爪 / 运动 / 示教</span></h2>
      <div class="g">
        <button onclick="apiRaw('ARM,J,6,300')">夹爪张开 300</button>
        <button onclick="apiRaw('ARM,J,6,681')">夹爪闭合 681</button>
        <button class="ok" onclick="autoInit()">六轴回零位</button>
        <button onclick="api('ARM,STOP')" title="运动中也能停：固件在臂动作期间每 20ms 泵一次队列，收到 STOP 后 ~20ms 内下发六轴停帧（这一条不等回帧，要确认请再发一次）">停止</button>
        <button onclick="resumeArm()" title="从当前位置重新规划轨迹，走回最近一次六轴 POS/HOME 的目标。不是「续走」被打断的那条轨迹（那条已随 STOP 作废）；上电后没发过 POS/HOME 则不动，回 OK,ARM,RESUME,0">回到上次目标</button>
      </div>
    </section>
  </div>

</div>

<div class="metrics">
  <div class="metric"><div class="lb">目标 / 实际最大偏差</div><div class="vl" id="mDev">0 单位</div></div>
  <div class="metric"><div class="lb">识别帧率</div><div class="vl" id="mFps">-- fps</div></div>
  <div class="metric"><div class="lb">当前目标</div><div class="vl" id="mTarget" style="color:var(--ok)">—</div></div>
  <div class="metric" style="padding:0;border:none;background:none">
    <button class="estop" title="底盘立即停 + 机械臂急停帧（不排命令锁、不等回帧；固件在臂动作期间每 20ms 泵一次队列）" onclick="api('STOP'); api('ARM,STOP')">紧急停止<br>底盘+机械臂</button>
  </div>
</div>

<details class="panel logbox" open>
  <summary>运行日志</summary>
  <div id="log">(空)</div>
  <div class="cmdbar">
    <input type="text" id="cmdIn" placeholder="手输命令（不加 $），如 ARM,POS,475,514,289,677,465,681,2000">
    <button onclick="sendCmdIn()">发送</button>
  </div>
</details>

</div>

<script>
let connected=false;
function tag(name,val){var e=document.getElementById(name);if(e)e.textContent=val;}

function led(c){var e=document.getElementById('led');e.className='dot'+(c?' on':'');}

function setConn(on,msg){
  connected=on;
  led(on);
  tag('sub',msg);
  // 按钮永远只做「重连/探活」，不再变成「断开」——
  // 误触断开会把已连好的链路拆掉，之后怎么看都像故障（2026-11-28 修正）
  tag('btnConn','重连');
  document.getElementById('btnConn').classList.toggle('ac',!on);
}

async function post(url,body){
  try{
    const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})});
    return await r.json();
  }catch(e){ log('⚠ 网络错误：'+e); return null; }
}

function log(s){
  const box=document.getElementById('log');
  const t='['+new Date().toLocaleTimeString()+'] '+s+"\n";
  box.textContent=t+box.textContent;
  if(box.scrollHeight>box.clientHeight*2)box.textContent=box.textContent.slice(0,4000);
}

async function doCmd(payload, opts){
  // 拖动是 45ms 一发、fire 不等应答：照常打日志会把日志区刷爆（每秒十几条空 resp），
  // 反而看不到真正重要的错误。所以拖动静默，但**失败照样报**。
  const quiet = !!(opts && opts.drag);
  if(!quiet) log('>> '+payload);
  const r=await post('/api/cmd', Object.assign({payload:payload}, opts||{}));
  if(!r) return;
  // 急停走「不等回帧」路径：resp 是空的，真正要说的话在 r.note 里（别把空 resp 当日志内容）
  if(r.ok){
    // $ERR 也是 ok:true（帧确实发出去、也收到了应答），但它不是成功。日志必须标成失败，
    // 否则「<< ERR,4,ARM,POS,…”混在一串 << OK 里，看不出这一步其实没执行。
    // v2 的 ERR 带命令回显（ERR,4,<我发的原文>），一眼能对上是谁的命令出错。
    if(r.resp && r.resp.indexOf('ERR,')===0){
      if(!quiet) log('✗ $'+r.resp+(r.hint?('  → '+r.hint):''));
      return r.resp;
    }
    if(!quiet) log('<< '+(r.resp||r.note||''));
    return r.resp;
  }
  else { log('✗ '+r.error); return null; }
}
function api(payload){ doCmd(payload); }
function apiRaw(payload){ doCmd(payload); }

// 「回到上次目标」：$ARM,RESUME 现在是一条**整段流式轨迹**（从当前位置重新规划，走回上次 POS/HOME 的目标），
// 固件阻塞到走完才回帧，所以要 await，不能像急停那样发完就不管（否则等待口径与日志都对不上）。
// 回 `OK,ARM,RESUME,0` = 上电后还没发过 POS/HOME，没有目标可回 —— 这一句必须说破：
// 旧固件对这个场景回的就是一句 OK，臂一步没动却显示成功（2026-12-01 更正，见 docs 第十一节 7）。
async function resumeArm(){
  const r=await doCmd('ARM,RESUME');
  if(r==='OK,ARM,RESUME,0') log('⚠ 没有可恢复的目标：上电后还没发过 POS/HOME（单轴点动不算）');
}

// 拖动实时跟随：45ms 一帧，**只发目标**，插补在固件里（2026-12-02 改成跟随模式）。
// dragAt[i] 记「这路滑杆最后一次被拖的时间」，给下面 syncPulses() 判断要不要跳过回填。
//
// 🔴 为什么不能像以前那样「每 60ms 发一段 60ms 的运动」：
//    那样每一帧都是一次完整的起停 —— 0 加速到 400 单位/s 再刹到 0，一秒 16.7 次；
//    而实际周期 = 60ms + HTTP/串口往返，舵机 60ms 就到了、然后站着等下一帧，
//    每次静止负载都顺着 15 单位齿隙落一下、下一段再撞过去（肉眼就是抖）。
//    这活必须由固件按固定节拍做：$ARM,JD 只登记目标，固件 20ms 一帧、限速 400 单位/s
//    连续逼近，每帧 time = 帧周期，速度不归零 —— 和已经验证不抖的 $ARM,POS 同一条路径。
//    网页发多快只影响「目标新不新」，不影响顺不顺。
//
// 松手：只补发一次最终值，剩下的距离固件自己走完（静默 250ms 且到位才退出跟随）。
const dragTimers={}, dragBusy={}, dragNext={}, dragAt={}, lastSent={};
function sendDrag(i,v){
  if(lastSent[i]===v) return;      // 同一个值不重复发（oninput 偶发重复、松手补发会撞上）
  lastSent[i]=v;
  dragNext[i]=null;
  doCmd('ARM,JD,'+(i+1)+','+v, {drag:true});
}
function drag(i,el){
  tag('v'+i, el.value);
  dragNext[i]=el.value;            // 记住最新目标
  dragAt[i]=Date.now();            // 正在拖：1s 状态回填先别覆盖这路
  if(dragBusy[i]) return;          // 上一个 45ms 窗口还没到
  dragBusy[i]=true;
  sendDrag(i, dragNext[i]);
  dragTimers[i]=setTimeout(()=>{   // 窗口结束：放行下一次，并补发遗漏的最新值
    dragBusy[i]=false;
    if(dragNext[i]!=null) sendDrag(i, dragNext[i]);
  }, 45);
}

const DRAG_HOLD_MS = 800;         // 拖动结束后这段时间内，1s 回填先绕开这路

// ⚠️ 这里以前是 bug 高发点：原来 onchange 里只写 clearTimeout(dragTimers[i])，
//    而 dragBusy[i] 只有在定时器回调里才会被置回 false。定时器一被清掉，
//    这把锁就永远卡在 true，之后所有拖动都被 drag() 开头的 return 吞掉，
//    表现为「滑杆有时候拖不动」，且必须刷新页面才恢复（短拖最容易命中）。
//    规范说法：取消定时器时必须补偿性复位它负责的状态标志，避免状态标志泄漏。
function endDrag(i,el){
  clearTimeout(dragTimers[i]);
  dragTimers[i]=null;
  dragBusy[i]=false;
  dragNext[i]=null;
  dragAt[i]=Date.now();
  sendDrag(i, +el.value);          // 补发最终值：最后一个窗口里被节流吞掉的那一帧
}

// 读实际位置回填界面（HOME/$ARM 后滑杆位置与实际一致）
let lastPollErr='';   // 上次轮询失败的原因：只在「原因变了」时写日志，避免 1 秒一条刷屏
let pollFailN=0;      // 连续回读失败次数：偶发一次（撞运动命令/单帧丢字节）不该弹出吓人的排障提示

// 滑杆右上角那行说明的文案切换：真实回读 / 目标兜底，一眼能分清，绝不混淆
function setPosTip(estimated, tag){
  const e=document.getElementById('posTip');
  if(!e) return;
  e.textContent = estimated
    ? ('目标值（未回读）'+(tag?(' · '+tag):''))
    : '实际值 1s 回填，滑杆即真实位置';
  e.style.color = estimated ? '#f0a020' : '';
}

// 把 6 路位置写进滑杆（回读成功与目标兜底共用，避免两份逻辑跑偏）
function fillPulses(positions){
  for(let i=0;i<6;i++){
    const s=document.getElementById('s'+i);
    if(!s) continue;
    // 刚拖过这路就先别覆盖：$ARM,READ 回的是运动过程中的中间值，
    // 强行写回会把滑块拉回去，看起来像「拖不动 / 弹回去」。
    if(dragAt[i] && Date.now()-dragAt[i] < DRAG_HOLD_MS) continue;
    s.value=String(positions[i]);
    tag('v'+i, positions[i]);
  }
}

async function syncPulses(){
  // 🔴 拖动中（含松手后 DRAG_HOLD_MS 内）整条轮询先停（2026-12-02）：
  //    /api/state 会发 $ARM,READ，六个舵机轮流回话要占 15~30ms 总线，正好插进固件
  //    20ms 的跟随帧之间 → 每秒一次「顿一下」，肉眼就是残余抖动。
  //    拖动时滑杆归用户、本就不需要回填；停这一两拍，松手 0.8s 后自动恢复。
  const now0=Date.now();
  for(let i=0;i<6;i++){ if(dragAt[i] && now0-dragAt[i] < DRAG_HOLD_MS) return; }
  // 🔴 不再用 `if(!connected) return` 把轮询掐掉（2026-11-28 修正）：
  //    后端启动即连串口，前端却要等用户点按钮才置 connected —— 结果页面明明能控制、
  //    状态灯却一直红着、滑杆永远停在 HTML 默认值（J1 显示 10 就是这么来的）。
  //    改成「永远轮询，由结果反过来纠正状态灯」，界面就始终等于真机。
  const r=await post('/api/state');
  if(r&&r.ok&&Array.isArray(r.positions)&&r.positions.length===6){
    lastPollErr=''; pollFailN=0;
    // 链路活着 → 状态灯跟着亮（哪怕用户从没点过「连接」）
    if(!connected) setConn(true,'已连接：'+(CFG.port||'串口'));
    setPosTip(false);
    fillPulses(r.positions);
  } else if(r&&r.estimated&&Array.isArray(r.positions)&&r.positions.length===6){
    // 回读失败、但后端给了目标缓存（典型 ERR,6 舵机总线读不通、写却通）：
    // 滑杆照样回填，只是把说明改成「目标值（未回读）」—— 界面不失联，也不冒充实测。
    if(!connected) setConn(true,'已连接：'+(CFG.port||'串口'));
    setPosTip(true, r.target_tag||'');
    fillPulses(r.positions);
    const msg=String(r.error||'');
    // 🔴 偶发一次不算故障：轮询和运动命令撞车、单帧丢个字节都会偶尔触发一次。
    //    连续 3 次（约 3 秒）才当作真的回读故障写日志，免得 1 秒一条吓人提示。
    pollFailN++;
    if(pollFailN>=3 && msg!==lastPollErr){ lastPollErr=msg; log('⚠ 位置回读失败（滑杆先显示目标值）。'
      +'注意：固件对「已判离线」的轴会直接拒掉拖动帧（$ARM,JD 回 ERR,6），'
      +'所以回读没恢复前，拖滑杆不会跟手（JD 对离线轴回 ERR,6，一帧都不发）—— 先查 STM32 PB11 ← 转接板 RX 这根收线。'); }
  } else if(r&&r.ok===false){
    // busy=true：后端在给一条正在等回帧的运动命令让路（正常现象，不是链路故障）——不写日志
    if(r.busy) return;
    // 🔴 必须区分两种失败，否则「舵机总线坏了」会被误显示成「串口断开」：
    //    ① error 来自 $ARM,READ 的 $ERR（说明帧发出去、STM32 也回话了）→ 链路是通的，
    //       状态灯保持亮，只把错误打进日志；
    //    ② error 是「未连接 / 串口已断开 / 节点已重建」→ 这才是真断链，状态灯转红。
    const msg=String(r.error||'');
    const linkDead = (!r.ok && (msg.indexOf('未连接')>=0 || msg.indexOf('串口已断开')>=0
                                || msg.indexOf('设备节点已重建')>=0 || msg.indexOf('无法打开串口')>=0));
    if(linkDead){
      if(msg!==lastPollErr){ lastPollErr=msg; log('✗ 串口链路中断：'+msg); }
      setConn(false,'未连接：'+msg);
      return;
    }
    if(msg!==lastPollErr){ lastPollErr=msg; log('✗ 状态轮询失败：'+msg); }
  }
}
// 每 1s 轮询实际位置，保证界面始终跟真机一致（不受「有没有点过连接」影响）；
// 拖动期间由函数开头那段提前 return 让路，避免与固件跟随帧抢总线。
setInterval(syncPulses, 1000);

// 🔴 开页即向后台要一次真实链路状态（2026-11-28）：服务启动时就已经连好串口，
//    页面不该还挂着「未连接」等用户去点一个其实毫无作用的按钮。
//    只在这里定义，实际调用放在 CFG 初始化之后（否则会撞 let 的暂时性死区）。
async function initLink(){
  const cfg=await (async()=>{try{const r=await fetch('/api/config');return await r.json();}catch(e){return null;}})();
  if(!cfg) return;
  CFG=Object.assign(CFG,cfg);
  const pe=document.getElementById('port');
  if(pe && cfg.port && !pe.value) pe.value=cfg.port;
  if(cfg.connected){ setConn(true,'已连接：'+(cfg.port||'串口')); }
  else { setConn(false,'未连接'+(cfg.link_error?('：'+cfg.link_error):'')); }
  syncPulses();
}

// 2026-11-28 修正：这个按钮的语义改成「重连/探活」，不再承担「断开」。
//   原因：① 服务启动即连串口，页面显示未连接本来就是假象；② 以前 connected=true 时点它会
//   真的 /api/close 把链路关掉，误触一次就「连不上了」。要断开属于运维动作，用 /api/close，
//   不给日常控制界面留这个坑。
async function toggleConn(){
  if('{{mode}}'==='wifi'||'{{mode}}'==='wifi_server'){
    const r=await post('/api/open',{});
    if(r&&r.ok){ setConn(true,('{{mode}}'==='wifi_server'?'TCP server 已就绪：':'WiFi 已连接：')+r.port); doCmd('PING'); }
    else log('✗ 连接失败：'+(r?r.error:'未知'));
    return;
  }
  const port=document.getElementById('port').value.trim();
  const r=await post('/api/open',{port:port});
  if(r&&r.ok){
    setConn(true,'已连接：'+(r.port||port));
    if(r.note) log('· '+r.note);
    doCmd('PING');
  }
  else { log('✗ 连接失败：'+(r?r.error:'未知')); setConn(false,'未连接：'+(r?r.error:'')); }
}

// 按键平滑：走 $ARM,POS 的五次多项式流式轨迹，不再用「一帧 JD 目标」或「一帧 $ARM,J」。
// 2026-12-03 实测根因：
//   · 滑杆每 45ms 发一次 ARM,JD 目标，固件 20ms 节拍连续逼近，所以丝滑；
//   · ±20 按键只发一帧 JD，20 单位在 400 单位/s 下约 50ms 就走完，起停是一次冲击；
//   · 「初始位」走 ARM,J，固件按 600 单位/s、最短 300ms 直接走，也是一次速度阶跃。
// 现改成和 /api/move、观察位同一条已实机验证的 POS 流式轨迹；时间按 8ms/单位估，
// 夹在 600~2000ms，固件还会按 ARM_POS_VMAX=500 单位/s 再校核下限。
// 2026-12-03 复核：旧注释「6ms/单位、350~1200ms」是上一版残留，已按 step() 实际公式改正。
let posBusy = false;
function smoothTo(i, v, ms) {
  if (posBusy) return false;                 // 一次只发一条 POS，避免连点排队
  const t = [];
  for (let k = 0; k < 6; k++) t.push(parseInt(document.getElementById('s' + k).value, 10));
  t[i] = v;
  const s = document.getElementById('s' + i);
  s.value = v; tag('v' + i, v);
  posBusy = true;
  // 固件对 $ARM,POS 是「先回 OK、再按 ms 走五次多项式」，HTTP 返回时臂还在动。
  // 所以 posBusy 不能一拿到应答就释放，要按住 ms+200ms；否则连点会把多条
  // POS 排进固件队列，听起来又变回「窜一下」。600ms 的 +20 实际按住 800ms。
  const holdMs = Math.max(0, Number(ms) || 0) + 200;
  doCmd('ARM,POS,' + t.join(',') + ',' + ms).finally(function () {
    setTimeout(function () { posBusy = false; }, holdMs);
  });
  return true;
}
function step(i, d) {
  const s = document.getElementById('s' + i);
  const cur = parseInt(s.value, 10);
  let v = cur + d;
  v = Math.max(parseInt(s.min), Math.min(parseInt(s.max), v));
  // 最小 600ms、每单位 8ms：20 单位 = 600ms（峰值约 62 单位/s，约为滑杆跟手速度的 1/6）；
  // 旧 350ms 对 20 单位峰值仍有 107 单位/s，听起来仍是「窜一下」。
  const ms = Math.max(600, Math.min(2000, Math.round(Math.abs(v - cur) * 8)));
  smoothTo(i, v, ms);
}
function goInit(i) {
  const s = document.getElementById('s' + i);
  const cur = parseInt(s.value, 10);
  const v = ({{ inits|tojson }})[i];
  // 回初始位行程通常 100~300 单位，给足 800ms 起步、10ms/单位、上限 2500ms；
  // 目的不是慢，而是把起停加速度压到和滑杆同一量级。
  const ms = Math.max(800, Math.min(2500, Math.round(Math.abs(v - cur) * 10)));
  smoothTo(i, v, ms);
}

async function autoInit(){
  await doCmd('ARM,HOME');
}

// =========================================================================
// 以下为 UI 升级新增部分（视频链路 / 检测叠加 / 遥测）
// 设计原则：上面的串口收发函数一个字都不改，只在这里「包装」和「追加」。
// 好处：即使新功能全挂了，PING/$ARM 仍然按原来已实机验证的方式工作。
// =========================================================================

// 从滑杆 DOM 读限位和初始位，避免再往模板里塞一份数据（单一数据源）
const INITS = [], MINS = [], MAXS = [];
for (let i = 0; i < 6; i++) {
  const s = document.getElementById('s' + i);
  INITS.push(+s.dataset.init); MINS.push(+s.min); MAXS.push(+s.max);
}

const stat = {
  cmds: 0,                 // 累计下发指令数
  targets: INITS.slice(),  // 最后一次给每路下达的目标位置（初值=初始位）
  lastFrameId: 0,          // 上一次识别帧号（用来算 FPS）
  lastFrameT: 0
};
let CFG = { video_url: '', detections_url: '', camera_on: false, mode: 'serial', baud: 115200,
            connected: false, port: '', link_error: '' };
let overlayOn = true;
// CFG 已初始化 → 现在才能安全地去后台同步真实链路状态（见 initLink 的说明）
initLink();

// 包装 doCmd：统计指令数、记录目标值、更新模式徽章，再调原函数。
// 为什么不直接改 doCmd 内部？—— 原函数是已验证的控制链路，包一层等于零侵入。
// 🔴 必须把 opts 原样透传下去：早先这里只写 function(payload)，把 sendDrag 传进来的
//    {drag:true} 吞掉了 ⇒ 拖动变成「等应答」，既丢跟手又刷满日志。
const _doCmd0 = doCmd;
doCmd = function (payload, opts) {
  stat.cmds++;
  const m = /^ARM,(?:JD|J),(\d),(\d+)/.exec(payload);   // JD 拖动也要记目标，否则遥测面板显示滞后
  if (m) stat.targets[+m[1] - 1] = +m[2];
  const modeText = payload === 'STOP' || payload === 'ARM,STOP' ? '急停'
                 : payload === 'ARM,RESUME' ? '回上次目标'
                 : '指令态';
  tag('pillMode', modeText);
  return _doCmd0(payload, opts);
};

function setupVideo() {
  const img = document.getElementById('camImg');
  const ph = document.getElementById('camPh');
  const badge = document.getElementById('camBadge');
  const inp = document.getElementById('streamUrl');

  // 顶部通道徽章补上波特率（串口模式才有 port 输入框）
  const pe = document.getElementById('port');
  if (pe && CFG.mode === 'serial') tag('pillChan', '串口 ' + pe.value + ' @ ' + CFG.baud);

  // 按钮文案对齐服务端真实状态（否则重启用 --camera 又打不开时，按钮会骗人）
  camPrevOn = !!CFG.camera_on;
  syncCamBtn();

  if (!CFG.video_url) {
    img.style.display = 'none'; ph.style.display = 'flex';
    badge.textContent = 'OFFLINE'; badge.classList.remove('live');
    tag('pillCam', '视频 未接入');
    return;
  }
  inp.value = CFG.video_url;
  tag('pillCam', CFG.camera_on ? '视频 本地预览' : '视频 已配置');

  // MJPEG 在 <img> 里第一帧到达时触发 load；断流触发 error。
  // 用占位卡而不是破图，是这类监控页的基本体验要求。
  img.onload = function () {
    img.style.display = 'block'; ph.style.display = 'none';
    badge.textContent = 'LIVE'; badge.classList.add('live');
    tag('vsize', img.naturalWidth + ' × ' + img.naturalHeight);
    // 容器宽高比跟着真实帧走：CSS 里 object-fit:fill 会把画面拉满容器，
    // 容器若不是同一比例（例如默认 4:3、视频却是 1920×1080），画面就被压扁。
    // 取点换算用的是 rect + naturalWidth/Height，数学上不受影响，但人眼看着变形、
    // 点选时也会误判「我点的是哪」——所以这里把容器比例对齐到真实分辨率。
    if (img.naturalWidth && img.naturalHeight && img.parentElement) {
      img.parentElement.style.aspectRatio =
        img.naturalWidth + ' / ' + img.naturalHeight;
    }
  };
  img.onerror = function () {
    img.style.display = 'none'; ph.style.display = 'flex';
    badge.textContent = 'OFFLINE'; badge.classList.remove('live');
    tag('vsize', '--');
  };
  img.src = CFG.video_url;
}

// 流地址可手工改：换网络、换板子 IP 时不用重启服务
document.getElementById('streamUrl').addEventListener('keydown', function (e) {
  if (e.key !== 'Enter') return;
  const v = this.value.trim();
  if (!v) return;
  CFG.video_url = v;
  document.getElementById('camImg').src = v;
  log('视频流地址已改为 ' + v);
});

// 手输命令：日志面板原来只读，标定要反复摆姿态，没有入口就只能开 ssh 打 curl
function sendCmdIn() {
  const el = document.getElementById('cmdIn');
  const v = (el.value || '').trim().replace(/^\$/, '');   // 有人习惯带 $，替它去掉即可
  if (!v) return;
  el.value = '';
  doCmd(v);
}
document.getElementById('cmdIn').addEventListener('keydown', function (e) {
  if (e.key === 'Enter') { e.preventDefault(); sendCmdIn(); }
});

// 摄像头预览开关：相机是独占设备，标定 collect 跑起来之前必须先释放（--orbbec 下也是同一台 Gemini E）
// 🔴 初值不能硬写 true：服务端重启后 _CAM 可能根本没建起来（索引错、设备被占），
// 按钮却显示「预览：开」，第一次点下去反而发出 on:false。真相只有一个，从 /api/config 拿。
let camPrevOn = false;
function syncCamBtn() {
  document.getElementById('btnCamPrev').textContent = '预览：' + (camPrevOn ? '开' : '关');
}

// 六轴温度 / 电压状态条：3 秒一轮，服务端还有 2 秒缓存，平时总线占用很低。
// 🔴 拖动期间先停（2026-12-02）：TEMP+VIN 要 12 次总线往返（30~60ms），落在固件
//    20ms 跟随帧中间就是一次明显卡顿。拖动时状态条暂不刷新，松手后下一拍照常。
// 带在途判断：重试后一次请求可能要 3s 以上，别让下一页请求叠着上一页跑。
let servoInFlight = false;
async function pollServo() {
  if (servoInFlight) return;
  const now0 = Date.now();
  for (let i = 0; i < 6; i++) { if (dragAt[i] && now0 - dragAt[i] < DRAG_HOLD_MS) return; }
  servoInFlight = true;
  try {
    const r = await post('/api/servo', {});
    if (!r || !r.ok) return;
    const T = r.temp, V = r.vin;
    for (let i = 0; i < 6; i++) {
      const el = document.getElementById('st' + i);
      if (!el) continue;
      const t = (T && T[i] !== undefined) ? T[i] : null;
      const v = (V && V[i] !== undefined) ? V[i] : null;
      // 阈值与固件 servo_bus.h 一致（2026-12-02 起 70 才降速）：70~74 → 70%，75~79 → 40%，≥80 锁停
      let cls = '', tag = '';
      if (t !== null) {
        if (t >= 80) { cls = 't-lock'; tag = ' 锁停'; }
        else if (t >= 75) { cls = 't-hot'; tag = ' 40%速'; }
        else if (t >= 70) { cls = 't-warn'; tag = ' 70%速'; }
        else { cls = 't-ok'; }
      }
      el.className = 'jstat ' + cls;
      el.textContent = (t === null ? '温度 --' : t + '℃' + tag)
                     + ' · ' + (v === null ? '-- V' : (v / 1000).toFixed(1) + ' V');
    }
  } finally {
    servoInFlight = false;
  }
}
setInterval(pollServo, 3000);
async function toggleCamPrev() {
  const r = await post('/api/cam', { on: !camPrevOn });
  if (!r) return;
  if (!r.ok) { log('✗ ' + r.error); return; }
  camPrevOn = !camPrevOn;
  document.getElementById('btnCamPrev').textContent = '预览：' + (camPrevOn ? '开' : '关');
  const img = document.getElementById('camImg');
  const ph = document.getElementById('camPh');
  const badge = document.getElementById('camBadge');
  if (camPrevOn) {
    img.src = (CFG.video_url || '/video') + '?t=' + Date.now();
    log('摄像头预览已打开');
  } else {
    img.style.display = 'none'; ph.style.display = 'flex';
    badge.textContent = 'OFFLINE'; badge.classList.remove('live');
    tag('vsize', '--');
    log('摄像头预览已关闭，设备已释放（标定 collect 可以独占）');
  }
}

function shot() {
  const img = document.getElementById('camImg');
  if (!CFG.video_url || img.style.display === 'none') { log('⚠ 没有视频流，无法截图'); return; }
  try {
    const c = document.createElement('canvas');
    c.width = img.naturalWidth || 640; c.height = img.naturalHeight || 480;
    c.getContext('2d').drawImage(img, 0, 0, c.width, c.height);
    const a = document.createElement('a');
    a.download = 'arm_' + Date.now() + '.jpg';
    a.href = c.toDataURL('image/jpeg');
    a.click();
    log('已保存截图');
  } catch (err) {
    // 跨域图片会「污染」canvas，toDataURL 抛 SecurityError。
    // 退化方案：新窗口打开原图，用户自己右键保存。
    window.open(CFG.video_url, '_blank');
    log('⚠ 跨域流无法本地截图，已在新窗口打开');
  }
}

function fullscreen() {
  const el = document.getElementById('vwrap');
  if (el.requestFullscreen) el.requestFullscreen();
  else log('⚠ 当前浏览器不支持全屏');
}

function toggleOverlay() {
  overlayOn = !overlayOn;
  document.getElementById('overlay').style.display = overlayOn ? 'block' : 'none';
  tag('btnOverlay', overlayOn ? '叠加：开' : '叠加：关');
}

// 检测框用绝对定位的 div 画，按帧宽高换算成百分比。
// 为什么不把框烧进 JPEG？—— 叠加层可开关、可点击、不损失画质，也省一次编码。
function showDetections(d) {
  // 优先用识别服务上报的真实帧尺寸；没有就退回 <img> 实际解码出来的尺寸，
  // 最后才用 640x480 兜底。三者不一致时检测框会整体错位，顺序不能反。
  const imgEl = document.getElementById('camImg');
  const w = (d.frame && d.frame.w) || imgEl.naturalWidth || 640;
  const h = (d.frame && d.frame.h) || imgEl.naturalHeight || 480;
  const dets = d.detections || [];
  let html = '';
  for (const x of dets) {
    const b = x.bbox || [0, 0, 0, 0];
    const L = (b[0] / w * 100).toFixed(2), T = (b[1] / h * 100).toFixed(2);
    const W = ((b[2] - b[0]) / w * 100).toFixed(2), H = ((b[3] - b[1]) / h * 100).toFixed(2);
    html += '<div class="dbox" style="left:' + L + '%;top:' + T + '%;width:' + W + '%;height:' + H + '%">'
          + '<b>' + x.class + ' ' + x.conf + '</b></div>';
  }
  document.getElementById('overlay').innerHTML = html;

  const t = d.target;
  let chips = t ? '<span class="chip hot">目标 ' + t.class + ' · ' + t.conf + ' · ' + t.direction + '</span>' : '';
  chips += '<span class="chip">检测 ' + dets.length + ' 个</span><span class="chip">帧号 ' + d.frame_id + '</span>';
  document.getElementById('detChips').innerHTML = chips;
  tag('mTarget', t ? t.class : '—');

  // 用 frame_id 的增量 / 真实时间算 FPS，比服务里自报更可信
  const now = performance.now();
  if (!stat.lastFrameT) { stat.lastFrameT = now; stat.lastFrameId = d.frame_id; }
  else {
    const dt = (now - stat.lastFrameT) / 1000;
    if (dt >= 0.8) {
      tag('mFps', ((d.frame_id - stat.lastFrameId) / dt).toFixed(1) + ' fps');
      stat.lastFrameT = now; stat.lastFrameId = d.frame_id;
    }
  }
}

function startDetections() {
  if (!CFG.detections_url) {
    document.getElementById('detChips').innerHTML =
      '<span class="chip">检测服务未配置（PC 阶段为裸画面）</span>';
    return;
  }
  // 走本服务的 /api/detections 代理，浏览器永远同源，不用管 CORS
  setInterval(async function () {
    try {
      const r = await fetch('/api/detections');
      const j = await r.json();
      if (j.ok) showDetections(j.data);
      else document.getElementById('detChips').innerHTML = '<span class="chip hot">识别服务未响应</span>';
    } catch (e) { /* 网络抖动忽略，下一拍再试 */ }
  }, 400);
}

// 偏差 = 最后一次 $ARM 目标 vs 1s 回填的真实位置，取 6 路最大值。
// 只读 DOM，不额外发 $ARM,READ —— 绝不增加串口流量。
setInterval(function () {
  let mx = 0;
  for (let i = 0; i < 6; i++) {
    const s = document.getElementById('s' + i);
    if (s) mx = Math.max(mx, Math.abs(stat.targets[i] - +s.value));
  }
  tag('mDev', mx + ' 单位');
}, 300);

setInterval(function () { tag('clock', new Date().toLocaleTimeString('zh-CN', { hour12: false })); }, 1000);

// 启动时拉配置（新增的 /api/config，纯读，不碰串口）
fetch('/api/config').then(function (r) { return r.json(); }).then(function (c) {
  CFG = c; setupVideo(); startDetections();
}).catch(function () {
  setupVideo(); startDetections();
});

// =========================================================================
// 眼在手：点击画面取点 -> 深度 3D -> 试算 -> 关节空间闭环下发
//
// ① 用了什么语法：addEventListener('click') + getBoundingClientRect() 坐标换算 +
//    async/await + 模块级状态变量（ikPoint / ikLast / ikReady / ikPickOn）。
// ② 为什么这么设计：取点默认关闭（checkbox），试算与下发拆成两个按钮并二次 confirm，
//    因为六路舵机会同时运动；且 <img> 被 object-fit:fill 拉伸过，必须用
//    「显示矩形 → 原始分辨率」的比例换算，不能拿 e.offsetX 直接当像素坐标。
//    2026-12-03 起后端只走「深度 + 手眼 X」，旧的 5 个平面常量与预设整段删除；
//    浏览器里遗留的旧预设键在启动时清掉，避免有人再照着旧数调。
// ③ 不这么写会怎样：误点一下画面臂就猛甩；或画面被拉伸后取点整体偏移，
//    逆解算出的 (x,y) 全错，还误以为 IK 不准。
// =========================================================================

const IK_NAMES = {{names|tojson}};     // 和后端的 JOINT_NAMES 用同一份数据
const OBSERVE_POSITIONS = {{observe|tojson}};   // 后端 OBSERVE_POSITIONS，同一份数据
let ikReady = false, ikPickOn = false, ikPoint = null, ikLast = null;

function tagIk(s) { document.getElementById('ikOut').textContent = s; }

function onCamClick(e) {
  if (!ikPickOn) return;                       // 默认关，必须手动勾选才生效
  const img = document.getElementById('camImg');
  if (!CFG.video_url || img.style.display === 'none' || !img.naturalWidth) {
    log('⚠ 画面未 LIVE，不能取点'); return;
  }
  const rect = img.getBoundingClientRect();
  const dx = e.clientX - rect.left, dy = e.clientY - rect.top;
  if (dx < 0 || dy < 0 || dx > rect.width || dy > rect.height) return;
  // 显示尺寸 -> 原始分辨率：object-fit:fill 把画面拉满容器，
  // 所以 u = 显示横向比例 × naturalWidth，v 同理（与容器宽高比无关，天然正确）。
  // 容器比例已在 img.onload 里对齐真实帧，视觉上不再压缩。
  const u = dx / rect.width * img.naturalWidth;
  const v = dy / rect.height * img.naturalHeight;
  ikPoint = {
    u: Math.round(u), v: Math.round(v),
    w: img.naturalWidth, h: img.naturalHeight,
    px: dx / rect.width * 100, py: dy / rect.height * 100
  };
  const mk = document.getElementById('pickMark');
  mk.style.display = 'block';
  mk.style.left = ikPoint.px + '%'; mk.style.top = ikPoint.py + '%';
  tagIk('取点  像素 (' + ikPoint.u + ', ' + ikPoint.v + ')  /  图像 '
      + ikPoint.w + '×' + ikPoint.h + '\n点「① 试算」看逆解结果（此时绝不动臂）');
  document.getElementById('btnIkDry').disabled = false;
  document.getElementById('btnIkApply').disabled = true;   // 换了点必须重新试算
  ikLast = null;
}

async function ikSolve(apply) {
  if (!ikPoint) { log('⚠ 先点画面取一个点'); return; }
  if (!ikReady) { log('⚠ 逆解模块未就绪，不能解算'); return; }
  if (apply) {
    if (!connected) { log('⚠ 串口未连接，先点「连接」'); return; }
    if (!ikLast || !ikLast.ok) { log('⚠ 请先「① 试算」成功再下发'); return; }
    if (!confirm('确认下发 $ARM,POS 到机械臂？\n六路目标位置：' + ikLast.positions.join(', ')
        + '\n\n六路舵机会同时运动，请确认臂周围无人、无障碍物。')) return;
  }
  const body = { u: ikPoint.u, v: ikPoint.v, w: ikPoint.w, h: ikPoint.h, apply: !!apply };
  log((apply ? '>> 下发 ' : '>> 试算 ') + '像素 (' + ikPoint.u + ', ' + ikPoint.v + ')');
  const r = await post('/api/ik/solve', body);
  if (!r) return;
  if (!r.ok) { log('✗ ' + r.error); tagIk('✗ ' + r.error); return; }
  ikLast = r;
  let s = '像素 (' + ikPoint.u + ',' + ikPoint.v + ')  →  桌面 (x=' + r.x
        + ', y=' + r.y + ', z=' + r.z + ') cm\n'
        + '目标位置：' + r.positions.map(function (p, i) {
            return IK_NAMES[i] + '=' + p;
          }).join('  ') + '\n';
  s += (r.clamped && r.clamped.length)
     ? '⚠ 超出软限位被裁剪：' + r.clamped.join(',') + '（IK 解不完全可达）\n'
     : '✓ 六路均在软限位内\n';
  if (r.applied) {
    s += '\n已下发：ARM,POS,' + r.positions.join(',') + '\n固件应答：' + (r.resp || '(空)') + '\n';
    if (r.state_positions && r.state_positions.length === 6)
      s += '$ARM,READ 瞬时值：' + r.state_positions.join(',') + '\n  → ' + (r.note || '') + '\n';
    s += r.note;
  } else {
    s += '\n【仅试算，未下发】确认无误后再点「② 确认下发」。';
  }
  tagIk(s);
  document.getElementById('btnIkApply').disabled = r.applied;   // 下发过就禁用，防连点
  log(r.applied ? ('<< ' + r.resp + ' | 目标 ' + r.positions.join(','))
                : ('<< 试算完成 目标 ' + r.positions.join(',')));
}

function ikClear() {
  ikPoint = null; ikLast = null;
  document.getElementById('pickMark').style.display = 'none';
  tagIk('(未取点)');
  document.getElementById('btnIkDry').disabled = true;
  document.getElementById('btnIkApply').disabled = true;
}

// 观察位：J2 后仰 + J3 前伸 + J4 前倾（数值来自后端 OBSERVE_POSITIONS，实机 sweep/verify 标定）
async function goObserve() {
  if (!connected) { log('⚠ 串口未连接，先点「连接」'); return; }
  if (!confirm('回到观察位？\n目标位置：' + OBSERVE_POSITIONS.join(', ')
      + '\n\n整臂会从当前姿态走到观察位（J2 后仰、J3 前伸、J4 前倾、夹爪半张），'
      + '六路舵机同时运动，请确认臂周围无人、无障碍物。')) return;
  tag('obsTip', '下发中…');
  const r = await post('/api/move', { positions: OBSERVE_POSITIONS });
  if (r && r.ok) {
    tag('obsTip', '✓ 已到位');
    log('观察位到位：' + (r.got ? r.got.join(',') : '') + '（' + r.tries + ' 次收敛）');
  } else {
    const msg = (r && r.error) || '请求失败';
    tag('obsTip', '✗ ' + msg);
    log('✗ 观察位下发失败：' + msg);
  }
}

// 旧版「5 数平面标定」的预设存在浏览器里；UI 删了，键也一并清掉，
// 否则以后有人打开 DevTools 还能看到 30 / 22.5 / 0 / 18 / 2 这组无据旧值。
try { localStorage.removeItem('web_control_ik_presets_v1'); } catch (e) { }

// 取点开关：默认关闭，防止看画面时误触发运动
document.getElementById('ikPickOn').addEventListener('change', function (e) {
  ikPickOn = e.target.checked;
  document.getElementById('vwrap').classList.toggle('pickable', ikPickOn);
  log(ikPickOn ? '已开启「点击画面取点」' : '已关闭「点击画面取点」');
});
document.getElementById('camImg').addEventListener('click', onCamClick);

// 启动拉 IK 状态（纯读）；未就绪时把原因直接写进面板，不让人瞎点
fetch('/api/ik/config').then(function (r) { return r.json(); }).then(function (c) {
  ikReady = !!c.ready;
  const eye = c.eye || {};
  const badge = document.getElementById('ikState');
  if (!c.ready) {
    badge.textContent = '逆解未就绪';
    badge.className = 'pill warn';
    tagIk('逆解未就绪：' + c.error
        + '\n\n需要在板上 ~/kunpeng_vision/ 放 arm_ik.py + arm_params.json，'
        + '再重启 5000 服务（Ctrl+C 后重新 python3 web_control.py ...）。');
  } else if (!eye.enabled) {
    // IK 能算不代表能点选：没有活动 X 就明确说「眼在手未启用」，不拿旧矩阵凑。
    badge.textContent = '眼在手未启用';
    badge.className = 'pill warn';
    tagIk('眼在手未启用：' + (eye.error || '') + '\n点选不可用（观察位按钮不受影响）。');
  } else {
    badge.textContent = eye.placeholder ? '眼在手 · X 为占位' : ('眼在手就绪 · ' + (eye.flag || ''));
    badge.className = 'pill' + (eye.placeholder ? ' warn' : '');
  }
}).catch(function () {
  document.getElementById('ikState').textContent = '逆解状态读取失败';
});
</script>
</body>
</html>
"""


@app.after_request
def _no_browser_cache(resp):
    """页面/接口一律不缓存：旧页面的 5 参数 UI、J4=10 下限、旧观察位都曾被浏览器缓存误导。"""
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    return resp


@app.route("/")
def index():
    return render_template_string(
        PAGE,
        port=_HOST_STATE["port"],
        mode=_MODE,
        wifi_addr=_WIFI_ADDR,
        names=JOINT_NAMES,
        mins=[r[0] for r in POS_RANGES],
        maxs=[r[1] for r in POS_RANGES],
        inits=[r[2] for r in POS_RANGES],
        observe=list(OBSERVE_POSITIONS),
    )


@app.route("/api/open", methods=["POST"])
def api_open():
    global _HOST
    if _MODE == "wifi_server":
        # 电脑已作为 TCP server 监听（main 已创建 _HOST），复用而非重建，
        # 避免 close() 后又因 _HOST 仍非 None 造成"连接后再也不复建"。ESP 连入后即就绪。
        try:
            if _HOST is None:
                _HOST = TcpServerHost(_WIFI_ADDR)
            _HOST_STATE.update(connected=True, port="TCP server :%s (等 ESP 连入)" % _WIFI_ADDR, error="")
            return jsonify(ok=True, port=_HOST_STATE["port"])
        except Exception as e:
            _HOST_STATE.update(connected=False, error=str(e))
            return jsonify(ok=False, error=str(e))
    # 串口 / WiFi client：关闭旧连接并新建
    # 🔴 幂等（2026-11-28）：已经连着、而且请求的端口就是当前端口时，直接回 ok。
    #    以前这里无条件 close + 重建，用户多点一下「连接」就把正在跑（甚至正在运动）的
    #    链路拆了重建，表现为「点一下连接，之后超时不断」。重连只在真需要时发生。
    if _HOST is not None and _MODE == "serial":
        _req_port = ((request.get_json(force=True, silent=True) or {}).get("port") or "").strip()
        _cur_port = _HOST_STATE.get("port", "")
        if _req_port in ("", SERIAL_AUTO, _cur_port):
            return jsonify(ok=True, port=_cur_port,
                           note="串口已在连接中，未重建（要强重建请先 /api/close）")
    if _HOST is not None:
        try:
            _HOST.close()
        except Exception:
            pass
        _HOST = None
    if _MODE == "wifi":
        host, _, port_s = _WIFI_ADDR.partition(":")
        try:
            _HOST = TcpHost(host, int(port_s or 9000))
            _HOST_STATE.update(connected=True, port=_WIFI_ADDR, error="")
            return jsonify(ok=True, port=_WIFI_ADDR)
        except Exception as e:
            _HOST_STATE.update(connected=False, error=str(e))
            return jsonify(ok=False, error=str(e))
    data = request.get_json(force=True, silent=True) or {}
    port = (data.get("port") or "").strip()
    # 不传 port（或传 "auto"）= 让服务自己找：优先 by-id 稳定别名，其次 1a86:7523。
    # 为什么不沿用 _HOST_STATE 里的旧端口名：编号一变（ttyUSB0<->1）那个名字就废了，
    # 沿用只会得到「无法打开串口」这种看不出真因的错误。
    if port in ("", SERIAL_AUTO):
        port = detect_serial_port() or _HOST_STATE["port"]
    if not port:
        _HOST_STATE.update(connected=False, error="没有找到任何串口")
        return jsonify(ok=False, error="没有找到任何串口：先确认 CH341 已插入（ls /dev/ttyUSB*）")
    try:
        _HOST = SerialHost(port)
    except Exception as e:
        _HOST_STATE.update(connected=False, error=str(e))
        return jsonify(ok=False, error=str(e))

    # 端口能打开 ≠ 链路可用：再 PING 一次，把「串口开了、但 STM32 一句话不说」
    # 当场暴露出来。为什么仍回 ok=True：端口确实开了，报 ok:false 会被误读成
    # 「要再连一次」，而真正该查的是供电与接线 —— 所以用 warning 字段说清楚。
    ping = ""
    warning = ""
    try:
        ping = _HOST.cmd("PING")
    except Exception as e:
        warning = str(e)
    _HOST_STATE.update(connected=True, port=port, error=warning)
    if warning:
        return jsonify(ok=True, port=port, ping=ping, warning=warning)
    return jsonify(ok=True, port=port, ping=ping)


@app.route("/api/close", methods=["POST"])
def api_close():
    global _HOST
    if _HOST is not None:
        try:
            _HOST.close()
        except Exception:
            pass
    _HOST = None
    _HOST_STATE.update(connected=False, error="")
    return jsonify(ok=True)


@app.route("/api/cmd", methods=["POST"])
def api_cmd():
    global _HOST
    data = request.get_json(force=True, silent=True) or {}
    payload = str(data.get("payload", "")).strip()
    if not payload:
        return jsonify(ok=False, error="空命令")
    # J4 结构下限 100（<90 会堵转）：手输命令也必须守住，不能只靠 /api/move。
    # 固件烧录新 SB_J4_POS_MIN 之前，这条是网页侧的第二道闸。
    _up = payload.upper()
    try:
        if _up.startswith("ARM,POS,"):
            _parts = payload.split(",")
            if len(_parts) >= 8 and int(_parts[5]) < POS_RANGES[3][0]:
                return jsonify(ok=False, error="J4 下限 %d（支架结构 <90 会堵转），已拒绝 %s" %
                               (POS_RANGES[3][0], payload))
        elif _up.startswith("ARM,J,") or _up.startswith("ARM,JD,"):
            _parts = payload.split(",")
            if len(_parts) >= 4 and _parts[2].strip() == "4" and int(_parts[3]) < POS_RANGES[3][0]:
                return jsonify(ok=False, error="J4 下限 %d（支架结构 <90 会堵转），已拒绝 %s" %
                               (POS_RANGES[3][0], payload))
    except ValueError:
        pass
    if _HOST is None:
        auto_reconnect()                  # 没连就先自动连一次（端口自动探测，无需端口名）
    if _HOST is None:
        return jsonify(ok=False, error="未连接：没找到串口（先确认 CH341 已插入）")

    # 🔴 急停穿透：$STOP（底盘）与 $ARM,STOP 不排 cmd_lock。
    #    否则一条长行程 $ARM,J,5,60000 正在等回帧时，STOP 会排在它后面几十秒 ——
    #    急停被自己的锁挡住。固件侧已支持「运动中执行 STOP」（队列 + 20ms 泵）。
    #    这里只能保证帧写进串口，所以文案是「已发送」，不是「已停止」。
    if payload.upper() in ("STOP", "ARM,STOP"):
        try:
            _HOST.cmd_urgent(payload)
        except Exception as e:
            return jsonify(ok=False, error=str(e))
        return jsonify(ok=True, resp="", note=(
            "急停帧已写入串口（不等回帧）。固件在臂动作期间每 20ms 泵一次接收队列，"
            "收到后 ~20ms 内下发六轴停帧；要确认真的停了，看 1s 轮询的位置是否不再变化，"
            "或再发一次 $ARM,STOP（这一条会等回帧，回 OK,ARM,STOP）"))

    # 只有「拖动滑杆」这种 45ms 一发的高频场景才走 fire（前端显式传 drag:true）。
    # 其余 $ARM,J（按钮/单轴输入/回零位）一律等回帧 —— 固件现在会回 OK / ERR,6 / ERR,7，
    # 不等就看不到真实结果，等于把「没动」当成「点了但没反应」。
    is_drag = payload.upper().startswith("ARM,J") and bool(data.get("drag"))

    # 记目标（只用于回读失败时兜底显示，见 _LAST_TARGET）：放在真正下发之前，
    # 这样即使这条命令回 ERR，界面也知道「你想让它去哪」。
    _note_target(payload)

    # 🔴 拖动帧永不跳过（2026-11-28 修正）：
    #    以前这里 `if is_drag and _HOST.cmd_busy(): 跳过`，看似「不发无效帧」，实际代价是
    #    **拖动彻底不跟手**：1s 一次的 ARM,READ 轮询加运动命令经常占着锁，45ms 一帧的拖动
    #    十有八九被 skip 掉，只有松手补的那一条真正执行 —— 表现为「拖的时候纹丝不动，
    #    一松手臂猛然窜到终点」。
    #    而拖动走的是 fire（只写字节、不拿 cmd_lock、不等回帧），本来就不会抢任何人的回帧，
    #    skip 省下的只是一次串口写。所以改成一律发出去：跟手优先。
    #    固件在实名作业在跑时对 JD 回 $ERR,4（不登记目标，避免作业结束后追一个陈旧目标），
    #    那条回帧按回显归属认不上，会被正在等结果的命令丢弃，无害。

    def _send_once():
        if is_drag:
            _HOST.fire(payload)
            return ""
        return _HOST.cmd(payload)

    def _reply(reconnected=False):
        """把 ok=True 的应答统一包装：ERR 时顺带给一句人话提示。

        🔴 `ok:true` 只表示「帧发出去了、也拿到了自己这条的应答」，不代表成功 ——
           ERR 那一条必须让页面显示成失败（前端 doCmd 见到 ERR 前缀就打 ✗）。
           v2 的 ERR 带回显，`$ERR,4,ARM,POS,…` 一眼能看出是哪条命令被拒。
        """
        resp = _send_once()
        extra = {"reconnected": True} if reconnected else {}
        if isinstance(resp, str) and resp.startswith("ERR,"):
            return jsonify(ok=True, resp=resp, hint=_err_hint(resp), **extra)
        return jsonify(ok=True, resp=resp, **extra)

    try:
        return _reply()
    except Exception as e:
        # 链路已被判失效（CH341 重新枚举、ttyUSB 编号互换）时，自动重连一次再重发。
        # 只有 _dead_reason 已置位才会真重连：普通应答超时（0.6s / 运动 4s / J5 更久）不会触发重发。
        if auto_reconnect():
            try:
                return _reply(True)
            except Exception as e2:
                return jsonify(ok=False, error=str(e2))
        return jsonify(ok=False, error=str(e))


@app.route("/api/state", methods=["POST"])
def api_state():
    global _HOST
    if _HOST is None:
        auto_reconnect()
    if _HOST is None:
        return jsonify(ok=False, error="未连接：没找到串口（先确认 CH341 已插入）")
    # 🔴 轮询必须让路：若此刻有一条运动命令在等回帧（POS 约 350ms、J5 更久），
    #    READ 插进去只会被固件回 ERR,4（臂阻塞期间不排队、不执行），这一拍等于白问；
    #    更关键的是**不能抢走别人的回帧**：rxq 是共享 FIFO，谁先醒谁 pop（见 _CmdLockMixin 的说明）。
    #    所以这里最多等 0.4s，等不到就这拍不读（明确告诉前端「在动」，不是故障）。
    #    （v2 起 ERR 带回显，就算真有一帧 ERR,4 被这里 pop 走，那条等在途命令也认不上它。）
    try:
        resp = _HOST.cmd("ARM,READ", wait=0.4, timeout=0.3)
    except _HostBusy:
        return jsonify(ok=False, busy=True,
                       error="机械臂正在执行上一条命令（等回帧中），本次跳过读位置 —— 不是故障")
    except Exception as e:
        if not auto_reconnect():
            return jsonify(ok=False, error=str(e))
        try:
            resp = _HOST.cmd("ARM,READ")
        except Exception as e2:
            return jsonify(ok=False, error=str(e2))
    parts = resp.split(",")
    # 固件拒绝回读时 resp 是 $ERR,<code>（如某轴离线 ⇒ 6、读数落死区 ⇒ 5）：
    # 直接把它翻成「下一步查哪里」，别当成「响应格式不对」。
    if resp.startswith("ERR,"):
        # 🔴 ERR,4 是「机械臂正在执行上一条命令」，属于正常节流，不是回读故障。
        #    以前它和 ERR,6 一起走 estimated 分支，前端就弹「位置回读失败、先查 PB11 收线」，
        #    而那一刻舵机正在好好地动 —— 典型的误导（2026-11-28 网页日志实测踩到）。
        #    这里单独按 busy 返回，前端会静默跳过这一拍。
        if len(parts) > 1 and parts[1].strip() == "4":
            return jsonify(ok=False, busy=True,
                           error="机械臂正在执行上一条命令（本次跳过读位置）—— 不是故障")
        # 🔴 回读失败时不能只报错、让界面彻底失联（2026-11-28）：
        #    舵机总线回读不通（典型 ERR,6）时 $ARM,READ 永远失败，但**写命令是通的、臂真的在动**。
        #    此时用「最近一次下发的目标」兜底回填，并明确带 estimated=true + 原因，
        #    前端会把这些值标成「目标（未回读）」—— 不冒充实测，也不让滑杆停在默认值假死。
        return jsonify(ok=False, estimated=True,
                       positions=[int(v) for v in _LAST_TARGET],
                       target_tag=_TARGET_TAG,
                       error="$ARM,READ 失败（%s）：%s" % (resp, _err_hint(resp)))
    # 必须显式校验长度：$OK,POS,p1..p6 共 8 段；不足时切片 out-of-range 不抛异常，
    # 只会悄悄返回少于 6 路位置，页面拿到长度不对的数组就等于白问一次。
    if len(parts) < 8:
        return jsonify(ok=False, error="$ARM,READ 响应异常：%r（应形如 OK,POS,p1..p6）" % resp)
    try:
        positions = [int(tok) for tok in parts[2:8]]
    except ValueError:
        return jsonify(ok=False, error="$ARM,READ 响应异常：%r（位置不是整数）" % resp)
    return jsonify(ok=True, positions=positions)


# 六轴状态缓存。温度与电压**分开计时**：温度要跟手（2s），电压变化极慢（8s）。
# 合成一条固定 2s 会让 VIN 陪着 TEMP 一起每 2 秒问 6 个舵机，白占总线。
_SERVO_CACHE = {"temp": None, "temp_t": 0.0, "vin": None, "vin_t": 0.0}
_SERVO_TEMP_TTL = 2.0
_SERVO_VIN_TTL = 8.0


@app.route("/api/servo", methods=["GET", "POST"])
def api_servo():
    """六轴温度 + 母线电压，给关节卡片画状态条。

    为什么不并进 /api/state：READ 已经是每秒一次的高频轮询，TEMP 和 VIN 各要让
    6 个舵机轮流回话，三条挤在一起会把总线占满，拖动时更容易撞出 ERR,4 / ERR,5。
    所以独立成低频接口，且温度和电压按各自周期刷新。
    """
    global _HOST
    now = time.time()
    fresh_t = (_SERVO_CACHE["temp"] is not None
               and (now - _SERVO_CACHE["temp_t"]) < _SERVO_TEMP_TTL)
    fresh_v = (_SERVO_CACHE["vin"] is not None
               and (now - _SERVO_CACHE["vin_t"]) < _SERVO_VIN_TTL)
    if fresh_t and fresh_v:
        return jsonify(ok=True, cached=True, temp=_SERVO_CACHE["temp"],
                       vin=_SERVO_CACHE["vin"], note="")
    if _HOST is None:
        auto_reconnect()
    if _HOST is None:
        return jsonify(ok=False, error="未连接：没找到串口")

    def six(resp, key, vmax):
        """把 OK,<KEY>,v1..v6 拆成 6 个整数；格式不对或越界一律当没读到。"""
        parts = (resp or "").split(",")
        if len(parts) < 8 or parts[0] != "OK" or parts[1] != key:
            return None
        try:
            v = [int(t) for t in parts[2:8]]
        except ValueError:
            return None
        if any((x < 0 or x > vmax) for x in v):
            return None
        return v

    def ask(payload, timeout, tries=2):
        """读类命令允许重试。

        实测：网页每秒的 READ 轮询与这类命令挨得太近时，ERR,6 会出现——同一时刻
        连发三条能空一两拍，隔 2 秒再发全部正常。所以这是撞帧，不是线断了。
        重发一次基本就回来；连续多次失败才是真故障（那时前端会看到 note）。
        """
        last = ""
        for k in range(tries):
            last = _HOST.cmd(payload, wait=0.4, timeout=timeout)
            if not (last or "").startswith("ERR,"):
                return last
            if k + 1 < tries:
                time.sleep(0.12)
        return last

    note = ""
    if not fresh_t:
        try:
            r_temp = ask("ARM,TEMP", 0.8)
        except _HostBusy:
            return jsonify(ok=False, busy=True,
                           error="机械臂正在执行上一条命令，本次跳过读状态")
        except Exception as e:
            return jsonify(ok=False, error=str(e))
        v = six(r_temp, "TEMP", 150)
        if v is not None:
            _SERVO_CACHE["temp"] = v
            _SERVO_CACHE["temp_t"] = now
        elif (r_temp or "").startswith("ERR,"):
            note = _err_hint(r_temp)

    # 电压单独兜一层：温度已经读到了就先给温度，别让电压的一次失败把整条打回去
    if not fresh_v:
        try:
            r_vin = ask("ARM,VIN", 1.0)
        except Exception:
            r_vin = ""
        v = six(r_vin, "VIN", 30000)
        if v is not None:
            _SERVO_CACHE["vin"] = v
            _SERVO_CACHE["vin_t"] = now

    if _SERVO_CACHE["temp"] is None and _SERVO_CACHE["vin"] is None:
        return jsonify(ok=False, error=note or
                       "读不到舵机状态：$ARM,TEMP 与 $ARM,VIN 都没给出有效回包")

    return jsonify(ok=True, cached=False, temp=_SERVO_CACHE["temp"],
                   vin=_SERVO_CACHE["vin"], note=note)


@app.route("/api/config")
def api_config():
    """页面启动配置：视频地址、识别地址、通道信息。纯读，不碰串口。

    🔴 必须把真实链路状态一起交给页面（2026-11-28 修正）：
       服务启动时就已经 open 串口并 PING 成功了，但前端 `let connected=false` 要等用户
       点「连接」才置真 —— 结果是「点不点都能控制（后端一直在连）、页面却一直显示未连接、
       滑杆也永远不回填」。连接的真相只有一个：后端 _HOST 在不在。所以由这里下发。
    """
    return jsonify(
        ok=True,
        video_url=_VIDEO_URL,
        detections_url=_DETECTIONS_URL,
        camera_on=_CAM is not None,
        mode=_MODE,
        baud=_HOST_STATE.get("baud", 115200),
        connected=_HOST is not None,
        port=_HOST_STATE.get("port", ""),
        link_error=_HOST_STATE.get("error", ""),
    )


# ---------------------------------------------------------------------------
# 点选抓取接口（逆解实现见文件顶部的 _IK / _pick_by_eye）
#
# ① 用了什么语法：Flask 路由 + request.get_json + 字典组装 jsonify + 分层 try/except。
# ② 为什么这么设计：拆成「看状态 / 解算」两个独立接口，且解算默认
#    apply=False 只试算 —— 六路舵机会同时运动，必须让人先看到位置再确认下发。
#    「改标定」的接口已于 2026-12-03 删除：手工 5 常量映射整体作废，标定只认
#    handeye_X.json + camera_intrinsics.json 两个文件（改了文件就重启）。
# ③ 不这么写会怎样：点一下画面就让臂猛甩；逆解抛 ValueError（目标超出可达范围）
#    还会变成 500 错误页，页面拿不到任何有用提示。
# ---------------------------------------------------------------------------
@app.route("/api/ik/config")
def api_ik_config():
    """给页面看：逆解是否就绪、失败原因、工具姿态常量。纯读，不碰串口。"""
    return jsonify(
        ok=True,
        ready=_IK is not None,
        error=_IK_ERROR,
        map=dict(_IK_MAP),
        ranges=POS_RANGES,
        eye=dict(_EYE_INFO, error=_EYE_ERROR),
    )


@app.route("/api/ik/eye")
def api_ik_eye():
    """给页面看眼在手链路状态：是否启用、用的哪两个文件、是否占位数据。

    单独一个接口而不是塞进 /api/ik/config：眼在手是后加的独立算路，
    页面可以只关心它、也可以在它异常时给出单独的提示，不互相牵连。
    """
    return jsonify(ok=True, eye=dict(_EYE_INFO, error=_EYE_ERROR),
                   plane_z=(_EYE_PLANE_Z_CM if _EYE_PLANE_Z_CM is not None else TABLE_Z_CM),
                   depth_ready=bool(getattr(_CAM, "latest", None) is not None))


@app.route("/api/observe")
def api_observe():
    """观察位：J2 后仰 + J3 前伸 + J4 前倾的固定六路位置（只读，不碰串口）。

    页面「回到观察位」按钮拿这组数，再走 /api/move 的关节空间闭环下发。
    数值来自 2026-12-03 实机 sweep/verify，不是手填；推导见顶部 OBSERVE_POSITIONS 注释。
    """
    return jsonify(ok=True, positions=list(OBSERVE_POSITIONS),
                   tilt_deg=OBSERVE_TILT_DEG,
                   note="J2=620/J3=430/J4=104：实测 tilt 34.08°，J4 力臂上界 9.59cm；"
                        "1920 画面 40/40 角点、板底余量 221px（质量门通过）")


@app.route("/api/ik/eye/solve", methods=["POST"])
def api_ik_eye_solve():
    """旧入口，已并入 /api/ik/solve。

    历史上这里有一份**独立实现**：自带 localize、自带 radial_fix、自带 tilt 反算、
    自带 ARM,POS 下发。页面从头到尾没调过它，而它又慢慢和 /api/ik/solve 长出差异
    （例如仍拿 plane_z=2.0 去求交、拿不到真实深度）。两条算路并存 = 一份真一份假，
    迟早有人照着旧的那条调参。现在只保留一层：算路在 _pick_by_eye，
    本路由原样转调，旧脚本的 URL 不变、行为与页面完全一致。
    """
    return api_ik_solve()


def _pick_by_eye(u, v, img_w, data):
    """眼在手链路的统一入口：像素 -> 3D -> 逆解。返回 dict，失败时带 _err。

    这一层是「页面点选」和「/api/ik/eye/solve」共用的唯一算路：
      · 深度取法：当前取流必须是 OrbbecStream，用**同一帧对齐深度**在 (u,v)
        处局部拟合平面取值；没有深度就返回 _err，不退回平面假设。
      · 3D 点由 handeye_geometry.localize_with_depth 用「内参 + X + 当前关节角 +
        实测距离」算出，然后交给 IK。
    """
    if _EYE is None:
        return {"_err": _EYE_ERROR or "眼在手链路未启用"}
    if _IK is None:
        return {"_err": _IK_ERROR or "逆解模块未就绪"}

    positions = data.get("positions")
    if not (isinstance(positions, list) and len(positions) == 6):
        if _HOST is None:
            return {"_err": "串口未连接，拿不到当前关节角：眼在手定位必须有真实位置"}
        try:
            sresp = _HOST.cmd("ARM,READ")
            parts = sresp.split(",")
            if len(parts) < 8:
                return {"_err": "$ARM,READ 响应异常：%r" % sresp}
            positions = [int(t) for t in parts[2:8]]
        except Exception as e:
            return {"_err": "读取当前关节角失败：%s" % e}
    else:
        positions = [int(p) for p in positions]

    extra = {}
    est = None
    getter = getattr(_CAM, "latest", None)
    if getter is not None:
        depth, K, ts = getter()
        if depth is not None:
            try:
                import handeye_geometry as _hg
                dw = float(getattr(_CAM, "width", 0) or depth.shape[1])
                ks = dw / float(img_w) if img_w else 1.0
                d_mm, q = _hg.depth_at(depth, u, v, patch=9, k_scale=ks)
                if q["ok"]:
                    est = _hg.localize_with_depth(_EYE.calib, _EYE.kin, positions,
                                                  u * ks, v * ks, d_mm, img_w=dw)
                    extra = {"depth_mm": round(d_mm, 1), "depth_n": q["n"],
                             "depth_rms_mm": round(q["rms_mm"], 2),
                             "depth_age_s": round(max(0.0, time.time() - ts), 2)}
            except Exception as e:
                extra = {"depth_error": str(e)}
    if est is None:
        # 🔴 2026-12-03：不再回落到 _EYE.localize(plane_z=...)。
        # 理由：平面假设只对「桌面上的薄纸」成立，抓 19mm 方块时它会把顶面当成桌面、
        # 整整低 19mm；而旧默认 plane_z=2.0 又比现测桌面 −0.67 高 2.67cm（当时按 −0.50 记为 2.5cm，历史）。
        # 给不出深度就明说给不出 —— 宁可拒绝，也不返回一个看似精确的错坐标。
        why = extra.get("depth_error") or (
            "当前取流没有深度帧" if getter is not None else "当前相机对象不支持深度")
        return {"_err": "无可用深度（%s）：拒绝用平面假设定位" % why,
                "positions": positions}

    # 径向修正：k 是比例项、bias 是常数项（两者物理起因不同，见 _radial_fix_xy 注释）。
    # 🔴 bias 显式传 null 时要回落到默认值：float(None) 会抛 TypeError，
    #    而这条路径在 /api/ik/eye/solve 里没有外层 try，异常会变成 500 而不是可读错误。
    _bias_req = data.get("radial_bias")
    _bias = _EYE_RADIAL_BIAS_CM if _bias_req is None else float(_bias_req)
    _radial_k = data.get("radial_fix")
    _radial_k = _EYE_RADIAL_K if _radial_k is None else float(_radial_k)
    x, y = _radial_fix_xy(est["x"], est["y"], _radial_k, _bias)
    # 抓取下探量：深度模式算出的 z 是"你点的那个面的高度"，爪尖默认就停在这个面，
    # 不自动往下扎（扎多深取决于爪型和你点的是顶面还是侧面）。要下探多少由调用方给，
    # 负值=往桌面方向扎，例如点 25mm 方块顶面再给 -1.2 就是爪子落到方块腰部。
    z = est["z"] + float(data.get("grasp_dz", 0.0) or 0.0)

    try:
        # tilt 优先级：请求显式给 > 从当前真实位置反算。
        # 反算是"相机此刻的真实倾角"，用于拍照；但抓取高出目标时，倾角是可以自己挑的
        # （倾角越大 J3 越吃紧，实测 tilt=40° 在 y≈27cm 就直接越限），所以允许覆盖。
        _tq = data.get("tilt")
        tilt = float(_tq) if _tq is not None else _IK.tilt_from_positions(positions)
        angles = _IK.solve(x, y, z=z, wrist=_IK_MAP["wrist"],
                           claw=_IK_MAP["claw"], tilt=tilt)
        raw = _IK.to_positions(angles)
    except Exception as e:
        return {"_err": "逆解失败：%s" % e, "x": round(x, 2), "y": round(y, 2),
                "z": round(z, 2), "tilt": tilt}

    out_positions, clamped = [], []
    for i, p in enumerate(raw):
        lo, hi, _ = POS_RANGES[i]
        q = max(lo, min(hi, int(p)))
        if q != int(p):
            clamped.append(JOINT_NAMES[i])
        out_positions.append(q)

    # ---- 安全闸门：只拦物理上不成立的目标 -----------------------------------
    # 这里曾经有一条 J3_MECH_MAX=820 的硬拒绝，依据是"目标 826 落 827、806 落 816~820"。
    # 实测把这个依据推翻了：同一固件对 838 落 841、840 落位正常，不认 820 这个数；
    # 而且真下发 [462,297,895,203,465,681] 时，固件回的是 OK（不是拒绝），
    # 是 J2/J3/J4 走了一段就停住 —— 属于"这个姿态走不到"，不是"关节号超限"。
    # 拿关节号当闸门会把合法位姿一起挡掉（y≈27cm 那一片就是这么被挡的），所以撤掉。
    #
    # 留下的两条判据都能站住：
    #   1) 抓取点不能在桌面以下 —— 低于 TIP_MIN_Z 就是撞桌面；
    #   2) IK 有没有解 —— 由上面的 try/except 负责，没解直接返回"逆解失败"。
    # J3 只作提示，不再阻断下发。
    hard = ""
    if z < TIP_MIN_Z:
        hard = ("目标 z=%.2fcm 低于桌面安全高度 %.1fcm，继续下去会撞桌面"
                % (z, TIP_MIN_Z))

    mech = ""
    if out_positions[2] > J3_MECH_MAX:
        mech = "J3=%d 偏大，历史上这一档有落不到位的情况" % out_positions[2]
        # tilt 是这套 IK 里换 J3 余量的旋钮：扫一遍给出"改多少度能更省"的建议。
        for _t in (0, 5, 10, 15, 20, 25, 30, 35, 40):
            try:
                a2 = _IK.solve(x, y, z=z, wrist=_IK_MAP["wrist"],
                               claw=_IK_MAP["claw"], tilt=float(_t))
                p2 = [max(POS_RANGES[i][0], min(POS_RANGES[i][1], int(v)))
                      for i, v in enumerate(_IK.to_positions(a2))]
            except Exception:
                continue
            if p2[2] <= J3_MECH_MAX:
                extra["alt_tilt_positions"] = p2
                extra["alt_tilt_deg"] = float(_t)
                mech += "；tilt=%.0f° 时 J3=%d" % (_t, p2[2])
                break

    return {"x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
            "positions": out_positions, "clamped": clamped, "tilt": round(tilt, 2),
            "mode": "depth", "img_w": img_w, "source_positions": positions,
            "mech_warn": mech, "hard_warn": hard, **extra}


def _read_state_positions(retries=4, gap=1.2):
    """读一次真实六路位置（ARM,READ）；拿不到返回 None。"""
    for _ in range(retries):
        try:
            sresp = _HOST.cmd("ARM,READ")
            parts = sresp.split(",")
            if len(parts) >= 8 and parts[0].lstrip("$").startswith("OK"):
                return [int(t) for t in parts[2:8]]
        except Exception:
            pass
        time.sleep(gap)
    return None


def _move_verified(positions, tol=3, tries=3, settle=3.2, duration_ms=2000):
    """下发目标位，并用 ARM,READ 闭环把爪尖真正送到位。

    为什么必须闭环：总线舵机的"实际落位"和"指令"之间有一个**随姿态变化**的偏置
    （实测 J2 每次少 5~9、J3 有时多 11）。1 个位置单位 ≈0.24°，在 25cm 半径上
    就是 1mm，几个关节一叠加就是 1~2cm —— 这正是"点选抓取总差 2cm"的根因。
    不是手眼标定错，也不是坐标系换算错：`arm_ik.forward` 与 `Kinematics.fk`
    算的就是同一个爪尖点、同一组尺寸，数值一致。

    做法：下发 -> 回读真实位置 -> 把 (目标 − 实际) 补进**上一条指令**再下发。
    舵机的响应近似"指令 + 偏置"，所以直接把偏差补进指令就能一次抵掉。

    ⚠️ 只对 J1~J5 做修正：J6 是夹爪，夹住物体时本来就到不了指令值，
    强行修正会一直往物体里顶。

    duration_ms 只影响 $ARM,POS 的五次多项式轨迹时长，默认 2000ms；
    /api/move 的 ms 字段按 600~2500ms 传入，让网页按键和滑杆同走一条平滑轨迹。
    """
    target = [max(POS_RANGES[k][0], min(POS_RANGES[k][1], int(round(p))))
              for k, p in enumerate(positions)]
    cmd = list(target)
    hist = []
    ok_resp = ""
    for i in range(tries):
        # 带 ms 参数：默认 2000ms；600ms 只给网页按键的 20 单位级小步。
        payload = "ARM,POS,%s,%d" % (",".join(str(v) for v in cmd), int(duration_ms))
        try:
            resp = _HOST.cmd(payload)
        except Exception as e:
            return dict(ok=False, error="$ARM,POS 下发失败：%s" % e, history=hist)
        if str(resp).startswith("OK"):
            ok_resp = resp
        time.sleep(settle)
        got = _read_state_positions()
        if got is None:
            hist.append(dict(attempt=i + 1, cmd=cmd, got=None, err="回读不到位置"))
            continue
        err = [got[k] - target[k] for k in range(6)]
        hist.append(dict(attempt=i + 1, cmd=cmd, got=got, err=err, resp=resp))
        if max(abs(e) for e in err[:5]) <= tol:
            # 收敛后回执取最近一条 OK：补正那一步固件常回 ERR,7（"在线但没动"），
            # 那是"已到位置、不用再动"的正常结果，不该当成故障吓人。
            return dict(ok=True, cmd=cmd, got=got, err=err, tries=i + 1,
                        resp=ok_resp or resp, history=hist)
        # 纠偏量会一路累加到 cmd 上，必须裁回软限位内，否则可能把指令推出
        # J1~J5 各自的合法区间，固件那边只会夹回来、白跑一轮。
        cmd = [max(POS_RANGES[k][0], min(POS_RANGES[k][1], cmd[k] - err[k]))
               if k < 5 else cmd[k] for k in range(6)]
    last = hist[-1] if hist else {}
    return dict(ok=False,
                error="%d 次仍未收敛到 ±%d 位置单位（J1~J5）" % (tries, tol),
                cmd=last.get("cmd"), got=last.get("got"),
                err=last.get("err"), tries=tries, history=hist)


@app.route("/api/move", methods=["POST"])
def api_move():
    """直接下发 6 路位置，并做关节空间闭环（唯一实现，动作原语也走这里）。

    为什么要有这个接口：`_move_verified` 的闭环逻辑只能有一份。
    网页点选走 /api/ik/solve 用到它，机器人的动作原语（action_primitives）
    通过 HTTP 也走它 —— 否则两边各写一份"补偏差"，迟早不一致。
    """
    if _HOST is None:
        return jsonify(ok=False, error="串口未连接")
    data = request.get_json(force=True, silent=True) or {}
    pos = data.get("positions")
    if not (isinstance(pos, list) and len(pos) == 6):
        return jsonify(ok=False, error="positions 必须是 6 个元素的数组")
    # HTTP 入口先按 POS_RANGES 钳一次：J4 下限 100、J6 300~681。
    # 不能只等 _move_verified 的纠偏循环去夹——首帧仍会把越界目标发给固件，
    # 读回后再纠偏，既多跑一轮又会把「请求 90」显示成成功。
    pos = [max(POS_RANGES[i][0], min(POS_RANGES[i][1], int(round(p))))
           for i, p in enumerate(pos)]
    # 按键平滑轨迹：前端给 ms；旧调用方不传就仍用 2000ms 定速。
    # 下限 600ms 防止 +20 单位被发成 50ms 级阶跃（那正是旧按键“全速冲”的观感），
    # 上限 2500ms 与 goInit 的公式一致，避免滑杆一次拖太远时等太久。
    try:
        duration_ms = int(data.get("ms", 2000))
    except (TypeError, ValueError):
        duration_ms = 2000
    duration_ms = max(600, min(2500, duration_ms))
    # 有 ms 的是网页按键：$ARM,POS 的 OK 帧本身在轨迹走完后才回，
    # 再等 3.2s 会把一次 +20 拖成两轮 8s；按键路径把机械静置缩到 0.6s。
    # 不带 ms 的旧调用方保持 3.2s，不动它们的到位节奏。
    settle = 0.6 if "ms" in data else 3.2
    mv = _move_verified(pos, settle=settle, duration_ms=duration_ms)
    mv["duration_ms"] = duration_ms
    mv["target"] = [int(round(p)) for p in pos]
    mv.pop("history", None)      # 过程明细不进 HTTP 响应，避免包太大
    return jsonify(mv)


@app.route("/api/ik/solve", methods=["POST"])
def api_ik_solve():
    """像素 (u,v,w,h) -> 桌面 (x,y) -> IK -> 6 路位置。

    apply=False（默认）：只试算，一个字节都不往串口发。
    apply=True：构造 ARM,POS,<p0>..<p5> 下发，并回读一次 $ARM,READ 的瞬时值。

    诚实边界：$ARM,READ 返回的是运动推进中的「当前位置」，不是「已到位确认」；
    到位与否靠页面已有的 1s 轮询 /api/state 持续观察，这里绝不假装确认。
    """
    data = request.get_json(force=True, silent=True) or {}
    u = float(data.get("u", 0))
    v = float(data.get("v", 0))
    img_w = float(data.get("w", 0) or 0) or None

    # 点选只有一条算路：眼在手（深度 + X）。手眼没启用就明确报错，
    # 不再回落到老的平面映射（2026-12-03 删除，理由见 _pick_by_eye 里的注释）。
    if _EYE is None:
        return jsonify(ok=False,
                       error="眼在手链路未启用：%s" % (_EYE_ERROR or
                              "启动时没有加载 handeye_X.json / camera_intrinsics.json"),
                       eye_error=_EYE_ERROR)
    eye = _pick_by_eye(u, v, img_w, data)
    if eye.get("_err"):
        return jsonify(ok=False, error=eye["_err"],
                       positions=eye.get("positions", []),
                       eye_error=eye["_err"])
    out = dict(ok=True, x=eye["x"], y=eye["y"], z=eye["z"],
               positions=eye["positions"], clamped=eye["clamped"],
               applied=False, resp="", mode=eye["mode"], tilt=eye["tilt"],
               solve_path="eye_in_hand", mech_warn=eye.get("mech_warn", ""),
               hard_warn=eye.get("hard_warn", ""))
    for k in ("depth_mm", "depth_n", "depth_rms_mm", "depth_age_s", "depth_error",
              "alt_tilt_positions", "alt_tilt_deg"):
        if k in eye:
            out[k] = eye[k]
    out["note"] = ("眼在手（深度）：用该像素实测距离 %.1f mm 定 3D 点，"
                   "不依赖抓取平面假设" % eye["depth_mm"])

    if not data.get("apply"):
        out["note"] = ((out.get("note", "") + "；仅试算，未下发任何串口命令")
                       .lstrip("；"))
        return jsonify(out)

    if _HOST is None:
        out["ok"] = False
        out["error"] = "串口未连接：试算结果已保留，先点页面「连接」再下发"
        return jsonify(out)

    # 只拦物理上不成立的目标（低于桌面）。J3 偏大现在只是提示，照样下发 ——
    # 判断"走不走得到"是固件和实测的事，不是拿一个关节号一刀切。
    if out.get("hard_warn"):
        out["ok"] = False
        out["error"] = "拒绝下发：" + out["hard_warn"]
        return jsonify(out)

    # 闭环下发：不再"发完就当到了"。落位偏置随姿态变，补一刀才算真到位。
    # 🔴 positions 的唯一来源是 _pick_by_eye() 算出的 eye["positions"]（已存进
    #    out["positions"]）。这里原来写的是裸名 `positions`，本函数里从没赋值过 ——
    #    一旦 apply=True 点选下发就 NameError → HTTP 500，臂根本不动（2026-12-06
    #    静态复查发现）。统一走 out["positions"] 这一份，别再引入第二个变量。
    positions = [int(round(p)) for p in out["positions"]]
    mv = _move_verified(positions)
    out["applied"] = bool(mv.get("ok"))
    out["frame"] = "ARM,POS,%s" % ",".join(str(p) for p in positions)
    out["move_tries"] = mv.get("tries")
    out["state_positions"] = mv.get("got") or []
    if mv.get("ok"):
        out["resp"] = mv.get("resp", "OK")
        out["note"] = ("闭环到位：%d 次收敛，J1~J5 残差 %s 位置单位"
                       % (mv["tries"], [v for v in mv["err"][:5]]))
    else:
        out["resp"] = (mv.get("resp") or "")
        out["error"] = mv.get("error", "闭环下发失败")
        out["ok"] = False
        out["state_positions"] = mv.get("got") or []
        return jsonify(out)

    # 夹爪是否真夹到东西：J6 合到底（≈681）说明爪里是空的。
    # 这一条是被"以为搬成功了、其实方块没动"打出来的，不能再靠猜。
    try:
        j6_cmd = int(positions[5])
        j6_got = int(out["state_positions"][5]) if len(out["state_positions"]) >= 6 else None
        if j6_got is not None:
            if j6_cmd >= CLAW_CLOSED - 10:          # 这一趟是要闭合的
                out["gripped"] = abs(j6_got - CLAW_CLOSED) > 8
                out["grasp_note"] = ("夹住了（J6 停在 %d，回不到全闭 %d）" % (j6_got, CLAW_CLOSED)
                                     if out["gripped"]
                                     else "爪里是空的（J6 已到全闭 %d）" % CLAW_CLOSED)
            else:                                    # 这一趟是要张开的
                out["gripped"] = None
                out["grasp_note"] = "本条是张开动作，不判夹取"
    except Exception as e:
        out["grasp_note"] = "夹取判定跳过：%s" % e

    return jsonify(out)


@app.route("/api/detections")
def api_detections():
    """把 detector_service 的 /detections 代理成同源接口。

    为什么要代理：浏览器直接 fetch 别的端口是跨域；更麻烦的是，手机访问时
    「127.0.0.1」指的是手机自己，会连错机器。走同源代理后由服务端去连，
    地址永远正确，也不依赖对方是否带 CORS 头。
    """
    if not _DETECTIONS_URL:
        return jsonify(ok=False, error="未配置识别服务")
    try:
        with urllib.request.urlopen(_DETECTIONS_URL, timeout=0.5) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        return jsonify(ok=True, data=data)
    except Exception as e:
        return jsonify(ok=False, error=str(e))


@app.route("/video")
def video_feed():
    """本地摄像头 MJPEG 流（仅 --camera 时启用）。

    大白话：MJPEG 就是把一张张 JPEG 照片用固定分隔符串成一条不会结束的响应，
    浏览器 <img> 收到一张显示一张，看起来就是视频。
    规范定义：multipart/x-mixed-replace; boundary=frame，每个 part 带
    Content-Type: image/jpeg 与二进制负载，通过 HTTP 长连接持续推送。
    """
    if _CAM is None:
        return Response("未启用本地摄像头（启动时给 --camera <索引或 /dev/v4l/by-id/... 路径>）", status=503,
                        mimetype="text/plain; charset=utf-8")

    def gen():
        # 快照 + 身份比对：预览被关掉时 _CAM 会被置 None 并换新对象，
        # 直接读全局会在下一轮变成 NoneType 抛错，werkzeug 打一屏堆栈、浏览器只看到 OFFLINE。
        # 这里拿住当前对象，一旦它不再是全局的那个就自己收摊，不报错。
        cam = _CAM
        if cam is None:
            return
        while _CAM is cam:
            jpg = cam.get_jpeg()
            if jpg:
                yield (b"--frame\r\n"
                       b"Content-Type: image/jpeg\r\n"
                       b"Content-Length: " + str(len(jpg)).encode("ascii") + b"\r\n"
                       b"\r\n" + jpg + b"\r\n")
            time.sleep(0.066)   # 约 15 fps 上限，避免空转烧 CPU

    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/cam", methods=["POST"])
def api_cam():
    """本地摄像头预览开关。

    为什么要开关：相机是独占设备，一个进程打开后别人再开会失败。
    手眼标定的 collect 子命令要自己开这台 Gemini E（走 pyorbbecsdk），预览不关它
    必然拿到 OB_USB_STATUS_BUSY。所以给页面一个显式的让路按钮，而不是让人去 kill 进程。
    """
    global _CAM
    data = request.get_json(force=True, silent=True) or {}
    want = bool(data.get("on"))

    if not want:
        if _CAM is not None:
            _CAM.stop()
            _CAM = None
        return jsonify(ok=True, on=False, note="预览已关闭，摄像头已释放")

    if _CAM is not None:
        return jsonify(ok=True, on=True)
    if _CAM_SRC is None:
        return jsonify(ok=False, error="启动时没给 --camera / --orbbec，本地摄像头不可用（外部流用 --video-url）")
    try:
        _CAM = OrbbecStream() if _CAM_SRC == "orbbec" else CameraStream(_CAM_SRC)
        return jsonify(ok=True, on=True)
    except Exception as e:
        return jsonify(ok=False, error=str(e))


def main():
    # global 必须放在函数最前面：下面的 --radial-fix help 要读 _EYE_RADIAL_K 的当前值，
    # 而「用到了才声明 global」在 Python 里是 SyntaxError（used prior to global declaration）。
    global _MODE, _WIFI_ADDR, _CAM, _CAM_SRC, _VIDEO_URL, _DETECTIONS_URL, _HOST, _EYE_RADIAL_K
    global _EYE_RADIAL_BIAS_CM

    ap = argparse.ArgumentParser()
    ap.add_argument("serial", nargs="?", default=None,
                    help="STM32 串口号：Windows 如 COM7，Linux 如 /dev/ttyUSB0；留空自动探测")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--wifi", help="旧式 WiFi client 通道，如 192.168.4.1:9000（ESP 自建热点）")
    ap.add_argument("--tcp-server", type=int, nargs="?", const=9000,
                    metavar="PORT", help="电脑做 TCP server 等 ESP 连入（建议 9000）")
    ap.add_argument("--host", default="0.0.0.0", help="监听地址，默认 0.0.0.0")
    ap.add_argument("--port", type=int, default=5000, help="HTTP 端口，默认 5000")
    ap.add_argument("--camera", default=None, metavar="ID",
                    help="本地摄像头：PC 用索引如 0；鲲鹏用索引或 /dev/v4l/by-id/... "
                         "（节点号会随重插移位，路径不会）")
    ap.add_argument("--orbbec", action="store_true",
                    help="用奥比中光 Gemini E 的 SDK 一体化取流（彩色+已对齐深度，640x360）。"
                         "开了它就不用 --camera：彩色和深度来自同一条 pipeline，"
                         "点选可以读真实深度，不再依赖抓取平面假设")
    ap.add_argument("--video-url", default="",
                    help="鲲鹏阶段用外部 MJPEG 地址，如 http://板IP:8080/video")
    ap.add_argument("--detections-url", default="",
                    help="识别结果 JSON 地址；留空且给了 --video-url 时自动推导 /detections")
    ap.add_argument("--ik-dir", default="~/kunpeng_vision", metavar="DIR",
                    help="A 方案逆解模块目录（需含 arm_ik.py + arm_params.json）；"
                         "默认 ~/kunpeng_vision，找不到只关掉「点选抓取」、不影响主链路")
    ap.add_argument("--eye-in-hand", action="store_true",
                    help="启用眼在手定位（需 handeye_X.json + camera_intrinsics.json）；"
                         "默认关闭，保持旧的「画面→桌面」线性映射")
    ap.add_argument("--handeye-X", default="", metavar="FILE",
                    help="手眼矩阵文件，默认 <ik-dir>/handeye_X.json")
    ap.add_argument("--intrinsics", default="", metavar="FILE",
                    help="相机内参文件，默认 <ik-dir>/camera_intrinsics.json")
    ap.add_argument("--plane-z", type=float, default=None, metavar="CM",
                    help="离线兜底用的抓取平面高度 cm；缺省 None＝眼在手用实测深度，"
                         "不做平面假设（旧机位常数 z=2.0 已作废）")
    ap.add_argument("--radial-fix", type=float, default=None, metavar="K",
                    help="眼在手定位的径向修正系数：默认 %.1f（不修正，旧 1.091 已随"
                         "总线舵机/臂长重标作废）；实测有残余径向偏差时才给值，"
                         "换相机安装/重标手眼 X 后必须重测" % _EYE_RADIAL_K)
    ap.add_argument("--radial-bias", type=float, default=None, metavar="CM",
                    help="径向常数偏置 cm（沿方位角向外为正）：默认 %.2f，"
                         "12-02 抓 19mm 方块实测偏前 0.5cm 定的；"
                         "换相机安装/重标手眼 X/换抓取平面高度后必须重测"
                         % _EYE_RADIAL_BIAS_CM)
    args = ap.parse_args()

    if args.radial_fix is not None:
        _EYE_RADIAL_K = float(args.radial_fix)
    if args.radial_bias is not None:
        _EYE_RADIAL_BIAS_CM = float(args.radial_bias)

    if args.tcp_server is not None:
        _MODE = "wifi_server"
        _WIFI_ADDR = args.tcp_server
        try:
            _HOST = TcpServerHost(_WIFI_ADDR)
            _HOST_STATE.update(connected=True, port="TCP server :%d" % _WIFI_ADDR, error="")
        except Exception as e:
            _HOST_STATE.update(connected=False, error=str(e))
            print("  [警告] 启动 TCP server 失败：%s（可稍后在页面点「连接」重试）" % e)
        chan_desc = "TCP server :%d (等 ESP-01S 连入)" % _WIFI_ADDR
    elif args.wifi:
        _MODE = "wifi"
        host, _, port_s = args.wifi.partition(":")
        wifi_port = int(port_s or 9000)
        _WIFI_ADDR = "%s:%d" % (host, wifi_port)
        try:
            _HOST = TcpHost(host, wifi_port)
            _HOST_STATE.update(connected=True, port=_WIFI_ADDR, error="")
        except Exception as e:
            _HOST_STATE.update(connected=False, error=str(e))
            print("  [警告] 启动时连接 WiFi TCP 失败：%s（可稍后在页面点「连接」重试）" % e)
        chan_desc = "WiFi TCP %s" % _WIFI_ADDR
    else:
        _MODE = "serial"
        # 串口号：命令行给了就用；没给（或写 auto）就自动探测，优先 by-id 稳定别名。
        # 探测不到时的兜底必须分平台：Windows 习惯是 COM7，鲲鹏板上是 /dev/ttyUSB0。
        # 以前不分平台一律写 "COM7"，在板上会打印「串口 COM7 未连接」—— 板子上
        # 根本没有 COM 口，这行字是纯误导（2026-11-28 实测踩到）。
        port = args.serial
        if not port or port == SERIAL_AUTO:
            port = detect_serial_port() or ("COM7" if os.name == "nt" else "/dev/ttyUSB0")
        _HOST_STATE["port"] = port
        _HOST_STATE["baud"] = args.baud
        chan_desc = "串口 %s @ %d baud" % (port, args.baud)
        # 启动即连接。以前这里只记下端口名字、并不真正 open，必须手工 POST /api/open，
        # 忘了就一路「600ms 内未收到任何字节」，很容易被误判成硬件故障（实测踩过）。
        try:
            _HOST = SerialHost(port)
            ping = _HOST.cmd("PING")
            _HOST_STATE.update(connected=True, error="")
            print("  [串口] 已连接 %s，PING -> %s" % (port, ping))
        except Exception as e:
            _HOST_STATE.update(connected=False, error=str(e))
            print("  [警告] 启动时打开串口失败：%s" % e)
            print("         可稍后在页面点「连接」，或 POST /api/open（不传 port 即自动探测）")

    # ---- 视频链路（和串口控制链路完全独立，怎么改都不影响 PING/$ARM）----
    # 优先级：外部 --video-url > 本地 --camera；都不给 = 页面显示占位卡。
    # 只开一个摄像头：给了外部流就绝不再碰本地摄像头（摄像头是独占设备，
    # 开两次会失败；鲲鹏阶段更不能和 detector_service 抢同一个 /dev/video0）。
    if args.video_url:
        _VIDEO_URL = args.video_url.strip()
    elif args.orbbec:
        # 一体化取流：彩色与深度同帧，点选可读真实距离。此时**不再打开 UVC 彩色**，
        # 否则两路抢 USB2.0 带宽，且两路不是同一时刻曝光。
        _CAM_SRC = "orbbec"
        try:
            _CAM = OrbbecStream()
            _VIDEO_URL = "/video"
        except Exception as e:
            print("  [警告] Gemini E 一体化取流启动失败：%s（页面仍可正常控制）" % e)
    elif args.camera is not None:
        _CAM_SRC = args.camera          # 记下来：页面「预览」开关关掉后要能重新打开
        try:
            _CAM = CameraStream(args.camera)
            _VIDEO_URL = "/video"
        except Exception as e:
            # 可选功能失败不能拖垮整个控制页：只告警，网页照常能连串口
            print("  [警告] 本地摄像头启动失败：%s（页面仍可正常控制）" % e)

    # 识别结果：显式给就用；没给但从 .../video 推出来的地址，把末尾换成 /detections。
    # 走本服务的 /api/detections 同源代理，浏览器不用管跨域，
    # 手机端也不会把 127.0.0.1 错指成手机自己。
    # 注意只推导 http(s) 开头的绝对地址：本地 "/video" 是相对路径，不能拿去 urlopen。
    if args.detections_url:
        _DETECTIONS_URL = args.detections_url.strip()
    elif _VIDEO_URL.startswith("http") and _VIDEO_URL.endswith("/video"):
        _DETECTIONS_URL = _VIDEO_URL[:-len("/video")] + "/detections"

    # ---- A 方案逆解（可选功能，失败只告警，绝不拖垮网页服务）----
    # ① 用了什么语法：函数调用 + 模块级全局软引用（_IK 允许是 None）。
    # ② 为什么这么设计：arm_ik.py / arm_params.json 不在板上最小上传集里，
    #    硬 import 会让缺文件时整个 5000 起不来；这里「找不到就只关掉点选抓取」。
    # ③ 不这么写会怎样：一个可选的抓取功能拖垮已跑通的 PING/$ARM/视频链路。
    ik_ok = init_ik(args.ik_dir)
    if ik_ok:
        ik_desc = "已就绪（%s）" % os.path.expanduser(args.ik_dir or "~/kunpeng_vision")
    else:
        ik_desc = "未启用：%s" % _IK_ERROR

    # ---- A+ 眼在手链路（必须显式 --eye-in-hand，默认不碰旧通路）----
    # 依赖 _IK 先加载好：Kinematics 复用它做「位置->角度」，保证标定表只有一份。
    if args.eye_in_hand:
        eye_ok = init_eye_in_hand(args.ik_dir, args.handeye_X, args.intrinsics,
                                  plane_z_cm=args.plane_z)
        if eye_ok:
            eye_desc = "已启用%s" % ("（⚠ 占位数据）" if _EYE_INFO["placeholder"] else "（实测数据）")
        else:
            eye_desc = "未启用：%s" % _EYE_ERROR
    else:
        eye_desc = "未启用（加 --eye-in-hand 开启）"

    print("=" * 56)
    print("机械臂网页遥控已启动")
    print("  通道：%s" % chan_desc)
    print("  网页：http://<本机IP>:%d" % args.port)
    if _VIDEO_URL:
        print("  视频：%s%s" % (_VIDEO_URL, "（本地摄像头）" if _CAM else "（外部流）"))
    else:
        print("  视频：未接入（本地加 --camera <索引或 by-id 路径> ｜ 外部流加 --video-url）")
    if _DETECTIONS_URL:
        print("  识别：%s" % _DETECTIONS_URL)
    print("  逆解：%s" % ik_desc)
    print("  眼在手：%s" % eye_desc)
    if _MODE == "wifi_server":
        print("  提示：电脑先连 ESP 自建热点 并固定 IP 192.168.4.50；"
              "手机/电脑浏览器打开 http://<本机IP>:%d 即可控制" % args.port)
    elif _MODE == "wifi":
        print("  提示：手机/电脑连接 ESP 自建热点 后，在手机浏览器打开： http://<本机IP>:%d" % args.port)
    else:
        print("  提示：手机与电脑连同一 WiFi 后，在手机浏览器打开： http://<本机IP>:%d" % args.port)
    print("=" * 56)
    # 访问日志的过滤已在模块顶部挂到 werkzeug logger 上，这里直接启动即可。
    # 不再用 setLevel(ERROR)：那样会把 "Running on http://...:5000" 一起屏蔽。
    app.run(host=args.host, port=args.port, debug=False)


if __name__ == "__main__":
    main()