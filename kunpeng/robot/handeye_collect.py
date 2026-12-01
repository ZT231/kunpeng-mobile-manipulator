#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手眼标定：自动采集 + 求解 AX=XB（eye-in-hand，相机装在腕上）。

做什么
    1) 按站点清单逐点走位（$ARM,POS），每站停稳后同一时刻取「实测六轴位置」和「相机帧」
    2) 每帧做质量门：ChArUco 40 角点至少 30 个、四边余量够、不碰夹爪、重投影 RMS 达标，不合格当场标记
    3) 用实测位置算正解（臂→基座），用 PnP 算靶标（靶标→相机），跑 calibrateHandEye
    4) 做留一验证（hold-out）+ 靶标在基座系里的散差，两项都过才写 handeye_X.json

为什么要用「实测位置」而不是「下发目标值」
    舵机落位有 ±2~6 个位置单位（0.5~1.4°）的稳定偏置，用目标值算正解会凭空多出这段假误差；
    用 ARM,READ 的实测值，偏置自动进模型。

约定
    bTg = forward_pose(实测位置)            臂基座 <- 腕心
    cTt = solvePnP(棋盘角点)                 相机  <- 靶标
    X   = calibrateHandEye(...)             腕心  <- 相机   （就是要求的东西）
    一致性判据：bTg · X · cTt⁻¹ 应恒等于「靶标在基座系里的位姿」，散差越小越好。

用法
    python3 handeye_collect.py --verify-only      # 只验当前姿态能不能采，不动臂
    python3 handeye_collect.py                    # 跑全部站点并求解
    python3 handeye_collect.py --stations s.json  # 自定义站点

🔴 跑之前必须停掉 web_control，否则它的 1Hz 轮询会跟本脚本抢串口（表现为 ERR,6 / 空回包）。
"""

import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np

try:
    import serial
except ImportError:
    sys.exit("缺少 pyserial：pip3 install pyserial")

# ---------------------------------------------------------------- 硬件参数
PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
BAUD = 115200
CAM = ("/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Orbbec_Gemini_E_RGB_Camera_"
       "AY4L84200W4-video-index0")

# ---- ChArUco 标定板（2026-12-01 打印件实测校准）
# 设计值：200×140mm，9×6 格，格长 20.000mm，marker 15.000mm，白边 10mm，DICT_5X5_100。
# 实测：打印后直尺量 100mm 校验尺得 99.5mm → 整体缩放 99.5%；
#      图案区量得 179×119.5mm，理论 180×120 × 0.995 = 179.1×119.4mm，两个方向各自吻合，
#      说明是打印机等比缩放，不是非等比拉伸。因此格长按 0.995 折算即可。
SQUARES_X, SQUARES_Y = 9, 6          # 格子数；内角点 = (9-1)×(6-1) = 40 个
SQUARE_M = 0.019900                  # 19.900mm = 20.000 × 0.995（实测缩放）
MARKER_M = 0.014925                  # 14.925mm = 0.75 × 格长
ARUCO_DICT_ID = cv2.aruco.DICT_5X5_100
N_CHARUCO_CORNERS = (SQUARES_X - 1) * (SQUARES_Y - 1)   # 40
MIN_CHARUCO_CORNERS = 30             # 40 个角点至少检出 30 个才接受本帧
# 两个 marker 阈值含义完全不同，别混：
#   CHARUCO_MIN_MARKERS 喂给 OpenCV 的 CharucoParameters.minMarkers，
#   合法范围只有 0~2（超出直接抛断言），作用是丢掉「周围没有足够 marker 支撑」的孤立角点。
#   MIN_DETECTED_MARKERS 是本脚本自己的质量门，一帧里认出的 marker 少于它就不收这一站。
CHARUCO_MIN_MARKERS = 2
MIN_DETECTED_MARKERS = 6

# 板对象：坐标系原点在图案区左上角（第一格左上顶点），z=0，单位米。
# 与旧普通棋盘「第一个内角点为原点」不同，但这不影响手眼解：
# 板原点平移 δ 时所有样本的 t 同步平移，A = T_i·T_j⁻¹ 的平移项里 δ 被 R_i·R_iᵀ 消掉。
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_ID)
CHARUCO_BOARD = cv2.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y), SQUARE_M, MARKER_M, ARUCO_DICT)

_CHARUCO_PARAMS = cv2.aruco.CharucoParameters()
_CHARUCO_PARAMS.minMarkers = CHARUCO_MIN_MARKERS
CHARUCO_DETECTOR = cv2.aruco.CharucoDetector(
    CHARUCO_BOARD, _CHARUCO_PARAMS, cv2.aruco.DetectorParameters())

# 内参：设备自报 1920x1080 原始组；960 组是它的精确一半
K1920 = np.array([[1075.43, 0.0, 959.01],
                  [0.0, 1075.43, 537.03],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
K960 = np.array([[537.715, 0.0, 479.505],
                 [0.0, 537.715, 268.515],
                 [0.0, 0.0, 1.0]], dtype=np.float64)
DIST = np.zeros(5, dtype=np.float64)   # 设备未上报畸变，按已校正流处理

# 🔴 必须原生 1920x1080 采集。960x540 是相机的另一种（裁剪/合并）模式，视场与内参都不一样，
#    用它配 960 组内参，实测重投影会从 0.3px 恶化到 2.3px —— 不是模糊，是模型错了。
CAP_W, CAP_H = 1920, 1080

# 质量门（以 960 宽为基准，实际按 SCALE 线性放大）
MIN_MARGIN_PX = 25           # 四边最小余量
GRIPPER_TOP_Y = 340          # 夹爪上沿（960 宽画面里固定占下方约 40%）
MIN_GRIPPER_GAP_PX = 20      # 板底到夹爪的最小间距
MAX_REPROJ_RMS = 0.6         # 重投影 RMS 上限（px）
MAX_POS_DRIFT = 4            # 取帧前后两次读数允许的最大漂移（位置单位）

CFG = {"scale": 1.0, "K": K960, "gripper_y": GRIPPER_TOP_Y,
       "min_margin": MIN_MARGIN_PX, "min_gap": MIN_GRIPPER_GAP_PX}

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- 协议层
def compute_ck(payload):
    ck = 0
    for ch in payload:
        ck ^= ord(ch)
    return ck & 0xFF


def make_frame(payload):
    return ("$%s*%02X\r\n" % (payload, compute_ck(payload))).encode("ascii")


class Bus(object):
    """$ARM 总线：一问一答，回帧以 OK/ERR 开头。"""

    def __init__(self, port=PORT, baud=BAUD):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(0.2)
        self.drain()

    def drain(self):
        self.ser.reset_input_buffer()
        time.sleep(0.05)

    def ask(self, payload, timeout=1.5):
        self.drain()
        self.ser.write(make_frame(payload))
        deadline = time.time() + timeout
        while time.time() < deadline:
            line = self.ser.readline().decode("ascii", "ignore").strip()
            if not line:
                continue
            if line.startswith("$"):
                line = line[1:]
            line = line.split("*")[0].strip()      # 去掉校验和尾巴（如 *2A）
            if line.startswith("OK") or line.startswith("ERR"):
                return line
        return ""

    def close(self):
        self.ser.close()


# ---------------------------------------------------------------- 相机
class Cam(object):
    def __init__(self, src=CAM, width=CAP_W, height=CAP_H):
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError("打不开相机 %s" % src)
        # 🔴 顺序不能反：V4L2 只能在打开后、取帧前协商格式。先设 FOURCC 再设分辨率，
        #    否则会退化成 YUYV，1080p 下帧率暴跌、900x540 下画面发糊。
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fourcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.fourcc = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))
        for _ in range(8):           # UVC 前几帧常是空的/旧的，先丢掉
            self.cap.read()
            time.sleep(0.05)

    def flush(self, n=10):
        """把驱动缓冲里的陈旧帧读掉。

        🔴 这是手眼标定最隐蔽的坑：手臂走位要 4~7 秒，等它停住再取帧，
           拿到的却是缓冲里几秒前（甚至上一站）的画面 —— 于是「位置是本站、
           姿态是上一站」，FK 与相机姿态对不上，标定永远收敛不了。
           CAP_PROP_BUFFERSIZE 在 V4L2 后端基本被忽略（会报 property #38 not supported），
           所以只能在取帧前主动快读若干帧把队列冲干净。
        """
        for _ in range(n):
            self.cap.read()

    def grab(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            raise RuntimeError("取帧失败")
        return frame

    def grab_best(self, n=3, gap=0.06, flush=10):
        """先冲掉旧帧，再连取 n 帧取最锐的 —— 抑制残余微振造成的糊帧。"""
        self.flush(flush)
        best, best_v = None, -1.0
        for _ in range(n):
            f = self.grab()
            v = cv2.Laplacian(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
            if v > best_v:
                best, best_v = f, v
            time.sleep(gap)
        return best, best_v

    def close(self):
        self.cap.release()


# ---------------------------------------------------------------- 视觉
def detect_board(bgr):
    """检测 ChArUco 板 -> (corners/rvec/tvec/R, info dict)。内参与阈值读全局 CFG。

    与普通棋盘的关键差别：角点不是「找交叉点」找出来的，而是先认 ArUco marker，
    再由 marker 的四个角在板坐标系里的已知位置内插出格点。因此即使板部分出画、
    或某几格被夹爪/反光遮住，只要剩下的 marker 够，被遮区域的角点照样能补出来。
    """
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape[:2]
    scale = CFG["scale"]

    ch_corners, ch_ids, mk_corners, mk_ids = CHARUCO_DETECTOR.detectBoard(gray)
    n_ch = 0 if ch_ids is None else int(len(ch_ids))
    n_mk = 0 if mk_ids is None else int(len(mk_ids))
    info = {"found": False, "w": w, "h": h,
            "n_corner": n_ch, "n_marker": n_mk,
            "corner_total": N_CHARUCO_CORNERS}

    if ch_corners is None or n_ch < MIN_CHARUCO_CORNERS:
        info["reason"] = "ChArUco 角点不足（%d/%d，marker %d/27）" % (
            n_ch, N_CHARUCO_CORNERS, n_mk)
        return None, info
    if n_mk < MIN_DETECTED_MARKERS:
        info["reason"] = "marker 太少（%d/27，角点 %d）" % (n_mk, n_ch)
        return None, info

    ids = ch_ids.reshape(-1).astype(np.int32)
    corners = ch_corners.reshape(-1, 1, 2).astype(np.float32)
    pts = corners.reshape(-1, 2).astype(np.float64)

    # 角点 id 就是 chessboardCorners 的行号，取对应三维点。越界说明 OpenCV 版本行为变了，直接拒绝。
    all_obj = CHARUCO_BOARD.getChessboardCorners()
    if all_obj.shape[0] != N_CHARUCO_CORNERS or ids.max() >= all_obj.shape[0] or ids.min() < 0:
        info["reason"] = "角点 id 越界（最大 %d，板只有 %d 个点）" % (
            int(ids.max()), int(all_obj.shape[0]))
        return None, info
    objp = all_obj[ids].astype(np.float64)

    x0, y0 = pts[:, 0].min(), pts[:, 1].min()
    x1, y1 = pts[:, 0].max(), pts[:, 1].max()
    # 余量统一折算到 960 宽基准，方便和阈值比较
    info.update({
        "bbox": [float(x0), float(y0), float(x1), float(y1)],
        "margin_l": float(x0) / scale, "margin_r": float((w - 1) - x1) / scale,
        "margin_t": float(y0) / scale, "margin_b": float((h - 1) - y1) / scale,
        "gripper_gap": float(CFG["gripper_y"] - y1 / scale),
    })

    okp, rvec, tvec = cv2.solvePnP(objp, corners, CFG["K"], DIST,
                                   flags=cv2.SOLVEPNP_ITERATIVE)
    if not okp:
        info["found"] = False
        info["reason"] = "solvePnP 失败"
        return None, info

    proj, _ = cv2.projectPoints(objp, rvec, tvec, CFG["K"], DIST)
    err = np.linalg.norm(proj.reshape(-1, 2) - pts, axis=1)
    R_t2c, _ = cv2.Rodrigues(rvec)
    info.update({
        "reproj_rms": float(np.sqrt((err ** 2).mean())),
        "reproj_max": float(err.max()),
        # 重投影误差随分辨率线性放大，判据统一折算到 960 宽基准再比
        "reproj_rms_n": float(np.sqrt((err ** 2).mean())) / CFG["scale"],
        "dist_mm": float(np.linalg.norm(tvec) * 1000.0),
        "obliquity_deg": float(math.degrees(math.acos(min(1.0, abs(R_t2c[2, 2]))))),
        "found": True,
    })
    return (corners.reshape(-1, 1, 2), ids, rvec, tvec, R_t2c), info


def gate(info):
    """质量门：返回 (通过?, 原因列表)。"""
    bad = []
    if not info.get("found"):
        return False, [info.get("reason", "未检出棋盘")]
    if min(info["margin_l"], info["margin_r"], info["margin_t"], info["margin_b"]) < MIN_MARGIN_PX:
        bad.append("四边余量不足(最小 %.0fpx)" % min(
            info["margin_l"], info["margin_r"], info["margin_t"], info["margin_b"]))
    if info["gripper_gap"] < MIN_GRIPPER_GAP_PX:
        bad.append("板底离夹爪仅 %.0fpx" % info["gripper_gap"])
    if info.get("reproj_rms_n", info["reproj_rms"]) > MAX_REPROJ_RMS:
        bad.append("重投影 RMS %.2fpx(960基准) 超标" % info.get("reproj_rms_n", info["reproj_rms"]))
    return (len(bad) == 0), bad


# ---------------------------------------------------------------- 标定几何
def load_ik():
    sys.path.insert(0, HERE)
    from arm_ik import ArmIK
    return ArmIK(os.path.join(HERE, "arm_params.json"))


def load_kin():
    """加载消费端那套运动学（handeye_geometry.Kinematics）。

    🔴 必须和网页点选用同一个 FK，否则 X 落在另一套末端系里，白标一遍。
       两套 FK 的真实差别（2026-11-30 实测确认）：
         arm_ik.forward_pose : 原点 = 腕心，z 轴 = 工具轴（朝下），不含 wrist_ecc
         Kinematics.fk       : 原点 = 爪尖（多 L3），x 轴 = 工具轴，含 wrist_ecc
       两者的末端系相差一个循环置换 R = [[0,1,0],[0,0,1],[1,0,0]] 外加约 1cm 平移。
       差 1cm 正好等于我们想要的精度，所以不能事后换算，只能一开始就用消费端的 FK。
    """
    sys.path.insert(0, HERE)
    from handeye_geometry import Kinematics
    return Kinematics(os.path.join(HERE, "arm_params.json"), ik=load_ik())


def pose_from_positions(kin, positions):
    """6 路实测位置 -> (R_base_end, t_base_end[m])，末端系与消费端一致。"""
    T = np.asarray(kin.fk_positions(positions), dtype=float)
    return T[:3, :3].copy(), T[:3, 3].copy() / 100.0


def board_pose_in_base(R_bg, t_bg, R_c2t, t_c2t, X):
    """靶标在基座系里的位姿：bTt = bTg · X · cTt。

    🔴 是连乘，不是乘 (cTt)⁻¹。cTt 已经就是「靶标在相机系」，它的逆是「相机在靶标系」，
       乘逆得到的是 bTt 的逆（靶标→基座反过来），会凭空造出几百 mm 的散差。
    """
    R_bc = R_bg @ X[:3, :3]
    t_bc = t_bg + R_bg @ X[:3, 3]
    R = R_bc @ R_c2t
    t = t_bc + R_bc @ t_c2t
    return R, t


def rotation_angle_deg(R):
    c = (np.trace(R) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def rotvec(R):
    """旋转矩阵 -> 旋转向量（轴*角，弧度）。"""
    c = (np.trace(R) - 1.0) / 2.0
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return v * (ang / (2.0 * math.sin(ang)))


def solve(samples, method_name="PARK", method=None):
    """解 AX=XB（Park & Martin 闭式解）。

    为什么自己写而不用 cv2.calibrateHandEye：板上是 OpenCV 5.0.0，Python 绑定里
    该函数已被移除（只留下 CALIB_HAND_EYE_* 常量）。自实现的好处是不受版本影响，
    而且能用合成数据自检（见 --selftest）。

    原理：
        约束是 bTg_i · X · cTt_i = bTg_j · X · cTt_j（靶标在基座系不动），X = gTc
        整理成标准形 A·X = X·B，其中 A 是「夹爪相对运动」、B 是「相机相对运动」：
            A = (bTg_i)⁻¹ bTg_j = R_bg_iᵀ R_bg_j     t_a = R_bg_iᵀ (t_bg_j − t_bg_i)
            B = cTt_i (cTt_j)⁻¹ = R_i R_jᵀ           t_b = t_i − R_i R_jᵀ t_j
        旋转：R_x 把 B 的转轴映射到 A 的转轴 —— 对 Σβαᵀ 做 SVD 取正交解
        平移：(R_a − I) t_x = R_x t_b − t_a，全部站点对堆起来最小二乘

        🔴 B 的乘法顺序不能反，也不能把 cTt 当 gTc 用。早先写成 R_iᵀ·R_j 时：
          取逆不改变转角，「配对转角核对」照样通过（那是它的盲区），
          但逐站靶标散差 15°、留一 15mm，求解器本身却「合法」地返回一个 X。
          判据：合成数据自检必须 0.0000°；实采后逐站靶标散差应 <3mm。
    """
    n = len(samples)
    M = np.zeros((3, 3))
    rows, rhs = [], []
    for i in range(n):
        for j in range(i + 1, n):
            Ra = samples[i]["R_bg"].T @ samples[j]["R_bg"]
            ta = samples[i]["R_bg"].T @ (samples[j]["t_bg"] - samples[i]["t_bg"])
            Rb = samples[i]["R_t2c"] @ samples[j]["R_t2c"].T
            tb = samples[i]["t_t2c"] - Rb @ samples[j]["t_t2c"]
            al, be = rotvec(Ra), rotvec(Rb)
            if np.linalg.norm(al) < 1e-6 or np.linalg.norm(be) < 1e-6:
                continue
            M += np.outer(al, be)
            rows.append(Ra - np.eye(3))
            rhs.append(("pending", ta, tb))
    U, S, Vt = np.linalg.svd(M)
    # 🔴 取向是 U@Vt，不是 Vtᵀ@Uᵀ。本地合成数据实测：U@Vt 误差 0.0000°，
    #    反过来给的是逆矩阵（误差 137~177°，正好差一个转置）。
    Rx = U @ Vt
    if np.linalg.det(Rx) < 0:
        Vt[-1] *= -1
        Rx = U @ Vt

    A = np.vstack(rows)
    b = np.hstack([Rx @ tb - ta for (_, ta, tb) in rhs])
    tx = np.linalg.lstsq(A, b, rcond=None)[0]

    X = np.eye(4)
    X[:3, :3] = Rx
    X[:3, 3] = tx
    return X


def selftest(n=12, seed=7):
    """合成数据自检：靶标在基座系固定，随机抓取位姿，按 cTt = X⁻¹·bTg⁻¹·bTt 造数据。

    数据生成路径与真实采集完全同构（都是「臂动、靶不动」），所以能抓出
    B 的乘法顺序写反这类结构性错；只造 A/B 对再解，是抓不出来的。
    """
    rng = np.random.RandomState(seed)
    def rand_R(scale):
        v = rng.randn(3); v /= np.linalg.norm(v)
        return cv2.Rodrigues(v * scale)[0]
    X_true = np.eye(4)
    X_true[:3, :3] = rand_R(1.2)
    X_true[:3, 3] = rng.randn(3) * 0.05
    bTt = np.eye(4)
    bTt[:3, :3] = rand_R(0.4)
    bTt[:3, 3] = np.array([0.05, 0.01, -0.10])

    samples = []
    for _ in range(n):
        A = np.eye(4)
        A[:3, :3] = rand_R(0.5)
        A[:3, 3] = rng.randn(3) * 0.2
        cTt = np.linalg.inv(X_true) @ np.linalg.inv(A) @ bTt
        samples.append({"R_bg": A[:3, :3], "t_bg": A[:3, 3],
                        "R_t2c": cTt[:3, :3], "t_t2c": cTt[:3, 3]})
    X = solve(samples)
    dR = rotation_angle_deg(X[:3, :3].T @ X_true[:3, :3])
    dt = np.linalg.norm(X[:3, 3] - X_true[:3, 3]) * 1000.0
    st = consistency(samples, X)
    print("自检：姿态误差 %.4f°  平移误差 %.4f mm  靶标散差 %.4fmm/%.4f°"
          % (dR, dt, st["max_dev_mm"], st["max_rot_deg"]))
    return dR < 0.01 and dt < 0.01 and st["max_dev_mm"] < 0.01


def consistency(samples, X):
    """靶标在基座系里的散差：平移标准差(mm) / 最大偏离(mm) / 姿态最大偏离(°)。"""
    ts, Rs = [], []
    for s in samples:
        R, t = board_pose_in_base(s["R_bg"], s["t_bg"], s["R_t2c"], s["t_t2c"], X)
        ts.append(t)
        Rs.append(R)
    ts = np.asarray(ts)
    mean_t = ts.mean(axis=0)
    d = np.linalg.norm(ts - mean_t, axis=1) * 1000.0
    max_rot = 0.0
    for R in Rs:
        max_rot = max(max_rot, rotation_angle_deg(Rs[0].T @ R))
    return {"std_mm": float(d.std()), "max_dev_mm": float(d.max()),
            "max_rot_deg": float(max_rot), "center_mm": mean_t.tolist()}


def holdout(samples, method=None):
    """留一验证：去掉第 i 站求 X，用该站算靶标位姿，看跟其余站均值差多少。"""
    out = []
    n = len(samples)
    if n < 5:
        return out
    for i in range(n):
        rest = samples[:i] + samples[i + 1:]
        try:
            X = solve(rest)
        except Exception:
            continue
        stats = consistency(rest, X)
        R, t = board_pose_in_base(samples[i]["R_bg"], samples[i]["t_bg"],
                                  samples[i]["R_t2c"], samples[i]["t_t2c"], X)
        dev = np.linalg.norm(np.asarray(t) - np.asarray(stats["center_mm"])) * 1000.0
        out.append({"idx": i, "dev_mm": float(dev)})
    return out


# ---------------------------------------------------------------- 验收
# 两条采集路径（实采 / --from-json 重算）共用同一套判据，避免出现两种口径。
LIM_STD_MM = 1.5      # 靶标散差标准差
LIM_DEV_MM = 3.5      # 靶标最大偏离：单站贴合误差、限位处连杆变形带来的跳动
LIM_ROT_DEG = 1.5     # 姿态最大偏离：PnP 角精度 + J4/J5 背隙的噪声底（实测 0.74~1.12°）
LIM_HO_MM = 5.0       # 留一最大：换一个没见过的姿态还能落到多准，这是主判据
LIM_REPROJ_PX = 1.5   # 单站重投影


def accept(st, ho_max, reproj_px):
    """返回 (是否通过, 逐条结果文本)。留一是主判据，其余是数据质量下限。"""
    checks = [("散差std", st["std_mm"], LIM_STD_MM, "mm"),
              ("最大偏离", st["max_dev_mm"], LIM_DEV_MM, "mm"),
              ("姿态", st["max_rot_deg"], LIM_ROT_DEG, "°"),
              ("留一", ho_max, LIM_HO_MM, "mm"),
              ("重投影", reproj_px, LIM_REPROJ_PX, "px")]
    ok = all(v <= lim for _, v, lim, _u in checks)
    txt = " ".join("%s%.2f%s%s" % (n, v, u, "✓" if v <= lim else "✗")
                   for n, v, lim, u in checks)
    return ok, txt


def refine(samples, X0, iters=60, w_rot=0.3, damp=0.8):
    """在 Park-Martin 闭式解之上做联合优化：X 与靶标位姿 bTt 一起调。

    为什么还要这一步：闭式解只让旋转方程严格成立，平移是「事后最小二乘」，
    两者不同权；实测闭式解的靶标姿态残差 0.76°，迭代后能压到噪声底。
    目标：Σ_i ‖ bTg_i·X·cTt_i − bTt ‖，旋转按 w_rot(=0.3m/rad) 折算成米，
    这样 1 rad 的姿态误差与 0.3 m 的平移误差同权，量纲一致才不会一边压倒另一边。

    只用 numpy/cv2，不引 scipy（板上没有，也不值得为这个装）。
    """
    def board(X, s):
        R_bc = s["R_bg"] @ X[:3, :3]
        R = R_bc @ s["R_t2c"]
        t = s["t_bg"] + s["R_bg"] @ X[:3, 3] + R_bc @ s["t_t2c"]
        return R, t

    R_t0, t_t0 = board(X0, samples[0])
    x = np.concatenate([cv2.Rodrigues(X0[:3, :3])[0].ravel(), X0[:3, 3],
                        cv2.Rodrigues(R_t0)[0].ravel(), t_t0])

    def unpack(v):
        X = np.eye(4)
        X[:3, :3] = cv2.Rodrigues(v[0:3].reshape(3, 1))[0]
        X[:3, 3] = v[3:6]
        Rt = cv2.Rodrigues(v[6:9].reshape(3, 1))[0]
        return X, Rt, v[9:12]

    def resid(v):
        X, Rt, tt = unpack(v)
        out = []
        for s in samples:
            R, t = board(X, s)
            out.append(np.concatenate([cv2.Rodrigues(R.T @ Rt)[0].ravel() * w_rot,
                                       t - tt]))
        return np.concatenate(out)

    r0 = resid(x)
    for _ in range(iters):
        J = np.zeros((len(r0), 12))
        for k in range(12):
            xp = x.copy()
            xp[k] += 1e-7
            J[:, k] = (resid(xp) - r0) / 1e-7
        dx = np.linalg.lstsq(J, -r0, rcond=None)[0]
        x = x + damp * dx
        r0 = resid(x)
        if np.linalg.norm(dx) < 1e-10:
            break
    X, _, _ = unpack(x)
    return X


def diag(samples, X=None):
    """定位散差来源：比较「FK 相对旋转角」与「相机实测相对旋转角」。

    为什么先看角度：相对旋转的**转角**与 X 无关（共轭不改变转角），
    所以这一项对不上的话，直接就是 FK 或 PnP 的错，不用等求解。
    按运动类型分组，能把「偏航轴比例错」和「俯仰轴比例错」分开。
    """
    n = len(samples)
    groups = {"仅J1变": [], "仅J2/J3变": [], "两者都变": []}
    for i in range(n):
        for j in range(i + 1, n):
            pi, pj = samples[i]["positions"], samples[j]["positions"]
            d1 = abs(pi[0] - pj[0])
            d23 = max(abs(pi[1] - pj[1]), abs(pi[2] - pj[2]))
            Ra = samples[i]["R_bg"].T @ samples[j]["R_bg"]
            Rb = samples[i]["R_t2c"].T @ samples[j]["R_t2c"]
            aa, ab = rotation_angle_deg(Ra), rotation_angle_deg(Rb)
            if d23 <= 3 and d1 > 5:
                g = "仅J1变"
            elif d1 <= 3 and d23 > 5:
                g = "仅J2/J3变"
            else:
                g = "两者都变"
            groups[g].append((aa, ab, i, j))
    print("  配对转角核对（转角与 X 无关，对不上就是 FK/PnP 的错）")
    for g, v in groups.items():
        if not v:
            continue
        diffs = np.array([b - a for a, b, _, _ in v])
        print("    %-8s %2d 对  FK %5.2f°  相机 %5.2f°  差 平均%+.2f° 最大%+.2f°"
              % (g, len(v), np.mean([a for a, _, _, _ in v]),
                 np.mean([b for _, b, _, _ in v]), diffs.mean(), np.max(np.abs(diffs))))
        k = int(np.argmax(np.abs(diffs)))
        print("        最差 站%d-站%d 差 %+.2f°" % (v[k][2] + 1, v[k][3] + 1, diffs[k]))

    print("  逐站：tilt | 板法向与光轴夹角 | 板心距")
    for s in samples:
        axis = s["R_t2c"][:, 2]
        cosv = abs(float(axis[2]))
        ang = math.degrees(math.acos(max(-1.0, min(1.0, cosv))))
        print("    站%-2d tilt=%6.1f°  夹角=%5.1f°  距=%6.1fmm"
              % (s["idx"] + 1, s.get("tilt", float("nan")), ang, s["dist_mm"]))
    if X is not None:
        print("  逐站旋转残差（与站1的 bTg·X·cTt 相比，应与基座系靶标位姿同量级）")
        Rs = [s["R_bg"] @ X[:3, :3] @ s["R_t2c"] for s in samples]
        for k, s in enumerate(samples):
            print("    站%-2d %6.2f°" % (s["idx"] + 1, rotation_angle_deg(Rs[0].T @ Rs[k])))


# ---------------------------------------------------------------- 站点
DEFAULT_STATIONS = [
    [447, 624, 806, 33, 467, 672],
    [447, 604, 826, 33, 467, 672],
    [447, 644, 806, 33, 467, 672],
    [466, 624, 806, 33, 467, 672],
    [466, 604, 826, 33, 467, 672],
    [466, 644, 806, 33, 467, 672],
    [484, 624, 806, 33, 467, 672],
    [484, 604, 826, 33, 467, 672],
    [484, 644, 806, 33, 467, 672],
    [503, 624, 806, 33, 467, 672],
    [503, 604, 826, 33, 467, 672],
    [503, 644, 806, 33, 467, 672],
]


def read_positions(bus, tries=3):
    for _ in range(tries):
        r = bus.ask("ARM,READ", timeout=1.5)
        if r.startswith("OK,POS,"):
            try:
                return [int(v) for v in r.split(",")[2:8]]
            except ValueError:
                pass
        time.sleep(0.35)
    return None


def wait_stable(bus, timeout=30.0, tol=1, need=5, gap=0.45):
    """等到连续 need 次读数一致（≤tol）才算到位，默认覆盖约 2 秒静止窗口。

    为什么不能只靠 sleep：实测一次 40 单位的走位要 4~7 秒（固件 ≥70℃ 限速到 40%），
    定时睡醒再抓帧就是一张运动模糊图（重投影从 0.3px 恶化到 2.5px）。
    为什么要连续 5 次：读到过「两次巧合相等、随后又爬 5 个单位」的情况，
    两次判据会提前收工，那 5 个单位≈1.2° 直接进 FK。
    """
    t0 = time.time()
    prev = read_positions(bus)
    if prev is None:
        return None, time.time() - t0
    streak = 1
    while time.time() - t0 < timeout:
        time.sleep(gap)
        cur = read_positions(bus)
        if cur is None:
            continue
        if max(abs(a - b) for a, b in zip(prev, cur)) <= tol:
            streak += 1
            prev = cur
            if streak >= need:
                return cur, time.time() - t0
        else:
            streak = 1
            prev = cur
    return prev, time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--verify-only", action="store_true", help="只验当前姿态，不动臂")
    ap.add_argument("--selftest", action="store_true", help="只跑合成数据自检，不碰硬件")
    ap.add_argument("--stations", default="", help="站点 JSON（[[6 个位置], ...]）")
    ap.add_argument("--settle", type=float, default=0.9, help="到位后额外沉降秒数")
    ap.add_argument("--from-json", default="", help="不碰硬件，从已存样本重算（含迭代优化）")
    ap.add_argument("--write", action="store_true",
                    help="把结果写成下游能读的 handeye_X.json / camera_intrinsics.json")
    ap.add_argument("--out", default=os.path.join(HERE, "handeye_samples.json"))
    args = ap.parse_args()

    if args.selftest:
        return 0 if selftest() else 1

    if args.from_json:
        d = json.load(open(args.from_json))
        samples = []
        for s in d["samples"]:
            s2 = dict(s)
            for k in ("R_bg", "t_bg", "R_t2c", "t_t2c"):
                s2[k] = np.asarray(s[k], float)
            samples.append(s2)
        print("载入 %d 站样本（%s）" % (len(samples), args.from_json))
        X0 = solve(samples)
        X = refine(samples, X0)
        results = []
        for tag, XX in (("闭式解", X0), ("迭代后", X)):
            st = consistency(samples, XX)
            ho = holdout(samples)
            devs = [h["dev_mm"] for h in ho] if ho else [float("nan")]
            print("\n[%s] X 平移 = (%.2f, %.2f, %.2f) cm  |t| = %.2f cm"
                  % (tag, XX[0, 3] * 100, XX[1, 3] * 100, XX[2, 3] * 100,
                     np.linalg.norm(XX[:3, 3]) * 100))
            print("    散差 std=%.2fmm 最大=%.2fmm 姿态=%.3f°  留一 平均=%.2f 最大=%.2fmm"
                  % (st["std_mm"], st["max_dev_mm"], st["max_rot_deg"],
                     np.mean(devs), np.max(devs)))
            print("    X 旋转矩阵:\n%s" % np.array2string(XX[:3, :3], precision=4,
                                                          suppress_small=True))
            results.append((tag, XX, st, np.mean(devs), np.max(devs)))

        if args.write:
            tag, XX, st, ho_mean, ho_max = results[-1]
            reproj = max(x["reproj_rms"] for x in samples)
            ok, detail = accept(st, ho_max, reproj)
            print("\n验收判据：%s" % detail)
            xj = {
                "X_matrix": XX.tolist(),
                "valid": bool(ok),
                "status": "OK" if ok else "REJECTED",
                "method": tag + " / Park-Martin + 联合迭代",
                "units": "m",
                "X_translation_cm": (XX[:3, 3] * 100).tolist(),
                "X_translation_norm_cm": float(np.linalg.norm(XX[:3, 3]) * 100),
                "target_pose_in_base": {
                    "std_mm": st["std_mm"], "max_dev_mm": st["max_dev_mm"],
                    "max_rot_deg": st["max_rot_deg"],
                    "center_m": st["center_mm"],
                },
                "holdout_mm": {"mean": ho_mean, "max": ho_max},
                "n_samples": len(samples),
                "image_size": [CAP_W, CAP_H],
                "board": {"type": "charuco",
                          "squares_x": SQUARES_X, "squares_y": SQUARES_Y,
                          "square_m": SQUARE_M, "marker_m": MARKER_M,
                          "dict": "DICT_5X5_100",
                          "n_corners": N_CHARUCO_CORNERS,
                          "min_corners": MIN_CHARUCO_CORNERS},
                "note": ("眼在手 X = gTc（相机在腕部坐标系里的位姿）。采集时相机原生 1920x1080，"
                         "内参见 camera_intrinsics.json。板为 ChArUco 9x6，格长 19.900mm"
                         "（打印实测 100mm 尺 99.5mm 折算），marker 14.925mm。"
                         "留一验证用「去掉一站重新解、再预测该站靶标位姿」的方式，"
                         "衡量换姿态后的真实定位误差。"),
            }
            pj = os.path.join(HERE, "handeye_X.json")
            with open(pj, "w", encoding="utf-8") as f:
                json.dump(xj, f, indent=2, ensure_ascii=False)
            kj = {
                "camera_matrix": K1920.tolist(),
                "dist_coeff": [0.0, 0.0, 0.0, 0.0, 0.0],
                "image_size": [1920, 1080],
                "placeholder": False,
                "note": ("奥比中光 Gemini E 的 RGB 通道，原生 1920x1080 MJPG 实测。"
                         "设备不上报畸变系数，按全零处理；重投影 0.8px 说明零畸变假设成立。"
                         "960x540 是该相机的另一档原生模式，视场与内参都不同，不能拿这组内参缩放使用。"),
            }
            pk = os.path.join(HERE, "camera_intrinsics.json")
            with open(pk, "w", encoding="utf-8") as f:
                json.dump(kj, f, indent=2, ensure_ascii=False)
            print("\n已写 %s\n已写 %s   验收：%s"
                  % (pj, pk, "通过" if ok else "不通过（不要接入点选链路）"))
            return 0 if ok else 4
        return 0

    ik = load_ik()
    kin = load_kin()          # 末端位姿一律走消费端 FK，见 load_kin() 的说明
    bus = Bus()
    cam = Cam()
    scale = cam.w / 960.0
    CFG.update({"scale": scale,
                "K": K1920 if cam.w >= 1900 else K960,
                "gripper_y": GRIPPER_TOP_Y * scale,
                "min_margin": MIN_MARGIN_PX,
                "min_gap": MIN_GRIPPER_GAP_PX})
    print("[相机] %dx%d %s  scale=%.3f  内参 f=%.1f"
          % (cam.w, cam.h, cam.fourcc, scale, CFG["K"][0, 0]))

    try:
        temp = bus.ask("ARM,TEMP", timeout=1.5)
        print("[温度] %s" % (temp or "读不到"))
        # 🔴 J5 测温已知异常：2026-11-30 实测，把 J5 滚 60°（负载方向彻底改变）温度 4 分钟纹丝不动
        #    恒定 73~75℃，同期间 J2 降 2℃、J3 降 3℃。判断为该轴温度读数卡死。
        #    因此只用它做「明显过热」的粗判，阈值放宽到 78℃，超过才停。
        if temp.startswith("OK,TEMP,"):
            temps = [int(v) for v in temp.split(",")[2:8]]
            if max(temps) >= 60:
                print("  ⚠ 有轴 ≥60℃，固件会限到 40% 速，动作变慢属正常")
            if max(temps) >= 78:
                print("🔴 有轴 ≥78℃，接近 80℃ 锁停，先散热再采")
                return 2

        if args.verify_only:
            pos = read_positions(bus)
            print("[当前] %s" % pos)
            res, info = detect_board(cam.grab())
            print("[画面] %s" % json.dumps(
                {k: (round(v, 2) if isinstance(v, float) else v)
                 for k, v in info.items() if k != "bbox"}, ensure_ascii=False))
            okq, bad = gate(info)
            print("[质量门] %s %s" % ("通过" if okq else "不通过", "；".join(bad)))
            return 0 if okq else 1

        stations = DEFAULT_STATIONS
        if args.stations:
            with open(args.stations) as f:
                stations = json.load(f)

        samples, rejected = [], []
        for idx, st in enumerate(stations):
            payload = "ARM,POS,%s,2000" % ",".join(str(v) for v in st)
            r = bus.ask(payload, timeout=4.0)
            print("\n[%2d/%d] %s -> %s" % (idx + 1, len(stations), payload, r or "无回包"))
            if not (r.startswith("OK") or r.startswith("ERR,2")):
                pass
            time.sleep(0.3)          # 到位后再停一拍，让残余振动画说完

            p1, waited = wait_stable(bus, timeout=30.0)
            if p1 is None:
                print("      读位置失败，跳过本点")
                rejected.append({"idx": idx, "station": st, "why": "读位置失败"})
                continue
            print("      到位用时 %.1fs" % waited)
            frame, sharp = cam.grab_best()
            res, info = detect_board(frame)
            info["sharp"] = sharp
            p2 = read_positions(bus)
            if p2 is None:
                print("      复读位置失败，跳过本点")
                rejected.append({"idx": idx, "station": st, "why": "复读失败"})
                continue

            drift = max(abs(a - b) for a, b in zip(p1, p2))
            okq, bad = gate(info)
            if drift > MAX_POS_DRIFT:
                bad.append("取帧期间位置漂移 %d 单位" % drift)
                okq = False

            brief = ("检出 %d/%d角 %d/27标 余量%.0fpx/重投影%.2fpx/清晰%.0f" % (
                info.get("n_corner", 0), info.get("corner_total", N_CHARUCO_CORNERS),
                info.get("n_marker", 0),
                min(info.get("margin_l", 0), info.get("margin_r", 0),
                    info.get("margin_t", 0), info.get("margin_b", 0)),
                info.get("reproj_rms", 0), info.get("sharp", 0))) if info.get("found") else (
                "未检出：" + info.get("reason", "?"))
            print("      位置 %s  漂移 %d  %s  %s" % (
                p1, drift, brief, "✅" if okq else "❌ " + "；".join(bad)))

            if not okq:
                rejected.append({"idx": idx, "station": st, "why": bad, "info": info})
                continue

            corners, corner_ids, rvec, tvec, R_t2c = res
            R_bg, t_bg = pose_from_positions(kin, p1)
            samples.append({
                "idx": idx, "station": st, "positions": p1,
                "R_bg": R_bg, "t_bg": t_bg,
                "R_t2c": R_t2c, "t_t2c": np.asarray(tvec).reshape(3),
                "reproj_rms": info["reproj_rms"], "dist_mm": info["dist_mm"],
                "tilt": float(ik.tilt_from_positions(p1)),
                "corners": corners.reshape(-1, 2).tolist(),
                "corner_ids": corner_ids.reshape(-1).tolist(),
                "n_corner": info["n_corner"], "n_marker": info["n_marker"],
            })

            if (idx + 1) % 3 == 0:      # 每 3 站查一次温度，逼近锁停就收工，已采的保留
                t = bus.ask("ARM,TEMP", timeout=1.5)
                if t.startswith("OK,TEMP,"):
                    tmax = max(int(v) for v in t.split(",")[2:8])
                    print("      [温度] %s  峰值 %d℃" % (t, tmax))
                    if tmax >= 78:
                        print("      🔴 逼近 80℃ 锁停，提前收工")
                        break

        print("\n采集结果：合格 %d 站 / 拒收 %d 站" % (len(samples), len(rejected)))
        for r in rejected:
            print("   ❌ 站 %d %s：%s" % (r["idx"] + 1, r["station"], r["why"]))

        if len(samples) < 5:
            print("🔴 合格站点不足 5 个，无法求解。先修姿态/构图再来。")
            return 3

        name, m = "PARK-MARTIN", None
        X = solve(samples)
        s = consistency(samples, X)
        print("\n求解（Park-Martin 闭式解）")
        print("  靶标在基座系散差：平移std=%.2fmm  最大偏离=%.2fmm  姿态最大偏离=%.3f°"
              % (s["std_mm"], s["max_dev_mm"], s["max_rot_deg"]))
        print("  X 平移 = (%.2f, %.2f, %.2f) cm" % tuple(X[:3, 3] * 100))
        print("  最大重投影 = %.2fpx" % max(x["reproj_rms"] for x in samples))

        diag(samples, X)

        ho = holdout(samples, m)
        if ho:
            devs = [h["dev_mm"] for h in ho]
            print("留一验证 %d 折：平均 %.2fmm  最大 %.2fmm" % (len(devs), np.mean(devs), np.max(devs)))

        # ---- 落盘
        out = {
            "method": name,
            "X": X.tolist(),
            "units": "m（X 的平移以米为单位，这里统一成 cm 便于人工核对）",
            "X_translation_cm": (X[:3, 3] * 100.0).tolist(),
            "n_samples": len(samples),
            "consistency": s,
            "holdout_mm": {"mean": float(np.mean(devs)) if ho else None,
                           "max": float(np.max(devs)) if ho else None},
            "max_reproj_rms": float(max(x["reproj_rms"] for x in samples)),
            "samples_brief": [{"idx": x["idx"], "pos": x["positions"],
                               "dist_mm": round(x["dist_mm"], 1),
                               "reproj": round(x["reproj_rms"], 3)} for x in samples],
            "samples": [{"idx": x["idx"], "positions": x["positions"],
                         "tilt": x.get("tilt"),
                         "R_bg": np.asarray(x["R_bg"]).tolist(),
                         "t_bg": np.asarray(x["t_bg"]).tolist(),
                         "R_t2c": np.asarray(x["R_t2c"]).tolist(),
                         "t_t2c": np.asarray(x["t_t2c"]).tolist(),
                         "dist_mm": x["dist_mm"], "reproj_rms": x["reproj_rms"]}
                        for x in samples],
        }
        with open(args.out, "w") as f:
            json.dump(out, f, indent=2, ensure_ascii=False)
        print("\n已写 %s" % args.out)
        print("X 平移 = (%.2f, %.2f, %.2f) cm" % tuple(X[:3, 3] * 100))
        print(json.dumps({"consistency": s, "holdout": out["holdout_mm"]}, ensure_ascii=False, indent=2))

        # 判据
        ok, detail = accept(s, (np.max(devs) if ho else float("nan")),
                            max(x["reproj_rms"] for x in samples))
        print("\n验收判据：%s" % detail)
        return 0 if ok else 4
    finally:
        cam.close()
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
