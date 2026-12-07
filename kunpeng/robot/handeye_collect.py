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
    一致性判据：bTg · X · cTt 应恒等于「靶标在基座系里的位姿」，散差越小越好。

用法
    python3 handeye_collect.py --verify-only      # 只验当前姿态能不能采，不动臂
    python3 handeye_collect.py                    # 跑全部站点并求解
    python3 handeye_collect.py --stations s.json  # 自定义站点

🔴 跑之前必须停掉 web_control，两条原因：
   1) 它的 1Hz 轮询会跟本脚本抢串口（表现为 ERR,6 / 空回包）；
   2) 它启动时带 --orbbec，一直占着相机，本脚本再开会拿到 OB_USB_STATUS_BUSY。
   停：pkill -f web_control.py；标定完要恢复网页再照原命令拉起。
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
# 串口号：不写死 by-id 全名。CH341 的 by-id 名由芯片内部字符串决定，
# 不同批次/不同内核会给出 usb-1a86_USB_Serial-... 或 usb-1a86_USB2.0-Serial-...，
# 写死全名换台设备就 FileNotFoundError（2026-12-07 实测踩到）。
# 探测顺序与 web_control.detect_serial_port() 一致：
#   ① /dev/serial/by-id/ 下前缀 usb-1a86*（稳定别名，通配不写全名）
#   ② /sys 里 idVendor:idProduct = 1a86:7523 的 ttyUSBn（按设备身份认）
#   ③ 兜底：任意一个 /dev/ttyUSBn
# 这样单一真相源在"CH341 这个身份"上，换批次/换内核不用改代码。
_CH341_VID = "1a86"
_CH341_PID = "7523"


def detect_port():
    """返回当前可用的 CH341 串口路径；找不到时返回 ""（由调用方报错）。"""
    by_id = "/dev/serial/by-id"
    try:
        for name in sorted(os.listdir(by_id)):
            if name.startswith("usb-" + _CH341_VID):
                return os.path.join(by_id, name)
    except OSError:
        pass

    sys_tty = "/sys/class/tty"
    try:
        names = sorted(n for n in os.listdir(sys_tty) if n.startswith("ttyUSB"))
    except OSError:
        names = []
    fallback = ""
    for name in names:
        # /sys/class/tty/ttyUSBn/device 指向 usb interface，往上一级才是 device
        dev_dir = os.path.join(sys_tty, name, "device", "..")
        vid = pid = ""
        try:
            with open(os.path.join(dev_dir, "idVendor")) as f:
                vid = f.read().strip().lower()
            with open(os.path.join(dev_dir, "idProduct")) as f:
                pid = f.read().strip().lower()
        except OSError:
            pass
        if vid == _CH341_VID and pid == _CH341_PID:
            return "/dev/" + name
        if not fallback:
            fallback = "/dev/" + name
    return fallback


PORT = detect_port() or "/dev/ttyUSB0"   # 兼容旧代码里对 PORT 的读；实际开串口时再探测一次
BAUD = 115200

# 相机不走 V4L2：这台板上 ls /dev/video* 全部 No such file，v4l2-ctl 也没装，
# Orbbec 的 UVC 接口只对 pyorbbecsdk 开放，cv2.VideoCapture(..., CAP_V4L2) 必然打不开。
# 改用网页同一条通道 orbbec.source.DepthCamera（板上 /root/kunpeng_vision/orbbec/source.py）。
ORBBEC_LIB = "/opt/pyorbbecsdk/install/lib"

# ---- ChArUco 标定板（2026-12-03 重新实测，口径以《参数实测总表》H-01/H-02 为准）
# 设计值：200×140mm，9×6 格，格长 20.000mm，marker 15.000mm，DICT_5X5_100。
#
# 🔴 旧值 0.019900 是怎么来的（2026-12-03 追到底，别再误传成「179/180」）：
#   0.019900 = 20.000 × 0.995，那个 0.995 来自 2026-12-01「打印后直尺量 100mm 校验尺得 99.5mm」这一步。
#   该步用的什么尺、量的哪一段、有没有把线条墨宽算进去，**都没有记录**，无法复核；
#   而它与 2026-12-03 的三个直接读数全部冲突：
#     · 中间连续 5 格（避开外缘最干净的一读）= 99.0mm ⇒ 19.80mm/格
#     · 单格卡尺 = 19.8mm
#     · marker 黑边外沿 14.855mm，与 19.80 的比值正好 0.750（设计值），白边 (19.8−14.855)/2 = 2.47mm
#   旧注释还拿「图案区 179×119.5 ≈ 180×120×0.995 = 179.1×119.4」给自己作证，这条也不成立：
#     9×19.80 = 178.2，实测 179.0 多出来的 0.8mm 是板边裁切残留（用户实测每边 ≤0.5mm，两端合计 ≤1.0mm）；
#     把边条并进总长再反推单格，必然偏大 —— 这是方法错，不是打印机缩了 0.5%。
#   ⇒ 采用 0.019800（三读一致）；0.995 那一步作废，不再引用。旧值偏大 0.505%（X 平移上约 0.62mm）。
SQUARES_X, SQUARES_Y = 9, 6          # 格子数；内角点 = (9-1)×(6-1) = 40 个
SQUARE_M = 0.019800                  # 19.800mm（中间 5 格 99.0/5 实测，见上）
MARKER_M = 0.014855                  # 14.855mm（卡尺实测 14.85~14.86；= 0.75 × 19.80）
ARUCO_DICT_ID = cv2.aruco.DICT_5X5_100
N_CHARUCO_CORNERS = (SQUARES_X - 1) * (SQUARES_Y - 1)   # 40
MIN_CHARUCO_CORNERS = 30             # 40 个角点至少检出 30 个才接受本帧
# 两个 marker 阈值含义完全不同，别混：
#   CHARUCO_MIN_MARKERS 喂给 OpenCV 的 CharucoParameters.minMarkers，
#   合法范围只有 0~2（超出直接抛断言），作用是丢掉「周围没有足够 marker 支撑」的孤立角点。
#   MIN_DETECTED_MARKERS 是本脚本自己的质量门，一帧里认出的 marker 少于它就不收这一站。
# 🔴 这里必须是 1，不能是 2（OpenCV 的默认值，之前照抄了默认）。
#    同一帧实测：minMarkers=2 → 26 角点；minMarkers=1 → 37 角点；minMarkers=0 → 37 角点。
#    原因：minMarkers=2 要求角点**两侧**都有 marker 支撑，而板边缘那一圈角点外侧
#    物理上不可能有 marker，等于把整圈边缘角点全砍掉。板在画面里铺得越满、边缘贴边，
#    损失越大 —— 这正是「明明整块板都在画面里、却只认出 26/40」的根因。
#    minMarkers=1 只要求一侧有 marker，既保边缘角点，也照样滤掉真正的孤立噪点。
# 🔴 注意它只会影响**角点**数量，不会凭空造出 marker。marker 检出数由印刷质量和光照决定，
#    实测这块板稳定在 20/27，远高于 MIN_DETECTED_MARKERS=6，够用。
CHARUCO_MIN_MARKERS = 1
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

# 内参：从设备自身读出（2026-12-03，SN AY4L84200W4 / FW RD3481 / SDK v1.10.16）
#   · 1920x1080 档：StreamProfile.as_video_stream_profile().get_intrinsic() 直读
#     → fx=fy=1075.4281 cx=959.0059 cy=537.0303（= 640x360 档 358.4760/319.6686/179.0101 的整 3 倍）
#   · 标定表 Device.get_calibration_camera_param_list() 共 9 条，其 rgb 口径只有 640x360 与 320x180
#     两种（其余档的 rgb 字段都填 640x360），所以 1920 这档**不在表里**，只能走 profile 读。
K1920 = np.array([[1075.4281, 0.0, 959.0059],
                  [0.0, 1075.4281, 537.0303],
                  [0.0, 0.0, 1.0]], dtype=np.float64)

# 🔴 畸变：设备**是**上报的（旧注释「设备未上报畸变」是错的）。字段名已核到 SDK 原子名：
#   rgb_distortion.k1=-0.0158261266  k2=0.00250924728  k3=0  k4=0  k5=0  k6=0
#   rgb_distortion.p1=+0.000518993998  p2=+0.000478648697
#   两处来源读到的是同一组：1920x1080 取自 profile.get_distortion()，640x360 取自标定表 rgb_distortion；
#   标定表 9 条的 rgb_distortion 逐条相同（2026-12-03 实读），畸变按归一化坐标、与分辨率无关。
#   OpenCV 5 参顺序 = [k1, k2, p1, p2, k3]，**不是** k1,k2,k3,p1,p2，写错会引入假切向畸变。
#   影响量级（f=1075.43）：r=0.3→0.45px、0.5→2.0px、0.8→7.8px，四角 r≈1.02→约 15px
#   （25cm 上 1px≈0.23mm，即角点约 3.5mm）—— 对 0.6px 的重投影门限是必须的。
#   深度侧 9 档的 8 个畸变系数逐条全 0（2026-12-03 实读 9 条记录），故深度不需要去畸变。
DIST = np.array([-0.0158261266, 0.00250924728,
                 0.000518993998, 0.000478648697,
                 0.0], dtype=np.float64)

# 🔴 必须原生 1920x1080 采集（本组内参就是这一档的）。
#    本机没有任何 960x540 档 —— 彩色 8 档为 1920x1080/1440x1080/1280x960/1280x720/
#    640x480/640x360/320x240/320x180，深度 9 档另计，都不含 960x540。
#    Cam 里对分辨率做了硬校验，拿不到 1920x1080 直接抛错，不会静默降级。
CAP_W, CAP_H = 1920, 1080

# 质量门（以 960 宽为基准，实际按 SCALE 线性放大）
MIN_MARGIN_PX = 25           # 四边最小余量
GRIPPER_TOP_Y = 340          # 夹爪上沿（960 宽画面里固定占下方约 40%）
MIN_GRIPPER_GAP_PX = 20      # 板底到夹爪的最小间距
MAX_REPROJ_RMS = 0.6         # 重投影 RMS 上限（px）
MAX_POS_DRIFT = 4            # 取帧前后两次读数允许的最大漂移（位置单位）

CFG = {"scale": 1.0, "K": K1920,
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

    def __init__(self, port=None, baud=BAUD):
        # port=None ⇒ 开串口这一刻再探测一次（import 时设备可能还没插）
        if not port:
            port = detect_port()
        if not port:
            sys.exit("没找到 CH341 串口：确认已插线（ls /dev/serial/by-id/ 或 /dev/ttyUSB*）")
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
    """Gemini E 彩色流取帧，走 pyorbbecsdk（orbbec.source.DepthCamera）。

    🔴 为什么不用 cv2.VideoCapture：板上没有 /dev/video*，v4l2-ctl 也没装，
       Orbbec 的 UVC 接口只对 pyorbbecsdk 开放。网页 /video 走的就是这条通道，
       本脚本与之保持一致，两者都开时后者会拿到 OB_USB_STATUS_BUSY。
    🔴 深度流故意开成最小的 160x120：本脚本只要彩色，而 1920x1080 MJPG @30
       已接近 USB2.0 带宽上限，深度再占 640x360 会把彩色挤到丢帧。
       对齐（register）也关掉，省一次全分辨率重采样。
    """

    def __init__(self, width=CAP_W, height=CAP_H, fps=30, depth=(160, 120)):
        if ORBBEC_LIB not in sys.path:
            sys.path.insert(0, ORBBEC_LIB)
        try:
            from orbbec.source import DepthCamera
        except ImportError as e:
            raise RuntimeError(
                "导入 orbbec.source 失败（板上应有 %s/orbbec/source.py）：%s" % (HERE, e))

        self._cam = DepthCamera(color_w=width, color_h=height,
                                depth_w=depth[0], depth_h=depth[1],
                                fps=fps, register=False, laser=False)
        self.w = int(self._cam.color.get_width())
        self.h = int(self._cam.color.get_height())
        self.fourcc = "MJPG"

        # 🔴 必须硬校验分辨率，不能悄悄降级：
        #    K1920/DIST 只对 1920x1080 成立，换档位（640x360、1280x720…）内参和视场都变，
        #    悄悄降级会让内参和画面对不上，重投影成倍恶化，且全程不报错。
        if (self.w, self.h) != (width, height):
            raise RuntimeError(
                "相机没给到 %dx%d，实际 %dx%d —— 内参按 %dx%d 实测，"
                "降级分辨率会静默算错，拒不继续" % (
                    width, height, self.w, self.h, width, height))
        if not getattr(self._cam, "warmup_ok", True):
            raise RuntimeError("相机预热失败：60 帧内没拿到彩色+深度同时就绪的帧")

    def flush(self, n=8):
        """把驱动缓冲里的陈旧帧抽掉。

        🔴 这是手眼标定最隐蔽的坑：手臂走位要 4~7 秒，等它停住再取帧，
           拿到的却是缓冲里几秒前（甚至上一站）的画面 —— 于是「位置是本站、
           姿态是上一站」，FK 与相机姿态对不上，标定永远收敛不了。

        🔴 不能用 read(drop_stale=N)：它内部是 wait_for_frames(1)，超时只给 1ms，
           30fps 下 1ms 里等不到帧就直接 break，等于没丢。这里自己连读，
           with_color=False 跳过 MJPG 解码，只把队列里的帧抽走。
        """
        for _ in range(n):
            try:
                self._cam.read(with_color=False, retries=1)
            except Exception:
                pass

    def grab(self, tries=8):
        """取一帧 BGR。彩色流偶发掉帧，这里在外层再重试几轮。"""
        last = None
        for _ in range(tries):
            f = self._cam.read(with_color=True, retries=2)
            if f.get("ok") and f.get("color_bgr") is not None:
                return f["color_bgr"]
            last = f
            time.sleep(0.03)
        raise RuntimeError("取帧失败：%s" % (
            (last or {}).get("color_err") or "没有彩色帧"))

    def grab_best(self, n=3, gap=0.06, flush=8):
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
        try:
            self._cam.close()
        except Exception:
            pass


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
        "gripper_gap": float(GRIPPER_TOP_Y - y1 / scale),   # 恒为 960 基准，与 MIN_GRIPPER_GAP_PX 同量纲
    })

    okp, rvec, tvec = cv2.solvePnP(objp, corners, CFG["K"], DIST,
                                   flags=cv2.SOLVEPNP_ITERATIVE)
    if not okp:
        info["found"] = False
        info["reason"] = "solvePnP 失败"
        return None, info

    proj, _ = cv2.projectPoints(objp, rvec, tvec, CFG["K"], DIST)
    err = np.linalg.norm(proj.reshape(-1, 2) - pts, axis=1)
    # 对照：同一帧、同一 R/t，把畸变当 0 会多出多少重投影。
    # 这是「彩色流到底有没有被 SDK 预先校正过」的判据（不靠猜）：
    #   带畸变 RMS 明显更小 ⇒ 原始流确实带畸变，DIST 该用；
    #   带畸变反而更大   ⇒ 流已被校正，DIST 应改回全零（以实测为准，届时改常数并记进总表）。
    proj0, _ = cv2.projectPoints(objp, rvec, tvec, CFG["K"], np.zeros(5, dtype=np.float64))
    err0 = np.linalg.norm(proj0.reshape(-1, 2) - pts, axis=1)
    R_t2c, _ = cv2.Rodrigues(rvec)
    info.update({
        "reproj_rms": float(np.sqrt((err ** 2).mean())),
        "reproj_max": float(err.max()),
        "reproj_rms_nodist": float(np.sqrt((err0 ** 2).mean())),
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


_BOARD_CENTER = []


def board_center_offset():
    """板框原点 -> 板心 的偏移（板坐标系，米）。缓存一次。

    🔴 为什么不能拿 solvePnP 的 t 当板心：OpenCV CharucoBoard 的板坐标系原点在**板角**，
       第一个内角点在 (SQ, SQ, 0)。板心是全部内角点三维点的均值（9×6 板 = (89.1, 59.4)mm）。
       板心与原点在基座系里最多相差 107mm —— 用错点去比卷尺，会凭空差出几厘米。
    """
    if not _BOARD_CENTER:
        obj = np.asarray(CHARUCO_BOARD.getChessboardCorners(), dtype=float)
        _BOARD_CENTER.append(obj.mean(axis=0))
    return _BOARD_CENTER[0]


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


def board_normal_stats(samples, X):
    """板面法线在基座系里偏离竖直的角度 + 板心高度。返回 (汇总 dict, 逐站列表)。

    🔴 为什么这是一条「绝对判据」，而不是又一个自洽性检查（2026-12-04 加）：
    五项统计（散差 / 最大偏离 / 姿态 / 留一 / 重投影）问的全是
    「站与站之间一致不一致」，对「整体一起歪」是彻底失明的 —— 一块平铺桌面的板
    可以被一致地重建歪 6°、低 5.8cm，五项照样全过（旧 19 站实测 6.38° / −5.79cm）。
    而「靶标平铺桌面」是物理事实，与 X 无关：bTt = bTg·X·cTt 正向重建之后，
    板面法线（靶标 z 轴 = bTt 旋转矩阵的第三列）在基座系里必须竖直。
    这是整套判据里唯一不依赖任何外部真值、纯前向的绝对检查。

    读数怎么用（两个指标各管一件事）：
      dev_max      偏离竖直的最大角。超门限 ⇒ 整条链（板 + FK 基座系 + X 朝向）歪了。
                   注意它分不清「桌面本身不水平」和「链路算歪了」，要区分得量桌面倾角。
      same_sign_x/y  nx/ny 的同号比例。≈100% ⇒ **整体系统倾斜**（常数偏置，查基座系定义 /
                   桌面水平）；≈50% ⇒ 随机噪声（查背隙 / 构图）。这一条决定下一步查什么。
      board_z_*    板心在基座系的高度与散差。板是刚体，std 应该极小；std 大说明板被算「软」了。
    """
    devs, nxy, zs = [], [], []
    for s in samples:
        R, t = board_pose_in_base(s["R_bg"], s["t_bg"], s["R_t2c"], s["t_t2c"], X)
        n = np.asarray(R, dtype=float)[:, 2].copy()
        if n[2] < 0:
            n = -n                       # 板正反装都归一到「朝上」，避免 180° 假偏差
        devs.append(math.degrees(math.acos(max(-1.0, min(1.0, float(n[2]))))))
        nxy.append(n[:2])
        # 板面高度取**板心**（不是板框原点）：原点在板角，被板面倾角放大成
        # 10.7cm×sin(倾角) 的假高度差（1.2° 就有 2.2mm），会让「板被算软了」误判。
        zs.append(float((np.asarray(R, dtype=float) @ board_center_offset())[2] + t[2]) * 100.0)
    devs = np.asarray(devs)
    nxy = np.asarray(nxy)
    zs = np.asarray(zs)
    summary = {
        "normal_dev_mean_deg": float(devs.mean()),
        "normal_dev_max_deg": float(devs.max()),
        "normal_mean_xy": [float(nxy[:, 0].mean()), float(nxy[:, 1].mean())],
        "normal_same_sign_x": float(max((nxy[:, 0] > 0).mean(), (nxy[:, 0] < 0).mean())),
        "normal_same_sign_y": float(max((nxy[:, 1] > 0).mean(), (nxy[:, 1] < 0).mean())),
        "board_z_mean_cm": float(zs.mean()),
        "board_z_std_cm": float(zs.std()),
    }
    per = []
    for k, s in enumerate(samples):
        i = s.get("idx")                 # 合成数据（--selftest）没有 idx，用序号兜底
        i = k if i is None else i
        per.append((i + 1, float(devs[k]), float(nxy[k, 0]), float(nxy[k, 1]), float(zs[k])))
    return summary, per


def consistency(samples, X):
    """靶标在基座系里的散差 + 板面法线统计（见 board_normal_stats 的说明）。"""
    ts, Rs = [], []
    for s in samples:
        R, t = board_pose_in_base(s["R_bg"], s["t_bg"], s["R_t2c"], s["t_t2c"], X)
        ts.append(t)
        Rs.append(R)
    ts = np.asarray(ts)
    mean_t = ts.mean(axis=0)
    # 板心 = 板框原点 + R·(板内偏移)，逐站算再平均（板心才是卷尺能量的那个点）
    cb = board_center_offset()
    cts = np.asarray([Rs[k] @ cb + ts[k] for k in range(len(Rs))])
    center_t = cts.mean(axis=0)
    d = np.linalg.norm(ts - mean_t, axis=1) * 1000.0
    max_rot = 0.0
    for R in Rs:
        max_rot = max(max_rot, rotation_angle_deg(Rs[0].T @ R))
    out = {"std_mm": float(d.std()), "max_dev_mm": float(d.max()),
           "max_rot_deg": float(max_rot),
           # 🔴 口径（2026-12-05 修）：solvePnP 的 t 是**板框原点**（板坐标系原点在板角），
           #    不是板心。板心在板内 (89.1, 59.4) mm，换到基座系后与原点最多差 107mm。
           #    历史上 `center_mm` 存的是原点，拿它比「卷尺量到板心」的距离必然差几厘米
           #    ——2026-12-05 就因此误判过一次「X 差 37mm」。现在：
           #      origin_mm —— 板框原点（旧字段的原义，保留以便和历史值对齐）
           #      center_mm —— 真正的板心（下游要报「板心在哪」请用这个）
           "origin_mm": mean_t.tolist(),
           "center_mm": center_t.tolist()}
    out.update(board_normal_stats(samples, X)[0])
    return out


def jackknife(samples):
    """刀切法：逐站剔除后重算 X，用解的离散度估计真实不确定度。

    为什么五项残差判据不够：它们衡量「这批数据自洽不自洽」，不是「X 离真值多远」。
    实测把一个 1.5cm 的 X 误差代回数据，散差只涨约 2.6mm，完全埋在 3.3~3.9mm 的
    噪声底里 —— 即现有判据根本分辨不出 1.5cm 的 X 误差。刀切法换一个问法：
    「换一份站点组合，答案还落不落在原地」，这更接近泛化能力本身。

    返回各轴极差/标准差（mm）。极差越小，X 越由数据本身钉住，而不是靠某几站的偶然。
    """
    n = len(samples)
    if n < 6:
        return None
    vals = []
    for i in range(n):
        rest = samples[:i] + samples[i + 1:]
        try:
            vals.append(solve(rest)[:3, 3])
        except Exception:
            continue
    if len(vals) < 5:
        return None
    v = np.asarray(vals)
    rng = (v.max(axis=0) - v.min(axis=0)) * 1000.0
    std = v.std(axis=0) * 1000.0
    return {"range_mm": [round(float(x), 2) for x in rng],
            "std_mm": [round(float(x), 2) for x in std],
            "range_norm_mm": round(float(np.linalg.norm(rng)), 2),
            "std_norm_mm": round(float(np.linalg.norm(std)), 2),
            "n_folds": len(vals)}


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
        # 留一判据比的是「同一个点在两套解里落哪」——两端口径必须一致。
        # 均值和本站都用**板框原点**（不是板心）；混用会凭空多出 4.5cm 的假偏离。
        dev = np.linalg.norm(np.asarray(t) - np.asarray(stats["origin_mm"])) * 1000.0
        out.append({"idx": i, "dev_mm": float(dev)})
    return out


# ---------------------------------------------------------------- 验收
# 两条采集路径（实采 / --from-json 重算）共用同一套判据，避免出现两种口径。
LIM_STD_MM = 1.5      # 靶标散差标准差
LIM_DEV_MM = 3.5      # 靶标最大偏离：单站贴合误差、限位处连杆变形带来的跳动
LIM_ROT_DEG = 1.5     # 姿态最大偏离：PnP 角精度 + J4/J5 背隙的噪声底（实测 0.74~1.12°）
LIM_HO_MM = 5.0       # 留一最大：换一个没见过的姿态还能落到多准，这是主判据
LIM_REPROJ_PX = 1.5   # 单站重投影
# 🔴 法线门是**两段式**（2026-12-04，按《手眼标定参数表-v1》§4 D6 / §6）：
#    D6 = 亚克力安装面相对桌面的倾角。靶标铺桌面、机械臂底座也坐桌面，
#    桌面整体倾斜会同时抬两边、在 bTt 里互相抵消 ⇒「用水平仪量桌面」量不出那 1.97°。
#    只有「桌面读数 − 安装面读数」= D6，才是靶标法线在基座系里**应有**的倾角。
#    ① D6 未测（normal_ref=None）：走相对门 —— 不得比历史最好值差 0.5°。
#       历史最好 = 12 站实测 1.97°，是目前唯一有绝对判据支撑的读数（|t| 同时对上直尺）。
#    ② D6 已测（--normal-ref-deg）：走绝对门 —— |实测 − D6| ≤ 0.8°。
#    🔴 绝不能把 D6 未测时的门限写成绝对 1.0°：那会把一个**合法安装倾角**当成误差拦掉。
LIM_NORMAL_ABS_DEG = 0.8      # D6 已测：|实测 − D6|
LIM_NORMAL_REL_DEG = 0.5      # D6 未测：实测 − 历史最好
NORMAL_BEST_DEG = 1.97        # 历史最好（12 站实测，参数表 §6）


def accept(st, ho_max, reproj_px, normal_max=None, normal_ref=None):
    """返回 (是否通过, 逐条结果文本)。留一是主判据，其余是数据质量下限。

    normal_max  板面法线最大偏角（deg）；None = 靶标不是平放桌面，整条跳过。
    normal_ref  D6 实测倾角（deg）；None = D6 未测，走相对门。
    """
    checks = [("散差std", st["std_mm"], LIM_STD_MM, "mm"),
              ("最大偏离", st["max_dev_mm"], LIM_DEV_MM, "mm"),
              ("姿态", st["max_rot_deg"], LIM_ROT_DEG, "°"),
              ("留一", ho_max, LIM_HO_MM, "mm"),
              ("重投影", reproj_px, LIM_REPROJ_PX, "px")]
    if normal_max is not None:
        if normal_ref is None:
            # 相对门：只禁止"比历史最好更差"，好于历史值直接给 0
            checks.append(("板法线-历史", max(0.0, normal_max - NORMAL_BEST_DEG),
                           LIM_NORMAL_REL_DEG, "°"))
        else:
            checks.append(("板法线-|vsD6|", abs(normal_max - normal_ref),
                           LIM_NORMAL_ABS_DEG, "°"))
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

        # 🔴 板面法线：与 X 无关的绝对判据（板平铺桌面 ⇒ 法线必须竖直）
        nst, nper = board_normal_stats(samples, X)
        print("  板面法线偏离竖直（靶标平放桌面 ⇒ 必须竖直；门限见下）")
        for idx, dev, nx, ny, zc in nper:
            print("    站%-2d 偏 %5.2f°  倾斜方向(nx,ny)=(%+.4f,%+.4f)  板心z=%+7.2fcm"
                  % (idx, dev, nx, ny, zc))
        print("    汇总 均值%.2f° 最大%.2f°  同号率 x=%.0f%% y=%.0f%%  板心z %.2f±%.2fcm"
              % (nst["normal_dev_mean_deg"], nst["normal_dev_max_deg"],
                 100.0 * nst["normal_same_sign_x"], 100.0 * nst["normal_same_sign_y"],
                 nst["board_z_mean_cm"], nst["board_z_std_cm"]))
        print("    门限：D6 未测 ⇒ 实测−历史最好(%.2f°)≤%.1f°；D6 已测 ⇒ |实测−D6|≤%.1f°"
              % (NORMAL_BEST_DEG, LIM_NORMAL_REL_DEG, LIM_NORMAL_ABS_DEG))
        if nst["normal_dev_max_deg"] > NORMAL_BEST_DEG + LIM_NORMAL_REL_DEG:
            print("    🔴 板是平放的，重建出来歪了 %.2f° ⇒ 绝对朝向有系统错，不是随机噪声"
                  % nst["normal_dev_max_deg"])
            print("       ⚠ 桌面倾斜会同时抬底座和靶标、在 bTt 里**抵消** —— 量桌面没用！")
            print("       要量「桌面 − 亚克力安装面」= D6（参数表 §4）；D6 未测前只能看同号率：")
            print("         同号率≈100%% ⇒ 整体常值倾斜（安装面四颗螺丝不等高 / A9 θ4 比例 / 纸翘曲）；")
            print("         同号率≈50%%  ⇒ 每站乱歪（背隙 / 构图 / PnP）。禁止改 X 去凑这 2°。")


# ---------------------------------------------------------------- 站表评估
# 🔴 为什么要在采集之前评估（2026-12-04 加）：
#   现有 12 站按 tilt 分三族后，族内条件数是 8.5万 / 3.3e11 / 8.4e10 —— 完全病态，
#   但五项统计照样全过（五项问的全是"站间一致不一致"）。等采完一小时才发现，代价太大。
#   这个函数只用 FK、不碰硬件，在动臂之前就能判定「这张表能不能把 X 定住」。

def _rot_axis_angle(R):
    """旋转矩阵 -> (单位轴向量, 转角弧度)。"""
    c = (np.trace(R) - 1.0) / 2.0
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return np.zeros(3), 0.0
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return v / (2.0 * math.sin(ang)), ang


def station_observability(stations, kin=None):
    """M = Σ θ_ij · α_ij α_ijᵀ，三个特征值就是三个方向的激励强度。

    λmin/λmax 越小，最弱方向越定不住。weak_axis 必须既不平行竖直、也不平行光轴，
    否则该方向的误差会直接变成深度/高度误差。
    """
    kin = kin or load_kin()
    Rs = [np.asarray(kin.fk_positions(p), float)[:3, :3] for p in stations]
    M = np.zeros((3, 3))
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            ax, ang = _rot_axis_angle(Rs[i].T @ Rs[j])
            if ang > 1e-9:
                M += ang * np.outer(ax, ax)
    w, V = np.linalg.eigh(M)
    weak = V[:, 0].copy()
    if weak[2] < 0:
        weak = -weak
    z = abs(float(weak[2]))
    return {"eig": [float(x) for x in w],
            "cond": float(w[-1] / max(w[0], 1e-12)),
            "weak_axis": [float(x) for x in weak],
            "weak_vs_vertical_deg": math.degrees(math.acos(max(-1.0, min(1.0, z))))}


def _synth_noise_test(stations, X_true, kin=None, trials=100,
                      sig_fk_rot=0.05, sig_fk_t=0.0003,
                      sig_pnp_rot=0.05, sig_pnp_t=0.0002):
    """合成真值：用 FK 造每站 cTt（板平放 30cm 处），加噪声重解，看 X 的误差分布。

    只测**几何可观测性**，不含 FK 模型误差；所以它是站表的下限，真实采集只会更差。
    噪声口径与《手眼标定参数表-v1》§7 对齐，便于直接和 20 站/12 站的历史数字比：
        低噪：FK 0.05° + 0.3mm，PnP 0.05° + 0.2mm
        高噪：FK 0.12° + 0.5mm（PnP 同低噪）
    """
    kin = kin or load_kin()
    rng = np.random.default_rng(1)
    bTt = np.eye(4)
    bTt[:3, 3] = [0.0, 0.30, 0.0]
    base = []
    for p in stations:
        T = np.asarray(kin.fk_positions(p), float).copy()
        T[:3, 3] /= 100.0
        cTt = np.linalg.inv(T @ X_true) @ bTt
        base.append((T[:3, :3].copy(), T[:3, 3].copy(),
                     cTt[:3, :3].copy(), cTt[:3, 3].copy()))

    def rand_rot(deg):
        ax = rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        a = math.radians(rng.normal(0.0, deg))
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * (K @ K)

    et = []
    for _ in range(trials):
        smp = [{"R_bg": b[0] @ rand_rot(sig_fk_rot),
                "t_bg": b[1] + rng.normal(0, sig_fk_t, 3),
                "R_t2c": b[2] @ rand_rot(sig_pnp_rot),
                "t_t2c": b[3] + rng.normal(0, sig_pnp_t, 3)} for b in base]
        try:
            Xe = solve(smp)
        except Exception:
            continue
        et.append(float(np.linalg.norm(Xe[:3, 3] - X_true[:3, 3]) * 1000.0))
    if not et:
        return None
    return {"median_mm": float(np.median(et)), "p90_mm": float(np.percentile(et, 90)),
            "max_mm": float(np.max(et)), "n": len(et)}


def eval_stations(args):
    """--eval-stations：不碰硬件，评估站表能不能定住 X。"""
    if args.stations:
        with open(args.stations, encoding="utf-8") as f:
            stations = json.load(f)
        print("站表：%s" % args.stations)
    else:
        stations = DEFAULT_STATIONS
        print("站表：DEFAULT_STATIONS")
    ik = load_ik()
    kin = load_kin()
    ob = station_observability(stations, kin)
    ts = [float(ik.tilt_from_positions(p)) for p in stations]
    print("  n=%d  tilt %.1f~%.1f°（跨度 %.1f°）"
          % (len(stations), min(ts), max(ts), max(ts) - min(ts)))
    print("  激励特征值 [%.4f, %.4f, %.4f]  条件数 %.2f（仅诊断）"
          % (ob["eig"][0], ob["eig"][1], ob["eig"][2], ob["cond"]))
    print("  最弱方向 (%+.3f, %+.3f, %+.3f)  与竖直夹角 %.1f°"
          % (ob["weak_axis"][0], ob["weak_axis"][1], ob["weak_axis"][2],
             ob["weak_vs_vertical_deg"]))
    print("  🔴 条件数不作判据：M=Σθααᵀ 与 Σ(R−I) 是两种构造，数字不可跨表比较；")
    print("     裁决看下面的合成蒙特卡洛。")

    # 按 tilt 排序分 4 档，看档内是否近乎共线
    order = np.argsort(np.asarray(ts))
    k = max(2, len(stations) // 4)
    print("  分档检查（按 tilt 排序，每档 %d 站）：" % k)
    print("    ⚠ 档内共线（cond 极大）不等于整表病态：只要跨档 pitch 轴方向随 J1 变化，")
    print("      整体仍可满秩。4×5 网格的档内冗余是设计代价。")
    for gi in range(0, len(stations), k):
        idx = order[gi:gi + k]
        if len(idx) < 2:
            continue
        sub = [stations[i] for i in idx]
        o2 = station_observability(sub, kin)
        print("    档%d tilt %.1f~%.1f°  n=%d  条件数 %10.1f  λmin=%.5f"
              % (gi // k + 1, min(ts[i] for i in idx), max(ts[i] for i in idx),
                 len(idx), o2["cond"], o2["eig"][0]))

    Xt = np.eye(4)
    if os.path.exists(os.path.join(HERE, "handeye_X.json")):
        with open(os.path.join(HERE, "handeye_X.json"), encoding="utf-8") as f:
            M = np.asarray(json.load(f)["X_matrix"], float)
        u, _s, vt = np.linalg.svd(M[:3, :3])
        Xt[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
        Xt[:3, 3] = M[:3, 3]
        for label, kw in (("低噪(FK.05°/0.3mm,PnP.05°/0.2mm)", {}),
                          ("高噪(FK.12°/0.5mm)", dict(sig_fk_rot=0.12, sig_fk_t=0.0005))):
            st = _synth_noise_test(stations, Xt, kin, **kw)
            if st:
                print("  合成噪声·%s：平移中位 %.2fmm  90分位 %.2fmm  最大 %.2fmm（%d 次）"
                      % (label, st["median_mm"], st["p90_mm"], st["max_mm"], st["n"]))
        print("    ⚠ 这是几何下限，真实采集还要叠加 FK 构型误差，只会更差")
    return 0


# ---------------------------------------------------------------- 站点
# 站点表：4 个 J1 方位 × 3 个姿态，共 12 站（J4/J5/J6 固定）。
# 🔴 这里存的是「绝对位置」，与零位强耦合，换零位必须重算，不能照抄。
#    换算关系：要复现同一物理姿态 ⇒ 新值 = 旧值 +（新零位 − 旧零位）。
#    旧零位 [475,514,516,502,473,674] → 新零位 [475,514,289,677,465,681]
#    ⇒ Δ = [0, 0, −227, +175, −8, +7]
# 🔴 J3 这一档没有照搬旧值，原因写在下面：
#    旧零位实测「目标 806 落 816~820（轻触）」「目标 826 落 827（贴死）」。
#    贴死的 826 会让连杆弹性变形，刚性 FK 的前提失效，是此前留一误差 5.2mm 的唯一来源。
#    故 806 档原样折算（806−227 = 579，只轻触不贴死）。
# 🔴 第三档姿态 2026-12-02 实机换掉：原 (J2,J3) = (604,611)（旧 838 的等价）能走，
#    但那是掠射视角 —— 实测 tilt 只有 12.5~15.9°，板子顶到画面上沿（上边距 3~15px），
#    站 2/5/8/11 四站全被「四边余量不足」拒收。把 J2 抬到 628 也只回到 32px，救不回来：
#    J3=611 本身把相机压得太低太近（板心距 310mm），光轴几乎平贴桌面。
#    现改为 (644,555)：**tilt 34.80°**、板心距 363mm、最小余量 373px（全表最宽）。
#    ⚠ 别再整体往 611/631 抬，试过：爪尖 z 只剩 8.4cm，板直接出画。
# ⚠ 2026-12-03 复核：本节原先写的 tilt「22.6° / 26° / 31.1°、跨度 8.5°」**用当前
#    arm_params.json 复现不出来**。按 tilt_from_positions 逐站算（脚本见总表 H-07）：
#      (624,579,J4=208) → 24.24°  (644,579) → 29.04°  (644,555) → 34.80°
#      全表 19 站 23.28°~34.80°（18/19 站 J4=204/212 → 23.28/25.20），跨度 11.52°
#    另外「12.5~15.9°」「6.96°」这两个实测值同样无法复现，已不再引用。
#    差异不是常数偏移（逐档差 1.64/3.04/3.70° 各不相同），所以不能归因于零位偏一点，
#    只能是当年用了别的参数表或别的公式 —— 旧数一律作废，以当前代码算出的为准。
# 2026-12-02 扩站：12 站 → 19 站，按「旋转轴分散度」重新设计。（历史：该 19 站已被下方 2026-12-03 的 8 站表取代）
# 旧 12 站的病根不是幅度小，而是 J4/J5 全程只动 1 单位（0.24°），绕工具轴的 roll 方向零激励，
# 导致 AX=XB 的平移沿光轴分量 t_z 可观测性弱，闭式解与迭代解沿光轴系统性差 1.3cm。
#
# 🔴 第一版扩站（22 站）的实测教训：把 J5 大扫放在 (644,555) 姿态（tilt 34.8°）下，
#    8 站几乎全灭——棋盘在这么大倾角下投影变形，J5 一滚角点就从 40 掉到 22~28，全部拒收。
#    sweep 之所以 J5 全过，是因为 sweep 的基准是 (624,579)（tilt 24.2°）。结论：roll 大扫
#    只能在 tilt≈24° 的 (624,579) 下做，大倾角姿态只能配 J5 固定。本表据此重排。
#
# 分四组，让相邻站的相对旋转轴明确落在一个关节轴上：
#   组 1（roll）：J5 扫 399~519（120 单位）在 (624,579) 下，J1 取 427/487 交叉      —— 8 站
#   组 2（yaw）： J1 扫 407~527（120 单位）在 (624,579) 下，J5 固定 459              —— 7 站
#   组 3（pitch）：(644,555)/(644,579) 两档掠射/次掠射，J4=208、J5=459 固定          —— 2 站
#   组 4（J4）： J4 扫 204/212（第二 pitch 轴）在 (624,579) 下                       —— 2 站
# 每档都经过 sweep / 首轮实采验证：J5 399~519、J1 407~527、J4 204~212 在 (624,579) 下全过。
# 2026-12-03 实测重排（`--probe` 19 站候选通过 8 站）：
#   只保留质量门真正通过的 8 站；J6 全部 360（半张），不再用 679 全闭。
#   可行 tilt 6.96° ~ 34.56°，跨度 27.60°（H-07 判据 ≥25°，通过）。
#   高 tilt 组 3 站：观察位 `[475,620,430,104,470,360]`（34.56°），
#   J1=455/J5=450 与 J1=495/J5=490 两站降到 J2=616 才把板底 gap 从 16px 抬到 216px，
#   实跑 tilt 33.60° / 33.84°（2026-12-03 探针实测通过）。
#   —— 2026-12-03 8 站正式采集后 X 验收：最大偏离 4.39mm、留一 6.30mm 未过；
#   逐站残差显示唯一高 tilt 站（#1）偏离 4.39mm，其余 7 站 ≤2.35mm。
#   因此补两站高 tilt、拉开 J1/J5，把高 tilt 从「单站独苗」变成 3 站约束。
#   低 tilt 组 J2=588/J3=607/J4=208（6.96°）；中 tilt 组 23.04°/22.80°。
#   旧 19 站（J6=679 全闭）已作废：全闭夹爪把板底压进夹爪保护带，且 tilt 跨度只有 11.52°。
DEFAULT_STATIONS = [
    [475, 620, 430, 104, 470, 360],
    [455, 616, 430, 104, 450, 360],
    [495, 616, 430, 104, 490, 360],
    [475, 620, 430, 102, 470, 360],
    [485, 616, 430, 104, 480, 360],
    [487, 620, 575, 208, 399, 360],
    [487, 620, 575, 208, 439, 360],
    [487, 620, 575, 208, 479, 360],
    [487, 620, 575, 208, 519, 360],
    [467, 620, 575, 208, 459, 360],
    [447, 588, 607, 208, 459, 360],
    [467, 588, 607, 208, 459, 360],
]

# 预置位偏移：每站先从「J1 − PRE_J1、J2 + PRE_J2、J3 − PRE_J3、J4 + PRE_J4、J5 + PRE_J5」
# 的高处落进来，让每一站都由同一方向、同一段行程落位，把回差状态变成常数（常数会被 X 吸收）。
# 取 8 / 6 / 12 的依据：站间 J1 最大跳 20、J2 最大跳 20、J3 最大跳 24，
# 预置位只要不小于各自背隙量级就能保证齿面同侧接触；再加大只是白费动作时间和发热。
#
# 🔴 J1 这一路是 2026-12-02 补的，补之前只有 J2/J3，导致 J1 的回差整组漏进误差：
#    站表按 J1 分四组（448/463~464/483/501），组内三站 J1 不动、共用同一个落位，
#    组间 J1 一跳 16~20 单位就重新落在死区里的随机位置。用 refine 后的 X 反算，
#    四组的 x 偏移分别是 -2.94 / +2.24 / -0.13 / +0.83 mm —— 组内一致、组间跳 5.2mm，
#    正好等于 ±2 单位（±0.48°）× 333mm 靶半径 ≈ ±2.8mm，与 J1 实测背隙 1.7~2 单位吻合。
#    这就是"最大偏离 3.97mm 卡在 3.5 限值外"的主因，与 J5 无关（J4/J5 全程只动 1 单位）。
#
# 🔴 J4/J5 这一路是 2026-12-02 扩站时补的，依据是 sweep 实测的方向性背隙：
#    J5 从低往高扫（399→519）落位系统性低 4~8 单位，J4 从低往高扫（200→216）落位低 4~7 单位。
#    一旦扩站让 J4/J5 大幅扫，这两个方向性背隙就会像旧 J1 一样重新漏进误差，
#    所以必须像 J1 一样走固定预置位。方向取「+」：先到 J4/J5 高侧再落回目标，齿面同侧接触。
#    幅度取 10 / 12：不小于 sweep 实测的最大落位偏差（J4 7、J5 8），留 1.2× 余量。
PRE_J1 = 8
PRE_J2 = 6
PRE_J3 = 12
PRE_J4 = 10
PRE_J5 = 12
# 2026-12-05 实机验证过的安全包络（J1~J4）。站表贴着边界时，+6/+10 的预置会把预置位顶出去，
# 越界有堵转风险，所以预置位必须裁剪回这个盒子内。
PRE_ENV = [(364, 622), (162, 730), (312, 944), (228, 537)]


def read_positions(bus, tries=3):
    """读六路位置。任何一路为 0 / 越界 ⇒ 视为无效并重试。

    🔴 为什么必须滤掉 0：固件里每轴的 `j->pos` 初值是 0，上电后到该轴被成功
       轮询到之前，`$ARM,READ` 会照原样回 `OK,POS,0,...` —— 格式完全合法，
       但物理上舵机不可能在位置 0（那是机械极限之外）。2026-12-07 实测踩到：
       拿这个 0 去算 FK，末端位置整个错掉，后续 IK 全部"无解"，
       看起来像硬件坏了，其实只是一次没读到的初值。
    """
    for _ in range(tries):
        r = bus.ask("ARM,READ", timeout=1.5)
        if r.startswith("OK,POS,"):
            try:
                v = [int(x) for x in r.split(",")[2:8]]
            except ValueError:
                v = []
            if len(v) == 6 and all(0 < p <= 1000 for p in v):
                return v
        time.sleep(0.35)
    return None


def wait_stable(bus, timeout=30.0, tol=1, need=5, gap=0.45):
    """等到连续 need 次读数一致（≤tol）才算到位，默认覆盖约 2 秒静止窗口。

    为什么不能只靠 sleep：实测一次 40 单位的走位要 4~7 秒（固件 ≥75℃ 限速到 40%），
    定时睡醒再抓帧就是一张运动模糊图（重投影从 0.3px 恶化到 2.5px）。
    为什么要连续 5 次：读到过「两次巧合相等、随后又爬 5 个单位」的情况，
    两次判据会提前收工，那 5 个单位≈1.2° 直接进 FK。
    """
    t0 = time.time()
    # 🔴 第一次读数拿不到不能立刻判失败：大幅走位（尤其 J1 一次跳 56 单位）在 40% 限速下
    #    要 8~10 秒，期间固件根本不回 ARM,READ，read_positions 的 3 次重试（约 4.5 秒）
    #    会全部落空。2026-12-02 加预置位时就栽在这：12 站全部「预置位读位置失败」，
    #    而臂其实是在动的。这里改成在 timeout 内一直重试到拿住第一帧读数。
    prev = None
    while time.time() - t0 < timeout:
        prev = read_positions(bus)
        if prev is not None:
            break
        time.sleep(0.3)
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


def sweep_mode(args):
    """单轴可行域扫描：固定其它关节，把指定关节逐档走一遍，只报质量门，不解算、不落盘。

    用途：正式扩站前先回答「这个关节能动多大还不让棋盘出框 / 撞桌」。每档与正式采集
    一样先走固定预置位，所以这里测出的出框边界就是正式采集的真实边界，不是运动学估算。
    """
    joint_map = {"J1": 0, "J2": 1, "J3": 2, "J4": 3, "J5": 4, "J6": 5}
    if args.sweep not in joint_map:
        print("🔴 --sweep 必须是 J1~J6 之一，收到 %r" % args.sweep)
        return 1
    jidx = joint_map[args.sweep]
    base = [int(x) for x in args.base.split(",")] if args.base else list(DEFAULT_STATIONS[0])
    if len(base) != 6:
        print("🔴 --base 必须是 6 个整数")
        return 1
    values = [int(x) for x in args.sweep_values.split(",")] if args.sweep_values else []
    if not values:
        print("🔴 --sweep-values 必填，逗号分隔，如 399,419,459,499,519")
        return 1

    ik = load_ik()
    kin = load_kin()
    bus = Bus()
    cam = Cam()
    scale = cam.w / 960.0
    CFG.update({"scale": scale, "K": K1920})
    print("[相机] %dx%d %s  scale=%.3f" % (cam.w, cam.h, cam.fourcc, scale))

    temp = bus.ask("ARM,TEMP", timeout=1.5)
    print("[温度] %s" % (temp or "读不到"))
    if temp.startswith("OK,TEMP,"):
        temps = [int(v) for v in temp.split(",")[2:8]]
        if max(temps) >= 78:
            print("🔴 有轴 ≥78℃，先散热")
            return 2

    print("[扫描] 关节 %s，基准 %s，档位 %s" % (args.sweep, base, values))
    ok_vals = []
    for v in values:
        st = list(base)
        st[jidx] = v
        pre = list(st)
        pre[0] -= PRE_J1
        pre[1] += PRE_J2
        pre[2] -= PRE_J3
        pre[3] += PRE_J4
        pre[4] += PRE_J5
        bus.ask("ARM,POS,%s,2000" % ",".join(str(x) for x in pre), timeout=4.0)
        wait_stable(bus, timeout=40.0)
        r = bus.ask("ARM,POS,%s,2000" % ",".join(str(x) for x in st), timeout=4.0)
        time.sleep(0.3)
        p1, waited = wait_stable(bus, timeout=30.0)
        if p1 is None:
            print("[%s=%d] 读位置失败，跳过" % (args.sweep, v))
            continue
        frame, sharp = cam.grab_best()
        res, info = detect_board(frame)
        p2 = read_positions(bus)
        drift = max(abs(a - b) for a, b in zip(p1, p2)) if p2 else -1
        okq, bad = gate(info)
        brief = ("检出 %d/%d角 %d/27标 余量%.0fpx/重投影%.2fpx/清晰%.0f" % (
            info.get("n_corner", 0), info.get("corner_total", N_CHARUCO_CORNERS),
            info.get("n_marker", 0),
            min(info.get("margin_l", 0), info.get("margin_r", 0),
                info.get("margin_t", 0), info.get("margin_b", 0)),
            info.get("reproj_rms", 0), info.get("sharp", 0))) if info.get("found") else (
            "未检出：" + info.get("reason", "?"))
        print("[%s=%d] 实读 %s 漂移 %d  tilt %.1f°  %s  %s" % (
            args.sweep, v, p1, drift, float(ik.tilt_from_positions(p1)),
            brief, "✅" if okq else "❌ " + "；".join(bad)))
        if okq:
            ok_vals.append(v)

    print("\n可行档位：%s" % (ok_vals or "无"))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--verify-only", action="store_true", help="只验当前姿态，不动臂")
    ap.add_argument("--probe", action="store_true",
                    help="逐站探可采性：走近、取帧、报质量门，不存样本也不解算（配 --stations 用）")
    ap.add_argument("--selftest", action="store_true", help="只跑合成数据自检，不碰硬件")
    ap.add_argument("--stations", default="", help="站点 JSON（[[6 个位置], ...]）")
    ap.add_argument("--settle", type=float, default=0.9, help="到位后额外沉降秒数")
    ap.add_argument("--from-json", default="", help="不碰硬件，从已存样本重算（含迭代优化）")
    ap.add_argument("--write", action="store_true",
                    help="把结果写成下游能读的 handeye_X.json / camera_intrinsics.json")
    ap.add_argument("--skip-normal-gate", action="store_true",
                    help="靶标不是平放桌面时，跳过「板法线」这道门（默认不跳）")
    ap.add_argument("--normal-ref-deg", type=float, default=None,
                    help="D6 安装面倾角实测值（度）。给了就走绝对门 |实测−D6|≤0.8°；"
                         "不给走相对门（不得比历史最好 1.97° 差 0.5°）")
    ap.add_argument("--eval-stations", action="store_true",
                    help="不碰硬件，评估站表可观测性（条件数 + 分档 + 合成噪声实验）")
    ap.add_argument("--out", default=os.path.join(HERE, "handeye_samples.json"))
    ap.add_argument("--sweep", default="",
                    help="单轴可行域扫描：关节名 J1~J6，固定其它关节逐档走位，只报质量门不解算")
    ap.add_argument("--base", default="",
                    help="--sweep 的基准站，6 个位置逗号分隔；缺省用 DEFAULT_STATIONS[0]")
    ap.add_argument("--sweep-values", default="",
                    help="--sweep 的档位，逗号分隔，如 399,419,459,499,519")
    args = ap.parse_args()

    if args.selftest:
        return 0 if selftest() else 1

    if args.eval_stations:
        return eval_stations(args)

    if args.sweep:
        return sweep_mode(args)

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
        Xr = refine(samples, X0)
        ho = holdout(samples)
        devs = [h["dev_mm"] for h in ho] if ho else [float("nan")]
        results = []
        for tag, XX in (("闭式解", X0), ("迭代后(对照)", Xr)):
            st = consistency(samples, XX)
            print("\n[%s] X 平移 = (%.2f, %.2f, %.2f) cm  |t| = %.2f cm"
                  % (tag, XX[0, 3] * 100, XX[1, 3] * 100, XX[2, 3] * 100,
                     np.linalg.norm(XX[:3, 3]) * 100))
            print("    散差 std=%.2fmm 最大=%.2fmm 姿态=%.3f°  留一 平均=%.2f 最大=%.2fmm"
                  % (st["std_mm"], st["max_dev_mm"], st["max_rot_deg"],
                     np.mean(devs), np.max(devs)))
            print("    板法线 均值=%.2f° 最大=%.2f°  倾斜方向(nx,ny)=(%+.4f,%+.4f)"
                  " 同号率 x=%.0f%% y=%.0f%%  板心z=%.2f±%.2fcm"
                  % (st["normal_dev_mean_deg"], st["normal_dev_max_deg"],
                     st["normal_mean_xy"][0], st["normal_mean_xy"][1],
                     100.0 * st["normal_same_sign_x"], 100.0 * st["normal_same_sign_y"],
                     st["board_z_mean_cm"], st["board_z_std_cm"]))
            print("      门限：D6 未测⇒相对门(历史%.2f°+%.1f°)；D6 已测⇒|实测−D6|≤%.1f°"
                  % (NORMAL_BEST_DEG, LIM_NORMAL_REL_DEG, LIM_NORMAL_ABS_DEG))
            print("    X 旋转矩阵:\n%s" % np.array2string(XX[:3, :3], precision=4,
                                                          suppress_small=True))
            results.append((tag, XX, st, np.mean(devs), np.max(devs)))
        jk = jackknife(samples)
        if jk:
            print("\n刀切不确定度（%d 折）：极差 %s mm（模长 %.2f）  std %s mm"
                  % (jk["n_folds"], jk["range_mm"], jk["range_norm_mm"], jk["std_mm"]))

        if args.write:
            # 🔴 定稿只用闭式解，迭代解只作对照、永不采用。2026-12-02 三条独立证据：
            #
            # 1) 合成真值（喂已知 X_true，噪声按真实机制加：舵机 ±1 单位抖动 -> 真实 FK 重算）：
            #      零噪声时两个求解器误差都是 0.0000，说明实现都没 bug；
            #      加噪后闭式解偏 3~5mm，迭代解偏 10~18mm。
            #      逐关节归因：迭代解的偏置几乎全来自 J3/J4（6.0 / 9.8mm），而只加 PnP 噪声时
            #      迭代解几乎无偏（0.3mm）—— 是 FK 噪声被它的目标函数放大的。
            #
            # 2) w_rot 是人为权重，没有物理唯一值。把 0.03 扫到 10（333 倍），迭代解移动 1.15cm；
            #      且 w_rot 压到 0.03 时它自己收敛回闭式解附近（-11.95,0.23,3.73 vs -11.77,0.58,3.39）。
            #      解跟着权重跑 = 解不由数据唯一确定。闭式解先严格解旋转、再解平移，没有这个自由度。
            #
            # 3) 刀切稳定性：闭式 std 1.40mm / 极差 6.6mm，迭代 std 3.08mm / 极差 15.2mm，差 2.2 倍。
            #
            # 🔴 为什么以前会选迭代：它确实常在「最大偏离」上略优（如 r1/r2 的 3.44 vs 3.71mm）。
            #    但那是循环论证 —— 最大偏离就是 refine 自己最小化的目标函数，用它评判它必然赢。
            #    真正独立的口径（合成真值 / 权重敏感性 / 刀切），三项全部指向闭式解。
            tag, XX, st, ho_mean, ho_max = results[0]
            print("\n落盘取「%s」；迭代解仅作对照不采用（理由见源码注释）" % tag)
            reproj = max(x["reproj_rms"] for x in samples)
            ok, detail = accept(st, ho_max, reproj,
                                None if args.skip_normal_gate else st["normal_dev_max_deg"],
                                normal_ref=args.normal_ref_deg)
            print("验收判据：%s" % detail)
            xj = {
                "X_matrix": XX.tolist(),
                "valid": bool(ok),
                "status": "OK" if ok else "REJECTED",
                "method": "Park-Martin 闭式解（唯一采用；迭代解仅对照）",
                "X_candidates_max_dev_mm": {r[0]: round(r[2]["max_dev_mm"], 2)
                                            for r in results},
                "units": "m",
                "X_translation_cm": (XX[:3, 3] * 100).tolist(),
                "X_translation_norm_cm": float(np.linalg.norm(XX[:3, 3]) * 100),
                "target_pose_in_base": {
                    "std_mm": st["std_mm"], "max_dev_mm": st["max_dev_mm"],
                    "max_rot_deg": st["max_rot_deg"],
                    # center_m = 板心（板内 89.1,59.4mm 处），origin_m = 板框原点。
                    # 比「卷尺量到板心」的距离请用 center_m；std/max_dev 仍是按原点算的。
                    "center_m": st["center_mm"],
                    "origin_m": st["origin_mm"],
                },
                "holdout_mm": {"mean": ho_mean, "max": ho_max},
                "jackknife_mm": jk,
                "n_samples": len(samples),
                "image_size": [CAP_W, CAP_H],
                "board": {"type": "charuco",
                          "squares_x": SQUARES_X, "squares_y": SQUARES_Y,
                          "square_m": SQUARE_M, "marker_m": MARKER_M,
                          "dict": "DICT_5X5_100",
                          "n_corners": N_CHARUCO_CORNERS,
                          "min_corners": MIN_CHARUCO_CORNERS},
                "note": ("眼在手 X = gTc（相机在腕部坐标系里的位姿）。采集时相机原生 1920x1080，"
                         "内参见 camera_intrinsics.json。板为 ChArUco 9 列x6 行，格长 19.800mm"
                         "（中间连续 5 格 99.0mm 实测；板边裁切残留两端合计约 0.8mm 不计入格长），"
                         "marker 14.855mm（= 0.75 x 格长）。"
                         "留一验证用「去掉一站重新解、再预测该站靶标位姿」的方式，"
                         "衡量换姿态后的真实定位误差。"),
            }
            pj = os.path.join(HERE, "handeye_X.json")
            # 🔴 验收不过时**不许覆盖现役 X**（2026-12-06 静态复查发现）：
            #    以前不管 ok 与否都写 handeye_X.json，只是把 valid 置 false。
            #    于是跑一次失败的标定，就把原本能用的 X 换成了不可用的 ——
            #    下游 load_calib 立刻拒绝，系统从"能用"变成"未标定"。
            #    现在：过了才覆盖（覆盖前先备份一份）；没过就另存 .rejected-<时间>，
            #    现役文件一个字不动，失败结果照样留痕可查。
            if ok:
                if os.path.exists(pj):
                    bak = os.path.join(
                        HERE, "handeye_X.prev-%s.json" % time.strftime("%Y%m%d-%H%M%S"))
                    try:
                        import shutil as _sh
                        _sh.copy2(pj, bak)
                        print("  旧 X 已备份 -> %s" % bak)
                    except Exception as _e:
                        print("  ⚠ 旧 X 备份失败（%s），仍继续写" % _e)
            else:
                pj = os.path.join(
                    HERE, "handeye_X.rejected-%s.json" % time.strftime("%Y%m%d-%H%M%S"))
                print("\n🔴 验收未过 ⇒ 不覆盖现役 handeye_X.json；本次结果另存：%s" % pj)
            with open(pj, "w", encoding="utf-8") as f:
                json.dump(xj, f, indent=2, ensure_ascii=False)
            kj = {
                "camera_matrix": K1920.tolist(),
                "dist_coeff": DIST.tolist(),
                "image_size": [1920, 1080],
                "placeholder": False,
                "note": ("奥比中光 Gemini E 的 RGB 通道，1920x1080 档。内参由 StreamProfile.get_intrinsic() 直读"
                         "（1920 档不在设备标定表里，表里 rgb 口径只有 640x360 与 320x180）；"
                         "畸变取自设备标定表 Device.get_calibration_camera_param_list() 的 rgb_distortion"
                         "（各档同一组）。SN AY4L84200W4 / FW RD3481 / OrbbecSDK v1.10.16。"
                         "本文件不是本项目自标定结果，重读命令见《参数实测总表》§5 C-02。"
                         "dist_coeff 为 OpenCV 5 参顺序 [k1,k2,p1,p2,k3]。"
                         "本机无 960x540 档，不要拿这组内参缩放给别的分辨率使用。"),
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
    cam = Cam()               # 拿不到原生 1920x1080 会在这里直接抛错
    scale = cam.w / 960.0     # 质量门的基准宽是 960，1080p 下恒为 2.0
    CFG.update({"scale": scale,
                "K": K1920,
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
            if max(temps) >= 70:
                print("  ⚠ 有轴 ≥70℃，固件开始降速（70~74 为 70%、≥75 为 40%），动作变慢属正常")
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
        probe_ok = []          # 仅 --probe 用：通过的站与实读 tilt
        for idx, st in enumerate(stations):
            # 🔴 固定预置位：先退到「J1 低 8、J2 抬 6、J3 收 12」的高处，再落回站姿。
            #    为什么必须这么做：六个关节的齿隙和连杆柔性让「同一个读数」对应不同的真实角度，
            #    残余量取决于从哪个方向、多大的行程走过来。不加预置位时，站间 J2 是 624↔644 来回摆、
            #    J3 是 555↔579↔555 来回摆，每站的回差状态都不一样 —— 实测两轮采集的散差从
            #    std 0.99 跳到 1.13、最大偏离从 3.59 跳到 4.75，同一姿态的站能差 3mm。
            #    加固定预置位后，每站都是「同一个方向、同一段行程」落进来，这项系统误差变成常数，
            #    常数会被 AX=XB 的 X 吸收掉，不会留在靶标散差里。
            #    J1 必须一起预置（2026-12-02 补）：站表按 J1 分成四组，组内三站 J1 不动，
            #    组间一跳 16~20 单位就重新落在死区里的随机位置，整组一起偏 —— 这是当前
            #    「最大偏离」超标的唯一系统性来源，详见 PRE_J1 处的说明。
            pre = list(st)
            pre[0] -= PRE_J1
            pre[1] += PRE_J2
            pre[2] -= PRE_J3
            pre[3] += PRE_J4
            pre[4] += PRE_J5
            _c = [min(max(pre[j], PRE_ENV[j][0]), PRE_ENV[j][1]) for j in range(4)]
            if _c != pre[:4]:
                print("      [预置位裁剪] %s -> %s" % (pre[:4], _c))
                pre = _c + pre[4:]
            bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in pre), timeout=4.0)
            if wait_stable(bus, timeout=40.0)[0] is None:
                # 预置位等不到不算致命：进站后还会再等一次，位置一律以进站后的读数为准
                print("\n[%2d/%d] ⚠ 预置位读数超时，继续进站" % (idx + 1, len(stations)))

            payload = "ARM,POS,%s,2000" % ",".join(str(v) for v in st)
            r = bus.ask(payload, timeout=4.0)
            print("\n[%2d/%d] %s -> %s" % (idx + 1, len(stations), payload, r or "无回包"))
            # 🔴 这里原来是个空 if（`if not (...): pass`）：ERR,3/4/5/7 和超时
            #    都既不打印也不记 rejected，然后照样按"已到位"取帧存样本。
            #    结果是一张**在错误姿态上拍的图**被当成合格样本，还查不出原因。
            #    现在非 OK / ERR,2 一律跳过本点并留痕。
            if not (r.startswith("OK") or r.startswith("ERR,2")):
                print("      ⚠ 进站指令未成功（%s），本点跳过" % (r or "无回包"))
                rejected.append({"idx": idx, "station": st,
                                 "why": "进站被拒 %s" % (r or "无回包")})
                continue
            time.sleep(0.3)          # 到位后再停一拍，让残余振动画说完

            p1, waited = wait_stable(bus, timeout=30.0)
            if p1 is None:
                print("      读位置失败，跳过本点")
                rejected.append({"idx": idx, "station": st, "why": "读位置失败"})
                continue
            if args.settle > 0:
                # 🔴 沉降必须睡在「读位姿」之前，不能睡在之后：
                #    等稳判据只看读数一致（2 秒窗），连杆的弹性蠕变远没结束，还会继续下沉 1~3 个单位。
                #    若先读 p1 再睡 0.9 秒，FK 用的是沉降前的位姿，等于给每站凭空塞 2~4mm 误差
                #    —— 2026-12-02 第一版就是这么写的，散差直接从 0.99 恶化到 1.88。
                time.sleep(args.settle)
                p1 = read_positions(bus) or p1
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

            if args.probe:
                # 探针模式：只回答「这一站能不能采」，不进样本、不解算。
                # 用途：扩 tilt 跨度时先逐档实测可行窗口，避免对着算出来的姿态盲采。
                probe_ok.append({"station": st, "tilt": float(ik.tilt_from_positions(p1)),
                                 "pos": p1, "reproj_rms": info["reproj_rms"]})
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

        if not args.probe:
            print("\n采集结果：合格 %d 站 / 拒收 %d 站" % (len(samples), len(rejected)))
        for r in rejected:
            print("   ❌ 站 %d %s：%s" % (r["idx"] + 1, r["station"], r["why"]))

        if args.probe:
            # 探针汇总：可行窗口就是「连续通过」的那一段，跨度 = max−min。
            print("\n[探针] 通过 %d 站 / 拒收 %d 站" % (len(probe_ok), len(rejected)))
            for q in sorted(probe_ok, key=lambda d: d["tilt"]):
                print("   ✅ tilt %5.2f°  %s  重投影 %.2fpx"
                      % (q["tilt"], q["station"], q["reproj_rms"]))
            if probe_ok:
                ts = [q["tilt"] for q in probe_ok]
                print("   可行 tilt 区间 %.2f° ~ %.2f°，跨度 %.2f°"
                      % (min(ts), max(ts), max(ts) - min(ts)))
            return 0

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

        # 🔴 定稿只用闭式解。以前这里按「最大偏离」两解取优，会把迭代解选进来，
        #    而迭代解在合成真值下偏 10~18mm、随人为权重 w_rot 漂 1.15cm、刀切稳定性差 2.2 倍。
        #    完整证据链写在 --from-json --write 那段注释里，这里不重复。
        Xr = refine(samples, X)
        sr = consistency(samples, Xr)
        print("  [迭代后·仅对照，不采用] 平移std=%.2fmm 最大偏离=%.2fmm"
              "  X 平移=(%.2f, %.2f, %.2f) cm"
              % (sr["std_mm"], sr["max_dev_mm"],
                 Xr[0, 3] * 100, Xr[1, 3] * 100, Xr[2, 3] * 100))
        print("  采用「%s」的解（最大偏离 %.2fmm）" % (name, s["max_dev_mm"]))

        jk = jackknife(samples)
        if jk:
            print("刀切不确定度（%d 折）：极差 %s mm（模长 %.2f）  std %s mm"
                  % (jk["n_folds"], jk["range_mm"], jk["range_norm_mm"], jk["std_mm"]))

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
            "jackknife_mm": jk,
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
                            max(x["reproj_rms"] for x in samples),
                            None if args.skip_normal_gate else s["normal_dev_max_deg"],
                            normal_ref=args.normal_ref_deg)
        print("\n验收判据：%s" % detail)
        return 0 if ok else 4
    finally:
        cam.close()
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
