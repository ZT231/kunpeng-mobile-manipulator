"""眼在手（eye-in-hand）几何：像素 + 相机内参 + 关节角 + 手眼矩阵 X -> 工作台 3D 点。

这个文件是 `handeye_X.json` 的**消费者**（consumer）。为什么要单独一个文件：
    handeye_collect.py 只负责"产出 X"，它从不知道 X 拿来干什么；
    web_control.py 负责"服务页面"，不该被一堆矩阵运算搅乱。
    中间这层纯数学单独成文件，才能本机单元测试、才能在没硬件时用占位 X 跑通。

════════════════════════════════════════════════════════════════════════
先讲清三个概念（大白话 + 规范定义）
════════════════════════════════════════════════════════════════════════

① 相机内参 K
   大白话：镜头把立体世界压成一张平面照片，K 就是这本"压扁说明书"——
          焦距多长（fx/fy，单位是像素）、光轴打在照片的哪个位置（cx/cy）。
   规范定义：3x3 内参矩阵 K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]，
           描述相机坐标系到归一化像平面的线性映射；配合畸变系数 dist
           构成 pinhole + 径向/切向畸变模型，由 cv2.calibrateCamera 求得。

② 齐次变换 T（4x4）与位姿链
   大白话：把"转多少 + 挪多少"打包成一张 4x4 表，两段位姿相乘就是"接力"，
          比如"相机看到物体"乘"相机装在手上"，就变成"手看到物体"。
   规范定义：SE(3) 刚体变换 T = [[R, t], [0, 1]]，R∈SO(3)、t∈R³；
           链式法则 T_A_C = T_A_B · T_B_C（右下角标从右往左读）。

③ 手眼标定矩阵 X（eye-in-hand 专用）
   大白话：相机是焊在机械臂末端的，X 就是"相机相对末端偏了多少、转了多少"，
          标定一次就不变了；知道它，才能把照片里的像素换算到底座坐标系。
   规范定义：求解 AX = XB 得固定变换 X = T_end_cam（末端系←相机系），
           使 T_base_cam(q) = T_base_end(q) · X 对任意构型 q 成立。

════════════════════════════════════════════════════════════════════════
本文件算的完整链路
════════════════════════════════════════════════════════════════════════
    像素 (u,v) + 深度 Z（工作台抓取平面高度）
        │  用 K 反投影
        ▼
    相机系射线 + 尺度 s          →  P_cam = s · K^-1 · [u, v, 1]
        │  用 6 路位置做正运动学
        ▼
    T_base_end(q)                →  T_base_cam = T_base_end · X
        │  射线变到基座系
        ▼
    基座系射线 O + λ·D           →  与平面 z = Z 求交
        ▼
    工作台坐标 (x, y, Z) cm      →  喂给 arm_ik.ArmIK.solve()

⚠️ 诚实边界（本文件不解决、也绝不假装解决的事）：
    · X 与 K 从哪来？本文件只读 JSON，不做标定。
    · 若 JSON 里带 "placeholder": true，说明是按名义值填的占位数据，
      算出来的 (x, y) 只用于打通代码链路，**不能当作定位精度**。
    · 单目没有真实深度：Z 必须由外部给定（抓取平面已知），这不是 3D 重建。
"""

import json
import math
import os

import numpy as np

# OpenCV 只在「连通域分割物体」时用到（object_above_table）。做成可选依赖：
# 纯几何求解、localize、localize_with_depth 都不需要它，缺 cv2 时那些功能照常能用。
try:
    import cv2
except ImportError:
    cv2 = None


# ---------------------------------------------------------------------------
# 畸变：像素 -> 归一化像点的反解（与 OpenCV 同一模型，纯 numpy，不依赖 cv2）
# ---------------------------------------------------------------------------
# 为什么运行端也要做：标定用带畸变的模型解 PnP（handeye_collect 的 DIST），
# 定位却按纯针孔反投影时，同一个像素会被当成另一条视线 —— 25cm、画面四角约 3.5mm。
# 做法选「单点迭代反解」而不是「整幅 undistort」：深度图与彩色图是逐像素对齐的，
# 整幅重采样会破坏这层对应；只把 (u,v) 反解成无畸变归一化坐标，深度值仍取原像素。
def _dist5(dist):
    """把 dist 归一成 5 参 [k1,k2,p1,p2,k3]；None/全零返回 None（= 无畸变）。"""
    if dist is None:
        return None
    d = np.asarray(dist, dtype=float).reshape(-1)
    if d.size == 0:
        return None
    if d.size == 4:                      # OpenCV 4 参写法 [k1,k2,p1,p2]
        d = np.array([d[0], d[1], d[2], d[3], 0.0])
    elif d.size >= 5:
        if d.size >= 8 and np.any(d[5:8]):
            # 本项目设备 k4..k6 全 0（2026-12-03 复读 9 条）；真有值就是有理模型，
            # 下面的迭代式不成立，宁可报错也不许悄悄截断。
            raise ValueError("dist 含 k4..k6 非零（有理模型），本模块只实现 5 参多项式模型")
        d = d[:5]
    else:
        raise ValueError("dist 至少 4 个系数（[k1,k2,p1,p2] 或 5 参），实际 %d 个" % d.size)
    if not np.all(np.isfinite(d)):
        raise ValueError("dist 里有非有限值：%r" % (d.tolist(),))
    if not np.any(d):
        return None
    return d


def undistort_normalized(xd, yd, dist, iters=20):
    """『带畸变的归一化像点』→『无畸变的归一化像点』，模型与 OpenCV 逐字一致：

        x_d = x·(1 + k1r² + k2r⁴ + k3r⁶) + 2p1xy + p2(r² + 2x²)
        y_d = y·(1 + k1r² + k2r⁴ + k3r⁶) + p1(r² + 2y²) + 2p2xy

    反解用不动点迭代（OpenCV undistortPoints 同法）：把切向项与径向多项式移到右边反复回代。
    本项目 |k1| ≈ 0.016，20 次迭代在 r≤1.1 上残差 < 1e-9（归一化单位，约 1e-6 px，见自检 6）。
    支持标量与数组；dist 为空/全零时原样返回。
    """
    d = _dist5(dist)
    xd = np.asarray(xd, dtype=float)
    yd = np.asarray(yd, dtype=float)
    if d is None:
        return xd.copy(), yd.copy()
    k1, k2, p1, p2, k3 = d
    x = xd.copy()
    y = yd.copy()
    for _ in range(int(iters)):
        r2 = x * x + y * y
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return x, y


# ---------------------------------------------------------------------------
# 基础矩阵工具
# ---------------------------------------------------------------------------
def pose_from_rt(R, t):
    """3x3 旋转 + 3 维平移 -> 4x4 齐次变换。

    大白话：把"转"和"挪"塞进同一张 4x4 表，之后就能用一次乘法连着算。
    规范定义：T = [[R, t], [0, 1]] ∈ SE(3)。
    """
    T = np.eye(4, dtype=float)
    T[:3, :3] = np.asarray(R, dtype=float).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def inv_pose(T):
    """求刚体变换的逆：把"从 A 到 B"倒成"从 B 到 A"。

    规范定义：T^-1 = [[R^T, -R^T·t], [0, 1]]；旋转阵正交，逆等于转置，
    比直接 np.linalg.inv 快且不引入数值误差。
    """
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4, dtype=float)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def rot_to_rpy_deg(R):
    """旋转阵 -> 欧拉角（度，ZYX 顺序），仅用于打印给人看，不参与解算。"""
    R = np.asarray(R, dtype=float).reshape(3, 3)
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy < 1e-9:
        rx = math.atan2(-R[1, 2], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    else:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]


# ---------------------------------------------------------------------------
# JSON 读取：X / 内参 K / 占位标记
# ---------------------------------------------------------------------------
class CalibData:
    """一份标定数据的容器：X 矩阵、内参、畸变、以及"是否占位"的诚实标记。

    大白话：就是个三层小盒子，把三个 JSON 里的关键数字归拢到一起，
           顺便记住"这些数字是实测的还是我瞎填的"。
    规范定义：标定数据聚合对象（calibration bundle），含 T_end_cam∈SE(3)、
           K∈R^{3x3}、dist∈R^{1x5}、flags 元数据。
    """

    def __init__(self, X, K, dist, X_placeholder, K_placeholder, sources):
        self.X = np.asarray(X, dtype=float).reshape(4, 4)
        self.K = np.asarray(K, dtype=float).reshape(3, 3)
        self.dist = np.asarray(dist, dtype=float).reshape(-1)
        self.X_placeholder = bool(X_placeholder)
        self.K_placeholder = bool(K_placeholder)
        # sources 记录每个文件从哪读的，报错时能一眼看出读错了哪个
        self.sources = dict(sources or {})

    @property
    def placeholder(self):
        """任一份数据是占位 -> 整体算占位（宁可保守，不夸大）。"""
        return self.X_placeholder or self.K_placeholder

    def flag_text(self):
        """给页面显示的一行中文说明，避免把占位数据当实测结果。"""
        if not self.placeholder:
            return "实测标定数据"
        parts = []
        if self.X_placeholder:
            parts.append("X(手眼矩阵)为占位值")
        if self.K_placeholder:
            parts.append("K(相机内参)为占位值")
        return "、".join(parts) + "；结果仅打通链路，不代表定位精度"

    def matrix_ok(self):
        """检查矩阵本身是否合理（正交性 / 末行 / 焦距正号），不检查数值准确性。

        为什么单独校验：JSON 手改错了（比如把 3x3 写成 4x3）会让后面所有
        矩阵乘法报形状错，错误信息离真正的错处很远，极难排查。
        """
        R = self.X[:3, :3]
        err_R = float(np.max(np.abs(R @ R.T - np.eye(3))))
        err_last = float(np.max(np.abs(self.X[3, :] - np.array([0, 0, 0, 1.0]))))
        det = float(np.linalg.det(R))
        fx, fy = float(self.K[0, 0]), float(self.K[1, 1])
        problems = []
        if err_R > 1e-6:
            problems.append("X 的旋转部分不正交（|R·R^T - I|max=%.2e）" % err_R)
        if err_last > 1e-9:
            problems.append("X 最后一行应为 [0,0,0,1]（偏差 %.2e）" % err_last)
        if abs(det - 1.0) > 1e-6:
            problems.append("X 的旋转行列式=%.6f，应为 +1" % det)
        if fx <= 0 or fy <= 0:
            problems.append("内参焦距必须为正（fx=%.1f, fy=%.1f）" % (fx, fy))
        return (len(problems) == 0), problems


def load_calib(X_path, K_path):
    """从两个 JSON 读出手眼 X 与相机内参 K；缺字段就抛一条能看懂的错误。

    为什么分开读两个文件：X 由 handeye_collect.py solve --write 产出，K 由 intrinsics 产出，
    它们本来是两个独立产物、可以分别重做；强行合成一个文件会导致重标内参时
    不得不重解 X（其实没必要）。
    """
    if not os.path.isfile(X_path):
        raise FileNotFoundError("找不到手眼矩阵文件：%s" % X_path)
    if not os.path.isfile(K_path):
        raise FileNotFoundError("找不到相机内参文件：%s" % K_path)

    with open(X_path, "r", encoding="utf-8") as f:
        dx = json.load(f)
    with open(K_path, "r", encoding="utf-8") as f:
        dk = json.load(f)

    if "X_matrix" not in dx:
        raise ValueError("%s 里没有 X_matrix 字段（应由 handeye_collect.py solve --write 生成）" % X_path)
    # 2026-11-10 新增：solve 现在会给结果打 valid 标记。被判无效的 X 绝不能进链路 ——
    # 它的矩阵本身是正交的，能骗过下面的矩阵合法性检查，但坐标会错十几厘米。
    # 老文件没有这个字段（get 返回 None），按"未判定"放行，保持向后兼容。
    if dx.get("valid") is False:
        why = "；".join(dx.get("reasons") or []) or "未记录原因"
        raise ValueError(
            "%s 被判为无效解（status=%s）：%s。请重新采集并 solve，别拿它算坐标。"
            % (X_path, dx.get("status", "UNKNOWN"), why))
    # 内参文件兼容两种写法：camera_matrix（handeye_collect --write 的输出）
    # 与 mtx（部分 OpenCV 教程习惯），避免因为名字不同就读不进来。
    K_raw = dk.get("camera_matrix", dk.get("mtx", dk.get("K")))
    if K_raw is None:
        raise ValueError("%s 里没有 camera_matrix 字段（应由 handeye_collect --write 生成）" % K_path)

    X = np.asarray(dx["X_matrix"], dtype=float)
    K = np.asarray(K_raw, dtype=float)
    dist = np.asarray(dk.get("dist_coeff", dk.get("dist", [0, 0, 0, 0, 0])), dtype=float).reshape(-1)

    cal = CalibData(
        X=X, K=K, dist=dist,
        X_placeholder=dx.get("placeholder", False),
        K_placeholder=dk.get("placeholder", False),
        sources={"X": os.path.abspath(X_path), "K": os.path.abspath(K_path)},
    )
    ok, problems = cal.matrix_ok()
    if not ok:
        raise ValueError("标定数据不合法：" + "；".join(problems))
    # 内参对应哪一档分辨率：像素换算要用它做基准，不能假定 1920
    isz = dk.get("image_size") or dx.get("image_size")
    cal.image_size = [float(t) for t in isz] if isz else [1920.0, 1080.0]
    return cal


# ---------------------------------------------------------------------------
# 正运动学：位置 -> 末端位姿（与 handeye_collect.pose_from_positions 同一模型）
# ---------------------------------------------------------------------------
class Kinematics:
    """把 6 路位置换算成末端位姿 T_base_end，供手眼链使用。

    大白话：给定六个舵机各自被推到哪，算出"手尖现在在底座坐标系的哪里、朝哪"。
    规范定义：正运动学（Forward Kinematics, FK）q ↦ T_base_end(q) ∈ SE(3)。

    为什么不另写一份常量表：尺寸只认 arm_params.json 一处；
    这里读 arm_params.json，与 web_control.py / arm_ik.py 共用同一份标定表，
    避免"标定用 A 尺寸、定位用 B 尺寸"这种最难查的偏差。
    """

    def __init__(self, params_path, ik=None):
        with open(params_path, "r", encoding="utf-8") as f:
            p = json.load(f)
        self.L1 = float(p["L1"])
        self.L2 = float(p["L2"])
        self.L3 = float(p["L3"])
        self.H = float(p["shoulder_height"])
        self.wrist_ecc = float(p.get("wrist_ecc", 0.0))
        self.ecc_dir = float(p.get("ecc_dir", 0.0))
        self.params_path = os.path.abspath(params_path)
        # ik 用于"位置 -> 物理角"的反向插值；复用 ArmIK.to_angles 免得再写一份标定表解析
        if ik is None:
            import sys
            here = os.path.dirname(os.path.abspath(params_path))
            if here not in sys.path:
                sys.path.insert(0, here)
            from arm_ik import ArmIK
            ik = ArmIK(params_path)
        self.ik = ik

    def positions_to_angles(self, positions):
        """6 路位置(位置单位) -> 6 路物理绝对角(度)。

        为什么要这一步：arm_params.json 存的是"舵机角度"（J3 相对大臂、J4 相对小臂），
        而 FK 公式用的是"绝对俯仰角"。换算关系与 arm_ik.ArmIK.positions_to_solve_angles 一致：
            θ1 = s1
            θ2 = s2
            θ3 = s3 + θ2
            θ4 = s4 + 180 + θ3
        若两处不统一，手眼 X 会与定位链错位一个关节角，表现为"越靠近边缘偏得越多"。
        """
        s = self.ik.to_angles([int(p) for p in positions])
        th1, th2 = s[0], s[1]
        th3 = s[2] + th2
        th4 = s[3] + 180.0 + th3
        return [th1, th2, th3, th4, s[4], s[5]]

    def fk(self, angles_deg):
        """6 路物理绝对角(度) -> T_base_end（末端相对基座，平移单位 cm）。"""
        t1 = math.radians(angles_deg[0] + 90.0)
        t2 = math.radians(angles_deg[1] + 90.0)
        t3 = math.radians(angles_deg[2] + 90.0)
        t4 = math.radians(angles_deg[3] - 90.0)

        radial = (self.L1 * math.cos(t2) + self.L2 * math.cos(t3)
                  + self.L3 * math.cos(t4))
        vert = (self.H + self.L1 * math.sin(t2) + self.L2 * math.sin(t3)
                + self.L3 * math.sin(t4))
        x = radial * math.cos(t1)
        y = radial * math.sin(t1)
        z = vert

        if self.wrist_ecc > 1e-6:
            psi = math.radians(angles_deg[0] + 90.0 + self.ecc_dir)
            ec = self.wrist_ecc * math.cos(math.radians(angles_deg[3]))
            x += ec * math.cos(psi)
            y += ec * math.sin(psi)

        # 姿态：先绕基座 Z 偏航，再绕腕 Y 俯仰。
        # 🔴 俯仰角取 -t4（11-10 修）：位置公式里 L3 方向是 (cos t4, +sin t4)，
        #   而 Ry(a)·(1,0,0) = (cos a, −sin a)，符号天生相反；要让末端 X 轴与
        #   L3 指向一致只能取 -t4。写成 +t4 会让末端姿态随 θ4 反向转（镜像），
        #   手眼标定解不干净。与 handeye_collect.pose_from_positions 保持同一模型。
        c1, s1 = math.cos(t1), math.sin(t1)
        c4, s4 = math.cos(t4), math.sin(t4)
        Rz = np.array([[c1, -s1, 0], [s1, c1, 0], [0, 0, 1]], dtype=float)
        Ry = np.array([[c4, 0, -s4], [0, 1, 0], [s4, 0, c4]], dtype=float)
        return pose_from_rt(Rz @ Ry, [x, y, z])

    def fk_positions(self, positions):
        """位置一步到位的便捷封装（内部就是 to_angles + fk）。"""
        return self.fk(self.positions_to_angles(positions))


# ---------------------------------------------------------------------------
# 核心：像素 -> 基座系射线 -> 与抓取平面求交
# ---------------------------------------------------------------------------
def pixel_to_ray_cam(u, v, K, dist=None):
    """像素 (u,v) -> 相机系射线方向（已按 z 分量归一，即 (x/z, y/z, 1)）。

    大白话：从相机光心出发，穿过照片上这个点，射出去的那根线。
    规范定义：先把像素换成归一化像点 (x_d, y_d) = ((u-cx)/fx, (v-cy)/fy)；
             若给了 dist，再用 undistort_normalized() 反解掉镜头畸变得到 (x, y)；
             返回 (x, y, 1)，便于后面用 λ 缩放求交点。

    dist 省略/全零时与旧版 K^-1·[u,v,1] 完全等价（无剪切项）；给了 5 参就与标定同一模型。
    """
    K = np.asarray(K, dtype=float)
    fx, fy = float(K[0, 0]), float(K[1, 1])
    if not (np.isfinite(fx) and np.isfinite(fy)) or abs(fx) < 1e-12 or abs(fy) < 1e-12:
        raise ValueError("内参矩阵不可逆或 u/v 非法，无法反投影")
    xd = (float(u) - float(K[0, 2])) / fx
    yd = (float(v) - float(K[1, 2])) / fy
    d5 = _dist5(dist)
    if d5 is not None:
        xu, yu = undistort_normalized(xd, yd, d5)
        xd, yd = float(xu), float(yu)
    return np.array([xd, yd, 1.0], dtype=float)


def ray_plane_intersect(origin, direction, plane_z_m):
    """射线 O + λ·D 与平面 z = plane_z_m 的交点 λ；平行或反向时抛错。

    大白话：从相机的眼睛沿视线看出去，视线打在桌面上的那一点。
    规范定义：解 O_z + λ·D_z = z_plane_m，得 λ = (z_plane_m - O_z) / D_z。
             要求 |D_z| 足够大（视线不能与桌面近乎平行，否则误差爆炸）
             且 λ > 0（交点必须在相机前方，不能是"背后"的延长线）。
    🔴 单位：origin / direction / plane_z_m 都是**米（m）**——与其调用方
       `localize(plane_z_cm)` 的厘米刻意不同名不同单位：PnP/手眼链用 m、
       展示用 cm。传错就是 100 倍偏差，故用后缀把这条边界钉死。
    """
    dz = float(direction[2])
    if abs(dz) < 1e-3:
        raise ValueError("视线几乎与抓取平面平行（D_z=%.4f），无法求交；请让相机朝下看" % dz)
    lam = (float(plane_z_m) - float(origin[2])) / dz
    if lam <= 0:
        raise ValueError("交点落在相机背后（λ=%.3f），检查 Z 与手眼矩阵符号" % lam)
    return lam


def depth_at(depth_mm, u, v, patch=9, k_scale=1.0):
    """从深度图里取 (u,v) 处的稳健深度（mm），返回 (depth_mm, 质量信息)。

    为什么不直接取一个像素：单像素深度带着光子噪声、量化台阶和边缘飞点，
    同一处连拍抖动可以到 ±3mm；而抓取要的是"这个点所在的表面在哪"。
    做法：取 patch×patch 邻域的有效点，先在相机系里最小二乘拟合局部平面，
    再把这个平面在 (u,v) 处求值。平面拟合同时给出残差，能反过来暴露
    "这一片不是平面"（贴着物体边缘、或跨了桌沿）——这种点宁可报不可信。

    返回 (depth_mm_float, {"n": 有效点数, "rms_mm": 平面残差, "ok": 是否可信})。
    """
    import numpy as _np
    d = _np.asarray(depth_mm)
    if d.ndim != 2:
        raise ValueError("深度图必须是二维数组")
    h, w = d.shape
    half = max(1, int(patch) // 2)
    u, v = int(round(u * k_scale)), int(round(v * k_scale))
    u0, u1 = max(0, u - half), min(w, u + half + 1)
    v0, v1 = max(0, v - half), min(h, v + half + 1)
    if u0 >= u1 or v0 >= v1:
        raise ValueError("像素 (%d,%d) 不在深度图范围内（%dx%d）" % (u, v, w, h))
    sub = d[v0:v1, u0:u1].astype(_np.float32)
    ys, xs = _np.where(sub > 0)
    if ys.size < 6:
        raise ValueError("该点附近有效深度太少（%d 个），深度缺失" % ys.size)
    z = sub[ys, xs] / 1000.0
    # 用归一化像素先算方向，再乘深度得到相机系点（不需要内参也能拟合平面方向，
    # 但要把内参带进来才好求值，所以这里用"像素→射线"比例近似，误差在 1/1000 量级）
    # 畸变故意不在这里反解：px/py 是相对目标像素的切向偏移，patch 半径内畸变对方向的
    # 影响是二阶小量，远小于深度噪声；需要精确反解的是单点反投影 pixel_to_ray_cam()。
    px = xs + u0 - u
    py = ys + v0 - v
    P = _np.stack([px * z, py * z, z], 1)          # 以焦距为单位的方向×深度
    c0 = P.mean(0)
    try:
        _u_, _s_, Vt = _np.linalg.svd(P - c0, full_matrices=False)
        n = Vt[2]
        rms = float(_np.sqrt(_np.mean((((P - c0) @ n) ** 2))))
    except Exception:
        n, rms = _np.array([0, 0, 1.0]), 999.0
    if abs(n[2]) < 1e-6:
        raise ValueError("该处深度面几乎与光轴平行，取不到稳定值")
    # 平面方程 n·(P-c0)=0；求 (px,py)=(0,0) 时的 z
    # n0*px*z + n1*py*z + n2*z = n·c0  →  z = n·c0 / n2   (px=py=0)
    z_val = float((n @ c0) / n[2])
    info = {"n": int(ys.size), "rms_mm": rms * 1000.0,
            "ok": bool(ys.size >= 12 and rms * 1000.0 < 6.0 and z_val > 0)}
    return z_val * 1000.0, info


def object_above_table(depth_mm, calib, kin, positions, K, table_z_cm=0.0,
                       min_height_cm=0.8, img_w=640.0, max_radius_cm=32.0):
    """把整幅深度图投到基座系，返回"高于桌面且在臂可达范围内"的连通块。

    为什么必须限定可达半径：深度图里高于桌面的东西远不止待抓物 ——
    笔记本、纸箱、墙面全都比桌面高，而且彼此连通。不加范围限制，
    最大的那个"物体"永远是背景，报出来的 54x26x10cm 毫无意义。

    返回 list，每项 {x, y, z_top, w_cm, d_cm, h_cm, vol_cm3, n_px}，按点数降序。
    w_cm/d_cm 是水平外接边长，h_cm 取 z 的 5%~95% 分位差（外接会虚高），
    vol_cm3 只是外接盒体积，仅供参考，不等于真实体积。
    """
    import numpy as _np
    d = _np.asarray(depth_mm).astype(_np.float32) / 1000.0
    if cv2 is None:
        raise RuntimeError("需要 opencv 才能做连通域分析")
    h, w = d.shape
    # K 允许两种形态：3x3 矩阵（本项目 camera_matrix）或 SDK 上报的 dict{fx,fy,cx,cy}。
    # 不统一就会在 float(dict) 上直接崩 —— 而这两条来源都是"合法内参"。
    if isinstance(K, dict):
        K = _np.array([[K["fx"], 0, K["cx"]],
                       [0, K["fy"], K["cy"]],
                       [0, 0, 1]], dtype=float)
    K = _np.asarray(K, dtype=float)
    T_be = kin.fk_positions(positions)
    T_be_m = T_be.copy()
    T_be_m[:3, 3] = T_be_m[:3, 3] / 100.0
    T_bc = T_be_m @ calib.X
    R, t = T_bc[:3, :3], T_bc[:3, 3]
    vs, us = _np.where(d > 0)
    if vs.size < 500:
        return []
    z = d[vs, us]
    # 与 localize/localize_with_depth 同一套反投影：先反解畸变，再乘 Z。
    # 这段当前无调用方（见总表 §16），但留着「纯针孔」就等于埋一个 3.5mm 的坑，故一并改。
    xd = (us.astype(float) - K[0, 2]) / K[0, 0]
    yd = (vs.astype(float) - K[1, 2]) / K[1, 1]
    d5 = _dist5(getattr(calib, "dist", None))
    if d5 is not None:
        xd, yd = undistort_normalized(xd, yd, d5)
    P = _np.stack([xd * z, yd * z, z], 1)
    B = (R @ P.T).T + t
    above = B[:, 2] > (table_z_cm / 100.0 + min_height_cm / 100.0)
    if above.sum() < 200:
        return []
    mask = _np.zeros((h, w), _np.uint8)
    mask[vs[above], us[above]] = 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _np.ones((7, 7), _np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _np.ones((5, 5), _np.uint8))
    n, lab, stats, cen = cv2.connectedComponentsWithStats(mask, 8)
    out = []
    for li in range(1, n):
        sel = (lab[vs, us] == li)
        if sel.sum() < 250:
            continue
        Q = B[sel]
        cx, cy = Q[:, 0].mean() * 100, Q[:, 1].mean() * 100
        # 可达范围闸门：超出臂展的东西不可能是抓取目标，直接不报
        if (cx * cx + cy * cy) ** 0.5 > max_radius_cm or cy < 0:
            continue
        lo, hi = Q.min(0), Q.max(0)
        size = (hi - lo) * 100.0
        z5, z95 = np.percentile(Q[:, 2], 5) * 100, np.percentile(Q[:, 2], 95) * 100
        out.append({
            "x": float(cx), "y": float(cy),
            "z_top": float(z95),
            "w_cm": float(size[0]), "d_cm": float(size[1]),
            "h_cm": float(max(0.0, z95 - max(z5, table_z_cm))),
            "vol_cm3": float(size[0] * size[1] * size[2]), "n_px": int(sel.sum()),
        })
    out.sort(key=lambda r: -r["n_px"])
    return out


def localize_with_depth(calib, kin, positions, u, v, depth_mm, img_w=640.0):
    """用深度图的实测距离算 3D 点，不需要"抓取平面"这个假设。

    大白话：射线法要知道"打在桌面的哪一层"，所以得给 plane_z_cm（单位 cm）；
           深度相机直接告诉你这一点离相机多远，平面假设就不需要了。
    规范定义：P_base = T_base_end(q) · X · (d·ray(u,v))，ray 由 pixel_to_ray_cam 按
             K_s（按当前图像宽度缩放）反投影，**并按 calib.dist 反解畸变**；d 是该像素的深度（m）。

    img_w 是传入像素所在图像的宽度：X 与手眼链与分辨率无关，但 K 是按 1920 存的，
    640×360 的深度图必须把 K 缩 1/3 再用（实测 cx/fx 严格按 3 倍吻合，可直接缩）。

    返回 dict：x/y/z（cm，基座系）、depth_cm、T_base_end、T_base_cam。
    深度无效（0）或超出合理范围时报错，不返回"看起来对"的坐标。
    """
    if not (depth_mm and float(depth_mm) > 0):
        raise ValueError("该像素没有有效深度（0 表示深度缺失），换个点或先补洞")
    s = float(img_w) / 1920.0
    K = np.asarray(calib.K, dtype=float).copy()
    K[0, :] *= s
    K[1, :] *= s
    d_m = float(depth_mm) / 1000.0
    # 反投影必须与标定同一畸变模型：深度 Z 沿光轴，方向取自「无畸变归一化坐标」。
    # 不做这一步，四角 25cm 处会偏约 3.5mm（C-02/E-01 的余量）。
    ray = pixel_to_ray_cam(u, v, K, getattr(calib, "dist", None))
    p_cam = ray * d_m
    T_be = kin.fk_positions(positions)
    T_be_m = T_be.copy()
    T_be_m[:3, 3] = T_be_m[:3, 3] / 100.0
    T_bc = T_be_m @ calib.X
    p_base = T_bc[:3, :3] @ p_cam + T_bc[:3, 3]
    return {
        "x": float(p_base[0] * 100.0),
        "y": float(p_base[1] * 100.0),
        "z": float(p_base[2] * 100.0),
        "depth_cm": float(d_m * 100.0),
        "T_base_end": T_be.tolist(),
        "T_base_cam": T_base_cam_to_list(T_bc),
        "placeholder": calib.placeholder,
        "flag": calib.flag_text(),
    }


class EyeInHandLocalizer:
    """把"像素 + 当前位置 + 标定数据"变成"工作台坐标"，就是眼在手定位器。

    大白话：给它一张照片上的点、再告诉它机械臂此刻的姿势，
           它就能说出这个点在桌面上哪儿（单位 cm）。
    规范定义：eye-in-hand 局部化器，实现
           P_base = T_base_end(q) · X · (s·K^-1·[u,v,1]) 与 z=Z 平面求交。
    """

    def __init__(self, calib, kin, min_depth=1.0, max_depth=300.0):
        self.calib = calib
        self.kin = kin
        # 视线长度护栏：太小说明点打在相机壳上，太大说明几乎平视或手眼矩阵离谱。
        # 有护栏才能把"算错了"变成一句人话提示，而不是返回一个荒谬坐标。
        self.min_depth = float(min_depth)
        self.max_depth = float(max_depth)

    def localize(self, u, v, positions, plane_z_cm=None, img_w=None):
        """像素 -> 工作台 (x, y, z) cm。返回 dict，含可视化需要的中间量。

        参数：
            u, v     像素坐标（**img_w 那档分辨率**下的像素）
            positions   6 路位置（来自 /api/state，即当前构型）
            plane_z_cm  抓取平面高度 cm，必须显式传入（已取消 grab_height 默认值）；
                        🔴 单位 cm，与 ray_plane_intersect 的 plane_z_m（m）刻意分名
            img_w    该像素所在图像的宽度。K 是按 1920 存的，推流缩到 960 或深度档 640
                     时像素尺度差 2~3 倍，不换算就等于把整幅图当成了中心附近 ——
                     这是「点选能算出一个值、但偏得离谱」的经典原因。默认按 1920 处理。

        返回字段：
            x, y, z       工作台坐标（cm）
            depth         相机光心到交点的距离（cm）
            T_base_end    末端位姿（cm）
            T_base_cam    相机位姿（cm）
            placeholder   是否占位数据
        """
        if plane_z_cm is None:
            raise ValueError("localize() 需要显式 plane_z_cm（抓取平面高度 cm）；已取消 grab_height 默认值")
        if len(positions) != 6:
            raise ValueError("需要 6 路位置，实际收到 %d 个" % len(positions))

        # ① 相机系射线（z=1 的归一化方向）。K 按 1920 存，像素来自别的档位时先把 K 缩过去；
        #    畸变随 calib.dist 一起进反投影（与标定同一模型，归一化坐标与分辨率无关）。
        K = np.asarray(self.calib.K, dtype=float)
        w0 = float(np.asarray(self.calib.image_size, dtype=float)[0]) if getattr(self.calib, "image_size", None) else 1920.0
        if img_w and abs(float(img_w) - w0) > 0.5:
            K = K.copy()
            _s = float(img_w) / w0
            K[0, :] *= _s
            K[1, :] *= _s
        d_cam = pixel_to_ray_cam(u, v, K, getattr(self.calib, "dist", None))

        # ② 当前构型下末端位姿：用 FK 得 T_base_end（cm）
        T_base_end = self.kin.fk_positions(positions)

        # ③ 手眼链：T_base_cam = T_base_end · X。
        #    X 的平移单位是 m（handeye_collect solve 存的），末端位姿是 cm，
        #    这里必须先把 T_base_end 的平移换成 m 再乘，否则相机位置会被放大 100 倍 ——
        #    这是本文件最容易写错的一行，故单独换算而不是全链统一 m。
        T_be_m = T_base_end.copy()
        T_be_m[:3, 3] = T_be_m[:3, 3] / 100.0
        T_bc_m = T_be_m @ self.calib.X

        # ④ 方向向量不带平移，直接在"末端系 -> 基座系"旋转下变换；
        #    注意 X 作用顺序：先把相机系方向变到末端系，再随末端姿态变到基座系。
        R_be = T_be_m[:3, :3]
        R_cam_to_base = R_be @ self.calib.X[:3, :3]
        d_base = R_cam_to_base @ d_cam

        # ⑤ 与平面 z = plane_z_cm（cm）求交；传给 ray_plane_intersect 前换成 m
        origin_cm = T_bc_m[:3, 3] * 100.0
        lam_m = ray_plane_intersect(origin_cm / 100.0, d_base, plane_z_cm / 100.0)
        depth_cm = lam_m * 100.0
        if not (self.min_depth <= depth_cm <= self.max_depth):
            raise ValueError("视线长度 %.1f cm 超出合理范围 [%.1f, %.1f]："
                             "检查 Z、手眼矩阵或缺省位置是否对得上当前臂姿"
                             % (depth_cm, self.min_depth, self.max_depth))

        p_base_m = origin_cm / 100.0 + lam_m * d_base
        x, y = p_base_m[0] * 100.0, p_base_m[1] * 100.0

        return {
            "x": float(x),
            "y": float(y),
            "z": float(plane_z_cm),
            "depth": float(depth_cm),
            "T_base_end": T_base_end.tolist(),
            "T_base_cam": T_base_cam_to_list(T_bc_m),
            "placeholder": self.calib.placeholder,
            "flag": self.calib.flag_text(),
        }


def T_base_cam_to_list(T_m):
    """把以 m 为单位的 T_base_cam 转成列表，只用于返回给页面展示（保留原单位）。"""
    return np.asarray(T_m, dtype=float).tolist()


# ---------------------------------------------------------------------------
# 自检：没有硬件也要能验证这条链路算得对
# ---------------------------------------------------------------------------
def _probe_visible_pixel(loc, calib, kin, positions, plane_z_cm=None):
    """找一个"真的在相机视野内、且落在抓取平面上"的像素，供自检复用。

    大白话：随手戳一个屏幕点不一定是桌子，先算准一个肯定打在桌上的点再测。
    规范定义：沿相机光轴 z_cam 反算与 z=Z 平面的交点，再用 K 正投影得 (u,v)。
    返回 (True, (u, v, plane_z_cm)) 或 (False, 失败原因字符串)。plane_z_cm 单位 cm。
    """
    if plane_z_cm is None:
        raise ValueError("_probe_visible_pixel() 需要显式 plane_z_cm（抓取平面高度 cm）")
    T_be = kin.fk_positions(positions)
    T_be_m = T_be.copy()
    T_be_m[:3, 3] = T_be_m[:3, 3] / 100.0
    T_bc = T_be_m @ calib.X
    origin = T_bc[:3, 3]
    R_cb = T_bc[:3, :3]
    axis_base = R_cb @ np.array([0.0, 0.0, 1.0])
    if abs(axis_base[2]) < 1e-6:
        return False, "光轴与抓取平面平行"
    lam = (plane_z_cm / 100.0 - origin[2]) / axis_base[2]
    if lam <= 0:
        return False, "光轴交点落在相机背后（该姿态下相机没朝桌面看）"
    p_cam = R_cb.T @ (origin + lam * axis_base - origin)
    uvw = calib.K @ (p_cam / p_cam[2])
    return True, (float(uvw[0]), float(uvw[1]), plane_z_cm)


def selftest(verbose=True):
    """用完全已知的合成数据反向构造像素，再让本模块算回来，误差必须接近 0。

    为什么这样测：真机要相机、要串口、要标定板，全都齐了才能跑一次；
    但"公式有没有推错"完全可以用合成数据秒级验证 —— 这是本次「软件先行」的核心手法。
    做法（逆问题当正问题用）：
        1) 自己编一个 X（已知）和 K（已知）；
        2) 给一个假设的臂姿 q，摆一块已知的标定板，算出"桌面上的目标点"；
        3) 用同一套公式正着投影出像素 (u, v)；
        4) 把 (u, v) 丢给 localize()，看它能不能还原出第 2 步那个点。
    如果两处公式有符号错、单位错、乘法顺序错，第 4 步一定对不上。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    params = os.path.join(here, "arm_params.json")
    PLANE_Z = 2.0   # 合成数据自检的桌面高度 cm，与真实抓取无关（真实高度由深度相机给）

    # ---- 1) 编一份"已知答案"的标定数据 ----
    # X：与占位标定的**名义安装假设保持一致**（绕 Y 转 180°、t=(0,+2,+3)cm），
    #    这样自检与占位 JSON 用的是同一套假设，改一处不会互相打架（占位生成脚本已于 2026-11-30 删除）。
    #    🔴 2026-11-27 修正：姿态不能再用六轴零位 —— 总线臂零位是「整臂竖直、爪朝上」，
    #    这副 X 在该姿态下光轴是水平的（与桌面平行），求交无解 ⇒ 自检 2 全跳过、自检直接失败。
    #    改用「爪朝下」的抓取位（见下），相机也就朝下看桌面了。
    th = math.radians(180.0)
    R_tool2cam = np.array([[math.cos(th), 0, math.sin(th)],
                           [0, 1, 0],
                           [-math.sin(th), 0, math.cos(th)]], dtype=float)
    X_true = pose_from_rt(R_tool2cam, [0.0, 0.02, 0.03])
    K_true = np.array([[600.0, 0.0, 320.0],
                       [0.0, 600.0, 240.0],
                       [0.0, 0.0, 1.0]], dtype=float)
    cal = CalibData(X=X_true, K=K_true, dist=[0, 0, 0, 0, 0],
                    X_placeholder=False, K_placeholder=False, sources={})
    ok, problems = cal.matrix_ok()
    print("自检 1：标定数据校验 -> %s %s" % ("PASS" if ok else "FAIL", problems or ""))
    if not ok:
        return False

    kin = Kinematics(params)
    loc = EyeInHandLocalizer(cal, kin)

    # ---- 2) 选两个「爪朝下、相机看得见桌面」的合成臂姿 ----
    # 🔴 不能用六轴零位：总线臂零位是「整臂竖直、爪朝上」，相机光轴与桌面平行，求交无解。
    # 这里用两个合成抓取位（J2 620 = 大臂前倾 / J3 420 = 零位 289 再前伸 131 单位≈31° /
    # J4 200 = 零位 677 前倾 477 单位≈114°，把爪压向桌面）。位置都在 10~990 内、不碰固件软限位。
    # ⚠️ 这两个位姿只喂给几何自检的合成数据，不是可直接执行的实机姿态：J4 的前倾量超过手柄保守
    #    限位（gp_teleop 的 J4 lo=425），实机真要走 200 之前，先确认夹爪不会折回撞小臂。
    positions_a = [475, 620, 420, 200, 465, 681]   # 抓取位 A（J1=零位）：相机近垂直朝下，交点距 J1 约 19cm
    positions_b = [575, 620, 420, 200, 465, 681]   # 抓取位 B（J1 在零位上 +100 位置单位 侧摆）
    ok_all = True

    for tag, positions in (("A 抓取位", positions_a), ("B 侧摆位", positions_b)):
        T_be = kin.fk_positions(positions)
        # 反推"相机在哪、朝哪"，再手工造一个桌面上的目标点，正投影成像素
        T_be_m = T_be.copy()
        T_be_m[:3, 3] = T_be_m[:3, 3] / 100.0
        T_bc = T_be_m @ X_true
        origin = T_bc[:3, 3]
        R_cb = T_bc[:3, :3]

        # 目标点由相机自己"看着造"：沿相机正前方（相机 z 轴）投到桌面高度，
        # 即真正落在画面中心的那一点 —— 这样像素必然在视野内，才能顺带验证
        # "像素 -> 反投影 -> 求交"三者在同一套约定下闭合。
        axis_cam = np.array([0.0, 0.0, 1.0], dtype=float)
        axis_base = R_cb @ axis_cam
        if abs(axis_base[2]) < 1e-6:
            print("自检 2（%s）：相机光轴与桌面平行，本姿态跳过" % tag)
            continue
        lam = (PLANE_Z / 100.0 - origin[2]) / axis_base[2]
        target = origin + lam * axis_base          # 单位 m
        target_cm = target * 100.0

        # 基座系 -> 相机系：p_cam = R_bc^T · (p_base - O)
        p_cam_m = R_cb.T @ (target - origin)
        if p_cam_m[2] <= 1e-6:
            print("自检 2（%s）：合成目标点跑到相机背后，换姿态重试" % tag)
            ok_all = False
            continue
        uvw = K_true @ (p_cam_m / p_cam_m[2])
        u, v = float(uvw[0]), float(uvw[1])

        # ---- 3) 正解：本模块应还原出 target ----
        out = loc.localize(u, v, positions, plane_z_cm=PLANE_Z)
        err = math.hypot(out["x"] - target_cm[0], out["y"] - target_cm[1])
        good = err < 1e-6
        ok_all = ok_all and good
        print("自检 2（%s）：像素 (%.1f, %.1f) -> (x=%.4f, y=%.4f) cm  期望 (%.4f, %.4f)  误差 %.2e cm  %s"
              % (tag, u, v, out["x"], out["y"], target_cm[0], target_cm[1], err,
                 "PASS" if good else "FAIL"))

    # ---- 4) 占位标记必须能透传到结果里（防止把占位当实测）----
    # 用自检 2 里实际算出的那个合法像素，别硬编码 (320,240)——换回六轴零位时，
    # 画面中心并不落在桌面上（相机朝前而不是朝下），硬编码会得到"交点在背后"。
    ok_ph, note_ph = _probe_visible_pixel(loc, cal, kin, positions_a, PLANE_Z)
    if not ok_ph:
        print("自检 3：无法构造视野内的像素：%s  FAIL" % note_ph)
        ok_all = False
    else:
        u_ok, v_ok, plane_ok = note_ph
        cal_ph = CalibData(X=X_true, K=K_true, dist=[0, 0, 0, 0, 0],
                           X_placeholder=True, K_placeholder=False, sources={})
        loc_ph = EyeInHandLocalizer(cal_ph, kin)
        out_ph = loc_ph.localize(u_ok, v_ok, positions_a, plane_z_cm=plane_ok)
        good = out_ph["placeholder"] is True and "占位" in out_ph["flag"]
        ok_all = ok_all and good
        print("自检 3：占位标记透传 -> placeholder=%s  flag=%s  %s"
              % (out_ph["placeholder"], out_ph["flag"], "PASS" if good else "FAIL"))

    # ---- 5) 非法输入与几何退化必须被挡住，而不是算出一堆 NaN ----
    # 注意：这里直接测两个"护栏函数"本身，而不是硬凑一张坏的内参矩阵。
    # 第一版曾用 K 第二位写 1e-9 来造"水平视线"，但那只改变像素坐标的纵向缩放、
    # 不改变几何方向，护栏根本不触发 —— 对着错误的对象测，测了等于没测。
    cases = []
    try:
        loc.localize(320.0, 240.0, [300, 681], plane_z_cm=PLANE_Z)
        cases.append(("位置不足 6 路", False, "未报错"))
    except ValueError as e:
        cases.append(("位置不足 6 路", True, str(e)))

    for name, direction, origin, plane_m in (
            ("视线与平面平行", [0.0, 1.0, 0.0], [0.0, 0.0, 0.1], 0.02),
            ("交点落在相机背后", [0.0, 0.0, 1.0], [0.0, 0.0, 0.1], 0.02)):
        try:
            ray_plane_intersect(origin, direction, plane_m)
            cases.append((name, False, "未报错"))
        except ValueError as e:
            cases.append((name, True, str(e)))

    try:
        pixel_to_ray_cam(320.0, 240.0, np.zeros((3, 3)))
        cases.append(("内参矩阵不可逆", False, "未报错"))
    except (ValueError, np.linalg.LinAlgError) as e:
        cases.append(("内参矩阵不可逆", True, str(e)[:60]))

    for name, passed, msg in cases:
        ok_all = ok_all and passed
        print("自检 4（%s）：%s  %s" % (name, "PASS" if passed else "FAIL", msg))

    # ---- 6) 往返一致性：FK -> X -> FK 再取回，等价于 inv_pose 是否写对 ----
    T = kin.fk_positions(positions_a)
    T_inv = inv_pose(T)
    back = T_inv @ T
    err = float(np.max(np.abs(back - np.eye(4))))
    good = err < 1e-9
    ok_all = ok_all and good
    print("自检 5：T^-1·T 应为单位阵，最大偏差 %.2e  %s" % (err, "PASS" if good else "FAIL"))

    # ---- 6) 畸变往返：按设备真值正向加畸变，再反解，应回到原点 ----
    # 用 2026-12-03 从 Gemini E 读到的 rgb_distortion（与手眼标定用的 DIST 同一组）。
    # 判据取归一化单位 1e-9：本项目焦距 1075px，1e-9 归一化 ≈ 1e-6 px，远小于任何像素噪声。
    d_test = [-0.0158261266, 0.00250924728, 0.000518993998, 0.000478648697, 0.0]
    xs = np.array([-0.85, -0.5, 0.0, 0.5, 0.85])
    ys = np.array([-0.45, 0.3, 0.0, -0.3, 0.45])
    r2 = xs * xs + ys * ys
    rad = 1.0 + r2 * (d_test[0] + r2 * (d_test[1] + r2 * d_test[4]))
    xd = xs * rad + 2.0 * d_test[2] * xs * ys + d_test[3] * (r2 + 2.0 * xs * xs)
    yd = ys * rad + d_test[2] * (r2 + 2.0 * ys * ys) + 2.0 * d_test[3] * xs * ys
    xu, yu = undistort_normalized(xd, yd, d_test)
    err_d = float(np.max(np.hypot(xu - xs, yu - ys)))
    good = err_d < 1e-9
    ok_all = ok_all and good
    print("自检 6：畸变往返残差 %.2e（归一化单位）  %s" % (err_d, "PASS" if good else "FAIL"))

    print("-" * 56)
    print("结果：%s" % ("全部通过" if ok_all else "存在失败项，逐条看上面的 FAIL"))
    return ok_all


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == "selftest":
        sys.exit(0 if selftest() else 1)

    # 直接运行 = 打印链路诊断（本机/板上都能跑，不需要相机和串口）
    print("眼在手几何模块 · 链路诊断")
    print("=" * 56)
    here = os.path.dirname(os.path.abspath(__file__))
    Xp = os.path.join(here, "handeye_X.json")
    Kp = os.path.join(here, "camera_intrinsics.json")
    print("X 文件：%s  %s" % (Xp, "存在" if os.path.isfile(Xp) else "不存在"))
    print("K 文件：%s  %s" % (Kp, "存在" if os.path.isfile(Kp) else "不存在"))
    if os.path.isfile(Xp) and os.path.isfile(Kp):
        cal = load_calib(Xp, Kp)
        kin = Kinematics(os.path.join(here, "arm_params.json"))
        loc = EyeInHandLocalizer(cal, kin)
        # 必须用一个「真的在往下看桌面」的姿态。零位是臂全伸竖直朝天，
        # 拿零位跑这条会报「交点落在相机背后」，那是姿态问题不是符号问题。
        positions = [430, 624, 816, 34, 434, 669]
        out = loc.localize(959.0, 537.0, positions, plane_z_cm=0.0)   # 1920x1080 的画面中心
        print("数据状态：%s" % out["flag"])
        print("示例（画面正中心像素 959,537）：x=%.2f y=%.2f cm，视线长 %.1f cm"
              % (out["x"], out["y"], out["depth"]))
        print("手眼平移 t = %s cm" % (np.array(cal.X[:3, 3]) * 100.0).round(2).tolist())
        print("末端欧拉角 rpy = %s 度" % [round(a, 1) for a in rot_to_rpy_deg(cal.X[:3, :3])])
    else:
        print("提示：这两个 JSON 由 handeye_collect.py 采集求解后写出（--write）。")
    print("=" * 56)
    print("提示：运行 `python3 handeye_geometry.py selftest` 可做合成数据自检。")
