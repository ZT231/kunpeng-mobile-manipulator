#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单点静态测量：板心 / 板框原点 在基座系里的位置（不标定，只量）。

为什么要单独有这个脚本
----------------------
`target_pose_in_base.center_m` 的历史坑（2026-12-05 已修）：它以前存的是 solvePnP 的 t
—— 那是**板框原点**（ChArUco 板坐标原点在板的边角，第一个内角点在 (SQ,SQ)），
不是板心。板心在板内 (8.91, 5.94)cm，换算到基座系后与原点最多可差 10.7cm。
现在 `--write` 里 `center_m` 已是真板心、原义移到 `origin_m`；
但**老文件里的 center_m 仍可能是原点**，所以本脚本两个量都算、都打印。

本脚本一次输出两个量：
  r_origin —— 板框原点到 J1 轴的水平距离（旧口径，用于和历史值对齐）
  r_center —— 板心到 J1 轴的水平距离（卷尺量的是这个）

精度手段
--------
1. 亚像素角点：CORNER_REFINE_SUBPIX + 收紧迭代精度；
2. solvePnP 之后再做 solvePnPRefineLM；
3. 连拍 N 帧各自独立求解，报均值/标准差/极差 —— 标准差才是这次的随机误差，
   极差用来暴露"某一帧抓糊了"；
4. 前后各读一次关节位置，差 >1 单位就报警（臂动了，数据不认）。

用法
----
  python3 -u measure_board.py [--frames 15] [--out /tmp/board_measure.json]
"""

import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
import cv2

import handeye_collect as hc


# ---------------------------------------------------------------- 板几何
def board_geometry():
    """返回 (板框原点->板心 的偏移[米], 校验信息)。

    OpenCV CharucoBoard 的板坐标系原点在**板的边角**，
    第一个内角点在 (SQ, SQ, 0)；板心 = 内角点三维点的均值。
    这里不写死常数，直接从 getChessboardCorners() 算，OpenCV 换版本也不会错。
    """
    obj = np.asarray(hc.CHARUCO_BOARD.getChessboardCorners(), float)
    center = obj.mean(axis=0)
    info = {
        "n_corner_obj": int(obj.shape[0]),
        "obj_first_mm": [round(float(v) * 1000, 3) for v in obj[0]],
        "obj_min_mm": [round(float(v) * 1000, 3) for v in obj.min(axis=0)],
        "obj_max_mm": [round(float(v) * 1000, 3) for v in obj.max(axis=0)],
        "center_from_origin_mm": [round(float(v) * 1000, 3) for v in center],
    }
    return center, info


def make_detector():
    """自己造一个带亚像素精化的 ChArUco 检测器（不污染 hc 的全局实例）。"""
    dp = cv2.aruco.DetectorParameters()
    dp.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dp.cornerRefinementWinSize = 5
    dp.cornerRefinementMaxIterations = 100
    dp.cornerRefinementMinAccuracy = 0.01
    cp = cv2.aruco.CharucoParameters()
    return cv2.aruco.CharucoDetector(hc.CHARUCO_BOARD, cp, dp)


def solve_one(det, bgr):
    """单帧 -> cTt(4x4) 与诊断。cTt 是「板框原点」在相机系里的位姿。"""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ch_c, ch_i, mk_c, mk_i = det.detectBoard(gray)
    n_c = 0 if ch_i is None else len(ch_i)
    n_m = 0 if mk_i is None else len(mk_i)
    if ch_c is None or n_c < hc.MIN_CHARUCO_CORNERS:
        return None, {"reason": "角点不足 %d/%d" % (n_c, hc.N_CHARUCO_CORNERS),
                      "n_corner": n_c, "n_marker": n_m}

    ids = np.asarray(ch_i).reshape(-1).astype(np.int32)
    img = np.asarray(ch_c, np.float32).reshape(-1, 1, 2)
    obj_all = np.asarray(hc.CHARUCO_BOARD.getChessboardCorners(), np.float64)
    objp = obj_all[ids]
    K, dist = hc.CFG["K"], hc.DIST

    ok, rvec, tvec = cv2.solvePnP(objp, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None, {"reason": "solvePnP 失败", "n_corner": n_c, "n_marker": n_m}
    # 再上 LM 精化：ITERATIVE 只做闭式初解 + 少量迭代，LM 才能把重投影压到底
    rvec, tvec = cv2.solvePnPRefineLM(objp, img, K, dist, rvec, tvec)

    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2) - img.reshape(-1, 2), axis=1)
    R, _ = cv2.Rodrigues(rvec)

    cTt = np.eye(4)
    cTt[:3, :3] = R
    cTt[:3, 3] = np.asarray(tvec).reshape(3)
    diag = {
        "n_corner": int(n_c),
        "n_marker": int(n_m),
        "reproj_rms_px": float(np.sqrt((err ** 2).mean())),
        "reproj_max_px": float(err.max()),
        "dist_mm": float(np.linalg.norm(tvec) * 1000.0),
        "obliquity_deg": float(math.degrees(
            math.acos(min(1.0, abs(R[2, 2]))))),
        # 板心像素 = 全部内角点像素的均值。像素伺服要的就是这个量：
        # 同一个目标出现在同一像素 ⇒ 相机相对它的位姿相同（与 X、FK 无关）。
        "uv_center": [float(img.reshape(-1, 2)[:, 0].mean()),
                      float(img.reshape(-1, 2)[:, 1].mean())],
    }
    return cTt, diag


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=15)
    ap.add_argument("--out", default="/tmp/board_measure.json")
    ap.add_argument("--x", default=os.path.join(os.path.dirname(
        os.path.abspath(__file__)), "handeye_X.json"))
    args = ap.parse_args()

    # --- X ---
    with open(args.x, encoding="utf-8") as f:
        dx = json.load(f)
    if not dx.get("valid", False):
        print("🔴 X 文件 valid=false，先确认用的是哪一份：%s" % args.x)
    M = np.asarray(dx["X_matrix"], float)
    u, s, vt = np.linalg.svd(M[:3, :3])
    X = np.eye(4)
    X[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    X[:3, 3] = M[:3, 3]

    kin = hc.load_kin()
    center_b, geo = board_geometry()

    print("=== 板几何自检（防止口径搞错）===")
    print("  内角点三维点 %d 个，第一个 %s mm，范围 %s ~ %s mm"
          % (geo["n_corner_obj"], geo["obj_first_mm"],
             geo["obj_min_mm"], geo["obj_max_mm"]))
    print("  板框原点 -> 板心 = (%.2f, %.2f, %.2f) mm，模长 %.2f mm"
          % (geo["center_from_origin_mm"][0], geo["center_from_origin_mm"][1],
             geo["center_from_origin_mm"][2],
             float(np.linalg.norm(center_b)) * 1000))
    print("  X.t = (%.3f, %.3f, %.3f) cm, |t| = %.3f cm"
          % (X[0, 3] * 100, X[1, 3] * 100, X[2, 3] * 100,
             float(np.linalg.norm(X[:3, 3])) * 100))

    # --- 硬件 ---
    bus = hc.Bus()
    pos0 = hc.read_positions(bus)
    if pos0 is None:
        print("🔴 读不到关节位置（$ARM,READ）")
        return 2
    print("\n=== 起始位置 ===\n  %s" % (pos0,))

    det = make_detector()
    cam = hc.Cam()
    print("  相机 %dx%d %s" % (cam.w, cam.h, cam.fourcc))

    rows = []
    try:
        cam.flush(12)
        for k in range(args.frames):
            bgr, sharp = cam.grab_best(n=3, gap=0.05, flush=4)
            cTt, d = solve_one(det, bgr)
            if cTt is None:
                print("  帧%-2d ✗ %s" % (k + 1, d.get("reason")))
                continue
            bTg = np.asarray(kin.fk_positions(pos0), float).copy()
            bTg[:3, 3] /= 100.0                       # FK 给 cm，统一成 m
            bTt = bTg @ X @ cTt                       # 板框原点
            center_c = cTt[:3, :3] @ center_b + cTt[:3, 3]
            center_bT = bTg @ X @ np.append(center_c, 1.0)

            r_o = float(np.hypot(bTt[0, 3], bTt[1, 3]))
            r_c = float(np.hypot(center_bT[0], center_bT[1]))
            n = bTt[:3, :3][:, 2]
            rows.append({
                "k": k + 1, "sharp": float(sharp),
                "reproj": d["reproj_rms_px"], "dist_mm": d["dist_mm"],
                "origin_cm": (bTt[:3, 3] * 100).tolist(),
                "center_cm": (center_bT[:3] * 100).tolist(),
                "r_origin_mm": r_o * 1000, "r_center_mm": r_c * 1000,
                "az_origin_deg": float(math.degrees(math.atan2(bTt[1, 3], bTt[0, 3]))),
                "az_center_deg": float(math.degrees(math.atan2(center_bT[1], center_bT[0]))),
                "normal_deg": float(math.degrees(
                    math.acos(min(1.0, abs(n[2]))))),
                "yaw_deg": float(math.degrees(math.atan2(bTt[1, 0], bTt[0, 0]))),
            })
            print("  帧%-2d 重投影%.3fpx 距离%.1fmm  r_origin=%.2fcm  r_center=%.2fcm  z=%.2fcm 法线%.2f°"
                  % (k + 1, d["reproj_rms_px"], d["dist_mm"],
                     r_o * 100, r_c * 100, center_bT[2] * 100, rows[-1]["normal_deg"]))
            time.sleep(0.05)
    finally:
        cam.close()

    pos1 = hc.read_positions(bus)
    print("\n=== 结束位置 ===\n  %s（变化 %s）"
          % (pos1, "无" if pos1 == pos0 else "有 → 数据作废"))

    if not rows:
        print("🔴 一帧都没解出来")
        return 3

    def stat(key):
        v = np.asarray([r[key] for r in rows], float)
        return float(v.mean()), float(v.std()), float(v.max() - v.min())

    print("\n=== 统计（n=%d 帧）===" % len(rows))
    for key, name, unit in (("r_origin_mm", "板框原点 r", "mm"),
                            ("r_center_mm", "板  心   r", "mm"),
                            ("dist_mm", "相机->板框原点", "mm")):
        m, s, rg = stat(key)
        print("  %-16s 均值 %9.3f %s   σ %6.3f  极差 %6.3f"
              % (name, m, unit, s, rg))

    cx, cy, cz = np.mean([[r["center_cm"] for r in rows]], axis=1)[0]
    ox, oy, oz = np.mean([[r["origin_cm"] for r in rows]], axis=1)[0]
    print("\n  板框原点 (x,y,z) = (%.3f, %.3f, %.3f) cm" % (ox, oy, oz))
    print("  板  心   (x,y,z) = (%.3f, %.3f, %.3f) cm" % (cx, cy, cz))
    print("  板心 r = %.2f cm，方位角 %.2f°，法线偏离竖直 %.2f°"
          % (float(np.hypot(cx, cy)), float(math.degrees(math.atan2(cy, cx))),
             float(np.mean([r["normal_deg"] for r in rows]))))
    print("  板长边方位（x 轴）yaw = %.2f°" % float(np.mean([r["yaw_deg"] for r in rows])))

    print("\n=== 与卷尺 240mm 比 ===")
    for key, name in (("r_center_mm", "板心"), ("r_origin_mm", "板框原点")):
        m = float(np.mean([r[key] for r in rows]))
        print("  %-8s %.2f mm  → 与 240 差 %+.2f mm" % (name, m, m - 240.0))

    out = {"positions": pos0, "positions_end": pos1, "geometry": geo,
           "X_t_cm": (X[:3, 3] * 100).tolist(), "rows": rows,
           "summary": {k: stat(k) for k in ("r_origin_mm", "r_center_mm", "dist_mm")}}
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print("\n已写 %s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
