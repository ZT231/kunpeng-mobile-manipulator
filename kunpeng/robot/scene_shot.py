#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""看一眼现场：走到观察姿态，拍一张，顺带报颜色目标。

只做三件事：降温 → 走位 → 拍图 + 检测。不改任何状态文件。
"""

import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import cv2

import handeye_collect as hc
import eye_servo as es
from color_shape_detector import ColorShapeDetector

OBSERVE = [575, 309, 527, 312, 469, 362]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", default=None, help="关节目标，逗号分隔；默认右上观察位")
    ap.add_argument("--cool-to", type=float, default=58.0)
    ap.add_argument("--out", default="/tmp/scene.jpg")
    args = ap.parse_args()

    pose = [int(v) for v in args.pose.split(",")] if args.pose else OBSERVE

    s = es.PixelServo(frames=3, verbose=False)     # 只用它的 bus/cam/move
    try:
        print("起始 %s 温度 %s" % (s.joints(), s.temp()))
        s.cool_down(args.cool_to)
        print("→ %s" % (pose,))
        s.move(pose, label="观察位")
        print("落位 %s 温度 %s" % (s.joints(), s.temp()))

        s.cam.flush(12)
        bgr, _ = s.cam.grab_best(n=4, gap=0.05, flush=4)
        if bgr is None:
            print("🔴 没抓到帧")
            return 2
        cv2.imwrite(args.out, bgr)

        det = ColorShapeDetector()
        ts = det.detect(bgr)
        h, w = bgr.shape[:2]
        print("画面 %dx%d，检出 %d 个彩色目标" % (w, h, len(ts)))
        for t in sorted(ts, key=lambda x: -x.area)[:8]:
            print("  %-6s %-6s 中心(%7.1f,%7.1f) 面积%7.0f 外接%5.1fx%5.1f 填充%.2f"
                  % (t.color, t.shape, t.cx, t.cy, t.area, t.w, t.h, t.confidence))
        print("已存 %s" % args.out)
        return 0
    finally:
        s.close()


if __name__ == "__main__":
    sys.exit(main())
