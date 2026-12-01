# -*- coding: utf-8 -*-
"""生成 ChArUco 标定板 PDF（A4 横向，1:1 物理尺寸）。

设计尺寸
--------
    9 x 6 格，格长 20.000 mm，marker 15.000 mm，白边 10.000 mm
    总体 200.000 x 140.000 mm
    工作面积与原棋盘相当（约 200 x 140 mm），
    相机 FOV 与标定站姿可以沿用，不需要重设计采集流程。

打印后必须校准
--------------
    2026-12-01 实测：100 mm 校尺量得 99.5 mm，缩放 0.995。
    真实格长 = 19.900 mm、marker = 14.925 mm，这两个数要填进 handeye_collect.py。
    换一张纸重打就重新量一次，不要沿用这次的 0.995。

关于图案来源
------------
直接使用 OpenCV CharucoBoard.generateImage 的输出，不做任何反色或重绘。

这里记录一个踩过的坑，避免以后重复走弯路：
ArUco marker 的外观本来就是“黑色边框 + 黑多白少的数据 bit”，
看起来像“黑方块里嵌着几个白色小格”，而不是“白方块里有黑点”。
第一次看到这张图时误判成“白格被画成黑、整张图反色了”，
于是尝试刷白、重绘、反色，结果全都把图改坏了
（实测：marker 贴到黑格上会失去白静区，CharucoDetector 一个都检不出）。
正确判据是数据而不是观感：无 marker 格 100% 黑、有 marker 格约 41% 黑，
两者相加得到标准 ChArUco 的密度，且回读 40 个内角点、27 个 marker、
格长像素偏差为 0。

三道校验，缺一不输出
--------------------
    1. 图案校验：无 marker 格 27 个、有 marker 格 27 个。
    2. 回读校验：内角点 40、marker 27、格长像素偏差 < 0.5 px、角点外包正确。
    3. 打印后：PDF 上有 100.000 mm 校验尺，用卡尺量它，
       真实格长 = 20.000 * 实测 / 100.000。用实测值，不要用名义 20。
"""

import os
import sys
import zlib

import cv2
import numpy as np

# ----------------------------------------------------------------------------
# 配置
# ----------------------------------------------------------------------------
SX, SY = 9, 6
SQ_MM = 20.0
MK_MM = 15.0
MG_MM = 10.0
DICT_ID = cv2.aruco.DICT_5X5_100
PX_MM = 24.0                              # 24 px/mm = 609.6 DPI

SQ_PX = int(round(SQ_MM * PX_MM))
MK_PX = int(round(MK_MM * PX_MM))
MG_PX = int(round(MG_MM * PX_MM))
W_PX = SX * SQ_PX + 2 * MG_PX
H_PX = SY * SQ_PX + 2 * MG_PX
W_MM = W_PX / PX_MM
H_MM = H_PX / PX_MM

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_PDF = os.path.join(HERE, "charuco_9x6_20mm.pdf")
OUT_PNG = os.path.join(HERE, "charuco_9x6_20mm_preview.png")


def log(m=""):
    print(m, flush=True)


# ----------------------------------------------------------------------------
# 1. 生成
# ----------------------------------------------------------------------------
log("=" * 68)
log("1. 生成 ChArUco 图案")
log("=" * 68)

dictionary = cv2.aruco.getPredefinedDictionary(DICT_ID)
board = cv2.aruco.CharucoBoard((SX, SY), SQ_MM, MK_MM, dictionary)

img = board.generateImage((W_PX, H_PX), marginSize=MG_PX, borderBits=1)
if img is None:
    log("    !! generateImage 返回 None")
    sys.exit(1)
if img.ndim == 3:
    img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

log("    格数 %d x %d，格长 %.3f mm（%d px）" % (SX, SY, SQ_MM, SQ_PX))
log("    marker %.3f mm（%d px），白边 %.3f mm（%d px）" % (MK_MM, MK_PX, MG_MM, MG_PX))
log("    总体 %.3f x %.3f mm（%d x %d px @ %.1f DPI）"
    % (W_MM, H_MM, W_PX, H_PX, PX_MM * 25.4))
log("    灰度值域 [%d, %d]，唯一值 %d 个" % (int(img.min()), int(img.max()), len(np.unique(img))))

# ----------------------------------------------------------------------------
# 2. 图案结构核对
# ----------------------------------------------------------------------------
log("")
log("=" * 68)
log("2. 图案结构核对")
log("=" * 68)

n_occupied = 0
n_empty = 0
for r in range(SY):
    line = "    r%d " % r
    for c in range(SX):
        y0, x0 = MG_PX + r * SQ_PX, MG_PX + c * SQ_PX
        pct = float((img[y0:y0 + SQ_PX, x0:x0 + SQ_PX] < 128).mean())
        if pct > 0.9:
            n_empty += 1
            line += "  ##  "
        else:
            n_occupied += 1
            line += " %4.0f " % (pct * 100)
    log(line)
log("    无 marker 格 %d 个，有 marker 格 %d 个（各应 27）" % (n_empty, n_occupied))

# ----------------------------------------------------------------------------
# 3. 回读校验
# ----------------------------------------------------------------------------
log("")
log("=" * 68)
log("3. 回读校验")
log("=" * 68)

board_ids = set(int(v) for v in np.asarray(board.getIds()).ravel())
detector = cv2.aruco.CharucoDetector(board)
cc, ci, mc, mi = detector.detectBoard(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
n_c = 0 if cc is None else len(cc)
n_m = 0 if mi is None else len(mi)
expect_c = (SX - 1) * (SY - 1)
got_ids = set() if mi is None else set(int(v) for v in np.asarray(mi).ravel())

log("    内角点 %d / %d" % (n_c, expect_c))
log("    标记   %d / %d，id 集合一致 %s" % (n_m, len(board_ids), got_ids == board_ids))

ok = (n_c == expect_c and n_m == len(board_ids) and got_ids == board_ids
      and n_empty == 27 and n_occupied == 27)

if n_c == expect_c:
    cmap = {int(i): c.reshape(2) for i, c in zip(np.asarray(ci).ravel(), cc)}
    diffs = []
    for pid, pc in cmap.items():
        row, col = divmod(pid, SX - 1)
        if col + 1 < SX - 1 and pid + 1 in cmap:
            diffs.append(np.linalg.norm(cmap[pid + 1] - pc))
        if row + 1 < SY - 1 and pid + (SX - 1) in cmap:
            diffs.append(np.linalg.norm(cmap[pid + (SX - 1)] - pc))
    dev = np.abs(np.array(diffs) - SQ_PX)
    log("    格长 %.4f px（理论 %d），最大偏差 %.4f px = %.5f mm"
        % (float(np.mean(diffs)), SQ_PX, float(dev.max()), float(dev.max()) / PX_MM))
    pts = np.array([c.reshape(2) for c in cc])
    span = pts.max(axis=0) - pts.min(axis=0)
    want = np.array([(SX - 2) * SQ_PX, (SY - 2) * SQ_PX], dtype=float)
    log("    角点外包 %.1f x %.1f px（理论 %.0f x %.0f）" % (span[0], span[1], want[0], want[1]))
    if dev.max() > 0.5 or np.abs(span - want).max() > 1.0:
        log("    !! 几何偏差超限")
        ok = False

log("")
if not ok:
    log("校验未通过，不输出 PDF。")
    sys.exit(2)
log("    校验通过")

# ----------------------------------------------------------------------------
# 4. 输出 PDF
# ----------------------------------------------------------------------------
log("")
log("=" * 68)
log("4. 输出 PDF")
log("=" * 68)

PT_PER_MM = 72.0 / 25.4
PAGE_W, PAGE_H = 841.89, 595.28
IMG_W = W_MM * PT_PER_MM
IMG_H = H_MM * PT_PER_MM
IMG_X = (PAGE_W - IMG_W) / 2.0
IMG_Y = (PAGE_H - IMG_H) / 2.0 + 14.0


def esc(s):
    return s.replace("\\", r"\\").replace("(", r"\(").replace(")", r"\)")


ops = ["q", "%.4f 0 0 %.4f %.4f %.4f cm" % (IMG_W, IMG_H, IMG_X, IMG_Y), "/Im0 Do", "Q"]

ty = PAGE_H - 24
ops.append("BT /F1 9 Tf 1 0 0 1 40 %.3f Tm (%s) Tj ET" % (
    ty, esc("ChArUco 9x6   square 20.000 mm   marker 15.000 mm   DICT_5X5_100   total 200.000 x 140.000 mm")))
ops.append("BT /F1 8 Tf 1 0 0 1 40 %.3f Tm (%s) Tj ET" % (
    ty - 13, esc("PRINT AT 100% / ACTUAL SIZE. Do NOT use Fit-to-page or Shrink-oversized-pages.")))

bar_y = IMG_Y - 28
bar_len = 100.0 * PT_PER_MM
ops.append("0.7 w 0 0 0 RG")
ops.append("%.4f %.4f m %.4f %.4f l S" % (IMG_X, bar_y, IMG_X + bar_len, bar_y))
for xx in (IMG_X, IMG_X + bar_len):
    ops.append("%.4f %.4f m %.4f %.4f l S" % (xx, bar_y - 4, xx, bar_y + 4))
ops.append("BT /F1 7 Tf 1 0 0 1 %.4f %.4f Tm (%s) Tj ET" % (
    IMG_X, bar_y + 7, esc("100.000 mm calibration bar - measure with a caliper after printing")))

vx = IMG_X + IMG_W + 14
vbar_len = 50.0 * PT_PER_MM
ops.append("%.4f %.4f m %.4f %.4f l S" % (vx, IMG_Y, vx, IMG_Y + vbar_len))
for yy in (IMG_Y, IMG_Y + vbar_len):
    ops.append("%.4f %.4f m %.4f %.4f l S" % (vx - 4, yy, vx + 4, yy))
ops.append("BT /F1 7 Tf 0 1 -1 0 %.4f %.4f Tm (%s) Tj ET" % (vx + 12, IMG_Y + 6, esc("50.000 mm")))

ops.append("BT /F1 7 Tf 1 0 0 1 %.4f %.4f Tm (%s) Tj ET" % (
    IMG_X, bar_y - 22,
    esc("If the bar measures M mm, true square length = 20.000 * M / 100.000 mm. Use that value, not the nominal 20.")))

content = "\n".join(ops).encode("latin-1")
img_data = zlib.compress(img.tobytes(), 9)

objs = [
    b"<< /Type /Catalog /Pages 2 0 R >>",
    b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
    ("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.2f %.2f] "
     "/Resources << /XObject << /Im0 5 0 R >> /Font << /F1 6 0 R >> >> "
     "/Contents 4 0 R >>" % (PAGE_W, PAGE_H)).encode("latin-1"),
    b"<< /Length %d >>\nstream\n" % len(content) + content + b"\nendstream",
    ("<< /Type /XObject /Subtype /Image /Width %d /Height %d "
     "/ColorSpace /DeviceGray /BitsPerComponent 8 /Filter /FlateDecode /Length %d >>\nstream\n"
     % (W_PX, H_PX, len(img_data))).encode("latin-1") + img_data + b"\nendstream",
    b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>",
]

buf = bytearray()
buf += b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n"
offsets = [0]
for i, body in enumerate(objs, start=1):
    offsets.append(len(buf))
    buf += b"%d 0 obj\n" % i + body + b"\nendobj\n"

xref_at = len(buf)
buf += b"xref\n0 %d\n" % (len(objs) + 1)
buf += b"0000000000 65535 f \n"
for off in offsets[1:]:
    buf += b"%010d 00000 n \n" % off
buf += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref_at)

with open(OUT_PDF, "wb") as f:
    f.write(buf)
log("    %s（%.1f KB）" % (OUT_PDF, os.path.getsize(OUT_PDF) / 1024.0))

# 预览图：cv2.imwrite 在中文路径下会静默失败，必须走 imencode
scale = 1200.0 / W_PX
small = cv2.resize(img, (1200, int(round(H_PX * scale))), interpolation=cv2.INTER_AREA)
okp, pbuf = cv2.imencode(".png", small)
if okp:
    with open(OUT_PNG, "wb") as f:
        f.write(pbuf.tobytes())
    log("    %s（%d x %d）" % (OUT_PNG, small.shape[1], small.shape[0]))

log("")
log("=" * 68)
log("完成。打印必须 100%%/实际大小；打完先量那条 100 mm 尺。")
log("=" * 68)
