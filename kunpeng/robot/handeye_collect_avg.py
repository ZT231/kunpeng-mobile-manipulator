# -*- coding: utf-8 -*-
"""手眼采集（多次平均版）：每站重复 REP 次 → 位置取整均值、旋转弦距均值、平移均值，逐站落盘。

与 handeye_collect.py 的差别只有两点：
  1) 每站访问 REP 次（默认 5），用多次落点的均值当该站位姿，压掉机械臂落点随机性
     （实测同站重复落点位置差异 1~1.2mm、J3 指令差可达 5~12 单位）；
  2) 每采完一站就写一次 OUT（先写 .part 再原子替换），中途打断不丢已采数据。

用法（板上，必须以 /root/kunpeng_vision 为工作目录，模块路径写死在里面）：
    cd /root/kunpeng_vision
    export PYTHONPATH=/opt/pyorbbecsdk/install/lib:$PYTHONPATH
    python3 -u handeye_collect_avg.py                        # 20 站 × 5 次，约 30 分钟
    REP=2 LIMIT=2 SETTLE=0.3 python3 -u handeye_collect_avg.py   # 冒烟

环境变量：
    REP      每站访问次数（默认 5）
    LIMIT    只跑站表前 N 站（默认 0 = 全部）
    SETTLE   到位后静置秒数（默认 1.2；原采集用 0.9）
    MIN_OK   一站至少要有几次过门才收（默认 3）
    STATIONS 站表路径
    OUT      输出样本 JSON 路径

输出字段与 handeye_collect.py --from-json 兼容，另加：
    n_ok / rot_spread_deg / t_spread_mm / pos_spread_units / station
"""
import os
import sys
import time
import math
import json
import numpy as np

sys.path.insert(0, '/root/kunpeng_vision')
sys.path.insert(0, '/opt/pyorbbecsdk/install/lib')
import handeye_collect as hc

REP = int(os.environ.get('REP', '5'))
LIMIT = int(os.environ.get('LIMIT', '0'))
SETTLE = float(os.environ.get('SETTLE', '1.2'))
MIN_OK = int(os.environ.get('MIN_OK', '3'))
STOP_MM = float(os.environ.get('STOP_MM', '10'))    # 单站落点散差 ≥ 1cm 视为异常，立即停
STOP_DEG = float(os.environ.get('STOP_DEG', '2'))   # 单站转角散差 ≥ 2° 同上
STOP_REJ = int(os.environ.get('STOP_REJ', '2'))     # 连续两站整站被拒（板不在框内等）立即停
ST_PATH = os.environ.get('STATIONS',
                         '/root/kunpeng_vision/stations_前伸族20站-定稿-20261204.json')
OUT = os.environ.get('OUT',
                     '/root/kunpeng_vision/handeye_samples.前伸族20站-5次平均-20261204.json')

stations = json.load(open(ST_PATH))
if LIMIT:
    stations = stations[:LIMIT]
ik = hc.load_ik()
kin = hc.load_kin()


def pre_of(st):
    p = list(st)
    p[0] -= hc.PRE_J1
    p[1] += hc.PRE_J2
    p[2] -= hc.PRE_J3
    p[3] += hc.PRE_J4
    p[4] += hc.PRE_J5
    return p


def ang(R):
    c = (np.trace(R) - 1) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def mean_rot(Rs):
    M = np.zeros((3, 3))
    for R in Rs:
        M += R
    U, S, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


bus = hc.Bus()
cam = hc.Cam()
# 关键：CFG["scale"] 只在 handeye_collect.main() 里按 cam.w/960 设置。
# 自己起循环就必须手动补上，否则质量门按半个尺度比较（板底离夹爪恒为负、四边余量翻倍）。
hc.CFG.update({'scale': cam.w / 960.0, 'K': hc.K1920})
print('[相机] %dx%d scale=%.2f' % (cam.w, cam.h, hc.CFG['scale']), flush=True)

samples, briefs, rejected = [], [], []
consec_rej = 0
t_start = time.time()


def save():
    meta = {'rep': REP, 'settle': SETTLE,
            'stations_file': os.path.basename(ST_PATH),
            'elapsed_s': round(time.time() - t_start, 1),
            'done': len(samples), 'rejected': len(rejected)}
    tmp = OUT + '.part'
    with open(tmp, 'w') as f:
        json.dump({'samples': samples, 'rejected': rejected, 'meta': meta},
                  f, indent=2, ensure_ascii=False)
    os.replace(tmp, OUT)


try:
    for idx, st in enumerate(stations):
        st = [int(v) for v in st]
        vis = []
        for rep in range(REP):
            bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in pre_of(st)), timeout=4.0)
            hc.wait_stable(bus, timeout=40.0)
            bus.ask("ARM,POS,%s,2000" % ",".join(str(v) for v in st), timeout=4.0)
            time.sleep(0.3)
            p1, waited = hc.wait_stable(bus, timeout=30.0)
            if p1 is None:
                continue
            time.sleep(SETTLE)
            p1 = hc.read_positions(bus) or p1
            frame, sharp = cam.grab_best(n=3)
            res, info = hc.detect_board(frame)
            okq, bad = hc.gate(info)
            if not okq:
                print('    第%d次 不过门：%s | 位置%s bbox=%s 余量%.0f/%.0f/%.0f/%.0f 距%.0fmm' % (
                    rep + 1, '；'.join(bad), p1,
                    [round(v) for v in info.get('bbox', [])],
                    info.get('margin_l', -1), info.get('margin_r', -1),
                    info.get('margin_t', -1), info.get('margin_b', -1),
                    info.get('dist_mm', -1)), flush=True)
                continue
            corners, ids, rvec, tvec, R_t2c = res
            vis.append((np.array(p1, float), R_t2c, np.asarray(tvec).reshape(3),
                        info['reproj_rms'], info['dist_mm'], sharp))
        if len(vis) < min(MIN_OK, REP):
            rejected.append({'idx': idx, 'station': st, 'why': '有效次数 %d' % len(vis)})
            print('[%2d/%d] ❌ 有效次数不足 %d' % (idx + 1, len(stations), len(vis)), flush=True)
            save()
            consec_rej += 1
            if consec_rej >= STOP_REJ:
                print('🛑 连续 %d 站整站被拒（多半是靶标板或相机位置变了），立即停下' % consec_rej,
                      flush=True)
                break
            continue
        consec_rej = 0
        P = np.array([v[0] for v in vis])
        Rm = mean_rot([v[1] for v in vis])
        Tm = np.mean(np.array([v[2] for v in vis]), axis=0)
        rspread = max(ang(v[1].T @ Rm) for v in vis)
        tspread = max(np.linalg.norm(v[2] - Tm) for v in vis) * 1000
        if tspread >= STOP_MM or rspread >= STOP_DEG:
            print('[%2d/%d] 🛑 落点散差 %.2fmm / %.2f° 超过警戒(%.0fmm/%.1f°)，立即停下'
                  % (idx + 1, len(stations), tspread, rspread, STOP_MM, STOP_DEG), flush=True)
            save()
            break
        pmean = [int(round(v)) for v in P.mean(axis=0)]
        R_bg, t_bg = hc.pose_from_positions(kin, pmean)
        samples.append({
            'idx': idx, 'station': st, 'positions': pmean,
            'R_bg': np.asarray(R_bg, float).tolist(), 't_bg': np.asarray(t_bg, float).tolist(),
            'R_t2c': Rm.tolist(), 't_t2c': Tm.tolist(),
            'reproj_rms': max(v[3] for v in vis), 'dist_mm': float(np.mean([v[4] for v in vis])),
            'tilt': float(ik.tilt_from_positions(pmean)),
            'n_ok': len(vis),
            'rot_spread_deg': round(rspread, 3), 't_spread_mm': round(tspread, 3),
            'pos_spread_units': np.ptp(P, axis=0).astype(int).tolist(),
        })
        briefs.append(samples[-1])
        print('[%2d/%d] ✅ %d/%d 次  位置%s  落点散差 %.2fmm / %.2f°  指令散 %s' % (
            idx + 1, len(stations), len(vis), REP, pmean, tspread, rspread,
            np.ptp(P, axis=0).astype(int).tolist()), flush=True)
        save()
        if (idx + 1) % 3 == 0:
            t = bus.ask("ARM,TEMP", timeout=1.5)
            if t.startswith('OK,TEMP,'):
                vals = [int(v) for v in t.split(',')[2:8]]
                print('      [温度] %s 峰值 %d℃' % (','.join(str(v) for v in vals), max(vals)),
                      flush=True)
                if max(vals) >= 72:
                    print('      [温度] 偏高，停 120s 降温', flush=True)
                    time.sleep(120)
finally:
    print('温度:', bus.ask('ARM,TEMP', timeout=1.5), flush=True)
    cam.close()
    bus.close()
    save()

print('\n已写 %s  站数 %d  拒收 %d' % (OUT, len(samples), len(rejected)))
if samples:
    rs = [s['rot_spread_deg'] for s in samples]
    ts = [s['t_spread_mm'] for s in samples]
    print('落点重复性汇总：转角散差 中位 %.3f° 最大 %.3f° | 位置散差 中位 %.2fmm 最大 %.2fmm'
          % (float(np.median(rs)), max(rs), float(np.median(ts)), max(ts)))
