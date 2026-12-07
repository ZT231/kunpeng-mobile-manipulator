# -*- coding: utf-8 -*-
"""带力矩可达性验证（工作空间实测边界的"能干活"复验）

前提：
  · 只走 J1~J4，J5/J6 锁定当前实测值（不参与）
  · 目标全在正前方（y 轴），z = -11.0cm（桌面 -11.95，留 0.95cm）
  · 每点记录：命令串返回码 / 实测位置 / FK 实到坐标 / 偏差 / 六轴温度
  · 温度 >66℃ 或连续 2 点堵转 ⇒ 中止并回散热位
"""
import sys, time, json, argparse
sys.path.insert(0, '/root/kunpeng_vision')
import numpy as np
import handeye_collect as hc

ap = argparse.ArgumentParser()
ap.add_argument('--points', default='16,18,20,22,25,28,30,32',
                help='要测的半径列表（cm，逗号分隔）')
ap.add_argument('--z', type=float, default=-11.0, help='目标高度 cm')
ap.add_argument('--ms', type=int, default=1600, help='每步运动时长 ms')
ap.add_argument('--temp-stop', type=float, default=66.0, help='温度中止阈值 ℃')
ap.add_argument('--r-comp', type=float, default=0.0,
                help='r 方向预补偿 cm（实测 |Δr|≈1.44 且稳定，命令 r = 目标 + 该值）')
ap.add_argument('--z-comp', type=float, default=0.0,
                help='z 方向预补偿 cm（实测偏低 0.5~1.0，命令 z = 目标 + 该值）')
A = ap.parse_args()

PARK = [461, 711, 879, 321, 450, 362]      # 散热位（当前姿态）
J5_LOCK, J6_LOCK = 450, 362
TEMP_ABORT = A.temp_stop
Z_GRAB = A.z
R_LIST = [float(v) for v in A.points.split(',') if v.strip()]

HW = {'J1': (199, 777), 'J2': (70, 909), 'J3': (272, 923), 'J4': (226, 643)}
MARGIN = {'J1': 25, 'J2': 30, 'J3': 30, 'J4': 30}
LIM = {j: (HW[j][0] + MARGIN[j], HW[j][1] - MARGIN[j]) for j in HW}
ORDER = ('J1', 'J2', 'J3', 'J4')
# 逐级放宽的余量档：先用最保守的，解不出再降一档（并打印实际用了哪档）
MARGIN_TIERS = (30, 20, 12)

ik = hc.load_ik()
kin = hc.load_kin()
bus = hc.Bus()


def temps():
    r = bus.ask('ARM,TEMP', timeout=4)
    if r.startswith('OK,TEMP,'):
        return [int(v) for v in r.split(',')[2:8]]
    return None


def tilt_seq():
    yield 0.0
    d = 2.0
    while d <= 90.0:
        yield -d
        yield d
        d += 2.0


def solve_point(x, y, z, margins=MARGIN_TIERS):
    """返回 (tilt, q, 实际用的余量)。先试最保守余量，解不出再逐级放宽。"""
    for mg in margins:
        lim = {j: (HW[j][0] + mg, HW[j][1] - mg) for j in HW}
        for t in tilt_seq():
            try:
                ang = ik.solve(x, y, z, wrist=-3.6, claw=-76.6, tilt=t)
            except Exception:
                continue
            q = [int(round(v)) for v in ik.to_positions(ang)]
            q[4], q[5] = J5_LOCK, J6_LOCK
            if not all(lim[j][0] <= q[i] <= lim[j][1] for i, j in enumerate(ORDER)):
                continue
            miss = float(np.linalg.norm(np.asarray(kin.fk_positions(q)[:3, 3]) - np.array([x, y, z])))
            if miss <= 0.3:
                return t, q, mg
    return None


def goto(q, ms=1600):
    """下发六轴同步移动，返回固件原始应答"""
    payload = 'ARM,POS,%d,%d,%d,%d,%d,%d,%d' % (q[0], q[1], q[2], q[3], q[4], q[5], ms)
    return bus.ask(payload, timeout=max(6.0, ms / 1000.0 + 6.0))


def measure():
    """读实测位置 + FK 实到坐标"""
    q = hc.read_positions(bus)
    if q is None:
        return None, None
    T = kin.fk_positions(q)
    p = np.asarray(T[:3, 3], dtype=float)
    return q, (float(np.hypot(p[0], p[1])), float(p[2]))


# ---------------- 主流程 ----------------
print('=' * 78)
print('带力矩可达性验证')
t0 = temps()
q0 = hc.read_positions(bus)
print('起始姿态 %s' % q0)
print('起始温度 %s' % t0)
print('安全边界 J1 %s J2 %s J3 %s J4 %s' % (LIM['J1'], LIM['J2'], LIM['J3'], LIM['J4']))
print('中止阈值 %.0f℃   目标高度 z=%.2fcm' % (TEMP_ABORT, Z_GRAB))
print('测点 %s cm' % R_LIST)
print('=' * 78)

results = []
abort = None
stall_run = 0

# --- 先回散热位（若不在），确保起点已知 ---
print('\n[准备] 回散热位 %s' % PARK)
print('  应答: %s' % goto(PARK, ms=1800))
hc.wait_stable(bus, timeout=15.0)
q, rc = measure()
print('  实到: %s  末端 r=%.1f z=%.2f' % (q, rc[0], rc[1]) if q else '  读不到')

try:
    for r in R_LIST:
        sol = solve_point(0.0, r + A.r_comp, Z_GRAB + A.z_comp)
        if not sol:
            print('\n[r=%2.0f] ⏭ 无可行解，跳过' % r)
            results.append({'r': r, 'status': 'no-solution'})
            continue
        tilt, qt, mg = sol
        print('\n[r=%2.0f] tilt=%+.0f° 余量%d  命令 [%d,%d,%d,%d]'
              % (r, tilt, mg, qt[0], qt[1], qt[2], qt[3]))

        resp = goto(qt, ms=1600)
        print('  应答: %s' % resp)
        qs = hc.wait_stable(bus, timeout=15.0)      # 连续 5 次一致才算到位
        err = None
        if resp.startswith('ERR'):
            parts = resp.split(',')
            if len(parts) > 1:
                try:
                    err = int(parts[1])
                except ValueError:
                    pass
        time.sleep(0.3)
        qa, ra = measure()
        if qa is None:
            print('  🔴 读不到实测位置')
            results.append({'r': r, 'status': 'no-read', 'resp': resp})
            abort = '读不到实测位置'
            break

        dr = ra[0] - r
        dz = ra[1] - Z_GRAB
        dist = float(np.hypot(dr, dz))
        ts = temps()
        tmax = max(ts) if ts else -1
        # 指令 vs 实测（重力沉降）
        dev = [qa[i] - qt[i] for i in range(4)]
        print('  实到: [%d,%d,%d,%d]  末端 r=%.2f z=%.2f  偏差 Δr=%+.2f Δz=%+.2f (%.1fmm)'
              % (qa[0], qa[1], qa[2], qa[3], ra[0], ra[1], dr, dz, dist * 10))
        print('  沉降 J1%+d J2%+d J3%+d J4%+d   温度 %s (max %.0f)' % (dev[0], dev[1], dev[2], dev[3], ts, tmax))

        results.append({'r': r, 'tilt': tilt, 'margin': mg, 'cmd': qt[:4], 'act': qa[:4], 'arrive_r': ra[0],
                        'arrive_z': ra[1], 'dr': dr, 'dz': dz, 'dist_mm': dist * 10,
                        'sink': dev, 'temp': ts, 'resp': resp, 'err': err})

        if err == 7:
            stall_run += 1
            print('  ⚠ 堵转/偏差过大 (ERR,7)  连续 %d 次' % stall_run)
            if stall_run >= 2:
                abort = '连续 2 点 ERR,7'
                break
        else:
            stall_run = 0

        if tmax >= TEMP_ABORT:
            abort = '温度 %.0f℃ ≥ 阈值' % tmax
            break

finally:
    print('\n' + '=' * 78)
    print('[收尾] 回散热位')
    resp = goto(PARK, ms=2000)
    print('  应答: %s' % resp)
    hc.wait_stable(bus, timeout=18.0)
    q, rc = measure()
    if q:
        print('  实到: %s  末端 r=%.1f z=%.2f' % (q, rc[0], rc[1]))
    print('  温度: %s' % temps())
    bus.close()

    tag = '_'.join('%g' % x for x in R_LIST)
    if A.r_comp or A.z_comp:
        tag += '_c%+.1f%+.1f' % (A.r_comp, A.z_comp)
    out_json = '/root/kunpeng_vision/reach_verify_%s.json' % tag
    with open(out_json, 'w', encoding='utf-8') as f:
        json.dump({'park': PARK, 'z_grab': Z_GRAB, 'limits': LIM, 'points': R_LIST,
                   'start_temp': t0, 'abort': abort, 'results': results}, f,
                  ensure_ascii=False, indent=1)
    print('\n→ %s' % out_json)

    print()
    print('=' * 78)
    print('汇总')
    print('%-5s %-6s %-24s %-9s %s' % ('r', 'tilt', '实到 (r, z)', '偏差', '温度max'))
    print('-' * 78)
    for x in results:
        if x.get('status'):
            print('%-5.0f %-6s %-24s %-9s %s' % (x['r'], '-', '-', '-', x['status']))
            continue
        print('%-5.0f %+-6.0f (%.2f, %.2f)%-9s %5.1fmm   %.0f°C%s'
              % (x['r'], x['tilt'], x['arrive_r'], x['arrive_z'], '',
                 x['dist_mm'], max(x['temp']) if x['temp'] else -1,
                 '  ⚠ERR' + str(x['err']) if x['err'] else ''))
    if abort:
        print('\n🔴 中止原因: %s' % abort)
    else:
        print('\n✅ 全部走完，无中止')
