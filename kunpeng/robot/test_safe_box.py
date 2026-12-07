# -*- coding: utf-8 -*-
"""改完 SAFE_BOX 后的自检：关键姿态是否都在盒内（本机纯算，不连板）。"""
import sys, os
sys.path.insert(0, 'kunpeng/robot')
import importlib
import eye_servo as es

print('SAFE_BOX =')
for i, j in enumerate(('J1', 'J2', 'J3', 'J4', 'J5', 'J6')):
    print('  %s  %4d ~ %4d' % (j, es.SAFE_BOX[i][0], es.SAFE_BOX[i][1]))
print('TIP_Z_MIN_CM =', es.TIP_Z_MIN_CM)
print()

CASES = {
    '零位 HOME': [475, 514, 289, 677, 465, 681],
    'PARK_POSE（代码散热位）': [499, 653, 857, 331, 469, 359],
    '实测散热位': [461, 711, 879, 321, 450, 362],
    '12-05 抓取参考位': [575, 309, 527, 312, 469, 362],
    '验证 r=16': [461, 295, 669, 526, 450, 362],
    '验证 r=22': [465, 178, 438, 412, 450, 362],
    '验证 r=25': [467, 146, 369, 425, 450, 362],
    '验证 r=28': [468, 109, 318, 452, 450, 362],
    '验证 r=30': [469, 127, 377, 536, 450, 362],
    '验证 r=32': [470, 97, 358, 588, 450, 362],
}

print('%-24s %-30s %s' % ('姿态', '值', '检查'))
print('-' * 92)
allok = True
for name, q in CASES.items():
    bad = []
    for i, j in enumerate(('J1', 'J2', 'J3', 'J4', 'J5', 'J6')):
        lo, hi = es.SAFE_BOX[i]
        if q[i] < lo:
            bad.append('%s=%d<%d' % (j, q[i], lo))
        elif q[i] > hi:
            bad.append('%s=%d>%d' % (j, q[i], hi))
    st = 'OK' if not bad else '🔴 ' + ' '.join(bad)
    if bad:
        allok = False
    print('%-24s %-30s %s' % (name, q, st))

print()
print('✅ 全部在盒内' if allok else '🔴 有关键姿态被拒，不能这样收')
