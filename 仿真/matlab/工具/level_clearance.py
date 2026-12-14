"""实车调平范围的极限构型检查。运行方式和依赖同 leg_clearance.py。"""
from math import acos, atan2, cos, hypot, pi, sin
from leg_clearance import read_meshes, leg, distances

def scan(parts, mm):
    limit = .11 + .13 * max(0, min(1, (mm-15)/15, (60-mm)/16))
    counts = []
    gaps = []
    for length in (61+mm-5.5, 61+mm+5.5):
        for swing in (-limit, limit):
            x, d = length*sin(swing), length*cos(swing)
            gaps.extend(distances(parts, x, d))
            # 前后髋轴对称，反向摆动覆盖另一轴。
            r = hypot(x-30, d)
            angle = atan2(d, x-30)-acos((r*r+50**2-105**2)/(100*r))
            counts.append(round((angle+.154685)*4096/(2*pi)))
    return min(counts), max(counts), min(gaps)

if __name__ == '__main__':
    meshes = read_meshes()
    print('side,mm,min_count,max_count,min_gap_mm')
    for side in range(2):
        parts = leg(meshes, side)
        for mm in range(15, 63):
            low, high, gap = scan(parts, mm)
            print(side, mm, low, high, round(gap, 3), sep=',')
            assert low >= -36 and high <= 870 and gap > 0
