"""固定腿，后膝刚要离地时的平面轮矩估算。无滑移、静止起步。"""
import csv
from math import acos, atan2, cos, hypot, radians, sin
from pathlib import Path

with (Path(__file__).resolve().parents[1] / '输入/inertia.csv').open(encoding='utf-8-sig') as f:
    parts = {r[2]: (float(r[3])/1000, float(r[13])/1000, float(r[15])/1000, float(r[19]))
             for r in csv.reader(f) if r[0] == '2' or r[2] == 'Power'}

radius = .0325
wheel_j = parts['Wheel'][3]
wheel_gain = wheel_j * (3.323 + 2.777)
gravity = 9.80665


def inertial_terms(length, tilt, battery):
    # 将 CAD 中 33° 的各分体质心变换到收腿位，再绕轮轴转到实测俯仰。
    l0 = .1037209542
    def angles(l):
        d = hypot(.03, l)
        a = atan2(l, -.03) - acos((d*d + .05**2 - .105**2)/(.1*d))
        return a, atan2(l-.05*sin(a), -.03-.05*cos(a))

    a, b = angles(length)
    a0, b0 = angles(l0)
    mass = mx = mz = inertia = 0.
    for name, (m, x, z, j) in parts.items():
        if name == 'Power':
            if battery:
                continue
            m, j = -m, -j
        sign = 1 if x > 0 else -1
        if name.startswith('Upper'):
            angle, origin, height = sign*(a-a0), sign*.03, length
        elif name.startswith('Lower'):
            angle, origin, height = sign*(b-b0), 0, 0
        else:
            angle, origin, height = 0, 0, 0 if name.startswith('Wheel') else length
        x -= origin
        z -= radius + (l0 if height else 0)
        x, z = origin+x*cos(angle)+z*sin(angle), height-x*sin(angle)+z*cos(angle)
        mass += m
        if not name.startswith('Wheel'):
            inertia += j + m*(x*x + z*z)
        mx += m*(x*cos(tilt)+z*sin(tilt))
        mz += m*(z*cos(tilt)-x*sin(tilt))
    return mass, mx, mz, inertia


def onset(length, tilt, battery):
    mass, mx, mz, _ = inertial_terms(length, tilt, battery)
    # 俯仰加速度为零时，轮对合力矩 tau 同时产生平动加速度及反力矩。
    effective = mass + 2*wheel_j/radius**2
    torque = abs(gravity*mx)/(1 + mz/(radius*effective))
    return mass, mx/mass, mz/mass, torque, torque/wheel_gain


if __name__ == '__main__':
    print('height_mm battery mass_kg x_mm z_mm min_pair_Nm min_pwm')
    for mm in (65, 68, 75, 84):
        for battery in (False, True):
            m, x, z, torque, pwm = onset(mm/1000, radians(-54.0), battery)
            print(mm, battery, round(m, 4), round(1000*x, 2), round(1000*z, 2),
                  round(torque, 4), round(pwm))
    print('pair_Nm_at_923', round(wheel_gain*923, 4))
