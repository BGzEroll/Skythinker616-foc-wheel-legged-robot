"""后膝刚离地、静止起步、轮轴居中、锁腿纯滚动。计算到达直立窗口的乐观下界。
假设旋转编码器实际速度绝对值不超过 V。不能将命令幅度当作实际速度保证。
"""
from math import cos, sin, radians, pi, sqrt
from locked_lift import gravity, inertial_terms, radius, wheel_j


def lower_bound(length, battery, speed=40., steps=4096):
    m, x0, z0, inertia = inertial_terms(length, 0, battery)
    r = radius
    effective = m + 2*wheel_j/r**2
    start, end = radians(-53.80), radians(2.25-4)
    da = (end-start)/steps
    w = duration = 0.
    for k in range(steps):
        a = start + (k+.5)*da
        x = x0*cos(a) + z0*sin(a)  # 质量一阶矩，kg m
        z = z0*cos(a) - x0*sin(a)
        d = r*effective + z
        h = (inertia + r*z)/d
        # X 为轮轴向前位移。消去轮矩，w = -X' - h a'。
        # w' = -x/d (g + h a'²) >= -2x/d sqrt(gh) a'，此段 x<0。
        dw = -2*x/d*sqrt(gravity*h)*da
        # 编码器反向角速度 u = a' - X'/r = ((r+h)a'+w)/r <= speed。
        # 时间和反向轮角的下界均在每一微段取 u=speed 时取得。
        assert x<0 and r*speed>w+dw
        duration += (r+h)*da/(r*speed-w-dw/2)
        w += dw
    return duration, speed*duration/(2*pi)


if __name__ == '__main__':
    print('leg_mm,battery,speed_rad_s,min_ms,min_turns')
    for mm in (68, 75, 84):
        for battery in (False, True):
            for speed in (40, 50):
                t, turns = lower_bound(mm/1000,battery,speed)
                print(f'{mm},{int(battery)},{speed},{t*1000:.3f},{turns:.5f}')
