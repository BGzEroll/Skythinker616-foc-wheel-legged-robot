"""左右腿的局部干涉扫描，单位 mm。依赖 numpy、python-fcl。"""
from math import acos, atan2, cos, hypot, radians, sin
from pathlib import Path
from struct import unpack

import fcl
import numpy as np

L0 = 103.7209542


def read_meshes():
    parts = []
    with (Path(__file__).resolve().parents[1] / "输入/spatial_mesh.bin").open("rb") as f:
        for _ in range(11):
            n, m = unpack("<II", f.read(8))
            vertices = np.fromfile(f, "<f4", n*3).reshape(-1, 3).astype(float)*1000
            faces = np.fromfile(f, "<u4", m*3).reshape(-1, 3)-1
            f.seek(m*3, 1)
            parts.append((vertices, faces))
    return parts


def body(vertices, faces):
    mesh = fcl.BVHModel()
    mesh.beginModel(len(faces), len(vertices))
    mesh.addSubModel(vertices, faces)
    mesh.endModel()
    return fcl.CollisionObject(mesh)


def rot(t):
    c, s = cos(t), sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def move(part, angle, origin, shift):
    R = rot(angle)
    part.setTransform(fcl.Transform(R, origin+shift-R@origin))


def distances(parts, x, length):
    # 车身和髋轴固定，轮轴在车体坐标中前移 x、下伸 length。
    shift = np.array([x, 0., L0-length])
    hub = np.array([0., 0., 32.5])
    for i, sign in enumerate((1, -1)):
        dx = x-sign*30
        d = hypot(dx, length)
        a = atan2(length, dx)-sign*acos((d*d+50**2-105**2)/(100*d))
        b = atan2(length-50*sin(a), dx-50*cos(a))
        a0 = radians(33 if sign == 1 else 147)
        b0 = atan2(L0-50*sin(a0), -sign*30-50*cos(a0))
        move(parts[1+i], a-a0, np.array([sign*30, 0., L0+32.5]), 0)
        move(parts[3+i], b-b0, hub, shift)
        move(parts[6+i], b-b0, hub, shift)
    move(parts[5], 0, hub, shift)
    pairs = [(1, 6), (2, 7), (0, 3), (0, 4), (0, 5), (1, 5), (2, 5)]
    return [fcl.distance(parts[i], parts[j], fcl.DistanceRequest(), fcl.DistanceResult())
            for i, j in pairs]


def leg(meshes, side):
    data = [meshes[0]]+meshes[1+5*side:6+5*side]
    parts = [body(*m) for m in data]
    # 只在同膝大腿对小腿检查时排除共用轴承区域，另保留完整小腿检查车身。
    for (v, faces), sign in zip(data[3:5], (1, -1)):
        knee = [sign*(30+50*cos(radians(33))), L0+32.5-50*sin(radians(33))]
        r = np.linalg.norm(v[:, [0, 2]]-knee, axis=1)
        parts.append(body(v, faces[np.min(r[faces], axis=1)>13]))
    return parts


if __name__ == "__main__":
    meshes = read_meshes()
    print("side,x,length,front_knee,rear_knee,front_body,rear_body,tire_body,front_tire,rear_tire")
    for side in range(2):
        parts = leg(meshes, side)
        for x in (-6, -4, 0, 4, 6):
            for length in range(84, 59, -1):
                gaps = distances(parts, x, length)
                print(side, x, length, *(round(d, 3) for d in gaps), sep=",")
                if min(gaps) <= 0:
                    break
