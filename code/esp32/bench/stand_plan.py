"""为支架实验编码一条短时试锁指令，顺序 S1、S2、S4、S5。"""
import argparse
import struct
import sys
import zlib


def encode(phase, travel, voltage, target=None, move=1000, hold=500, speed_limit=None, pitch=0, lock=False, *, vmc_lqi=False):
    if not all(len(v) == 4 for v in (phase, travel, voltage)):
        raise ValueError("每组需提供四个关节的值")
    if not all(0 <= v <= (6.9 if vmc_lqi else 3.825) for v in voltage):
        raise ValueError("幅值超出 12 V 供电下的试验范围")
    if target is not None:
        if not lock and move <= 0:
            raise ValueError("位置控制需要正的单程拍数")
        if not all(0 <= v <= 4095 for v in target):
            raise ValueError("目标必须是 0–4095 的 AS5600 计数")
        values = target
    else:
        values = [round(x * 65536 / 360) for x in travel]
        move = hold = 0
    if speed_limit is None:
        speed_limit = 40 if lock else 0
    continuous = vmc_lqi or lock or not any(voltage)
    max_speed = 40 if continuous else 2
    if speed_limit and (target is None or not 0 < speed_limit <= max_speed or hold <= 150 or (any(voltage) and not all(voltage))):
        raise ValueError(f"需要四关节同时保持或全部禁驱动、超过 150 拍的记录空间及不超过 {max_speed} rad/s 的轮速指令")
    if lock:
        if target is None or round(speed_limit*100) == 0 or min(voltage) < .015:
            raise ValueError("锁腿平衡需要四路励磁、参考计数和非零轮速限幅")
        move = 0
    frame = struct.pack("<4H4h4B3Hh", *(round(x * 65536 / 360) % 65536 for x in phase),
                        *values,
                        *(round(v / (.030 if vmc_lqi else .015)) for v in voltage), move, hold,
                        round(speed_limit*100), round(pitch*100))
    return frame + struct.pack("<I", zlib.crc32(frame))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", type=float, nargs=4, required=True, help="起始磁场角，电角度")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--travel", type=float, nargs=4, default=[0]*4, help="磁场位移，电角度")
    mode.add_argument("--target", type=int, nargs=4, help="关节目标，AS5600 计数")
    parser.add_argument("--move", type=int, default=1000, help="收腿单程拍数")
    parser.add_argument("--hold", type=int, default=500, help="收腿保持拍数")
    parser.add_argument("--voltage", type=float, nargs=4, required=True, help="名义相电压幅值 V")
    parser.add_argument("--speed-limit", type=float, help="轮速指令范围 rad/s，--lock 默认 40，其他模式默认关轮")
    parser.add_argument("--pitch", type=float, default=0, help="平衡俯仰设定，度")
    parser.add_argument("--lock", action="store_true", help="锁住当前关节位置，按参考计数及对应相位换算励磁，持续双轮平衡")
    args = parser.parse_args()
    sys.stdout.buffer.write(encode(args.phase, args.travel, args.voltage, args.target, args.move, args.hold,
                                   args.speed_limit, args.pitch, args.lock))
