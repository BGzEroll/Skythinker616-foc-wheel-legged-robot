"""为支架实验编码一条短时试锁指令，顺序 S1、S2、S4、S5。"""
import argparse
import struct
import sys
import zlib


def encode(phase, travel, voltage):
    if not all(len(v) == 4 for v in (phase, travel, voltage)):
        raise ValueError("每组需提供四个关节的值")
    if not all(0 <= v <= 3.825 for v in voltage):
        raise ValueError("幅值超出 12 V 供电下的试验范围")
    frame = struct.pack("<4H4h4B", *(round(x * 65536 / 360) % 65536 for x in phase),
                        *(round(x * 65536 / 360) for x in travel),
                        *(round(v / .015) for v in voltage))
    return frame + struct.pack("<I", zlib.crc32(frame))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", type=float, nargs=4, required=True, help="起始磁场角，电角度")
    parser.add_argument("--travel", type=float, nargs=4, default=[0]*4, help="磁场位移，电角度")
    parser.add_argument("--voltage", type=float, nargs=4, required=True, help="名义相电压幅值 V")
    args = parser.parse_args()
    sys.stdout.buffer.write(encode(args.phase, args.travel, args.voltage))
