#!/usr/bin/env python3
"""接收 DEC-H 开源专业版固件的 32x32 温度帧（标准库即可，无需安装依赖）。

用法：
    python htpa_receiver.py COM3              # 只打印统计
    python htpa_receiver.py COM3 --save out   # 同时把每帧保存为 PGM 图片
"""
import argparse
import struct
import sys
import time

MAGIC = b"HTA1"


def crc32_like(data: bytes) -> int:
    crc = 0x12345678
    for b in data:
        crc ^= b
        crc = ((crc << 1) | (crc >> 31)) & 0xFFFFFFFF
    return crc


def read_exact(ser, n):
    buf = b""
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise EOFError("串口断开")
        buf += chunk
    return buf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="串口号，例如 COM3 或 /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--save", help="保存帧为 PGM 的目录")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        sys.exit("需要 pyserial：pip install pyserial")

    if args.save:
        import os
        os.makedirs(args.save, exist_ok=True)

    with serial.Serial(args.port, args.baud, timeout=2) as ser:
        print("等待固件发送帧（在串口里输入 s 开启连续图传，或 f 发单帧）...")
        frame = 0
        while True:
            # 同步到帧头
            while True:
                b = ser.read(1)
                if b == MAGIC[:1]:
                    rest = read_exact(ser, 3)
                    if rest == MAGIC[1:]:
                        break
            w, h = struct.unpack("<HH", read_exact(ser, 4))
            flags = read_exact(ser, 1)[0]
            temps = struct.unpack("<1024f", read_exact(ser, 4096))
            extra = struct.unpack("<4f", read_exact(ser, 16))
            crc = struct.unpack("<I", read_exact(ser, 4))[0]
            if crc != crc32_like(struct.pack("<1024f", *temps) + struct.pack("<4f", *extra)):
                print("CRC 校验失败，跳过该帧", file=sys.stderr)
                continue
            frame += 1
            tmax, tmin, tavg, bat = extra
            print(f"frame {frame:5d}  {w}x{h}  max={tmax:6.2f}  min={tmin:6.2f}  "
                  f"avg={tavg:6.2f}  bat={bat:.2f}V", flush=True)
            if args.save:
                lo = min(temps)
                hi = max(temps)
                span = max(hi - lo, 0.1)
                pix = bytes(int((t - lo) / span * 255) for t in temps)
                with open(f"{args.save}/frame_{frame:05d}.pgm", "wb") as f:
                    f.write(f"P5\n{w} {h}\n255\n".encode() + pix)


if __name__ == "__main__":
    main()
