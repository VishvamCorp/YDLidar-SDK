#!/usr/bin/env python3
"""Record a raw YDLidar serial stream with the arrival time of every read.

Opens the port the way the SDK does (8N1, raw, no flow control, 115200; the kernel asserts
DTR/RTS on open), sends nothing, and writes two files:
  <out>.ydlr  "YDLRAW1\\0", u32 baud, u64 start CLOCK_REALTIME ns, then per read:
              u64 ns since open (CLOCK_MONOTONIC), u32 length, bytes
  <out>.bin   the same bytes concatenated
Usage: ydlr_record.py <port> <seconds> <out-prefix>
"""
import os
import select
import struct
import sys
import termios
import time

port, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
baud = 115200

fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
attrs = termios.tcgetattr(fd)
iflag, oflag, cflag, lflag, _, _, cc = attrs
iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR | termios.IGNCR
           | termios.ICRNL | termios.IXON | termios.IXOFF | termios.IXANY)
oflag &= ~termios.OPOST
lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
cc[termios.VMIN] = 1
cc[termios.VTIME] = 0
termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, termios.B115200, termios.B115200, cc])

t0 = time.monotonic_ns()
wall0 = time.time_ns()
total = 0
reads = 0

with open(out + ".ydlr", "wb") as timed, open(out + ".bin", "wb") as raw:
    timed.write(b"YDLRAW1\0" + struct.pack("<IQ", baud, wall0))
    deadline = t0 + int(seconds * 1e9)

    while time.monotonic_ns() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.5)

        if not ready:
            continue

        data = os.read(fd, 4096)
        t = time.monotonic_ns() - t0

        if not data:
            continue

        timed.write(struct.pack("<QI", t, len(data)) + data)
        raw.write(data)
        total += len(data)
        reads += 1

os.close(fd)
dur = (time.monotonic_ns() - t0) / 1e9
print(f"{out}: {total} bytes, {reads} reads, {dur:.1f} s, {total / dur:.0f} B/s, mean read {total / max(reads, 1):.1f} B")
