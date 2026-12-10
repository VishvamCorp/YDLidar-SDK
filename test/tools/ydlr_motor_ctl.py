#!/usr/bin/env python3
"""Probe how a YDLidar X2/X2L motor answers the M_CTR line (CP2102 DTR on the stock USB adapter).

The X2 has no RX line, so the only feedback is its own stream: while the motor turns it sends
packets, and every ring-start packet (CT bit 0) carries the scan frequency in CT[7:1] / 10 Hz.
The script holds DTR in one state per phase and prints, once a second, bytes/s, ring starts/s and
the CT frequency, then a verdict per phase.

DTR on a CP2102 is active low at the pin: DTR "set" (TIOCMBIS, what the kernel does on open and
what the SDK calls startMotor with support_motor_dtr: true) drives the pin to ~0 V, DTR "cleared"
(TIOCMBIC) to ~3.3 V. Whether M_CTR sees the same level depends on the adapter (a transistor
inverts it): measure M_CTR against GND with a multimeter during each phase to be sure.

--pwm-probe adds a phase that toggles DTR as fast as the USB control requests allow and reports
the rate reached: DTR changes are USB control transfers (~1 ms frames on a full-speed CP2102), so
the ~10 kHz PWM some X2L revisions want is out of reach; this phase shows the real ceiling.

Needs only Python 3 (no pyserial). The port must be free: stop the lidar node first.
Usage: ydlr_motor_ctl.py [--port /dev/ydlidar] [--phase-s 8] [--cycles 2] [--pwm-probe]
"""
import argparse
import fcntl
import os
import select
import struct
import sys
import termios
import time

TIOCM_DTR_BUF = struct.pack("I", termios.TIOCM_DTR)
SPINNING_HZ = 3.0


def portHolders(port):
    """Return 'pid (comm)' for every process that holds the port open."""
    real = os.path.realpath(port)
    holders = []

    for pid in filter(str.isdigit, os.listdir("/proc")):
        fd_dir = f"/proc/{pid}/fd"

        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue

        for fd in fds:
            try:
                target = os.readlink(f"{fd_dir}/{fd}")
            except OSError:
                continue

            if target == real:
                try:
                    comm = open(f"/proc/{pid}/comm").read().strip()
                except OSError:
                    comm = "?"

                holders.append(f"{pid} ({comm})")
                break

    return holders


def openRaw(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    iflag, oflag, cflag, lflag, _, _, cc = termios.tcgetattr(fd)
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR | termios.IGNCR
               | termios.ICRNL | termios.IXON | termios.IXOFF | termios.IXANY)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, termios.B115200, termios.B115200, cc])
    return fd


def setDtr(fd, level):
    fcntl.ioctl(fd, termios.TIOCMBIS if level else termios.TIOCMBIC, TIOCM_DTR_BUF)


def dtrState(fd):
    bits = struct.unpack("I", fcntl.ioctl(fd, termios.TIOCMGET, struct.pack("I", 0)))[0]
    return bool(bits & termios.TIOCM_DTR)


class Stream:
    """Incremental packet parser: AA 55 CT LSN FSA LSA CS, then LSN samples of 2 bytes."""

    def __init__(self):
        self.buf = bytearray()
        self.reset()

    def reset(self):
        self.bytes = 0
        self.packets = 0
        self.bad = 0
        self.rings = 0
        self.ct_hz = []

    def feed(self, data):
        self.bytes += len(data)
        self.buf += data
        buf = self.buf
        i = 0

        while i + 10 <= len(buf):
            if buf[i] != 0xAA or buf[i + 1] != 0x55:
                i += 1
                continue

            ct, lsn = buf[i + 2], buf[i + 3]
            end = i + 10 + 2 * lsn

            if end > len(buf):
                break

            fsa, lsa, cs = struct.unpack_from("<HHH", buf, i + 4)
            calc = 0x55AA ^ fsa ^ lsa ^ (ct | (lsn << 8))

            for k in range(lsn):
                calc ^= struct.unpack_from("<H", buf, i + 10 + 2 * k)[0]

            if calc != cs:
                self.bad += 1
                i += 2
                continue

            self.packets += 1

            if ct & 1:
                self.rings += 1
                self.ct_hz.append((ct >> 1) / 10)

            i = end

        del buf[:i]


def drain(fd, stream):
    while True:
        try:
            data = os.read(fd, 4096)
        except BlockingIOError:
            return

        if not data:
            return

        stream.feed(data)


def runPhase(fd, name, seconds, action):
    """Run one phase; action(fd) is called in a loop (hold or toggle) and returns the DTR writes it made."""
    print(f"\n== {name} ({seconds:.0f} s)")
    stream, total = Stream(), Stream()
    t0 = time.monotonic()
    tick = t0 + 1.0
    first_ring = None
    last_data = None
    writes = 0
    rows = []

    while True:
        now = time.monotonic()

        if now >= t0 + seconds:
            break

        wrote = action(fd)
        writes += wrote
        ready, _, _ = select.select([fd], [], [], 0.0 if wrote else 0.05)

        if ready:
            before_rings, before_bytes = stream.rings, stream.bytes
            drain(fd, stream)

            if stream.bytes > before_bytes:
                last_data = time.monotonic() - t0

            if first_ring is None and stream.rings > before_rings:
                first_ring = time.monotonic() - t0

        if time.monotonic() >= tick:
            hz = sum(stream.ct_hz) / len(stream.ct_hz) if stream.ct_hz else 0.0
            sec = int(tick - t0)
            print(f"  t={sec:2d}s  {stream.bytes:6d} B/s  {stream.packets:4d} pkt  {stream.rings:2d} rings/s  "
                  f"CT freq {hz:4.1f} Hz  bad {stream.bad}  DTR={'set' if dtrState(fd) else 'clr'}")
            rows.append((sec, stream.bytes, stream.rings, hz))

            for f in ("bytes", "packets", "bad", "rings"):
                setattr(total, f, getattr(total, f) + getattr(stream, f))

            total.ct_hz += stream.ct_hz
            stream.reset()
            tick += 1.0

    settled = rows[len(rows) // 2:]
    rings = sum(r[2] for r in settled) / max(len(settled), 1)
    data = sum(r[1] for r in settled) / max(len(settled), 1)

    if rings >= SPINNING_HZ:
        verdict = f"SPINNING, ~{rings:.1f} rings/s"
    elif data > 0:
        verdict = f"data without steady rings ({data:.0f} B/s, {rings:.1f} rings/s): slow or stalling"
    else:
        verdict = "STOPPED (no data)"

    extra = []

    if first_ring is not None:
        extra.append(f"first ring after {first_ring:.2f} s")

    if last_data is not None and data == 0:
        extra.append(f"last byte at {last_data:.2f} s")

    if writes > 1:
        extra.append(f"{writes} DTR writes = {writes / seconds:.0f} writes/s -> square wave <= {writes / seconds / 2:.0f} Hz")

    print(f"  -> {verdict}" + (f"; {', '.join(extra)}" if extra else ""))
    return verdict


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default="/dev/ydlidar")
    ap.add_argument("--phase-s", type=float, default=8.0, help="seconds per phase (default 8)")
    ap.add_argument("--cycles", type=int, default=2, help="clear/set cycles (default 2)")
    ap.add_argument("--pwm-probe", action="store_true", help="add a phase toggling DTR as fast as possible")
    args = ap.parse_args()

    holders = portHolders(args.port)

    if holders:
        sys.exit(f"{args.port} is open by {', '.join(holders)}: stop the lidar node first")

    fd = openRaw(args.port)
    print(f"{args.port} -> {os.path.realpath(args.port)}; DTR after open: {'set' if dtrState(fd) else 'clr'} "
          f"(the kernel sets it on open)")

    def hold(level):
        done = [False]

        def act(f):
            if done[0]:
                return 0

            setDtr(f, level)
            done[0] = True
            return 1

        return act

    def toggle(f):
        setDtr(f, not dtrState(f))
        return 1

    results = []

    try:
        for c in range(args.cycles):
            for level in (False, True):
                name = (f"cycle {c + 1}: DTR {'set' if level else 'cleared'} -> CP2102 pin "
                        f"{'LOW ~0 V' if level else 'HIGH ~3.3 V'}")
                results.append((name, runPhase(fd, name, args.phase_s, hold(level))))

        if args.pwm_probe:
            name = "pwm probe: DTR toggled as fast as USB allows"
            results.append((name, runPhase(fd, name, args.phase_s, toggle)))
            name = "after probe: DTR set -> pin LOW"
            results.append((name, runPhase(fd, name, args.phase_s, hold(True))))
    finally:
        setDtr(fd, False)
        os.close(fd)

    print("\n== summary")

    for name, verdict in results:
        print(f"  {name}: {verdict}")

    print("Port closed, DTR cleared (pin HIGH). Measure M_CTR vs GND to see whether the adapter inverts it.")


if __name__ == "__main__":
    main()
