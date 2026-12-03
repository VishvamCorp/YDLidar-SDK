#!/usr/bin/env python3
"""Check a YDLidar triangle (no intensity) recording: packets, checksums, revolutions, timing."""
import collections
import statistics
import struct
import sys


def packets(buf):
    i, n = 0, len(buf)
    skipped = 0

    while i + 10 <= n:
        if buf[i] != 0xAA or buf[i + 1] != 0x55:
            i += 1
            skipped += 1
            continue

        ct, lsn = buf[i + 2], buf[i + 3]
        fsa, lsa, cs = struct.unpack_from("<HHH", buf, i + 4)
        end = i + 10 + 2 * lsn

        if end > n:
            break

        calc = 0x55AA ^ fsa ^ lsa ^ (ct | (lsn << 8))

        for k in range(lsn):
            calc ^= struct.unpack_from("<H", buf, i + 10 + 2 * k)[0]

        yield i, ct, lsn, fsa, lsa, calc == cs, buf[i + 10:end]
        i = end

    yield None, skipped, 0, 0, 0, True, b""


def check(prefix):
    buf = open(prefix + ".bin", "rb").read()
    pk, bad, lsns, freqs = 0, 0, collections.Counter(), collections.Counter()
    revs, cur, started, skipped = [], 0, False, 0

    for pos, ct, lsn, fsa, lsa, ok, body in packets(buf):
        if pos is None:
            skipped = ct
            break

        pk += 1
        bad += not ok
        lsns[lsn] += 1

        if ct & 1:
            freqs[(ct >> 1) / 10] += 1

            if started:
                revs.append(cur)

            started, cur = True, 0

        cur += lsn

    t = open(prefix + ".ydlr", "rb").read()
    assert t[:8] == b"YDLRAW1\0"
    off, times, sizes = 20, [], []

    while off < len(t):
        ts, ln = struct.unpack_from("<QI", t, off)
        times.append(ts)
        sizes.append(ln)
        off += 12 + ln

    gaps = [b - a for a, b in zip(times, times[1:])]
    fixed = int((statistics.mean(revs) + 5) / 10) * 10
    print(f"== {prefix.split('/')[-1]}: {len(buf)} B, {pk} packets, {bad} checksum errors, {skipped} bytes skipped")
    print(f"   packet sizes (LSN: count): {dict(sorted(lsns.items()))}")
    print(f"   revolutions: {len(revs)}, points/rev min {min(revs)} mean {statistics.mean(revs):.1f} max {max(revs)}")
    print(f"   points/rev histogram: {dict(sorted(collections.Counter(revs).items()))}")
    print(f"   SDK fixed size (mean rounded to 10) = {fixed}: revs above it {sum(r > fixed for r in revs)} "
          f"({100 * sum(r > fixed for r in revs) / len(revs):.0f} %), points cut max {max(revs) - fixed}")
    print(f"   scan freq from CT (Hz: count): {dict(sorted(freqs.items()))}")
    print(f"   reads: {len(sizes)}, gap ms median {statistics.median(gaps) / 1e6:.2f} p99 "
          f"{sorted(gaps)[int(0.99 * len(gaps))] / 1e6:.2f} max {max(gaps) / 1e6:.2f}; read size median "
          f"{statistics.median(sizes)} max {max(sizes)}; first read at {times[0] / 1e6:.1f} ms")


for p in sys.argv[1:]:
    check(p)
