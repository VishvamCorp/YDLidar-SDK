# Replay test data

`x2_static_60s.ydlr` - 60 s of the raw serial stream of a YDLidar X2 (Restocking robot, CP2102, 115200 8N1,
robot standing still), recorded 2026-12-02 with `../tools/ydlr_record.py`, the arrival time of every read kept.
Format YDLRAW1, little-endian: `"YDLRAW1\0"`, u32 baud, u64 start `CLOCK_REALTIME` ns, then per read u64 ns since
open, u32 length, bytes. Opening the port starts the X2 motor (DTR), so the stream begins with a 0.7 s spin-up
(1.9 -> 10.9 Hz). Steady state: 10.9 Hz, 273-275 points per revolution, no checksum errors (`../tools/ydlr_check.py`).

Golden runs (`../golden/`), first 55 s with the options the ROS node sets on the Restocking robot
(`restocking_robo_navigation/config/lidar.yaml`), one line per scan, time stamps left out:

- `x2_static_60s_legacy.golden` - `fixed_size: 0`: the SDK measures 270 cells and trims every revolution to them.
  Guards the legacy path, which other models still use.
- `x2_static_60s_fixed290.golden` - `fixed_size: 290`: every point kept.

`replay_test` plays 10 s / 20 s of the recording and requires every scan to match the golden one bit for bit
(a few scans at the start may differ: the start depends on timing).

Regenerate a golden only for an intended change of the output, alone (no other load: a late start leaves scans out),
and say in the commit why it changed:

```bash
cmake -S sdk -B build-sdk -DBUILD_TEST=ON -DBUILD_EXAMPLES=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-sdk -j
build-sdk/test/ydlidar_replay sdk/test/data/x2_static_60s.ydlr 55 --golden sdk/test/golden/x2_static_60s_legacy.golden
build-sdk/test/ydlidar_replay sdk/test/data/x2_static_60s.ydlr 55 --fixed-size 290 --golden sdk/test/golden/x2_static_60s_fixed290.golden
```

The same tests under a sanitizer, each in its own build directory: add `-DYDLIDAR_SANITIZE=thread` or
`-DYDLIDAR_SANITIZE=address` (address + undefined + leak) and `-DCMAKE_BUILD_TYPE=RelWithDebInfo`, then `ctest` in it.

Other options of `ydlidar_replay`: `--points <csv>` dumps every point, `--log` the SDK log, `--no-fixed --grids a,b`
compares LaserScan grids (overwritten points, empty cells, AMCL beams), `--serve <recording>` only plays the
recording on a pseudo-terminal, for the real ROS node (`-p port:=<printed /dev/pts/N>`).
