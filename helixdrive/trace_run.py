"""Run the trace build of the firmware in QEMU against the plant and decode its CTF stream.

The trace image (debug.conf + hil.conf + trace.conf) streams Zephyr CTF events on UART0; HilDrive points that
UART at a file. 8000 ticks = 0.4 s of drive time: homing, alignment, then a 0.1 rad step at tick 7000.
Verify: python3 -m helixdrive.trace_run  (writes build/trace/trace_summary.json and trace_timeline.png)
"""
from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time
from pathlib import Path

from helixdrive.hil import HilDrive
from helixdrive.plant import Plant
from helixdrive.ref_ctrl import POSITION, Cmd

ZEPHYR_CTF_METADATA = Path("subsys/tracing/ctf/tsdl/metadata")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=Path, default=Path("build/an521-trace/zephyr/zephyr.elf"))
    ap.add_argument("--out", type=Path, default=Path("build/trace"))
    ap.add_argument("--ticks", type=int, default=8000)
    ap.add_argument("--zephyr-base", type=Path, default=None)
    a = ap.parse_args()
    import os
    zb = a.zephyr_base or Path(os.environ.get("ZEPHYR_BASE", "../zp/zephyr"))
    a.out.mkdir(parents=True, exist_ok=True)
    stream = a.out / "channel0_0"
    h = HilDrive(a.elf, log_dir=a.out, trace_file=stream)
    plant = Plant()
    ts = plant.p["ts"]
    h.enable(True)
    t0 = time.time()
    for k in range(a.ticks):
        if k == a.ticks - 1000:
            h.set_cmd(Cmd(POSITION, -math.pi / 2 + 0.1))
        pwm, duty = h.step(plant.sense())
        plant.step(ts)
        plant.apply(pwm, duty)
    print(f"{a.ticks} ticks in {time.time() - t0:.1f} s wall, final state {h.state}")
    h.close()
    return subprocess.call([sys.executable, "tools/ctf_report.py", str(stream),
                            "--metadata", str(zb / ZEPHYR_CTF_METADATA), "--out", str(a.out)])


if __name__ == "__main__":
    raise SystemExit(main())
