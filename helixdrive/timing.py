"""Control-step timing estimate (M5): run the HIL image under QEMU `-icount shift=0` (1 virtual ns per
instruction), drive it through enable + a position step, ask the firmware for its cycle statistics and turn them
into an instruction count and an STM32G431 execution-time estimate.

  python -m helixdrive.timing [--elf build/an547/zephyr/zephyr.elf --board mps3/corstone300/an547]

The STM32 figure is an ESTIMATE: instructions x assumed CPI / 170 MHz. CPI_ASSUMED = 1.4 covers FPU latency, branch
refills and flash wait states with the ART accelerator; it is not measured on silicon.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from pathlib import Path

from . import framing as F
from .hil import HilDrive
from .params import derive
from .plant import Plant
from .ref_ctrl import POSITION, Cmd

CPI_ASSUMED = 1.4


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=Path, default=Path("build/an547/zephyr/zephyr.elf"))
    ap.add_argument("--board", default="mps3/corstone300/an547")
    ap.add_argument("--out", type=Path, default=Path("build/timing"))
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    d = derive()
    h = HilDrive(a.elf, board=a.board, log_dir=a.out, icount=0)
    p = Plant()
    try:
        h.enable(True)
        for k in range(int(0.6 / d["ts"])):
            if k == int(0.35 / d["ts"]):
                h.set_cmd(Cmd(POSITION, -math.pi / 2 + 0.2))
            m = p.sense()
            pwm, duty = h.step(m)
            p.step(d["ts"])
            p.apply(pwm, duty)
        h.inject(F.OP_REPORT)
        # printk goes through the deferred log thread: keep the guest busy until the line reaches the console
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and "TIMING" not in (a.out / "console.log").read_text(errors="replace"):
            h.inject(F.OP_PING)
            time.sleep(0.05)
    finally:
        h.close()
    text = (a.out / "console.log").read_text(errors="replace")
    mt = re.findall(r"TIMING (.*)", text)
    if not mt:
        print("no TIMING line in console log")
        return 1
    kv = dict(x.split("=") for x in mt[-1].split())
    insn_max, insn_mean = int(kv["ns_max"]), int(kv["ns_mean"])
    budget_us = d["ts"] * 1e6
    est_max_us = insn_max * CPI_ASSUMED / d["sysclk_hz"] * 1e6
    res = {
        "board": a.board, "steps": int(kv["steps"]), "instructions_max": insn_max, "instructions_mean": insn_mean,
        "cpi_assumed": CPI_ASSUMED, "stm32g431_est_us_max": round(est_max_us, 2), "budget_us": budget_us,
        "cpu_load_est_percent": round(100 * est_max_us / budget_us, 1),
        "note": "instruction counts from QEMU -icount shift=0 on the HIL image; STM32 time is an estimate",
    }
    (a.out / "timing.json").write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))
    return 0 if est_max_us < budget_us else 1


if __name__ == "__main__":
    sys.exit(main())
