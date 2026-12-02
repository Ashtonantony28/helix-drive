"""HIL acceptance suite (M4): the Zephyr image in QEMU against the plant.

  python -m helixdrive.hil_suite [--elf build/an521/zephyr/zephyr.elf] [--out build/hil]

1. step         closed-loop position step; matches the host SIL run of the same C library within 1e-3 rad
2. disturbance  10 N*m load step rejected
3. faults       one QEMU session: encoder loss -> FAULT; clear + re-enable (no re-align); host heartbeat loss
                -> COMMS fault; control-thread hang -> task watchdog reset (breadcrumb says why), then a full
                re-calibration and back to RUN.
Writes report.json (+ plots if matplotlib is present) and exits non-zero on any failed check.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from . import framing as F
from .hil import HilDrive
from .plant import Plant
from .ref_ctrl import ALIGN, F_COMMS, F_ENCODER, FAULT, IDLE, RUN, Cmd
from .sim import HIL_ELF, SCENARIOS, run

RR_TASK_WDT = 1


class Checks:
    def __init__(self) -> None:
        self.items: list[dict] = []

    def check(self, name: str, ok: bool, detail: str = "") -> None:
        self.items.append({"check": name, "ok": bool(ok), "detail": detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")

    @property
    def ok(self) -> bool:
        return all(i["ok"] for i in self.items)


def closed_loop(ch: Checks, name: str, elf: Path, out: Path) -> None:
    import helixdrive.sim as S
    S.HIL_ELF = elf
    t0 = time.time()
    hil = run(SCENARIOS[name](), "hil")
    wall = time.time() - t0
    sil = run(SCENARIOS[name](), "sil")
    dq = float(np.abs(hil["q_true"] - sil["q_true"]).max())
    ch.check(f"{name}: no faults", hil["faults"].max() == 0, f"(wall {wall:.0f} s for {len(hil['t'])} ticks)")
    ch.check(f"{name}: HIL vs SIL |q| <= 1e-3 rad", dq <= 1e-3, f"max {dq:.2e} rad")
    ch.check(f"{name}: final error < 2 mrad", abs(hil["q_true"][-1] + math.pi / 2) < 2e-3,
             f"{hil['q_true'][-1] + math.pi / 2:+.2e} rad")
    np.savez_compressed(out / f"{name}_hil.npz", **{k: v for k, v in hil.items() if not k.startswith("_")})
    try:
        from .plots import plot_compare
        plot_compare(hil, sil, out / f"{name}_hil_vs_sil.png", f"{name}: firmware in QEMU vs host SIL")
    except ImportError:
        pass


def faults(ch: Checks, elf: Path, out: Path) -> None:
    h = HilDrive(elf, log_dir=out)
    p = Plant()
    ts = p.p["ts"]

    def ticks(n: int, mutate=None) -> None:
        for _ in range(n):
            m = p.sense()
            if mutate:
                m = mutate(m)
            pwm, duty = h.step(m)
            p.step(ts)
            p.apply(pwm, duty)

    try:
        h.enable(True)
        ticks(7000)
        ch.check("startup reaches RUN", h.state == RUN, f"state {h.state}")

        ticks(3, lambda m: dict(m, enc_valid=False))
        ch.check("encoder loss -> FAULT(ENCODER)", h.state == FAULT and bool(h.faults & F_ENCODER),
                 f"state {h.state} faults {h.faults:#x}")
        ch.check("bridge off in FAULT", not p.pwm_en)

        h.clear_faults()
        ticks(2)
        ch.check("clear -> IDLE", h.state == IDLE)
        h.enable(True)
        ticks(400)
        ch.check("re-enable skips ALIGN (offset retained)", h.state == RUN)

        h.heartbeat = False
        t_end = time.monotonic() + 0.6
        while time.monotonic() < t_end and not (h.faults & F_COMMS):
            ticks(20)
        h.heartbeat = True
        ticks(2)
        ch.check("host heartbeat loss -> FAULT(COMMS)", h.state == FAULT and bool(h.faults & F_COMMS),
                 f"faults {h.faults:#x}")
        h.clear_faults()

        h.enable(True)
        ticks(400)
        n_hello = len(h.hellos)
        h.inject(F.OP_INJECT_HANG)
        h.step_timeout = 0.2
        deadline = time.monotonic() + 5.0
        while len(h.hellos) == n_hello and time.monotonic() < deadline:
            try:
                ticks(1)
            except TimeoutError:
                try:
                    h.wait_for(F.T_HELLO, timeout=0.5)
                except TimeoutError:
                    pass
        h.step_timeout = 10.0
        reset = len(h.hellos) > n_hello
        reason = h.hellos[-1][1] if reset else None
        boots = h.hellos[-1][2] if reset else None
        ch.check("control-thread hang -> task watchdog reset", reset and reason == RR_TASK_WDT,
                 f"hello reason={reason} boot#={boots}")
        ch.check("boot counter survives warm reset", boots == 2, f"boot#={boots}")

        h.enable(True)
        ticks(7000)
        ch.check("after reset: full re-calibration back to RUN", h.state == RUN, f"state {h.state}")
        ch.check("after reset: joint homed to the true angle (dual encoder)",
                 abs(h.t["q"] - p.q) < 1e-3, f"fw {h.t['q']:.4f} vs true {p.q:.4f}")
    finally:
        h.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=Path, default=HIL_ELF)
    ap.add_argument("--out", type=Path, default=Path("build/hil"))
    ap.add_argument("--only", choices=["step", "disturbance", "faults"])
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    ch = Checks()
    if a.only in (None, "faults"):
        faults(ch, a.elf, a.out)
    if a.only in (None, "step"):
        closed_loop(ch, "step", a.elf, a.out)
    if a.only in (None, "disturbance"):
        closed_loop(ch, "disturbance", a.elf, a.out)
    (a.out / "report.json").write_text(json.dumps({"ok": ch.ok, "checks": ch.items}, indent=2))
    print(f"HIL suite: {sum(i['ok'] for i in ch.items)}/{len(ch.items)} checks passed")
    return 0 if ch.ok else 1


if __name__ == "__main__":
    sys.exit(main())
