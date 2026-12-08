"""Closed-loop MIL/SIL runner: controller (Python reference or C via ctypes) + plant, lock-stepped at the
current-loop rate with a one-tick PWM update delay (duties computed at tick k act during tick k+1).

Scenarios are lists of (time_s, action) events; actions call enable / set_cmd / raise_fault / plant tweaks.
"""
from __future__ import annotations

import argparse
import csv
import math
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .plant import Plant
from .ref_ctrl import POSITION, TORQUE, VELOCITY, Cmd, RefDrive

HIL_ELF = Path(__file__).resolve().parents[1] / "build" / "an521" / "zephyr" / "zephyr.elf"
LOG_KEYS = ["t", "state", "faults", "q", "q_true", "qd", "p_ref", "iq", "iq_ref", "id", "vd", "vq",
            "w_true", "duty_a", "duty_b", "duty_c", "pwm", "temp"]


@dataclass
class Scenario:
    name: str
    duration: float
    events: list[tuple[float, Callable]] = field(default_factory=list)
    q0: float = -math.pi / 2
    seed: int = 0


def scenario_step() -> Scenario:
    """Enable (ADC cal + align + homing), hold, then a 0.5 rad position step and a return."""
    q0 = -math.pi / 2
    return Scenario("step", 2.0, [
        (0.0, lambda c, p: c.enable(True)),
        (0.5, lambda c, p: c.set_cmd(Cmd(POSITION, q0 + 0.5))),
        (1.3, lambda c, p: c.set_cmd(Cmd(POSITION, q0))),
    ], q0=q0)


def scenario_gravity() -> Scenario:
    """Move to horizontal (maximum gravity torque) with and without gravity feed-forward."""
    q0 = -math.pi / 2
    mgl = 13.0
    return Scenario("gravity", 3.0, [
        (0.0, lambda c, p: c.enable(True)),
        (0.4, lambda c, p: c.set_cmd(Cmd(POSITION, 0.0))),
        (1.8, lambda c, p: c.set_cmd(Cmd(POSITION, 0.0, tau_ff=-mgl))),  # host gravity FF (sign: ADR 0001)
    ], q0=q0)


def scenario_velocity() -> Scenario:
    q0 = -math.pi / 2
    return Scenario("velocity", 1.6, [
        (0.0, lambda c, p: c.enable(True)),
        (0.4, lambda c, p: c.set_cmd(Cmd(VELOCITY, vel_target=1.0))),
        (1.0, lambda c, p: c.set_cmd(Cmd(VELOCITY, vel_target=0.0))),
    ], q0=q0)


def scenario_disturbance() -> Scenario:
    q0 = -math.pi / 2
    def kick(c, p):  # 10 N*m joint-side load step
        p.tau_ext = 10.0
    return Scenario("disturbance", 1.5, [
        (0.0, lambda c, p: c.enable(True)),
        (0.6, kick),
    ], q0=q0)


def scenario_torque() -> Scenario:
    q0 = -math.pi / 2
    return Scenario("torque", 0.8, [
        (0.0, lambda c, p: c.enable(True)),
        (0.4, lambda c, p: c.set_cmd(Cmd(TORQUE, tau_target=10.0))),
        (0.6, lambda c, p: c.set_cmd(Cmd(TORQUE, tau_target=0.0))),
    ], q0=q0)


SCENARIOS = {s().name: s for s in (scenario_step, scenario_gravity, scenario_velocity, scenario_disturbance,
                                    scenario_torque)}


def run(sc: Scenario, ctrl_kind: str = "ref", record_meas: bool = False,
        params: dict | None = None) -> dict[str, np.ndarray]:
    """params overrides the derived constants (ref controller + plant only; the C library is compiled)."""
    if ctrl_kind == "ref":
        ctrl = RefDrive(p=params) if params else RefDrive()
    elif ctrl_kind == "sil":
        from .sil import SilDrive
        ctrl = SilDrive()
    else:  # "hil": the Zephyr image in QEMU (helixdrive.hil)
        from .hil import HilDrive
        ctrl = HilDrive(Path(HIL_ELF))
    plant = Plant(q0=sc.q0, seed=sc.seed, p=params) if params else Plant(q0=sc.q0, seed=sc.seed)
    ts = plant.p["ts"]
    n = int(round(sc.duration / ts))
    events = sorted(sc.events, key=lambda e: e[0])
    ei = 0
    log = {k: np.zeros(n) for k in LOG_KEYS}
    meas_log: list[dict] = []
    for k in range(n):
        t = k * ts
        while ei < len(events) and events[ei][0] <= t + 1e-12:
            events[ei][1](ctrl, plant)
            ei += 1
        m = plant.sense()
        if record_meas:
            meas_log.append(dict(m))
        pwm, duty = ctrl.step(m)
        tel = ctrl.t
        st = ctrl.state
        row = dict(t=t, state=st, faults=ctrl.faults, q=tel["q"], q_true=plant.q, qd=tel["qd"],
                   p_ref=tel["p_ref"], iq=tel["iq"], iq_ref=tel["iq_ref"], id=tel["id"], vd=tel["vd"],
                   vq=tel["vq"], w_true=plant.x.w, duty_a=duty[0], duty_b=duty[1], duty_c=duty[2],
                   pwm=1.0 if pwm else 0.0, temp=plant.x.temp)
        for key, v in row.items():
            log[key][k] = v
        plant.step(ts)          # previous duties act during this tick (one-tick delay)
        plant.apply(pwm, duty)
    if record_meas:
        log["_meas"] = meas_log  # type: ignore[assignment]
    if hasattr(ctrl, "close"):
        ctrl.close()
    return log


def write_csv(log: dict[str, np.ndarray], path: Path, decimate: int = 1) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(LOG_KEYS)
        for i in range(0, len(log["t"]), decimate):
            w.writerow([f"{log[k][i]:.9g}" for k in LOG_KEYS])


def main() -> None:
    ap = argparse.ArgumentParser(description="Closed-loop MIL (Python ref) or SIL (C library) run")
    ap.add_argument("--scenario", default="step", choices=sorted(SCENARIOS))
    ap.add_argument("--ctrl", default="ref", choices=["ref", "sil", "hil"])
    ap.add_argument("--csv", type=Path)
    ap.add_argument("--plot", type=Path)
    a = ap.parse_args()
    log = run(SCENARIOS[a.scenario](), a.ctrl)
    print(f"{a.scenario}/{a.ctrl}: final q={log['q_true'][-1]:.4f} rad state={int(log['state'][-1])} "
          f"faults={int(log['faults'][-1])}")
    if a.csv:
        write_csv(log, a.csv)
    if a.plot:
        from .plots import plot_run
        plot_run(log, a.plot, f"{a.scenario} ({a.ctrl})")


if __name__ == "__main__":
    main()
