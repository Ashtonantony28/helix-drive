"""Back-to-back: production C library (ctypes SIL, float32) vs the Python reference (float64).
Tolerances are ADR 0003's: open loop per tick |duty| <= 5e-3, |iq_ref| <= 0.02 A, identical state and PWM
enable on every tick; closed loop |q| <= 1e-4 rad + one output-encoder count (position/velocity modes;
the two runs have separate plants, so dual-encoder homing can land one count apart), 1e-3 rad in torque mode."""
import csv
import math

import numpy as np
import pytest

from helixdrive.params import ROOT, derive
from helixdrive.ref_ctrl import POSITION, Cmd
from helixdrive.sil import SilDrive
from helixdrive.sim import SCENARIOS, run

DUTY_TOL, IQ_TOL = 5e-3, 0.02


def test_open_loop_vectors_match_c():
    rows = list(csv.DictReader(open(ROOT / "vectors" / "b2b_step.csv", encoding="utf-8")))
    s = SilDrive()
    s.enable(True)
    cmd_set = False
    worst_duty = worst_iq = 0.0
    for r in rows:
        if not cmd_set and r["cmd_pos"] != "nan":
            s.set_cmd(Cmd(POSITION, float(r["cmd_pos"])))
            cmd_set = True
        m = dict(adc_a=int(r["adc_a"]), adc_b=int(r["adc_b"]), enc_raw=int(r["enc_raw"]),
                 enc_out_raw=int(r["enc_out_raw"]), enc_valid=True, vbus=float(r["vbus"]),
                 temp_c=float(r["temp_c"]))
        pwm, duty = s.step(m)
        assert s.state == int(r["state"]), r["k"]
        assert pwm == (r["pwm"] == "1"), r["k"]
        worst_duty = max(worst_duty, *(abs(a - float(r[k])) for a, k in zip(duty, ("duty_a", "duty_b", "duty_c"))))
        worst_iq = max(worst_iq, abs(s.t["iq_ref"] - float(r["iq_ref"])))
    assert worst_duty <= DUTY_TOL
    assert worst_iq <= IQ_TOL
    assert s.state == 3  # ended in RUN


@pytest.mark.parametrize("name", sorted(SCENARIOS))
def test_closed_loop_matches(name):
    a = run(SCENARIOS[name](), "ref")
    b = run(SCENARIOS[name](), "sil")
    assert np.array_equal(a["state"], b["state"])
    lsb = 2 * math.pi / derive()["out_enc_counts"]
    tol = 1e-3 if name == "torque" else 1e-4 + lsb
    assert np.abs(a["q_true"] - b["q_true"]).max() <= tol
    assert math.sqrt(np.mean((a["iq"] - b["iq"]) ** 2)) <= 0.5
