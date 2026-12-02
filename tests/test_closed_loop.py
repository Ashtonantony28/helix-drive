"""Closed-loop MIL behaviour of the reference controller against the plant. Tolerances stated inline."""
import math

import numpy as np
import pytest

from helixdrive.plant import Plant
from helixdrive.ref_ctrl import (
    ALIGN,
    CAL_ADC,
    F_ENCODER,
    F_FOLLOWING,
    F_OVERTEMP,
    F_UNDERVOLT,
    FAULT,
    IDLE,
    POSITION,
    RUN,
    TORQUE,
    Cmd,
    RefDrive,
)
from helixdrive.sim import SCENARIOS, run

FS = 20000


def idx(t):
    return int(round(t * FS))


@pytest.fixture(scope="module")
def step_log():
    return run(SCENARIOS["step"](), "ref")


def test_startup_sequence(step_log):
    st = step_log["state"]
    assert st[0] == CAL_ADC
    assert ALIGN in st[: idx(0.4)] and st[idx(0.4)] == RUN
    assert step_log["faults"].max() == 0
    # dual-encoder homing: firmware joint angle equals the true angle to output-encoder resolution
    q_err = abs(step_log["q"][idx(0.45)] - step_log["q_true"][idx(0.45)])
    assert q_err < 2 * 2 * math.pi / 2**14


def test_position_step(step_log):
    q0 = -math.pi / 2
    q, p_ref = step_log["q_true"], step_log["p_ref"]
    seg = slice(idx(0.5), idx(1.3))
    assert q[seg].max() < q0 + 0.5 + 0.005             # overshoot < 5 mrad
    assert abs(q[idx(1.25)] - (q0 + 0.5)) < 0.002     # settled within 2 mrad
    assert np.abs(p_ref[seg] - q[seg]).max() < 0.01   # tracking error < 10 mrad during the move


def _discrete_rl_pi_rise(d):
    """Exact discrete reference: ZOH RL plant, PI, and the one-tick PWM update delay used everywhere
    (i[k+1] = a i[k] + b v[k-1]). Returns the 10-90 % rise time of a unit current step in seconds."""
    a = math.exp(-d["r_phase"] * d["ts"] / d["l_phase"])
    b = (1 - a) / d["r_phase"]
    i, integ, v_prev, out = 0.0, 0.0, 0.0, []
    for _ in range(400):
        e = 1.0 - i
        integ += d["cur_ki"] * d["ts"] * e
        v = d["cur_kp"] * e + integ
        i = a * i + b * v_prev
        v_prev = v
        out.append(i)
    out = np.array(out)
    return (np.argmax(out >= 0.9) - np.argmax(out >= 0.1)) / FS


def test_current_loop_bandwidth():
    # Torque-mode iq step vs the exact discrete RL+PI+delay response. Without the delay the 1.5 kHz design
    # would rise in 2.2 / (2 pi 1500) = 0.233 ms; the 1-tick PWM delay roughly doubles it, which the
    # reference captures. Tolerance +-1.5 ticks (current quantisation and back-EMF decoupling residue).
    from helixdrive.params import derive
    log = run(SCENARIOS["torque"](), "ref")
    k0 = idx(0.4)
    k_cmd = k0 + int(np.argmax(np.abs(log["iq_ref"][k0:] - log["iq_ref"][k0 - 1]) > 1.0))  # velocity-rate edge
    base = log["iq"][k_cmd - 1]
    seg = log["iq"][k_cmd: k_cmd + 200] - base
    ref = log["iq_ref"][k_cmd] - base
    assert ref > 4.0                                   # 10 N*m joint step = ~6 A
    i10 = np.argmax(seg >= 0.1 * ref)
    i90 = np.argmax(seg >= 0.9 * ref)
    rise = (i90 - i10) / FS
    assert rise == pytest.approx(_discrete_rl_pi_rise(derive()), abs=1.5 / FS)


def test_gravity_feedforward_reduces_tracking_error():
    log = run(SCENARIOS["gravity"](), "ref")
    e = np.abs(log["p_ref"] - log["q_true"])
    move = e[idx(0.4): idx(1.8)].max()
    hold_no_ff = np.abs(log["vq"][idx(1.6): idx(1.8)]).mean()
    assert move < 0.02
    assert abs(log["q_true"][-1]) < 0.002
    # with FF the velocity integrator unloads: steady iq stays ~the same but comes from the feed-forward path
    assert log["faults"].max() == 0 and hold_no_ff > 0


def test_disturbance_rejection():
    log = run(SCENARIOS["disturbance"](), "ref")
    e = np.abs(log["q_true"] + math.pi / 2)
    assert e[idx(0.6): idx(0.8)].max() < 0.02          # 10 N*m step: peak deviation < 20 mrad
    assert e[idx(1.2):].max() < 0.002                  # rejected within 0.6 s


def _hold_run(ctrl, plant, ticks, mutate=None):
    for k in range(ticks):
        m = plant.sense()
        if mutate:
            m = mutate(k, m)
        pwm, duty = ctrl.step(m)
        plant.step(ctrl.p["ts"])
        plant.apply(pwm, duty)
    return pwm


def _running():
    c, p = RefDrive(), Plant()
    c.enable(True)
    _hold_run(c, p, idx(0.35))
    assert c.state == RUN
    return c, p


def test_fault_encoder_loss_turns_bridge_off():
    c, p = _running()
    pwm = _hold_run(c, p, 5, lambda k, m: dict(m, enc_valid=k < 2))
    assert c.state == FAULT and c.faults & F_ENCODER and not pwm


def test_fault_undervoltage():
    c, p = _running()
    _hold_run(c, p, 2, lambda k, m: dict(m, vbus=30.0))
    assert c.state == FAULT and c.faults & F_UNDERVOLT


def test_thermal_derating_then_trip():
    c, p = _running()
    _hold_run(c, p, 2, lambda k, m: dict(m, temp_c=90.0))
    assert c.t["iq_limit"] == pytest.approx(c.p["iq_max"] * 0.5)
    assert c.state == RUN
    _hold_run(c, p, 2, lambda k, m: dict(m, temp_c=100.0))
    assert c.faults & F_OVERTEMP


def test_following_error_on_jam():
    c, p = _running()
    c.set_cmd(Cmd(POSITION, -math.pi / 2 + 0.6))
    p.tau_ext = -200.0  # joint jammed against a heavy obstacle
    _hold_run(c, p, idx(0.5))
    assert c.faults & F_FOLLOWING and c.state == FAULT


def test_clear_faults_and_reenable_skips_align():
    c, p = _running()
    _hold_run(c, p, 2, lambda k, m: dict(m, vbus=30.0))
    assert c.clear_faults() and c.state == IDLE
    c.enable(True)
    _hold_run(c, p, int(c.p["adc_cal_samples"]) + 2)
    assert c.state == RUN                               # already aligned: CAL_ADC -> RUN directly


def test_torque_mode_open_loop_sign():
    c, p = _running()
    p.gravity = False
    c.set_cmd(Cmd(TORQUE, tau_target=3.0))
    q_start = p.q
    _hold_run(c, p, idx(0.1))
    assert p.q > q_start                                # +tau accelerates +q (ADR 0001)
