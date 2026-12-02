"""Analytic reference tests for the plant (CLAUDE.md: analytic before numeric)."""
import math

import numpy as np
import pytest

from helixdrive.params import derive
from helixdrive.plant import Plant
from helixdrive.ref_ctrl import inv_park, svpwm


def _plant(**kw):
    p = Plant(q0=0.0, **kw)
    p.gravity = False
    p.p = dict(p.p, coulomb_out=0.0, viscous_out=0.0, b_motor=0.0)
    return p


def test_locked_rotor_rl_step():
    # Rotor locked at theta_e = 0 (huge inertia): id(t) = V/R (1 - exp(-t R / L)). Tolerance 1e-4 relative.
    p = _plant()
    p.p = dict(p.p, j_tot=1e9)
    v = 2.0
    p.apply(True, svpwm(*inv_park(v, 0.0, 0.0, 1.0), p.vbus))
    r, l = p.p["r_phase"], p.p["l_phase"]
    ts = p.p["ts"]
    for k in range(1, 81):
        p.step(ts)
        expect = v / r * (1 - math.exp(-k * ts * r / l))
        assert p.x.i_d == pytest.approx(expect, rel=1e-4)
    assert abs(p.x.i_q) < 1e-9


def test_torque_and_acceleration():
    # dw/dt = 1.5 pp lambda iq / J_tot with no load: Kt * iq / J. Exact (derivative check).
    p = _plant()
    d = p.p
    x = np.array([0.0, 10.0, 0.0, 0.0, 25.0])
    p.pwm_en = False
    dw = p.deriv(x)[2]
    assert dw == pytest.approx(d["kt"] * 10.0 / d["j_tot"], rel=1e-12)


def test_back_emf_balance():
    # Spinning at w with vq = R iq + we lambda and vd = -we L iq gives zero current derivative.
    p = _plant()
    d = p.p
    w, iq = 30.0, 4.0
    we = d["pole_pairs"] * w
    vd, vq = -we * d["l_phase"] * iq, d["r_phase"] * iq + we * d["lambda_pm"]
    th = 0.3
    the = d["pole_pairs"] * th
    p.apply(True, svpwm(*inv_park(vd, vq, math.sin(the), math.cos(the)), p.vbus))
    der = p.deriv(np.array([0.0, iq, w, th, 25.0]))
    assert abs(der[0]) < 1e-6 and abs(der[1]) < 1e-6


def test_gravity_sign_and_magnitude():
    # ADR 0001: +q pitches down; at q = 0 (horizontal) gravity accelerates +q with mgl / N at the motor.
    p = Plant(q0=0.0)
    p.p = dict(p.p, coulomb_out=0.0, viscous_out=0.0)
    d = p.p
    dw = p.deriv(np.array([0.0, 0.0, 0.0, 0.0, 25.0]))[2]
    assert dw == pytest.approx(d["mgl"] / d["ratio"] / d["j_tot"], rel=1e-12)
    dw_up = p.deriv(np.array([0.0, 0.0, 0.0, -math.pi / 2 * d["ratio"], 25.0]))[2]
    assert abs(dw_up) < 1e-9


def test_thermal_steady_state():
    p = _plant()
    d, pm = p.p, p.pm
    iq = 10.0
    ploss = 1.5 * d["r_phase"] * iq * iq
    t_ss = pm["ambient_c"] + ploss * pm["thermal_rth_k_per_w"]
    assert abs(p.deriv(np.array([0.0, iq, 0.0, 0.0, t_ss]))[4]) < 1e-12


def test_sensors_roundtrip():
    p = Plant(q0=0.3)
    d = derive()
    m = p.sense()
    q_out = m["enc_out_raw"] * 2 * math.pi / d["out_enc_counts"]
    assert q_out == pytest.approx(0.3, abs=2 * math.pi / d["out_enc_counts"])
    # zero current reads mid-scale plus the fixture offset
    assert m["adc_a"] == d["adc_mid"] + p.pm["adc_offset_counts"][0]
