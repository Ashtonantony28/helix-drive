"""Unit tests of the reference controller building blocks (mirrored by the ztest suites in firmware/)."""
import math

import pytest

from helixdrive.params import derive
from helixdrive.ref_ctrl import PI, Encoder, Traj, clarke, inv_park, limit_dq, park, svpwm, wrap_pi


def test_clarke_park_roundtrip():
    for th in (0.0, 0.7, -2.5, 3.1):
        s, c = math.sin(th), math.cos(th)
        a, b = inv_park(1.5, -0.4, s, c)
        d, q = park(a, b, s, c)
        assert (d, q) == pytest.approx((1.5, -0.4), abs=1e-12)
    # balanced currents of amplitude 1 -> |alpha beta| = 1 (amplitude invariant)
    ia, ib = math.cos(0.3), math.cos(0.3 - 2 * math.pi / 3)
    al, be = clarke(ia, ib)
    assert math.hypot(al, be) == pytest.approx(1.0, abs=1e-12)


def test_svpwm_linear_region():
    vbus = 48.0
    vmax = vbus / math.sqrt(3)
    for th in [k * 0.1 for k in range(63)]:
        a, b = 0.999 * vmax * math.cos(th), 0.999 * vmax * math.sin(th)
        da, db, dc = svpwm(a, b, vbus)
        assert all(0.0 <= x <= 1.0 for x in (da, db, dc))
        va, vb, vc = (x * vbus for x in (da, db, dc))
        vn = (va + vb + vc) / 3
        al, be = clarke(va - vn, vb - vn)
        assert (al, be) == pytest.approx((a, b), abs=1e-9)


def test_pi_antiwindup_releases_immediately():
    pi = PI(1.0, 100.0, 1e-3)
    for _ in range(1000):
        u = pi.step(5.0, 0.0, -1.0, 1.0)
    assert u == 1.0
    assert pi.integ < 1.0 + 1e-9        # integrator stopped at the limit instead of winding up
    u = pi.step(-0.5, 0.0, -1.0, 1.0)
    assert u < 1.0                      # leaves saturation on the first reversed-error sample


def test_limit_dq_priority():
    d, q = limit_dq(30.0, 30.0, 20.0)
    assert (d, q) == (20.0, 0.0)
    d, q = limit_dq(12.0, 30.0, 20.0)
    assert d == 12.0 and q == pytest.approx(16.0)


def test_traj_limits_and_no_overshoot():
    t = Traj()
    t.reset(0.0)
    dt, vmax, amax = 1e-3, 2.0, 10.0
    vs, ps = [], []
    for _ in range(2000):
        t.step(1.0, vmax, amax, dt)
        vs.append(t.v)
        ps.append(t.p)
    assert max(abs(v) for v in vs) <= vmax + 1e-12
    acc = [abs(b - a) / dt for a, b in zip(vs, vs[1:])]
    assert max(acc) <= amax + 1e-9
    assert max(ps) <= 1.0 + 1e-12 and ps[-1] == 1.0
    # time-optimal trapezoid: 0.2 s accel + 0.3 s cruise + 0.2 s decel = 0.7 s; allow 2 % for discretisation
    t_reach = next(i for i, p in enumerate(ps) if p == 1.0) * dt
    assert t_reach == pytest.approx(0.7, rel=0.02)


def test_encoder_wrap_and_pll():
    p = derive()
    e = Encoder(p)
    n = int(p["enc_counts"])
    w = 50.0  # motor rad/s
    raw_f = n - 100.0
    for _ in range(4000):
        e.update(int(raw_f) % n)
        raw_f += w * p["ts"] / p["rad_per_count"]
    assert e.w_est == pytest.approx(w, rel=0.01)      # PLL tracks a ramp with zero steady-state error
    last = raw_f - w * p["ts"] / p["rad_per_count"]
    assert e.counts == pytest.approx(last, abs=1)     # multi-turn count is exact (to quantisation)


def test_wrap_pi():
    assert wrap_pi(math.pi) == pytest.approx(-math.pi)
    assert wrap_pi(-math.pi) == pytest.approx(-math.pi)
    assert wrap_pi(7.0) == pytest.approx(7.0 - 2 * math.pi)
