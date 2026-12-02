# 0001: Units, frames and sign conventions

- Status: Accepted
- Date: 2026-12-02

## Context
Three implementations (C, Python, MATLAB) and a plant must agree on every sign. Helix Arm ADR 0001 already fixes
joint frames.

## Decision
- SI units throughout (rad, rad/s, A, V, N*m, s, degC). Firmware set-points are **joint side**; the velocity and
  current loops run **motor side** (motor = joint x ratio).
- Joint angle `q` follows Helix Arm ADR 0001: J2 (shoulder pitch) positive = pitching **down**; `q = 0` is the upper
  arm horizontal, `q = -pi/2` upright. Gravity torque on the joint is `+mgl cos(q)`.
- Motor electrical angle `theta_e = pp * theta_m` measured from phase A toward B; d axis on the rotor flux.
- Clarke transform is **amplitude invariant** (`alpha = ia`, `beta = (ia + 2 ib)/sqrt(3)`), so dq current magnitudes
  equal phase peak values and torque is `T = 1.5 pp lambda iq`.
- PWM duties in [0, 1]; the one-tick PWM update delay (duty computed at tick k acts during tick k+1) is part of the
  model everywhere (plant runner, discrete reference, HIL).

## Consequences
`Kt = 1.5 pp lambda`, derived from Kv in `helixdrive/params.py`; tests check it against the datasheet bench point.
