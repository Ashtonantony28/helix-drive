"""Reference controller: float64 Python twin of firmware/lib/drivectl (drive.c and friends).

Same structure, same state machine, same order of operations. The C library (float32) must agree with it
within the ADR 0003 tolerances. matlab/ctrl/drivectl_step.m is the third copy (Simulink MATLAB Function
block) and is checked against this one under Octave.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .params import derive

IDLE, CAL_ADC, ALIGN, RUN, FAULT = range(5)
POSITION, VELOCITY, TORQUE = range(3)
F_OVERCURRENT, F_UNDERVOLT, F_OVERVOLT, F_OVERTEMP, F_ENCODER, F_FOLLOWING, F_COMMS, F_INTERNAL = (
    1 << i for i in range(8))
SQRT3 = math.sqrt(3.0)
TWO_PI = 2.0 * math.pi


def wrap_pi(a: float) -> float:
    return a - TWO_PI * math.floor((a + math.pi) / TWO_PI)


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def sign(x: float) -> float:
    return 1.0 if x > 0 else -1.0 if x < 0 else 0.0


class PI:
    def __init__(self, kp: float, ki: float, ts: float) -> None:
        self.kp, self.ki, self.ts, self.integ = kp, ki, ts, 0.0

    def reset(self) -> None:
        self.integ = 0.0

    def step(self, err: float, ff: float, lo: float, hi: float) -> float:
        cand = self.integ + self.ki * self.ts * err
        u = self.kp * err + cand + ff
        if not ((u > hi and err > 0) or (u < lo and err < 0)):
            self.integ = cand
        return clamp(self.kp * err + self.integ + ff, lo, hi)


def clarke(ia: float, ib: float) -> tuple[float, float]:
    return ia, (ia + 2.0 * ib) / SQRT3


def park(a: float, b: float, s: float, c: float) -> tuple[float, float]:
    return a * c + b * s, b * c - a * s


def inv_park(d: float, q: float, s: float, c: float) -> tuple[float, float]:
    return d * c - q * s, d * s + q * c


def svpwm(a: float, b: float, vbus: float) -> list[float]:
    va = a
    vb = -0.5 * a + 0.5 * SQRT3 * b
    vc = -0.5 * a - 0.5 * SQRT3 * b
    off = -0.5 * (max(va, vb, vc) + min(va, vb, vc))
    inv = 1.0 / vbus if vbus > 0 else 0.0
    return [clamp(0.5 + (v + off) * inv, 0.0, 1.0) for v in (va, vb, vc)]


def limit_dq(d: float, q: float, vmax: float) -> tuple[float, float]:
    d = clamp(d, -vmax, vmax)
    qmax = math.sqrt(max(vmax * vmax - d * d, 0.0))
    return d, clamp(q, -qmax, qmax)


class Encoder:
    def __init__(self, p: dict) -> None:
        self.p = p
        self.counts = 0
        self.last_raw = 0
        self.pll_res = 0.0
        self.w_est = 0.0
        self.primed = False

    def update(self, raw: int) -> int:
        p = self.p
        n = int(p["enc_counts"])
        step = 0
        if not self.primed:
            self.counts, self.pll_res, self.w_est, self.primed = raw, 0.0, 0.0, True
        else:
            step = raw - self.last_raw
            if step >= n // 2:
                step -= n
            elif step < -(n // 2):
                step += n
            self.counts += step
            self.pll_res -= step
            err = -self.pll_res * p["rad_per_count"]
            self.w_est += p["pll_ki"] * p["ts"] * err
            self.pll_res += p["ts"] * (self.w_est + p["pll_kp"] * err) / p["rad_per_count"]
        self.last_raw = raw
        return step


class Traj:
    def __init__(self) -> None:
        self.p = 0.0
        self.v = 0.0

    def reset(self, p: float) -> None:
        self.p, self.v = p, 0.0

    def step(self, target: float, vmax: float, amax: float, dt: float) -> None:
        e = target - self.p
        dv = amax * dt
        if abs(e) <= dv * dt and abs(self.v) <= dv:
            self.p, self.v = target, 0.0
        else:
            # discrete braking curve: largest v = n*dv whose stopping distance dv*dt*n(n+1)/2 fits in |e|
            vbrake = dv * (math.sqrt(0.25 + 2.0 * abs(e) / (dv * dt)) - 0.5)
            v_des = sign(e) * min(vmax, vbrake)
            self.v += clamp(v_des - self.v, -dv, dv)
            self.p += self.v * dt


@dataclass
class Cmd:
    mode: int = POSITION
    pos_target: float = 0.0
    vel_target: float = 0.0
    tau_target: float = 0.0
    tau_ff: float = 0.0


@dataclass
class RefDrive:
    p: dict = field(default_factory=derive)

    def __post_init__(self) -> None:
        p = self.p
        self.state, self.faults, self.tick, self.phase_tick = IDLE, 0, 0, 0
        self.enable_req = False
        self.cmd = Cmd()
        self.adc_sum = [0, 0]
        self.adc_off = [p["adc_mid"], p["adc_mid"]]
        self.theta_e_off = 0.0
        self.q_bias = 0.0
        self.aligned = False
        self.enc = Encoder(p)
        self.pi_d = PI(p["cur_kp"], p["cur_ki"], p["ts"])
        self.pi_q = PI(p["cur_kp"], p["cur_ki"], p["ts"])
        self.pi_vel = PI(p["vel_kp"], p["vel_ki"], p["ts"] * p["velocity_div"])
        self.traj = Traj()
        self.vel_cmd_ramp = self.iq_ref_hold = self.vel_ref_hold = 0.0
        self.t = dict(ia=0.0, ib=0.0, id=0.0, iq=0.0, vd=0.0, vq=0.0, id_ref=0.0, iq_ref=0.0, vel_ref=0.0,
                      q=0.0, qd=0.0, p_ref=0.0, theta_e=0.0, iq_limit=0.0)

    # -- requests --
    def enable(self, en: bool = True) -> None:
        self.enable_req = en

    def clear_faults(self) -> bool:
        self.faults = 0
        self.enable_req = False
        if self.state == FAULT:
            self._enter(IDLE)
            return True
        return False

    def set_cmd(self, cmd: Cmd) -> None:
        self.cmd = Cmd(**vars(cmd))

    def raise_fault(self, f: int) -> None:
        self.faults |= f

    # -- internals --
    def _enter(self, s: int) -> None:
        self.state, self.phase_tick = s, 0

    def _reset_loops(self) -> None:
        self.pi_d.reset(); self.pi_q.reset(); self.pi_vel.reset()
        self.iq_ref_hold = self.vel_ref_hold = self.vel_cmd_ramp = 0.0

    def _q(self) -> float:
        return self.enc.counts * (self.p["rad_per_count"] / self.p["ratio"]) + self.q_bias

    def _home_and_run(self, m: dict) -> None:
        p = self.p
        q_out = wrap_pi(m["enc_out_raw"] * (TWO_PI / p["out_enc_counts"]))
        self.enc.counts = m["enc_raw"]
        self.q_bias = q_out - self.enc.counts * (p["rad_per_count"] / p["ratio"])
        self._reset_loops()
        q = self._q()
        self.traj.reset(q)
        self.cmd.pos_target = q
        self._enter(RUN)

    def _faults(self, m: dict, step: int) -> int:
        p, t = self.p, self.t
        f = 0
        ic = -(t["ia"] + t["ib"])
        if max(abs(t["ia"]), abs(t["ib"]), abs(ic)) > p["overcurrent"]:
            f |= F_OVERCURRENT
        if m["vbus"] < p["vbus_min"]:
            f |= F_UNDERVOLT
        if m["vbus"] > p["vbus_max"]:
            f |= F_OVERVOLT
        if m["temp_c"] >= p["temp_trip"]:
            f |= F_OVERTEMP
        if (not m["enc_valid"]) or abs(step) > p["enc_max_step"]:
            f |= F_ENCODER
        return f

    def _iq_limit(self, temp: float) -> float:
        p = self.p
        k = clamp((p["temp_trip"] - temp) / (p["temp_trip"] - p["temp_derate_start"]), 0.0, 1.0)
        return p["iq_max"] * k

    def _current_loop(self, id_ref: float, iq_ref: float, we: float, vbus: float) -> tuple[float, float]:
        p, t = self.p, self.t
        vmax = p["vlimit_fraction"] * vbus / SQRT3
        ff_d = -we * p["l_phase"] * t["iq"]
        ff_q = we * (p["l_phase"] * t["id"] + p["lambda_pm"])
        vd = self.pi_d.step(id_ref - t["id"], ff_d, -vmax, vmax)
        qmax = math.sqrt(max(vmax * vmax - vd * vd, 0.0))
        vq = self.pi_q.step(iq_ref - t["iq"], ff_q, -qmax, qmax)
        vd, vq = limit_dq(vd, vq, vmax)
        t.update(id_ref=id_ref, iq_ref=iq_ref, vd=vd, vq=vq)
        return vd, vq

    def _outer(self, q: float, iq_lim: float) -> None:
        p, c = self.p, self.cmd
        n = p["ratio"]
        iq_ff = c.tau_ff / (n * p["kt"])
        if self.phase_tick % int(p["position_div"]) == 0:
            dt = p["ts"] * p["position_div"]
            if c.mode == POSITION:
                tgt = clamp(c.pos_target, p["q_min"], p["q_max"])
                self.traj.step(tgt, p["vmax_joint"], p["amax_joint"], dt)
                e = self.traj.p - q
                if abs(e) > p["following_error"]:
                    self.faults |= F_FOLLOWING
                vj = clamp(p["pos_kp"] * e + self.traj.v, -p["vmax_joint"], p["vmax_joint"])
                self.vel_ref_hold = vj * n
                self.vel_cmd_ramp = self.traj.v
            elif c.mode == VELOCITY:
                tgt = clamp(c.vel_target, -p["vmax_joint"], p["vmax_joint"])
                if (q >= p["q_max"] and tgt > 0) or (q <= p["q_min"] and tgt < 0):
                    tgt = 0.0
                dv = p["amax_joint"] * dt
                self.vel_cmd_ramp += clamp(tgt - self.vel_cmd_ramp, -dv, dv)
                self.vel_ref_hold = self.vel_cmd_ramp * n
                self.traj.reset(q)
                self.traj.v = self.vel_cmd_ramp
            else:
                self.traj.reset(q)
                self.vel_cmd_ramp = 0.0
        if self.phase_tick % int(p["velocity_div"]) == 0:
            if c.mode == TORQUE:
                self.pi_vel.reset()
                self.iq_ref_hold = clamp(c.tau_target / (n * p["kt"]) + iq_ff, -iq_lim, iq_lim)
            else:
                self.iq_ref_hold = self.pi_vel.step(self.vel_ref_hold - self.enc.w_est, iq_ff, -iq_lim, iq_lim)

    def step(self, m: dict) -> tuple[bool, list[float]]:
        p, t = self.p, self.t
        self.tick += 1
        t["ia"] = (m["adc_a"] - self.adc_off[0]) * p["amps_per_count"]
        t["ib"] = (m["adc_b"] - self.adc_off[1]) * p["amps_per_count"]
        step = self.enc.update(m["enc_raw"]) if m["enc_valid"] else 0
        self.faults |= self._faults(m, step)
        th_m = m["enc_raw"] * p["rad_per_count"]
        theta_e = wrap_pi(p["pole_pairs"] * th_m - self.theta_e_off)
        q = self._q()
        iq_lim = self._iq_limit(m["temp_c"])
        t.update(q=q, qd=self.enc.w_est / p["ratio"], theta_e=theta_e, iq_limit=iq_lim)
        if self.faults and self.state != FAULT:
            self._enter(FAULT); self._reset_loops()
        if (not self.enable_req) and self.state not in (FAULT, IDLE):
            self._enter(IDLE); self._reset_loops()
        pwm, duty = False, [0.5, 0.5, 0.5]
        s = self.state
        if s == IDLE:
            if self.enable_req and not self.faults:
                self.adc_sum = [0, 0]
                self._enter(CAL_ADC)
                return pwm, duty
        elif s == CAL_ADC:
            self.adc_sum[0] += m["adc_a"]; self.adc_sum[1] += m["adc_b"]
            if self.phase_tick + 1 >= p["adc_cal_samples"]:
                self.adc_off = [x / p["adc_cal_samples"] for x in self.adc_sum]
                self._reset_loops()
                if self.aligned:
                    self._home_and_run(m)
                else:
                    self._enter(ALIGN)
                return pwm, duty
        elif s == ALIGN:
            t["id"], t["iq"] = park(*clarke(t["ia"], t["ib"]), 0.0, 1.0)
            vd, vq = self._current_loop(p["align_current"], 0.0, 0.0, m["vbus"])
            duty = svpwm(*inv_park(vd, vq, 0.0, 1.0), m["vbus"])
            pwm = True
            if self.phase_tick + 1 >= p["align_ticks"]:
                self.theta_e_off = wrap_pi(p["pole_pairs"] * th_m)
                self.aligned = True
                self._home_and_run(m)
                return pwm, duty
        elif s == RUN:
            sn, cs = math.sin(theta_e), math.cos(theta_e)
            t["id"], t["iq"] = park(*clarke(t["ia"], t["ib"]), sn, cs)
            self._outer(q, iq_lim)
            if self.faults:
                self._enter(FAULT); self._reset_loops()
                self.phase_tick += 1
                return False, [0.5, 0.5, 0.5]
            we = p["pole_pairs"] * self.enc.w_est
            vd, vq = self._current_loop(0.0, self.iq_ref_hold, we, m["vbus"])
            th_out = theta_e + we * p["ts"] * p["angle_comp_ticks"]
            duty = svpwm(*inv_park(vd, vq, math.sin(th_out), math.cos(th_out)), m["vbus"])
            pwm = True
            t.update(vel_ref=self.vel_ref_hold, p_ref=self.traj.p)
        self.phase_tick += 1
        return pwm, duty
