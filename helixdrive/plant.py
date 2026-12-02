"""Joint plant: surface-PM motor in the rotor dq frame, rigid 1:N reducer, J2 link with gravity, friction,
first-order winding thermal model, average-value inverter, and the sensor front end (ADC, two encoders).

Float64, RK4 with `substeps` per current-loop tick. Same equations as matlab/plant/plant_deriv.m.
Assumptions (stated in docs/control.md): Ld = Lq, no saturation, no cogging, no switching ripple (average
inverter), rigid reducer (no backlash or compliance), efficiency folded into the friction terms.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .params import derive, load_spec

SQRT3 = math.sqrt(3.0)


@dataclass
class PlantState:
    i_d: float = 0.0
    i_q: float = 0.0
    w: float = 0.0        # motor rad/s
    th: float = 0.0       # motor rad (multi-turn), q = th / N
    temp: float = 25.0


@dataclass
class Plant:
    q0: float = -math.pi / 2
    seed: int = 0
    p: dict = field(default_factory=derive)
    pm: dict = field(default_factory=lambda: load_spec()["plant_model"])
    tau_ext: float = 0.0              # extra joint-side disturbance torque (N*m), scenarios set it
    gravity: bool = True

    def __post_init__(self) -> None:
        self.x = PlantState(th=self.q0 * self.p["ratio"], temp=self.pm["ambient_c"])
        self.rng = np.random.default_rng(self.seed)
        self.duty = (0.5, 0.5, 0.5)
        self.pwm_en = False
        self.vbus = self.p["vbus_nom"]

    # ---- dynamics -------------------------------------------------------------------------------------
    def v_dq(self, th: float) -> tuple[float, float]:
        da, db, dc = self.duty
        va, vb, vc = (x * self.vbus for x in (da, db, dc))
        vn = (va + vb + vc) / 3.0
        va, vb = va - vn, vb - vn
        al, be = va, (va + 2.0 * vb) / SQRT3
        the = self.p["pole_pairs"] * th
        s, c = math.sin(the), math.cos(the)
        return al * c + be * s, be * c - al * s

    def deriv(self, x: np.ndarray) -> np.ndarray:
        p, pm = self.p, self.pm
        i_d, i_q, w, th, temp = x
        n = p["ratio"]
        pp = p["pole_pairs"]
        we = pp * w
        q, qd = th / n, w / n
        if self.pwm_en:
            vd, vq = self.v_dq(th)
            did = (vd - p["r_phase"] * i_d + we * p["l_phase"] * i_q) / p["l_phase"]
            diq = (vq - p["r_phase"] * i_q - we * p["l_phase"] * i_d - we * p["lambda_pm"]) / p["l_phase"]
        else:
            did = diq = 0.0      # bridge off: phases float, currents held at zero (|EMF| < Vbus)
        te = 1.5 * pp * p["lambda_pm"] * i_q
        tau_g = p["mgl"] * math.cos(q) if self.gravity else 0.0   # ADR 0001: +q pitches down
        tau_f = p["coulomb_out"] * math.tanh(qd / pm["coulomb_smoothing_rad_s"]) + p["viscous_out"] * qd
        dw = (te - p["b_motor"] * w + (tau_g + self.tau_ext - tau_f) / n) / p["j_tot"]
        ploss = 1.5 * p["r_phase"] * (i_d * i_d + i_q * i_q)
        dtemp = (ploss - (temp - pm["ambient_c"]) / pm["thermal_rth_k_per_w"]) / pm["thermal_cth_j_per_k"]
        return np.array([did, diq, dw, w, dtemp])

    def step(self, dt: float) -> None:
        x = np.array([self.x.i_d, self.x.i_q, self.x.w, self.x.th, self.x.temp])
        if not self.pwm_en:
            x[0] = x[1] = 0.0
        h = dt / self.pm["substeps"]
        for _ in range(int(self.pm["substeps"])):
            k1 = self.deriv(x)
            k2 = self.deriv(x + 0.5 * h * k1)
            k3 = self.deriv(x + 0.5 * h * k2)
            k4 = self.deriv(x + h * k3)
            x = x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        self.x = PlantState(*x.tolist())

    def apply(self, pwm_en: bool, duty: tuple[float, float, float]) -> None:
        self.pwm_en = bool(pwm_en)
        self.duty = tuple(duty) if pwm_en else (0.5, 0.5, 0.5)

    # ---- sensors --------------------------------------------------------------------------------------
    def phase_currents(self) -> tuple[float, float, float]:
        the = self.p["pole_pairs"] * self.x.th
        s, c = math.sin(the), math.cos(the)
        al = self.x.i_d * c - self.x.i_q * s
        be = self.x.i_d * s + self.x.i_q * c
        ia = al
        ib = -0.5 * al + 0.5 * SQRT3 * be
        return ia, ib, -ia - ib

    def sense(self) -> dict:
        p, pm = self.p, self.pm
        ia, ib, _ = self.phase_currents()
        noise = pm["adc_noise_counts"]
        def adc(i: float, off: float) -> int:
            n = self.rng.normal(0.0, noise) if noise > 0 else 0.0
            v = i / p["amps_per_count"] + p["adc_mid"] + off + n
            return int(min(max(math.floor(v + 0.5), 0), 2 * p["adc_mid"] - 1))
        two_pi = 2.0 * math.pi
        th_enc = (self.x.th + pm["enc_mount_offset_rad"]) % two_pi
        enc = int(math.floor(th_enc / two_pi * p["enc_counts"])) % int(p["enc_counts"])
        q = self.x.th / p["ratio"]
        enc_out = int(math.floor((q % two_pi) / two_pi * p["out_enc_counts"])) % int(p["out_enc_counts"])
        return {
            "adc_a": adc(ia, pm["adc_offset_counts"][0]),
            "adc_b": adc(ib, pm["adc_offset_counts"][1]),
            "enc_raw": enc,
            "enc_out_raw": enc_out,
            "enc_valid": True,
            "vbus": self.vbus,
            "temp_c": self.x.temp,
        }

    @property
    def q(self) -> float:
        return self.x.th / self.p["ratio"]
