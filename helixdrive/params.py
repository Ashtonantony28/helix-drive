"""Load spec/drive.yaml and derive every controller constant from it (ADR 0003).

The derived dict is the only thing the generators (C header, MATLAB params) and the Python twin read,
so the three cannot disagree. Derivations:

* Torque constant (amplitude-invariant dq, ADR 0001): lambda_pm * pp = Ke_ll_peak / sqrt(3),
  Ke_ll_peak = 60 / (2*pi*Kv); Kt = 1.5 * pp * lambda_pm.
* Current PI (zero cancels the RL pole): Kp = L*wc, Ki = R*wc  (open loop = wc/s).
* Velocity PI: Kp = J_tot*wv/Kt [A/(rad/s)], Ki = Kp*wv*ki_ratio.
* Position P: Kp = wp [1/s] (joint side), plus velocity feed-forward from the trajectory.
* Encoder PLL: critically damped, kp = 2*w, ki = w^2.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "spec" / "drive.yaml"


def load_spec(path: Path = SPEC) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def derive(spec: dict[str, Any] | None = None) -> dict[str, float]:
    s = spec or load_spec()
    m, r, ld, pw, se, ra, c, fl = (s[k] for k in
                                    ("motor", "reducer", "load", "power", "sensors", "rates", "control", "faults"))
    two_pi = 2.0 * math.pi
    pp = int(m["pole_pairs"])
    ke_ll = 60.0 / (two_pi * m["kv_rpm_per_v"])          # V*s/rad, line-line peak
    lam = ke_ll / math.sqrt(3.0) / pp                      # Wb, per pole pair
    kt = 1.5 * pp * lam                                    # N*m/A
    n = r["ratio"]
    j_tot = m["j_rotor_kgm2"] + ld["j_out_kgm2"] / (n * n)  # motor side
    ts = 1.0 / ra["f_current_hz"]
    wc = two_pi * c["current_bw_hz"]
    wv = two_pi * c["velocity_bw_hz"]
    wp = two_pi * c["position_bw_hz"]
    wpll = two_pi * c["pll_bw_hz"]
    enc_counts = 1 << se["encoder_bits"]
    adc_counts = 1 << se["adc_bits"]
    d = {
        "pole_pairs": float(pp),
        "r_phase": m["r_phase_ohm"],
        "l_phase": m["l_phase_h"],
        "lambda_pm": lam,
        "kt": kt,
        "j_rotor": m["j_rotor_kgm2"],
        "b_motor": m["b_viscous_nms"],
        "ratio": n,
        "eff": r["efficiency"],
        "coulomb_out": r["coulomb_out_nm"],
        "viscous_out": r["viscous_out_nms"],
        "j_out": ld["j_out_kgm2"],
        "mgl": ld["mgl_nm"],
        "j_tot": j_tot,
        "q_min": ld["q_limits_rad"][0],
        "q_max": ld["q_limits_rad"][1],
        "vmax_joint": ld["vmax_rad_s"],
        "amax_joint": ld["amax_rad_s2"],
        "vbus_nom": pw["vbus_v"],
        "vbus_min": pw["vbus_min_v"],
        "vbus_max": pw["vbus_max_v"],
        "enc_counts": float(enc_counts),
        "rad_per_count": two_pi / enc_counts,
        "adc_mid": float(adc_counts // 2),
        "amps_per_count": se["adc_amps_full_scale"] / adc_counts,
        "temp_derate_start": se["temp_derate_start_c"],
        "temp_trip": se["temp_trip_c"],
        "ts": ts,
        "pwm_period_ticks": float(s["mcu"]["pwm_period_ticks"]),
        "sysclk_hz": float(s["mcu"]["sysclk_hz"]),
        "f_current": float(ra["f_current_hz"]),
        "velocity_div": float(ra["velocity_div"]),
        "position_div": float(ra["position_div"]),
        "cur_kp": m["l_phase_h"] * wc,
        "cur_ki": m["r_phase_ohm"] * wc,
        "vel_kp": j_tot * wv / kt,
        "vel_ki": j_tot * wv / kt * wv * c["velocity_ki_ratio"],
        "pos_kp": wp,
        "pll_kp": 2.0 * wpll,
        "pll_ki": wpll * wpll,
        "vlimit_fraction": c["vlimit_fraction"],
        "iq_max": c["iq_max_a"],
        "align_current": c["align_current_a"],
        "align_ticks": float(round(c["align_time_s"] * ra["f_current_hz"])),
        "adc_cal_samples": float(c["adc_cal_samples"]),
        "angle_comp_ticks": c["angle_comp_ticks"],
        "out_enc_counts": float(1 << se["out_encoder_bits"]),
        "overcurrent": fl["overcurrent_a"],
        "following_error": fl["following_error_rad"],
        "enc_max_step": float(fl["encoder_max_step_counts"]),
        "comms_timeout_ms": float(fl["comms_timeout_ms"]),
        "task_wdt_ms": float(fl["task_wdt_ms"]),
    }
    return d


# Which derived values are integers in C (emitted as unsigned literals).
INT_KEYS = {"pole_pairs", "pwm_period_ticks", "sysclk_hz", "enc_counts", "velocity_div", "position_div", "align_ticks",
            "adc_cal_samples", "out_enc_counts", "enc_max_step", "comms_timeout_ms", "task_wdt_ms"}
