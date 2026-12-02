"""Spec -> derived constants. Tolerances stated per test."""
import math
import subprocess
import sys

from helixdrive.params import ROOT, derive, load_spec


def test_kt_matches_datasheet_bench_point():
    # Kt from Kv (amplitude-invariant dq) vs the T-Motor/LIGPOWER 100% bench row (4.19 N*m at 45.68 A).
    # The bench point includes magnetic saturation and friction, so agreement within 15% is the claim.
    s = load_spec()
    d = derive(s)
    tq, amps = s["motor"]["torque_check_nm_at_a"]
    assert abs(d["kt"] - tq / amps) / (tq / amps) < 0.15
    assert math.isclose(d["kt"], 8.27 / s["motor"]["kv_rpm_per_v"], rel_tol=2e-3)  # SI rule of thumb


def test_current_pi_cancels_rl_pole():
    d = derive()
    assert math.isclose(d["cur_ki"] / d["cur_kp"], d["r_phase"] / d["l_phase"], rel_tol=1e-12)


def test_iq_max_within_module_peak():
    s = load_spec()
    d = derive(s)
    tau = d["iq_max"] * d["kt"] * d["ratio"] * d["eff"]
    assert tau < s["load"]["peak_torque_nm"]
    assert d["iq_max"] < d["overcurrent"] < s["motor"]["i_peak_a"]


def test_loop_separation():
    # each outer loop at least 5x slower than the one inside it, and inside its sample-rate budget
    c = load_spec()["control"]
    r = load_spec()["rates"]
    assert c["current_bw_hz"] >= 5 * c["velocity_bw_hz"]
    assert c["velocity_bw_hz"] >= 5 * c["position_bw_hz"]
    assert c["current_bw_hz"] <= r["f_current_hz"] / 10


def test_generated_files_fresh():
    rc = subprocess.run([sys.executable, str(ROOT / "tools/gen_params.py"), "--check"])
    assert rc.returncode == 0


def test_vectors_fresh():
    rc = subprocess.run([sys.executable, "-m", "helixdrive.vectors", "--check"], cwd=ROOT)
    assert rc.returncode == 0
