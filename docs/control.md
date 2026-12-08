# Control design

All numbers below come from `spec/drive.yaml` through `tools/gen_params.py`; nothing is typed twice. Frames, signs and
units follow ADR 0001; the model-based flow and back-to-back tolerances follow ADR 0003.

## Plant (helixdrive/plant.py, matlab/plant/plant_deriv.m)

State `x = [i_d, i_q, ω_m, θ_m, T_winding]` on the motor side.

- Surface-PM motor in the rotor dq frame (L_d = L_q = 80 µH, R = 0.1 Ω, 20 pole pairs, λ from K_v = 100 rpm/V),
  torque `T_e = 1.5 · p · λ · i_q` (K_t ≈ 0.083 N·m/A).
- Average-value inverter: duties → phase voltages with the neutral removed, so SVPWM headroom is modelled but PWM
  ripple is not. Bridge off = currents held at zero (phases float).
- Rigid 1:20 reducer, J2 link with gravity `mgl · cos q`, Coulomb friction smoothed by `tanh`, viscous friction,
  reflected inertia `J_tot = J_rotor + J_out / N²`.
- First-order winding thermal model (R_th 1.5 K/W, C_th 200 J/K) feeding the derating and trip logic.
- Sensor front end: two 12-bit phase-current ADCs with offsets, a 14-bit motor encoder and a 14-bit output encoder
  mounted at an unknown offset (found by homing), bus voltage and temperature.
- Integration: RK4 with 4 substeps per 50 µs tick, float64. The Simulink model uses ode4 at Ts/4, the same scheme.

Assumptions: no magnetic saturation, no cogging, no backlash or compliance, efficiency folded into friction.
Analytic reference tests (`tests/test_plant.py`): locked-rotor RL step against `1 − e^(−tR/L)`, free-spin
mechanical time constant, gravity equilibrium, energy balance of the thermal model.

## Controller (firmware/lib/drivectl, helixdrive/ref_ctrl.py, matlab/ctrl/drivectl_step.m)

```
          position (1 kHz)              velocity (2 kHz)              current (20 kHz)
q_cmd ─► trajectory ─► P + v_ff ─► PI (anti-windup) ─► i_q,ref ─► dq PI + decoupling ─► SVPWM ─► bridge
            ▲  vmax, amax        ▲ ω from PLL            ▲ derating, i_q,max      ▲ i_a, i_b → Clarke/Park
            └─ joint limits      └─ encoder PLL observer └─ thermal                └─ θ_e from encoder
```

| Loop | Rate | Design | Gains (derived) |
|---|---|---|---|
| Current d/q | 20 kHz | Pole-zero cancellation at 1500 Hz: `kp = L·ω_c`, `ki = R·ω_c`; back-EMF and cross-coupling feed-forward; voltage limited to 95 % of the SVPWM hexagon's circle | kp 0.754 V/A, ki 942 V/(A·s) |
| Velocity | 2 kHz | PI on reflected inertia at 40 Hz: `kp = J_tot·ω_v/K_t`, zero at `ω_v/4`; clamping anti-windup | kp 5.47 A·s/rad, ki 344 A/rad |
| Position | 1 kHz | P at 6 Hz plus trajectory velocity feed-forward | kp 37.7 1/s |
| Encoder PLL | 20 kHz | Type-2 PLL at 150 Hz in residual-count form (float32-safe) | kp 1885, ki 8.9e5 |

The **exact discrete** current-loop response (RL + PI + one-tick PWM delay) is the reference for the bandwidth test,
rather than the continuous approximation. Bandwidths were lowered from the plan (velocity 150 → 40 Hz, PLL 400 →
150 Hz, position 15 → 6 Hz) after the twin showed velocity hunting from 14-bit encoder quantisation; that is a
spec change, recorded in the spec comments.

**Trajectory generator.** Trapezoidal profile with a discrete braking curve
`v_brake = Δv · (sqrt(0.25 + 2|e| / (Δv·dt)) − 0.5)`, `Δv = a_max·dt`, which reaches the target without overshoot
on the sampled grid (a continuous `sqrt(2·a·e)` curve overshoots by one step).

**State machine.**

```
IDLE ──enable──► CAL_ADC (256 samples, current offsets) ──► ALIGN (8 A on d for 0.3 s, zero encoder)
  ▲                                                          │
  └──disable / clear── FAULT ◄──any fault bit── RUN ◄─homing (q_bias from output encoder)─┘
```

A re-enable after a fault clear skips alignment if the encoder never lost track. Faults: over-current (40 A),
under/over-voltage, over-temperature (trip 100 °C, derate from 80 °C), encoder step > 400 counts or invalid,
following error > 0.3 rad, comms timeout (200 ms), internal.

## Back-to-back (ADR 0003)

| Pair | Where | Tolerance | Observed |
|---|---|---|---|
| C (float32) vs Python (float64), open loop per tick | ztest `helix.b2b` | same state + PWM; duty 5e-3; i_q,ref 0.02 A | pass |
| C vs Python closed loop | `tests/test_b2b.py` (ctypes SIL) | 1e-4 rad + 1 output-encoder count | pass |
| MATLAB port vs vectors | Octave `test_b2b_vectors` | 1e-6 | 5e-9 |
| MATLAB closed loop vs Python | Octave `test_mil_closed_loop` | 1e-9 rad | 5e-12 rad |
| Simulink diagram (emulated) vs Python | Octave `test_model_blocks` | 1e-9 rad | 5e-12 rad |
| Simulink `.slx` vs Python | MATLAB `run_mil` (R2026b) | 1e-6 rad | 4.99e-12 rad |
| Embedded Coder SIL vs vectors | MATLAB `back2back` | 1e-6, same states | 5.0e-9 |
| Firmware in QEMU vs host SIL | `hil_suite` | 1e-3 rad | 5.4e-6 rad |
