# Helix Drive

Servo-drive firmware for one joint of the [Helix Arm](https://github.com/Ashtonantony28/helix-arm) (BLDC motor +
1:20 reducer, shoulder joint J2), built the way an automotive or robotics firmware team builds a drive:

- the control law is **designed in Simulink** (the model is authored by MATLAB scripts, never by hand) and checked
  against an **open Python twin** on every commit;
- it is implemented once as a **portable C11 control library** (`drivectl`) and run on **Zephyr RTOS** inside an
  emulated Cortex-M (QEMU), **closed-loop against a physics model of the joint** (HIL-style, lock-stepped,
  deterministic);
- around it sit the production practices: ztest/Twister unit tests, back-to-back MIL/SIL/HIL testing, task +
  hardware watchdog, fault manager, **MCUboot signed images**, MISRA-style static analysis, coverage gates,
  CTF tracing and a timing budget.

There is no physical drive. Everything below is simulated or emulated, and every number says which.

```
spec/drive.yaml ─ tools/gen_params.py ─┬─ firmware/lib/drivectl/include/drivectl/drive_params.h   (C, float32)
 (motor, reducer, rates,               ├─ helixdrive/params.py                                    (Python, float64)
  bandwidths, limits, faults)          └─ matlab/drive_params.m, matlab/plant/plant_params.m      (MATLAB / Simulink)

           Python twin                  C library (drivectl)              Simulink (matlab/)
   helixdrive/ref_ctrl.py  ◄──b2b──►  firmware/lib/drivectl  ◄──b2b──►  ctrl/drivectl_step.m in a MATLAB Function
   helixdrive/plant.py                     │                             block; build_model.m → helix_drive.slx
           │                               ▼                             codegen.m → Embedded Coder C (SIL b2b)
           │                    Zephyr app (firmware/app)
           │                  ctrl / comms / supervisor threads
           │                  task WDT → HW WDT, faults, shell, CTF
           │                               │  UART: COBS + CRC-16 frames
           └──────── lock-step, one frame per 50 µs tick ──────── QEMU (mps2/an521, Cortex-M33)
```

## Results

| Check | Result | Command |
|---|---|---|
| Python twin + generators | 45 / 45 tests | `pytest -q` |
| Zephyr unit + back-to-back tests (native_sim, QEMU M33, QEMU M55) | 135 / 135 test cases | `west twister -T firmware/tests -p native_sim/native/64 -p mps2/an521/cpu0 -p mps3/corstone300/an547` |
| HIL: firmware in QEMU vs Python plant | 16 / 16 checks; step tracks host SIL within **5.4e-6 rad** | `python3 -m helixdrive.hil_suite` |
| Fault handling in HIL | encoder loss, comms loss, control-thread hang → **task watchdog reset** with breadcrumb, re-calibration, re-homing | `python3 -m helixdrive.hil_suite --only faults` |
| MISRA C:2012 (cppcheck addon) + clang-tidy + `-Wall -Wextra -Werror` | clean; 4 documented deviations | `make -C ci analysis` |
| Coverage of `drivectl` + frame codec | 97.5 % lines, 100 % functions, 86.4 % branches (gate 95 / 80) | `make -C ci coverage` |
| Control-step timing | max 1480 instructions → **~12 µs est.** on a 170 MHz M4F = 24 % of the 50 µs tick (estimate from QEMU `-icount`) | `python3 -m helixdrive.timing` |
| CTF trace of the HIL image | 278 k events decoded; one `ctrl` slice per tick (8000 / 8000), ctrl 15.8 % CPU in QEMU | `python3 -m helixdrive.trace_run` |
| MCUboot image for STM32G474 | app 51.6 KB + MCUboot 31.2 KB, ECDSA-P256 signed, swap-using-move; `imgtool verify` passes | see [docs/firmware.md](docs/firmware.md#bootloader-and-ota) |
| MATLAB port of the controller (Octave in CI) | b2b vectors worst 5e-9; closed loop 5e-12 rad vs Python | `octave --eval "cd matlab/tests; test_b2b_vectors; test_mil_closed_loop"` |
| Simulink diagram (emulated block-by-block in Octave) | 5e-12 rad vs Python; authoring dry run against a strict mock API | `... test_model_blocks; test_build_model_dryrun` |
| Simulink model in real Simulink (R2026b, MATLAB Online) | `helix_drive.slx` built by script and simulated: **4.99e-12 rad** vs Python twin, identical state sequence; 5 / 5 MATLAB tests | `runtests('matlab/tests')`, `run_mil` |
| Embedded Coder | `ert.tlc` for ARM Cortex-M: 790-line `helix_drive_ctrl.c`; back-to-back on 9000 ticks, **Normal and SIL both worst 5.0e-9**, same states and PWM | `codegen`, `back2back` |

Step response, firmware in QEMU vs the same C library on the host (left), and a 10 N·m load step at the joint (right):

<p><img src="docs/img/step_hil_vs_sil.png" width="49%"> <img src="docs/img/disturbance_hil_vs_sil.png" width="49%"></p>

Thread timeline decoded from the firmware's CTF trace (ctrl runs once per 50 µs tick, supervisor and comms fill gaps):

<img src="docs/img/trace_timeline.png" width="100%">

## What runs where

| Piece | Where | Why |
|---|---|---|
| Firmware build, Twister, QEMU HIL, analysis, coverage, tracing, MCUboot build + sign | Cloud container and GitHub Actions | All open source |
| Python twin, vectors, plots; MATLAB `.m` port under Octave | Cloud and CI | Verifies the control logic without a MATLAB licence |
| Building and simulating `helix_drive.slx`, Embedded Coder codegen, SIL back-to-back (last run 2026-12-08, R2026b) | **MATLAB Online** (Queen's licence) | Simulink is licensed and does not run in the container. MATLAB Online runs on MathWorks servers, so a laptop only needs a browser. Steps: [matlab/README.md](matlab/README.md) |

## Repository layout

| Path | What |
|---|---|
| `spec/drive.yaml` | Single source of truth: motor (T-Motor MN8014 class), reducer, link, rates, bandwidths, limits, faults |
| `tools/gen_params.py` | Generates the C header, Python params and MATLAB params from the spec (`--check` in CI) |
| `helixdrive/` | Python twin (plant, reference controller), ctypes SIL, HIL driver, scenarios, timing, trace runner |
| `firmware/lib/drivectl/` | C11 control library: Clarke/Park, SVPWM, PI with anti-windup, PLL encoder observer, trajectory, state machine, faults |
| `firmware/app/` | Zephyr application: threads, supervisor, watchdogs, HIL link, shell, board overlays, Kconfig fragments |
| `firmware/tests/` | ztest suites: library unit tests, back-to-back vs vectors, frame codec |
| `matlab/` | Simulink model builder, MATLAB port, MIL/codegen/back-to-back scripts, tests (Octave-compatible where possible) |
| `vectors/` | Committed reference vectors (generated by `python3 -m helixdrive.vectors`, `--check` in CI) |
| `ci/` | Analysis, coverage and MISRA configuration, documented deviations |
| `docs/` | [control.md](docs/control.md), [firmware.md](docs/firmware.md), [PLAN.md](docs/PLAN.md), ADRs 0001–0005 |

## Running it

```bash
# Python side
pip install numpy pyyaml matplotlib pytest   # plus cmake + ninja for the ctypes SIL build
pytest -q
python3 tools/gen_params.py --check && python3 -m helixdrive.vectors --check

# Firmware (Zephyr 4.2 workspace with ZEPHYR_BASE set, Zephyr SDK 0.17.x)
west build -b mps2/an521/cpu0 firmware/app -d build/an521 -- -DEXTRA_CONF_FILE="debug.conf;hil.conf"
west twister -T firmware/tests -p native_sim/native/64 -p mps2/an521/cpu0 -p mps3/corstone300/an547

# HIL (QEMU from the Zephyr SDK)
export HELIX_QEMU=$ZEPHYR_SDK/sysroots/x86_64-pokysdk-linux/usr/bin/qemu-system-arm
python3 -m helixdrive.hil_suite          # report in build/hil/report.json

# Static analysis and coverage
make -C ci analysis coverage
```

## Honest limitations

- No hardware: the STM32 peripherals (TIM1 PWM, ADC triggering, FDCAN) are behind a thin HAL that the HIL link stands
  in for. Timing on the real M4F is an estimate from instruction counts.
- The plant is an average-value model: no PWM ripple, no magnetic saturation, no cogging, rigid reducer.
- Motor numbers are from the T-Motor datasheet where marked `[DS]` and estimated where marked `[EST]` in the spec.
- The Simulink checks run in MATLAB Online, not in CI (licence); CI runs the Octave stand-ins on every commit.
- The STM32G431 the Helix Arm plan picked is too small for two MCUboot slots of this image (ADR 0005), so the OTA
  build targets the pin-compatible STM32G474.

## Conventions

See [CLAUDE.md](CLAUDE.md): every change ships with a Verify command, the spec is the only place a number lives,
three implementations stay back-to-back within ADR 0003 tolerances, ADRs are immutable once accepted.
