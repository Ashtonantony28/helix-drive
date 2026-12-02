# Helix Drive: model-based design + Zephyr RTOS firmware for the Helix Arm joint module

**Status:** Plan written and auto-approved 2026-12-02 (coordinator instruction: plan first, auto-approve, then build).
**Repo:** `Ashtonantony28/helix-drive` (public, to be created by the user; backups in `/mnt/project-files/helix-drive/` until then).

## 1. One line
The servo-drive firmware for one Helix Arm joint (BLDC + 1:20 cycloidal, module L / J2), built the way an
automotive or robotics firmware team would: the control law is designed in **Simulink** (model authored by
MATLAB scripts), verified against an **open Python twin** in CI, implemented as a portable C11 control library,
and run on **Zephyr RTOS** inside an emulated Cortex-M (QEMU) that is closed-loop against a plant model
(HIL-style, lock-stepped, deterministic). Production practices around it: CI, ztest/Twister unit tests,
back-to-back MIL/SIL/PIL testing, task + hardware watchdog, MCUboot signed images, MISRA-style static analysis,
coverage, CTF tracing and size/stack reports.

## 2. Why this project (portfolio angle)
Co-op postings for embedded/controls roles (automotive, robotics, aerospace) keep asking for the same three
things: Simulink/model-based design, an RTOS, and "production" firmware discipline (testing, CI, static
analysis, bootloaders, watchdogs). None of the existing projects cover Simulink or an RTOS:
neuroflight-fc and vla-arm firmware are bare-metal superloops. Helix Arm's M6 (joint firmware) is unbuilt, so
this project becomes the joint drive it will use, instead of a disconnected demo.

## 3. What runs where (cloud first)
| Piece | Where | Why |
|---|---|---|
| Zephyr firmware build, ztest/Twister, QEMU, HIL sim, static analysis, tracing, MCUboot build/sign | Cloud + GitHub Actions | All open source |
| Python twin of the Simulink model (plant + controller), test vectors, plots | Cloud + CI | Open fallback so the control logic is verified without a MATLAB licence |
| Simulink model build (`matlab/build_model.m` creates the `.slx`), MIL sims, Embedded Coder codegen, back-to-back vs the C library | **MATLAB Online** (browser, Queen's licence) or a school lab PC | Licensed; does not run in the cloud container. MATLAB Online runs on MathWorks' servers, so the 15 W laptop is only a browser |

## 4. Architecture
```
spec/drive.yaml  (single source of truth: motor, reducer, rates, gains, limits)
   |-- tools/gen_params.py --> matlab/drive_params.m , firmware/include/drive_params.h , python params
   |
   |-- model/ (Python twin)           matlab/ (Simulink, script-authored)
   |     plant: PMSM dq + reducer       build_model.m -> helix_drive.slx
   |     ctrl : FOC cascade (float32)   run_mil.m -> vectors/*.csv ; codegen.m (ert.tlc)
   |     --> vectors/*.csv  <== back-to-back ==>  same CSV schema
   |
   firmware/
     lib/drivectl/   portable C11: Clarke/Park, SVPWM, PI w/ anti-windup, cascade, limits, faults
     app/            Zephyr app: threads (ctrl, comms, supervisor, telemetry), state machine,
                     fault manager, task watchdog + HW watchdog, shell, HIL link (UART, COBS+CRC16)
     tests/          ztest suites (native_sim + qemu), back-to-back vs vectors
     boot/           MCUboot sysbuild config, signing keys (dev only)
   hil/              Python plant server, lock-steps QEMU over a socketed UART, scenarios + fault injection
```
**Target boards:** `mps2/an385` (Cortex-M3, QEMU, has a CMSDK watchdog Zephyr drives) for HIL runs;
`native_sim` for fast unit tests and CTF tracing; `nucleo_g431rb` (the STM32G431 the Helix plan picked)
for build, size and MCUboot images. Running on real STM32 silicon is out of scope (no hardware); stated in STATUS.

**Control:** current loop (d/q PI, decoupling feed-forward) at 20 kHz, velocity PI at 2 kHz, position P(+FF)
at 1 kHz, bandwidth targets: current >= 1.5 kHz, velocity ~150 Hz, position ~15 Hz (to be confirmed by M1
analysis). Average-value inverter model in the HIL loop (switching ripple is not modelled; stated).

**Motor parameters:** a catalogue 80-class gimbal BLDC sized for the Helix L module, every number cited.
Flagged provisional until Helix M2 fixes the module sizes; changing them is a spec edit, not a code edit.

## 5. Milestones
| # | Milestone | Deliverables | Verify |
|---|---|---|---|
| M0 | Skeleton | CLAUDE.md, spec, ADRs (0001 conventions, 0002 RTOS + targets, 0003 MBD flow), param generator, CI | `pytest -q` + `west build -b native_sim firmware/app` |
| M1 | Python twin | PMSM/reducer plant with analytic tests (RL step, mechanical time constant), tuned cascade, step/chirp vectors | `pytest -q tests/model` |
| M2 | C control library | drivectl lib + ztest; back-to-back vs Python vectors within float32 tolerance (ADR 0003) | `west twister -T firmware/tests -p native_sim` |
| M3 | Zephyr app | threads, state machine, fault manager, task + HW watchdog, shell; runs in QEMU | `west twister -T firmware -p mps2/an385 -p native_sim` |
| M4 | HIL-style sim | lock-stepped QEMU firmware vs plant: step, tracking, load disturbance; fault injection (encoder loss, over-current, comms loss -> watchdog reset) | `python -m hil.run --scenario all` |
| M5 | Production extras | MCUboot signed images (nucleo_g431rb sysbuild), cppcheck MISRA + clang-tidy gate, gcov coverage, CTF trace + timing report, size/stack report | `make -C ci analysis` + CI |
| M6 | Simulink | `build_model.m`, `run_mil.m`, `codegen.m`, `back2back.m`, MATLAB unit tests; run by the user in MATLAB Online | cloud: `pytest -q tests/matlab_static`; user: `runtests('matlab/tests')` |
| M7 | Docs + media | README with diagrams, HIL plots, trace screenshot, portfolio blurb, link from Helix Arm | README review |

## 6. Decisions (auto-approved recommendations)
| # | Decision | Choice |
|---|---|---|
| D1 | RTOS | **Zephyr** (v4.2): device tree, ztest/Twister, tracing, MCUboot integration, QEMU boards; FreeRTOS would need all of that hand-assembled |
| D2 | Emulator | **QEMU** via Zephyr's mps2 boards for closed-loop runs; Renode tried for STM32 only if time allows (not on the critical path) |
| D3 | Numerics | float32 (G431 has an FPU); back-to-back tolerance stated in ADR 0003, not bit-exact |
| D4 | Simulink authoring | Scripts only (`.slx` is generated, never hand-edited or committed as the source) |
| D5 | Open fallback | Python (numpy/scipy) twin with the same block structure and CSV schema |
| D6 | Repo | New public repo `helix-drive`; Helix Arm M6 consumes it later |

## 7. Risks
- MATLAB scripts can't be run here: mitigated by static checks in CI (API allow-list, `mlint`-style parse with
  a Python MATLAB parser where possible) and a short user checklist; first real run may need a fix round.
- QEMU timing is not real time: HIL is lock-stepped (simulated time), so timing claims come from the cycle/size
  reports and tracing, not wall clock.
- MCUboot swap cannot be exercised on mps2 in QEMU: images are built and signed in CI; boot test marked unverified unless Renode works.

## 8. As built (2026-12-02)
Differences from the plan above, each recorded where it was decided:
- HIL board is `mps2/an521/cpu0` (M33, CMSDK watchdog) rather than an385; timing and FPU tests on
  `mps3/corstone300/an547` (ADR 0002).
- Bandwidths lowered after the twin showed encoder-quantisation hunting: velocity 40 Hz, position 6 Hz, PLL 150 Hz
  (spec/drive.yaml, docs/control.md).
- OTA target moved from STM32G431 to STM32G474: the image does not fit two G431 slots (ADR 0005).
- M6 cloud verification is Octave, not a static pytest: the `.m` controller and plant run against the vectors, the
  diagram is emulated block by block, and `build_model.m` is dry-run against a strict mock Simulink API.
- HIL lives in `helixdrive/` (`hil.py`, `hil_suite.py`) instead of a separate `hil/` package.
