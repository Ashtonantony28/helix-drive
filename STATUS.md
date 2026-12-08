# Status (2026-12-08)

| Milestone | State | Verify |
|---|---|---|
| M0 Skeleton (spec, generator, ADRs, CI) | done | `python3 tools/gen_params.py --check` |
| M1 Python twin | done | `pytest -q` (45 pass) |
| M2 C control library + back-to-back | done | `west twister -T firmware/tests -p native_sim/native/64` |
| M3 Zephyr app (threads, watchdogs, faults, shell) | done | Twister on 3 platforms, 135 / 135 |
| M4 HIL in QEMU | done | `python3 -m helixdrive.hil_suite` (16 / 16) |
| M5 Production extras (MISRA, coverage, timing, CTF, MCUboot) | done | `make -C ci analysis coverage`, `python3 -m helixdrive.timing`, `python3 -m helixdrive.trace_run` |
| M6 Simulink | done: real Simulink R2026b run 2026-12-08 (5/5 tests, MIL 4.99e-12 rad, Embedded Coder SIL 5.0e-9) | `runtests('matlab/tests')`, `back2back` in MATLAB Online |
| M7 Docs + media | done | README review |

## Needs a human
1. Helix Arm spec: record the STM32G474 for the joint board (ADR 0005).

## Not done, by design
- No STM32 peripheral drivers (TIM1, ADC trigger, FDCAN) and no execution on silicon: there is no hardware.
- MCUboot swap/revert is built and signature-verified but not executed (no STM32G4 emulator model).
