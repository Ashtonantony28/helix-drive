# Status (2026-12-02)

| Milestone | State | Verify |
|---|---|---|
| M0 Skeleton (spec, generator, ADRs, CI) | done | `python3 tools/gen_params.py --check` |
| M1 Python twin | done | `pytest -q` (45 pass) |
| M2 C control library + back-to-back | done | `west twister -T firmware/tests -p native_sim/native/64` |
| M3 Zephyr app (threads, watchdogs, faults, shell) | done | Twister on 3 platforms, 135 / 135 |
| M4 HIL in QEMU | done | `python3 -m helixdrive.hil_suite` (16 / 16) |
| M5 Production extras (MISRA, coverage, timing, CTF, MCUboot) | done | `make -C ci analysis coverage`, `python3 -m helixdrive.timing`, `python3 -m helixdrive.trace_run` |
| M6 Simulink | scripts done, Octave stand-ins pass; **real Simulink run pending (MATLAB Online)** | `runtests('matlab/tests')` in MATLAB; Octave line in matlab/README.md |
| M7 Docs + media | done | README review |

## Needs a human
1. Run `matlab/README.md` in MATLAB Online and report the printed lines (Simulink build/sim, codegen, SIL b2b).
2. Helix Arm spec: record the STM32G474 for the joint board (ADR 0005).

## Not done, by design
- No STM32 peripheral drivers (TIM1, ADC trigger, FDCAN) and no execution on silicon: there is no hardware.
- MCUboot swap/revert is built and signature-verified but not executed (no STM32G4 emulator model).
