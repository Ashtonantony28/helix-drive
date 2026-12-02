# 0002: Zephyr RTOS and the emulated targets

- Status: Accepted
- Date: 2026-12-02

## Context
The project must demonstrate RTOS and production firmware practice entirely in the cloud (no hardware). Helix Arm
picks an STM32G431 (Cortex-M4F, 170 MHz) for the joint driver.

## Decision
- **Zephyr v4.2** (not FreeRTOS): device tree, ztest + Twister, task watchdog, tracing, shell and MCUboot sysbuild
  come integrated and are what an industrial Zephyr team would use.
- Targets:
  - `mps2/an521/cpu0` (Cortex-M33, QEMU) for the HIL runs: it has a CMSDK hardware watchdog that Zephyr drives, so the
    whole watchdog chain (task watchdog with hardware fallback) is exercised. Zephyr builds it soft-float.
  - `mps3/corstone300/an547` (Cortex-M55 with FPU, QEMU) for unit tests and instruction-count timing with hardware
    floating point, the closest QEMU stand-in for the M4F.
  - `native_sim/native/64` for fast unit tests, coverage and sanitizers.
  - `nucleo_g431rb` (the real MCU family) for build, size report and the MCUboot image. Not executed (no hardware).
- Threads: `ctrl` (cooperative, one step per sensor sample), `comms` (host commands), `supervisor` (comms timeout,
  task watchdog), shell. All shared drive state behind one spinlock.

## Consequences
Timing claims come from QEMU instruction counts (`-icount`) and are labelled estimates. Peripheral register code for
the STM32 (TIM1, ADC, FDCAN) is not written yet: the HIL link stands in for ADC-complete events and CAN commands.
