# 0004: HIL link protocol and lock-step

- Status: Accepted
- Date: 2026-12-02

## Context
The firmware must close the loop against a plant model without hardware, deterministically.

## Decision
- Firmware in QEMU talks to the Python plant over an emulated UART (QEMU `-serial tcp:`), frames = COBS(payload ||
  CRC-16/CCITT-FALSE) || 0x00, little-endian payloads (`frame.h`, `framing.py`).
- Lock-step: the host sends one SENSOR frame per current-loop tick (ADC counts, both encoders, Vbus, temperature);
  the firmware runs exactly one control step and replies with one ACTUATE frame (TIM1 compare values, state, faults,
  telemetry). Simulated time is the tick count; wall-clock speed does not change results.
- Host commands (enable/disable/clear/set-point/ping) use CMD frames and are acknowledged. The host heartbeat (PING
  every 50 ms wall) feeds the firmware's comms-timeout supervisor, which runs on kernel time.
- Fault-injection commands exist only with `CONFIG_HELIX_FAULT_INJECTION=y` (`hil.conf`).

## Consequences
On hardware, SENSOR comes from the ADC-complete ISR and CMD from FDCAN; the control thread and command handling are
unchanged. The UART link costs ~1.7 ms wall per tick in QEMU, so a 2 s scenario takes ~70 s.
