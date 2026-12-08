# Firmware

Zephyr v4.2 application (`firmware/app`) around the portable control library (`firmware/lib/drivectl`). Targets and
the choice of Zephyr: ADR 0002. HIL link: ADR 0004. Flash layout and OTA: ADR 0005.

## Threads

| Thread | Priority | Period | Job |
|---|---|---|---|
| `ctrl` | cooperative (highest) | one step per sensor sample (20 kHz) | `dc_drive_step()`, PWM out, cycle statistics; feeds its task-watchdog channel |
| `comms` | preemptive | event driven | host commands (enable, set-point, clear, ping, report), telemetry, fault injection in HIL builds |
| `supervisor` | preemptive | 50 ms | comms timeout → `DC_F_COMMS`, task-watchdog channel, MCUboot image confirmation |
| shell, logging | low | — | debug builds only |

Shared drive state sits behind one spinlock; `ctrl` holds it only for the step itself. On the real board the
`ctrl` thread is released by the ADC-complete interrupt; in HIL the sensor frame from the host plays that role,
which is why the step count and the trace show exactly one `ctrl` slice per tick.

## Watchdogs and fatal errors

- Every thread owns a **task-watchdog** channel (Zephyr `task_wdt`); the control channel is 500 ms.
- The task watchdog has a **hardware fallback** (CMSDK watchdog on the an521, IWDG on the STM32): if the task
  watchdog's own callback cannot run, the hardware resets the core 50 ms later.
- The expiry callback writes a **breadcrumb** to a `.noinit` RAM section (reason, channel, boot count) and reboots;
  the next boot logs it. `k_sys_fatal_error_handler` does the same for faults, so nothing halts with the bridge in an
  unknown state. The HIL suite proves the chain by injecting a control-thread hang and checking that the firmware
  comes back with `reason=1, boot#2`, re-calibrates and re-homes.

## Configuration

| Fragment | Adds |
|---|---|
| `prj.conf` | release base: watchdog chain, logging (deferred), stack protection |
| `debug.conf` | shell (incl. kernel commands), thread analyzer, assertions |
| `hil.conf` | HIL link on UART1, fault-injection commands (`CONFIG_HELIX_FAULT_INJECTION`, default off) |
| `trace.conf` | CTF tracing on UART0 |
| `release.conf` | size optimisation, warnings-only logging |
| `mcuboot.conf` | image manager, flash map, stream flash, delayed image confirmation |

A plain `west build` gives the release configuration (features default off).

## HIL link

COBS-framed messages with CRC-16/CCITT-FALSE over an emulated UART. The host (`helixdrive/hil.py`) launches QEMU,
sends one sensor frame per tick, waits for the PWM frame, steps the plant and repeats, so the run is deterministic and
independent of host speed (about 1.7 ms of wall time per 50 µs tick). Heartbeats are sent on wall-clock time so a
slow host does not trip the comms fault.

## Static analysis, tests and coverage

- `make -C ci analysis`: cppcheck MISRA addon on the library and the frame codec (deviations D1–D4 in
  `ci/misra-deviations.md`), cppcheck general checks and clang-tidy on the Zephyr glue, and a strict-warnings build.
- Twister suites: `helix.drivectl` (FOC math, PI, PLL, trajectory, state machine, faults; plus an ASan/UBSan variant
  on native_sim), `helix.b2b` (C vs Python vectors), `helix.frame` (codec, CRC, corruption).
- `make -C ci coverage`: gcovr over native_sim runs, gate 95 % lines / 80 % branches.

## Timing

`python3 -m helixdrive.timing` runs the HIL image for the M55 (FPU) under QEMU `-icount`, reads per-step instruction
counts the firmware reports, and converts them to an M4F estimate at an assumed CPI of 1.4: 1480 instructions worst
case → ~12 µs of the 50 µs budget. This is an estimate until it is measured with the DWT cycle counter on a Nucleo.

## Tracing

`python3 -m helixdrive.trace_run` runs the trace image (debug + hil + trace fragments) for 8000 ticks and decodes the
CTF stream with `tools/ctf_report.py`, which parses Zephyr's TSDL metadata directly (no babeltrace needed).

## Bootloader and OTA

```bash
west build -p -b nucleo_g474re --sysbuild firmware/app -d build/g474-mcuboot -- -DEXTRA_CONF_FILE="release.conf;mcuboot.conf"
python3 $ZEPHYR_BASE/../bootloader/mcuboot/scripts/imgtool.py verify \
  -k $ZEPHYR_BASE/../bootloader/mcuboot/root-ec-p256.pem build/g474-mcuboot/app/zephyr/zephyr.signed.bin
```

MCUboot swap-using-move with ECDSA-P256. A new image boots in test mode; the supervisor confirms it after 5 s of
healthy running, so a watchdog reset before then makes MCUboot revert. The swap and revert are not executed in
emulation (no STM32G4 model in QEMU); the dev key is MCUboot's public one and never used for a real device.
