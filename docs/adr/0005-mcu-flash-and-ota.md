# 0005: Joint MCU flash budget, MCUboot A/B updates, and the move to STM32G474

- Status: Accepted
- Date: 2026-12-02

## Context
The Helix Arm plan picks an STM32G431 (128 KB flash) for the joint driver. Seven joints on one CAN-FD bus must be
updatable in the field without a debugger, and a bad image must never brick a joint: that means a second-stage
bootloader with two image slots, signature checks and automatic revert.

Measured with Zephyr v4.2 (`west build`, release.conf):
- release application: 47.6 KB on the G431, 51.6 KB on the G474 with the image manager linked in;
- MCUboot (ECDSA-P256, swap-using-move): 31.2 KB.
The G431 board layout gives slot 0 = 48 KB and slot 1 = 42 KB. The application already exceeds slot 1, before the
FDCAN driver, calibration storage and the cogging map land.

## Decision
- Use **MCUboot** (sysbuild) with **swap-using-move** and **ECDSA-P256** signatures. A swapped-in image runs in test
  mode and the supervisor confirms it only after `CONFIG_HELIX_IMAGE_CONFIRM_MS` of healthy operation; a reset
  before that (watchdog, fault) makes MCUboot revert to the previous image.
- Move the joint MCU to the **STM32G474** (same G4 family and Cortex-M4F at 170 MHz, 512 KB flash, pin-compatible
  LQFP64 option, has the FDCAN and HRTIM the G431 has). 240 KB slots leave ~4x headroom.
- Keep the G431 build in CI as a size canary (single image, no bootloader).
- The signing key in CI is MCUboot's published development key; production keys stay offline and are never
  committed.

## Consequences
- Helix Arm's spec should record the G474 for the joint driver board (raised with that project).
- The bootloader swap and revert path is **not executed in emulation** (QEMU has no STM32G4 model; Renode has no
  G4 flash model): CI builds both images and runs `imgtool verify` on the signed binary. First execution happens on
  a NUCLEO-G474RE.
