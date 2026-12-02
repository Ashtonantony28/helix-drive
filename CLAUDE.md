# CLAUDE.md: conventions for Helix Drive

This file is the contract for anyone (human or agent) changing this repository.

## Prime directives

1. **Every change ships with a Verify command** in its PR description (`pytest -q`, `west twister ...`,
   `python -m helixdrive.hil_suite`, `make -C ci analysis`). If something cannot be verified in the cloud (Simulink),
   say so and give the MATLAB command the user runs.
2. **Analytic before numeric.** Every plant or controller model has an analytic or exact-discrete reference test
   before anything depends on it. Tolerances are stated next to the test and never loosened silently.
3. **`spec/drive.yaml` is the single source of truth.** No magic numbers in firmware, Python or MATLAB: constants are
   generated (`python tools/gen_params.py`) into `drive_params.h` and `drive_params.m`. CI fails on stale output.
4. **Three implementations, one behaviour (ADR 0003).** The C library (production), the Python reference and the
   MATLAB/Simulink model agree within the ADR 0003 tolerances on the committed vectors. A mismatch is a bug in one of
   them; the fix says which. Regenerating `vectors/` is a reviewed change.
5. **Features default off.** Fault injection, tracing and experimental options are Kconfig switches that default to
   the safe value; a plain `west build` produces the release configuration.

## Firmware standards (C11)

- drivectl (`firmware/lib/drivectl`) is portable: no Zephyr, no heap, no libc beyond `<math.h>`; builds warning-free
  with `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror`.
- MISRA C:2012-style rules are checked with cppcheck's MISRA addon (`make -C ci analysis`); deviations are listed in
  `ci/misra-deviations.md` with a rationale, never suppressed inline without one.
- One responsibility per file; Zephyr glue in `firmware/app/src`, control law in the library.
- Fatal errors reset with a breadcrumb; nothing halts with the bridge in an unknown state.

## ADRs

Hard-to-reverse decisions get an ADR in `docs/adr/` from `0000-template.md`; immutable once Accepted; supersede with
a new ADR. Reference ADR numbers in code comments and PR descriptions.

## Branch / PR discipline

Never commit to `main` directly; one logical change per PR; PR description: what changed, Verify command, ADRs,
milestone (docs/PLAN.md sec. 5). Red CI never merges. Commit messages explain *why*.
