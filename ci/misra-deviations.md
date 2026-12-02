# MISRA C:2012 deviation record

Checked with cppcheck 2.x `--addon=misra` (rule numbers only; the licensed rule texts are not bundled).
Scope: `firmware/lib/drivectl/` (the control law) and `firmware/app/src/frame.c` (portable link codec). The Zephyr
glue in `firmware/app/src/` is checked with cppcheck's general checks and clang-tidy instead, because Zephyr's own
headers are not MISRA-clean and would bury real findings.

The gate (`make -C ci misra`) fails on any finding not covered below.

| ID | Rule | Category | Where | Rationale |
|---|---|---|---|---|
| D1 | 2.5 (unused macro) | Advisory | `drive_params.h` | Generated from `spec/drive.yaml`; exposes the whole parameter set to the library, the app and the tests. Pruning per unit would make the generator depend on its consumers. |
| D2 | 2.5 | Advisory | `drive.h`, `dc_math.h` | Public API macros (fault bits, math constants) used by the application and tests rather than inside the library. |
| D3 | 15.5 (single exit) | Advisory | `frame.c` | Guard-clause returns on malformed input keep the codecs flat and obviously correct; the control library itself has no early returns. |
| D4 | 21.15 (memcpy pointer types) | Required | `frame.c` | `memcpy` between `float` and `uint32_t` is the defined way to serialise IEEE-754 bits in C (no union punning, no aliasing violation). Sizes are equal and checked with `sizeof`. |
