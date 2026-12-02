# 0003: Model-based design flow and back-to-back tolerances

- Status: Accepted
- Date: 2026-12-02

## Context
Simulink is the design tool the project showcases, but MATLAB does not run in the cloud container or CI. The control
law must still be verified on every commit.

## Decision
- The Simulink model (`matlab/build_model.m` generates `helix_drive.slx`; the `.slx` is never committed or edited by
  hand) is the design master for structure and gains, all derived from `spec/drive.yaml`.
- Its controller is a MATLAB Function block calling `matlab/ctrl/drivectl_step.m`, a line-for-line port of the C
  library, so it is code-generation ready (Embedded Coder, `ert.tlc`).
- Open fallback: `helixdrive/ref_ctrl.py` + `helixdrive/plant.py` implement the same blocks in Python and generate
  the committed vectors; the `.m` controller is also run under **Octave** in CI against the same vectors, so only
  the Simulink wiring itself is unverified in the cloud.
- Back-to-back tolerances (float32 C vs float64 references):
  - open loop, per tick: identical state and PWM enable; |duty| <= 5e-3; |iq_ref| <= 0.02 A;
  - closed loop: |q| <= 1e-4 rad + one output-encoder count (position/velocity), 1e-3 rad (torque mode);
  - HIL (firmware in QEMU) vs host SIL: |q| <= 1e-3 rad.
- Gains are derived, not tuned by hand: current PI by pole-zero cancellation at the current bandwidth; velocity PI
  from the reflected inertia; position P from its bandwidth; the bandwidths themselves are spec values.

## Consequences
A failed back-to-back check means one implementation is wrong and the fix names which. Embedded Coder output is a
comparison artefact (generated C vs hand C on the same vectors), not the shipped code.
