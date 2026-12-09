# Complete QP capture under the legacy acceptance rule

Exactly two saved initial-planning replays, no actuation, sensor frames or new
robot episodes. The only numerical-source change was observer instrumentation,
verified by AST equivalence before solving. Both legacy failures reproduce
exactly, including stage iteration counts and final controls.

Each camera subdirectory contains a complete `failed_qp.npz`, backend status
metadata, full planning trace and independent algebraic QP audit. Both polished
QP certificates pass, but the preserved legacy policy rejects them because the
original SLSQP success flag is false. Do not relabel those old plans accepted.

`freeze_receipt.json` and `sources/` preserve the original instrumented solver
before acceptance repair. The current solver deliberately fails this protocol's
source-pin check; restore the archived sources in a separate checkout to replay
capture. Do not overwrite repaired source or evidence.

The independent audit uses no optimizer and does not import the controller's
checker. Multipliers are ordered [linear lower, variable lower, variable upper].
NPZ retains infinite absent bounds and all solver vectors. Supplemental report
and next-protocol snapshots were captured after validation, as labelled.
