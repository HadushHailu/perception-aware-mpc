# Passage failure audit

Post-hoc audit of the frozen passage_width_v2 raw logs at the 140 mm opening.
The report records the source manifest hash, original rejected solver records,
status counts and recorded contact pairs. It does not alter original outcomes.

Spectral projection: 88 rejected solves, of which 75 had recorded violation
within 1e-5. Directional projection: seven rejected solves, all within that
tolerance and all reaching the 40-iteration limit. Feasibility is distinct from
optimizer convergence. Failed candidate plans were not saved in that study,
so the recorded slacks cannot establish retrospective safety.

Three spectral episodes recorded left-wall/link6 contact. This motivates adding
arm geometry to later opt-in controllers; it does not demonstrate that a proposed
replacement succeeds.

Recreate with a fresh output using
`python -m perception_mpc.analysis.diagnose_passage_failures --output NEW_PATH`.
The source raw logs remain local at outputs/runs/passage_width_v2. The diagnostic
module is also included in the subsequent feasibility study source snapshot.
