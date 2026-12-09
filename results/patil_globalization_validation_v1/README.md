# Saved-stage sampling and trust feedback validation

Exactly two saved alpha-27 stage solves, one per camera case, with unchanged
physical configuration, objective, bounds, tolerances and 40-iteration limit.
Neither converged: fixed camera stopped after 18 iterations, rotating after 16,
with nonstationary_no_bundle_descent. Terminal QRQP success disagrees with the
cut-weight simplex gate and negative predicted merit reduction. Complete
terminal QP arrays were not captured; this is an unresolved numerical failure.

Candidate forecasts, physical feasibility, independent ray membership and
recorded sample locality pass. The correction is insufficient; these checks do
not validate full homotopy, closed-loop completion, real-time readiness or a
published comparison. No new full plans, episodes, applied controls or frames.

The first result was saved before reporting crashed on an absent residual.
postprocessing_amendment/ pins the reporting-only repair and the completed first
result, which was read back without a second solve. Original numerical controller
sources/settings and both original saved inputs remained pinned and unchanged.
76 tests passed before the first solve; 78 passed after the reporting repair
before the remaining case. Both logs and source receipts are preserved.

sources/ is the original pre-solve snapshot. postprocessing_amendment/ contains
the amended auditor/runner and additional test evidence. supplemental_sources/
contains later reporting/plotting and admission-registry snapshots. No numerical
controller tuning followed these outcomes. The independent comparator remains
unadmitted. Cumulative saved-stage validation solves increased from three to five;
cumulative episode/control counts remain eight attempts, one completion, 13 steps.

See supplemental_sources/docs/PATIL_GLOBALIZATION_VALIDATION.md for interpretation.
SHA256SUMS covers every file here other than the checksum file itself.
