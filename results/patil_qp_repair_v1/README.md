# Polished-QP admission repair validation

Exactly two captured-QP solves under a source-pinned repair protocol. No new
full MPC plan, robot episode, applied command or sensor frame. Both repaired
fallback calls are accepted despite unsuccessful earlier SLSQP seed statuses.

QP matrices, bounds, polished vectors and complete multipliers reproduce the
original captures exactly (zero differences). Independent saved-QP audits pass.
The original primal 1e-7, stationarity 1e-5 and complementarity 1e-5 thresholds
are unchanged. New explicit data/Hessian/dual validity checks apply.

`targeted_tests.json/log` record 67 passing tests with unchanged frozen sources.
`freeze_receipt.json` and `sources/` preserve the repaired implementation and
fixture/test inputs. Camera subdirectories contain complete repaired QPs,
metadata and independent audits. Supplemental snapshots contain the written
report and prepared closed-loop v3 protocol, which has not been executed.

QP certificate admission does not establish full SQP/homotopy convergence,
closed-loop reaching, real-time readiness or published comparator admission.
All prior failed closed-loop and numerical archives remain preserved.
