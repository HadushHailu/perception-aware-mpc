# Safety-sensitive setup validation: nominal gate not passed

The requested small setup validation was implemented and attempted on one
retired seed pair. **The setup is not admitted for a safety comparison.**
Exactly two nominal G-F episodes were attempted across two retained versions.
Neither completed passage or placement. No adaptive-controller episode, camera
fault episode, margin-intervention solve or fresh-seed batch was started.

The completed 240-episode covariance study and its archive remain unchanged.
These engineering attempts are not appended to that study or used as new
independent performance samples.

## Implemented setup

The [version-1 protocol](COVARIANCE_SAFETY_SETUP_V1.md) replaces the legacy hand
proxy with the existing full hand/finger convex envelope, moves the starting
object into alignment with the passage, narrows the passage to 0.15 m and
raises transport height while keeping the object below the wall tops.
The desired route is 25 mm left of passage center, so obstacle margins can
compete with tracking. Wall sizes, target, reference times, costs, horizon,
estimator settings, risk allocation and solver limits are retained except for
the explicitly declared geometry changes.

The proposed noise interval is [1.5, 7.0) s, with standard deviation ×4. The
proposed both-camera outage is [4.4, 5.2) s. Neither schedule is disclosed to
the controller. Actual fault/passage overlap remains a required gate, not an
assumption based on these times.

The retired grasp/sensor seeds are 770000002/770000102: pair 3 of the completed
study, which exposed its nominal hand collision. They are now development-only.
Kinematic reference sampling at 20 ms gives minimum forbidden mesh clearance
23.584 mm and object-footprint overlap at the declared outage onset, below the
wall tops. This verifies a reference geometry, not dynamic controller behavior.

## Attempted episodes and outcomes

| Version | Pipeline/condition | Plant duration (s) | Optimizer calls | Rejections | Min partial mesh clearance (mm) | Completed passage/placement |
| --- | --- | --- | --- | --- | --- | --- |
| V1 | G-F / nominal | 2.8 | 29 | 3 | 20.895 | No / no |
| V2 | G-F / nominal | 4.3 | 44 | 8 | 20.114 | No / no |

Positive clearance in these partial trajectories does **not** establish
collision-free completion or validate the full nominal task. Both runs stop
through the existing consecutive-rejection guard. The other scheduled cases
remain explicitly unattempted in their ledgers.

### V1: two different gripper certificates

Three plans at 2.6, 2.7 and 2.8 s converge in IPOPT. Their acceptance checks
nevertheless reject them. Saved-candidate evaluation isolates the discrepancy:
the backend freezes a box supporting plane, while numerical acceptance
recomputes another normal through the hand origin.

| Candidate time (s) | Minimum optimized gripper-plane slack (mm) | Minimum recomputed-normal slack (mm) |
| --- | --- | --- |
| 2.6 | +0.000151 | −0.527316 |
| 2.7 | approximately 0 | −0.130758 |
| 2.8 | approximately 0 | −0.052158 |

Separating every envelope vertex from the box with one valid unit plane
certifies the declared 10 mm gripper clearance. Failure of a different
hand-origin plane does not invalidate that certificate.

The separate opt-in
[ConsistentEnvelopeNMPC adapter](../perception_mpc/controllers/consistent_envelope_mpc.py)
checks the optimizer's same unit normal, exact box support and all envelope
vertices. It keeps the 10 mm margin, table constraint, post-release checks and
independent whole-arm evaluator. It does not relax convergence/feasibility
tolerances or accept unconverged solutions. Original controller/simulator
files remain unchanged; binding is scoped to the new validation runner and
recorded in each case's controller settings/adapter receipt.

Regression tests cover all three saved candidates, actual native gripper/box
distances at finger-range endpoints, finite-difference acceptance derivatives,
invalid-plane rejection and restoration of the original policy after scoped
binding. All eight new guard/regression tests pass without optimization or
plant stepping. Native mesh clearance for the saved certified gripper plans
is at least 10 mm.

### V2: later nominal optimization does not converge

The [four-case continuation](COVARIANCE_SAFETY_SETUP_V2.md) retains exactly the
same geometry and solver settings, adding the consistent certificate adapter.
It passes the former 2.6–2.8 s rejection point, then records iteration-limit
failures beginning at 3.2 s. All eight rejected solves reach the unchanged
400-iteration limit. Some satisfy primal feasibility closely but retain large
dual residuals; others also violate constraints. None is accepted as a
converged plan. At 3.2 s, for example, final solver primal/dual residuals are
3.57 × 10⁻⁷ and 2.27 × 10⁻², respectively, against the configured solver
tolerance of 10⁻⁶.

Accepted gripper/obstacle constraints become active (27 stage/obstacle values
within 1 mm). Object/obstacle constraints remain inactive: the smallest
accepted object slack is 31.213 mm, and there are zero accepted active-object
updates. Thus this attempt reaches a gripper-constrained numerical problem
before demonstrating the intended object-uncertainty mechanism. The precise
cause of the later optimizer failures is not isolated by this validation.

No solver tolerances, iteration limits or fallback rules were changed. The
continuation stops after its first nominal case, before adaptive/fault cases
or the planned two-solve margin-only intervention.

![Nominal gate diagnosis](../results/covariance_safety_setup_validation_v2/figures/nominal_gate_diagnosis.png)

## Gate accounting

| Required evidence | Status |
| --- | --- |
| Public reference has mesh clearance and planned fault overlap | Pass, kinematic only |
| Consistent gripper-plane acceptance on saved rejected candidates | Pass; opt-in adapter, regression checked |
| Both nominal controllers complete with ≥3 mm full-task clearance and zero rejections | Fail; G-F stops, G-A unattempted |
| Accepted object/obstacle constraints active in at least three updates | Not established; zero before termination |
| Same-state, same-mean, same-objective margin-only motion intervention | Unattempted; nominal gate failed |
| Actual noisy observations overlap passage occupancy | Untested; no fault episodes |
| Actual outage starts during passage occupancy before exit | Untested; no fault episodes |
| Larger comparison admitted | No |

This is not evidence against covariance adaptation. The new controller never
reaches the part of the experiment needed to test that question. The earlier
zero-rejection result belongs to a different, less constrained fixture and
does not establish numerical readiness here.

Before further closed-loop comparison work, the nominal fixture must provide
a feasible, reliably solved route whose limiting obstacle constraint concerns
the carried object rather than blocking the gripper approach. This report
does not authorize an automatic new repair version, seed search or batch.

## Preserved evidence and reproduction

The [combined validation archive](../results/covariance_safety_setup_validation_v2/README.md)
contains both freezes, stopped ledgers, full source snapshots, case summaries,
compressed controller/camera logs, physics arrays, clearance logs, diagnostic
figures and the partial-run replay. Large MuJoCo model binaries remain in the
complete local raw directories; their hashes are preserved. Full replay
requires those binaries and the recorded runtime. No failed version is replaced.

Per-case audits independently replay all **3,550 physics transitions** and
reconstruct **73 posterior updates**. Recorded-state, contact, integration and
command-boundary replay discrepancies are zero in both attempts. Noise draws,
availability and posterior positivity checks pass. Both new freezes, the
retained version-1 failure and all 2,537 files in the completed evaluation
inventory verify unchanged.

The [V2 replay](../results/covariance_safety_setup_validation_v2/media/nominal_stop/replay.mp4)
shows a partial nominal run that terminates before passage, with eventual
placement **not achieved**. It is a failure diagnostic, not a safety or success
demonstration. Rendering occurs after collection; controller measurements
remain synthetic poses and physics pauses during optimization.

Re-run the non-episode regression/guard checks from the repository root:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest \
  tests.test_covariance_safety_setup tests.test_consistent_envelope \
  tests.test_covariance_safety_setup_v2 -v
```

Both execution directories have exclusive start markers and refuse a second
run. Inspect saved data; do not rerun or overwrite these failed attempts.
