# Feasibility/recovery pilot results

The new controllers did **not** improve task performance. On 18 fresh paired
episodes, the existing directional controller completed and placed the object in
6/6 trials. Both new variants completed 0/6, terminating when their sampled
checks could not validate recovery or an observation hold. Keep them opt-in;
they are diagnostic prototypes, not validated replacements.

## Fixed experiment and outcomes

The [predeclared protocol](FEASIBILITY_RECOVERY_SPEC.md) uses the same 140 mm
passage, frozen covariance model and original strict criterion. Seeds
1201/1301, 1202/1302 and 1203/1303 are shared across methods under nominal and
combined noise/delay/dropout sensing. All 18 episodes finished execution without
exceptions; all actual seeded resets passed the clearance preflight. No
controller/configuration tuning occurred after these fresh runs began.

| Method | Completed with placement | Strict success | Final rejected solves / calls | Raw stage nonconvergences | Logged compute, mean ms | Missed 100 ms budgets |
|---|---:|---:|---:|---:|---:|---:|
| Existing directional | 6/6 | 0/6 | 14/840 | 14 | 35.1 | 1/840 |
| Solve/recovery, old hand proxy | 0/6 | 0/6 | 5/322 | 17 | 158.5 | 303/322 |
| Solve/recovery, arm envelopes | 0/6 | 0/6 | 6/361 | 17 | 1394.3 | 361/361 |

Compute is the arithmetic mean of six episode means for the logged optimizer
updates. It is not an achieved control frequency. Simulation pauses while
optimization runs. Full command computation also has logging/wrapper overhead.
The methods ran sequentially, without another experiment or test suite running.

Every method recorded zero obstacle/robot-table collision episodes before its
run ended. The 12 early terminations have **unknown full-run physical outcomes**;
zero observed contacts before stopping is not safe completion or proof of
dynamic braking. The generic summary's `unknown_collision_outcomes=0` describes
availability of observed-contact data, not the counterfactual future after
aborting. Use `incomplete_no_observed_collision` and termination reasons to
interpret those runs.

Strict success still requires completion, placement, no recorded collisions and
zero rejected final optimizer calls. Therefore the baseline's six physical task
successes remain strict failures. Fewer final rejections in the new variants do
not establish improved reliability: the episodes are shorter, retry can recover
an initially failed stage, and some aborts occur without any rejected solve.
Each new variant used retries on 18 updates; four updates per variant had a
converged solver candidate rejected by the preview guard. Raw stage counts
include unsuccessful restoration stages. A status-9 candidate was never
relabeled as converged because its recorded violation was small.

## Paired outcomes

Every baseline completed; every new variant terminated unsuccessfully. The
following counts are final rejected optimizer calls, not raw failed stages.

| Sensing | Grasp seed | Baseline rejections | Solve/recovery rejections; stop time | Arm-envelope rejections; stop time |
|---|---:|---:|---|---|
| Nominal | 1201 | 3 | 1; 4.8 s | 3; 8.9 s |
| Nominal | 1202 | 5 | 1; 8.7 s | 1; 8.7 s |
| Nominal | 1203 | 1 | 1; 4.4 s | 1; 4.2 s |
| Combined | 1201 | 2 | 0; 5.3 s, observation hold | 0; 5.6 s, observation hold |
| Combined | 1202 | 1 | 1; 5.1 s | 0; 5.6 s, observation hold |
| Combined | 1203 | 2 | 1; 4.9 s | 1; 4.8 s |

All stops other than the three observation holds reported
`no_validated_recovery`. Valid passage traversal occurred in 6/6 baseline,
3/6 solve/recovery and 4/6 arm-envelope episodes. Crossing the passage is not
equivalent to completing placement. Some aborted episodes satisfy instantaneous
placement thresholds while still held; those are not completed tasks. Final
baseline XY error averaged 3.65 mm nominal and 3.97 mm combined. Endpoint errors
from aborted candidates are not meaningful placement-quality comparisons.

## What the diagnostics establish

Post-hoc replay uses terminal encoder configurations, estimated grasp offsets
and saved posterior covariance; it does not use true object pose to choose a
command. See the archived `terminal_proxy_diagnostic.json` for all runs.

- Nominal 1201/1202 arm-envelope runs crossed the passage and stopped near
  placement. Their current object/table proxy slack was -3.47/-3.25 mm. The
  nominal solver-only 1202 run similarly stopped at -3.28 mm. Adding retries
  cannot remove a current-state violation while the physical reference keeps
  lowering the held object.
- Nominal 1203 and combined 1203 arm-envelope runs stopped with link7/right-wall
  envelope slack of -0.098/-0.800 mm. These values are violations of the declared
  10 mm model margin, not measured penetrations or observed contact.
- Three solver-only stops had current hand/wall proxy violations. This helps
  explain why retaining the coarse hand sphere can block recovery.
- The combined 1202 solver-only stop had positive current slack. That does not
  imply a feasible future trajectory: future uncertainty and path checks still
  rejected all implemented recovery choices.
- Three observation holds failed their sampled guard. The logs retain minimum
  slack, but do not save the updated hold posterior/per-constraint labels in
  `belief.json`. Exact terminal proxy replay is unavailable for those three;
  the diagnostic explicitly records that limitation instead of substituting a
  stale posterior.

This is a post-hoc diagnosis, not a proof that any one mechanism caused every
failure. The full-arm increment also changes initialization, path constraints,
recovery and release behavior; the comparison cannot isolate arm geometry alone.

## Next implementation target

Keep the existing controller as the working baseline. The next increment should
make the approach, observation holds and placement phase feasible under the
same model before another superiority comparison:

1. Add an explicit pre-release hold above the table. Plan deceleration while
   maintaining uncertainty clearance, then open only after placement/speed
   conditions pass. The present release interlock alone acts too late for some
   lowering trajectories.
2. Account for servo tracking and stopping motion in approach/recovery planning.
   A valid nominal integrator path does not ensure that the next measured state
   remains inside the tightened set.
3. Anticipate uncertainty growth during camera loss, retain the posterior and
   individual constraint slacks on every hold, and test recovery before entering
   regions where stationary uncertainty growth blocks it.
4. Validate covariance under those motions and camera faults on disjoint data,
   then freeze a new controller version and evaluate on additional fresh seeds.

Do not claim improvement by loosening tolerances, discarding aborted trials or
raising solver caps alone. These 18 episodes contain only three independent
grasp draws, reused across sensing conditions. They do not establish population
reliability. The empirical covariance remains under-validated, arm checks use
nominal finger geometry and omit self-collision uncertainty, and the 25 ms
kinematic samples do not certify continuous-time dynamics or stopping safety.

## Evidence and verification

The compact archive is [results/feasibility_recovery_v1](../results/feasibility_recovery_v1/README.md).
It contains the original report, all individual result files, paired outcomes,
reset checks, source/configuration/model snapshot, raw-file hashes and post-hoc
audit/diagnosis. Full trajectories, candidate plans, sensing and recovery logs
remain locally under outputs/runs/feasibility_recovery_v1. Eight earlier retired
seed development runs are summarized separately; their outcomes were used for
development and are not fresh evidence.

The audit reconstructed all episode metrics, summaries and paired comparisons
from raw logs; checked final rejection counts, shared hidden offsets and every
source/snapshot hash; and verified that each accepted new-controller plan had a
converged final stage, node feasibility within tolerance and a passing recorded
guard. This verifies accounting and recorded acceptance, not physical safety.

The main suite ran 101 tests: 94 passed and seven optional CasADi benchmark tests
were skipped in the main environment. Thirteen new checks cover support bounds,
constraint derivatives, saved link6 contact, dense paths, raw convergence
accounting, recovery covariance, pause timing, release interlocks and a short
delayed-camera integration. Passing those checks does not override the negative
task-performance results.
