# Common-model controller ablation

This exploratory pilot separates deterministic planning, a frozen Gaussian
forecast, and joint motion/feedback/belief optimization on the same code path.
It does not replace the archived six-step Gaussian baseline or published
reference adaptation, and cannot be pooled with those historical runs.

All three modes use `JointDirectionalNMPC`, the same three-step 0.1 s horizon,
mean joint-integrator dynamics, current timestamp-aware grasp estimator,
observation pause/reacquisition and placement/release continuation. Shared
supporting planes are selected from each controller's own identical warm-start
rule. Object/hand proxies, joint/velocity bounds, table/ceiling limits, reference,
base objective weights and IPOPT settings are common. Full-robot clearance is
an evaluator metric; it is not a full-arm constraint in these controllers.

- `deterministic`: the estimator still supplies the same current mean; predictive
  covariance and future gains are zero, with no Gaussian backoffs or expected
  uncertainty cost. Numerical variance floors do not create deterministic margins.
- `frozen_gaussian`: the common joint belief model is evaluated on the warm-start
  motion and fixed task feedback (2 I /s). Physical/error covariance, object and
  input covariance, feedback maps, information and visibility are passed as
  numerical parameters held constant throughout optimization. The forecast is
  recomputed at every control update, never from hidden plant truth. Object
  covariance is frozen too, including the anchor geometry projection.
- `joint`: covariance, geometric future information and task-space feedback
  matrices depend on the candidate motion and are jointly optimized. It uses the
  same initial covariance, calibrated first-horizon process approximation,
  speed scaling, fixed-lag future delivery model and Gaussian allocations.

The Gaussian modes have identical objectives and constraints when joint mode is
evaluated at the frozen mode's forecast anchor and fixed gains; a numerical
parity test covers zero and 300 ms delay. Candidate changes leave the frozen
forecast unchanged and change the joint forecast. Deterministic uncertainty
costs and chance backoffs are intentionally absent. Fixed-mode feedback decision
slots are fixed by equal bounds; they are not optimized. Dimensions and free
variable counts therefore differ by mechanism, not solver configuration.

The common objective is the existing reference-adapter expected tracking cost
with gain regularization, attributed in the implementation. This is a new
matched ablation implementation, not a claim that Gaussian CC-MPC must use this
optimizer/cost/model or that this reconstructs a literature experiment exactly.
After release, all modes use the same existing free-object continuation.

The pilot uses 180 mm passage width and two seed pairs, each tested under
nominal and combined sensing faults. Common random seeds specify hidden grasp
reset and camera noise. Observations remain trajectory-dependent; seeds do not
imply identical delivered measurements or visibility. No external forces are
injected. Combined faults are the existing 4x noise-standard-deviation window,
300 ms delivery delay and camera dropout. Future fault schedules remain hidden.
Execution is OFFLINE: physics pauses during optimization. The common 100 ms
period is a compute-budget diagnostic, not an achieved real-time result. Each
held-object IPOPT call has the same five CPU-second cap, 400-iteration limit and
numerical tolerances; graph construction is logged separately.

Before fresh full episodes, every mode/scenario must pass a 1.0 s retired-seed
numerical gate with at least three accepted updates and no forbidden contact.
Short gates are not placement trials. A failed gate stops the pilot; archived
failures are not discarded. After admission, all paired episodes are retained,
including timeout, placement failure, rejection and early controller termination.
Method order rotates across pairs/scenarios. This small pilot is not used for
significance or superiority claims.

Each recorded episode yields unified scoring, raw optimizer/covariance logs,
whole-arm clearance and full-state replay/video inputs. Report physical success
separately from numerical reliability and offline budget compliance, along with
placement error, clearance, task duration and optimizer latency. Paired deltas
are computed within seed/scenario blocks. Freshness refers to this configuration's
seed list, not a prespecified confirmatory holdout design. A larger frozen
protocol and a task where sensing route choice matters remain subsequent work.

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.compare_common_model \
  --output outputs/runs/common_model_pilot_v3
```

The initial v1 gate ended at 300 ms before any delayed observations arrived,
so its combined case had zero optimizer calls and no fresh trials started.
Version 2 extended admission to 700 ms; it also corrected inherited per-update
mechanism flags for the fixed and deterministic ablations. Original v1 output
is retained as a harness-development diagnostic.

Version 2 admitted the nominal modes but the 700 ms combined gate contained
only two solves: the shared guard requires three reacquisition frames. Version
3 uses a one-second gate and validates the window against delay, reacquisition
and minimum solve count before building any backend. Neither diagnostic started
fresh full trials. With this pilot's 300 ms horizon and combined delay, no new
future capture arrives within the prediction horizon; this tests the long-delay
regime, not an opportunity for active future camera information. The nominal
case does admit future captures. Longer-horizon and information-choice tasks
remain necessary before claiming when joint sensing optimization helps.

A subsequent seed audit found 1201/1202 in the earlier feasibility-development
configuration. The v3 batch is therefore development evidence, not fresh
validation. Without changing controller settings, the separate
`common_model_fresh_pilot_config.json` uses grasp seeds 73001/73002 and sensor
seeds 83001/83002, absent from a pre-run scan of 755 config/manifest/report/task/
sensor JSON files. The audit and original v3 protocol are preserved; this
exploratory fresh pilot remains distinct from a preregistered holdout study.
