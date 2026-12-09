# Fixed-base comparison: complete version-1 protocol

**8 December 2026. Design locked; implementation and physical admission pending.**
The authoritative values are in
[`fixed_base_study_v1.json`](../configs/fixed_base_study_v1.json). This finite study
supersedes the broader proposed controller/task grid in
[the paper roadmap](PAPER_STUDY_PLAN.md). Mobile robots and additional literature
methods are deferred. No evaluation episode has been run under this protocol.

## What the comparison answers

Compare practical success, sensing robustness and computation of inexpensive
Gaussian chance constraints, joint belief planning and a published sampling-based
planner on fixed-base arms. Test whether joint planning helps when sensing is
actionable. The outcome may favor either method or remain inconclusive.

| Controller | Definition | Role |
| --- | --- | --- |
| Deterministic NMPC | Common current belief mean; zero predictive uncertainty penalties/backoffs | Internal control |
| Gaussian CC-NMPC | Directional Gaussian margins; common belief forecast recomputed at each update and frozen within the optimization; fixed feedback | Our inexpensive controller |
| Joint belief NMPC | Candidate-dependent covariance, delayed future observations and optimized bounded task-space feedback | Our joint controller |
| CC-VPSTO | Independent implementation of the paper's via-point stochastic optimizer and confidence-bounded joint-horizon sample constraint, with waiting candidate | External fixed-arm reference |

Use the matched common-model Gaussian variant, not the historically different
empirical-table/SLSQP implementation. Log this distinction in the paper.
Messerer-to-Franka remains historical supplementary evidence. Filter-Aware MPC,
Patil, Enwerem and isotropic-buffer ablations are not additional version-1 runs.

## Physical setup and the two tasks

Common plant: existing fixed-base Franka Panda in MuJoCo, table at 0.76 m, 2 ms
physics, 100 ms control and sensing, joint limits from the robot model, and
wrist/overview synthetic pose cameras. Our three NMPC variants share six
prediction intervals at 100 ms; CC-VPSTO retains its variable-duration trajectory
(0.6--3.0 s) and hence a different lookahead. Save the
compiled model hash and actual initial state. Images are visualization; control
observations are timestamped synthetic poses, not rendered-image detections.

**Task A: conveyor crossing.** A 30 mm radius tool ball crosses from
(0.40, -0.08, 1.07) m to (0.40, 0.18, 1.07) m. An 80 x 80 x 350 mm box moves
along x at y=0.06 m, at 0.05 m/s with stochastic direction changes and boundaries
[0.24, 0.56] m. Allow front, behind and waiting motions, with fixed crossing
height within 5 mm; prohibit passing above. Goal tolerance is 10 mm.

This is a **paper-inspired simulation reconstruction**, not an exact hardware
replication. [CC-VPSTO Sections 6.3 and 12.3](https://arxiv.org/html/2402.01370v4)
supply the crossing/waiting structure and stochastic direction policy. Dimensions,
start/goal, policy time step and alpha=0.10 are explicit reconstruction choices.
The policy first decays its direction-change probability, then reverses velocity
on a stochastic event or projected boundary crossing and resets probability to
alpha. Generate exogenous obstacle motion independently of robot actions.

All four planners receive the same obstacle particle belief (256 particles)
derived from delayed/noisy/missing pose observations. Gaussian planners use its
moment approximation; CC-VPSTO samples it. Their distributional differences are
part of the comparison. Joint propagation must explicitly implement future
obstacle observations and the approximation to multimodal motion; the existing
grasp-only graph cannot be relabeled as that implementation. This interface is
an admission requirement.

**Task B: information-aware transport and placement.** Retain the existing
passage/reference/release task, with a declared 220 mm opening, unknown welded
grasp offset, and 10 mm XY/8 mm Z placement tolerances. Use the public synthetic
quality lane at x=0.43 m, width 25 mm, variance multiplier 25. All planners receive
the same map and can adjust the route/speed within the same joint/action bounds.
Use the convex gripper envelope and independent full-arm geometry scoring.

The wider opening is a new design choice, not a post hoc relabeling of the failed
180 mm development task. Admit the new geometry with reset and oracle feasibility
checks before controller evaluation. Verify that a feasible sensing action changes
both predicted and realized information early enough to help within the horizon.
If it does not, the task fails admission; do not run it as an active-sensing test.

## Common information, cost and constraints

Every method receives the same timestamps, current observations, public sensing
map, dynamics, obstacle model and current estimator output. No realized future
obstacle trajectory, unknown grasp, future sensor fault schedule or simulator
truth is available to a policy. Draw all noise, including missing frames, on
fixed capture ticks. Planner random streams are separate from plant streams.

Use the same instantaneous mean tracking weights (position 600, orientation 8,
joint reference 0.2, velocity reference 0.01), squared task-goal distance weight
600, terminal goal weight 600 and duration weight 1. Integrate running terms
over each method's horizon using actual candidate interval durations. All methods
use the same task reference and initial hand orientation target. The Gaussian
methods additionally retain their expected uncertainty
cost; joint mode also pays its declared feedback regularization. Retain the
published via-point representation and duration search for CC-VPSTO and disclose
these representation and horizon differences; Gaussian versus CC-VPSTO is an
operational method comparison, not a controlled estimate of only the risk
approximation. The internal Gaussian versus joint pair has a matched horizon.

All methods use the same deterministic collision primitives, 10 mm geometric
margin, joint/input limits and fallback. Gaussian state/input horizon budgets
are 0.05 each; CC-VPSTO uses eta=0.05, beta=0.05 and 100 joint-path samples.
Equal numeric risk settings are not equal guarantees: report realized risk and
the allocation/distribution assumptions. Do not assert closed-loop or full-arm
probabilistic safety from these proxy constraints.

CC-VPSTO adaptation parameters are two via-points, population 16, at most 100
generations and duration [0.6, 3.0] s. They are declared implementation choices,
not recovered author settings. Use a waiting trajectory. Check the paper's
finite-sample threshold, whole-path violation counting, continuous trajectory
representation, bounds, warm-start and CMA-ES update against the formulation.
No underlying VP-STO code is copied without a verified license. The complete
CC-VPSTO controller is not yet implemented here.

The public Markov prediction model must support each method's full lookahead,
including CC-VPSTO's longer duration. Do not extrapolate a 0.6 s empirical
covariance table and describe it as a calibrated 3 s model. All new common-task
adapters and the added mean-goal cost need admission; historical pilot outcomes
do not validate this new cost.

## Five sensing conditions

Use a common 1 s nominal initialization hold, then start the task clock. Warmup
observations seed the shared filter; task time begins at zero for fault timing.
The warmup is outside task completion time and is logged separately.

| Condition | Intervention during task execution |
| --- | --- |
| Nominal | Existing geometry-dependent noise, base position SD 3 mm, no added delay/dropout |
| Noise | Multiply observation SD by 4 over [0, 3) s |
| Delay | Known 300 ms delivery delay throughout |
| Dropout | Both cameras missing over [0.5, 1.7) s |
| Combined | All three interventions above |

Use the same noise-scale adaptation (rate 0.2, variance bounds [1,100]) for every
method, and three-frame reacquisition rule. Known latency is shared; future
dropout/noise onset is hidden. Record actual fault exposure. Early completion
before a fault is retained and identified; do not replace that seed or claim
unobserved fault recovery. No external forces, extra severity levels, slip,
unreported latency mismatch or hardware experiments enter this version.

## Finite run matrix and stopping rules

**4 methods x 2 tasks x 5 conditions x 20 paired seeds = 800 evaluation episodes.**
There are 200 distinct environment blocks, each containing all four methods.
Use disjoint initial-state, sensor, fault, obstacle and optimizer random streams.
Each task/condition has 20 independent blocks; method order rotates evenly so
every method occupies each order position five times in every cell.

Development has **at most two rounds of 16 episodes = 32 episodes** total:
four CC-VPSTO reconstruction checks at the native project's 3 Hz planning rate,
eight common-task nominal checks (four methods x two tasks), and four combined
placement checks. The reconstruction checks are implementation diagnostics, not
new comparative evidence or exact author-code reproduction. Use only retired
development inputs. Unit checks of formulas, covariance, geometry and scheduling
do not consume simulated episodes.

Finish unit/interface work before spending these two rounds. Each round has a
source/config snapshot and a retained failure report. If admission still fails
after round two, stop with the engineering limitation; no extra tuning rounds,
replacement seeds, extra comparators or sample-size extensions. A change of
scientific design requires a new version before evaluating it.

The common comparison is offline: physics pauses during optimization. Every
method has 5 CPU s/update and a 20 s wall watchdog; build/JIT has a separate
1,200 s limit. Each episode has an 18 s simulated-task timeout and 1,800 s wall
watchdog. Run one job and one numeric thread; no concurrent rendering. Hold on
a rejected/missing command and terminate after three consecutive rejections.
Never accept an unconverged iterate merely because it looks collision-free.

Evaluation has a 72 h wall cap, including builds. Estimate runtime/storage from
the bounded development block before release. If completion cannot fit, stop
before evaluation rather than silently shrinking the design. If an external
interruption or resource cap occurs during evaluation, mark remaining cases
unattempted; do not tune/reseed/retry failures. Resume only unattempted case IDs
with identical source/config/runtime hashes. No extra timed runs are needed
for videos.

Admission checks code/model validity, fixture feasibility, information parity,
replay, sampler/constraint correctness and meaningful sensing actions. It must
not exclude a correctly implemented comparator merely for inferior task
performance. Once admitted, solver rejection, collision and placement failures
are evaluation outcomes and remain in the denominator.

## Scores and analysis fixed before outcomes

- Primary physical success: reach the appropriate goal by timeout, satisfy
  placement/settling when applicable, obey the height/passage rules, and maintain
  at least 1 mm sampled forbidden-pair clearance. Allowed grasp/table support
  contacts are explicitly listed. Evaluate actual geometry every 2 ms; this is
  sampled clearance, not a swept-time safety certificate.
- Report penetration separately with 1 micrometre numerical tolerance. Retain
  the historical 0.5 mm contact-event score as a secondary compatibility metric.
- Report final goal error for all finite episodes, including failures; report
  placement error only on Task B. Separate successful-only precision statistics.
- Report task time/timeouts, minimum clearance, collision rate, covariance
  calibration, observation age, waiting/reacquisition behavior, optimizer
  rejections and termination reason. Numerical divergence is a failure, not a
  missing observation to drop.
- Runtime: per-episode median/p95 optimizer time, 100 ms overrun fraction, total
  planning CPU/wall time, build cost, and rollout evaluations. These offline
  overruns are diagnostics, not an asynchronous execution experiment.

Primary paired contrasts are Gaussian minus CC-VPSTO and joint minus Gaussian,
within each task/condition. Report 95% intervals on paired success/collision
differences using conservative binomial bounds on discordant pairs (Bonferroni
component bounds), not a degenerate bootstrap interval when every pair agrees.
Use paired episode-level bootstrap (5,000 draws, fixed seed) for continuous
differences and runtime ratios. Never treat control steps as independent trials.

Practical margins are 10 percentage points for success and 2 mm for Task B
placement. Do not declare equivalence from a nonsignificant difference. With 20
pairs per cell, even perfect observed safety gives a weak population-risk bound;
inconclusive findings are valid. Show all cell-wise intervals; broad superiority
claims across the two contrasts and ten cells require multiplicity adjustment
(Holm tests), not picking a favorable cell. Do not pool tasks/conditions for a
primary claim or add seeds after viewing outcomes.

## Paper, figures, video and release

Produce one controller/task/settings table; success/collision/accuracy tables;
runtime-versus-success and calibration figures; event-aligned mean/covariance/
speed/clearance traces; and a failure taxonomy with all case counts. Associate
every datum with a case ID, source/config hash and raw recording.

Produce two setup stills and four synchronized four-method videos: nominal and
combined for each task. In each cell choose the block with median Gaussian final
goal error, ties by pair ID, retaining other methods from that same block even
if they fail. Add at most two failure clips selected by earliest collision pair
ID, then earliest solver-failure pair ID. Missing/invalid recordings are shown
as missing, not substituted by a prettier run. Render recorded states after
timed execution, with matching speed, clock, uncertainty and fault overlays.

Release the protocol, exact matrix, runtime/model/source hashes, raw compact logs,
all failures/unattempted accounting, analysis scripts, figures and replay/media
commands. Keep bulky state recordings outside Git with hashes and retrieval
instructions. Analyze the paper against this fixed matrix before starting the
separate mobile study.

## Implementation sequence and current readiness

1. Generate and validate the complete matrix and immutable resolved-input hashes.
2. Finish CC-VPSTO core/optimizer and the conveyor scene/particle estimator;
   implement both our controllers' obstacle forecasts and future sensing.
3. Finish common-task controller/cost/geometry adapters, warmup/fault timing and
   watchdogs; validate sampling, covariance, whole-arm scoring and replay.
4. Spend at most the two development rounds, then create a separate execution
   lock containing all controller, solver, model and source hashes.
5. Run exactly the admitted matrix, analyze it once, then produce paper/media.

The preparation command builds a schedule and checks inputs; it does not run
simulations or certify implementation readiness:

```bash
python3 -m perception_mpc.experiments.prepare_fixed_base_study \
  --output outputs/plans/fixed_base_comparison_v1
```

The preparation report lists pending implementations explicitly. Design lock is
not execution lock. No controller comparison starts while required adapters and
admission evidence are absent.
