# Improvement 1: pause on missing observations

## Single change

The existing adaptive-belief MPC is wrapped with an observation-availability state
machine. When neither camera supplies a pose, it holds the last position-servo
command and pauses the task clock. It does not drive the robot from an extrapolated
object mean while all observations are absent. Covariance adaptation, NMPC weights,
prediction horizon, chance-tightening approximation, and estimator model are unchanged.

The filter continues predicting at **physical time**, including covariance growth.
It also incorporates observations during reacquisition. Motion resumes only after
three consecutive control frames contain at least one camera observation. A
missing frame resets the count. This is a nominal hold policy, not a certified
safe stop or an emergency-stop implementation.

Phases and the gripper follow task time. A missing observation at the placement
boundary cannot trigger release while the previous command was still holding the
object. Physical disturbance and noise schedules continue on physical time and
are not revealed to the controller. There is no advance knowledge of dropout.

## Timing and accounting

The original 16-second timeout is retained. The 14-second task can take longer
under pausing; extra elapsed time is an explicit cost. Completion now requires
the task clock to finish, so reaching 14 seconds of wall time during a pause does
not count as completion. Permanent observation loss times out unsuccessfully.

Intentional observation holds are logged as `kind=observation_hold`, with no
optimizer acceptance/status claim. They are counted separately from failed
optimizer solves. Every trajectory row includes physical time and reference time.
`pause.json` records state transitions, available observations, reacquisition counts,
and position-covariance trace even while no optimization is performed.

The reported maximum clearance tightening only covers optimized trajectory
updates; no new trajectory margin is computed during a hold. A smaller maximum
does not mean covariance stopped growing. These values should not be compared
as if holds were optimizer updates with guaranteed feasible constraints.

## Isolated comparison

The prior camera-failure study remains frozen. Before changes, its original source
hashes were verified and code/configuration copies saved under
`outputs/camera_failure_study/source_snapshot`. Original result files are retained.

The new ablation uses the same 10 Hz settings, three combined-stress seeds 7–9,
force seeds 91–93, sixfold noise change, and 1.2-second both-camera dropout. One
nominal-sensing seed is a regression check for unintended behavior without dropout.
The reacquisition threshold was selected before these comparisons. No weights or
noise-model parameters are tuned on the failed episodes.

Results use the original adaptive-belief controller as the baseline, not the
visual deterministic controller or PAS-MPC. The new source/configuration manifest
and paired summaries are saved under `outputs/dropout_pause_v1`.

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python compare_dropout_pause.py
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller belief-paused --viewer
```

The viewer command uses the default 50 Hz task and default 0.6-second outage;
the controlled ablation explicitly uses 10 Hz and a 1.2-second outage. Results from
these protocols must not be pooled.

## Checks

Tests cover holding the previous command, a frozen task clock, real-time covariance
growth, consecutive-frame reacquisition, withholding release during missing
observations at a phase boundary, and timeout without false completion under
permanent loss. The complete test suite also exercises previous task, estimation,
and optimization behavior.
