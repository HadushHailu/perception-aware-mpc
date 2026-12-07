# Camera delay pilot results v1

Eight completed episodes; 300 ms constant latency on both synthetic cameras.
Both treatments use the earlier adaptive pause controller, not joint motion/covariance optimization.
36 checks passed, including chronological replay equivalence and bounded history.

| Condition | Treatment | Strict success | Collision trials | Failed optimizer updates | Mean final error (mm) | Mean current-time estimation RMSE (mm) |
|---|---|---:|---:|---:|---:|---:|
| delay_only | arrival | 0/2 | 2/2 | 10 | 280.69 | 304.20 |
| delay_only | replay | 0/2 | 2/2 | 114 | 340.39 | 261.04 |
| delay_noise_dropout | arrival | 0/2 | 2/2 | 5 | 446.21 | 482.08 |
| delay_noise_dropout | replay | 0/2 | 2/2 | 40 | 162.83 | 397.42 |

All eight episodes failed physical as well as strict success; all had collisions.
Final placement error alone must not be used to call any of these successful.
No settings were retuned after observing the failures. All eight delivery logs
verify 300 ms observation age. Replay accepted frames with no old, duplicate,
or invalid timestamp rejections. Source and archived source hashes verified.

Ignoring timestamp age had 15 failed optimizer updates in total; capture-time
replay had 154. In delay-only runs, maximum clearance tightening was 58.88 and
59.79 mm with arrival handling, versus 116.42 and 117.32 mm with replay.
Replay reduced estimation RMSE in three of four pairs but did not rescue task
success. It is a correct timestamp-handling component, not a demonstrated
robustness improvement. These results do not establish which controller/model
change would resolve the failures.

Delay-only duration was 14.5 s with 5 hold updates; combined conditions took
15.9 s with 19 hold updates. These reflect startup acquisition and shifted
dropout/reacquisition at arrival time. Replay mean optimization-call times ranged
from 93.89 to 189.65 ms, including filter replay on motion updates; all replay
runs missed some 100 ms deadlines. Simulation does not advance during computation.

The current filter extrapolates with constant velocity rather than known robot
commands; MPC future covariance assumes fresh future measurements rather than
explicit delayed delivery. These are remaining model limitations. A useful next
step is a separate, predeclared comparison of action-conditioned state prediction
and delay-aware future covariance, with a fallback for infeasible motion.

Only one delay magnitude and two previously used seeds were tested. There are
no matched zero-delay controls in this new study; previous studies are separate.
This is synthetic pose sensing with ideal initial grasp and limited collision
proxies, not rendered-image pose inference, a real-robot study, or PAS-MPC reproduction.

Protocol: `CAMERA_DELAY_SPEC.md`. Raw paired results: `outputs/camera_delay_v1/results.json`.
Rerun: `OPENBLAS_NUM_THREADS=1 .venv/bin/python compare_camera_delay.py`.
