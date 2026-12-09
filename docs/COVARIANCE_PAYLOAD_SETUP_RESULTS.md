# Wider-passage payload setup: nominal completion, isolation gate not passed

The new fixture completes nominal passage and placement with **140 optimizer
calls, zero rejections and 11.871 mm minimum forbidden mesh clearance**. This
establishes one full-task engineering completion of the opt-in gripper-envelope
controller on the redesigned fixture. The earlier two incomplete attempts stay
unchanged in `COVARIANCE_SAFETY_SETUP_RESULTS.md`.

The frozen version-3 admission rule additionally requires gripper obstacle
constraints to remain inactive throughout held transport. That criterion fails
during approach, although actual gripper/wall geometry stays well separated.
Accordingly, **the setup is not admitted under its frozen protocol**. Exactly one
retired-seed nominal G-F episode ran; no adaptive episode, sensing fault, saved-
state margin probe, fresh seed, solver retuning or replacement episode followed.

## Design and bounded execution

The passage is 220 mm wide and the payload is 140 x 50 x 60 mm, replacing the
150 mm passage and 50 x 50 x 60 mm cube. The long payload axis protrudes beyond
the gripper; its 50 mm narrow dimension stays along jaw closing. The visible
target marker is 200 x 140 mm. Payload mass remains 0.15 kg. The ideal weld,
reference path/timing, height, retired seed pair 770000002/770000102, MPC horizon,
costs, Gaussian risk parameter, estimator, solver and tolerances remain as in
the previous setup. This is held-object transport, not validated physical pickup
or frictional grasping. The controller plans with an 80.156 mm circumscribed
payload sphere; native geometry scoring uses the actual rectangular payload.

The scoped `ConsistentEnvelopeNMPC` adapter accepts the same full-gripper unit
supporting planes used by optimization. Existing production controller/simulator
files and completed-study artifacts were not changed. The protocol and runner
are `COVARIANCE_PAYLOAD_SETUP_V3.md` and
`perception_mpc/experiments/run_covariance_payload_setup.py`.

The complete reference geometry check passes on 701 samples: minimum forbidden
distance 22.747 mm, minimum gripper/wall distance 57.310 mm. At the planned
outage onset, the payload extends 19.175 and 57.681 mm beyond the full gripper
envelope along world x. The recorded kinematic check involves no optimizer or
plant integration and is distinct from the following closed-loop episode.

## Recorded nominal result

| Endpoint | Result |
|---|---:|
| Completed / placed / valid passage | All true |
| Simulation duration | 14.0 s |
| Placement center XY error | 4.569 mm |
| Optimizer calls / rejected plans | 140 / 0 |
| Minimum forbidden native mesh clearance | 11.871 mm |
| Minimum actual gripper/wall clearance | 43.562 mm |
| Minimum carried-payload/wall clearance | 19.107 mm |
| Accepted active payload updates | 4 |
| Accepted active gripper updates | 10 |

The overall minimum is a finger/table pair during release/retreat at 9.504 s.
This uses the existing forbidden-pair definition: robot/obstacle, distal
robot/table and object/obstacle. It excludes object/table support, robot/object
grasp, base/table mounting, self-collision, floor and table legs. Distances are
sampled at the 2 ms physics states, not a swept-volume or hardware guarantee.
The older engine passage-distance output uses a different mesh query; the table
above consistently uses the independent native-CCD evaluator.

Payload constraints are active (minimum slack <= 1 mm) at 4.4, 4.5, 4.6 and
4.7 s. At those updates, minimum gripper constraint slacks are respectively
19.743, 12.388, 7.884 and 4.833 mm. Thus the intended payload-limited interval
exists. Earlier, at 3.1–4.0 s, the conservative gripper supporting-plane
constraints bind while payload slack remains positive. These are separate
intervals. A binding planning plane does not imply physical wall contact; the
minimum actual gripper/wall distance across the episode is 43.562 mm.

The whole-transport gripper-inactivity requirement therefore fails. This is an
**admission-criterion failure, not a failed physical task or solver failure**.
The frozen raw report retains its combined label
`numerical_or_nominal_gate_failed`; `validation_audit.json` separates the passed
physical completion gate from the failed payload-isolation gate. Neither report
is relabeled as an admitted experiment after seeing the data.

At nominal time 4.4 s, the actual payload center is approximately
[0.38417, 0.00034, 1.09461] m. Its footprint overlaps the passage before exit and
is below the wall tops. Center entry/exit occur at 4.436/4.838 s, so the proposed
[4.4, 5.2) s outage overlaps nominal traversal. **No outage was applied**;
closed-loop fault timing and the guard's behavior under faults remain untested.

## Evidence and interpretation

Independent saved-state replay, posterior/sensor checks, and the six targeted
guard/geometry regression tests pass. The new tests include a failed-nominal
guard proving no later probes or fault episodes start, plus one-shot execution
protection. The full 211-frame, three-view replay was decoded with ffmpeg and
selected snapshots and the diagnostic figure were inspected. Rendering uses
recorded states; camera poses supplied to the controller remain synthetic.
Physics pauses during optimization, so this is not a real-time execution claim.

The result is a useful engineering step: the new fixture completes, clears the
hand/walls comfortably and activates payload constraints. Constraint activity
alone does **not** establish that changing covariance margins changes motion.
The two causal margin-only probes remain unrun, and there is no new evidence
about adaptive versus fixed estimation or manipulation under faults.

The next bounded step should reuse the saved 4.4 s payload-active state for a
separately declared two-solve margin test, with an explicit interval-based
criterion: gripper constraints must be inactive at the selected intervention
state. This would amend the previous whole-transport isolation requirement,
not retroactively pass it. If that test passes, two fixed/adaptive combined-fault
checks can assess actual exposure. This nominal result does not justify another
geometry/solver search or a larger statistical batch.

## Reproduction and archive

The immutable run freeze is
`9f1df54249625cc32056ef1eae8a69421fba12b9fa1c812c7569a600e6ced045`.
Local original data are in `outputs/covariance_payload_setup_v3/`; curated data,
source snapshots, figure, video and an exact decompression helper are in
`results/covariance_payload_setup_validation_v3/`. Lossless compression preserves
the original model/state/update recording for independent replay.

The completed 240-case archive's 2,537 inventoried files and the previous
setup archive's 463 inventoried files remain unchanged. Their inventory hashes
are respectively
`9de1934cd6910778cd1fcb8bdf3b9661bdc336ecb83b9c6ec500382243c6505d`
and `a76dd7c03a8dcac58357a4a8a7681971583339610035878e00cedbd4cb45794d`.
