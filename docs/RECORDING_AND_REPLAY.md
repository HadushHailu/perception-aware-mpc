# Full-state recording, replay and first video evidence

This implements the first instrumentation milestone of the [paper study plan](PAPER_STUDY_PLAN.md). It does not implement the deadline-aware scheduler, matched-model ablations or information-choice task. Existing controllers remain unchanged; recording is opt-in.

## Capture

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.simulation.experiment \
  --controller belief-grasp-directional --grasp-seed 901 --record \
  --output outputs/runs/my_recorded_episode
```

The normal CLI configuration above is not the passage-study protocol. To run the retired nominal/combined 180 mm passage validation:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.validate_recording \
  --output outputs/runs/my_recording_validation
```

The original development driver is retained in `results/recording_validation_v1/driver.py`. Choose a fresh output directory; a recording directory is never overwritten.

Each episode gains an evaluator-only `recording/` directory:

| Artifact | Contents |
| --- | --- |
| `model.mjb` | Self-contained compiled MuJoCo model including meshes, hidden reset weld displacement, mass/inertia modifications and camera definitions |
| `states.npz` | Full `mjSTATE_INTEGRATION` state at reset, every command boundary, and every post-forward physics step; body poses and contact identities/distances |
| `updates.json` | Actual delivered pose observations with capture/arrival times and extrinsics; encoder inputs, applied command, phase, current estimate, measured controller update time and optimizer-record indices |
| `recording.json` | Schema/version, state specification, actual protocol inputs, source hashes, artifact checksums, sample counts, completion status and capture/serialization overhead |

At 2 ms physics the state recording rate is 500 Hz. Command boundaries are additional samples at the same simulation time, retaining release/equality and force/control changes before the next physics step. Missing observations and empty initial delayed queues remain explicit. The recorder logs whether observations were actually passed to the selected controller; receiving sensors in the evaluator does not change the scripted/NMPC input interface.

Capture and serialization occur outside the controller update timer. Rendering/encoding never runs in the simulation loop. Recording still consumes CPU and storage; this is not a claim of zero instrumentation overhead. Capture overhead is reported separately, and clean timing comparisons should use a common recording policy.

The binary model is approximately 32 MB for this robot because it includes meshes. MuJoCo binary compatibility is version specific: replay refuses a different MuJoCo version. Keep the runtime lock. The complete integration state includes warm starts, controls/forces, equality activation, mocap and plugin/user state as well as positions, velocities and time. Source hashes and actual run inputs supplement the model; the recorder is not a checkpoint of controller/filter/RNG Python objects.

Truth, hidden parameters and full plant state remain evaluator-only. Nothing from these files is passed back to a policy. Interrupted loops retain a partial recording marked `interrupted`; aborted episodes are marked `aborted`. Normal `loop_finished` means the loop exited normally, not that the task succeeded: read the episode's `result.json` separately.

## Audit

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.simulation.replay \
  outputs/runs/my_recorded_episode/recording
```

The audit checks checksums/version, reconstructs every stored body pose and contact, and advances every uninterrupted one-step physics transition. It compares full integration state, not only seven arm joints. Command boundaries are explicitly separated from integration steps. This validates physical reconstruction, including fingers and release; it does not rerun the controller, regenerate observations, or prove a future system will be deterministic across different MuJoCo versions.

An integration test compares capture-enabled and capture-disabled runs, including a hidden grasp displacement and changed object mass. Their physical trajectories and outcome metrics must agree exactly; wall-clock measurements are deliberately excluded from that equality check. Other tests check delayed/missing observation provenance, checksum corruption and overwrite refusal.

## Render MP4 and selected stills

```bash
env -u PYTHONPATH MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.simulation.replay \
  outputs/runs/my_recorded_episode/recording \
  --render outputs/media/my_recorded_episode \
  --fps 30 --width 320 --height 240 \
  --views overview top wrist_rgbd --snapshots 0 5.5 9.5
```

Requires an available MuJoCo EGL renderer, Pillow and `ffmpeg` with libx264. Select snapshot times within the recorded duration. Higher tile sizes such as 640x480 produce larger evidence images without changing recorded physics. A fresh output directory is required.

Rendering first runs the full replay audit. Outputs are `replay.mp4`, individual-camera and composite snapshot PNGs, `frames.csv`, `audit.json` and `render.json`. Encoder failures leave an explicitly incomplete output rather than a finished render manifest. `frames.csv` maps every requested playback time to its original state/sample/update IDs. There is no state interpolation: at 30 fps, frames use the latest stored state at or before the requested time (at most one physics step earlier).

The views show overview, top and wrist frames. Overlays report controller, phase, simulation time, last update's delivered-pose count, observation age and measured compute time. An observation age label refers to the last control update; it is not a newly acquired frame at the video's rendering time. The reset sample precedes the first command, but rendering selects the last state at each timestamp, so the opening frame normally uses the command boundary at time zero.

Every composite is labeled as simulation replay, synthetic controller pose observations, and solver-paused physics. Playback follows simulation time; it must not be presented as measured real-time controller operation. Rendered wrist images are visual evidence of the scene, not the original perception input; they can still be displayed while the synthetic pose stream is dropped.

The first output is an instrumentation demonstration, not a publication-quality statistical comparison or a paired joint-versus-frozen-controller video. Covariance ellipsoids, error plots, common-scale paired movies and event-selection automation remain follow-up visualization work. Quantitative contact/error analysis uses the original logs, never video interpolation or visual judgment.

The opt-in [deadline execution path](DEADLINE_EXECUTION_SPEC.md) also supports
recording/replay. Its composites label asynchronous execution and identify the
displayed update duration as loop poll/dispatch time, not worker solve time.
Worker latency and application decisions are in the episode's deadline job log.

Recorded runs also compute [whole-arm clearance](WHOLE_ARM_CLEARANCE.md) after
execution. Compressed per-body distance logs and a summary are saved separately
from the immutable full-state recording.
