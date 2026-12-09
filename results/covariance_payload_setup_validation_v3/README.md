# Wider-passage payload setup v3

**One completed nominal episode; setup not admitted under its frozen isolation gate.**

The 220 mm passage / 140 x 50 x 60 mm payload completes passage and placement
with 140 solves, zero rejected plans and 11.871 mm minimum forbidden mesh
clearance. Payload constraints activate at 4.4–4.7 s with positive gripper slack.
Gripper constraints bind earlier at 3.1–4.0 s, failing the whole-transport
inactivity requirement. No fault/adaptive episode or margin probe follows.

See [the result report](../../docs/COVARIANCE_PAYLOAD_SETUP_RESULTS.md) and
[the pre-execution protocol](../../docs/COVARIANCE_PAYLOAD_SETUP_V3.md).
The original report/ledger retain their combined failed-admission status;
`validation_audit.json` and `VALIDATION_STATUS.json` distinguish successful
physical completion from the failed isolation criterion. This reused seed is
engineering evidence, not a fresh statistical sample or manipulation benefit.

`source_snapshot/`, `frozen.json` and `frozen.sha256` preserve the inputs.
`episodes/` preserves exact original logs and recording bytes. Large JSON files
and the MuJoCo model are losslessly gzipped; `compression_manifest.json` records
both checksums. `restore_recording.py --output /tmp/payload-v3-replay` copies
this archive to a new directory and restores the exact original file names and
bytes for the existing `RecordedEpisode` replay/audit tool (MuJoCo 3.2.7).
Original uncompressed files also remain in local ignored outputs.

`figures/nominal_diagnosis.png` / `.svg` show actual native-geometry clearance,
constraint activity and nominal timing. `media/nominal/replay.mp4` is the fully
audited 211-frame simulation replay at 15 fps, with selected snapshots. Camera
views are illustrative; supplied poses are synthetic and physics pauses during
solves. Neither nominal timing nor the plotted planned outage applies a fault.

Six targeted guard/regression checks pass. Saved-state/sensor checks and both
prior archives verify unchanged. `postprocessing/` preserves the inspection,
plotting and compression scripts; none performs a new optimization or episode.
`artifact_sha256.json` inventories every other archived file.
