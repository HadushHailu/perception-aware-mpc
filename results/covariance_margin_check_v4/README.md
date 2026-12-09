# Covariance margin and sensing-fault checks v4

Bounded checks completed: two saved-state optimizer probes plus two retired-seed
fixed/adaptive fault episodes. Fourfold object covariance moves the predicted
payload 4.387 mm outward at the limiting stage. Both fault cases complete with
zero rejections and actual passage-overlapping outages. No larger batch ran.
Adaptation improves noisy-window RMSE (5.728 to 2.010 mm) in this one pair, with
conservative coverage; a manipulation benefit is not established.

See `RESULTS.md`, `report.json`, `mechanism_gate.json`, `final_audit.json`, and
`figures/mechanism_and_faults.png`. `media/G-F/replay.mp4` and
`media/G-A/replay.mp4` are independently audited 226-frame simulation videos.
Source, protocol and configuration snapshots are under `source_snapshot/`.
The v3 whole-transport isolation gate remains failed; v4 prospectively evaluates
the saved payload-active interval. Earlier archives remain unchanged.

All original run files are preserved; large JSON logs and MuJoCo models are
losslessly compressed. Run `restore_recording.py --output /tmp/margin-v4-replay`
to restore original filenames and bytes in a new directory for replay. The
original uncompressed data also remain in ignored local outputs. Each episode
includes complete states and sensor/controller logs. The saved-state probe
uses the prior nominal recording identified by its immutable source receipt.

`artifact_sha256.json` inventories every other file. No real-time/hardware,
calibrated collision-risk or population superiority claim is made.
