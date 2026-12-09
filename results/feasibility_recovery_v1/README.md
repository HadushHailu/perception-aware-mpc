# Frozen feasibility/recovery pilot

Eighteen fresh paired episodes, three methods, nominal/combined sensing and
three shared grasp/sensor draws. Existing directional MPC completed 6/6 tasks;
each opt-in increment completed 0/6. Strict success remained 0/6 for all methods.
See [findings](../../docs/FEASIBILITY_RECOVERY_RESULTS.md) and the source-snapshotted
[protocol](source_snapshot/docs/FEASIBILITY_RECOVERY_SPEC.md).

`report.json`, CSVs, `reset_preflight.json` and individual `result.json` files are
copied unchanged from outputs/runs/feasibility_recovery_v1. `source_snapshot/`
contains every input hashed by `manifest.json`, including the frozen covariance
model. Raw candidate plans, belief, sensing, trajectory and recovery logs remain
local under that output directory, with hashes in `raw_file_sha256.json`.

`audit.json` verifies accounting and source integrity, not physical safety.
`terminal_proxy_diagnostic.json` is post-hoc model replay and explicitly marks
the three observation holds whose terminal posterior was not saved.
`development_summary.json` retains eight earlier tuned/aborted development
outcomes. Their sources were not snapshotted per version; do not treat their
timings as a controlled comparison. No previous study is overwritten.

The post-hoc scripts are separately hashed in `posthoc_analysis_sha256.json`.
From the checkout root with the main environment and full local raw logs:

```bash
python -m results.feasibility_recovery_v1.analysis_scripts.audit_pilot /tmp/feasibility_audit_new
python -m results.feasibility_recovery_v1.analysis_scripts.diagnose_terminal_proxies /tmp/terminal_proxies_new.json
```

Audit output must be fresh. The audit checks current production sources against
the frozen manifest, so later controller changes intentionally make that check
fail. The proxy diagnostic rebuilds the public nominal fixture and must run
sequentially, after experiments, because the scene builder writes models/scene.xml.
Exact historical analysis after later source changes requires the snapshot and
its declared runtime/assets. Sampled guards and early offline termination do
not establish real-world safe stopping.
