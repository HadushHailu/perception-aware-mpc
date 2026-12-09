# Completed fresh paired payload evaluation

All 120 prelisted episodes, 30 fresh paired seed blocks, are retained.
See `RESULTS.md` for findings, `analysis.json` for paired uncertainty estimates,
`independent_audit.json` for verification and `report.json` for every outcome.
The original preparation archive remains unchanged.

`source_snapshot/` contains the frozen execution and analysis source plus the
prospective protocol. `frozen.json` preserves the original preparation and
`execution_freeze.json` binds the qualified implementation before collection.
`ledger.json` contains completed case identities and hashes. Historical collection
STATUS remains the analysis-pending receipt; `COMPLETION.json` states final status.

Every case retains its exact summary, posterior means/covariances and ground
truth errors, controller/solver logs, settings and geometry-clearance evidence.
Large JSON files are losslessly gzipped. The preselected first S2 pair and earliest
failure, if any, also retain complete compressed replay recordings and videos.
Other full physics recordings and trajectory CSVs stay in ignored local outputs;
`omitted_raw_files.json` lists them and `raw_source_inventory.json` hashes every
original file. The compact archive supports complete statistical reanalysis.
`restore_recording.py --output /tmp/payload-evaluation-restored` decompresses the
archived exact files into a new directory; it cannot restore omitted files.

`figures/` has PNG/SVG plots, and `media/selection.json` identifies prospectively
selected videos. These show synthetic pose sensing and offline physics-paused
execution. All files except the inventory itself are hashed in
`artifact_sha256.json`. Secondary estimates are descriptive; neither a null
success difference nor conservative coverage establishes equivalence or exact
calibration.
