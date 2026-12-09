# Whole-arm clearance evaluation

Recorded episodes now produce evaluator-only clearance logs after execution has
finished. Geometry queries do not enter controller observations, planning,
command computation timers or the wall-paced physics loop. Episodes without
`--record` have a null `geometric_clearance` score rather than an inferred result.

The evaluator samples the initial state and every recorded physics state (2 ms
in the current setup), excluding duplicate command-boundary samples. It logs the
minimum signed collision-geometry distance for each body/environment pair,
including the closest geometry IDs, time and world-space witness points. Negative
values indicate overlap in the queried collision representation. Meshes use the
convex collision representation, not the rendered surface. This is sampled
clearance, not swept-volume safety or an uncertainty-aware guarantee.

Pairs cover every collision geometry descending from `link0` against configured
obstacles, distal robot geometry against `table_top`, and the object against
obstacles. Hand/finger descendants form the gripper group; other links form the
arm group. The object is labeled carried or released using the recorded weld
activation. The camera housing has no collision geometry in the present model
and is therefore not included. Coverage IDs are recorded explicitly.

Intended base/table mounting, object/table support and robot/object grasp pairs
are excluded. Self-collision, floor and table-leg clearance are outside this
metric. Existing forbidden-contact event scoring is retained separately; the
new distance measurement does not silently change historical success labels.

Each analysis directory contains:

- `clearance.csv.gz`: body/environment minima at every sampled physics state.
- `summary.json`: episode/group/body minima, closest-pair provenance, geometry
  coverage, censoring counts and exposure below 0, 5, 10 and 20 mm.
- `minimum_trace.json`: minimum forbidden-pair distance versus simulation time.

Exposure uses strict `distance < threshold` and a right-endpoint sum over physics
intervals. It is a sampled approximation; initial-state samples have zero time
weight. Queries have a 10 m cap. Saturated rows are explicitly censored with no
witness points; they must not be interpreted as exact distances.

For new recorded runs, `result.json` points to the clearance summary and
`episode_score.json` includes it. To analyze an existing recording without
changing its original scores or execution evidence:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.whole_arm_clearance \
  outputs/runs/deadline_admission_v3/combined/recording \
  --output outputs/analysis/clearance_new/combined
```

The output directory must be fresh. Compressed distance logs stay under ignored
`outputs/`; compact summaries, source snapshots and source/data hashes can be
curated under `results/`. Budget storage for these logs before a full batch.

## Distance-backend validation

The first development analysis used the recorded model's legacy CCD setting.
A separated mesh/table pair produced a spurious negative distance depending on
the query cap. Legacy box/box separation was also inaccurate for the inspected
object/wall pair. That development output is excluded from the reported results.

The evaluator now copies the model and enables native CCD only on that private
query model. State restoration and experiment physics retain the original model
and flags. The [pinned MuJoCo 3.2.7 implementation](https://github.com/google-deepmind/mujoco/blob/3.2.7/src/engine/engine_support.c#L1270-L1339)
shows the native GJK distance path selected for convex and box/box pairs. Witness
points are an unordered pair: that version can reorder geometries internally.

Analytic sphere separation/overlap, mesh/box separation, explicit censoring,
state/model isolation, release grouping and pipeline coverage are tested.
Independent transformed-mesh-vertex distances to the table validate both full
trial minima and agree within 1e-6 m; 1 m versus 10 m native query caps agree.

## Retired-trial findings

These are posthoc measurements of the existing Gaussian CC-NMPC deadline-v3
recordings, not new trials or a comparison with belief-space MPC.

| Measurement | Nominal | Combined sensing faults |
| --- | ---: | ---: |
| Sampled states | 7,051 | 8,051 |
| Minimum forbidden-pair clearance | 11.802 mm | 11.823 mm |
| Closest pair | right finger/table | right finger/table |
| Minimum robot/obstacle clearance | 15.506 mm | 15.046 mm |
| Minimum arm clearance (obstacles and table) | 29.623 mm | 31.298 mm |
| Minimum carried-object/obstacle clearance | 55.046 mm | 54.099 mm |
| Minimum released-object/obstacle clearance | 105.559 mm | 106.154 mm |
| Sampled exposure below 10 mm | 0 s | 0 s |
| Sampled exposure below 20 mm | 1.526 s | 1.538 s |

No rows were distance-censored. Positive sampled clearance supports the contact
findings in these two validation cases; it does not establish collision
probabilities, controller superiority or safety on unseen seeds.

Compact evidence is in `results/whole_arm_clearance_v1`. The next study gate is
matched common-model controller ablations, followed by a task with a real
opportunity to improve sensing through motion.
