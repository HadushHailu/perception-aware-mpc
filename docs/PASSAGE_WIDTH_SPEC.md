# Passage-width stress study, v2

Question: do directional Gaussian clearance projections improve feasible
manipulation through a narrower opening relative to current spectral buffers?
The earlier ample-clearance study reduced margins but barely changed behavior.
This new study changes task geometry while keeping both controllers matched.

## Design fixed before outcomes

Three widths: 220, 180 and 140 mm. Three fresh paired grasp/sensor seeds:
901/1001, 902/1002, 903/1003. Two sensing conditions: nominal, and combined
300 ms delay + 4x noise during [4,7) s + all-camera dropout during [5,6.2) s.
Two methods: calibrated spectral buffers and the same calibrated covariance
projected along clearance normals. Total: 3 widths x 3 seeds x 2 conditions x
2 methods = **36 episodes**. Do not select widths/seeds or tune weights/covariance
after inspecting trial outcomes. Risk-budget sweeps remain a separate experiment.

Both methods retain the existing position/grasp filter, uncertainty assumptions,
archived empirical motion-error model, six 100 ms prediction nodes, 100 ms command
period, nominal horizon risk parameter 0.05, optimization weights/tolerances,
camera pause/reacquisition logic and scheduled release at reference time 9 s.
Task timeout is 18 s, placement tolerance 10 mm, with the original footprint,
settling and contact criteria. Hidden grasp translation standard deviations are
[12,12,3] mm. No external process force is applied.

## Passage geometry and shared reference

Replace the two original obstacles with opposing axis-aligned walls centered
around x=0.40, y=0.06 m. Each is 40 mm thick, 100 mm long in y, and 400 mm tall
above the table. Opening width is measured between inner faces. All other scene
properties, initial object position and target remain unchanged.

The old reference automatically rises over obstacles. For a meaningful passage
test, both methods use the same two intermediate Cartesian waypoints
(0.40,-0.08) and (0.40,0.18) m at 310 mm above the table, reached at reference
times 3.609499 and 5.480952 s (allocated by Cartesian segment length). Lift still ends at 2 s, transfer at 6 s, lowering at 9 s,
and task completion at 14 s. All nominal joint references are generated without
the true grasp displacement and remain independent of opening width.

Both controllers additionally enforce the same deterministic object-center
ceiling at 340 mm above the table, preventing an optimized over-wall trajectory.
This is a common public workspace constraint, not a new chance constraint or
controller-specific weight change. It is not included in the inherited nominal
object/obstacle/table risk allocation. The higher walls and longer waypoint path
also change arm clearance and motion demand; they may expose predictor mismatch.

The object bounding-sphere diameter is about 92.7 mm; the hand proxy diameter is
110 mm, plus the existing 10 mm geometric clearance per wall. Thus the smallest
opening approaches the deterministic hand-proxy requirement even before object
uncertainty. Physical geometry is less simplified than these proxies. Do not
assume any chosen width is feasible for either controller before evaluation.

## Physical passage scoring and clearance

Check passage crossing at every 2 ms physics step using evaluator-only object
pose and orientation. The full projected object footprint must fit between
inner wall faces while its y extent overlaps the wall span, and its top must
remain below wall top. Require forward entry then exit crossings of the wall
y planes. Mark travel outside the opening or over the walls as bypass. A final
placement reached by bypass does not count as passage task success. Record
ordinary placement/completion success without the passage requirement separately.

Record MuJoCo's engine-reported signed geometry distance between the oriented
object box and each wall to measure minimum object/wall clearance over all
physics steps and while overlapping the passage. These are evaluator outputs,
not policy inputs. Robot/wall and robot/table contacts retain the prior collision
test (penetration over 0.5 mm); object clearance alone is not full-robot clearance.
Synthetic cameras still ignore rendered occlusion by these walls.

## Constraint activity and outcomes

At every held-object solve, log the accepted plan's slack for each object/wall,
hand/wall, table and ceiling constraint, with frozen covariance and the current
projection. On optimizer rejection log the hold plan for diagnosis, but exclude
it from active-constraint rates. A constraint is active when accepted-plan slack
is at most 1 mm. Report node-level active fractions by type and the fraction of
held accepted updates with any active object/wall or hand/wall constraint.
Log the number of eligible accepted updates and rejections to expose denominator
changes. Small buffers alone are not proof of useful behavior.

For every width/method/condition report passage-valid strict success, physical
task success, final placement, bypass, collision count/penetration, minimum actual
object/wall clearance, XY error, path length, solver rejections, activity, margins,
mean/p95 runtime and missed deadlines. Keep numerical failures in trial counts;
do not impute missing physical outcomes as safe. Retain per-seed paired results.

The covariance model still lacks validated Gaussian risk semantics and failed
earlier faster-motion coverage tests. Any feasibility benefit is empirical;
neither unchanged risk parameters nor zero observed contacts validate a 5%
whole-robot/episode collision bound. Existing pause/hold/release behavior remains
heuristic and may fail in blocked passages; retain those failures.

Snapshot configurations, all generated width-specific public scenes, exact
covariance model/hash, runtime sources, tests and this protocol before running.
Write new outputs under outputs/runs/passage_width_v2, preserving previous
studies. Resume only with matching source/configuration manifests.

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_passage_widths
```

## Fixture correction before v2

The v1 run was stopped after eight completed episodes: wall_left intersected
robot link5 at reset, before either policy moved. Those episodes are invalid
for performance comparison and preserved in
results/passage_width_setup_diagnostic_v1, including their original snapshot.
A reset-only scan tested x=0.30..0.38 m in 20 mm steps. None met the predefined
10 mm minimum robot/wall signed distance at all widths. Extending the same scan
to x=0.40,0.42,0.44 m selected the first passing candidate, x=0.40 m (23.4 mm
worst reset clearance). No controller outcomes selected this correction.
The common waypoints move with the gate. Transfer times are redistributed
in proportion to the three Cartesian segment lengths within the same 2..6 s
interval. Seeds, widths, horizon, risk parameter, estimator and weights are
unchanged. Before any episode, v2 records reset clearance for all nine actual
width/seed combinations and rejects a fixture below 10 mm robot/wall or zero
object/wall clearance. Runtime collisions remain experimental outcomes.

The shifted exit waypoint at y=0.20 m failed nominal inverse kinematics.
Before any corrected run, y=0.18,0.16,0.15 m were checked; the first reachable
option, y=0.18 m, was selected. It remains beyond the wall end plus the object
half-length. This changes fixture/reference construction only.

Post-run metric clarification: MuJoCo 3.2.7 rotated-box distance checks showed
a discrepancy from independent opening clearance. Treat API values as engine
reports, not exact distances. See PASSAGE_WIDTH_RESULTS.md; use the projected
footprint clearance for aperture interpretation. Numeric logs and the frozen
as-run protocol remain unchanged.
