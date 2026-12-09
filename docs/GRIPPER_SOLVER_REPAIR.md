# Gripper geometry and longer-horizon solver repair

The information-choice development task revealed a hand sphere under-bound and
joint solver CPU-limit failures. This follow-up uses retired seeds 901/1001 for
full-task admission before repeating development-seed comparisons. It is not a
held-out performance study.

Opt-in `gripper_geometry=convex_envelope` builds a convex envelope from all public
collision mesh vertices and box corners on the hand and its descendants, at
all endpoints of every bounded prismatic finger joint. With fixed descendant
rotations, coordinates are affine in slide positions; the convex hull encloses
the full finger travel. Other joint or collision-geometry types fail explicitly.
Visual-only camera geometry is not included. A private data object builds the
envelope; no plant state/model is modified. The envelope rigidly follows the
predicted hand pose. Each public obstacle supporting plane must separate the
entire envelope with the common 10 mm margin. The table has the same envelope
margin. Object chance constraints and full-arm posthoc clearance are retained.
This is a deterministic gripper geometry bound, not a full-arm chance guarantee
or a swept-time collision guarantee. Other arm links still require posthoc audit.

Both the symbolic held-object optimizer and numerical acceptance/post-release
continuation enforce the envelope. Existing archived configurations keep the
legacy model unless explicitly opting in. The independent evaluator still uses
actual recorded collision geometry rather than this envelope.

First numerical candidate uses IPOPT limited-memory Hessian approximation and
`-O2` derivative JIT compilation, with the same objective, constraints, gain
variables, convergence/feasibility tolerances, 400-iteration cap and 5 CPU-second
budget. This is a numerical approximation, not a reduction of the belief model.
All compared methods use the same solver settings. No CPU-limit iterate is
accepted merely because its constraints look feasible.

Admission uses a full retired-seed task rather than a one-second initialization
check. Every mode must complete placement/passage, have zero optimizer
rejections and achieve at least 1 mm sampled full-arm clearance. A failed gate
prevents new full comparison trials. All failed versions are retained.
