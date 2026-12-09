# Safety setup validation v2: consistent gripper certificates

Version 1 stopped after exactly one retired-seed nominal episode. It retained
20.895 mm minimum actual mesh clearance but rejected three converged plans at
2.6–2.8 s. No noise/outage case and no intervention solve was started.

Saved-candidate inspection isolates the rejection: minimum frozen gripper-plane
slacks are +0.000151, approximately 0 and approximately 0 mm. Recomputing normals
from the hand origin gives −0.527316, −0.130758 and −0.052158 mm instead. A plane
that separates every vertex of the full gripper envelope from a box already
certifies the declared clearance. The hand-origin normal is a different
certificate and can fail even when the optimized one holds.

The new opt-in `ConsistentEnvelopeNMPC` adapter validates the same unit plane,
box support, all envelope vertices and common 10 mm margin that the optimizer
used. Table and post-release checks are retained. It does not relax tolerances,
accept unconverged iterates, change the solver or alter the uncertainty model.
Independent actual whole-arm collision geometry remains the physical endpoint.
Regression checks use all three saved rejected candidates and native collision
geometry, plus finite differences of the fixed-plane acceptance Jacobian.

The adapter is bound explicitly only within this new runner, and its identity
is saved in controller settings and a separate per-case receipt. No existing
controller/simulator file or completed-study source is edited. The failed
version-1 recording, freeze and stopped ledger remain unchanged.

Use the exact version-1 geometry, reference, retired seeds 770000002/770000102,
noise [1.5, 7.0) s and outage [4.4, 5.2) s. Reduce the remaining scope to
**four episodes**: S0 G-F/G-A, then combined S2 G-F/G-A. Including the retained
version-1 failure, this task attempts at most five episodes. There is no
standalone S1 test in this amendment and no fresh-seed evaluation.

The version-1 nominal 3 mm clearance, valid-passage, zero-rejection, complete
logging and two-solve margin-only intervention gates remain. Select the first
active nominal G-F object/obstacle update before the intervention. The two
solves change only frozen object-covariance margins (scales 1 and 4), retaining
the state, mean, objective, warm start and all other forecasts. Require at least
1 mm predicted x change and converged feasible solutions. Stop before fault
episodes if this gate fails. Stop this version on any numerical, nominal,
source-integrity or logging failure; no further automatic repair version.

Readiness requires all four cases, at least three accepted active object/
obstacle updates in each, noisy observations before/overlapping the passage,
and both outages starting during actual footprint occupancy before exit.
Fault-case physical outcomes are retained without requiring adaptation to win.
The common observation-loss guard may stop the arm; blind traversal is not
required. These are engineering checks on one reused pair, with no population
ranking, equivalence or calibrated collision-probability claim.
