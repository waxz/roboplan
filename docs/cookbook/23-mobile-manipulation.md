# 23. Mobile manipulation and whole-body planning

*Level: advanced. Needs: chapters 8, 17, 21. Code: [`src/plain/ch23_mobile_manip.cpp`](code/src/plain/ch23_mobile_manip.cpp).*

A mobile manipulator (TIAGo, Stretch, Spot or ANYmal with an arm, a humanoid) has more degrees of freedom than its task:
base and arm can both move the hand. Planning must decide who moves, and plan base and arm either separately or
together.

## Redundancy resolution

The demo: a planar base $(x, y, \theta)$ carrying a 2-link arm (0.5 + 0.4 m), reaching a point 3.2 m away: 5 DoF for a
2-D task. Weighted damped least squares, $\Delta q = W^{-1}J^\top(JW^{-1}J^\top + \lambda I)^{-1}e$, with weight $w_b$ on
the base:

| base weight | base travel | arm travel | worst $\lvert\sin q_2\rvert$ (1 = well-conditioned) |
|---|---|---|---|
| 0.1 (cheap base) | 2.40 m | 0.08 rad | 0.90 |
| 100 (expensive base) | 2.29 m | 1.58 rad | **0.00** (arm stretched to its singularity) |
| 100 + nullspace posture task | 2.32 m | | 0.16 |

An expensive base makes the arm reach as far as it can, into the stretched singularity (chapter 7); a secondary task
in the nullspace ($(I - J^+J)z$ pushing the elbow toward 90°) keeps it conditioned at almost no cost to the task. The
weights encode real costs: base motion is slow, imprecise (odometry) and needs free floor; arm motion is fast and
precise.

## Strategies

| strategy | how | trade-off |
|---|---|---|
| sequential | drive to a base pose (chosen by inverse reachability maps), then plan the arm | simple; suboptimal; needs good base pose selection |
| whole-body planning | one planner in the joint $SE(2)\times\mathbb{R}^n$ space | complete but high-dimensional; nonholonomic base |
| whole-body control | QP IK/WBC with base and arm tasks (chapters 8, 21) | reactive; local |
| legged manipulators | add balance (CoM, contact forces) to the WBC; the arm's forces move the CoM | ANYmal + arm, Spot Arm |

## Task and motion planning (TAMP) *(advanced)*

Real tasks chain discrete decisions (which object, which grasp, where to place, in what order) with continuous motion.
TAMP (PDDLStream, logic-geometric programming, sampling-based TAMP) searches over action sequences while checking motion
feasibility; grasps and placements are sampled, motions planned by the methods of this book. Learned components
(language models proposing plans, learned feasibility predictors) are an active research area; verifying their plans
with geometric planners is the safe combination.

## Mirror

| idea | project code | result |
|---|---|---|
| bimanual / mobile manipulation | roboplan examples `example_bimanual_pick_and_place.py`, `example_tiago_pro_handover.py` | not run here |
| whole-body redundancy | `ch23_mobile_manip.cpp` | posture task keeps the arm conditioned |
