# 13. Constrained planning

*Level: advanced. Needs: chapters 8, 11. Code: [`src/roboplan/ch13_constrained.cpp`](code/src/roboplan/ch13_constrained.cpp).*

Many tasks restrict *how* the robot moves: carry a glass upright, slide a drawer along its rail, keep two hands on one
box, keep a camera pointed at a target, keep the CoM over the feet. The valid configurations form a lower-dimensional
**manifold** (or a thin region) in $\mathcal{C}$, which uniform sampling hits with probability zero.

## Approaches

| approach | how | examples |
|---|---|---|
| **projection** | sample anywhere, project onto the constraint by Newton/DLS steps on the constraint error | CBiRRT2 (Berenson et al. 2009), roboplan |
| tangent-space sampling | sample in the tangent space, then project | AtlasRRT, TB-RRT |
| atlas | cover the manifold with charts | Atlas-RRT (Jaillet & Porta) |
| parameterisation | plan in coordinates that satisfy the constraint by construction | closed chains with explicit parameterisation |
| optimisation | constraints as equalities in TrajOpt/KOMO | chapter 12 |

roboplan expresses constraints as **Task Space Regions**: bounds on the six coordinates (x, y, z, roll, pitch, yaw) of a
frame relative to a region frame; equal bounds pin, infinite bounds free. Its `ConstraintProjector` stacks only the
*violated* coordinates (an all-zero row for an unbounded coordinate would demand it not move), and its RRT walks toward
samples in short hops, projecting after each.

## The demo: gripper pointing down

UR5, `tool0` z axis down, roll and pitch within ±5°, yaw free.

- **The box is not a cone.** ±5° on roll *and* pitch allows a total tilt of up to $\arccos(\cos^2 5°) = 7.07°$. A first
  version of the demo asserted 5° and failed; roboplan's documentation says the same.
- **Projection works from anywhere**: 148 of 200 random configurations were pulled onto the constraint, collision-free.
- **The constraint splits the space.** Between random constrained pairs, constrained RRT-Connect solved only **4/20**
  within 1 s; only 6 of the 20 pairs even shared the same elbow/wrist branch. For a 6-DoF arm, fixing two rotations leaves
  a 4-D set whose components correspond to IK branches; going from one to another would need the gripper to tip over.
  No planning time fixes that: pick goals on the start's branch (or allow a regrasp).
- **Pairs near the home pose** (same branch): constrained RRT-Connect solved 20/20 in 0.4 ms median, keeping the tilt
  ≤ 7.08° along densely interpolated paths (0.01° above the bound: the straight segment between two projected
  configurations drifts off the curved constraint, covered by the tolerance). Unconstrained planning for the same pairs
  tipped the gripper by 21.8° (median of the worst tilt per path).
- **Shortcutting must use the constraint**: with it, tilt stayed ≤ 7.08°. Without it, in this case, no path left the
  box (0/20): ±5° leaves slack, and straight shortcuts between nearby constrained configurations stay inside. With pinned
  constraints (two hands on a box) straight shortcuts almost never satisfy them.

## Practical rules

- Start and goal must already satisfy the constraint; project them first (roboplan reports an error otherwise).
- Tolerance and step size go together: drift between projected nodes grows with the square of the step.
- Budget many more nodes: every projected hop becomes a node.
- Expect disconnected components; check them (by IK branch) before blaming the planner.

## (Advanced) Theory

Projection-based RRTs are probabilistically complete under conditions on the projection operator (Kingston, Moll &
Kavraki, "Sampling-based methods for motion planning with constraints", 2018, a survey). Closed kinematic chains
(parallel robots, bimanual holding) create singular configurations where the constraint manifold itself is not smooth;
planners must detect and avoid them or handle the change of dimension.

## Mirror

| idea | project code | result |
|---|---|---|
| TSR constraints, projection | roboplan `PoseConstraint`, `ConstraintProjector` | 148/200 projected |
| constrained RRT + shortcutting | roboplan `RRT::plan(..., constraints)`, `PathShortcutter::shortcut(path, constraints)` | 20/20 near home; 4/20 random pairs (components) |
