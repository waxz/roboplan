# 6. Forward kinematics

*Level: beginner +. Needs: chapter 2. Code: [`src/roboplan/ch06_fk.cpp`](code/src/roboplan/ch06_fk.cpp).*

Forward kinematics (FK) maps joint values to the pose of every link: $T_{0,\text{tool}}(q)$. Three ways to write it,
all equal (the demo checks this):

## 1. Denavit–Hartenberg (DH)

Each joint gets four numbers $(a, \alpha, d, \theta)$ and one matrix
$A_i = R_z(\theta_i) T_z(d_i) T_x(a_i) R_x(\alpha_i)$; $T = A_1 A_2 \cdots A_n$. Compact and still used in datasheets
(UR publishes DH tables), but there are two incompatible conventions (standard and modified/Craig), and frames are
forced onto the joint axes. For the planar 3R arm, DH equals the sum of link vectors to 1e-12.

## 2. Product of exponentials (PoE)

Write each joint as a **screw axis** $S_i = (\omega_i, v_i)$ in the base frame at $q = 0$ (unit axis $\omega_i$ through
point $p_i$: $v_i = -\omega_i \times p_i$), and the tool pose at zero $M$:

$$T(q) = e^{[S_1]q_1} e^{[S_2]q_2} \cdots e^{[S_n]q_n} M.$$

No frame per link is needed; any axis placement works. The demo reads the UR5's screw axes from Pinocchio at $q = 0$
and reproduces Pinocchio's FK at 1,000 random poses to **7e-16** (machine precision).

## 3. The kinematic tree (URDF, Pinocchio)

A URDF stores, per joint, a fixed placement from the parent and a motion about an axis; FK walks the tree from the root,
$^{0}T_i = {}^{0}T_{\lambda(i)}\, {}^{\lambda(i)}T_i^\text{fixed}\, \exp(\text{joint}_i(q_i))$. This handles branches
(two arms, four legs), floating bases and frames attached anywhere. Pinocchio computes all joint placements with
`forwardKinematics` and all frames with `framesForwardKinematics`: **0.39 µs per call for the UR5 in C++** (demo).

## Workspace

The **reachable** workspace is all positions the tool can reach; the **dexterous** workspace all positions it can reach
in every orientation, much smaller. Joint limits, self-collisions and singularities (chapter 7) carve both. For a
mobile manipulator the base extends the workspace (chapter 23); for a legged robot each foot's workspace limits footholds
(chapter 20).

## Mechanics behind the numbers

The kinematic parameters (link lengths, offsets) come from CAD; real robots differ by tenths of a millimetre to
millimetres (machining, assembly, gear compliance, thermal growth). Industrial robots are **calibrated**: the parameters
are identified from measured tool poses (laser tracker), lowering absolute error from millimetres to ~0.1 mm.
Repeatability (same command, same pose) is usually 10× better than absolute accuracy. A planner that needs absolute
accuracy (drilling, insertion) needs calibration or feedback from vision or force.

## Mirror

| idea | project code | result |
|---|---|---|
| tree FK | Pinocchio in roboplan's `Scene::forwardKinematics` | equal to Pinocchio (chapter 5 demo) |
| PoE | `ch06_fk.cpp` | equal to 7e-16 |
| legged FK (feet) | `real2sim/kinematics.py`, chapter 19 demo | ANYmal feet at ±0.516, ±0.318 m in the standing pose |
