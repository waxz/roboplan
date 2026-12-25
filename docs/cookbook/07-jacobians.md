# 7. Jacobians, singularities and manipulability

*Level: intermediate. Needs: chapter 6. Code: [`src/plain/ch07_jacobian.cpp`](code/src/plain/ch07_jacobian.cpp).*

## The Jacobian

The Jacobian maps joint velocities to the tool's velocity: $\dot x = J(q)\dot q$. For a revolute joint $i$, its column
is $z_i \times (p_\text{tool} - p_i)$ for linear velocity and $z_i$ for angular velocity. The demo's analytic Jacobian
of the 2-link arm matches central differences to 3e-10.

By duality (virtual work) it also maps tool forces to joint torques: $\tau = J^\top F$. This is how a legged robot
computes the joint torques for a desired foot force (chapter 19) and how impedance control renders a Cartesian spring
(chapter 16).

**Which frame?** A 6-D Jacobian depends on the frame in which the twist is expressed. Pinocchio offers `LOCAL` (tool
frame), `WORLD` (spatial, at the world origin) and `LOCAL_WORLD_ALIGNED` (tool origin, world axes). Mixing them is
the most common Jacobian bug; chapter 8's IK uses `LOCAL` with a matching `log6` error, chapter 19 uses
`LOCAL_WORLD_ALIGNED` for foot forces in world axes.

## Singularities

Where $J$ loses rank the tool cannot move in some direction, and the inverse mapping blows up. Types for a 6-DoF arm:
*boundary* (arm stretched: the 2-link arm at $q_2 = 0$), *interior* (axes aligned: UR5 wrist when $q_5 = 0$, shoulder
when the wrist centre is above the base axis).

**Manipulability** $w = \sqrt{\det(JJ^\top)}$ measures distance from singularity; for the 2-link arm
$w = l_1 l_2 |\sin q_2|$ (demo, to 2e-9): best at $q_2 = ±90°$, zero when stretched or folded.

![manipulability](figures/manipulability.png)

## What a singularity does to a motion

Asking the 2-link arm for 0.1 m/s along its own length (the lost direction):

| $q_2$ | joint speed, pseudo-inverse | joint speed, DLS ($\lambda$ = 0.05) | DLS task error |
|---|---|---|---|
| 30° | 0.46 rad/s | 0.43 rad/s | 5.1 % |
| 10° | 1.41 | 0.94 | 33.1 % |
| 3° | 4.70 | 0.72 | 84.7 % |
| 1° | 14.11 | 0.28 | 98.0 % |
| 0.3° | **47.02** | 0.08 | 99.8 % |

The pseudo-inverse $J^+$ demands joint speeds growing as $1/q_2$; no motor delivers them, and a velocity-limited
controller then follows a different path. **Damped least squares** $\dot q = J^\top(JJ^\top + \lambda^2 I)^{-1}\dot x$
stays bounded by giving up the impossible part of the task. Cartesian planners must therefore either avoid
singularities (roboplan's Cartesian planner reports where IK fails), slow down near them, or accept path deviation.

## (Advanced) Beyond rank

- **Condition number** $\sigma_\max/\sigma_\min$ and the **velocity/force ellipsoids** (singular vectors of $J$) show the
  direction in which the arm is weak; the force ellipsoid is the inverse of the velocity ellipsoid.
- **Dynamic manipulability** weights by the inertia matrix: $J M^{-1} J^\top$ (accelerations per torque).
- **Kinematic redundancy** (7-DoF arms, mobile manipulators): $\dot q = J^+\dot x + (I - J^+J)z$; the nullspace term $z$
  can maximise manipulability or avoid limits without disturbing the tool (chapters 8, 23).

## Mirror

| idea | project code | result |
|---|---|---|
| frame Jacobians | roboplan `Scene::computeFrameJacobian` (Pinocchio) | used by `SimpleIk`, `Oink`, constraint projection |
| foot Jacobians, $\tau = -J^\top f$ | chapter 19 demo; `real2sim/force_analysis.py` | standing torques of ANYmal |
