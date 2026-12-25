# 8. Inverse kinematics

*Level: intermediate. Needs: chapter 7. Code: [`src/roboplan/ch08_ik.cpp`](code/src/roboplan/ch08_ik.cpp).*

Inverse kinematics (IK) finds joint values for a desired tool pose. A planner needs it to turn "grasp here" into a goal
configuration. Solutions can be none (out of reach), several (a 6-DoF arm has up to 16 analytic branches; the UR5 has
8), or infinitely many (redundant arms).

## Closed form

For special geometries, IK has formulas. 2R planar arm: $\cos q_2 = (x^2 + y^2 - l_1^2 - l_2^2)/(2 l_1 l_2)$, two signs
give **elbow up and elbow down**; for (1.2, 0.7) m: (−4.2°, 79.6°) and (64.8°, −79.6°), both exact (demo). Arms with
three intersecting wrist axes (most industrial arms, the UR family) decouple into position and orientation sub-problems.
IKFast generates such solvers automatically. Closed form is fast (µs) and returns *all* branches, which a planner needs
to choose the best goal (roboplan's `planToAny` plans to several IK solutions at once).

## Iterative IK

Minimise the pose error $e = \log(T(q)^{-1}T_\text{goal}) \in \mathbb{R}^6$ by repeated linearisation, with the
Jacobian of the log error $J_e = J_{\log}(T^{-1}T_\text{goal})\,J_\text{LOCAL}$:

| method | step | behaviour |
|---|---|---|
| Jacobian transpose | $\Delta q = \alpha J_e^\top e$ | gradient descent; no inverse; slow |
| Newton / Gauss–Newton | $\Delta q = J_e^+ e$ | fast near the solution; erratic near singularities |
| damped least squares (Levenberg–Marquardt) | $\Delta q = J_e^\top(J_eJ_e^\top + \lambda I)^{-1}e$ | robust; standard |

On the UR5, 100 reachable goals, one random start each, 200 iterations, steps limited to 0.5 rad:

| solver | solved | median iterations | time per goal (C++) |
|---|---|---|---|
| Jacobian transpose | 0 % | – | 0.24 ms |
| Newton | 34 % | 18 | 0.45 ms |
| DLS | 30 % | 16 | 0.26 ms |
| DLS, **joint limits ignored** | **86 %** | 16 | 0.08 ms |
| roboplan `SimpleIk`, 5 random restarts (limits + collisions) | 82 % | | 3.9 ms |
| roboplan `SimpleIk`, 50 restarts | **100 %** | | 4.2 ms |

Two lessons. (1) **Joint limits trap local solvers**: this UR5 model limits every joint to ±π, and clipping the iterate
at a limit stalls it on the wrong side; the same solver without limits solves 86 %. (A real UR5 has ±2π, which would
help; the model's limits are what the planner sees.) (2) **Random restarts are the cheap fix**: from 82 % to 100 % at
little extra time, because most failures are bad starts, not unreachable goals.

## IK as optimisation: tasks, priorities, barriers *(advanced)*

Modern IK (Pink, PlaCo, roboplan's **OInK**) solves a small QP at every control step:

$$\min_{\Delta q}\ \sum_k w_k \|J_k\Delta q - \alpha_k e_k\|^2 + \mu\|\Delta q\|^2 \quad \text{s.t.}\ q_\min \le q + \Delta q \le q_\max,\ |\Delta q| \le \dot q_\max\,dt,\ \text{barriers}.$$

- **Tasks**: frame poses, posture (a `ConfigurationTask` toward a rest pose), CoM, relative poses (bimanual).
- **Priorities**: a lower-priority task acts only in the nullspace of higher ones ($N = I - J_1^+J_1$), so a posture
  task never disturbs the tool.
- **Constraints vs barriers**: hard limits are constraints; *control barrier functions* $\dot h \ge -\gamma h$ keep a
  safety function $h(q) \ge 0$ (distance to self-collision, to an obstacle, to a position limit) by slowing the
  approach rather than stopping at it. OInK has `SelfCollisionBarrier` and `PositionBarrier`.
- This is the same structure as a whole-body controller for a legged robot (chapter 21), with velocities instead of
  accelerations and forces.

## Choosing an approach

| need | use |
|---|---|
| all solutions, a fixed 6-DoF arm | analytic / IKFast |
| one solution near a seed, quickly | DLS with restarts (`SimpleIk`, TRAC-IK, KDL) |
| teleoperation, servoing, redundancy, collision avoidance | QP IK (OInK, Pink) at the control rate |
| an IK goal for a planner | several solutions → `planToAny` |

## Mirror

| idea | project code | result |
|---|---|---|
| DLS + restarts | roboplan `SimpleIk` | 100 % on 100 UR5 goals with 50 restarts |
| QP IK with barriers | roboplan `Oink` | not demonstrated here yet |
| leg IK | `real2sim/kinematics.py` | used for ANYmal replay |
