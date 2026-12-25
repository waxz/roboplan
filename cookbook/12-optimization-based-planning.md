# 12. Optimization-based planning

*Level: advanced. Needs: chapters 7, 9. Code: [`src/plain/ch12_optimization.cpp`](code/src/plain/ch12_optimization.cpp).*

## Trajectory optimisation

Represent the trajectory as waypoints $\xi = (q_1, \dots, q_T)$ (or spline coefficients) and minimise

$$U(\xi) = \underbrace{\tfrac12 \xi^\top A \xi + b^\top \xi}_\text{smoothness} + \lambda\underbrace{\sum_t c(x(q_t))\,\|\dot x_t\|}_\text{obstacle cost}$$

subject to joint limits and endpoints. $A = K^\top K$ with $K$ a finite-difference matrix penalises velocity (or
acceleration). The obstacle cost $c$ comes from a signed distance field: zero beyond a margin $\epsilon$, growing as the
robot approaches and penetrates.

| method | idea |
|---|---|
| **CHOMP** (Ratliff et al. 2009) | covariant gradient descent: precondition by $A^{-1}$ so updates are smooth; obstacle gradient projected orthogonal to the motion |
| **STOMP** (Kalakrishnan et al. 2011) | gradient-free: sample noisy trajectories, weight by cost |
| **TrajOpt** (Schulman et al. 2013) | sequential convex optimisation with trust regions; collisions as hinge constraints on signed distance (convex-convex, continuous-time) |
| **GPMP2** | trajectory as a Gaussian process; factor-graph inference |
| **KOMO**, **cuRobo** | k-order Markov optimisation; GPU-parallel many seeds + L-BFGS + collision via spheres |

## What the demo shows

A point robot from (0, 0) to (1, 1) with a disc of radius 0.2 on the straight line and two smaller discs beside it,
CHOMP-style updates (smoothness metric preconditioning, obstacle gradient projected orthogonally to the path):

- From the **straight line**, the optimiser never leaves collision (clearance −0.200 m): by symmetry the gradient has no
  sideways component. Gradient methods need a start that breaks symmetry.
- From a line **bent 5 cm** to one side: collision-free, clearance 0.116 m, length 1.849.
- From 50 random bends: **all 50 collision-free**, but lengths **1.738 to 1.910 m**: different starts end in different
  local optima (around the outside vs between the discs). Optimisation is fast and smooth, and neither complete nor
  globally optimal.

Two mistakes made while writing the demo, both classic:

1. **Checking only waypoints.** Without projecting the obstacle gradient orthogonally to the motion, waypoints *slide
   along the path* out of the obstacle, the segments between them still cross it, and a waypoint-only check reports
   success. Always check the continuous trajectory.
2. **Unstable weighting.** CHOMP multiplies the obstacle term by the speed $\|\dot x\|$ (so the cost is an arc-length
   integral). With a large weight this produced converged zig-zag paths up to 5 m long: zig-zags raise the speed, which
   raises the push. Without the speed factor and with a moderate weight, paths are smooth.

## Using optimisation well

- **Seed it** with a sampling planner's path (RRT-Connect + optimisation is a standard hybrid), or with many random
  seeds in parallel (cuRobo).
- **Constraints** (end-effector pose, joint limits) via augmented Lagrangian or SQP rather than penalties.
- **Time**: optimise durations too (time-scaled variables) or time-parameterise afterwards (chapter 14).

## (Advanced) Directions

- **Graphs of convex sets (GCS)** (Marcucci et al. 2023): decompose free space into convex regions (IRIS), then solve a
  mixed-integer convex program whose convex relaxation is often tight: global optimality with collision avoidance in
  moderate dimension.
- **Contact-implicit optimisation**: the same machinery with complementarity constraints plans manipulation and
  locomotion contacts (chapter 21).
- **Differentiable simulation and learned costs**; **diffusion models** as trajectory priors (Motion Planning
  Diffusion, chapter 22) blend sampling's diversity with optimisation's refinement.

## Mirror

| idea | project code | result |
|---|---|---|
| CHOMP-style optimisation | `ch12_optimization.cpp` | two local optima; symmetric start stuck |
| optimisation in roboplan | `Oink` (QP per step), Cartesian planner | no trajectory optimiser in roboplan yet |
