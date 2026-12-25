# 9. Collision checking

*Level: intermediate. Needs: chapter 3. Code: [`src/plain/ch09_collision.cpp`](code/src/plain/ch09_collision.cpp),
[`src/roboplan/ch14_timing.cpp`](code/src/roboplan/ch14_timing.cpp) (part c).*

Collision checking is where a sampling planner spends most of its time (often 90 %), and where its guarantees end:
a planner is only as collision-free as its checker.

## Geometry and algorithms

- **Representations**: primitives (sphere, capsule, box, cylinder), convex meshes, non-convex meshes (decomposed into
  convex parts), point clouds, octrees (OctoMap) and signed distance fields (SDF/ESDF) for sensed worlds.
- **Broad phase** prunes pairs with bounding volumes (AABB trees, sweep-and-prune). The SRDF's disabled pairs skip
  links that always touch.
- **Narrow phase** on convex pairs: **GJK** gives distance (or intersection) by searching the Minkowski difference;
  **EPA** gives penetration depth. Coal (used by Pinocchio and roboplan) implements both, plus octrees.
- **Distance vs boolean**: a distance query costs more but tells how far you are, which enables safe steps (below),
  barrier functions (chapter 8) and optimisation (chapter 12).

## Checking an edge, not a point

A planner connects configurations by straight segments; it must check the *continuous* motion, but most check points
along it at a step size. Three experiments with a 2-link arm and a **4 cm thick wall**:

**(a) Fixed resolution can tunnel.** On 2,000 edges that really cross the wall, the share reported free is 0.70 % at a
0.2 rad step, 0.25 % at 0.1, 0.05 % at 0.05, and 0 % at 0.02 (demo). Rare, but a planner checks millions of edges.

**(b) Conservative advancement proves an edge free.** If no point of the robot moves faster than $\rho$ per unit of the
edge parameter, a step of $d(q)/\rho$ (with $d$ the clearance) cannot collide. For the arm, joint 1 moves points up to
$(l_1 + l_2)$ per radian, joint 2 up to $l_2$. Free edges are certified with **8.6 distance queries** on average, where a
0.02 rad sweep makes 137 point checks and still proves nothing.

**(c) Order matters.** Checking the midpoint first, then quarter points (bisection), finds a collision after **5.4
checks** on average versus **88.2** for a linear sweep. roboplan uses bisection by default
(`collision_check_use_bisection`).

**It happens in real planners.** In chapter 14, roboplan's shortcutter and TOPP-RA, both with their default 0.05 rad
check step, produced **2 of 20 shortcut paths and 5 of 80 trajectories that pass through a 4 cm shelf** (found by
re-checking at 0.001 rad). With a 0.005 rad step: none. Thin obstacles (shelves, table edges, poles) need fine steps,
padding, or continuous collision detection.

## Safety margins and padding

Inflate obstacles (or the robot) by a margin covering model error, tracking error and the edge-check gap; the price is
lost free space, which can close narrow passages (chapter 11). Mobile robots use a costmap's inflation radius; arms
use padding in the SRDF or a minimum-distance barrier.

## (Advanced) Continuous collision detection

Exact CCD computes the first time of contact along a motion: for translation analytically, for screw motions by
conservative advancement with bounds on motion (as in (b)), or by polynomial root finding for linear-interpolated
vertices. Libraries: FCL/Coal `continuousCollide`, Bullet's CCD. Swept-volume methods check the volume a link sweeps.
GPU planners (cuRobo, VAMP, which vectorises checks with SIMD) make dense checking cheap enough to be the default.

## Mirror

| idea | project code | result |
|---|---|---|
| bisection edge checks | roboplan `RRTOptions::collision_check_use_bisection` | on by default |
| tunnelling at 0.05 rad | roboplan shortcutter, TOPP-RA (chapter 14 demo) | 2/20 paths, 5/80 trajectories through a 4 cm shelf; none at 0.005 rad |
| octree worlds | roboplan `addOcTreeGeometry`, `RobotBodyFilter` | not used here yet |
