# 18. The mobile robot planning stack

*Level: intermediate. Needs: chapters 10, 17. Code: [`src/plain/ch18_mobile_local.cpp`](code/src/plain/ch18_mobile_local.cpp).
Multi-robot planning, MAPF, task allocation: the ir-sim planning cookbook.*

## Layers

```
map (SLAM / prior)  ->  costmap (obstacle + inflation layers)  ->  global planner (A*, Theta*, hybrid A*)   1-5 Hz
                                                               ->  local planner / controller (DWA, TEB, MPPI, pure pursuit)   10-50 Hz
                                                               ->  base velocity controller (wheel PID)   100 Hz-1 kHz
```

Nav2 (ROS 2) is this stack: costmap layers, planner and controller servers, behaviour trees for recovery.

## Path following: pure pursuit

Steer toward a point on the path one look-ahead distance $L$ ahead: curvature $\kappa = 2y_\text{lateral}/L^2$. On a
sine path at 1 m/s (demo):

| look-ahead | RMS cross-track error | max |
|---|---|---|
| 0.3 m | 0.001 m | 0.002 m |
| 0.6 m | 0.008 | 0.011 |
| 1.0 m | 0.037 | 0.046 |
| 2.0 m | **0.210** | 0.305 |

Long look-ahead cuts corners; short look-ahead tracks closely in this ideal simulation but oscillates on a real base
with delay, slip and noisy localisation. Regulated pure pursuit (Nav2) adapts $L$ and speed to curvature.

## Local planning: the dynamic window approach (DWA)

Sample velocity commands $(v, \omega)$ reachable within one control period (the *dynamic window* set by acceleration
limits), roll each out for a horizon, discard those that come too close to obstacles, score the rest, apply the best.

Twenty random fields of 25 discs, goal 10 m away (demo):

| | reached goal | collisions |
|---|---|---|
| DWA alone | **10 / 20** | 0 |
| DWA following a carrot 1.5 m ahead on a global A* path (0.1 m grid, inflated 0.3 m) | **20 / 20** (median 12.7 s) | 0 |

Behind a U-shaped trap, DWA alone is stuck; with the global path it gets around in 13.0 s.

DWA is only as good as its score, and the first two versions of this demo failed instructively:

1. A **heading-angle** term (face the goal at the end of the rollout) plus an uncapped clearance term: the robot **stood
   still** next to the first obstacle. Moving lowered clearance by more than the speed term rewarded.
2. Clearance capped, speed weighted more: the robot stopped whenever an obstacle was dead ahead, because turning away
   lost more heading score than moving gained.
3. **Progress** (distance to goal at the end of the rollout) + capped clearance + speed: moves, but still falls into
   local minima half the time. Only a global path fixes that.

## Other local planners

- **TEB** (timed elastic band): optimises a short trajectory with time; handles car-like kinematics.
- **MPC / MPPI**: sampling-based MPC with thousands of rollouts on a GPU (Nav2's MPPI controller); costs as in DWA but
  over a longer horizon with smoothing.
- **Velocity obstacles, ORCA**: reciprocal avoidance among moving agents; **social force** models for crowds; **control
  barrier functions** as a safety filter (ir-sim has examples of each).

## (Advanced) Planning among people and uncertainty

Moving obstacles need prediction (constant velocity, learned trajectory forecasting) and planning in space-time;
uncertainty in localisation needs belief-space planning or conservative inflation. Socially aware navigation (passing
sides, comfort distances) and multi-robot coordination are open fields; the planning cookbook measures multi-robot
methods.

## Mirror

| idea | project code | result |
|---|---|---|
| global + local planning | ir-sim `usage/20_path_planning`, `19_orca_world`, `21_cbf_world`, `23_sfm_world` | examples |
| multi-robot | ir-sim `usage/28_mapf_eval` (LaCAM, PIBT, CBS) and its cookbook | measured there |
| DWA failure modes | `ch18_mobile_local.cpp` | 10/20 alone, 20/20 with a global path |
