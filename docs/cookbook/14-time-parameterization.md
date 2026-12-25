# 14. From path to trajectory: time parameterisation

*Level: intermediate → advanced. Needs: chapter 11. Code: [`src/roboplan/ch14_timing.cpp`](code/src/roboplan/ch14_timing.cpp).*

A planner returns a **path** (geometry); a robot needs a **trajectory** $q(t)$ with velocities and accelerations
within limits, sampled at its control rate. Splitting the two (path first, timing second) is standard for arms.

## Profiles for one axis

**Trapezoidal velocity**: accelerate at $a$, cruise at $v$, decelerate. Duration $T = D/v + v/a$ if
$D > v^2/a$, otherwise triangular $T = 2\sqrt{D/a}$. For D = 1 m, v = 1 m/s, a = 2 m/s²: **1.50 s**; for D = 0.2 m:
**0.63 s**, never reaching v (demo; simulated bang-coast-bang arrives at 1.500 s).

**S-curve** (jerk-limited, 7 segments): smoother, excites fewer vibrations; industrial controllers use it. **Ruckig**
computes jerk-limited, time-optimal profiles from any state online, in microseconds; good for reactive motion.

**Multi-axis synchronisation**: scale all joints to the slowest one's duration so they start and stop together, which
keeps a straight joint-space line straight.

## Time-optimal path parameterisation (TOPP)

Given the path $q(s)$, $s \in [0, 1]$, find $s(t)$. With $x = \dot s^2$ and $u = \ddot s$:

$$\dot q = q'(s)\dot s, \qquad \ddot q = q'(s)\,u + q''(s)\,x.$$

Joint velocity limits bound $x$; acceleration (or torque) limits are **linear in $(u, x)$** at each $s$. So the problem
lives in the 2-D phase plane $(s, \dot s)$: go as fast as possible under the *maximum velocity curve*, accelerating
maximally forward and braking maximally backward (Bobrow 1985; Shin & McKay 1985; Pham's TOPP). **TOPP-RA** (Pham &
Pham 2018) discretises $s$ and computes *reachable* and *controllable* sets by small LPs: robust where the numerical
integration methods fail at singular points.

The demo implements the forward–backward pass on a 2-joint path that sweeps straight with a wiggle in the middle,
|q̇| ≤ 2 rad/s, |q̈| ≤ 5 rad/s²:

![TOPP](figures/topp.png)

**2.18 s** time-optimal (peak velocity 0.987 of the limit, acceleration 1.000), against **3.37 s** for the single
constant path speed that is safe everywhere (65 %). The speed drops only where the wiggle's curvature makes
acceleration bind, and nowhere else. (A first version evaluated the acceleration bounds at a point not yet known to be
feasible and returned NaN; the bounds must be taken at the known point.)

## roboplan's TOPP-RA, and what to check

roboplan wraps `toppra` and offers four ways to turn waypoints into a curve before timing:

| mode | geometry | median duration (20 UR5 paths) |
|---|---|---|
| Hermite | cubic, zero velocity at every waypoint: exact path, stops at each corner | 2.92 s |
| Cubic | cubic spline through waypoints; may overshoot (collision-checked, falls back to Hermite) | **2.49 s** |
| Adaptive | cubic, adds midpoints near collisions | – |
| LinearBlend | straight segments + circular blends within a deviation | 2.80 s |

Checked on every trajectory sample: velocities stay within limits (peak ratio 1.000) and accelerations derived from the
positions too (1.000). Two findings:

- **Collisions through thin obstacles**: with the default 0.05 rad check step (RRT, shortcutter, adaptive spline),
  **2 of 20 shortcut paths and 5 of 80 trajectories pass through the 4 cm shelf** when re-checked at 0.001 rad;
  with 0.005 rad, none (chapter 9).
- **Reported accelerations**: in 2 samples per run (at waypoints of the Hermite/Cubic trajectories) the *reported*
  acceleration is 3.8–4.2× the limit while the positions' own second difference stays within it. A feed-forward
  controller reading the acceleration field would see a spike. Observed, not yet explained; worth an upstream issue.

## (Advanced) Beyond kinematic limits

- **Torque limits**: $\tau = M(q)\ddot q + C(q,\dot q)\dot q + g(q)$ is also linear in $(u, x)$ along a path,
  so TOPP-RA handles torque limits directly (chapter 15 shows why kinematic limits are not enough).
- **Contact and friction** constraints for legged robots and grasped objects are linear in $(u, x)$ too, if the contact
  forces are decision variables.
- **Jerk limits** break the 2-D structure (the state becomes $(s, \dot s, \ddot s)$); approaches: smooth the path,
  then time it (as roboplan's LinearBlend), or optimise with jerk directly.
- **Robustness**: a time-optimal trajectory saturates some limit at every instant, leaving no margin for tracking
  feedback; scale limits to 80–90 % (`velocity_scale`, `acceleration_scale` in roboplan).

## Mirror

| idea | project code | result |
|---|---|---|
| TOPP-RA with four modes | roboplan `PathParameterizerTOPPRA` | durations above; limits respected; thin-obstacle tunnelling at default step |
| own TOPP | `ch14_timing.cpp` | 65 % of the uniform-speed time |
