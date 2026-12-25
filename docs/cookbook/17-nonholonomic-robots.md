# 17. Mobile robots: kinematics and nonholonomic paths

*Level: intermediate. Needs: chapter 3. Code: [`src/plain/ch17_nonholonomic.cpp`](code/src/plain/ch17_nonholonomic.cpp).*

## Wheeled kinematics

| base | model | constraint |
|---|---|---|
| differential drive | $v = r(\omega_R + \omega_L)/2$, $\omega = r(\omega_R - \omega_L)/b$ | no sideways motion: $\dot x\sin\theta - \dot y\cos\theta = 0$ |
| car-like (Ackermann) | $\dot\theta = \frac{v}{L}\tan\delta$, $R_\min = L/\tan\delta_\max$ | no sideways motion + bounded curvature |
| omnidirectional (mecanum, omni wheels, swerve) | any $(v_x, v_y, \omega)$ | none (holonomic), but slip and lower efficiency |
| legged | holonomic in the plane at low speed | footholds instead (chapter 20) |

Wheel radius 5 cm, track 0.3 m, wheels at 8 and 10 rad/s: a circle of radius **1.350 m**, which the integrated motion
follows (demo). A car with a 2.7 m wheelbase and 35° steering turns on a **3.86 m** radius.

**Nonholonomic** means the velocity constraint cannot be integrated into a position constraint: a car can reach any
pose (it is controllable, by Chow's theorem: Lie brackets of the drive and steer fields span all directions), but not
along any path. Parallel parking is the Lie bracket in action.

## Dubins and Reeds–Shepp paths

For a car that only drives forward at bounded curvature $1/\rho$, the shortest path between two poses is one of six
words of at most three segments, arcs (L, R) and straights (S): LSL, RSR, LSR, RSL, RLR, LRL (Dubins 1957).
Reeds–Shepp (1990) allows reversing: 48 words, also closed form.

On 2,000 random queries in an 8 m box (ρ = 1 m), integrating each solution lands on its goal within 4e-12 (demo); words
used: LSL 531, RSR 537, LSR 299, RSL 345, RLR 135, LRL 153. Two consequences:

- The worst Dubins/straight-line ratio was **104**: near goals in awkward headings are far away. Euclidean distance is
  a poor heuristic for cars; use Dubins/Reeds–Shepp distance (as a heuristic in hybrid A*, or as the metric of an RRT).
- **Moving 0.5 m sideways** with the same heading costs **6.78 m** (LSL) for a forward-only car; a holonomic robot
  needs 0.5 m.

## Planning for nonholonomic robots

- **State lattices**: precomputed motion primitives that respect the kinematics, searched with A* (chapter 10).
- **Hybrid A\***: grid search over $(x, y, \theta)$ cells with continuous states inside, Reeds–Shepp shots to the goal
  (used in autonomous driving).
- **Kinodynamic RRT** with Dubins/Reeds–Shepp steering; **RRT\*** needs exact steering functions to rewire.
- **Path → controller**: pure pursuit, Stanley, or MPC (chapter 18).

## Mechanics and electronics of a mobile base

Traction, not torque, limits acceleration on many floors ($a \le \mu g$, less for driven wheels carrying part of the
weight); casters create disturbances; odometry from wheel encoders drifts with slip and wheel-radius error (1–5 % of
distance); IMUs give heading rate; lidar and cameras correct the drift (the SLAM cookbook). Battery voltage sets top
speed. A planner should assume tracking errors of centimetres and replan.

## Mirror

| idea | project code | result |
|---|---|---|
| diff-drive and Ackermann models | ir-sim robot kinematics | that book's chapter 2 |
| nonholonomic planning | ir-sim planning cookbook chapter 7 | separate demos |
| Dubins paths | `ch17_nonholonomic.cpp` | exact to 4e-12 |
