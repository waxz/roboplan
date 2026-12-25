# 19. Legged robots: floating base, contacts, stability

*Level: intermediate → advanced. Needs: chapters 7, 15. Code:
[`src/pinocchio/ch19_legged_static.cpp`](code/src/pinocchio/ch19_legged_static.cpp) (ANYmal D GrandTour, 64.49 kg).*

## What is different about legs

A legged robot's base is not bolted to anything: its configuration is $q = (\text{base pose} \in SE(3), q_j \in \mathbb{R}^{12})$
and its velocity has 6 + 12 components, but only the 12 joints have motors. The equations of motion split:

$$\underbrace{M_b\ddot q + h_b}_{6\ \text{base rows}} = J_{c,b}^\top f, \qquad M_j\ddot q + h_j = \tau + J_{c,j}^\top f.$$

The base rows have **no actuator**: the body moves only through contact forces $f$, which must push ($f_z \ge 0$) and stay
in friction cones. Everything in legged planning follows from this: where to put feet, how to move the CoM, which
forces to ask for.

## The robot

The project's ANYmal D + Boxi model compiles to **64.49 kg**, nq = 19 (base position + quaternion + 12 joints), nv = 18.
Standing pose (hip flexion ±0.6 rad, knee ∓1.2 rad): base 0.503 m high, CoM at (0.036, −0.003, 0.506) m, feet at
x = ±0.516 m, y = ±0.318 m. Actuators: ANYdrive SEAs, 80 N m limit, 8.5 rad/s (URDF).

## Static stability

A robot standing still is stable if its CoM projects inside the **support polygon** (convex hull of the feet). Margin =
distance from that projection to the nearest edge:

- four feet: **0.314 m**;
- lift the left front foot without moving: **−0.016 m**, outside the triangle; it would tip. The CoM must first move
  **0.078 m** toward the other three feet for a 5 cm margin. A static (crawl) gait is a sequence of such shifts.

## Contact forces and joint torques from the floating-base equations

Standing still, the equations reduce to $g(q) = S^\top\tau + J_c^\top f$. Solve the 6 base rows for $f$ (minimum norm
over the 12 force components), then the 12 joint rows give $\tau = g_j - J_{c,j}^\top f$ (demo, with
`LOCAL_WORLD_ALIGNED` foot Jacobians):

- vertical forces 167.4 / 145.5 / 170.8 / 149.0 N (LF, LH, RF, RH), summing to **632.7 N = m g** exactly;
- left front knee **50.2 N m**, hip flexion 28.5 N m: within 80 N m;
- on three feet without shifting the CoM, the solution needs a **foot pulling with −18.4 N** (impossible) and a joint at
  102 N m (over the limit). Statics alone tells you the CoM shift is required.

**Mechanics: crouching costs torque.** The knee torque grows as the robot lowers itself: 40.4 N m at 0.585 m base
height, 50.2 at 0.503, 58.0 at 0.400, 63.5 N m at 0.282 m (1.57×). The weight is the same; the lever arm of the ground
force about the knee grows. Low stances (under obstacles, for stability) eat actuator margin, and heat (motor
cookbook ch. 12).

## Dynamic stability

Walking and running robots are rarely statically stable: a trot has two feet on the ground, a line, not a polygon
(chapter 21 shows it cannot hold the CoM unless the body rotates). Criteria:

- **ZMP** (zero-moment point; equals the centre of pressure): the point on the ground where the contact forces' moment
  has no horizontal component. It must lie in the support polygon; for flat ground and a point mass,
  $p = x_\text{CoM} - \frac{z_c}{g}\ddot x_\text{CoM}$ (chapter 20).
- **Capture point** $\xi = x + \dot x/\omega$, $\omega = \sqrt{g/z_c}$: where to step to come to rest. The basis of
  push recovery.
- **Centroidal dynamics**: $\dot l = \sum f_i + m g$, $\dot k = \sum (p_i - c)\times f_i$ (linear and angular momentum
  about the CoM); exact for any multibody, and the model of most legged MPC (chapter 21).

## Electronics and sensing

Base state comes from **state estimation**: IMU + leg kinematics (feet in contact are fixed points) in an EKF/UKF;
contact detection from joint torques or foot sensors. Drift in height and orientation matters more than in a wheeled
robot: a wrong pitch estimate tilts the whole plan. Perception (elevation maps from lidar or depth cameras) supplies
footholds.

## Mirror

| idea | project code | result |
|---|---|---|
| ANYmal model and mass | `real2sim.robot_model.anymal_d_grandtour()`, `code/include/mc/anymal.hpp` | 64.49 kg in both |
| contact forces from data | `real2sim/force_analysis.py`, `real2sim/balance.py` | used on GrandTour logs |
| standing statics | `ch19_legged_static.cpp` | 50.2 N m knee; 3-foot stance needs a CoM shift |
