# 2. Rotations and rigid transforms

*Level: beginner. Needs: vectors and matrices. Code: [`src/plain/ch02_rotations.cpp`](code/src/plain/ch02_rotations.cpp).*

## Rotation matrices

A rotation is a 3×3 matrix $R$ with $R^\top R = I$ and $\det R = 1$: the group $SO(3)$. Its columns are the rotated
frame's axes written in the old frame. Composition is multiplication, and **order matters**: $R_z(90°)R_x(90°)$ and
$R_x(90°)R_z(90°)$ are **120.0° apart** (demo).

A rigid transform $T = \begin{bmatrix} R & p \\ 0 & 1\end{bmatrix} \in SE(3)$ maps points from frame $b$ to frame
$a$: $x_a = R x_b + p$. Read $T_{ab}$ as "pose of $b$ in $a$"; chains compose as $T_{ac} = T_{ab}T_{bc}$ (inner
indices cancel). The inverse is $\begin{bmatrix} R^\top & -R^\top p \\ 0 & 1 \end{bmatrix}$, not anything simpler.

## Parameterisations and their traps

| | numbers | trap |
|---|---|---|
| matrix | 9 | must be re-orthonormalised after integration |
| roll-pitch-yaw (URDF, ROS, Pinocchio: $R = R_z(y)R_y(p)R_x(r)$) | 3 | singular at pitch ±90° (gimbal lock); many conventions exist |
| axis-angle / rotation vector $\omega$ | 3 | not unique at 180° |
| unit quaternion $(w, x, y, z)$ | 4 | $q$ and $-q$ are the same rotation (double cover); Eigen stores $(x,y,z,w)$ |

**Gimbal lock, measured.** Turning the body by 0.0057° moves roll/yaw by 0.8× that at pitch 0, 8.8× at 85.9°, 62× at
89.4°, **610× at 89.94°**. At exactly 90°, roll + d and yaw + d give the same rotation: one degree of freedom is lost.
Never put Euler angles into a controller or a planner's distance near that pitch; roboplan's pose constraints warn
about the same singularity.

## Exponential coordinates: the Lie group view

A rotation vector $\omega$ (axis × angle) maps to a rotation by the exponential (Rodrigues' formula):

$$R = \exp([\omega]_\times) = I + \sin\theta\, K + (1-\cos\theta)K^2,\quad K = [\omega/\theta]_\times,\ \theta = \|\omega\|.$$

$\log$ is its inverse for $\theta < \pi$. The tangent space (angular velocities) is $\mathfrak{so}(3)$; for $SE(3)$ the
twist $(\omega, v)$ lives in $\mathfrak{se}(3)$ and $\exp$ gives a screw motion (chapter 6). These are what Pinocchio's
`exp3/log3/exp6/log6` compute; our implementation matches Eigen's `AngleAxis` to 1e-12.

Why it matters for planning:

- **Distances**: the angle between rotations is $\|\log(R_a^\top R_b)\|$, a true metric on $SO(3)$.
- **Interpolation**: slerp $q(t) = \frac{\sin((1-t)\Omega)}{\sin\Omega}q_0 + \frac{\sin(t\Omega)}{\sin\Omega}q_1$ follows
  the geodesic at constant angular speed. Interpolating Euler angles instead, between two poses 37.4° apart, travels
  **330.3°, 8.8× the geodesic** (demo). Cartesian planners interpolate orientation with slerp (roboplan does).
- **Errors for IK and control**: use $\log(T^{-1}T_\text{goal})$, a 6-vector in the tangent space, with its own
  Jacobian `Jlog6` (chapter 8).

## (Advanced) Calculus on manifolds

Optimisation over poses (trajectory optimisation, pose graphs, MPC with an orientation state) works in local
coordinates: perturb $R \leftarrow R\exp([\delta]_\times)$ ("right" perturbation, body frame) or
$\exp([\delta]_\times)R$ (left, world frame), differentiate in $\delta$, and retract. Mixing left and right Jacobians
is a classic bug: Pinocchio's `LOCAL`, `WORLD` and `LOCAL_WORLD_ALIGNED` frames are exactly this choice (chapter 7).
Solà et al., "A micro Lie theory", is the shortest complete reference.

## Mirror

| idea | project code | result |
|---|---|---|
| rpy convention $R_z R_y R_x$ | roboplan `PoseConstraint`, Pinocchio `rpy` | checked equal in the demo |
| quaternion order | Eigen `(x,y,z,w)` storage vs `(w,x,y,z)` constructor; MuJoCo `(w,x,y,z)`; Isaac `(w,x,y,z)` | the PACE/real2sim work met this (motor cookbook ch. 21) |
