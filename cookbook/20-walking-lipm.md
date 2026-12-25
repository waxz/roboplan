# 20. Walking: footsteps and the inverted pendulum

*Level: advanced. Needs: chapter 19. Code: [`src/plain/ch20_lipm.cpp`](code/src/plain/ch20_lipm.cpp).*

## Decompose

Classic legged planning splits the problem:

1. **Footstep planning**: where and when each foot lands (terrain, reachability, stability). Graph search over
   footholds, sampling, or mixed-integer convex programs (Deits & Tedrake 2014: footholds in convex safe regions).
2. **CoM / centroidal trajectory** consistent with those contacts.
3. **Swing-foot trajectories** (splines clearing obstacles).
4. **Whole-body control** turning all of it into joint torques (chapter 21).

## The linear inverted pendulum (LIPM)

Keep the CoM at constant height $z_c$, ignore angular momentum: the horizontal CoM obeys

$$\ddot x = \frac{g}{z_c}(x - p),$$

with $p$ the ZMP, which must stay on the support foot (or between feet in double support). The time constant
$\sqrt{z_c/g}$ is **0.286 s** for $z_c$ = 0.8 m: the CoM diverges from the ZMP exponentially, so it must start moving
*before* the step it prepares for.

## Preview control (Kajita et al. 2003)

Model the CoM as a cart on a table with jerk as input; ZMP $p = x - \frac{z_c}{g}\ddot x$. Solve an LQR problem with
the ZMP tracking error integrated and a **preview** of the future ZMP reference (1.6 s): the optimal input is
$u_k = -G_i\sum e - G_x x_k - \sum_{j=1}^{N} G_p(j)\,p^\text{ref}_{k+j}$.

![LIPM preview control](figures/lipm.png)

1.6 s standing, then 8 steps of 0.3 m every 0.8 s (0.1 s double support), feet 0.2 m long (demo):

| | ZMP RMS error | furthest outside the feet |
|---|---|---|
| preview control | 0.009 m | **0.000 m** |
| same controller without preview | 0.218 m | **0.431 m** (would fall) |

Without seeing the next step, the controller can only react after the reference has jumped, and the ZMP swings far
outside the foot. A first version started walking at once and the ZMP left the foot in the first 30 ms: the preview
needs standing time (or an initial CoM motion) before the first step.

## Beyond the LIPM *(advanced)*

- **Divergent component of motion (DCM)** / capture point: plan $\xi$ backward from the last step; control it with a
  simple law; generalises to 3-D (Englsberger et al. 2015).
- **Linear MPC on the LIPM** (Wieber 2006) adds ZMP constraints explicitly and can adjust footstep positions online.
- **Centroidal models** with angular momentum, varying height (stairs, jumps) and multi-contact (hands); nonlinear
  but tractable (Dai, Valenzuela & Tedrake 2014; Ponton et al.).
- **Quadrupeds** use the same ideas with the support polygon of 2–4 feet, but most modern controllers solve the
  force-level problem directly (chapter 21) or learn the policy (chapter 22).

## Mirror

| idea | project code | result |
|---|---|---|
| ZMP preview control | `ch20_lipm.cpp` | ZMP stays on the feet only with preview |
| footstep planning on terrain | none yet | – |
