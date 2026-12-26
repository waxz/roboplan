# 29. Humanoid walking on the full model: footsteps, preview control, whole-body IK

*Level: advanced → PhD. Demo: `ch29_humanoid_walk` (Pinocchio). Robot: Unitree G1, 29 DoF, from
[example-robot-data](https://github.com/Gepetto/example-robot-data) (`g1_description`; upstream `unitree_ros`, BSD-3).*

Chapter 20 planned a centre-of-mass trajectory for a point mass on a massless leg (the LIPM). A humanoid is 33 kg
spread over 30 bodies, with feet 5 cm wide. This chapter plans a walk around an obstacle for the G1 and asks how wrong
the point-mass plan is on the real model.

## 1. The robot

| quantity | value |
|---|---|
| compiled mass | 33.34 kg (Unitree states about 35 kg; within 10 %) |
| standing pose (knees 0.6 rad) | CoM 0.675 m above the ground, 2.5 cm ahead of the ankles; feet 0.237 m apart |
| sole | 4 contact spheres: 170 × 50 mm support rectangle |
| torque limits (URDF) | hip pitch 88, hip roll and knee 139, ankle 35 N m |

## 2. Footsteps by A*

The state is the stance foot (position, yaw, side). An action places the other foot in the stance foot's frame:
forward −5…20 cm, widened by 0 or 4 cm beyond the nominal width (so the feet cannot cross), and turned by 0 or ±15°.
The cost is one per step plus small penalties for turning and widening. The heuristic is the distance to the goal
divided by the 20 cm maximum step. Foot rectangles, inflated by 3 cm, must not touch the obstacle box.

Result: 11 steps around a 40 × 52 cm box to (1.6, 0) m; 2,921 nodes expanded in 28 ms.

## 3. Preview control, then whole-body IK

The ZMP reference sits at the stance sole's centre in single support (0.6 s) and moves linearly to the next sole in
double support (0.2 s). Preview control (chapter 20, `include/mc/preview.hpp`, 1.6 s preview) plans the CoM in x and
y. The LIPM's ZMP stays at least 19.4 mm inside the feet.

Whole-body IK runs at every 10 ms sample as one weighted least-squares problem (damped, 40 Gauss-Newton iterations at
most, warm-started from the previous sample):

| task | weight | why |
|---|---|---|
| both feet, 6D | 1000 | contacts must not slip |
| CoM x, y | 300 | the plan |
| CoM height | 1 | only a preference: legs cannot keep it exactly on long steps (it varies by 17 mm) |
| pelvis and torso orientation upright, facing the feet's mean yaw | 3 | posture |
| joint posture (arms, waist) | 0.03 | redundancy |

Result: feet within 0.12 mm, CoM xy within 0.25 mm, no joint at a limit.

## 4. The full model disagrees with the LIPM

From the IK solution $q(t)$ we take velocities and accelerations by finite differences and compute the rate of change
of the centroidal momentum, $\dot h = (\dot l, \dot k_c)$ (Pinocchio `computeCentroidalMomentumTimeVariation`). The
ZMP of the whole robot on flat ground is then

$$p_x = c_x - \frac{c_z \dot l_x + \dot k_{c,y}}{\dot l_z + m g}, \qquad p_y = c_y - \frac{c_z \dot l_y - \dot k_{c,x}}{\dot l_z + m g}.$$

As an independent check, the inverse dynamics with contacts give the stance-foot wrench (6 base rows of the equations
of motion, solved for the contact wrench). In single support its centre of pressure must equal this ZMP. It does, to
8 µm.

| | LIPM plan only | + 2 correction passes |
|---|---|---|
| full-model ZMP vs the LIPM's | up to **103 mm** apart | – |
| full-model ZMP vs the footstep reference, RMS | 26.0 mm | **3.1 mm** |
| full-model ZMP margin to the feet | **−24.2 mm (falls)** | **+19.2 mm** |
| largest torque / limit | 101 % (ankle pitch, 35.3 N m) | 71 % (24.9 N m) |

The point-mass plan, executed exactly by a perfect IK, would tip the G1 over. The swinging leg and the arms carry
angular momentum the LIPM does not have, and the CoM height moves by 17 mm. The ankle pitch, which has to hold that
ZMP error, needs more than its 35 N m.

**The fix is Kajita's two-stage preview control (2003).** Run the full model, measure its ZMP error, subtract the error
from the reference, and plan again. Two passes bring the full model's ZMP onto the reference (RMS 26 → 3.1 mm) and the
ankle back to 71 % of its limit. The same idea, a simple model corrected by the full one, is behind dynamics filters,
centroidal MPC with whole-body refinement, and "simplified model + full-model QP" controllers (chapter 21).

![Left: planned footsteps around the box and the full model's ZMP, from the LIPM plan (grey) and after two corrections (black). Right: the ZMP's margin to the support polygon; the LIPM plan crosses the edge of the feet in single support.](figures/humanoid_zmp.png)

*Left: planned footsteps around the box and the full model's ZMP, from the LIPM plan (grey) and after two corrections (black). Right: the ZMP's margin to the support polygon; the LIPM plan crosses the edge of the feet in single support.*

## 5. What a real walking controller adds *(PhD)*

- **Feedback.** This is an open-loop plan. Real walking closes the loop on the measured CoM and ZMP (DCM / capture-point
  control: Englsberger 2015) and adjusts footsteps when pushed.
- **Contact forces, not just ZMP.** In double support the force split is chosen here by minimum norm; a whole-body QP
  chooses it within friction cones and CoP limits (chapter 21).
- **Angular momentum as a resource.** Instead of correcting its effect, plan it: centroidal dynamics MPC (Dai et al.
  2014; Wensing & Orin), or learned policies trained on the full model (chapter 22).
- **Actuators.** The ankle's 35 N m is the binding limit; the motor behind it (chapter 4; the [motor cookbook](https://waxz.github.io/gym-electric-motor/motor-cookbook/)) decides
  how fast that torque can change.

## Mirror

| idea | code | result |
|---|---|---|
| footstep A* | `ch29_humanoid_walk.cpp` | 11 steps around a box, 28 ms |
| preview control | `include/mc/preview.hpp` (chapter 20's algorithm) | LIPM ZMP 19 mm inside the feet |
| whole-body IK | same program | feet 0.12 mm, CoM 0.25 mm |
| full-model ZMP vs inverse-dynamics CoP | same program | agree to 8 µm |
| two-stage preview control | same program | RMS 26 → 3.1 mm; margin −24 → +19 mm |
| G1 model | example-robot-data `g1_description` | 33.34 kg compiled |
