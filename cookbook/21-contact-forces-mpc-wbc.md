# 21. Contact forces, MPC and whole-body control

*Level: advanced → PhD. Needs: chapters 15, 19. Code: [`src/pinocchio/ch21_contact_qp.cpp`](code/src/pinocchio/ch21_contact_qp.cpp)
(qpOASES).*

## The force distribution QP

Given a desired body acceleration $\ddot c$ (and angular acceleration), find foot forces:

$$\min_f\ \|f\|^2_W \quad \text{s.t.}\quad \sum_i f_i = m(\ddot c - g),\quad \sum_i (p_i - c)\times f_i = \dot k_\text{des},\quad
|f_{i,x}|, |f_{i,y}| \le \mu f_{i,z},\ f_{i,z} \ge 0.$$

The friction cone is linearised as a pyramid (4 faces here). This small QP is the inner problem of MIT Cheetah's
convex MPC, of balance controllers, and (with joint accelerations and torques added) of whole-body controllers.

## What the QP says about ANYmal

**(a) How hard can it accelerate?** Four feet, standing pose, no rotation allowed; largest forward acceleration found by
bisection on feasibility:

| μ | QP limit | min(μ g, g d / h) |
|---|---|---|
| 0.2 | 1.96 m/s² | 1.96 (friction) |
| 0.4 | 3.92 | 3.92 (friction) |
| 0.8 | 7.85 | 7.85 (friction) |
| 1.2 | **10.70** | 10.70 (**tip-over**) |

Accelerating forward pitches the body nose-up: the front feet unload and at the limit the rear feet, $d$ = 0.552 m
behind the CoM at height $h$ = 0.506 m, carry everything. (The first version used the front feet's distance and was
wrong by 13 %; the QP knew better.)

**(b) A trot stance cannot balance statically.** On two diagonal feet (LF + RH) with zero angular acceleration, the QP
is feasible with the CoM exactly over the diagonal and **infeasible 2 cm off it**. Allowing the body to rotate about the
diagonal (12.7 N m, the gravity moment of a 2 cm offset) makes it feasible again. A trotting robot is in controlled fall
around the support line, caught by the next pair of feet: dynamic stability, which only a controller that plans ahead
(MPC) or a learned policy handles.

## Convex MPC for legged robots

Di Carlo et al. (2018), MIT Cheetah 3: model the robot as a single rigid body with forces at known contact points;
linearise the rotation about the current yaw; over a horizon of ~10 steps (0.3–0.5 s) at 30–50 Hz, solve one QP for all
future forces subject to friction cones and the gait's contact schedule. Apply the first forces with a
higher-rate leg controller ($\tau = J^\top f$ for stance legs, swing-leg PD). Variants: nonlinear MPC on centroidal
dynamics with kinematics (OCS2 on ANYmal), whole-body nonlinear MPC with DDP (Crocoddyl).

## Whole-body control (WBC)

At 0.4–1 kHz, a QP over joint accelerations, contact forces and torques:

$$\min_{\ddot q, f, \tau}\ \sum_k w_k\|J_k\ddot q + \dot J_k\dot q - \ddot x_k^\text{des}\|^2 \quad \text{s.t.}\quad
M\ddot q + h = S^\top\tau + J_c^\top f,\ J_c\ddot q + \dot J_c\dot q = 0,\ f \in \mathcal{F}_\mu,\ |\tau| \le \tau_\max.$$

Tasks: CoM, base orientation, swing feet, posture, arm. Priorities via weights or hierarchies (cascaded QPs, HQP).
It is the dynamic counterpart of the QP IK in chapter 8; MPC plans forces and the CoM, WBC realises them on the full
model.

## (Advanced) Contact planning and contact-implicit methods

Choosing *when* and *where* to make contact is combinatorial: mixed-integer programs (footstep regions), contact-implicit
trajectory optimisation with complementarity constraints $0 \le \phi(q) \perp f_n \ge 0$ (Posa, Cantu & Tedrake 2014),
smoothed contact models, and sampling over contact sequences. For manipulation (pushing, regrasping, in-hand), the same
problem with objects; for humanoids, multi-contact with hands. Open: speed and robustness of these solvers at control
rates, and their combination with learned policies.

## Mirror

| idea | project code | result |
|---|---|---|
| force QP with friction cones | `ch21_contact_qp.cpp` (qpOASES, ANYmal model) | friction/tip-over limits reproduced exactly |
| measured contact forces | `real2sim/force_analysis.py`, `real2sim/balance.py` | GrandTour logs |
| MPC / WBC on ANYmal | none yet (the project's controllers are learned policies) | – |
