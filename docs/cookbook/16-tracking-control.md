# 16. Tracking a trajectory: control

*Level: intermediate → advanced. Needs: chapter 15. Code: [`src/plain/ch16_tracking.cpp`](code/src/plain/ch16_tracking.cpp).*

A trajectory is only a reference; feedback turns it into motion. Which controller the robot runs decides how closely
plans are followed, and so how much margin a planner must leave.

## The model used here

A 2-link arm in a vertical plane with point masses $m_1, m_2$ at the link ends ($l_1$ = 0.5 m, $l_2$ = 0.4 m):

$$M = \begin{bmatrix} (m_1+m_2)l_1^2 + m_2(l_2^2 + 2l_1l_2c_2) & m_2(l_2^2 + l_1l_2c_2) \\ m_2(l_2^2 + l_1l_2c_2) & m_2l_2^2\end{bmatrix},\quad
h = \begin{bmatrix} -m_2l_1l_2s_2(2\dot q_1\dot q_2 + \dot q_2^2) + g_1 \\ m_2l_1l_2s_2\dot q_1^2 + g_2\end{bmatrix}.$$

## Three controllers

| controller | law | needs |
|---|---|---|
| PD | $\tau = K_p e + K_d\dot e$ | nothing |
| PD + gravity compensation | $\tau = K_p e + K_d\dot e + \hat g(q)$ | gravity model |
| computed torque (inverse dynamics) | $\tau = \hat M(q)(\ddot q_r + K_p e + K_d\dot e) + \hat h(q,\dot q)$ | full model |

Tracking a fast swing (1.5 s period), RMS error in the second cycle:

| | PD | PD + gravity | computed torque |
|---|---|---|---|
| exact model | 0.0062 rad | 0.0048 rad | **0.000135 rad** |
| payload 20 % lighter in the model | | 0.0048 | 0.0277 |
| torque limited to 60 % of the peak it needs (30.7 N m) | | | **0.441** |

- Computed torque linearises the dynamics ($\ddot e + K_d\dot e + K_p e = 0$) and wins by 35× with an exact model.
- With a 20 % model error it loses that advantage (0.028 rad, worse than PD + gravity at these gains): feed-forward is
  as good as the model.
- **No controller tracks a trajectory beyond the actuators' limits**: with 60 % of the needed torque, error is 0.44 rad.
  That is a planning error (chapter 15), not a control error.

## Control interfaces on real robots

- Industrial arms: position (or velocity) commands at 125 Hz–1 kHz; the inner loops are closed for you. The planner's
  trajectory is followed closely, contact is dangerous.
- Torque-controlled arms (Franka, KUKA iiwa) and legged robots: torque or **impedance** commands
  $\tau = K(q_d - q) + D(\dot q_d - \dot q) + \tau_\text{ff}$: compliant contact, the planner's trajectory is a soft
  reference.
- Legged robots in learning pipelines: joint position targets into a drive PD at fixed gains (chapter 22; the motor
  cookbook's chapter 14 shows this is impedance control with a delay).

## Cartesian impedance and operational space *(advanced)*

$\tau = J^\top\big(K_x(x_d - x) + D_x(\dot x_d - \dot x)\big) + \hat g$ renders a spring at the tool. Khatib's operational
space formulation uses the task-space inertia $\Lambda = (JM^{-1}J^\top)^{-1}$ to decouple task dynamics and projects
posture control into the dynamically consistent nullspace. Stability with contact: passivity; energy tanks.

## Model predictive control *(advanced)*

MPC solves a finite-horizon optimal control problem at every step and applies the first input: it plans and controls at
once, respects constraints (torque, friction, obstacles) and anticipates the reference. Linear MPC (a QP; chapters 20–21),
nonlinear MPC (acados, Crocoddyl with DDP), sampling MPC (MPPI). It is the bridge between this chapter and planning:
the faster the solver, the more planning moves into control.

## Mirror

| idea | project code | result |
|---|---|---|
| PD + delay ≈ drive impedance | `../motor-cookbook/` ch. 14, 24 | measured there |
| impedance on ANYmal | `real2sim/actuator.py` | in use |
| computed torque | `ch16_tracking.cpp` | 35× better with an exact model, worse than PD + g with 20 % error |
