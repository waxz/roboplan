# 15. Dynamics for planners

*Level: advanced. Needs: chapters 7, 14. Code: [`src/roboplan/ch15_dynamics.cpp`](code/src/roboplan/ch15_dynamics.cpp).*

## Equations of motion

$$M(q)\ddot q + C(q, \dot q)\dot q + g(q) = \tau + J_c^\top f.$$

$M$ is the joint-space inertia (symmetric positive definite), $C\dot q$ Coriolis and centrifugal terms, $g$ gravity,
$f$ contact forces (chapter 19). Rigid-body algorithms (Featherstone), all in Pinocchio:

| algorithm | computes | cost |
|---|---|---|
| RNEA (recursive Newton–Euler) | inverse dynamics: $\tau$ from $(q, \dot q, \ddot q)$ | O(n) |
| CRBA | $M(q)$ | O(n²) |
| ABA (articulated body) | forward dynamics: $\ddot q$ from $\tau$ | O(n) |
| analytical derivatives | $\partial\tau/\partial q$, $\partial\tau/\partial\dot q$ | for MPC and optimisation |

Lagrangian derivation: $L = T - V$, $T = \frac12\dot q^\top M\dot q$; $\frac{d}{dt}\frac{\partial L}{\partial \dot q} - \frac{\partial L}{\partial q} = \tau$.
Chapter 16 writes it out for a 2-link arm.

## Kinematic limits are not dynamic limits

20 UR5 trajectories, time-optimal under the **kinematic** limits of the config file (3.15 rad/s, 5 rad/s²), then RNEA
along them; peak |torque| in N m:

| joint | gravity only | no payload | **5 kg payload** | effort limit |
|---|---|---|---|---|
| shoulder pan | 0.0 | 23.2 | 48.9 | 150 |
| shoulder lift | 58.4 | 88.9 | **169.0** | 150 |
| elbow | 15.9 | 26.7 | 60.0 | 150 |
| wrist 1 | 0.2 | 3.8 | 20.2 | 28 |
| wrist 2 | 0.0 | 3.3 | 13.8 | 28 |
| wrist 3 | 0.0 | 0.6 | 0.6 | 28 |

- **Gravity is most of the shoulder's work** (58 of 89 N m without payload).
- **With a 5 kg payload (the UR5's rating) the shoulder needs 169 N m**, over its 150 N m limit: the "feasible"
  trajectory is not. Time-parameterise with torque limits and the payload, or keep conservative kinematic limits.
  (The compiled model is 20.99 kg, 25.99 kg with the payload: print it.)

## Time scaling

Running the same path $k$ times faster scales velocity by $k$ and acceleration by $k^2$, and

$$\tau(k) = g(q) + k^2\,\big(\tau(1) - g(q)\big)$$

(exact to 1e-9 in the demo). Doubling speed quadruples the dynamic part of the torque. Hollerbach (1984) used this for
dynamic time scaling: slow a trajectory down just enough to bring torques within limits.

## Mechanics and electronics in the torque limit

The URDF's effort limit stands for a chain: current limit × torque constant × gear ratio × gear efficiency, reduced at
speed by the voltage limit (back-EMF), and over time by heating (continuous vs peak torque). A trajectory planned at the
peak limit may be feasible for a few seconds only. The motor cookbook (chapters 9, 12, 15) shows how to compute these.

## (Advanced) Kinodynamic planning and identification

- **Kinodynamic planning** plans in state space $(q, \dot q)$ with dynamics constraints: kinodynamic RRT, SST, or
  trajectory optimisation with dynamics as constraints (direct collocation, multiple shooting; DDP/iLQR in Crocoddyl).
- **Dynamic parameter identification**: the dynamics are linear in the *base inertial parameters*,
  $\tau = Y(q,\dot q,\ddot q)\pi$, so they can be estimated by least squares from excitation trajectories, with physical
  consistency constraints (positive mass, valid inertia: LMI formulation). Payload identification is the everyday case.

## Mirror

| idea | project code | result |
|---|---|---|
| RNEA along trajectories | `ch15_dynamics.cpp` (Pinocchio) | 5 kg payload exceeds the shoulder limit |
| torque/actuator models | `../motor-cookbook/`, `real2sim/actuator.py` | in use for ANYmal |
| identification | `pace_repro/`, `real2sim/ident.py` (actuators) | link inertial parameters not identified yet |
