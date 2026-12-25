# 22. Learning-based motion: RL, imitation and sim-to-real

*Level: advanced → PhD. Needs: chapters 16, 19–21. Code: [`src/plain/ch22_learning.cpp`](code/src/plain/ch22_learning.cpp).*

## Where learning replaced planning

- **Legged locomotion**: since ~2019 (ANYmal: Hwangbo et al. 2019; Lee et al. 2020; Miki et al. 2022 with perception),
  most deployed quadruped controllers are neural policies trained with reinforcement learning (PPO) in massively parallel
  simulation (Isaac Gym / Isaac Lab, thousands of robots on one GPU; Rudin et al. 2022), sending joint position targets
  to a drive PD at 50 Hz. Planning remains above them (where to go) and sometimes inside them (footstep or MPC teachers).
- **Manipulation**: imitation learning from teleoperated demonstrations (ACT with action chunks, Diffusion Policy,
  vision-language-action models) produces short-horizon visuomotor skills; classical planners still do collision-free
  transit, and the two are being combined (roboplan has an action-chunk tracking example).
- **Planning itself**: learned samplers, learned heuristics and collision checkers, diffusion models as trajectory
  priors (Motion Planning Diffusion, cuRobo's seeds), neural motion planners (MPNet).

## Why sim-to-real is hard

A policy trained in simulation is only as good as the simulator for the states it visits: actuator dynamics (delays,
friction, torque-speed limits; the motor cookbook), contact (stiffness, friction, foot geometry), mass and inertia
(print the compiled mass), sensing (noise, latency, state-estimation errors) and terrain. Remedies:

| remedy | idea |
|---|---|
| domain randomisation | train over ranges of masses, friction, delays, so the real robot is one sample |
| system identification | measure the real parameters and fit the simulator (actuator networks; PACE) |
| teacher–student | a teacher with privileged information (terrain, contact) trains a student from onboard sensing |
| adaptation | estimate latent dynamics online from history (RMA) |
| real-world fine-tuning | small amounts of on-robot learning |

## The demo: what randomisation buys

The cross-entropy method (a simple policy search) tunes a 2-link arm's PD + gravity controller (kp, kd, gravity scale)
for a fast reach. One policy is trained on the nominal arm (1 kg payload, no delay); another on randomised payloads
(0.3–3 kg) and delays (0–20 ms). Both are tested on 100 held-out arms:

| | nominal policy (kp 108, kd 16.7, g-scale 1.09) | randomised policy (kp 68, kd 7.0, g-scale 0.72) |
|---|---|---|
| cost on the nominal arm | **0.765** | 0.790 |
| held-out arms, mean | 1.215 | **1.184** |
| held-out arms, worst | 1.765 | **1.747** |

The randomised policy chose lower gains (robust to delay) and is a little worse on the nominal robot and a little
better on the held-out ones. With a three-parameter policy the effect is small; with a neural policy and wider ranges
it decides whether the robot walks. A first version randomised delays of only 0–5 ms and found no difference at all:
randomise what actually varies, with realistic ranges (bus delays are milliseconds to tens of milliseconds).

## What a planning engineer should take from RL

- **Reward = cost function; curriculum = homotopy**: the same design problems as optimisation (chapter 12), solved
  by sampling.
- **Policies are fast**, plans are interpretable and checkable; safety layers (CBF filters, MPC shields) can sit
  between a policy and the robot.
- **Evaluate like a planner**: success and fall rates over held-out conditions, not a median from a few runs
  (chapter 24).

## (Advanced) Open questions

Guarantees for learned controllers; long-horizon tasks that combine learned skills with planning (task and motion
planning with learned primitives); data efficiency of imitation; foundation models for robot motion and how to ground
them in physics; differentiable simulation as a bridge between optimisation and RL.

## Mirror

| idea | project code | result |
|---|---|---|
| RL locomotion | `go2_rl/` (Unitree Go2, RL with terrain and stair curricula) | training and evaluation there |
| actuator identification for sim-to-real | `pace_repro/` (PACE), `real2sim/` | PACE reproduced; GrandTour real-to-sim in progress |
| domain randomisation | `ch22_learning.cpp` | small but consistent benefit; 0–5 ms delays showed none |
