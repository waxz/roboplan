# 4. The hardware a planner must know: mechanics and electronics

*Level: beginner +. Needs: chapter 1. Code: [`src/plain/ch04_hardware.cpp`](code/src/plain/ch04_hardware.cpp).
The motor cookbook (`../motor-cookbook/`) covers actuators in depth.*

A planner sees a robot through a model: limits, masses, a control interface. Each number in that model comes from a
piece of hardware with its own behaviour. This chapter is the minimum a planning engineer must know about it.

## Mechanics

**Joints and transmissions.** Robot joints are revolute (most), prismatic (lifts, linear axes) or passive (casters,
ankle compliance). Electric motors spin fast with little torque, so a gear of ratio $N$ trades speed for torque:
$\tau_j = N \tau_m$, $\dot q = \dot\theta_m / N$.

| drive | ratio | used in | consequence for planning |
|---|---|---|---|
| harmonic (strain wave) | 50–160 | cobots (UR, Franka), humanoid arms | stiff and precise, not backdrivable; collisions are expensive |
| planetary | 6–10 (quasi-direct drive) | ANYmal, Unitree, MIT Cheetah | backdrivable, proprioceptive force sensing |
| cycloidal | 30–100 | industrial arms | high shock tolerance |
| series elastic (SEA) | gear + spring | ANYdrive (ANYmal) | torque sensing, compliance, lower bandwidth |
| wheels + belt | 10–30 | mobile bases | traction and slip, not torque, limit acceleration |

**Reflected inertia** $N^2 J_\text{rotor}$ adds to the link: for a 1e-4 kg m² rotor and a 0.05 kg m² link it is 17 % of
the total at $N = 10$, 83 % at 50, **95 % at 100** (demo). High-ratio arms are dominated by their motors: they cannot
react to unexpected contact, so planners keep large clearances. Low-ratio legs can absorb impacts (chapter 19).

**Limits that are not in the URDF**: backlash (dead band at reversals), compliance (gear and link flex move the tool by
millimetres under load), friction (stiction makes slow motions jerky), thermal limits (continuous vs peak torque: a
trajectory may be feasible once and not ten times in a row).

**Contact.** Feet and wheels push only (no pulling), and only inside the friction cone $\|f_t\| \le \mu f_n$
(chapter 21). Grippers hold through friction too.

## Electronics

**Sensors.** Joint encoders (incremental or absolute, 12–20 bit), motor-side vs joint-side; IMUs (orientation for
floating bases); force-torque sensors (wrists, some feet); cameras and lidar for the world (the SLAM cookbook). The
planner's world model is only as good as these.

**Encoder resolution and velocity.** Velocity is usually a finite difference of encoder counts. Its noise is about
resolution / sample time: a 12-bit encoder at 1 kHz gives **0.61 rad/s RMS** noise at 1 rad/s; sampling at 10 kHz makes
it **worse, 3.76 rad/s**; a 17-bit encoder gives 0.021 rad/s at 1 kHz (demo). Fast loops need fine encoders or
filtering, and filtering adds delay.

**Buses and loop rates.** Drives run current loops at 10–40 kHz and joint PD at 1–10 kHz; the host sends setpoints over
EtherCAT (≈ 1 kHz, deterministic), CAN / CAN FD (0.5–1 kHz, a few drives per bus), or Ethernet/UDP (variable latency).
Policy and MPC run at 50–500 Hz on a computer; perception at 10–30 Hz.

**Latency limits stiffness.** A PD on a 0.05 kg m² joint at 1 kHz with damping ratio 0.7 is stable up to kp ≈ 97,000
N m/rad without delay, **12,200 with 1 ms, 4,360 with 2 ms, 900 with 5 ms, 250 with 10 ms** (demo). Every millisecond of
bus or computation delay costs stiffness; this is why high-gain loops live in the drive and why a planner should not
expect a remote controller to track aggressive trajectories exactly.

**Power.** Battery voltage sets the top speed of each joint (back-EMF), current sets torque, both drop as the battery
drains and the motors heat up. Peak power of a legged robot during a jump can exceed its battery's continuous rating.

## What goes into the planner's model

| quantity | from | typical source of error |
|---|---|---|
| joint position limits | mechanics (hard stops), software (soft limits) | URDF limits differ from the robot's (the roboplan UR5 model uses ±π; a real UR5 has ±2π) |
| velocity limits | motor speed / N, voltage | drop with battery voltage |
| acceleration / jerk limits | torque / inertia, comfort, vibration | usually guessed; config files (roboplan `ur5_config.yaml`: 5 rad/s²) |
| torque limits | current limit × $K_t$ × N × efficiency | thermal: peak vs continuous |
| masses, inertias | CAD | cables, payloads, batteries (the project's ANYmal: 64.49 kg with Boxi; always print the compiled model's mass) |
| collision geometry | CAD, simplified | too fine is slow, too coarse is wrong (chapter 9) |
| control interface | drive firmware | position, velocity, torque or impedance mode; rate; delay |

## Mirror

| idea | project code | result |
|---|---|---|
| actuators, delays, friction | `../motor-cookbook/` chapters 10–14, 19–24; `real2sim/actuator.py`, `real2sim/sea.py` | measured on Tytan, U8 and ANYdrive data there |
| mass check of compiled models | CLAUDE.md rule; chapters 5, 19 print it | UR5 + gripper 20.99 kg, ANYmal 64.49 kg |
