# 1. What motion planning is

*Level: beginner. Needs: nothing. Code: none (the map of the book).*

## The problem in one sentence

Find a motion that takes a robot from where it is to where it should be, **without hitting anything**, **within what
its body can do**, and **in a form its controllers can execute**. Each clause is a part of this book:

| clause | what it means | chapters |
|---|---|---|
| "a motion" | a path (geometry) or a trajectory (geometry + time) in the robot's configuration space | 3, 14 |
| "without hitting anything" | collision checking against a model of the world, of uncertain quality | 9 |
| "within what its body can do" | joint limits, velocity, torque, contact friction, balance, nonholonomy | 4, 15, 17, 19–21 |
| "a form its controllers can execute" | sampled at the control rate, smooth enough for the actuators, robust to tracking error | 14, 16 |

## The stack

```
   task (pick, walk to, inspect)                                   seconds
     -> global planner: path in C-space (A*, RRT, PRM, optimisation)       0.01-1 s per query
       -> local planner / trajectory optimiser (DWA, MPC, TOPP)            10-100 Hz
         -> tracking controller (PD, computed torque, WBC QP)              0.4-1 kHz
           -> joint controller in the drive (PD / impedance)               1-10 kHz
             -> current loop (FOC)                                         10-40 kHz   (motor cookbook)
```

The higher a layer, the bigger its view and the cruder its model. Planning failures are often a mismatch between layers:
a path that is geometrically free but not dynamically trackable (chapter 15), a local planner that cannot see past a
U-shaped obstacle (chapter 18), a footstep plan whose ZMP leaves the foot (chapter 20).

## Three robot families, one framework

| | arm | mobile base | legged robot |
|---|---|---|---|
| configuration | joint angles, $\mathbb{R}^6$–$\mathbb{R}^7$ (limits) or tori | $SE(2)$: $(x, y, \theta)$ | floating base $SE(3)$ × joints, $\mathbb{R}^{18}$ (ANYmal) |
| hard part | high dimension, narrow passages, IK branches | nonholonomy, dynamic obstacles, maps | underactuation: the base is moved only through contacts |
| typical planner | RRT-Connect + shortcutting + TOPP-RA | A*/lattice global + DWA/MPC local | footsteps + CoM (LIPM/centroidal) + MPC + WBC, or a learned policy |
| this book | 5–16, 23 | 10, 17, 18, 23 | 19–22 |

## What "good" means

- **Complete**: finds a path if one exists, reports failure otherwise. Grid search is *resolution complete*, sampling
  planners *probabilistically complete*; optimisation is neither (chapter 12).
- **Optimal**: shortest, fastest or least effort; RRT* and PRM* are *asymptotically* optimal (chapter 11).
- **Fast**: not on average but in the tail; a robot that needs 99 % of queries in 50 ms is judged by the p99 (chapter 24).
- **Safe under error**: the model is wrong (chapters 9, 16, 22); margins, replanning and feedback carry the rest.

## Four disciplines

- **Math**: rigid-body geometry (chapters 2, 6), linear algebra and optimisation (7, 8, 12, 21), probability (11, 24),
  dynamics and control (15, 16, 20).
- **Mechanics**: links, joints, gears, reflected inertia, compliance, contact and friction (4, 15, 19, 21).
- **Electronics**: encoders, buses, loop rates and latency, current and torque limits (4; the motor cookbook in depth).
- **Programming**: URDF, Pinocchio, Coal, roboplan, ROS 2; C++ with tests and sanitizers (5, `code/`).

## How to read this book

Beginners: 1–5, 6–8, 10, 11, 14, 17, 18, 19. Each chapter's demo is a C++ program in [`code/`](code/README.md) that prints
the chapter's numbers and checks its own claims. Advanced readers: the PhD-level sections are marked *(advanced)*;
[chapter 26](26-research.md) lists open problems, [READING.md](READING.md) the papers.

## Mirror

| idea | project code | result |
|---|---|---|
| arm planning stack (RRT, IK, TOPP-RA) | [roboplan](https://github.com/waxz/roboplan) (fork of open-planning/roboplan), used by `code/src/roboplan/` | used in chapters 5–15, 24 |
| mobile and multi-robot planning | ir-sim `usage/28_mapf_eval/` and its planning cookbook | separate book; chapters 10, 18 link to it |
| legged robots | `real2sim/` (ANYmal D GrandTour), `pace_repro/`, `go2_rl/` | ANYmal model used in 19, 21; learning in 22 |
