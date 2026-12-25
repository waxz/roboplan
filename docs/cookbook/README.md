# The motion planning cookbook

How robots plan their motion (arms, mobile bases and legged robots), with the math, mechanics, electronics and
programming behind it, from "what is configuration space?" to contact-implicit optimisation and learned locomotion.
26 chapters, beginner to PhD level. Code in C++.

> Written in [waxz/robot_world](https://github.com/waxz/robot_world) (`motion-cookbook/`) and copied here (`docs/cookbook/`,
> published at [waxz.github.io/roboplan/cookbook/](https://waxz.github.io/roboplan/cookbook/)). Project
> paths in the text (`real2sim/`, `pace_repro/`, `go2_rl/`, `../motor-cookbook/`, `slam-dev/`, `ir-sim/`) refer to that
> repository. The demos link roboplan from its PyPI wheel (`pip install roboplan`), not from this source tree.

**How it differs from a textbook**
- **Everything runs.** Every number quoted from the book's own code is printed by a C++ program in [`code/`](code/README.md),
  and each program checks its own claims. `./code/run_all.sh` builds and runs all 23 demos;
  `./code/run_all.sh --sanitize` runs them under AddressSanitizer + UndefinedBehaviorSanitizer.
- **Real libraries, real robots.** Arm chapters use [roboplan](https://github.com/waxz/roboplan) (C++ RRT family,
  IK, TOPP-RA, on Pinocchio and Coal) with its UR5 model; legged chapters use this project's ANYmal D GrandTour model
  (64.49 kg); mobile chapters link to the ir-sim planning cookbook for grids and multi-robot planning.
- **A benchmark report.** [benchmark/REPORT.md](benchmark/REPORT.md): edge-check resolution vs thin obstacles
  (5–6 % of paths collide at roboplan's default step; 1–2 cm padding fixes it at no cost), planning-time tails with
  failures counted, and acceleration spikes in TOPP-RA output.
- **Our own mistakes.** [Chapter 25](25-case-studies.md) collects 16 mistakes made writing the demos, several of them
  in widely used defaults (thin obstacles tunnelled at a 0.05 rad check step, obstacle pairs that block every
  configuration, IK trapped by ±π limits).

## The book and the project mirror each other

```
        theory, guidance                          experiments, project code
   motion-cookbook/ ───────────────►  roboplan (fork), real2sim/ (ANYmal), go2_rl/, ir-sim planning
        ▲                                                  │
        └────────── results correct the text ◄─────────────┘
```

Chapters end with a **Mirror** table. Rules: [MIRROR.md](MIRROR.md). State and open questions: [PROGRESS.md](PROGRESS.md).
Papers: [READING.md](READING.md). Related books in this repository: the motor cookbook (`../motor-cookbook/`: actuators),
the SLAM cookbook (`slam-dev/docs/cookbook/`: where the robot is), the planning cookbook
(`ir-sim/usage/28_mapf_eval/docs/cookbook/`: grids, multi-robot).

## Chapters

| | | level | demo |
|---|---|---|---|
| **I** | **Foundations** | | |
| 1 | [What motion planning is](01-what-is-motion-planning.md) | beginner | – |
| 2 | [Rotations and rigid transforms](02-rotations-and-transforms.md) | beginner | `ch02_rotations` |
| 3 | [Configuration space](03-configuration-space.md) | beginner | `ch03_cspace` |
| 4 | [The hardware a planner must know: mechanics and electronics](04-hardware.md) | beginner + | `ch04_hardware` |
| 5 | [Robot models and software (URDF, Pinocchio, roboplan, ROS 2, sanitizers)](05-models-and-software.md) | beginner + | `ch05_models` |
| **II** | **Kinematics and collision** | | |
| 6 | [Forward kinematics: DH, product of exponentials, trees](06-forward-kinematics.md) | beginner + | `ch06_fk` |
| 7 | [Jacobians, singularities, manipulability](07-jacobians.md) | intermediate | `ch07_jacobian` |
| 8 | [Inverse kinematics: closed form, DLS, QP with barriers](08-inverse-kinematics.md) | intermediate | `ch08_ik` |
| 9 | [Collision checking](09-collision-checking.md) | intermediate | `ch09_collision` |
| **III** | **Path planning** | | |
| 10 | [Graph search](10-graph-search.md) | beginner + | `ch10_search` |
| 11 | [Sampling-based planning: RRT, RRT-Connect, RRT*, PRM](11-sampling-based-planning.md) | intermediate → advanced | `ch11_sampling` |
| 12 | [Optimization-based planning: CHOMP, TrajOpt, GCS](12-optimization-based-planning.md) | advanced | `ch12_optimization` |
| 13 | [Constrained planning](13-constrained-planning.md) | advanced | `ch13_constrained` |
| **IV** | **Trajectories, dynamics, control** | | |
| 14 | [Time parameterisation: profiles, TOPP, TOPP-RA](14-time-parameterization.md) | intermediate → advanced | `ch14_timing` |
| 15 | [Dynamics for planners](15-dynamics.md) | advanced | `ch15_dynamics` |
| 16 | [Tracking control: PD, computed torque, impedance, MPC](16-tracking-control.md) | intermediate → advanced | `ch16_tracking` |
| **V** | **Mobile robots** | | |
| 17 | [Kinematics and nonholonomic paths (Dubins)](17-nonholonomic-robots.md) | intermediate | `ch17_nonholonomic` |
| 18 | [The planning stack: global, local (DWA), path following](18-mobile-planning-stack.md) | intermediate | `ch18_mobile_local` |
| **VI** | **Legged robots** | | |
| 19 | [Floating base, contacts, stability (ANYmal)](19-legged-fundamentals.md) | intermediate → advanced | `ch19_legged_static` |
| 20 | [Walking: footsteps, LIPM, preview control](20-walking-lipm.md) | advanced | `ch20_lipm` |
| 21 | [Contact forces, MPC, whole-body control](21-contact-forces-mpc-wbc.md) | advanced → PhD | `ch21_contact_qp` |
| 22 | [Learning-based motion: RL, imitation, sim-to-real](22-learning-based-motion.md) | advanced → PhD | `ch22_learning` |
| **VII** | **Systems and research** | | |
| 23 | [Mobile manipulation and whole-body planning](23-mobile-manipulation.md) | advanced | `ch23_mobile_manip` |
| 24 | [Benchmarking planners honestly](24-benchmarking.md) | all | `ch24_benchmark` |
| 25 | [Case studies: what went wrong here](25-case-studies.md) (16 cases) | all | – |
| 26 | [Research frontier and open problems](26-research.md) | PhD | – |

## Reading paths

| reader | chapters |
|---|---|
| beginner (first robotics course) | 1–8, 10, 11, 14, 17, 18 |
| arm engineer | 5–9, 11–16, 24 |
| mobile robot engineer | 3, 9, 10, 17, 18, 24, then the planning cookbook |
| legged robot engineer | 4, 7, 15, 16, 19–22 |
| PhD student | the *(advanced)* sections, 12, 13, 20–22, 25, 26, READING.md |

## Running the code

```bash
pip install roboplan            # brings the C++ libraries (roboplan, Pinocchio, Coal, qpOASES) with CMake configs
cd code && ./run_all.sh         # Release build + all demos + figures
./run_all.sh --sanitize         # ASan + UBSan build in build-asan/
./run_all.sh ch11 ch14          # some demos only
```

Details: [`code/README.md`](code/README.md).
