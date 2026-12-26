# roboplan

Modern robot motion planning library based on [Pinocchio](https://github.com/stack-of-tasks/pinocchio).
This is the documentation site of the [waxz/roboplan](https://github.com/waxz/roboplan) fork of
[open-planning/roboplan](https://github.com/open-planning/roboplan).

## On this site

- **[The motion planning cookbook](cookbook/)**: robot motion planning for arms, mobile bases and legged robots,
  with the math, mechanics, electronics and programming behind it, beginner to PhD level. 29 chapters, ending with complete pipelines for a low-cost arm (reBot B601-RS), a robot
  dog (Unitree Go2) and a humanoid (Unitree G1); every number
  is printed and checked by a C++ demo built on roboplan ([code](https://github.com/waxz/roboplan/tree/main/docs/cookbook/code)).
- **[Benchmark report: edge-check resolution, thin obstacles and planning-time tails in roboplan](cookbook/benchmark/REPORT.md)**:
  how often RRT-Connect + shortcutting return paths that collide with thin obstacles at different collision-check
  steps, what obstacle padding does, planning-time distributions of RRT and RRT-Connect, and a reproduction of
  acceleration spikes in TOPP-RA output.

## Library documentation

- API and concepts: [roboplan.readthedocs.io](https://roboplan.readthedocs.io) (sources in
  [`docs/source/`](https://github.com/waxz/roboplan/tree/main/docs/source)).
- Building the documentation: [docs/README.md](README.md).

## Packages

`roboplan_core` (scene, collision, constraints, path utilities), `roboplan_simple_ik`, `roboplan_oink` (QP IK),
`roboplan_rrt` (RRT, RRT-Connect, RRT*, constrained), `roboplan_toppra` (time parameterisation),
`roboplan_cartesian_planning`, `roboplan_example_models`, `roboplan_examples`. Install: `pip install roboplan`.
