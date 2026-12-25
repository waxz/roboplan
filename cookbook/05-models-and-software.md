# 5. Robot models and software

*Level: beginner +. Needs: chapters 2–4. Code: [`src/roboplan/ch05_models.cpp`](code/src/roboplan/ch05_models.cpp).*

## Describing a robot

**URDF** (Unified Robot Description Format) is an XML tree of *links* (inertia, visual and collision geometry) joined
by *joints* (type, axis, origin, limits). It cannot express closed chains; MJCF (MuJoCo), SDF (Gazebo) and USD (Isaac)
can more. **SRDF** adds what a planner needs on top: joint *groups* ("arm"), named states ("home"), end effectors and
**disabled collision pairs** (adjacent links that always touch). **xacro** is a macro language that generates URDF.

Model problems a planner inherits:

- **Mass.** Masses come from CAD and are often wrong or missing (fixed links merged away, cables omitted). The rule in
  this project: **print the total mass of the compiled model**. The roboplan UR5 + gripper compiles to **20.99 kg**
  (a UR5 arm is 18.4 kg); the project's ANYmal to 64.49 kg (chapter 19).
- **Limits.** The roboplan UR5 model limits all joints to ±3.14 rad, velocity 3.15–3.2 rad/s, effort 150 N m
  (shoulder, elbow) and 28 N m (wrist). Chapter 8 shows how these ±π limits trap IK.
- **Collision geometry.** Meshes are exact but slow; primitives (spheres, capsules, boxes) are fast but approximate.
  With this model, **81 % of uniformly random configurations** are free of self- and floor collisions (demo).
- **Frames.** The tool frame (`tool0`), the base frame and their conventions (REP 103: x forward, z up; REP 199 for
  `base_link`/`odom`/`map`).

## The software stack

| layer | library | in this book |
|---|---|---|
| linear algebra | Eigen (C++), numpy | everywhere |
| kinematics and dynamics | **Pinocchio** (spatial algebra, RNEA, ABA, CRBA, analytical derivatives) | 5–8, 15, 19, 21 |
| collision and distance | **Coal** (formerly HPP-FCL), FCL, Bullet | via roboplan's `Scene` |
| planners | **roboplan** (RRT family, IK, TOPP-RA, Cartesian), OMPL, MoveIt 2, cuRobo, VAMP | 8, 11, 13, 14, 24 |
| optimisation | qpOASES, OSQP, ProxQP, IPOPT, acados, Crocoddyl | 21 |
| simulation | MuJoCo, Isaac Sim / Isaac Lab, Gazebo, ir-sim | 18, 22 |
| middleware | ROS 2 (MoveIt 2, Nav2, ros2_control) | text only |

**roboplan** (this project's fork: [github.com/waxz/roboplan](https://github.com/waxz/roboplan)) is a C++20 library on
Pinocchio with nanobind bindings: `Scene` (model + collision + groups), `SimpleIk`, `Oink` (QP-based IK with barriers),
`RRT` (RRT, RRT-Connect, RRT*, constrained CBiRRT2-style), `PathShortcutter`, `PathParameterizerTOPPRA` and a
Cartesian planner. Its design rules: one set of core types, no plugin layers, no middleware. `pip install roboplan`
ships the C++ libraries with CMake configs (a "cmeel" prefix), which is how this book's C++ demos link it.

**ROS 2** is where these meet a real robot: MoveIt 2 (arm planning, OMPL plugins, servoing), Nav2 (costmaps,
planners and controllers for mobile bases), `ros2_control` (hardware interfaces at 0.5–1 kHz). Learn the libraries
first; ROS adds transport, launch and tooling, not algorithms.

## Programming practice for planning code

- **C++ for the inner loop**: collision checks and FK run millions of times per plan; Pinocchio FK with all frames
  takes **0.39 µs** in C++ (chapter 6). Python is fine around it.
- **Errors as values**: roboplan returns `tl::expected<T, std::string>`; a failed plan is a normal outcome, not an
  exception. (Calling `.value()` on a failed `expected<void>` does not compile; this book's first draft tried.)
- **Determinism**: seed every random generator (`setRngSeed`) and log seeds; a planning bug you cannot replay is not
  fixable.
- **Sanitizers**: build with AddressSanitizer and UndefinedBehaviorSanitizer in CI (`./run_all.sh --sanitize`).
  One trap found here: Eigen switches its allocator when `__SANITIZE_ADDRESS__` is defined, so code built with ASan
  frees Pinocchio's (uninstrumented) matrices with the wrong function, a false heap-buffer-overflow in `~Model`. The
  fix is `EIGEN_MALLOC_ALREADY_ALIGNED=1` (see `code/CMakeLists.txt`). Thread sanitizer: `--tsan`.
- **Self-checking demos and tests**: every claim in this book is a `check(...)` in a program.

## Mirror

| idea | project code | result |
|---|---|---|
| roboplan as the arm stack | `code/include/mc/ur5.hpp` builds its UR5 scene | used in chapters 5–15, 24 |
| compiled-mass check | CLAUDE.md; `real2sim.robot_model` | done for UR5 and ANYmal |
| sanitizer builds | `code/run_all.sh --sanitize` | all demos pass under ASan + UBSan |
