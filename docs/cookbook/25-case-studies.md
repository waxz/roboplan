# 25. Case studies: what went wrong here

*Level: all. Each case: symptom, what we believed first, the test that settled it, the truth, the lesson. All come
from writing this book's demos; each is reproduced by the named program.*

**1. Two obstacles that touch.** *Symptom:* `randomCollisionFreePositions()` returned nothing; the program died with
`bad_optional_access`. *Belief:* the obstacles fill the workspace. *Test:* with the shelf alone 73.5 % of random
configurations were free, with the pillar alone 76 %, with both **0 %**; `getCollidingPairs` named `(pillar, shelf)`.
*Truth:* roboplan checks obstacle–obstacle pairs; the pillar passes through the shelf. *Lesson:* allow collisions between
world objects that touch by design (`allowed_collision_bodies`), and print colliding pairs before suspecting a planner
(`include/mc/ur5.hpp`).

**2. Paths through a 4 cm shelf.** *Symptom:* Hermite trajectories, which follow the path exactly, collided. *Belief:*
a TOPP-RA bug. *Test:* re-check the shortcut paths at 0.001 rad: 2 of 20 already collide but pass at 0.05 rad. *Truth:*
the shortcutter's (and RRT's) default 0.05 rad edge check tunnels through thin obstacles. *Lesson:* check thin
obstacles with fine steps, pad them, or use continuous checks; validate results at a finer resolution than the planner
used (`ch14_timing.cpp`).

**3. Acceleration spikes that are not in the motion.** *Symptom:* reported accelerations 3.8–4.2× the limit at two
samples. *Test:* second differences of the positions stay within the limit. *Truth (so far):* the reported acceleration
array disagrees with the positions at Hermite/Cubic waypoints. *Lesson:* derive what you check from the quantity the
robot executes (positions), and do not feed a reported acceleration forward unchecked. Open: upstream issue.

**4. The IK solver that could not cross ±π.** *Symptom:* DLS solved only 30 % of reachable UR5 goals. *Belief:* poor
damping or step size. *Test:* the same solver without joint limits: 86 %. *Truth:* clipping at the model's ±π limits
traps the iterate on the wrong side. *Lesson:* use random restarts (100 % with 50) or limit-aware solvers (QP IK), and
check model limits against the real robot's (`ch08_ik.cpp`).

**5. "5° tilt" that is 7.07°.** *Symptom:* constrained paths tilted 7.08°. *Belief:* a projection bug. *Truth:* bounds
of ±5° on roll and pitch allow $\arccos(\cos^2 5°) = 7.07°$. *Lesson:* a box in Euler angles is not a cone; read the
constraint's documentation (`ch13_constrained.cpp`).

**6. Constrained planning that "fails".** *Symptom:* 4/20 random constrained pairs solved. *Test:* only 6/20 pairs shared
an elbow/wrist branch; near-home pairs: 20/20. *Truth:* the constraint splits the arm's space into components.
*Lesson:* check connectivity (IK branches) before blaming the planner or adding time.

**7. Waypoints that slide out of an obstacle.** *Symptom:* a CHOMP result looked collision-free with the obstacle on
the straight line. *Test:* check the segments: clearance −0.2 m. *Truth:* without projecting the obstacle gradient
orthogonally to the motion, waypoints slide along the path, leaving segments inside the obstacle. *Lesson:* check
continuous trajectories, not waypoints (`ch12_optimization.cpp`).

**8. Converged zig-zags.** *Symptom:* CHOMP paths up to 5.5 m long for a 1.4 m problem, unchanged at 3,000 iterations.
*Truth:* the speed-weighted obstacle term with a large weight feeds back (zig-zags raise speed, speed raises the push).
*Lesson:* convergence is not correctness; look at the result.

**9. The DWA robot that stood still.** *Symptom:* DWA reached the goal in 0/20 cluttered fields without colliding.
*Test:* trace the scores: standing still scored highest next to obstacles, then turning away scored lower than stopping.
*Truth:* cost-term balance, twice. *Lesson:* a local planner's behaviour is its cost function; then add a global path
(20/20) (`ch18_mobile_local.cpp`).

**10. A tip-over limit off by 13 %.** *Symptom:* the contact QP allowed 10.70 m/s² where "g d / h" gave 9.31.
*Truth:* forward acceleration unloads the front feet; the rear feet's distance sets the limit. *Lesson:* when an
optimiser disagrees with a formula, check the formula's assumptions (`ch21_contact_qp.cpp`).

**11. A sign that made "on the diagonal" 2× off it.** *Symptom:* the trot stance was infeasible even with the CoM "on"
the support line. *Truth:* the offset's sign was wrong. *Lesson:* test the zero case of every geometric construction.

**12. Walking that started too soon.** *Symptom:* preview control's ZMP left the foot by 0.43 m in the first 30 ms.
*Truth:* the first step began before the controller had standing time to move the CoM. *Lesson:* the LIPM's divergent
dynamics need anticipation; give it time (`ch20_lipm.cpp`).

**13. Randomising the wrong range.** *Symptom:* domain randomisation made no difference. *Truth:* delays of 0–5 ms were
too small to matter for these gains; 0–20 ms (bus-scale) did. *Lesson:* randomise realistic ranges of what varies
(`ch22_learning.cpp`).

**14. A narrow passage on the straight line.** *Symptom:* RRT-Connect solved the "narrow passage" in 25 nodes. *Truth:*
start and goal were placed so that the straight line passed through the gap. *Lesson:* make sure a benchmark tests what
it claims; an earlier 2-link-arm version showed no effect of the gap width at all and was replaced (`ch11_sampling.cpp`).

**15. A claim sitting on its noise.** *Symptom:* the benchmark demo failed one run in three. *Truth:* "p99 > 10×
median" with measured 9.8–11.0. *Lesson:* timing claims need margins and repeated runs (`ch24_benchmark.cpp`).

**16. Sanitizer reports in a library destructor.** *Symptom:* AddressSanitizer: heap-buffer-overflow in Pinocchio's
`~Model`. *Belief:* a Pinocchio bug. *Truth:* Eigen changes its allocator when `__SANITIZE_ADDRESS__` is defined, so
memory allocated in the uninstrumented library is freed with the instrumented build's function.
*Lesson:* with prebuilt Eigen-based libraries, define `EIGEN_MALLOC_ALREADY_ALIGNED=1` under ASan; and time-budgeted
claims cannot be enforced in a 10× slower sanitizer build (`check_timed`).

**17. A convex hull that blocks the arm's own wrist.** *Symptom:* IK found no top-down grasp on the reBot arm; a pose
taken from forward kinematics was "in collision" with itself. *Belief:* the pose is unreachable. *Test:* print the
colliding pairs (`link3 <-> link5`), then compare 600 random configurations with the CAD meshes: link3–link5 touch in
0 % with meshes, in 10.5 % with convex hulls. *Truth:* link5 swings through a fork in link3; the hull fills the fork.
*Lesson:* when you simplify collision geometry, rebuild the self-collision matrix against the original meshes
(`tools/rebot_hulls.py`, chapter 27). The same check found the fingers (0 % vs 94 %).

**18. A foot left behind.** *Symptom:* leg IK on the Go2 failed by 87 mm mid-walk; the calf sat at its straight-knee
stop. *Belief:* an IK bug. *Test:* print the failing sample: a rear foot 21 cm behind its hip. *Truth:* two planner
errors. The reach test was a horizontal radius (and an IK test alone found a branch the tracking IK was not on), and
the body advanced on a clock while that foot had found no stone ahead. *Lesson:* check reachability with the robot's
kinematics over the whole time the foot stays down, and let the body follow the feet (`ch28_dog_stepping_stones.cpp`).

**19. A point-mass plan that tips the humanoid.** *Symptom:* the LIPM's ZMP was 19 mm inside the feet, and the IK
tracked the CoM to 0.25 mm, yet the G1's ankle needed 101 % of its torque. *Test:* compute the ZMP of the full model
from its centroidal momentum, and confirm it with the inverse-dynamics centre of pressure (8 µm apart): 24 mm *outside*
the foot. *Truth:* swing-leg and arm angular momentum plus a 17 mm CoM height change, all absent from the LIPM.
*Lesson:* check a simplified-model plan on the full model; correct it (two-stage preview control: RMS ZMP error
26 → 3.1 mm) before trusting it (`ch29_humanoid_walk.cpp`).

**20. A vector built from two temporaries.** *Symptom:* the pick-and-place demo passed in Release and died at start-up
under AddressSanitizer with `std::length_error: cannot create std::vector larger than max_size()`. *Belief:* an
ASan/library ABI problem like case 16. *Truth:* `std::vector<int>(scene->getJointGroupInfo("arm")->q_indices.begin(),
scene->getJointGroupInfo("arm")->q_indices.end())` takes `begin()` and `end()` from two different temporary copies;
the Release build happened to read the right memory. *Lesson:* keep the object whose iterators you take; and run the
sanitizer build on every new demo, since undefined behaviour can pass every functional check (`ch27_arm_pick_place.cpp`).
