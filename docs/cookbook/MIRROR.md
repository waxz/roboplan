# Keeping book and project in step

**The rule:** theory guides the experiment, the experiment corrects the theory. Neither changes alone.

| when | do |
|---|---|
| starting planning work | read the chapter first |
| an experiment confirms or contradicts a chapter | change the text and its Mirror table in the same commit |
| a mistake is explained | add it to [chapter 25](25-case-studies.md): symptom, belief, test, truth, lesson |
| a number changes | re-run the demo, change the number; never round a memory |
| an idea is only theory | say so ("none yet") |
| a published result is used | reproduce it, or mark it "quoted, not reproduced" |
| a library default bites | re-check results at a finer resolution, file it upstream if it is a bug |

Check: `code/run_all.sh` (and `--sanitize`). State and open questions: [PROGRESS.md](PROGRESS.md).

## Map

| chapter | project code | experiment | state |
|---|---|---|---|
| 2–3 rotations, C-space | Eigen, Pinocchio | `ch02`, `ch03` | demos |
| 4 hardware | roboplan joint-limit config | `ch04` | illustrative values |
| 5–8 models, FK, Jacobians, IK | roboplan `Scene`, `SimpleIk` | `ch05`–`ch08` (UR5) | in use; `Oink` not demonstrated |
| 9 collision | roboplan edge checks (bisection) | `ch09`, `ch14` part c | tunnelling at the default 0.05 rad step found |
| 10 search | none in roboplan | `ch10`, `ch18` | demos |
| 11 sampling | roboplan `RRT`, `PathShortcutter` | `ch11`, `ch24` | in use |
| 12 optimisation | none in roboplan | `ch12` | theory + demo only |
| 13 constrained | roboplan `PoseConstraint`, `ConstraintProjector` | `ch13` | in use |
| 14 timing | roboplan `PathParameterizerTOPPRA` | `ch14` | in use; acceleration-field spike open |
| 15 dynamics | Pinocchio RNEA | `ch15` | payload exceeds kinematically timed torque |
| 16 control | none in roboplan | `ch16` | demo |
| 17–18 mobile | planar joints in roboplan `Scene` | `ch17`, `ch18` | demos |
| 19, 21 legged statics, contact QP | Pinocchio, qpOASES | `ch19`, `ch21` | model checked (64.49 kg); no MPC/WBC |
| 20 walking | none | `ch20` | demo only |
| 22 learning | roboplan action-chunk example | `ch22` | demo only |
| 23 mobile manipulation | roboplan examples (not run) | `ch23` | demo only |
| 27 arm pipeline | reBot B601-RS vendor URDF, roboplan `attachObject`, gym-electric-motor C++ core (RobStride motors, FOC) | `ch27` | pick and place checked end to end, joints on their motors |
| 28 quadruped on stones | example-robot-data Go2 | `ch28` | crawl planner; dynamic gaits not here |
| 29 humanoid walking | example-robot-data G1 | `ch29` | open-loop plan; no feedback controller |
| 24 benchmarking | roboplan `benchmarks/`; [benchmark/REPORT.md](benchmark/REPORT.md) | `ch24`, `src/bench/` | in use |
