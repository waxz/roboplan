# Keeping book and project in step

**The rule:** theory guides the experiment, the experiment corrects the theory. Neither changes alone.

| when | do |
|---|---|
| starting planning work | read the chapter first; the plan names it |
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
| 4 hardware | `../motor-cookbook/`, `real2sim/actuator.py` | `ch04` | illustrative values |
| 5–8 models, FK, Jacobians, IK | roboplan `Scene`, `SimpleIk` | `ch05`–`ch08` (UR5) | in use; `Oink` not demonstrated |
| 9 collision | roboplan edge checks (bisection) | `ch09`, `ch14` part c | tunnelling at the default 0.05 rad step found |
| 10 search | ir-sim irplan (A*) | `ch10`, `ch18` | see the planning cookbook |
| 11 sampling | roboplan `RRT`, `PathShortcutter` | `ch11`, `ch24` | in use |
| 12 optimisation | none in roboplan | `ch12` | theory + demo only |
| 13 constrained | roboplan `PoseConstraint`, `ConstraintProjector` | `ch13` | in use |
| 14 timing | roboplan `PathParameterizerTOPPRA` | `ch14` | in use; acceleration-field spike open |
| 15 dynamics | Pinocchio RNEA | `ch15` | payload exceeds kinematically timed torque |
| 16 control | `real2sim/actuator.py` (PD + delay) | `ch16` | demo |
| 17–18 mobile | ir-sim (`usage/19`–`28`) | `ch17`, `ch18` | demos; details in the planning cookbook |
| 19, 21 legged statics, contact QP | `real2sim/` ANYmal model, `force_analysis.py` | `ch19`, `ch21` | model checked (64.49 kg); no MPC/WBC in the project |
| 20 walking | none | `ch20` | demo only |
| 22 learning | `go2_rl/`, `pace_repro/`, `real2sim/` | `ch22` | project work lives there |
| 23 mobile manipulation | roboplan examples (not run) | `ch23` | demo only |
| 24 benchmarking | `docs/real_to_sim_guidelines.md` | `ch24` | in use |
