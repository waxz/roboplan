# Progress (2026-12-26)

## What exists

| part | where | state |
|---|---|---|
| cookbook, 29 chapters, beginner to PhD | this folder | written; 26 chapters with self-checking C++ demos |
| C++ demos | `code/` (CMake, header-only helpers in `code/include/mc/`) | 26/26 pass in Release; ASan + UBSan: the 23 earlier demos and ch19, ch21, ch27, ch28, ch29 re-run after the new chapters |
| robot models | reBot B601-RS (vendor URDF, `tools/get_rebot.sh`), Go2 and G1 (`pip install example-robot-data`), UR5 (roboplan), ANYmal (`ANYMAL_URDF`) | compiled masses printed and checked against vendor figures |
| figures | `figures/` from `code/plot_figures.py` (CSV written by the demos) | 4 figures |
| environment | a venv with `pip install roboplan` (0.9, Pinocchio 4.1): supplies the C++ libraries | used by `run_all.sh` |

## Key results

| question | answer | chapter |
|---|---|---|
| does a fixed edge-check step miss thin obstacles in practice? | yes: roboplan's default 0.05 rad let 2/20 shortcut paths and 5/80 trajectories through a 4 cm shelf; 0.005 rad: none | 9, 14 |
| why does local IK fail on the UR5 model? | clipping at its ±π limits (30 % vs 86 % without); 50 random restarts give 100 % | 8 |
| how much does RRT-Connect + shortcutting give up against RRT*? | 6.29 vs 6.22 rad after shortcutting, at 1.2 ms vs a 200 ms budget | 11 |
| are kinematically timed trajectories dynamically feasible? | not with the rated 5 kg payload: shoulder needs 169 N m (limit 150) | 15 |
| does a constraint disconnect the arm's space? | "gripper down" on the UR5: random pairs 4/20 solvable, same-branch pairs 20/20 | 13 |
| ANYmal statics | 632.7 N carried, knee 50.2 N m standing; 3-foot stance needs a 0.078 m CoM shift | 19 |
| contact QP limits | friction μg until the rear-foot tip-over limit g d/h = 10.70 m/s² | 21 |
| benchmark noise | 10-query rankings flip 32–57 %; p99 ≈ 10× median | 24 |
| reBot arm vs its product page | 6.550 kg vs 6.7 kg; J1 ±160° (page ±150°), J2/J3 0–180° (page 0–220°); torque limits are the motors' peaks | 27 |
| pick and place: must the planner know the carried object? | object-blind: 10/20 transfers hit the wall; attached: 0/20 | 27 |
| timing dense Cartesian paths | LinearBlend 0.42 s vs Hermite 1.83 s per 8 cm move; task 5.38 vs 11.00 s; line kept within 0.12 mm | 27 |
| reBot joints on their motors (RobStride 06/00 from the datasheet, FOC, MIT mode) | tracking ≤ 0.46° with RNEA feed-forward (7.7° without); J2 draws 76 % of its rated RMS current, 28 % of peak | 27 |
| reBot payload | rated 2.5 kg needs 25.6 N m at J2 within 70 % reach (36 N m peak); 5 kg needs 38.2 N m | 27 |
| convex-hull collision models | 731 k → 5.3 k triangles; a link3–link5 hull artifact (0 % vs 11 % contact) blocked every top-down grasp until the matrix was rebuilt against the CAD meshes | 27 |
| Go2 across a 50 cm gap on stones | 52 steps (19 on stones); terrain-blind: 19/52 fail; margins ≥ 3.3 cm static, 3.1 cm ZMP; torques ≤ 35 %; static crawl balanced up to 2× speed | 28 |
| G1: LIPM plan on the full model | full-model ZMP up to 103 mm from the LIPM's, 24 mm off the feet, ankle at 101 %; two-stage preview control: RMS 26 → 3.1 mm, margin +19 mm, ankle 71 % | 29 |

## Benchmark report

[benchmark/REPORT.md](benchmark/REPORT.md) (programs in `code/src/bench/`): at the default 0.05 rad step 4.9–6.3 % of
RRT-Connect + shortcut paths collide (mostly edge/corner grazes, at any shelf thickness); 0.005 rad fixes 4/8 cm shelves
at 7–9× time; 1–2 cm padding fixes all at no extra time. RRT-Connect 8.9 ms median / 187 ms p99 / 1 % timeouts, RRT
27 ms / 7.3 % timeouts at 1 s; 5 queries solved by neither planner with any seed. TOPP-RA acceleration spikes: 3 of 91,514 samples, at full
stops.

## Open

0. **New chapters 27–29.** Arm: replace the assumed reBot joint limits (2 rad/s, 8 rad/s²) with measured ones; the
   motor simulation (RobStride 06 / 00 reconciled from the datasheet) runs joint by joint and has no thermal state, so
   J2's 76 % of rated RMS current needs a thermal model ([motor cookbook, chapter 12](https://waxz.github.io/gym-electric-motor/motor-cookbook/12-thermal.html)) before longer tasks. Dog: footstep search over sequences (not greedy) for sparse stones; a
   trot with contact MPC. Humanoid: feedback (DCM), a QP for the double-support force split, the motor behind the
   35 N m ankle.

1. **TOPP-RA acceleration field**: two samples per trajectory report 3.8–4.2× the acceleration limit while positions
   stay within it. Needs a minimal reproduction and an upstream issue (roboplan / toppra).
2. **Edge-check defaults**: propose a finer default or a clearance-based (conservative advancement) edge check for
   roboplan; measure the time cost.
3. **OInK** (QP IK with barriers) and the Cartesian planner are described but not demonstrated.
4. **Legged MPC/WBC**: only the force QP is implemented; a convex MPC on the ANYmal model is the next step for
   chapter 21.
5. **Footstep planning on terrain** (chapter 20): none yet.
6. Figures for chapters 11 (trees), 18 (DWA runs) and 21 (feasible accelerations) would help beginners.
