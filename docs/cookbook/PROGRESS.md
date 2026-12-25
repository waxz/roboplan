# Progress (2026-12-25)

## What exists

| part | where | state |
|---|---|---|
| cookbook, 26 chapters, beginner to PhD | this folder | written; 23 chapters with self-checking C++ demos |
| C++ demos | `code/` (CMake, header-only helpers in `code/include/mc/`) | 23/23 pass in Release and under ASan + UBSan |
| figures | `figures/` from `code/plot_figures.py` (CSV written by the demos) | 4 figures |
| environment | `~/.venv-roboplan` (Python 3.12, `pip install roboplan` 0.9, Pinocchio 4.1): supplies the C++ libraries | used by `run_all.sh` |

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

## Benchmark report

[benchmark/REPORT.md](benchmark/REPORT.md) (programs in `code/src/bench/`): at the default 0.05 rad step 4.9–6.3 % of
RRT-Connect + shortcut paths collide (mostly edge/corner grazes, at any shelf thickness); 0.005 rad fixes 4/8 cm shelves
at 7–9× time; 1–2 cm padding fixes all at no extra time. RRT-Connect 8.9 ms median / 187 ms p99 / 1 % timeouts, RRT
27 ms / 7.3 % timeouts at 1 s; 5 queries solved by neither planner with any seed. TOPP-RA acceleration spikes: 3 of 91,514 samples, at full
stops.

## Open

1. **TOPP-RA acceleration field**: two samples per trajectory report 3.8–4.2× the acceleration limit while positions
   stay within it. Needs a minimal reproduction and an upstream issue (roboplan / toppra).
2. **Edge-check defaults**: propose a finer default or a clearance-based (conservative advancement) edge check for
   roboplan; measure the time cost.
3. **OInK** (QP IK with barriers) and the Cartesian planner are described but not demonstrated.
4. **Legged MPC/WBC**: only the force QP is implemented; a convex MPC on the ANYmal model would connect chapter 21 to
   the project's real2sim data.
5. **Footstep planning on terrain** (chapter 20): none yet.
6. Figures for chapters 11 (trees), 18 (DWA runs) and 21 (feasible accelerations) would help beginners.
