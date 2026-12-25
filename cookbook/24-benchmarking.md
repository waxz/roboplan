# 24. Benchmarking planners honestly

*Level: all. Needs: chapter 11. Code: [`src/roboplan/ch24_benchmark.cpp`](code/src/roboplan/ch24_benchmark.cpp).*

Planner papers and pull requests live on benchmarks, and planning times are a statistically awkward quantity: skewed,
heavy-tailed, seed- and machine-dependent, and censored by timeouts. This project's guidelines for real-to-sim
(`docs/real_to_sim_guidelines.md`) apply here too: same conditions for every method, held-out data, rates of failure and
not only medians.

## Planning times are heavy-tailed

roboplan RRT-Connect, 300 random UR5 queries with the shelf and pillar, 1 s timeout (one run):

| step | failures | mean | median | p95 | p99 | max |
|---|---|---|---|---|---|---|
| 1.0 rad | 2 | 2.58 ms | 1.26 ms | 8.23 ms | 12.30 ms | 46.9 ms |
| 0.3 rad | 2 | 6.05 ms | 1.39 ms | 22.70 ms | 43.40 ms | 89.1 ms |

The p99 is 9–11× the median and the maximum ~30× (runs vary). The **mean is pulled up by the tail** (2.58 vs 1.26 ms).
Report median, p95/p99, max and failure rate; a robot that replans at 10 Hz cares about the p99, not the mean.

## Small benchmarks are noise

Resampling 10 queries per setting, the two step sizes swap ranks in **32–57 % of resamples** across runs of the demo:
the settings differ by ~10 % in median (bootstrap 95 % interval of the ratio [0.98, 1.28] with all 300 queries,
including 1.0), so with 10 queries a "result" is a coin flip. A first version of the demo asserted "p99 > 10× median";
runs gave 9.8–11.0, so the claim sat on its own noise and failed one run in three. Checks need margins too.

## A checklist

1. **Same problems**: identical start/goal sets, scenes and collision models for every method; publish them.
2. **Same budget**: wall-clock or node budget, same machine, same threads, same compiler flags (`-O3`, `-march`).
3. **Seeds**: many seeds per query; report the spread across seeds, not one lucky seed.
4. **Failures**: count timeouts; never compute medians only over successes without saying so (survivorship bias:
   a planner that fails hard queries looks fast).
5. **Quality**: path length *after* the same post-processing (shortcutting, timing); execution time of the timed
   trajectory, not just geometric length.
6. **Validity**: re-check results at a finer resolution than the planner used (chapter 9: 5 of 80 trajectories collided).
7. **Statistics**: bootstrap intervals or rank tests; report effect sizes.
8. **Held-out scenes**: a planner tuned on the benchmark must be tested on others.
9. **Hardware**: GPU/SIMD planners change what "fast" means; report hardware.

Standard suites: OMPL's benchmark tools and Planner Arena, MotionBenchMaker, the MoveIt benchmark suite; for mobile and
multi-robot planning, MovingAI maps (used by the ir-sim planning cookbook).

## Mirror

| idea | project code | result |
|---|---|---|
| tail statistics, rank flips | `ch24_benchmark.cpp` | p99 ≈ 10× median; 10-query rankings flip 32–57 % |
| evaluation guidelines | `docs/real_to_sim_guidelines.md` (fall rates, not only medians) | apply unchanged |
| planner benchmarks | roboplan `benchmarks/` (pytest-benchmark) | not run here |
