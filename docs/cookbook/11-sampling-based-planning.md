# 11. Sampling-based planning

*Level: intermediate → advanced. Needs: chapters 3, 9. Code:
[`src/roboplan/ch11_sampling.cpp`](code/src/roboplan/ch11_sampling.cpp) (our own RRT, RRT-Connect, RRT*, PRM; then
roboplan on the UR5).*

Sampling planners never build $\mathcal{C}_\text{free}$. They sample configurations, ask the collision checker, and
connect samples with straight edges. This makes them dimension-agnostic, which is why arms use them.

## The algorithms

**RRT** (LaValle 1998). Grow a tree from the start: sample $x$ (the goal with probability ~0.1, *goal bias*), find the
nearest node, step toward $x$ by at most $\eta$, add the step if the edge is free. The tree is drawn toward unexplored
space (the *Voronoi bias*: nodes with large Voronoi regions get extended most).

**RRT-Connect** (Kuffner & LaValle 2000). Two trees, from start and goal; one EXTENDs toward a random sample, the other
CONNECTs greedily toward the new node until it reaches it or hits something; swap roles. Usually much faster.

**RRT\*** (Karaman & Frazzoli 2011). After adding a node, choose the cheapest parent among neighbours within radius
$r_n = \gamma(\log n / n)^{1/d}$ and **rewire** neighbours through the new node if that lowers their cost. With $\gamma$
above a threshold, cost converges to the optimum (*asymptotic optimality*); plain RRT converges to a suboptimal path
with probability one.

**PRM** (Kavraki et al. 1996). Sample $n$ free configurations, connect pairs within radius $r$ by free edges, answer
queries by connecting start and goal to the roadmap and running A*. Building is expensive; queries are cheap. Good when
the world is static and queries many (a fixed work cell).

## Narrow passages, measured

A point robot in the unit square, a wall with one gap, from (0.1, 0.9) to (0.9, 0.9): every path must pass the gap. Our
own implementations, every edge checked exactly, 50 seeds, step 0.05:

| gap | planner | solved | median length (optimum) | median nodes | collision queries |
|---|---|---|---|---|---|
| 0.20 | RRT | 50/50 | 1.491 (1.000) | 110 | 246 |
| | RRT-Connect | 50/50 | 1.445 | 48 | 167 |
| | RRT* (3,000 iterations) | 50/50 | **1.020** | 2,934 | 20,393 |
| 0.05 | RRT | 50/50 | 1.510 (1.097) | 137 | 421 |
| | RRT-Connect | 50/50 | 1.609 | 60 | 221 |
| | RRT* | 50/50 | 1.119 | 2,867 | 20,015 |
| 0.01 | RRT | **39/50** | 1.499 (1.124) | 343 | 1,326 |
| | RRT-Connect | 46/50 | 1.626 | 108 | 505 |
| | RRT* | 37/50 | 1.146 | 2,660 | 19,024 |

- Shrinking the gap from 0.2 to 0.01 multiplies RRT's collision queries by 5 and drops it to 39/50 within budget:
  uniform sampling rarely lands in a region of small volume.
- RRT-Connect finds paths with the fewest queries but not short ones; RRT* paths are within 2 % of optimal at gap 0.2
  and cost ~100× more queries.
- A PRM with 1,000 nodes (radius 0.08) built with 19,608 queries answered all 200 random queries afterwards, across the
  wall included: the build cost pays off over many queries.

Remedies for narrow passages: bridge-test or Gaussian sampling (sample near obstacle boundaries), retraction, biased
sampling from workspace information, learned samplers, and simply bidirectional search.

## roboplan on the UR5

100 random collision-free start/goal pairs with a shelf and a pillar in front of the robot; only 57 of the straight
joint-space lines are free.

| planner | solved (2 s) | time median | time p95 | path length | after shortcutting |
|---|---|---|---|---|---|
| RRT | 95 | 3.7 ms | 93.4 ms | 9.12 rad | 6.30 rad |
| RRT-Connect | 96 | **1.2 ms** | **7.5 ms** | 7.37 rad | 6.29 rad |
| RRT*-Connect, 0.2 s budget | 96 | 200 ms (budget) | 201 ms | 7.11 rad | 6.22 rad |

Use RRT-Connect plus **shortcutting** (pick two points on the path, replace the section by a straight free segment,
repeat): it removes most of RRT*'s advantage at a fraction of the time. The few unsolved queries are likely in a
different free component (under the shelf); a planner cannot tell "hard" from "impossible" (it is only probabilistically
complete), so production systems cap time and fall back.

## Parameters that matter

| parameter | effect | roboplan default |
|---|---|---|
| step $\eta$ (`max_connection_distance`) | too small: many nodes; too large: edges collide often | 3.0 |
| edge check step | tunnelling vs time (chapter 9) | 0.05 rad |
| goal bias | faster in open space, stuck in traps | 0.15 |
| metric | what "nearest" means (chapter 3) | $\mathbb{R}$/$SO(2)$ product |
| nearest-neighbour structure | linear scan O(n) vs k-d tree O(log n) | nanoflann k-d tree |

## (Advanced) Theory and modern variants

- **Probabilistic completeness**: if a path with clearance $\delta > 0$ exists, the probability of failure decays
  exponentially in the number of samples; the rate depends on $\delta$ (narrow passages) and on the
  "$\epsilon$-goodness/expansiveness" of the space (Hsu, Latombe & Motwani).
- **Asymptotic optimality** needs connection radius $\gamma_\text{PRM*} > 2(1+1/d)^{1/d}(\mu(\mathcal{C}_\text{free})/\zeta_d)^{1/d}$;
  the $\log n / n$ scaling keeps $O(\log n)$ neighbours per node.
- **Faster convergence**: Informed RRT* (sample only in the ellipse that can improve the current cost), BIT* and AIT*
  (batch, heuristic ordering, lazy edge evaluation), FMT* (marching on a batch of samples).
- **Lazy collision checking** (Lazy PRM, LazySP): check edges only on the candidate path, since checks dominate time.
- **Hardware parallelism**: VAMP vectorises FK and collision checks with SIMD (plans in microseconds); cuRobo runs
  thousands of parallel optimisations on a GPU. These change the trade-offs above: dense checks become cheap.
- **Kinodynamic planning** (state = position and velocity, edges from controls): SST, kinodynamic RRT*; needed for
  cars, drones and legged robots without a geometric shortcut (chapter 17).

## Mirror

| idea | project code | result |
|---|---|---|
| RRT, RRT-Connect, RRT*, planToAny | roboplan `RRT` | RRT-Connect: 1.2 ms median, 7.5 ms p95 on the shelf scene |
| shortcutting | roboplan `PathShortcutter` | 7.37 → 6.29 rad |
| benchmarking variance | chapter 24 | rankings from 10 queries flip 32–57 % of the time |
