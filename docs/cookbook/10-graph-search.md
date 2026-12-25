# 10. Graph search

*Level: beginner +. Needs: chapter 3. Code: [`src/plain/ch10_search.cpp`](code/src/plain/ch10_search.cpp).
For mobile robots in depth (grids, inflation, lattices, multi-robot): the planning cookbook in
`ir-sim/usage/28_mapf_eval/docs/cookbook/`.*

## From space to graph

Discretise $\mathcal{C}$ into a graph: grid cells (mobile robots), a **state lattice** of motion primitives that respect
the robot's kinematics (cars, chapter 17), or a roadmap of sampled configurations (PRM, chapter 11). Then search it.

## Dijkstra, A*, weighted A*

All keep a priority queue of frontier nodes ordered by $f = g + w\,h$: $g$ the cost so far, $h$ an estimate of the cost
to go.

- **Dijkstra**: $h = 0$; expands in order of cost; optimal.
- **A\***: $h$ admissible (never overestimates) ⇒ optimal; consistent ($h(u) \le c(u,v) + h(v)$) ⇒ each node expanded
  once. On an 8-connected grid the octile distance $\max(dx,dy) + (\sqrt2 - 1)\min(dx,dy)$ is exact without obstacles.
- **Weighted A\*** ($w > 1$): cost at most $w$ times optimal, often far fewer expansions.

On a 120 × 120 grid with 25 % random obstacles, corner to corner (demo):

| | cost | expansions |
|---|---|---|
| Dijkstra | 201.10 | 10,732 |
| A* | 201.10 | 5,013 |
| weighted A*, $w$ = 2 | 218.02 (+8 %) | **324** |

## Choices that change results

- **Connectivity**: 4- vs 8-connected, corner cutting (forbidden here: a diagonal step past an obstacle corner would
  clip it), any-angle variants (Theta*) for shorter paths.
- **Tie-breaking** among equal $f$ (prefer larger $g$) changes expansions by large factors on open maps.
- **Resolution**: completeness only at that resolution; a gap narrower than a cell disappears.

## (Advanced) Search in high dimensions and under change

- **Incremental search** (D* Lite, LPA*) repairs the previous solution when the map changes: the standard for mobile
  robots discovering obstacles.
- **Anytime search** (ARA*): start with a large $w$, lower it while time remains.
- **Search-based arm planning** (SBPL, motion-primitive lattices with informative heuristics from a lower-dimensional
  search) gives repeatable, bounded-suboptimal plans; repeatability matters in industry, where randomised plans
  surprise operators.
- **Multi-robot search** (CBS, LaCAM, PIBT): the planning cookbook.

## Mirror

| idea | project code | result |
|---|---|---|
| grid A*, inflation | ir-sim `usage/28_mapf_eval/cpp/` (irplan) | that book's chapters 4–5 |
| global path for a local planner | chapter 18 demo (A* on a 0.1 m grid) | lets DWA succeed in 20/20 fields |
