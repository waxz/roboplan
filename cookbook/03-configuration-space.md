# 3. Configuration space

*Level: beginner. Needs: chapter 2. Code: [`src/plain/ch03_cspace.cpp`](code/src/plain/ch03_cspace.cpp).*

## The idea

A **configuration** $q$ fixes the position of every point of the robot; the **configuration space** $\mathcal{C}$ is
the set of all of them. Planning for a complex body becomes planning for a point in $\mathcal{C}$. Obstacles become
**C-obstacles** $\mathcal{C}_\text{obs} = \{q : \text{robot}(q) \cap \text{obstacles} \ne \emptyset\}$ and the planner
searches $\mathcal{C}_\text{free}$.

![C-space of a 2-link arm](figures/cspace.png)

Two discs covering **2.0 % of the arm's reachable workspace** occupy **9.3 % of its C-space**, 4.8× more (demo): every
link at every angle can hit them. C-obstacles are almost never computed explicitly (exponential in dimension); planners
query a collision checker point by point (chapter 9) instead.

## Topology: what the space looks like

| robot | $\mathcal{C}$ | dimension |
|---|---|---|
| revolute joint with limits | interval $[q_\min, q_\max]$ | 1 |
| continuous revolute joint (wheel, UR wrist) | circle $S^1 = SO(2)$ | 1 |
| planar mobile base | $SE(2) = \mathbb{R}^2 \times S^1$ | 3 |
| drone, floating base of a legged robot | $SE(3)$ | 6 |
| 6-DoF arm | $T^6$ or a box in $\mathbb{R}^6$ | 6 |
| ANYmal (base + 12 joints) | $SE(3) \times \mathbb{R}^{12}$ | 18 |

On a circle, 170° and −170° are **20° apart, not 340°** (demo). A planner that uses a Euclidean metric on a continuous
joint makes detours and its nearest-neighbour search returns the wrong node; roboplan tags each coordinate as $\mathbb{R}$
or $SO(2)$ so that its k-d tree wraps correctly, and does not yet support $SO(3)$ (floating) joints.

## Distance metrics

Sampling planners need a distance in $\mathcal{C}$. Joint-space Euclidean distance is cheap but treats a shoulder radian
like a wrist radian although the shoulder sweeps far more volume; weighted metrics (by link length or swept volume) and
workspace metrics (end-effector displacement) are common alternatives. For $SE(2)$, mixing metres and radians needs a
length scale (e.g. the robot radius). The metric sets what "nearest" and "short" mean, so it changes paths and timings.

## Dimension

$\mathcal{C}$ grows with every joint; a grid with 100 cells per axis has $10^{12}$ cells in 6-D. This is why arms use
sampling (chapter 11), and why legged robots plan in reduced spaces (CoM, footholds; chapters 19–21) or learn
policies (chapter 22).

## (Advanced) Structure that planners exploit

- **Narrow passages**: regions of small measure that connect large free regions. Uniform sampling's chance to land in
  one scales with its volume fraction, so success collapses (chapter 11 measures it).
- **Manifold constraints**: a closed chain or "keep the cup upright" restricts $\mathcal{C}$ to a lower-dimensional
  manifold of measure zero, where uniform sampling never lands; projection is needed (chapter 13).
- **Components**: a constraint can split the free space into components that no path connects (chapter 13 finds this
  for the UR5).

## Mirror

| idea | project code | result |
|---|---|---|
| $\mathbb{R}$ / $SO(2)$ product metric | roboplan `roboplan_rrt` k-d tree (nanoflann) | used; $SO(3)$ unsupported |
| C-space of a mobile base on a grid | ir-sim planning cookbook (grid, inflation) | see that book |
