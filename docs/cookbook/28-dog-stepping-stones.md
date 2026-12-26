# 28. A robot dog on stepping stones: footsteps, balance and torques

*Level: intermediate → advanced. Demo: `ch28_dog_stepping_stones` (Pinocchio). Robot: Unitree Go2 from
[example-robot-data](https://github.com/Gepetto/example-robot-data) (`pip install example-robot-data`; upstream
`unitree_ros`, MPL-2.0).*

Chapter 19 stood a quadruped still and chapter 20 walked a point mass. This chapter plans a real quadruped across
terrain where a foot can go wrong: a 50 cm gap crossed on two rows of 8 cm stones, 0–4 cm high, placed irregularly.

## 1. The robot

| quantity | value |
|---|---|
| compiled mass | 16.09 kg (Unitree states about 15 kg; within 10 %) |
| legs | 3 joints each (hip ab/adduction, thigh, calf), thigh and calf 0.213 m |
| standing pose | thigh 0.8 rad, calf −1.5 rad: base 0.334 m above the ground |
| torque limits (URDF) | hip and thigh 23.7 N m, calf 45.4 N m |
| foot | collision mesh bottom 2.3 cm below the foot frame |

## 2. The planner

A **static crawl** (lift order RL, FL, RR, FR) keeps three feet down at all times. That makes balance a geometric
question: the centre of mass must be over the triangle of the three stance feet.

For each step:
1. **Foothold search.** The nominal foothold is 3/4 of a stride (10 cm) ahead of the leg's standing spot. Candidates
   lie on a 1 cm grid around it (−16…+6 cm, ±4 cm). Each must be at least 2.5 cm inside a stone edge, or on solid
   ground. It must also be **reachable by leg IK on the model** with the body where it is now and one stride later,
   since the foot stays put until its next step. The nearest valid candidate wins.
2. **Body shift.** The body moves so that it is centred over the four footholds. It never outruns the feet. Its CoM is
   then pushed into the support triangle of the three remaining feet, shrunk by 3.5 cm, over 0.6 s with a
   minimum-jerk profile.
3. **Swing.** Over 0.4 s the foot moves in xy along a minimum-jerk blend. In z it rises to 4 cm above the highest
   terrain under its path, then comes down.
4. **IK** for every 10 ms sample: three joints per leg, body pose given.

Two early versions failed in instructive ways (chapter 25, case 18):
- With a *horizontal reach radius* instead of IK, a rear foot ended 21 cm behind its hip with the calf at its
  straight-knee limit (2 × 0.213 cos 0.42 = 0.389 m of leg). The IK check alone also accepted it, on a different
  branch, so the planner bounds the leg length to 0.36 m as well.
- With the body advancing on a *clock* (a quarter stride per shift), it walked away from a rear foot that had found
  no stone ahead. Making the body follow the feet fixed it.

![Footholds of the four legs (front filled, hind hollow) and the CoM path across the gap; the CoM sways into each support triangle before a foot lifts.](figures/dog_stepping_stones.png)

*Footholds of the four legs (front filled, hind hollow) and the CoM path across the gap; the CoM sways into each support triangle before a foot lifts.*

## 3. Checks at every sample

| check | how | result |
|---|---|---|
| footholds | all 52 steps found (19 on stones); hind feet beyond the gap | ok |
| terrain-blind baseline | the nominal spot itself | **19 of 52** steps would land in the gap or on an edge |
| leg IK | foot error, distance to joint limits | 0.000 mm; ≥ 0.196 rad from every limit |
| static stability | CoM to the support-polygon edge | ≥ 3.3 cm |
| dynamic stability | ZMP of the cart-table model, $p = c - \frac{h}{g}\ddot c$ | ≥ 3.1 cm inside |
| contact forces | quasi-static minimum-norm forces from the 6 base equations | $f_z \ge 18$ N; $\lvert f_t\rvert/f_z \le 0.19$ (μ = 0.6) |
| torques | $\tau = g(q) - J_c^\top f$ | hip 8.3, thigh 6.3, calf 12.7 N m: 35 % of a limit at most |
| swing clearance | swing foot above the terrain under it | ≥ 0 mm |

**How fast can a static gait go?** Playing the same motion k times faster multiplies the CoM acceleration by k², and
the ZMP moves away from the CoM by $h\ddot c/g$:

| speed-up | duration | smallest ZMP margin |
|---|---|---|
| 1× | 52.0 s | +3.1 cm |
| 2× | 26.0 s | +0.6 cm |
| 3× | 17.3 s | −21.5 cm (falls) |

A static crawl stays balanced up to about 2× its planned speed. Faster walking needs a gait whose ZMP uses two feet
and a planner that includes dynamics: trot with contact-force MPC, chapter 21.

## 4. What this leaves out *(advanced → PhD)*

- **Footstep planning as search.** Greedy per-step choice works here because the stones are dense. On sparse terrain,
  search over foothold sequences (A* or MIQP: Deits & Tedrake 2014; mixed-integer convex regions) so that one step
  does not strand the next.
- **Terrain perception.** The heights here are known. Real systems build an elevation map and segment it into steppable
  regions (Fankhauser et al. 2018; Jenelten et al. 2022).
- **Dynamic gaits.** Trotting on stones needs footholds and contact timing planned together with the body's dynamics
  (TAMOLS, Jenelten 2022; contact-implicit MPC, chapter 26).

## Mirror

| idea | code | result |
|---|---|---|
| crawl footstep planner with IK reachability | `ch28_dog_stepping_stones.cpp` | 52 steps across a 50 cm gap |
| terrain-blind baseline | same program | 19/52 steps fail |
| static and ZMP stability, forces, torques | same program | all inside limits; speed limit about 2× |
| Go2 model | example-robot-data `go2_description` | 16.09 kg compiled |
