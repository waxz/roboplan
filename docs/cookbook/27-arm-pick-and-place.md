# 27. A complete arm pipeline: pick and place on a low-cost 6-DoF arm

*Level: intermediate → advanced. Demo: `ch27_arm_pick_place` (roboplan + Pinocchio). Robot: the
[reBot Arm B601-RS](https://www.seeedstudio.com/reBot-Arm-B601-RS-Assembled-Kit-with-Gripper-p-6865.html) (Seeed
Studio, open hardware), with the vendor's own model from
[Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) (`Rebot_Arm_description/RS`).
Fetch it with `./code/tools/get_rebot.sh`.*

Chapters 6–16 treat each stage on its own. This chapter joins them on a real, inexpensive arm and checks the joints
between them. That is where pipelines usually break: the IK branch the planner starts from, the object the planner
forgets, the timing that stops at every waypoint, the torque nobody computed.

## 1. The robot, checked against its data sheet

Before planning, compare the compiled model with the product page (chapter 5):

| quantity | product page | vendor URDF (compiled) | verdict |
|---|---|---|---|
| mass | 6.7 kg | **6.550 kg** (README: measured masses) | 2 % low (cables, screws); fine |
| reach | 754 mm | 0.774 m from J2 to the fingertip frame | consistent |
| J1 range | ±150° | ±160.4° | **URDF wider than the page** |
| J2, J3 range | 0°–220° | 0°–180° | **URDF narrower** |
| J4, J5 / J6 | ±90° / ±180° | ±90° / ±180° | match |
| motors | 3× RobStride 06 (J1–J3), 4× RobStride 00 (J4–J6, gripper) | effort 36 N m (J1–J3), 14 N m (J4–J6) | the URDF holds the motors' **peak** torques |
| speed | not stated | 40–50 rad/s | motor no-load speeds, not joint limits |
| rated / max payload | 2.5 kg / 5 kg (short tests) | – | checked below |

The vendor gives no joint speed or acceleration limits. The demo therefore plans with stated, conservative assumptions:
2 rad/s, 8 rad/s², 100 rad/s³ (`include/mc/rebot.hpp`). Replace them when you have measured values.

**Collision model.** The URDF reuses the 35 MB visual meshes for collision: 731,456 triangles. `tools/rebot_hulls.py`
replaces each with its convex hull, leaving 5,266 triangles. Hulls only add volume, which is the safe direction for a
planner, but they add it everywhere. On 1,000 random configurations the tool compares hulls with the CAD meshes, as a
setup assistant would:

| link pair | CAD meshes in contact | hulls in contact | action |
|---|---|---|---|
| parent–child (8 pairs) | 100 % | 100 % | skip ("Always") |
| link3–link5 | **0 %** | **11.3 %** | skip: link5 swings through link3's fork, which the hull fills |
| left–right finger | 0 % | 93.9 % | skip: the fingers slide past each other |
| everything else | 0–6 % | 0–6 % | checked |

Without the link3–link5 rule, the arm's ordinary "gripper down" poses are reported in self-collision and IK finds
nothing (case 17 in chapter 25).

## 2. The pipeline

```
 home ──RRT-Connect──► pre-grasp ──Cartesian 8 cm──► grasp ─attach─► lift 8 cm ──RRT-Connect (object attached)──►
 pre-place ──Cartesian──► place ─detach─► retreat ──RRT-Connect──► home        every segment: TOPP-RA, RNEA, checks
```

| stage | method | detail |
|---|---|---|
| grasp poses | IK (roboplan `SimpleIk`) from 40 starts; keep the distinct solutions, take the one nearest the previous configuration | top-down, fingers across the object |
| approach / retreat | IK continuation: 5 mm steps, each seeded with the previous solution, no restarts | stays on one IK branch; fails if a step jumps > 0.1 rad |
| transits | RRT-Connect + shortcutting, edge step 0.01 rad, wall padded by 1.5 cm | verified on the unpadded scene at 0.002 rad (chapter 9, benchmark report) |
| carrying | `Scene::attachObject` to the gripper; the fingers may touch the object | the planner sees the object in the hand |
| timing | TOPP-RA, Hermite vs LinearBlend | see below |
| dynamics | Pinocchio RNEA with the object's inertia added to joint 6 while carried | against the URDF torque limits |

**The arm's top-down workspace is small.** J4 and J5 stop at ±90°. With the gripper pointing straight down, the
object 36 cm from the base can be reached only below about 12 cm. The first version of the demo asked for a top-down
home pose 30 cm up, and IK found nothing. Home is therefore a joint configuration (gripper 45° down, above the wall),
and approach, lift and retreat are 8 cm, not 12. Map a workspace before you choose poses in it.

## 3. Results

| question | result |
|---|---|
| does the planner need to know about the object in the hand? | object-blind planner: **10 of 20** transfer paths hit the wall with the object; object attached: **0 of 20** |
| straight-line moves by IK continuation | 17 waypoints; sideways drift 0.12 mm after timing |
| Hermite (stop at every waypoint) vs LinearBlend | Cartesian moves 1.83 s → **0.42 s**; whole task 11.00 s → **5.38 s** |
| timed trajectories against the true geometry, object where it is | 0 colliding segments |
| peak joint torques during the task | 3.2, 12.0, 7.9, 2.2, 0.5, 0.04 N m (limits 36 / 14) |
| J2 holding torque, rated 2.5 kg | up to 33.9 N m anywhere, **25.6 N m within 70 % of the reach** (the page's recommended workspace) |
| J2 holding torque, 5 kg | 52.5 N m anywhere, 38.2 N m within 70 % of the reach: **above the 36 N m peak**. "5 kg" is a short test, as the page says |

Two lessons generalise:
- **Model what you carry.** The attached object is part of the robot for collision checking (and for dynamics). Half of
  the object-blind plans would have swung the box into the wall.
- **Time dense paths with a method that does not stop at waypoints.** Cubic Hermite with zero velocity at every
  waypoint is exact but stops 17 times in 8 cm. A blend of straight segments (LinearBlend) keeps the line within
  0.12 mm and is 4.4× faster.

## 4. From joint torque to motor current *(advanced)*

The planner's output, joint positions and RNEA torques, is what each joint's drive receives. Section 9 of the demo
runs every joint through its real motor model with the C++ core of the gym-electric-motor fork
([waxz/gym-electric-motor](https://github.com/waxz/gym-electric-motor), `cpp/`; fetch it with
`./code/tools/get_gem.sh`).

**The motors, from RobStride's datasheet.** RobStride's product specification (2025-06-26) gives line resistance,
inductance, back-EMF and torque constants, pole count, gear ratio, and rated and peak points. The sheets do not quite
agree with themselves: RobStride 06's torque constant times its peak current is 23 % above its stated peak torque.
`gem::fit_sheet` reconciles each sheet into one motor whose torque constant falls with current (saturation):

| motor (joints) | gear | R, L per phase | Kt (motor side) | saturation | largest disagreement with its own sheet |
|---|---|---|---|---|---|
| RobStride 06 (J1–J3) | 9 | 0.115 Ω, 82 µH | 0.089 N m/A_pk | 0.0037 /A | 26.7 % as printed → **3.1 %** fitted |
| RobStride 00 (J4–J6) | 10 | 0.750 Ω, 375 µH | 0.113 N m/A_pk | 0.0129 /A | 23.0 % → 9.3 % |

**Each joint on its drive.** The model chain is motor + gear + FOC current loop (1 kHz bandwidth, 20 kHz, 14-bit
encoder, 48 V) + a link with the arm's mean inertia about that joint. The rest of the arm acts as an external torque,
−(τ_RNEA − I q̈). The joint controller is MIT mode (kp 100 / 30 N m/rad, kd 4 / 1 N m s/rad), with the planned RNEA
torque as feed-forward, as RobStride drives run it:

| joint | inertia (kg m²) | max tracking error | without feed-forward | peak $i_q$ (of sheet peak) | RMS $i_q$ over the task (of rated) | peak motor speed (of no-load) |
|---|---|---|---|---|---|---|
| J1 | 0.280 | 0.04° | 2.1° | 4.1 A (7 %) | 1.2 A (8 %) | 18 rad/s (4 %) |
| J2 | 0.439 | **0.46°** | 7.7° | 15.8 A (28 %) | **10.9 A (76 %)** | 12 rad/s (3 %) |
| J3 | 0.182 | 0.19° | 4.8° | 10.2 A (18 %) | 7.7 A (54 %) | 14 rad/s (3 %) |
| J4 | 0.036 | 0.10° | 4.1° | 2.0 A (13 %) | 0.9 A (19 %) | 20 rad/s (6 %) |
| J5 | 0.010 | 0.01° | 0.9° | 0.4 A (3 %) | 0.1 A (3 %) | 6 rad/s (2 %) |
| J6 | 0.0006 | 0.02° | 0.07° | 0.0 A | 0.0 A | 20 rad/s (6 %) |

What this adds to the joint-level checks of section 3:
- **Feed-forward is what makes the arm accurate.** With the planned torque fed forward every joint tracks within
  0.5°; with the same gains and no feed-forward the shoulder lags by 7.7°.
- **The shoulder's limit is heat, not peak torque.** J2 never uses more than 28 % of its peak current, but over the
  whole task it draws 76 % of its rated (continuous) current, mostly to hold the arm against gravity. Longer
  holds or a heavier payload would overheat it before any torque limit is reached. That is the thermal side of
  chapter 4, and why the product page's 5 kg is a short test.
- **Speed is not the constraint.** At the assumed 2 rad/s the motors use at most 6 % of their no-load speed. The
  assumed joint limits, not the motors, set the task time; measuring the real limits is the next step.

Joint-by-joint simulation ignores coupling between joints beyond what the RNEA torque already contains, and the drive
model has no thermal state; both are noted in [PROGRESS.md](PROGRESS.md).

## Mirror

| idea | code | result |
|---|---|---|
| vendor model, checked against the page | `include/mc/rebot.hpp`, `tools/get_rebot.sh` | mass 2 % low; J1–J3 ranges differ from the page |
| hull collision model + self-collision matrix | `tools/rebot_hulls.py` | 731 k → 5.3 k triangles; link3–link5 hull artifact found |
| pick-and-place pipeline | `ch27_arm_pick_place.cpp` | all stages checked; 5.38 s task |
| object attached while carried | roboplan `attachObject` | 10/20 blind plans collide, 0/20 aware |
| motor-level tracking | gym-electric-motor C++ core: `fit_sheet` (RobStride 06 / 00), `JointBench`, `FocPi` | all joints within 0.46° with feed-forward (7.7° without); J2 at 76 % of rated RMS current |
