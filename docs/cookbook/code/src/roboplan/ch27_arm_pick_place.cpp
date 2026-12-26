// Chapter 27: a complete pick-and-place pipeline on a real 6-DoF arm, the reBot Arm B601-RS (vendor URDF, convex-hull
// collision model). Grasp poses by IK (choosing among IK branches), straight Cartesian approach and retreat by IK
// continuation, RRT-Connect transits on a padded scene, shortcutting, TOPP-RA timing, verification against the true
// geometry, the object attached to the gripper while it is carried, and joint torques against the motor limits.
// Section 9: every joint's trajectory through its motor (RobStride 06 / 00 models reconciled from RobStride's
// datasheet) and FOC drive, with the gym-electric-motor C++ core (./tools/get_gem.sh).
#include <mc/rebot.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>
#include <roboplan_simple_ik/simple_ik.hpp>
#include <roboplan_toppra/toppra.hpp>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#ifdef MC_HAVE_GEM
#include <gem/foc_pi.hpp>
#include <gem/identify.hpp>
#include <gem/joint_control.hpp>
#endif

using namespace mc;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using ScenePtr = std::shared_ptr<roboplan::Scene>;

// Approach, lift, lower and retreat distance. The reBot reaches straight down only low over the table: at 36 cm
// from the base its wrist pitch (J4) hits the +-90 degree stop above about 12 cm.
constexpr double kRise = 0.08;

static Matrix3d rot(const Vector3d& axis, double a) { return Eigen::AngleAxisd(a, axis.normalized()).toRotationMatrix(); }

// Gripper pointing straight down (its x axis is the approach axis), fingers closing across the yaw direction.
static Matrix3d down(double yaw) { return rot(Vector3d::UnitZ(), yaw) * rot(Vector3d::UnitY(), kPi / 2); }

struct Arm {
  ScenePtr plan, verify;  // padded scene for planning, true geometry for checking
  std::vector<int> qi;
  VectorXd full(const VectorXd& q) const { return plan->toFullJointPositions("arm", q); }
};

// Is the straight joint-space segment a-b free in the true scene? Checked every 0.002 rad (chapter 9: the planner's
// own step can miss thin parts).
static bool segment_free(const ScenePtr& s, const VectorXd& a, const VectorXd& b) {
  int n = int((b - a).cwiseAbs().maxCoeff() / 2e-3) + 1;
  for (int k = 0; k <= n; ++k)
    if (s->hasCollisions(s->toFullJointPositions("arm", a + (b - a) * (double(k) / n)))) return false;
  return true;
}
static bool path_free(const ScenePtr& s, const std::vector<VectorXd>& p) {
  for (size_t i = 0; i + 1 < p.size(); ++i)
    if (!segment_free(s, p[i], p[i + 1])) return false;
  return true;
}

// IK for the gripper_end pose T, from several random starts; returns the collision-free solution closest to ref.
static std::optional<VectorXd> ik_closest(const Arm& arm, const Eigen::Matrix4d& T, const VectorXd& ref, Rng& rng,
                                          int tries, int* distinct = nullptr) {
  roboplan::SimpleIkOptions o;
  o.group_name = "arm", o.max_time = 0.05, o.max_restarts = 0, o.max_iters = 300, o.check_collisions = true;
  roboplan::SimpleIk ik(arm.plan, o);
  roboplan::CartesianConfiguration c;
  c.base_frame = "base_link", c.tip_frame = "gripper_end", c.tform = T;
  auto [lo, hi] = arm.plan->getPositionLimitVectors("arm").value();
  std::vector<VectorXd> sols;
  for (int t = 0; t < tries; ++t) {
    roboplan::JointConfiguration st, sol;
    st.positions = t == 0 ? ref : rng.uniform(lo, hi);
    if (!ik.solveIk(c, st, sol)) continue;
    bool fresh = true;
    for (auto& s : sols) fresh &= (s - sol.positions).norm() > 0.05;
    if (fresh) sols.push_back(sol.positions);
  }
  if (distinct) *distinct = int(sols.size());
  if (sols.empty()) return std::nullopt;
  return *std::min_element(sols.begin(), sols.end(), [&](auto& a, auto& b) { return (a - ref).norm() < (b - ref).norm(); });
}

// Straight-line Cartesian move of gripper_end from its pose at q0 by dz (world z), at 5 mm steps, each IK seeded
// with the previous solution and no restarts (so it stays on one branch). Fails if a step jumps more than 0.1 rad.
static std::optional<std::vector<VectorXd>> cartesian_z(const Arm& arm, const VectorXd& q0, double dz, double* dev) {
  roboplan::SimpleIkOptions o;
  o.group_name = "arm", o.max_time = 0.05, o.max_restarts = 0, o.max_iters = 300, o.check_collisions = true;
  roboplan::SimpleIk ik(arm.plan, o);
  Eigen::Matrix4d T0 = arm.plan->forwardKinematics(arm.full(q0), "gripper_end");
  int n = int(std::abs(dz) / 0.005) + 1;
  std::vector<VectorXd> path{q0};
  *dev = 0;
  for (int k = 1; k <= n; ++k) {
    roboplan::CartesianConfiguration c;
    c.base_frame = "base_link", c.tip_frame = "gripper_end", c.tform = T0;
    c.tform(2, 3) += dz * k / n;
    roboplan::JointConfiguration st, sol;
    st.positions = path.back();
    if (!ik.solveIk(c, st, sol) || (sol.positions - path.back()).cwiseAbs().maxCoeff() > 0.1) return std::nullopt;
    Eigen::Matrix4d T = arm.plan->forwardKinematics(arm.full(sol.positions), "gripper_end");
    *dev = std::max(*dev, (T.block<2, 1>(0, 3) - T0.block<2, 1>(0, 3)).norm());  // sideways drift off the line
    path.push_back(sol.positions);
  }
  return path;
}

struct Planned { std::vector<VectorXd> path; double ms; };
static std::optional<Planned> rrt(const Arm& arm, const VectorXd& a, const VectorXd& b, unsigned seed) {
  roboplan::RRTOptions o;
  o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 1.0, o.max_planning_time = 3.0;
  o.max_nodes = 100000, o.collision_check_step_size = 0.01;
  roboplan::RRT planner(arm.plan, o);
  planner.setRngSeed(seed);
  arm.plan->setRngSeed(seed);
  roboplan::JointConfiguration s, g;
  s.positions = a, g.positions = b;
  double t0 = now();
  auto p = planner.plan(s, g);
  if (!p) return std::nullopt;
  roboplan::PathShortcuttingOptions so;
  so.group_name = "arm", so.max_iters = 200, so.max_step_size = 0.01;
  roboplan::PathShortcutter sc(arm.plan, so);
  auto p2 = sc.shortcut(*p).value();
  return Planned{p2.positions, 1e3 * (now() - t0)};
}

int main() {
  PickPlaceWorld w;
  const double pad = 0.015;  // 1.5 cm padding on the wall (benchmark report: 1-2 cm removes grazing paths)
  Arm arm{rebot_scene(w, pad), rebot_scene(w, 0.0), {}};
  // one JointGroupInfo, kept alive: begin() and end() of two temporaries (an earlier version) is undefined behaviour,
  // which only the sanitizer build exposed (chapter 25, case 20)
  const auto group = arm.plan->getJointGroupInfo("arm").value();
  arm.qi.assign(group.q_indices.begin(), group.q_indices.end());
  const auto& model = arm.plan->getModel();

  header("model: reBot Arm B601-RS, vendor URDF (Seeed-Projects/reBot-DevArm), convex-hull collision meshes");
  double mass = rebot_mass(model);
  std::printf("  compiled model: total mass %.3f kg, nq=%d (6 arm joints + 2 finger joints)\n", mass, model.nq);
  check("mass within 5 % of the product page's 6.7 kg", std::abs(mass - 6.7) / 6.7 < 0.05, fmt("%.3f kg", mass));
  std::printf("  torque limits from the URDF: J1-J3 %.0f N m, J4-J6 %.0f N m; planning limits (assumed): %.1f rad/s, %.1f rad/s^2\n",
              model.effortLimit[0], model.effortLimit[3], kRebotVmax, kRebotAmax);
  // open the gripper (both fingers 22 mm) in every scene; the arm joints are planned, the fingers are held
  VectorXd q_full = arm.plan->getCurrentJointPositions();
  for (auto& n : {"gripper_joint1", "gripper_joint2"}) q_full[model.joints[model.getJointId(n)].idx_q()] = 0.022;
  for (auto& s : {arm.plan, arm.verify}) s->setJointPositions(q_full);

  Rng rng(7);
  header("1. grasp and place poses by IK (top-down, fingers across the object)");
  // home: a joint configuration (not a pose) above the wall, gripper 45 degrees down; the top-down workspace of this
  // arm is small (J4 and J5 stop at +-90 degrees), so a top-down home would sit inside the wall
  std::optional<VectorXd> q_home = VectorXd(6);
  *q_home << 0, 1.0, 1.6, -1.4, 0, 0;
  int nb = 0;
  check("home configuration is collision-free", !arm.verify->hasCollisions(arm.full(*q_home)));
  Eigen::Matrix4d Th = arm.plan->forwardKinematics(arm.full(*q_home), "gripper_end");
  std::printf("  home: gripper at (%.3f, %.3f, %.3f) m\n", Th(0, 3), Th(1, 3), Th(2, 3));
  // fingertips 3 cm above the table: the fingers cover the top 5 cm of the 8 cm object
  auto grasp_at = [&](const Vector3d& p) { return tf(p.x(), p.y(), 0.03, down(std::atan2(p.y(), p.x()) + kPi / 2)); };
  auto T_pre = grasp_at(w.pick);
  T_pre(2, 3) += kRise;
  auto q_pre = ik_closest(arm, T_pre, *q_home, rng, 40, &nb);
  check("pre-grasp (8 cm above the grasp) is reachable", q_pre.has_value());
  std::printf("  pre-grasp: %d distinct IK solutions; we take the one nearest home (smallest joint motion)\n", nb);

  header("2. straight-line approach: IK continuation at 5 mm steps");
  double dev = 0;
  auto approach = cartesian_z(arm, *q_pre, -kRise, &dev);
  check("approach found on one IK branch", approach.has_value());
  std::printf("  %zu waypoints, largest sideways drift %.2f mm\n", approach->size(), 1e3 * dev);
  check("the gripper moves on the line (drift < 1 mm, the IK tolerance)", dev < 1e-3);
  VectorXd q_grasp = approach->back();

  header("3. transit home -> pre-grasp: RRT-Connect + shortcut on the padded scene, checked on the true one");
  auto transit1 = rrt(arm, *q_home, *q_pre, 1);
  check("transit planned", transit1.has_value());
  std::printf("  %zu waypoints after shortcutting, %.1f ms\n", transit1->path.size(), transit1->ms);
  check("transit free in the true scene (0.002 rad check)", path_free(arm.verify, transit1->path));

  header("4. grasp: attach the object to the gripper, lift 8 cm");
  for (auto& s : {arm.plan, arm.verify}) {
    VectorXd qf = s->toFullJointPositions("arm", q_grasp);
    s->setJointPositions(qf);
    if (auto r = s->attachObject("object", "gripper_end", {"gripper_left", "gripper_right"}); !r) throw std::runtime_error(r.error());
  }
  auto lift = cartesian_z(arm, q_grasp, kRise, &dev);
  check("lift found", lift.has_value());
  VectorXd q_lift = lift->back();
  auto T_preplace = grasp_at(w.place);
  T_preplace(2, 3) += kRise;
  auto q_preplace = ik_closest(arm, T_preplace, q_lift, rng, 40, &nb);
  check("pre-place reachable while holding the object", q_preplace.has_value());

  header("5. transfer over the wall, with and without the object in the planner's model");
  // object-blind planning: the planner does not know about the object in the hand (it is simply removed)
  int blind_bad = 0, blind_n = 0, aware_bad = 0, aware_n = 0;
  {
    auto blind_scene = rebot_scene(w, pad, false);
    blind_scene->setJointPositions(arm.plan->getCurrentJointPositions());
    Arm blind{blind_scene, arm.verify, arm.qi};
    for (unsigned s = 10; s < 30; ++s) {
      auto p = rrt(blind, q_lift, *q_preplace, s);
      if (!p) continue;
      ++blind_n, blind_bad += !path_free(arm.verify, p->path);
    }
  }
  std::optional<Planned> transfer;
  std::vector<double> plan_ms;
  for (unsigned s = 10; s < 30; ++s) {
    auto p = rrt(arm, q_lift, *q_preplace, s);
    if (!p) continue;
    ++aware_n, aware_bad += !path_free(arm.verify, p->path);
    plan_ms.push_back(p->ms);
    if (!transfer) transfer = p;
  }
  std::printf("  object-blind planner: %d of %d paths hit something with the object in the hand\n", blind_bad, blind_n);
  std::printf("  object attached    : %d of %d paths hit (median planning + shortcut %.1f ms)\n", aware_bad, aware_n, median(plan_ms));
  check("with the object attached every transfer is collision-free", aware_n == 20 && aware_bad == 0);
  check("ignoring the carried object makes some transfers collide", blind_bad > 0);

  header("6. place: lower, release (detach), retreat, go home");
  auto lower = cartesian_z(arm, *q_preplace, -kRise, &dev);
  check("lowering found", lower.has_value());
  VectorXd q_place = lower->back();
  for (auto& s : {arm.plan, arm.verify}) {
    s->setJointPositions(s->toFullJointPositions("arm", q_place));
    if (auto r = s->detachObject("object"); !r) throw std::runtime_error(r.error());
  }
  auto retreat = cartesian_z(arm, q_place, kRise, &dev);
  check("retreat found", retreat.has_value());
  auto transit2 = rrt(arm, retreat->back(), *q_home, 2);
  check("return home planned and free", transit2 && path_free(arm.verify, transit2->path));

  header("7. timing (TOPP-RA per segment) and joint torques (RNEA, with the 0.2 kg object while carried)");
  // where the object is during each segment: 0 on the table at the pick spot, 1 in the hand, 2 at the place spot
  struct Seg { const char* name; std::vector<VectorXd> path; int where; bool carrying() const { return where == 1; } };
  std::vector<Seg> segs = {{"transit", transit1->path, 0}, {"approach", *approach, 0}, {"lift", *lift, 1},
                           {"transfer", transfer->path, 1}, {"lower", *lower, 1}, {"retreat", *retreat, 2},
                           {"home", transit2->path, 2}};
  // put both scenes into a segment's state, so the timed trajectory is checked with the object where it really is
  auto ok = [](const tl::expected<void, std::string>& r) { if (!r) throw std::runtime_error(r.error()); };
  auto set_state = [&](int where) {
    for (auto& s : {arm.plan, arm.verify}) {
      if (s->isObjectAttached("object")) ok(s->detachObject("object"));
      const Vector3d& p = where == 2 ? w.place : w.pick;
      ok(s->updateGeometryPlacement("object", "universe", tf(p.x(), p.y(), 0.5 * w.obj.z())));
      if (where == 1) {
        s->setJointPositions(s->toFullJointPositions("arm", q_grasp));
        ok(s->attachObject("object", "gripper_end", {"gripper_left", "gripper_right"}));
      }
    }
  };
  int timed_hits = 0;
  roboplan::PathParameterizerTOPPRA tp(arm.plan, "arm");
  pinocchio::Model m_load = model;  // payload model: the object's inertia added to joint 6
  {
    auto fid = model.getFrameId("gripper_end");
    double mobj = 0.2;
    auto I = pinocchio::Inertia::FromBox(mobj, w.obj.z(), w.obj.y(), w.obj.x());  // long side along the tool axis
    pinocchio::SE3 off(Matrix3d::Identity(), Vector3d(-0.01, 0, 0));          // object centre 1 cm behind the tips
    m_load.inertias[model.frames[fid].parentJoint] += (model.frames[fid].placement * off).act(I);
  }
  pinocchio::Data d_free(model), d_load(m_load);
  double total = 0, total_hermite = 0, worst_v = 0, worst_a = 0, line_drift = 0;
  VectorXd peak = VectorXd::Zero(6);
  const double dt = 0.005;
  Csv csv("pickplace.csv", "t,segment,q1,q2,q3,q4,q5,q6,tau1,tau2,tau3,tau4,tau5,tau6");
  // the whole timed task, kept for the motor simulation (section 9)
  std::vector<double> T_all;
  std::vector<VectorXd> Q_all, V_all, A_all, TAU_all, M_all;
  for (size_t si = 0; si < segs.size(); ++si) {
    set_state(segs[si].where);
    roboplan::JointPath jp;
    jp.joint_names = arm.plan->getJointGroupInfo("arm")->joint_names;
    jp.positions = segs[si].path;
    // Hermite (roboplan's default) stops at every waypoint: fine for a 2-3 point RRT path, slow for the 17 IK
    // waypoints of a Cartesian move. LinearBlend joins straight segments with small blends and does not stop.
    roboplan::TOPPRAOptions to;
    to.dt = dt;
    auto trh = tp.generate(jp, to);
    to.mode = roboplan::SplineFittingMode::LinearBlend;
    auto tr = tp.generate(jp, to);
    if (!tr || !trh) { check(std::string("TOPP-RA timed ") + segs[si].name, false); continue; }
    double T = tr->times.back();
    total_hermite += trh->times.back();
    std::printf("  %-9s %3zu waypoints  Hermite %.2f s, LinearBlend %.2f s\n", segs[si].name, segs[si].path.size(),
                trh->times.back(), T);
    bool cart = segs[si].path.size() > 5;
    Eigen::Matrix4d T0 = arm.plan->forwardKinematics(arm.full(segs[si].path.front()), "gripper_end");
    for (size_t i = 0; i < tr->times.size(); ++i) {
      worst_v = std::max(worst_v, tr->velocities[i].cwiseAbs().maxCoeff() / kRebotVmax);
      VectorXd a = VectorXd::Zero(6);  // the acceleration the positions really have (chapter 14, report: spikes)
      if (i > 0 && i + 1 < tr->times.size()) a = (tr->positions[i + 1] - 2 * tr->positions[i] + tr->positions[i - 1]) / (dt * dt);
      worst_a = std::max(worst_a, a.cwiseAbs().maxCoeff() / kRebotAmax);
      VectorXd qf = arm.full(tr->positions[i]);
      VectorXd vf = arm.plan->toFullJointVelocities("arm", tr->velocities[i]);
      VectorXd af = arm.plan->toFullJointVelocities("arm", a);
      VectorXd tau = segs[si].carrying() ? pinocchio::rnea(m_load, d_load, qf, vf, af) : pinocchio::rnea(model, d_free, qf, vf, af);
      VectorXd t6(6), q6 = tr->positions[i];
      for (int j = 0; j < 6; ++j) t6[j] = tau[model.joints[j + 1].idx_v()];
      peak = peak.cwiseMax(t6.cwiseAbs());
      if (cart) {
        Eigen::Matrix4d Ti = arm.plan->forwardKinematics(qf, "gripper_end");
        line_drift = std::max(line_drift, (Ti.block<2, 1>(0, 3) - T0.block<2, 1>(0, 3)).norm());
      }
      if (i > 0 || si == 0) {
        Eigen::MatrixXd M = segs[si].carrying() ? pinocchio::crba(m_load, d_load, qf) : pinocchio::crba(model, d_free, qf);
        VectorXd md(6);
        for (int j = 0; j < 6; ++j) md[j] = M(model.joints[j + 1].idx_v(), model.joints[j + 1].idx_v());
        T_all.push_back(total + tr->times[i]), Q_all.push_back(q6), V_all.push_back(tr->velocities[i]), A_all.push_back(a);
        TAU_all.push_back(t6), M_all.push_back(md);
      }
      if (i % 4 == 0) csv.row(total + tr->times[i], si, q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], t6[0], t6[1], t6[2], t6[3], t6[4], t6[5]);
    }
    for (size_t i = 0; i + 1 < tr->times.size(); ++i) timed_hits += !segment_free(arm.verify, tr->positions[i], tr->positions[i + 1]);
    total += T;
  }
  std::printf("  whole task %.2f s (all Hermite: %.2f s); peak |qd| %.1f %% and |qdd| %.1f %% of the assumed limits\n", total,
              total_hermite, 100 * worst_v, 100 * worst_a);
  std::printf("  timed Cartesian moves leave their line by at most %.2f mm\n", 1e3 * line_drift);
  check("LinearBlend makes the task faster than stopping at every waypoint", total < 0.8 * total_hermite);
  check("timed Cartesian moves stay within 2 mm of their line", line_drift < 2e-3);
  check("every timed trajectory is free in the true scene, object where it is", timed_hits == 0, fmt("%d hits", timed_hits));
  std::printf("  peak |tau| (N m): %.1f %.1f %.1f %.2f %.2f %.2f\n", peak[0], peak[1], peak[2], peak[3], peak[4], peak[5]);
  check("velocities within limits (0.1 % rounding)", worst_v <= 1.001);
  check("accelerations within limits (2 % discretisation)", worst_a <= 1.02, fmt("%.3f", worst_a));
  bool tau_ok = true;
  for (int j = 0; j < 6; ++j) tau_ok &= peak[j] < model.effortLimit[model.joints[j + 1].idx_v()];
  check("torques within the URDF's peak-torque limits", tau_ok);

  header("8. payload: holding torque of the shoulder (J2) over the workspace");
  // static torque at J2 = gravity on the arm + payload at the gripper tip, over random configurations
  for (double mp : {0.0, 2.5, 5.0}) {
    pinocchio::Model mm = model;
    auto fid = model.getFrameId("gripper_end");
    mm.inertias[model.frames[fid].parentJoint] += model.frames[fid].placement.act(pinocchio::Inertia(mp, Vector3d::Zero(), Matrix3d::Zero()));
    pinocchio::Data dd(mm);
    Rng r(3);
    auto [lo, hi] = arm.plan->getPositionLimitVectors("arm").value();
    double worst = 0, worst70 = 0;
    for (int k = 0; k < 20000; ++k) {
      VectorXd q = arm.full(r.uniform(lo, hi));
      double t2 = std::abs(pinocchio::computeGeneralizedGravity(mm, dd, q)[model.joints[2].idx_v()]);
      pinocchio::framesForwardKinematics(mm, dd, q);
      Vector3d p = dd.oMf[fid].translation() - dd.oMi[2].translation();
      worst = std::max(worst, t2);
      if (p.norm() < 0.7 * 0.754) worst70 = std::max(worst70, t2);
    }
    std::printf("  payload %.1f kg: J2 holding torque up to %5.1f N m anywhere, %5.1f N m within 70 %% of the reach (limit %.0f)\n",
                mp, worst, worst70, model.effortLimit[1]);
    if (mp == 2.5) check("rated 2.5 kg can be held in the recommended workspace (70 % reach)", worst70 < model.effortLimit[1]);
  }
  header("9. the joint motors: RobStride 06 (J1-J3) and RobStride 00 (J4-J6), models reconciled from the datasheet");
#ifdef MC_HAVE_GEM
  {
    // Each joint alone: its motor + gear + FOC drive (gym-electric-motor C++ core), a link of the arm's mean inertia
    // about that joint, and the rest of the arm as an external torque, -(tau_RNEA - I qdd). Joint controller: MIT
    // mode with the planned RNEA torque as feed-forward, as RobStride drives run it.
    gem::ActuatorSheet rs06, rs00;
    for (auto& sh : gem::datasheet_library()) {
      if (sh.name == "RobStride 06") rs06 = sh;
      if (sh.name == "RobStride 00") rs00 = sh;
    }
    const auto f06 = gem::fit_sheet(rs06), f00 = gem::fit_sheet(rs00);
    for (auto [nm, sh, f] : {std::tuple{"RobStride 06", &rs06, &f06}, std::tuple{"RobStride 00", &rs00, &f00}})
      std::printf("  %s: gear %.0f, p %.0f, R %.3f ohm, L %.0f uH, Kt %.3f N m/A_pk (motor), saturation %.4f/A; the sheet's\n"
                  "    own numbers: largest disagreement %.1f %% as printed, %.1f %% after reconciliation\n",
                  nm, sh->gear, f->motor.p, f->motor.r_s, 1e6 * f->motor.l_d, 1.5 * f->motor.p * f->motor.psi_p, f->motor.kt_sat,
                  100 * f->max_before, 100 * f->max_after);
    const double tau_c = 50e-6, T_end = T_all.back();
    auto interp = [&](const std::vector<VectorXd>& Y, int j, double t) {
      if (t <= T_all.front()) return Y.front()[j];
      if (t >= T_all.back()) return Y.back()[j];
      size_t i = std::upper_bound(T_all.begin(), T_all.end(), t) - T_all.begin();
      double a = (t - T_all[i - 1]) / std::max(T_all[i] - T_all[i - 1], 1e-12);
      return Y[i - 1][j] + a * (Y[i][j] - Y[i - 1][j]);
    };
    std::printf("  %-4s %-13s %7s %9s %9s %11s %12s %12s\n", "jnt", "motor", "I (kg m2)", "max err", "no ff", "peak i_q",
                "RMS i_q", "peak speed");
    bool err_ok = true, peak_ok = true, rms_ok = true, speed_ok = true, ff_helps = true;
    Csv mcsv("pickplace_motor.csv", "joint,t,q_err_deg,i_q,i_rated,i_peak");
    for (int j = 0; j < 6; ++j) {
      const gem::ActuatorSheet& sh = j < 3 ? rs06 : rs00;
      const gem::SynchronousMotor motor = (j < 3 ? f06 : f00).motor;
      double I = 0;
      for (auto& m : M_all) I += m[j] / M_all.size();
      const double kp = j < 3 ? 100 : 30, kd = j < 3 ? 4 : 1;
      double err[2] = {0, 0}, ipk = 0, irms = 0, wpk = 0;
      for (int ff = 1; ff >= 0; --ff) {
        gem::Load::JointParams jp;
        jp.gear_ratio = sh.gear, jp.link_inertia = I, jp.q0 = Q_all.front()[j];
        jp.external_torque = [&, j, I](double t) { return -(interp(TAU_all, j, t) - I * interp(A_all, j, t)); };
        gem::SystemConfig cfg;
        cfg.tau = tau_c, cfg.u_sup = sh.u_rated, cfg.hold = gem::VoltageHold::Abc, cfg.dead_time_steps = 1;
        gem::SensorModel enc;
        enc.encoder_bits = 14;   // RobStride: 14-bit absolute encoders
        gem::FocPi foc(motor, {1000.0, tau_c, 1.5});
        gem::JointBenchConfig bc;
        bc.i_max = gem::to_peak(sh, sh.i_peak);
        gem::JointBench bench(gem::ContPMSMSystem(motor, gem::ContB6Bridge(tau_c), gem::Load::robot_joint(jp), cfg), foc, enc, {}, bc);
        gem::MitController mit;
        auto trc = bench.run(mit, [&, j, ff](double t) {
          gem::JointCommand c;
          c.q = interp(Q_all, j, t), c.dq = interp(V_all, j, t), c.kp = kp, c.kd = kd;
          c.tau_ff = ff ? interp(TAU_all, j, t) : 0.0;
          return c;
        }, T_end);
        double se = 0;
        for (size_t k = 0; k < trc.t.size(); ++k) {
          err[ff] = std::max(err[ff], std::abs(trc.q[k] - trc.q_cmd[k]));
          if (ff) {
            ipk = std::max(ipk, std::abs(trc.i_q[k])), se += trc.i_q[k] * trc.i_q[k];
            wpk = std::max(wpk, std::abs(trc.dq[k]) * sh.gear);
            if (k % 20 == 0) mcsv.row(j + 1, trc.t[k], (trc.q[k] - trc.q_cmd[k]) * 180 / kPi, trc.i_q[k], gem::to_peak(sh, sh.i_rated), gem::to_peak(sh, sh.i_peak));
          }
        }
        if (ff) irms = std::sqrt(se / trc.t.size());
      }
      const double i_r = gem::to_peak(sh, sh.i_rated), i_p = gem::to_peak(sh, sh.i_peak);
      const double w_nl = sh.n_noload * sh.gear * 2 * kPi / 60;
      std::printf("  J%-3d %-13s %7.4f %7.2f deg %7.2f deg %5.1f A %3.0f%% %5.2f A %3.0f%% %6.0f rad/s %3.0f%%\n", j + 1,
                  j < 3 ? "RobStride 06" : "RobStride 00", I, err[1] * 180 / kPi, err[0] * 180 / kPi, ipk, 100 * ipk / i_p,
                  irms, 100 * irms / i_r, wpk, 100 * wpk / w_nl);
      err_ok &= err[1] < 1.0 * kPi / 180, peak_ok &= ipk < i_p, rms_ok &= irms < i_r, speed_ok &= wpk < w_nl, ff_helps &= err[1] <= err[0];
    }
    std::printf("  (percentages: of the sheet's peak current, rated current (RMS over the task, thermal), and no-load speed)\n");
    check("every joint tracks its plan within 1 degree through motor, gear and FOC drive", err_ok);
    check("the planned torque as feed-forward never makes tracking worse", ff_helps);
    check("peak currents within the datasheet's peak current", peak_ok);
    check("RMS currents over the task within the rated current (no overheating)", rms_ok);
    check("motor speeds within the no-load speed at 48 V", speed_ok);
  }
#else
  std::printf("  skipped: the gym-electric-motor C++ core is not available (./tools/get_gem.sh)\n");
#endif
  return done();
}
