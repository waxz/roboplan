// Chapter 13: constrained planning. Keep the UR5's gripper pointing down (tilt <= 5 deg, yaw free) while it moves
// between two poses: roboplan's constrained RRT (CBiRRT2-style projection onto a task space region), compared with
// unconstrained planning, and shortcutting with and without the constraint.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/constraints.hpp>
#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>

using namespace mc;

// tilt of tool0's z axis from straight down, along a path densely interpolated in joint space
double max_tilt(roboplan::Scene& scene, const roboplan::JointPath& p) {
  double worst = 0;
  for (size_t i = 0; i + 1 < p.positions.size(); ++i)
    for (int k = 0; k <= 20; ++k) {
      VectorXd q = p.positions[i] + (p.positions[i + 1] - p.positions[i]) * (k / 20.0);
      Eigen::Vector3d z = scene.forwardKinematics(q, "tool0").block<3, 1>(0, 2);
      worst = std::max(worst, std::acos(std::clamp(-z.z(), -1.0, 1.0)));
    }
  return worst * 180 / kPi;
}

int main() {
  auto scene = ur5_scene(3);
  // the region frame: a half turn about x, so zero displacement means the tool points straight down
  Eigen::Matrix4d tform = Eigen::Matrix4d::Identity();
  tform.block<3, 3>(0, 0) = Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const double tilt = 5 * kPi / 180;
  roboplan::TaskSpaceVector lo, hi;
  lo << -kInf, -kInf, -kInf, -tilt, -tilt, -kPi;
  hi << kInf, kInf, kInf, tilt, tilt, kPi;
  auto c = std::make_shared<roboplan::PoseConstraint>(scene, "arm", "tool0", lo, hi, tform);
  std::vector<std::shared_ptr<roboplan::Constraint>> cs = {c};
  roboplan::ConstraintProjector proj(scene, "arm", cs);

  header("projection: random configurations pulled onto the 'gripper down' constraint");
  Rng rng(5);
  int projected = 0;
  std::vector<VectorXd> valid;
  for (int k = 0; k < 200; ++k) {
    VectorXd q = scene->randomPositions();
    if (proj.project(q) && !scene->hasCollisions(q) && proj.satisfies(q)) ++projected, valid.push_back(q);
  }
  std::printf("  %d/200 random configurations projected onto the constraint (collision-free)\n", projected);
  check("Jacobian projection usually succeeds from random starts", projected > 100);

  // which 'component' a configuration is in: the signs of the elbow and the wrist (shoulder/elbow/wrist flips)
  auto branch = [](const VectorXd& q) { return int(std::sin(q[2]) > 0) + 2 * int(std::sin(q[4]) > 0); };
  // near-nominal pairs: perturb the home pose and project it back, so start and goal share a branch
  VectorXd home(6);
  home << 0, -kPi / 2, kPi / 2, -kPi / 2, -kPi / 2, 0;
  check("home pose has the gripper down", proj.satisfies(home));
  std::vector<VectorXd> near;
  while (near.size() < 40) {
    VectorXd q = home;
    for (int j = 0; j < 6; ++j) q[j] += rng.normal(0, 0.4);
    if (proj.project(q) && !scene->hasCollisions(q) && proj.satisfies(q) && branch(q) == branch(home)) near.push_back(q);
  }
  const double max_total = std::acos(std::cos(tilt) * std::cos(tilt)) * 180 / kPi + 0.5;  // +-5 deg roll and pitch
  std::printf("  a +-5 deg box on roll and pitch allows a total tilt of up to %.2f deg\n", max_total - 0.5);
  header("plan between 20 pairs of constrained configurations (1 s budget each)");
  roboplan::RRTOptions o;
  o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 0.5, o.max_nodes = 40000;
  o.max_planning_time = 1.0;
  roboplan::RRT planner(scene, o);
  planner.setRngSeed(1);
  roboplan::PathShortcuttingOptions so;
  so.group_name = "arm", so.max_iters = 200;
  roboplan::PathShortcutter sc(scene, so);
  int ok_c = 0, ok_u = 0, ok_sc = 0, same_branch = 0;
  std::vector<double> tilt_c, tilt_u, tilt_sc_free, tilt_sc_con, time_c, time_u;
  int ok_random = 0;
  for (int k = 0; k + 1 < int(valid.size()) && k < 40; k += 2) {  // random pairs: often on different branches
    roboplan::JointConfiguration s, g;
    s.positions = valid[k], g.positions = valid[k + 1];
    same_branch += branch(valid[k]) == branch(valid[k + 1]);
    ok_random += bool(planner.plan(s, g, cs));
  }
  std::printf("  random constrained pairs: %d/20 solved; only %d/20 pairs share the elbow/wrist branch\n", ok_random, same_branch);
  check("random pairs are often unreachable from each other under the constraint", ok_random < 15);
  for (int k = 0; k + 1 < int(near.size()); k += 2) {  // pairs near the home pose
    roboplan::JointConfiguration s, g;
    s.positions = near[k], g.positions = near[k + 1];
    double t0 = now();
    auto pu = planner.plan(s, g);
    time_u.push_back(now() - t0);
    if (pu) ++ok_u, tilt_u.push_back(max_tilt(*scene, *pu));
    t0 = now();
    auto pc = planner.plan(s, g, cs);
    time_c.push_back(now() - t0);
    if (!pc) continue;
    ++ok_c, tilt_c.push_back(max_tilt(*scene, *pc));
    auto free_sc = sc.shortcut(*pc);
    auto con_sc = sc.shortcut(*pc, cs);
    if (free_sc && con_sc) ++ok_sc, tilt_sc_free.push_back(max_tilt(*scene, *free_sc)), tilt_sc_con.push_back(max_tilt(*scene, *con_sc));
  }
  std::printf("  near-home pairs (same branch):\n");
  std::printf("  unconstrained RRT-Connect: %2d/20 solved, median time %6.1f ms, worst tilt along path: median %5.1f deg\n",
              ok_u, 1e3 * median(time_u), median(tilt_u));
  std::printf("  constrained RRT-Connect  : %2d/20 solved, median time %6.1f ms, worst tilt along path: max %5.2f deg\n",
              ok_c, 1e3 * median(time_c), tilt_c.empty() ? 0 : *std::max_element(tilt_c.begin(), tilt_c.end()));
  std::printf("  shortcut without the constraint: worst tilt median %5.1f deg; with it: max %5.2f deg\n",
              median(tilt_sc_free), tilt_sc_con.empty() ? 0 : *std::max_element(tilt_sc_con.begin(), tilt_sc_con.end()));
  check("unconstrained paths tip the gripper", median(tilt_u) > 20);
  check("near-home pairs are mostly solved", ok_c >= 15);
  check("constrained paths keep the tilt within the box (+0.5 deg interpolation)",
        !tilt_c.empty() && *std::max_element(tilt_c.begin(), tilt_c.end()) < max_total);
  int leave = 0;
  for (double t : tilt_sc_free) leave += t > max_total;
  std::printf("  shortcutting without the constraint left the box on %d of %zu paths (the box has slack here)\n", leave, tilt_sc_free.size());
  check("shortcutting with the constraint keeps it", !tilt_sc_con.empty() && *std::max_element(tilt_sc_con.begin(), tilt_sc_con.end()) < max_total);
  check_timed("constraints cost planning time", median(time_c) > median(time_u));
  return done();
}
