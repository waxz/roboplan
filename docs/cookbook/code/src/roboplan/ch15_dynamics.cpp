// Chapter 15: dynamics for planners. Inverse dynamics (RNEA) of the UR5 along a TOPP-RA trajectory: which joint
// torques it needs, with and without a 5 kg payload, against the URDF effort limits; and how torque scales when
// the same path is run faster: tau(k) = g + k^2 (tau(1) - g).
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>
#include <roboplan_toppra/toppra.hpp>

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

using namespace mc;

int main() {
  auto scene = ur5_scene(4);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(ur5_urdf(), model);
  pinocchio::Model loaded = model;  // + 5 kg point mass 10 cm beyond the flange
  auto tool = loaded.frames[loaded.getFrameId("tool0")];
  loaded.inertias[tool.parentJoint] += tool.placement.act(pinocchio::Inertia(5.0, Eigen::Vector3d(0, 0, 0.1), Eigen::Matrix3d::Zero()));
  double m0 = 0, m1 = 0;
  for (auto& I : model.inertias) m0 += I.mass();
  for (auto& I : loaded.inertias) m1 += I.mass();
  std::printf("  compiled UR5 model %.2f kg; with payload %.2f kg\n", m0, m1);
  pinocchio::Data d0(model), d1(loaded);

  roboplan::RRTOptions o;
  o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 1.0, o.max_planning_time = 2.0;
  roboplan::RRT planner(scene, o);
  planner.setRngSeed(2);
  roboplan::PathShortcuttingOptions so;
  so.group_name = "arm";
  roboplan::PathShortcutter sc(scene, so);
  roboplan::PathParameterizerTOPPRA tp(scene, "arm");
  VectorXd peak_g = VectorXd::Zero(6), peak0 = VectorXd::Zero(6), peak1 = VectorXd::Zero(6);
  double scale_err = 0;
  int n = 0;
  while (n < 20) {
    roboplan::JointConfiguration s, g;
    s.positions = scene->randomCollisionFreePositions().value()(qi);
    g.positions = scene->randomCollisionFreePositions().value()(qi);
    auto p = planner.plan(s, g);
    if (!p) continue;
    roboplan::TOPPRAOptions to;
    to.mode = roboplan::SplineFittingMode::LinearBlend;
    auto tr = tp.generate(sc.shortcut(*p).value(), to);
    if (!tr) continue;
    ++n;
    for (size_t i = 0; i < tr->times.size(); ++i) {
      const VectorXd &q = tr->positions[i], &v = tr->velocities[i], &a = tr->accelerations[i];
      VectorXd tg = pinocchio::rnea(model, d0, q, VectorXd::Zero(6), VectorXd::Zero(6));
      VectorXd t0 = pinocchio::rnea(model, d0, q, v, a), t1 = pinocchio::rnea(loaded, d1, q, v, a);
      peak_g = peak_g.cwiseMax(tg.cwiseAbs()), peak0 = peak0.cwiseMax(t0.cwiseAbs()), peak1 = peak1.cwiseMax(t1.cwiseAbs());
      VectorXd t2 = pinocchio::rnea(model, d0, q, 2 * v, 4 * a);  // same path, twice as fast
      scale_err = std::max(scale_err, (t2 - (tg + 4 * (t0 - tg))).cwiseAbs().maxCoeff());
    }
  }
  header("peak |torque| over 20 time-optimal trajectories (kinematic limits only), N m");
  std::printf("  joint        gravity only   no payload   5 kg payload   effort limit\n");
  bool over = false;
  for (int j = 0; j < 6; ++j) {
    std::printf("  %-20s %8.1f   %10.1f   %12.1f   %10.1f\n", model.names[j + 1].c_str(), peak_g[j], peak0[j], peak1[j], model.effortLimit[j]);
    over |= peak1[j] > model.effortLimit[j];
  }
  check("tau(2x speed) = g + 4 (tau - g)", scale_err < 1e-9, fmt("%.1e", scale_err));
  check("gravity is most of the shoulder torque", peak_g[1] > 0.5 * peak0[1]);
  check("a payload raises the needed torque", peak1[1] > peak0[1]);
  std::printf("  a trajectory timed with kinematic limits only %s the effort limits with the payload\n", over ? "exceeds" : "stays within");
  return done();
}
