// Chapter 8: inverse kinematics. Closed form for 2R (two solutions), then iterative solvers on the UR5: Jacobian
// transpose, Newton (pseudo-inverse) and damped least squares, with and without joint limits; then roboplan's
// SimpleIk with random restarts. Success rates on 100 reachable, collision-free goals.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan_simple_ik/simple_ik.hpp>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>

using namespace mc;
using Mat6 = Eigen::Matrix<double, 6, 6>;

pinocchio::Model model;

struct Result {
  bool ok;
  int iters;
};
enum Method { Transpose, Newton, DLS };

Result solve(pinocchio::Data& data, VectorXd q, const pinocchio::SE3& goal, Method m, bool limits, int iters = 200,
             double max_step = 0.5) {
  auto fid = model.getFrameId("tool0");
  MatrixXd J(6, 6);
  for (int k = 0; k < iters; ++k) {
    pinocchio::framesForwardKinematics(model, data, q);
    pinocchio::SE3 iMd = data.oMf[fid].actInv(goal);           // the goal seen from the tool
    Eigen::Matrix<double, 6, 1> e = pinocchio::log6(iMd).toVector();
    if (e.head<3>().norm() < 1e-4 && e.tail<3>().norm() < 1e-3) return {true, k};
    J.setZero();
    pinocchio::computeFrameJacobian(model, data, q, fid, pinocchio::LOCAL, J);
    Mat6 Jlog;
    pinocchio::Jlog6(iMd.inverse(), Jlog);
    J = Jlog * J;                                               // Jacobian of the log error, not only of the pose
    VectorXd dq;
    if (m == Transpose) dq = J.transpose() * e;
    else if (m == Newton) dq = J.completeOrthogonalDecomposition().pseudoInverse() * e;
    else dq = J.transpose() * (J * J.transpose() + 1e-3 * Mat6::Identity()).ldlt().solve(e);
    if (dq.norm() > max_step) dq *= max_step / dq.norm();      // a trust region: the linearisation is local
    q = pinocchio::integrate(model, q, dq);
    if (limits) q = q.cwiseMax(model.lowerPositionLimit).cwiseMin(model.upperPositionLimit);
  }
  return {false, iters};
}

int main() {
  header("closed form 2R: elbow up and elbow down");
  PlanarArm arm({1.0, 0.8});
  double x = 1.2, y = 0.7, c2 = (x * x + y * y - 1.0 - 0.64) / (2 * 0.8);
  bool both = true;
  for (int s : {+1, -1}) {
    VectorXd q(2);
    q[1] = s * std::acos(c2);
    q[0] = std::atan2(y, x) - std::atan2(0.8 * std::sin(q[1]), 1.0 + 0.8 * std::cos(q[1]));
    both &= (arm.fk(q) - Vector2d(x, y)).norm() < 1e-12;
    std::printf("  solution (deg): %.1f, %.1f\n", q[0] * 180 / kPi, q[1] * 180 / kPi);
  }
  check("both solutions reach the target", both);

  auto scene = ur5_scene();
  pinocchio::urdf::buildModelFromXML(ur5_urdf(), model);
  pinocchio::Data data(model);
  auto fid = model.getFrameId("tool0");
  const VectorXd lo = model.lowerPositionLimit, hi = model.upperPositionLimit;
  Rng rng(3);
  std::vector<pinocchio::SE3> goals;
  while (goals.size() < 100) {
    VectorXd qg = rng.uniform(lo, hi);
    if (scene->hasCollisions(qg)) continue;
    pinocchio::framesForwardKinematics(model, data, qg);
    goals.push_back(data.oMf[fid]);
  }

  header("UR5, 100 reachable goals, one random start each, 200 iterations, step <= 0.5 rad");
  struct Row { const char* name; Method m; bool limits; int ok; };
  std::vector<Row> rows = {{"Jacobian transpose", Transpose, true, 0}, {"Newton (pinv)", Newton, true, 0},
                           {"DLS", DLS, true, 0}, {"DLS, no joint limits", DLS, false, 0}};
  for (auto& r : rows) {
    std::vector<double> its;
    double t0 = now();
    for (auto& g : goals) {
      auto res = solve(data, rng.uniform(lo, hi), g, r.m, r.limits);
      r.ok += res.ok;
      if (res.ok) its.push_back(res.iters);
    }
    std::printf("  %-22s: %3d %% solved, median %4.0f iterations, %.3f ms per goal\n", r.name, r.ok, median(its),
                (now() - t0) * 10);
  }
  check("Newton and DLS beat the Jacobian transpose", std::min(rows[1].ok, rows[2].ok) > rows[0].ok);
  check("clipping at the +-pi limits traps a local solver", rows[3].ok > 2 * rows[2].ok);

  header("roboplan SimpleIk: DLS + random restarts, joint limits and collisions enforced");
  std::vector<int> solved;
  for (auto [max_time, restarts] : std::vector<std::pair<double, size_t>>{{0.05, 5}, {0.2, 50}}) {
    roboplan::SimpleIkOptions o;
    o.group_name = "arm", o.max_time = max_time, o.max_restarts = restarts, o.max_iters = 500;
    roboplan::SimpleIk ik(scene, o);
    int ok = 0;
    double t0 = now();
    for (auto& g : goals) {
      roboplan::CartesianConfiguration c;
      c.base_frame = "base", c.tip_frame = "tool0", c.tform = g.toHomogeneousMatrix();
      roboplan::JointConfiguration st, sol;
      st.positions = rng.uniform(lo, hi);
      ok += ik.solveIk(c, st, sol);
    }
    solved.push_back(ok);
    std::printf("  %2zu restarts: %3d %% solved, %.2f ms per goal\n", restarts, ok, (now() - t0) * 10);
  }
  check_timed("random restarts make IK reliable", solved[1] >= 98 && solved[1] > solved[0]);
  return done();
}
