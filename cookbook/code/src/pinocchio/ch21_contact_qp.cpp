// Chapter 21: contact forces as a quadratic program (the inner problem of convex MPC and of whole-body control).
// ANYmal standing pose; find foot forces f (12) with minimum norm such that the body gets a commanded acceleration,
// with friction pyramids |fx|, |fy| <= mu fz and fz >= 0. Solved with qpOASES. (a) The largest forward acceleration
// for several friction coefficients, against the friction and tip-over limits. (b) A trot stance (two diagonal feet)
// can hold the body only if the CoM lies over the diagonal, unless the body is allowed to rotate.
#include <mc/anymal.hpp>

#ifdef MC_HAVE_QPOASES
#include <qpOASES.hpp>
#endif

using namespace mc;

struct QpOut { bool ok; Eigen::VectorXd f; };
// feet p_i (relative to the CoM), mass m; desired linear acceleration a and angular "acceleration" given as the
// net moment about the CoM it requires (Iw_dot); friction mu.
QpOut solve(const std::vector<Eigen::Vector3d>& p, double m, const Eigen::Vector3d& a, const Eigen::Vector3d& moment, double mu) {
#ifndef MC_HAVE_QPOASES
  skip("qpOASES not found");
#else
  const int n = 3 * int(p.size()), nc = 6 + 5 * int(p.size());
  Eigen::Matrix<double, -1, -1, Eigen::RowMajor> H = Eigen::MatrixXd::Identity(n, n) * 1e-3, A = Eigen::MatrixXd::Zero(nc, n);
  Eigen::VectorXd g = Eigen::VectorXd::Zero(n), lb(n), ub(n), lbA(nc), ubA(nc);
  lb.setConstant(-1e6), ub.setConstant(1e6);
  Eigen::Vector3d grav(0, 0, -9.81), F = m * (a - grav);
  for (size_t i = 0; i < p.size(); ++i) {
    A.block<3, 3>(0, 3 * i) = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d px;
    px << 0, -p[i].z(), p[i].y(), p[i].z(), 0, -p[i].x(), -p[i].y(), p[i].x(), 0;
    A.block<3, 3>(3, 3 * i) = px;  // sum p_i x f_i
    int r = 6 + 5 * int(i);
    A(r, 3 * i) = 1, A(r, 3 * i + 2) = -mu;          //  fx - mu fz <= 0
    A(r + 1, 3 * i) = -1, A(r + 1, 3 * i + 2) = -mu;  // -fx - mu fz <= 0
    A(r + 2, 3 * i + 1) = 1, A(r + 2, 3 * i + 2) = -mu;
    A(r + 3, 3 * i + 1) = -1, A(r + 3, 3 * i + 2) = -mu;
    A(r + 4, 3 * i + 2) = 1;                          // fz >= 0
    for (int k = 0; k < 4; ++k) lbA[r + k] = -1e9, ubA[r + k] = 0;
    lbA[r + 4] = 0, ubA[r + 4] = 1e9;
  }
  lbA.head<3>() = ubA.head<3>() = F;
  lbA.segment<3>(3) = ubA.segment<3>(3) = moment;
  qpOASES::QProblem qp(n, nc);
  qpOASES::Options opt;
  opt.printLevel = qpOASES::PL_NONE;
  qp.setOptions(opt);
  int nWSR = 1000;
  auto rv = qp.init(H.data(), g.data(), A.data(), lb.data(), ub.data(), lbA.data(), ubA.data(), nWSR);
  Eigen::VectorXd f(n);
  qp.getPrimalSolution(f.data());
  if (rv != qpOASES::SUCCESSFUL_RETURN) return {false, f};
  // verify instead of trusting the return code
  Eigen::VectorXd c = A * f;
  bool ok = (c.head<6>() - lbA.head<6>()).cwiseAbs().maxCoeff() < 1e-6 * (1 + F.norm());
  for (int r = 6; r < nc; ++r) ok &= c[r] >= lbA[r] - 1e-6 && c[r] <= ubA[r] + 1e-6;
  return {ok, f};
#endif
}

int main() {
  auto model = anymal_model();
  pinocchio::Data data(model);
  double mass = 0;
  for (auto& I : model.inertias) mass += I.mass();
  auto q = anymal_stand(model);
  Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q);
  pinocchio::framesForwardKinematics(model, data, q);
  std::map<std::string, Eigen::Vector3d> p;
  for (auto& f : kFeet) p[f] = data.oMf[model.getFrameId(f)].translation() - com;
  std::vector<Eigen::Vector3d> all = {p["LF_FOOT"], p["LH_FOOT"], p["RF_FOOT"], p["RH_FOOT"]};

  header("(a) four feet: largest forward acceleration (no rotation) vs friction");
  // accelerating forward pitches the body nose-up: the front feet unload, and the rear feet (distance d behind the
  // CoM) carry everything at the limit a = g d / h. (The first version of this demo used the front distance.)
  double h = com.z(), rear = -p["LH_FOOT"].x();
  std::printf("  CoM height %.3f m, rear feet %.3f m behind the CoM: tip-over limit g d/h = %.2f m/s^2\n", h, rear, 9.81 * rear / h);
  bool all_ok = true;
  for (double mu : {0.2, 0.4, 0.8, 1.2}) {
    double lo = 0, hi = 30;
    for (int it = 0; it < 40; ++it) {
      double m = 0.5 * (lo + hi);
      (solve(all, mass, {m, 0, 0}, Eigen::Vector3d::Zero(), mu).ok ? lo : hi) = m;
    }
    double expect = std::min(mu * 9.81, 9.81 * rear / h);
    std::printf("  mu %.1f: a_max %.2f m/s^2 (min(mu g, g d / h) = %.2f)\n", mu, lo, expect);
    all_ok &= std::abs(lo - expect) < 0.02 * expect + 0.01;
  }
  check("QP limit = friction limit or tip-over limit, whichever is smaller", all_ok);

  header("(b) trot stance LF + RH: the CoM must lie over the diagonal, or the body must rotate");
  std::vector<Eigen::Vector3d> diag = {p["LF_FOOT"], p["RH_FOOT"]};
  Eigen::Vector3d dl = (p["LF_FOOT"] - p["RH_FOOT"]).normalized();
  // move the CoM sideways relative to the feet: shifting all foot positions by -offset (perpendicular to the diagonal)
  Eigen::Vector3d perp = Eigen::Vector3d::UnitZ().cross(dl).normalized();
  auto shifted = [&](double off) { std::vector<Eigen::Vector3d> v; for (auto x : diag) v.push_back(x - off * perp); return v; };
  // the diagonal passes near, not exactly through, the CoM: find the offset that puts the CoM on it
  double off0 = (p["RH_FOOT"] - (p["RH_FOOT"].dot(dl)) * dl).dot(perp);
  bool on = solve(shifted(off0), mass, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.8).ok;
  bool off = solve(shifted(off0 + 0.02), mass, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.8).ok;
  // allow the body to roll/pitch: the net moment about the CoM is free (an angular acceleration), only force fixed
  double tipping = mass * 9.81 * 0.02;
  bool rot = solve(shifted(off0 + 0.02), mass, Eigen::Vector3d::Zero(), tipping * dl, 0.8).ok ||
             solve(shifted(off0 + 0.02), mass, Eigen::Vector3d::Zero(), -tipping * dl, 0.8).ok;
  std::printf("  CoM on the diagonal: %s; 2 cm off: %s; 2 cm off with the body rotating (%.1f N m about the diagonal): %s\n",
              on ? "feasible" : "infeasible", off ? "feasible" : "infeasible", tipping, rot ? "feasible" : "infeasible");
  check("static balance on a line needs the CoM exactly over it", on && !off);
  check("a trot is balanced dynamically: the body must be allowed to rotate (and caught by the next step)", rot);
  return done();
}
