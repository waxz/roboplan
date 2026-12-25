// Chapter 19: legged robot fundamentals on ANYmal D (64.49 kg). Standing pose, centre of mass, support polygon and
// static stability margin with four and three feet; contact forces and joint torques for standing from the
// floating-base equations (g(q) = S^T tau + J_c^T f), against the 80 N m actuator limit; deeper crouch, more torque.
#include <mc/anymal.hpp>

using namespace mc;

// signed distance from point p to the boundary of a convex polygon (counter-clockwise); positive inside
double margin(const std::vector<Vector2d>& poly, const Vector2d& p) {
  double m = kInf;
  for (size_t i = 0; i < poly.size(); ++i) {
    Vector2d a = poly[i], b = poly[(i + 1) % poly.size()], e = (b - a).normalized();
    m = std::min(m, e.x() * (p.y() - a.y()) - e.y() * (p.x() - a.x()));
  }
  return m;
}

struct Stand { Eigen::VectorXd f, tau; };
// Static contact forces (minimum norm) and joint torques for the given stance feet.
Stand statics(const pinocchio::Model& m, pinocchio::Data& d, const Eigen::VectorXd& q, const std::vector<std::string>& feet) {
  Eigen::VectorXd g = pinocchio::computeGeneralizedGravity(m, d, q);
  pinocchio::computeJointJacobians(m, d, q);
  pinocchio::framesForwardKinematics(m, d, q);
  MatrixXd Jc(3 * feet.size(), m.nv);
  for (size_t i = 0; i < feet.size(); ++i) {
    MatrixXd J = MatrixXd::Zero(6, m.nv);
    pinocchio::getFrameJacobian(m, d, m.getFrameId(feet[i]), pinocchio::LOCAL_WORLD_ALIGNED, J);
    Jc.middleRows(3 * i, 3) = J.topRows(3);
  }
  // base rows (6): g_b = Jc_b^T f; solve with minimum norm
  MatrixXd A = Jc.leftCols(6).transpose();
  Eigen::VectorXd f = A.completeOrthogonalDecomposition().solve(g.head(6));
  Eigen::VectorXd tau = g.tail(m.nv - 6) - Jc.rightCols(m.nv - 6).transpose() * f;
  return {f, tau};
}

int main() {
  header("model and standing pose");
  auto model = anymal_model();
  pinocchio::Data data(model);
  double mass = 0;
  for (auto& I : model.inertias) mass += I.mass();
  // the book's numbers come from the 64.49 kg configuration (ANYmal D + sensor payload); other models only print
  check("an ANYmal-sized robot (40-80 kg)", mass > 40 && mass < 80, fmt("%.2f kg; the book uses 64.49 kg", mass));
  auto q = anymal_stand(model);
  Eigen::Vector3d com = pinocchio::centerOfMass(model, data, q);
  pinocchio::framesForwardKinematics(model, data, q);
  std::map<std::string, Vector2d> foot;
  for (auto& f : kFeet) foot[f] = data.oMf[model.getFrameId(f)].translation().head<2>();
  std::printf("  base height %.3f m, CoM at (%.3f, %.3f, %.3f) m\n", q[2], com.x(), com.y(), com.z());
  std::printf("  feet: LF (%.3f, %.3f)  RF (%.3f, %.3f)  LH (%.3f, %.3f)  RH (%.3f, %.3f)\n", foot["LF_FOOT"].x(), foot["LF_FOOT"].y(),
              foot["RF_FOOT"].x(), foot["RF_FOOT"].y(), foot["LH_FOOT"].x(), foot["LH_FOOT"].y(), foot["RH_FOOT"].x(), foot["RH_FOOT"].y());

  header("static stability margin (CoM projection to the support polygon edge)");
  std::vector<Vector2d> four = {foot["RH_FOOT"], foot["RF_FOOT"], foot["LF_FOOT"], foot["LH_FOOT"]};  // CCW
  std::vector<Vector2d> three = {foot["RH_FOOT"], foot["RF_FOOT"], foot["LH_FOOT"]};                  // LF lifted
  double m4 = margin(four, com.head<2>()), m3 = margin(three, com.head<2>());
  std::printf("  4 feet: %.3f m; lift LF: %.3f m\n", m4, m3);
  check("statically stable on four feet", m4 > 0.1);
  // how far must the CoM move toward the opposite triangle's incentre to get a 5 cm margin?
  Vector2d centroid = (three[0] + three[1] + three[2]) / 3;
  double shift = 0;
  while (margin(three, com.head<2>() + shift * (centroid - com.head<2>()).normalized()) < 0.05) shift += 0.001;
  std::printf("  before lifting LF the CoM must move %.3f m toward RF-RH-LH for a 5 cm margin\n", shift);
  check("a static walk shifts the CoM before each step", m3 < 0.05 && shift > 0);

  header("standing: contact forces and joint torques (N, N m)");
  auto st4 = statics(model, data, q, kFeet);
  double fz = 0;
  for (int i = 0; i < 4; ++i) fz += st4.f[3 * i + 2];
  std::printf("  four feet: vertical forces %.1f %.1f %.1f %.1f, sum %.1f N (m g = %.1f N)\n", st4.f[2], st4.f[5], st4.f[8], st4.f[11], fz, mass * 9.81);
  check("forces carry the weight", std::abs(fz - mass * 9.81) < 1e-6 * mass * 9.81 + 1e-6);
  auto idx = [&](const std::string& j) { return model.joints[model.getJointId(j)].idx_v() - 6; };
  double knee4 = std::abs(st4.tau[idx("LF_KFE")]);
  std::printf("  LF knee torque %.1f N m, LF hip flexion %.1f N m (limit 80 N m)\n", knee4, st4.tau[idx("LF_HFE")]);
  auto st3 = statics(model, data, q, {"LH_FOOT", "RF_FOOT", "RH_FOOT"});
  double worst3 = st3.tau.cwiseAbs().maxCoeff();
  std::printf("  three feet (LF lifted, CoM not moved): largest joint torque %.1f N m; a 3-foot stance with the CoM\n"
              "  outside the triangle needs a negative (pulling) vertical force: min fz %.1f N\n", worst3,
              std::min({st3.f[2], st3.f[5], st3.f[8]}));
  check("without a CoM shift a foot would have to pull", std::min({st3.f[2], st3.f[5], st3.f[8]}) < 0);

  header("deeper crouch, more knee torque (same weight, longer lever)");
  std::vector<double> kt;
  for (auto [hfe, kfe] : std::vector<std::pair<double, double>>{{0.4, -0.8}, {0.6, -1.2}, {0.8, -1.6}, {1.0, -2.0}}) {
    auto qc = anymal_stand(model, hfe, kfe);
    kt.push_back(std::abs(statics(model, data, qc, kFeet).tau[idx("LF_KFE")]));
    std::printf("  HFE %.1f, KFE %.1f rad: base height %.3f m, LF knee %.1f N m\n", hfe, kfe, qc[2], kt.back());
  }
  check("knee torque grows as the robot crouches", std::is_sorted(kt.begin(), kt.end()) && kt.back() > 1.4 * kt.front(),
        fmt("%.2fx", kt.back() / kt.front()));
  return done();
}
