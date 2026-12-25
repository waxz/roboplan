// Chapter 2: rotations and rigid transforms. Composition order, the roll-pitch-yaw singularity, quaternion double
// cover, slerp vs Euler-angle interpolation, exp/log. Cross-checked against Eigen's own AngleAxis/Quaternion.
#include <mc/common.hpp>

using namespace mc;
using Eigen::Matrix3d;
using Eigen::Vector3d;

Matrix3d Rx(double a) { return Eigen::AngleAxisd(a, Vector3d::UnitX()).toRotationMatrix(); }
Matrix3d Ry(double a) { return Eigen::AngleAxisd(a, Vector3d::UnitY()).toRotationMatrix(); }
Matrix3d Rz(double a) { return Eigen::AngleAxisd(a, Vector3d::UnitZ()).toRotationMatrix(); }

Matrix3d hat(const Vector3d& w) {
  Matrix3d W;
  W << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return W;
}
Matrix3d exp3(const Vector3d& w) {  // Rodrigues
  double th = w.norm();
  if (th < 1e-12) return Matrix3d::Identity() + hat(w);
  Matrix3d K = hat(w / th);
  return Matrix3d::Identity() + std::sin(th) * K + (1 - std::cos(th)) * K * K;
}
Vector3d log3(const Matrix3d& R) {
  double th = std::acos(std::clamp((R.trace() - 1) / 2, -1.0, 1.0));
  if (th < 1e-12) return Vector3d::Zero();
  return th / (2 * std::sin(th)) * Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}
// ROS / URDF / Pinocchio convention: R = Rz(yaw) Ry(pitch) Rx(roll)
Matrix3d rpy(double r, double p, double y) { return Rz(y) * Ry(p) * Rx(r); }
Vector3d to_rpy(const Matrix3d& R) {
  return {std::atan2(R(2, 1), R(2, 2)), std::asin(-std::clamp(R(2, 0), -1.0, 1.0)), std::atan2(R(1, 0), R(0, 0))};
}
double angle(const Matrix3d& A, const Matrix3d& B) { return log3(A.transpose() * B).norm(); }
double deg(double r) { return r * 180 / kPi; }

int main() {
  header("composition order");
  double d = deg(angle(Rz(kPi / 2) * Rx(kPi / 2), Rx(kPi / 2) * Rz(kPi / 2)));
  std::printf("  Rz(90) Rx(90) vs Rx(90) Rz(90): %.1f deg apart\n", d);
  check("rotations do not commute", d > 100, fmt("%.1f deg", d));

  header("rigid transforms: the inverse of [R p] is [R^T, -R^T p]");
  Eigen::Isometry3d Tab = Eigen::Isometry3d::Identity(), Tbc = Eigen::Isometry3d::Identity();
  Tab.linear() = Rz(0.3); Tab.translation() << 1, 2, 0;
  Tbc.linear() = Ry(-0.7); Tbc.translation() << 0, 0.5, 0.2;
  Eigen::Isometry3d Tac = Tab * Tbc;
  Eigen::Matrix4d Tinv = Eigen::Matrix4d::Identity();
  Tinv.block<3, 3>(0, 0) = Tac.linear().transpose();
  Tinv.block<3, 1>(0, 3) = -Tac.linear().transpose() * Tac.translation();
  check("closed-form inverse", (Tinv * Tac.matrix()).isIdentity(1e-12));

  header("roll-pitch-yaw near pitch = 90 deg (gimbal lock)");
  std::vector<double> gains;
  double worst_roundtrip = 0;
  for (double p : {0.0, 1.0, 1.5, 1.5607, 1.5697}) {
    Matrix3d R = rpy(0.4, p, -0.9);
    Matrix3d R2 = exp3(Vector3d(1e-4, 0, 0)) * R;  // turn the body by 0.0057 deg
    Vector3d da = to_rpy(R2) - to_rpy(R);
    for (int i = 0; i < 3; ++i) da[i] = std::abs(wrap(da[i]));
    gains.push_back(da.maxCoeff() / 1e-4);
    worst_roundtrip = std::max(worst_roundtrip, angle(R, rpy(to_rpy(R)[0], to_rpy(R)[1], to_rpy(R)[2])));
    std::printf("  pitch %6.2f deg: a small turn moves roll/yaw %7.1fx as much\n", deg(p), gains.back());
  }
  check("rotation round trip exact everywhere", worst_roundtrip < 1e-9);
  check("near pitch 90 deg the angles amplify small turns", gains.back() > 100 * gains.front(),
        fmt("%.0fx", gains.back()));
  check("at pitch 90 deg, roll+d and yaw+d give the same rotation",
        angle(rpy(0.4, kPi / 2, -0.9), rpy(0.9, kPi / 2, -0.4)) < 1e-9);

  header("quaternions: q and -q are the same rotation");
  Eigen::Quaterniond q(exp3(Vector3d(0.3, -1.1, 0.5)));
  Eigen::Quaterniond mq(-q.w(), -q.x(), -q.y(), -q.z());
  check("R(q) == R(-q)", q.toRotationMatrix().isApprox(mq.toRotationMatrix(), 1e-12));

  header("interpolation: slerp moves at constant angular speed, Euler-angle lerp does not");
  Matrix3d Ra = rpy(0.1, 1.4, 0.2), Rb = rpy(2.9, 1.3, -2.8);
  Eigen::Quaterniond qa(Ra), qb(Rb);
  Vector3d ea = to_rpy(Ra), eb = to_rpy(Rb);
  std::vector<double> s_sl, s_eu;
  Matrix3d prev_sl = Ra, prev_eu = Ra;
  for (int k = 1; k <= 20; ++k) {
    double t = k / 20.0;
    Matrix3d sl = qa.slerp(t, qb).toRotationMatrix();
    Vector3d e = (1 - t) * ea + t * eb;
    Matrix3d eu = rpy(e[0], e[1], e[2]);
    s_sl.push_back(angle(prev_sl, sl));
    s_eu.push_back(angle(prev_eu, eu));
    prev_sl = sl, prev_eu = eu;
  }
  double total = angle(Ra, Rb), L_sl = std::accumulate(s_sl.begin(), s_sl.end(), 0.0),
         L_eu = std::accumulate(s_eu.begin(), s_eu.end(), 0.0);
  std::printf("  geodesic %.1f deg; slerp path %.1f deg; Euler-angle lerp path %.1f deg\n", deg(total), deg(L_sl),
              deg(L_eu));
  check("slerp length = geodesic", std::abs(L_sl - total) < 1e-6);
  check("slerp steps equal", *std::max_element(s_sl.begin(), s_sl.end()) / *std::min_element(s_sl.begin(), s_sl.end()) < 1.0001);
  check("Euler lerp is much longer", L_eu > 1.2 * total, fmt("%.2fx", L_eu / total));

  header("exp / log, against Eigen::AngleAxis");
  Vector3d w(0.3, -1.2, 0.8);
  check("log(exp(w)) = w for |w| < pi", log3(exp3(w)).isApprox(w, 1e-12));
  check("exp3 == AngleAxis", exp3(w).isApprox(Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix(), 1e-12));
  return done();
}
