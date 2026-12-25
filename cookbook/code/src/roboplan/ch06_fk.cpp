// Chapter 6: forward kinematics three ways. Denavit-Hartenberg for a planar arm, product of exponentials (PoE) for
// the UR5 with screw axes read off the zero pose, checked against Pinocchio's tree FK.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

using namespace mc;
using Eigen::Matrix3d;
using Eigen::Matrix4d;
using Eigen::Vector3d;

Matrix4d dh(double a, double alpha, double d, double th) {
  double ca = std::cos(alpha), sa = std::sin(alpha), ct = std::cos(th), st = std::sin(th);
  Matrix4d T;
  T << ct, -st * ca, st * sa, a * ct, st, ct * ca, -ct * sa, a * st, 0, sa, ca, d, 0, 0, 0, 1;
  return T;
}
Matrix3d hat(const Vector3d& w) {
  Matrix3d W;
  W << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return W;
}
// exp of a unit screw S = (w, v) times th (Lynch & Park, Prop. 3.25)
Matrix4d exp6(const Eigen::Matrix<double, 6, 1>& S, double th) {
  Vector3d w = S.head<3>(), v = S.tail<3>();
  Matrix4d T = Matrix4d::Identity();
  if (w.norm() < 1e-12) {
    T.block<3, 1>(0, 3) = v * th;
    return T;
  }
  Matrix3d W = hat(w);
  T.block<3, 3>(0, 0) = Matrix3d::Identity() + std::sin(th) * W + (1 - std::cos(th)) * W * W;
  T.block<3, 1>(0, 3) = (Matrix3d::Identity() * th + (1 - std::cos(th)) * W + (th - std::sin(th)) * W * W) * v;
  return T;
}

int main() {
  header("DH for a planar 3R arm == sum of link vectors");
  PlanarArm arm({0.5, 0.4, 0.3});
  VectorXd q3(3);
  q3 << 0.3, -0.8, 1.1;
  Matrix4d T = Matrix4d::Identity();
  for (int i = 0; i < 3; ++i) T = T * dh(arm.l[i], 0, 0, q3[i]);
  check("DH == geometry", (T.block<2, 1>(0, 3) - arm.fk(q3)).norm() < 1e-12);

  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(ur5_urdf(), model);
  pinocchio::Data data(model);
  auto fid = model.getFrameId("tool0");
  pinocchio::framesForwardKinematics(model, data, pinocchio::neutral(model));
  Matrix4d M = data.oMf[fid].toHomogeneousMatrix();
  std::vector<Eigen::Matrix<double, 6, 1>> S;
  for (int j = 1; j < model.njoints; ++j) {  // joint axis and a point on it, in the base frame, at q = 0
    const std::string sn = model.joints[j].shortname();  // JointModelRX / RY / RZ
    Vector3d a = data.oMi[j].rotation().col(std::string("XYZ").find(sn.back()));
    Vector3d p = data.oMi[j].translation();
    Eigen::Matrix<double, 6, 1> s;
    s << a, -a.cross(p);
    S.push_back(s);
  }

  header("PoE: T(q) = exp([S1] q1) ... exp([S6] q6) M   vs   Pinocchio");
  Rng rng(1);
  double err = 0;
  for (int k = 0; k < 1000; ++k) {
    VectorXd q = rng.uniform(model.lowerPositionLimit, model.upperPositionLimit);
    Matrix4d Tp = Matrix4d::Identity();
    for (int i = 0; i < 6; ++i) Tp = Tp * exp6(S[i], q[i]);
    Tp = Tp * M;
    pinocchio::framesForwardKinematics(model, data, q);
    err = std::max(err, (Tp - data.oMf[fid].toHomogeneousMatrix()).cwiseAbs().maxCoeff());
  }
  std::printf("  max element error over 1000 random poses: %.1e\n", err);
  check("PoE == Pinocchio", err < 1e-12);

  header("speed (C++, -O3)");
  VectorXd q = rng.uniform(model.lowerPositionLimit, model.upperPositionLimit);
  double t0 = now();
  const int n = 200000;
  for (int k = 0; k < n; ++k) {
    q[0] += 1e-9;
    pinocchio::framesForwardKinematics(model, data, q);
  }
  double dt = (now() - t0) / n;
  std::printf("  Pinocchio FK with all frames: %.2f us per call\n", dt * 1e6);
  check_timed("FK costs well under 10 us", dt < 1e-5);
  return done();
}
