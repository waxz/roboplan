// ZMP preview control (Kajita et al. 2003) for the cart-table model, as in chapter 20, packaged for reuse (chapter 29).
// State (x, xd, xdd) per axis, input jerk, output ZMP p = x - zc/g xdd; LQ servo with integral action (Katayama),
// gains from the Riccati equation, and preview gains over NL future ZMP references.
#pragma once

#include <mc/common.hpp>

namespace mc {

struct PreviewController {
  Eigen::Matrix3d A;
  Eigen::Vector3d B;
  Eigen::RowVector3d C;
  double Ge = 0;
  Eigen::RowVector3d Gx;
  std::vector<double> Gp;
  int NL;

  PreviewController(double zc, double dt, int preview_steps, double g = 9.81, double R = 1e-6) : NL(preview_steps) {
    A << 1, dt, dt * dt / 2, 0, 1, dt, 0, 0, 1;
    B << dt * dt * dt / 6, dt * dt / 2, dt;
    C << 1, 0, -zc / g;
    Eigen::Matrix4d Ab = Eigen::Matrix4d::Zero();
    Ab(0, 0) = 1, Ab.block<1, 3>(0, 1) = C * A, Ab.block<3, 3>(1, 1) = A;
    Eigen::Vector4d Bb;
    Bb << C * B, B;
    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    Q(0, 0) = 1.0;
    Eigen::Matrix4d P = Q;
    for (int i = 0; i < 20000; ++i) {
      double s = R + Bb.dot(P * Bb);
      Eigen::Matrix4d Pn = Ab.transpose() * P * Ab - (Ab.transpose() * P * Bb) * (Bb.transpose() * P * Ab) / s + Q;
      bool conv = (Pn - P).norm() < 1e-12 * (1 + P.norm());
      P = Pn;
      if (conv) break;
    }
    double s = R + Bb.dot(P * Bb);
    Eigen::RowVector4d K = Bb.transpose() * P * Ab / s;
    Eigen::Matrix4d Ac = Ab - Bb * K;
    Gp.assign(NL, 0.0);
    Eigen::Vector4d X = -Ac.transpose() * P * Eigen::Vector4d(1, 0, 0, 0);
    Gp[0] = -K(0);
    for (int j = 1; j < NL; ++j) Gp[j] = Bb.dot(X) / s, X = Ac.transpose() * X;
    Ge = K(0);
    Gx = K.tail<3>();
  }

  // CoM state trajectory (x, xd, xdd per sample) whose ZMP follows pref; pref must extend NL samples past the end.
  std::vector<Eigen::Vector3d> run(const std::vector<double>& pref, int n, double x0) const {
    Eigen::Vector3d x(x0, 0, 0);
    double e_int = 0;
    std::vector<Eigen::Vector3d> out;
    for (int k = 0; k < n; ++k) {
      e_int += C * x - pref[k];
      double u = -Ge * e_int - Gx * x;
      for (int j = 1; j < NL; ++j) u -= Gp[j] * pref[std::min<int>(k + j, pref.size() - 1)];
      x = A * x + B * u;
      out.push_back(x);
    }
    return out;
  }
  double zmp(const Eigen::Vector3d& x) const { return C * x; }
};

}  // namespace mc
