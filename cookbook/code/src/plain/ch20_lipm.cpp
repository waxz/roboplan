// Chapter 20: walking with the linear inverted pendulum (LIPM). ZMP preview control (Kajita et al. 2003) plans a
// centre-of-mass trajectory whose ZMP follows footsteps; compared with a controller that cannot see ahead.
#include <mc/common.hpp>

using namespace mc;
using Eigen::Matrix3d;
using Eigen::Vector3d;

int main() {
  const double zc = 0.8, g = 9.81, dt = 0.01;
  const int NL = 160;  // 1.6 s preview
  // cart-table model, state (x, xd, xdd), input jerk, output ZMP p = x - zc/g xdd
  Matrix3d A;
  A << 1, dt, dt * dt / 2, 0, 1, dt, 0, 0, 1;
  Vector3d B(dt * dt * dt / 6, dt * dt / 2, dt);
  Eigen::RowVector3d C(1, 0, -zc / g);
  // augmented system with the integral of the error (Katayama), solved by iterating the Riccati equation
  Eigen::Matrix4d Ab = Eigen::Matrix4d::Zero();
  Ab(0, 0) = 1, Ab.block<1, 3>(0, 1) = C * A, Ab.block<3, 3>(1, 1) = A;
  Eigen::Vector4d Bb;
  Bb << C * B, B;
  Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
  Q(0, 0) = 1.0;
  double R = 1e-6;
  Eigen::Matrix4d P = Q;
  for (int i = 0; i < 5000; ++i) {
    double s = R + Bb.dot(P * Bb);
    Eigen::Matrix4d Pn = Ab.transpose() * P * Ab - (Ab.transpose() * P * Bb) * (Bb.transpose() * P * Ab) / s + Q;
    if ((Pn - P).norm() < 1e-12) { P = Pn; break; }
    P = Pn;
  }
  double s = R + Bb.dot(P * Bb);
  Eigen::RowVector4d K = Bb.transpose() * P * Ab / s;
  Eigen::Matrix4d Ac = Ab - Bb * K;
  std::vector<double> Gp(NL);
  Eigen::Vector4d X = -Ac.transpose() * P * Eigen::Vector4d(1, 0, 0, 0);
  Gp[0] = -K(0);
  for (int j = 1; j < NL; ++j) { Gp[j] = Bb.dot(X) / s; X = Ac.transpose() * X; }
  double Ge = K(0);
  Eigen::RowVector3d Gx = K.tail<3>();

  // footsteps 0.3 m apart; each step 0.8 s = 0.7 s single support + 0.1 s double support, in which the ZMP
  // reference moves linearly to the next foot. Feet are 0.2 m long: the support region is the stance foot, or both
  // feet (their convex hull) in double support.
  const int steps = 10, per = 80, ds = 10, N = steps * per + 2 * NL;  // the first 2 'steps' stand still (1.6 s)
  std::vector<double> pref(N), lo(N), hi(N);
  for (int k = 0; k < N; ++k) {
    int i = std::min(k / per, steps - 1), ph = k - i * per;
    double f = 0.3 * std::max(i - 2, 0), fn = 0.3 * std::max(std::min(i + 1, steps - 1) - 2, 0);
    bool dbl = ph >= per - ds && i < steps - 1 && fn != f;
    pref[k] = dbl ? f + (fn - f) * (ph - (per - ds) + 1) / double(ds) : f;
    lo[k] = f - 0.1, hi[k] = (dbl ? fn : f) + 0.1;
  }
  auto simulate = [&](bool preview, double& max_out, double& rms_err) {
    Vector3d x = Vector3d::Zero();
    double e_int = 0;
    max_out = 0;
    std::vector<double> err;
    Csv csv(preview ? "lipm_preview.csv" : "lipm_nopreview.csv", "t,zmp_ref,zmp,com,lo,hi");
    for (int k = 0; k < steps * per; ++k) {
      double p = C * x;
      e_int += p - pref[k];
      double u = -Ge * e_int - Gx * x;
      if (preview)
        for (int j = 1; j < NL; ++j) u -= Gp[j] * pref[k + j];
      x = A * x + B * u;
      double pz = C * x;
      max_out = std::max({max_out, lo[k + 1] - pz, pz - hi[k + 1]});
      err.push_back(pz - pref[k + 1]);
      csv.row((k + 1) * dt, pref[k + 1], pz, x[0], lo[k + 1], hi[k + 1]);
    }
    rms_err = rms(err);
  };
  double out_p, out_n, rms_p, rms_n;
  simulate(true, out_p, rms_p);
  simulate(false, out_n, rms_n);
  header("1.6 s standing, then 8 steps of 0.3 m, 0.8 s each; ZMP must stay on the 0.2 m feet");
  std::printf("  with 1.6 s preview: ZMP RMS error %.3f m, furthest outside the feet %.3f m\n", rms_p, std::max(0.0, out_p));
  std::printf("  without preview  : ZMP RMS error %.3f m, furthest outside the feet %.3f m\n", rms_n, std::max(0.0, out_n));
  check("preview keeps the ZMP on the feet", out_p <= 0);
  check("without preview the ZMP leaves the feet (the robot would tip)", out_n > 0.02);
  std::printf("  LIPM time constant sqrt(zc/g) = %.3f s: the CoM must start moving before the step\n", std::sqrt(zc / g));
  return done();
}
