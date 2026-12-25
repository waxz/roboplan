// Chapter 16: tracking a planned trajectory on a 2-link arm (point masses at the link ends, gravity in -y).
// PD vs PD + gravity compensation vs computed torque, with an exact model and with a 20 % payload error,
// and with torque limits.
#include <mc/common.hpp>

using namespace mc;
using Eigen::Matrix2d;

const double l1 = 0.5, l2 = 0.4, g0 = 9.81;
struct Dyn { double m1, m2; };

void mcg(const Dyn& d, const Vector2d& q, const Vector2d& qd, Matrix2d& M, Vector2d& h) {
  double c2 = std::cos(q[1]), s2 = std::sin(q[1]);
  M(0, 0) = (d.m1 + d.m2) * l1 * l1 + d.m2 * (l2 * l2 + 2 * l1 * l2 * c2);
  M(0, 1) = M(1, 0) = d.m2 * (l2 * l2 + l1 * l2 * c2);
  M(1, 1) = d.m2 * l2 * l2;
  Vector2d c(-d.m2 * l1 * l2 * s2 * (2 * qd[0] * qd[1] + qd[1] * qd[1]), d.m2 * l1 * l2 * s2 * qd[0] * qd[0]);
  Vector2d g((d.m1 + d.m2) * g0 * l1 * std::cos(q[0]) + d.m2 * g0 * l2 * std::cos(q[0] + q[1]),
             d.m2 * g0 * l2 * std::cos(q[0] + q[1]));
  h = c + g;
}
Vector2d gravity(const Dyn& d, const Vector2d& q) {
  Matrix2d M; Vector2d h;
  mcg(d, q, Vector2d::Zero(), M, h);
  return h;
}

// reference: a smooth swing, 1.5 s
void ref(double t, Vector2d& q, Vector2d& qd, Vector2d& qdd) {
  double w = 2 * kPi / 1.5;
  q << -0.5 + 0.8 * std::sin(w * t), 0.6 + 0.6 * std::sin(2 * w * t);
  qd << 0.8 * w * std::cos(w * t), 1.2 * w * std::cos(2 * w * t);
  qdd << -0.8 * w * w * std::sin(w * t), -2.4 * w * w * std::sin(2 * w * t);
}

enum Ctrl { PD, PDG, CT };
double run(Ctrl c, const Dyn& truth, const Dyn& model, double tau_max, double* peak = nullptr) {
  const double dt = 1e-4, kp = 400, kd = 40;
  Vector2d q, qd, qr, qdr, qddr;
  ref(0, q, qd, qddr);
  std::vector<double> err;
  double pk = 0;
  for (int k = 0; k < 30000; ++k) {  // 3 s
    double t = k * dt;
    ref(t, qr, qdr, qddr);
    Vector2d e = qr - q, ed = qdr - qd, tau;
    Matrix2d M; Vector2d h;
    if (c == PD) tau = Vector2d(kp * e + kd * ed) * 10;  // high-gain PD (joint gains scaled to the inertia)
    else if (c == PDG) tau = Vector2d(kp * e + kd * ed) * 10 + gravity(model, q);
    else { mcg(model, q, qd, M, h); tau = M * (qddr + kp * e + kd * ed) + h; }
    tau = tau.cwiseMax(-tau_max).cwiseMin(tau_max);
    pk = std::max(pk, tau.cwiseAbs().maxCoeff());
    mcg(truth, q, qd, M, h);
    Vector2d qdd = M.ldlt().solve(tau - h);
    qd += qdd * dt, q += qd * dt;  // semi-implicit Euler
    if (t > 1.5) err.push_back(e.norm());
  }
  if (peak) *peak = pk;
  return rms(err);
}

int main() {
  Dyn truth{2.0, 1.5};
  Dyn wrong{2.0, 1.2};  // the payload on link 2 is 20 % lighter in the model
  header("RMS tracking error (rad) over the second cycle; gains kp = 400, kd = 40 (per unit inertia)");
  double pd = run(PD, truth, truth, 1e9), pdg = run(PDG, truth, truth, 1e9), ct = run(CT, truth, truth, 1e9);
  double pdg_w = run(PDG, truth, wrong, 1e9), ct_w = run(CT, truth, wrong, 1e9);
  double peak;
  run(CT, truth, truth, 1e9, &peak);
  double ct_sat = run(CT, truth, truth, 0.6 * peak);
  std::printf("  exact model : PD %.4f, PD + gravity %.4f, computed torque %.6f\n", pd, pdg, ct);
  std::printf("  20 %% payload error: PD + gravity %.4f, computed torque %.4f\n", pdg_w, ct_w);
  std::printf("  computed torque with torque limited to 60 %% of its peak (%.1f N m): %.4f\n", 0.6 * peak, ct_sat);
  check("gravity compensation helps PD", pdg < pd);
  check("computed torque is far better with an exact model", ct < 0.05 * pdg);
  check("model error costs computed torque most of its advantage", ct_w > 10 * ct);
  check("a trajectory beyond the torque limits cannot be tracked by any controller", ct_sat > 10 * ct);
  return done();
}
