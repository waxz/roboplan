// Chapter 22: learning a controller in simulation, and why domain randomisation matters. The cross-entropy method
// (CEM) tunes a 2-link arm's PD + gravity controller (kp, kd, a gravity scale) for a fast reach. Trained on the
// nominal payload only, or on randomised payloads; both are tested on held-out payloads.
#include <mc/common.hpp>

using namespace mc;
using Eigen::Matrix2d;

const double l1 = 0.5, l2 = 0.4, g0 = 9.81;

double episode(const VectorXd& th, double m2, double delay_steps) {
  double kp = std::exp(th[0]), kd = std::exp(th[1]), gs = th[2];
  const double dt = 1e-3, m1 = 2.0, m2_model = 1.0, tau_max = 30;
  Vector2d q(-1.2, 0.3), qd(0, 0), qr(0.4, 0.9);
  std::vector<Vector2d> buf(int(delay_steps) + 1, Vector2d::Zero());
  double cost = 0;
  for (int k = 0; k < 1500; ++k) {
    double c2 = std::cos(q[1]), s2 = std::sin(q[1]);
    Matrix2d M;
    M << (m1 + m2) * l1 * l1 + m2 * (l2 * l2 + 2 * l1 * l2 * c2), m2 * (l2 * l2 + l1 * l2 * c2),
        m2 * (l2 * l2 + l1 * l2 * c2), m2 * l2 * l2;
    Vector2d h(-m2 * l1 * l2 * s2 * (2 * qd[0] * qd[1] + qd[1] * qd[1]) + (m1 + m2) * g0 * l1 * std::cos(q[0]) +
                   m2 * g0 * l2 * std::cos(q[0] + q[1]),
               m2 * l1 * l2 * s2 * qd[0] * qd[0] + m2 * g0 * l2 * std::cos(q[0] + q[1]));
    Vector2d gm((m1 + m2_model) * g0 * l1 * std::cos(q[0]) + m2_model * g0 * l2 * std::cos(q[0] + q[1]),
                m2_model * g0 * l2 * std::cos(q[0] + q[1]));
    Vector2d tau = (kp * (qr - q) - kd * qd + gs * gm).cwiseMax(-tau_max).cwiseMin(tau_max);
    buf.insert(buf.begin(), tau), buf.pop_back();
    Vector2d qdd = M.ldlt().solve(buf.back() - h);
    qd += qdd * dt, q += qd * dt;
    if (!q.allFinite() || q.norm() > 50) return 1e3;
    cost += ((qr - q).squaredNorm() + 1e-4 * tau.squaredNorm()) * dt;
  }
  return cost;
}

VectorXd cem(bool randomise, Rng& rng) {
  VectorXd mu(3), sd(3);
  mu << std::log(50.0), std::log(5.0), 0.5;
  sd << 1.0, 1.0, 0.5;
  for (int it = 0; it < 25; ++it) {
    std::vector<std::pair<double, VectorXd>> pop;
    for (int i = 0; i < 40; ++i) {
      VectorXd th(3);
      for (int j = 0; j < 3; ++j) th[j] = mu[j] + sd[j] * rng.normal();
      double c = 0;
      for (int r = 0; r < 4; ++r)
        c += randomise ? episode(th, rng.uniform(0.3, 3.0), rng.integer(21)) : episode(th, 1.0, 0);
      pop.push_back({c, th});
    }
    std::sort(pop.begin(), pop.end(), [](auto& a, auto& b) { return a.first < b.first; });
    VectorXd m = VectorXd::Zero(3), v = VectorXd::Zero(3);
    for (int i = 0; i < 8; ++i) m += pop[i].second / 8;
    for (int i = 0; i < 8; ++i) v += (pop[i].second - m).cwiseAbs2() / 8;
    mu = m, sd = v.cwiseSqrt().cwiseMax(0.02);
  }
  return mu;
}

int main() {
  Rng rng(7);
  VectorXd nominal = cem(false, rng), robust = cem(true, rng);
  header("CEM-tuned PD + gravity; payload of link 2 in training: 1 kg only vs 0.3-3 kg with 0-20 ms delay");
  std::printf("  nominal : kp %.0f, kd %.1f, gravity scale %.2f\n", std::exp(nominal[0]), std::exp(nominal[1]), nominal[2]);
  std::printf("  robust  : kp %.0f, kd %.1f, gravity scale %.2f\n", std::exp(robust[0]), std::exp(robust[1]), robust[2]);
  std::vector<double> cn, cr;
  double worst_n = 0, worst_r = 0, nom_n = episode(nominal, 1.0, 0), nom_r = episode(robust, 1.0, 0);
  Rng test(123);  // held-out payloads and delays
  for (int i = 0; i < 100; ++i) {
    double m = test.uniform(0.3, 3.0);
    int d = test.integer(21);
    cn.push_back(episode(nominal, m, d)), cr.push_back(episode(robust, m, d));
    worst_n = std::max(worst_n, cn.back()), worst_r = std::max(worst_r, cr.back());
  }
  std::printf("  cost on the nominal robot      : nominal %.4f, robust %.4f\n", nom_n, nom_r);
  std::printf("  held-out robots, mean / worst  : nominal %.4f / %.4f, robust %.4f / %.4f\n", mean(cn), worst_n,
              mean(cr), worst_r);
  check("the nominal policy is best (or equal) on the nominal robot", nom_n <= nom_r * 1.05);
  check("the randomised policy has a better worst case", worst_r < worst_n);
  return done();
}
