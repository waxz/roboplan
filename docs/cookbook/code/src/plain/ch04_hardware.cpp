// Chapter 4: what a motion planner must know about the hardware. (a) Gear reflected inertia N^2 J_rotor.
// (b) Encoder resolution and sampling rate set the noise of a finite-difference velocity. (c) Loop delay limits
// the stiffness a joint PD can have before it oscillates.
#include <mc/common.hpp>

using namespace mc;

// joint with inertia J, PD kp, kd = 2 zeta sqrt(kp J), torque applied `delay` control periods late; returns the
// largest |q| in the last second of a 3 s step response to 0.1 rad (bounded = stable)
double pd_with_delay(double J, double kp, double zeta, double rate, int delay) {
  double kd = 2 * zeta * std::sqrt(kp * J), dt = 1.0 / rate, q = 0, qd = 0;
  std::vector<double> buf(delay + 1, 0.0);
  const int sub = 20;
  double peak = 0;
  for (int k = 0; k < int(3 * rate); ++k) {
    double tau = kp * (0.1 - q) - kd * qd;
    buf.insert(buf.begin(), tau), buf.pop_back();
    for (int s = 0; s < sub; ++s) qd += buf.back() / J * dt / sub, q += qd * dt / sub;
    if (k > 2 * rate) peak = std::max(peak, std::abs(q - 0.1));
    if (!std::isfinite(q) || std::abs(q) > 1e3) return kInf;
  }
  return peak;
}

int main() {
  header("(a) reflected inertia: the rotor counts N^2 times at the joint");
  const double Jr = 1.0e-4, Jlink = 0.05;  // kg m^2
  for (double N : {1.0, 10.0, 50.0, 100.0})
    std::printf("  ratio %5.0f: rotor %.3f kg m^2 at the joint vs link %.3f kg m^2 (%.0f %% of the total)\n", N, N * N * Jr, Jlink,
                100 * N * N * Jr / (N * N * Jr + Jlink));
  check("at N = 100 the rotor dominates (harmonic-drive arms)", 1e4 * Jr > Jlink);

  header("(b) velocity from encoder counts by finite difference, joint moving at 1 rad/s");
  Rng rng(0);
  std::vector<std::pair<int, double>> cfg = {{4096, 1000}, {4096, 10000}, {1 << 17, 1000}, {1 << 17, 10000}};
  std::vector<double> noise;
  for (auto [cpr, rate] : cfg) {
    double res = 2 * kPi / cpr, dt = 1 / rate, off = rng.uniform();
    std::vector<double> e;
    double prev = std::floor(off) * res;
    for (int k = 1; k < 20000; ++k) {
      double qtrue = 1.0 * k * dt + 0.02 * std::sin(30 * k * dt);  // a little vibration
      double meas = std::floor(qtrue / res + off) * res;
      e.push_back((meas - prev) / dt - (1.0 + 0.6 * std::cos(30 * k * dt)));
      prev = meas;
    }
    noise.push_back(rms(e));
    std::printf("  %6d counts/rev (%2.0f bit), %5.0f Hz: velocity noise %.3f rad/s RMS (resolution/dt = %.3f)\n", cpr,
                std::log2(cpr), rate, noise.back(), res / dt);
  }
  check("faster sampling makes finite-difference velocity noisier", noise[1] > noise[0]);
  check("more encoder bits make it quieter", noise[2] < noise[0]);

  header("(c) PD on a 0.05 kg m^2 joint at 1 kHz, damping ratio 0.7: largest stable kp vs loop delay");
  std::vector<double> kmax;
  for (int delay : {0, 1, 2, 5, 10}) {
    double lo = 1, hi = 1e6;
    for (int it = 0; it < 50; ++it) {
      double m = std::sqrt(lo * hi);
      (pd_with_delay(0.05, m, 0.7, 1000, delay) < 0.05 ? lo : hi) = m;
    }
    kmax.push_back(lo);
    std::printf("  delay %2d ms: kp up to %8.0f N m/rad\n", delay, lo);
  }
  check("delay lowers the achievable stiffness", kmax.back() < 0.1 * kmax[1]);
  return done();
}
