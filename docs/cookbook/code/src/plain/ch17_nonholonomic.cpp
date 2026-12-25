// Chapter 17: nonholonomic robots. Dubins shortest paths (six words), a differential drive integrating its
// kinematics, and the Ackermann turning radius.
#include <mc/common.hpp>

#include <array>

using namespace mc;

struct Pose { double x, y, th; };
// Dubins path length for unit turning radius in normalised coordinates (Shkel & Lumelsky 2001).
std::pair<double, std::string> dubins(Pose a, Pose b, double rho, std::array<double, 3>* seg = nullptr) {
  double dx = b.x - a.x, dy = b.y - a.y, D = std::hypot(dx, dy), d = D / rho;
  double phi = std::atan2(dy, dx), al = std::fmod(a.th - phi + 4 * kPi, 2 * kPi), be = std::fmod(b.th - phi + 4 * kPi, 2 * kPi);
  double sa = std::sin(al), sb = std::sin(be), ca = std::cos(al), cb = std::cos(be), cab = std::cos(al - be);
  auto mod = [](double x) { return std::fmod(std::fmod(x, 2 * kPi) + 2 * kPi, 2 * kPi); };
  double best = kInf;
  std::string word;
  auto consider = [&](const char* w, double t, double p, double q) {
    if (std::isnan(t + p + q) || p < 0) return;
    if (t + p + q < best) { best = t + p + q; word = w; if (seg) *seg = {t, p, q}; }
  };
  { double p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb); if (p2 >= 0) { double t = std::atan2(cb - ca, d + sa - sb); consider("LSL", mod(-al + t), std::sqrt(p2), mod(be - t)); } }
  { double p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa); if (p2 >= 0) { double t = std::atan2(ca - cb, d - sa + sb); consider("RSR", mod(al - t), std::sqrt(p2), mod(-be + t)); } }
  { double p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb); if (p2 >= 0) { double p = std::sqrt(p2), t = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2, p); consider("LSR", mod(-al + t), p, mod(-mod(be) + t)); } }
  { double p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb); if (p2 >= 0) { double p = std::sqrt(p2), t = std::atan2(ca + cb, d - sa - sb) - std::atan2(2, p); consider("RSL", mod(al - t), p, mod(be - t)); } }
  { double v = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8; if (std::abs(v) <= 1) { double p = mod(2 * kPi - std::acos(v)), t = mod(al - std::atan2(ca - cb, d - sa + sb) + p / 2); consider("RLR", t, p, mod(al - be - t + p)); } }
  { double v = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8; if (std::abs(v) <= 1) { double p = mod(2 * kPi - std::acos(v)), t = mod(-al - std::atan2(ca - cb, d + sa - sb) + p / 2); consider("LRL", t, p, mod(be - al - t + p)); } }
  return {best * rho, word};
}
// Integrate a Dubins word to check where it ends.
Pose follow(Pose p, const std::string& w, std::array<double, 3> s, double rho) {
  for (int k = 0; k < 3; ++k) {
    const int n = 2000;
    double ds = s[k] * rho / n;
    for (int i = 0; i < n; ++i) {
      double om = w[k] == 'L' ? 1 / rho : w[k] == 'R' ? -1 / rho : 0;
      // exact arc integration
      if (om == 0) p.x += ds * std::cos(p.th), p.y += ds * std::sin(p.th);
      else { double th2 = p.th + om * ds; p.x += (std::sin(th2) - std::sin(p.th)) / om; p.y -= (std::cos(th2) - std::cos(p.th)) / om; p.th = th2; }
    }
  }
  return p;
}

int main() {
  header("Dubins paths, turning radius 1 m");
  Rng rng(0);
  double worst = 0, ratio_max = 0;
  int counts[6] = {0};
  const char* words[6] = {"LSL", "RSR", "LSR", "RSL", "RLR", "LRL"};
  for (int k = 0; k < 2000; ++k) {
    Pose a{0, 0, rng.uniform(-kPi, kPi)}, b{rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-kPi, kPi)};
    std::array<double, 3> s;
    auto [L, w] = dubins(a, b, 1.0, &s);
    Pose e = follow(a, w, s, 1.0);
    worst = std::max(worst, std::hypot(e.x - b.x, e.y - b.y) + std::abs(wrap(e.th - b.th)));
    ratio_max = std::max(ratio_max, L / std::hypot(b.x, b.y));
    for (int i = 0; i < 6; ++i) counts[i] += w == words[i];
  }
  std::printf("  2000 random queries in a 8 m box: every path ends at its goal (worst error %.1e)\n", worst);
  std::printf("  words used:");
  for (int i = 0; i < 6; ++i) std::printf(" %s %d", words[i], counts[i]);
  std::printf("\n  worst ratio Dubins / straight-line length: %.1f\n", ratio_max);
  check("paths are exact", worst < 1e-6);
  check("CCC words are needed sometimes", counts[4] + counts[5] > 0);
  auto [Lside, w2] = dubins({0, 0, kPi / 2}, {0.5, 0, kPi / 2}, 1.0);
  std::printf("  moving 0.5 m sideways (heading kept): %.2f m (%s); a holonomic robot needs 0.5 m\n", Lside, w2.c_str());
  check("a sideways step costs many times its length", Lside > 5 * 0.5);

  header("differential drive: v = r (wR + wL)/2, w = r (wR - wL)/b");
  const double r = 0.05, b = 0.3;
  Pose p{0, 0, 0};
  for (int i = 0; i < 100000; ++i) {
    double wl = 8.0, wr = 10.0, v = r * (wr + wl) / 2, om = r * (wr - wl) / b, dt = 1e-5;
    p.x += v * std::cos(p.th) * dt, p.y += v * std::sin(p.th) * dt, p.th += om * dt;
  }
  double R = (r * 9.0) / (r * 2.0 / b);
  std::printf("  wheels 8 and 10 rad/s: circle of radius %.3f m; after 1 s at (%.3f, %.3f)\n", R, p.x, p.y);
  check("ends on the predicted circle", std::abs(std::hypot(p.x, p.y - R) - R) < 1e-3);

  header("Ackermann: R = L / tan(delta)");
  double L = 2.7, dmax = 35 * kPi / 180;
  std::printf("  wheelbase 2.7 m, max steering 35 deg: minimum turning radius %.2f m (rear axle)\n", L / std::tan(dmax));
  check("car-like radius ~3.9 m", std::abs(L / std::tan(dmax) - 3.86) < 0.02);
  return done();
}
