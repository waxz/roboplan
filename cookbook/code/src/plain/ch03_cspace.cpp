// Chapter 3: configuration space. A small obstacle in the workspace of a 2-link arm becomes a large C-obstacle;
// distances on joints that wrap (SO(2)) must wrap. Writes out/cspace.csv for the figure.
#include <mc/common.hpp>

using namespace mc;

int main() {
  PlanarArm arm({1.0, 0.8});
  std::vector<Capsule> obs = {disc(1.2, 0.6, 0.15), disc(-0.4, -1.1, 0.2)};
  const int N = 240;
  int blocked = 0;
  Csv csv("cspace.csv", "q1,q2,collision");
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < N; ++j) {
      VectorXd q(2);
      q << -kPi + 2 * kPi * i / N, -kPi + 2 * kPi * j / N;
      bool c = clearance(arm, q, obs) <= 0;
      blocked += c;
      csv.row(q[0], q[1], int(c));
    }
  double reach = kPi * (std::pow(arm.l.sum(), 2) - std::pow(arm.l[0] - arm.l[1], 2));
  double ws = 0;
  for (auto& o : obs) ws += kPi * o.r * o.r;
  double ws_frac = ws / reach, cs_frac = double(blocked) / (N * N);
  header("workspace vs configuration-space occupancy");
  std::printf("  obstacles cover %.1f %% of the reachable workspace but %.1f %% of C-space\n", 100 * ws_frac,
              100 * cs_frac);
  check("C-obstacles are much bigger than workspace obstacles", cs_frac > 3 * ws_frac, fmt("%.1fx", cs_frac / ws_frac));

  header("distances on a circle");
  double a = 170 * kPi / 180, b = -170 * kPi / 180;
  std::printf("  170 deg to -170 deg: naive %.0f deg, wrapped %.0f deg\n", std::abs(a - b) * 180 / kPi,
              std::abs(wrap(a - b)) * 180 / kPi);
  check("wrapped distance is 20 deg", std::abs(std::abs(wrap(a - b)) * 180 / kPi - 20) < 1e-9);
  return done();
}
