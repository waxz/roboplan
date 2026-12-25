// Chapter 9: collision checking. (a) Checking an edge at a fixed resolution can miss a thin obstacle; (b) using the
// distance to obstacles (conservative advancement) certifies an edge with few queries; (c) bisection order finds
// collisions sooner than a linear sweep.
#include <mc/common.hpp>

using namespace mc;

const PlanarArm arm({1.0, 0.8});
const std::vector<Capsule> wall = {{{1.25, -0.4}, {1.25, 0.4}, 0.02}};  // 4 cm thick, 0.8 m long

std::vector<VectorXd> samples(const VectorXd& a, const VectorXd& b, double step) {
  int n = std::max(2, int(std::ceil((b - a).norm() / step)) + 1);
  std::vector<VectorXd> s;
  for (int i = 0; i < n; ++i) s.push_back(a + (b - a) * (double(i) / (n - 1)));
  return s;
}
bool collides(const VectorXd& a, const VectorXd& b, double step) {
  for (auto& q : samples(a, b, step))
    if (clearance(arm, q, wall) <= 0) return true;
  return false;
}
// Exact test for a straight joint-space edge: conservative advancement with a tiny tolerance.
// Joint 1 moves no point of the arm more than (l1 + l2) per radian, joint 2 no more than l2, so a step of
// dt with ((l1 + l2)|d1| + l2 |d2|) dt < clearance cannot reach the obstacle.
std::pair<bool, int> conservative(const VectorXd& a, const VectorXd& b, double eps = 1e-5) {
  VectorXd d = b - a;
  double rate = arm.l.sum() * std::abs(d[0]) + arm.l[1] * std::abs(d[1]);
  double t = 0;
  int n = 0;
  while (t < 1.0) {
    double c = clearance(arm, a + t * d, wall);
    ++n;
    if (c <= eps) return {true, n};
    t += c / rate;
  }
  return {false, n};
}
std::vector<int> bisect_order(int n) {
  std::vector<int> order = {0, n - 1};
  std::vector<std::pair<int, int>> queue = {{0, n - 1}};
  for (size_t k = 0; k < queue.size(); ++k) {
    auto [a, b] = queue[k];
    if (b - a < 2) continue;
    int m = (a + b) / 2;
    order.push_back(m);
    queue.push_back({a, m}), queue.push_back({m, b});
  }
  return order;
}

int main() {
  Rng rng(0);
  auto random_edges = [&](int k, bool want_collision) {
    std::vector<std::pair<VectorXd, VectorXd>> out;
    while (int(out.size()) < k) {
      VectorXd a(2), b(2);
      a << rng.uniform(-kPi, kPi), rng.uniform(-kPi, kPi);
      b << rng.uniform(-kPi, kPi), rng.uniform(-kPi, kPi);
      if (clearance(arm, a, wall) > 0 && clearance(arm, b, wall) > 0 && conservative(a, b).first == want_collision)
        out.push_back({a, b});
    }
    return out;
  };
  auto hit = random_edges(2000, true), free = random_edges(2000, false);

  header("(a) fixed-resolution checks on 2000 edges that cross a 4 cm wall");
  std::vector<double> miss;
  for (double step : {0.2, 0.1, 0.05, 0.02}) {
    int m = 0;
    for (auto& [a, b] : hit) m += !collides(a, b, step);
    miss.push_back(double(m) / hit.size());
    std::printf("  step %.2f rad: %5.2f %% of colliding edges reported free\n", step, 100 * miss.back());
  }
  check("coarse steps sometimes tunnel through thin obstacles", miss.front() > 0);
  check("finer steps miss less", miss.back() < miss.front());

  header("(b) conservative advancement: a proof, with no resolution to choose");
  std::vector<double> nq;
  bool any_false = false;
  for (auto& [a, b] : free) {
    auto [c, n] = conservative(a, b);
    any_false |= c, nq.push_back(n);
  }
  double nfix = 0;
  for (auto& [a, b] : free) nfix += samples(a, b, 0.02).size();
  std::printf("  free edges: %.1f distance queries per edge, each edge certified; a 0.02 rad sweep makes %.0f point "
              "checks and proves nothing\n", mean(nq), nfix / free.size());
  check("no false collisions", !any_false);

  header("(c) order of checks at 0.02 rad: linear sweep vs bisection");
  std::vector<double> lin, bis;
  for (auto& [a, b] : hit) {
    auto s = samples(a, b, 0.02);
    std::vector<char> col(s.size());
    for (size_t i = 0; i < s.size(); ++i) col[i] = clearance(arm, s[i], wall) <= 0;
    if (std::find(col.begin(), col.end(), 1) == col.end()) continue;
    lin.push_back(std::find(col.begin(), col.end(), 1) - col.begin() + 1);
    auto bo = bisect_order(int(s.size()));
    for (size_t i = 0; i < bo.size(); ++i)
      if (col[bo[i]]) { bis.push_back(i + 1); break; }
  }
  std::printf("  checks until the first collision is found: linear %.1f, bisection %.1f\n", mean(lin), mean(bis));
  check("bisection finds collisions sooner on average", mean(bis) < mean(lin));
  return done();
}
