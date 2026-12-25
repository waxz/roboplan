// Shared helpers for the motion cookbook demos: self-checks, CSV output, a planar arm, clearance, the UR5 scene.
// Header-only; every demo includes it. Numbers quoted in the book are printed by the demos that use these helpers.
#pragma once

#include <Eigen/Dense>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace mc {

using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::VectorXd;
constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

// Line-buffered stdout, so that output before a crash (or a sanitizer report) is not lost.
inline const bool kLineBuffered = [] { std::setvbuf(stdout, nullptr, _IOLBF, 0); return true; }();

// ------------------------------------------------------------------ self-checks
inline std::vector<std::string>& fails() {
  static std::vector<std::string> f;
  return f;
}
inline void header(const std::string& title) { std::printf("\n== %s ==\n", title.c_str()); }
inline void check(const std::string& name, bool ok, const std::string& detail = "") {
  std::printf("  [%s] %s%s\n", ok ? "ok" : "FAIL", name.c_str(), detail.empty() ? "" : ("  (" + detail + ")").c_str());
  if (!ok) fails().push_back(name);
}
inline int done() {
  if (!fails().empty()) {
    std::printf("FAILED %zu:", fails().size());
    for (auto& f : fails()) std::printf(" [%s]", f.c_str());
    std::printf("\n");
    return 1;
  }
  std::printf("all checks passed\n");
  return 0;
}
// A claim that depends on wall-clock time (speeds, or solvers with a time budget). In a sanitizer build (MC_SANITIZED)
// the program runs 5-20x slower, so the claim is printed but not enforced; the build's job there is memory/UB errors.
inline void check_timed(const std::string& name, bool ok, const std::string& detail = "") {
#ifdef MC_SANITIZED
  std::printf("  [%s, not enforced: sanitizer build] %s%s\n", ok ? "ok" : "miss", name.c_str(),
              detail.empty() ? "" : ("  (" + detail + ")").c_str());
#else
  check(name, ok, detail);
#endif
}
[[noreturn]] inline void skip(const std::string& why) {
  std::printf("skipped: %s\n", why.c_str());
  std::exit(0);
}
template <class... A>
std::string fmt(const char* f, A... a) {
  char b[512];
  std::snprintf(b, sizeof b, f, a...);
  return b;
}

// ------------------------------------------------------------------ timing, statistics, output
inline double now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline double median(std::vector<double> v) {
  if (v.empty()) return std::nan("");
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
inline double percentile(std::vector<double> v, double p) {
  if (v.empty()) return std::nan("");
  std::sort(v.begin(), v.end());
  double k = p / 100.0 * (v.size() - 1);
  size_t i = static_cast<size_t>(k);
  return i + 1 < v.size() ? v[i] + (k - i) * (v[i + 1] - v[i]) : v.back();
}
inline double mean(const std::vector<double>& v) { return std::accumulate(v.begin(), v.end(), 0.0) / v.size(); }
inline double rms(const std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x * x;
  return std::sqrt(s / v.size());
}

// Output folder for CSV files that plot_figures.py turns into figures (MC_OUT, default code/out).
inline std::filesystem::path out_dir() {
  const char* e = std::getenv("MC_OUT");
  std::filesystem::path p = e ? e : MC_SOURCE_DIR "/out";
  std::filesystem::create_directories(p);
  return p;
}
struct Csv {
  std::ofstream f;
  explicit Csv(const std::string& name, const std::string& head) : f(out_dir() / name) { f << head << "\n"; }
  template <class... A>
  void row(A... a) {
    int i = 0;
    ((f << (i++ ? "," : "") << a), ...);
    f << "\n";
  }
};

// ------------------------------------------------------------------ angles
inline double wrap(double a) { return std::remainder(a, 2 * kPi); }  // to [-pi, pi]

struct Rng {
  std::mt19937_64 g;
  explicit Rng(uint64_t s) : g(s) {}
  double uniform(double a = 0, double b = 1) { return std::uniform_real_distribution<double>(a, b)(g); }
  double normal(double m = 0, double s = 1) { return std::normal_distribution<double>(m, s)(g); }
  VectorXd uniform(const VectorXd& lo, const VectorXd& hi) {
    VectorXd q(lo.size());
    for (int i = 0; i < lo.size(); ++i) q[i] = uniform(lo[i], hi[i]);
    return q;
  }
  int integer(int n) { return std::uniform_int_distribution<int>(0, n - 1)(g); }
};

// ------------------------------------------------------------------ planar arm (chapters 3, 7-12, 16, 22, 23)
struct PlanarArm {
  VectorXd l, m;  // link lengths, point masses at the link ends
  explicit PlanarArm(std::vector<double> lengths, std::vector<double> masses = {}) {
    l = Eigen::Map<VectorXd>(lengths.data(), lengths.size());
    m = masses.empty() ? VectorXd(VectorXd::Ones(l.size())) : VectorXd(Eigen::Map<VectorXd>(masses.data(), masses.size()));
  }
  int n() const { return static_cast<int>(l.size()); }
  // joint positions, base first: (n+1) x 2
  Eigen::MatrixX2d points(const VectorXd& q) const {
    Eigen::MatrixX2d p = Eigen::MatrixX2d::Zero(n() + 1, 2);
    double th = 0;
    for (int i = 0; i < n(); ++i) {
      th += q[i];
      p(i + 1, 0) = p(i, 0) + l[i] * std::cos(th);
      p(i + 1, 1) = p(i, 1) + l[i] * std::sin(th);
    }
    return p;
  }
  Vector2d fk(const VectorXd& q) const { return points(q).row(n()).transpose(); }
  MatrixXd jacobian(const VectorXd& q) const {
    MatrixXd J = MatrixXd::Zero(2, n());
    auto p = points(q);
    for (int i = 0; i < n(); ++i) {  // column i: z x (tip - joint i)
      J(0, i) = -(p(n(), 1) - p(i, 1));
      J(1, i) = p(n(), 0) - p(i, 0);
    }
    return J;
  }
};

// ------------------------------------------------------------------ 2D geometry and clearance
inline double pt_seg(const Vector2d& p, const Vector2d& a, const Vector2d& b) {
  Vector2d ab = b - a;
  double t = std::clamp((p - a).dot(ab) / std::max(ab.squaredNorm(), 1e-12), 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}
inline double cross2(const Vector2d& o, const Vector2d& a, const Vector2d& b) {
  return (a - o).x() * (b - o).y() - (a - o).y() * (b - o).x();
}
inline double seg_seg(const Vector2d& a, const Vector2d& b, const Vector2d& c, const Vector2d& d) {
  if (cross2(c, d, a) * cross2(c, d, b) < 0 && cross2(a, b, c) * cross2(a, b, d) < 0) return 0.0;
  return std::min({pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b)});
}
// A capsule obstacle: segment a-b with radius r (a disc when a == b).
struct Capsule {
  Vector2d a, b;
  double r;
};
inline Capsule disc(double x, double y, double r) { return {{x, y}, {x, y}, r}; }
// Smallest distance from the arm's links to the obstacles; negative or zero means collision.
inline double clearance(const PlanarArm& arm, const VectorXd& q, const std::vector<Capsule>& obs) {
  auto p = arm.points(q);
  double best = kInf;
  for (auto& o : obs)
    for (int i = 0; i < arm.n(); ++i)
      best = std::min(best, seg_seg(p.row(i).transpose(), p.row(i + 1).transpose(), o.a, o.b) - o.r);
  return best;
}

// Exact test of a straight joint-space edge by conservative advancement (chapter 9): joint i moves no point of the
// arm further than sum_{j>=i} l_j per radian, so a step that moves points less than the clearance cannot collide.
// Returns true if the edge is free; *queries counts the distance queries.
inline bool edge_free(const PlanarArm& arm, const VectorXd& a, const VectorXd& b, const std::vector<Capsule>& obs,
                      long* queries = nullptr, double eps = 1e-4) {
  VectorXd d = b - a;
  double rate = 0, reach = 0;
  for (int i = arm.n() - 1; i >= 0; --i) reach += arm.l[i], rate += reach * std::abs(d[i]);
  if (rate < 1e-15) return clearance(arm, a, obs) > eps;
  double t = 0;
  while (true) {
    double c = clearance(arm, a + std::min(t, 1.0) * d, obs);
    if (queries) ++*queries;
    if (c <= eps) return false;
    if (t >= 1.0) return true;
    t += c / rate;
  }
}

}  // namespace mc
