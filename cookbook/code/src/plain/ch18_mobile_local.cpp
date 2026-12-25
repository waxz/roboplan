// Chapter 18: local planning and path following for a mobile robot. Pure pursuit: error vs lookahead distance.
// Dynamic window approach (DWA): sample (v, w) commands within the acceleration limits and pick by heading,
// clearance and speed; it gets through a field of obstacles and can be trapped in a U-shaped one.
#include <mc/common.hpp>

#include <queue>

using namespace mc;

struct State { double x, y, th, v, w; };

double pursuit(double lookahead, double* maxerr) {
  // path: a sine wave; robot: unicycle at 1 m/s
  auto path_y = [](double x) { return 0.8 * std::sin(0.8 * x); };
  State s{0, 0.5, 0, 1, 0};
  std::vector<double> err;
  const double dt = 0.01;
  for (int k = 0; k < 1500; ++k) {
    // find the path point `lookahead` ahead (search along x)
    double gx = s.x;
    while (std::hypot(gx - s.x, path_y(gx) - s.y) < lookahead) gx += 0.005;
    double dx = gx - s.x, dy = path_y(gx) - s.y;
    double ly = -std::sin(s.th) * dx + std::cos(s.th) * dy;  // lateral offset in the robot frame
    double curv = 2 * ly / (lookahead * lookahead);
    s.w = std::clamp(s.v * curv, -2.0, 2.0);
    s.x += s.v * std::cos(s.th) * dt, s.y += s.v * std::sin(s.th) * dt, s.th += s.w * dt;
    if (k > 500) {
      double best = kInf;
      for (double x = s.x - 1; x < s.x + 1; x += 0.002) best = std::min(best, std::hypot(x - s.x, path_y(x) - s.y));
      err.push_back(best);
    }
  }
  *maxerr = *std::max_element(err.begin(), err.end());
  return rms(err);
}

struct Disc { double x, y, r; };
int g_collisions = 0;  // counted by dwa(), checked in main()
// DWA run: returns true if the goal is reached
// Global planner: 8-connected A* on a 0.1 m grid, obstacles inflated by the robot radius + 0.1 m margin.
std::vector<Vector2d> global_path(const std::vector<Disc>& obs, Vector2d start, Vector2d goal, double inflate) {
  const double res = 0.1, x0 = -2, y0 = -6;
  const int W = 160, H = 120;
  auto id = [&](int i, int j) { return i * H + j; };
  std::vector<char> occ(W * H, 0);
  for (int i = 0; i < W; ++i)
    for (int j = 0; j < H; ++j)
      for (auto& o : obs)
        if (std::hypot(x0 + i * res - o.x, y0 + j * res - o.y) < o.r + inflate) occ[id(i, j)] = 1;
  auto cell = [&](Vector2d p) { return std::pair<int, int>{int(std::round((p.x() - x0) / res)), int(std::round((p.y() - y0) / res))}; };
  auto [si, sj] = cell(start);
  auto [gi, gj] = cell(goal);
  std::vector<double> g(W * H, kInf);
  std::vector<int> parent(W * H, -1);
  using E = std::pair<double, int>;
  std::priority_queue<E, std::vector<E>, std::greater<E>> open;
  g[id(si, sj)] = 0, open.push({0, id(si, sj)});
  while (!open.empty()) {
    int u = open.top().second;
    open.pop();
    int ui = u / H, uj = u % H;
    if (ui == gi && uj == gj) break;
    for (int di = -1; di <= 1; ++di)
      for (int dj = -1; dj <= 1; ++dj) {
        int vi = ui + di, vj = uj + dj;
        if ((!di && !dj) || vi < 0 || vj < 0 || vi >= W || vj >= H || occ[id(vi, vj)]) continue;
        double ng = g[u] + std::hypot(di, dj);
        if (ng < g[id(vi, vj)]) {
          g[id(vi, vj)] = ng, parent[id(vi, vj)] = u;
          open.push({ng + std::hypot(vi - gi, vj - gj), id(vi, vj)});
        }
      }
  }
  std::vector<Vector2d> path;
  for (int u = id(gi, gj); u >= 0; u = parent[u]) path.push_back({x0 + (u / H) * res, y0 + (u % H) * res});
  std::reverse(path.begin(), path.end());
  return path;
}

bool dwa(const std::vector<Disc>& obs, Vector2d goal, State s, int* steps, double robot_r = 0.2,
         const std::vector<Vector2d>* guide = nullptr) {
  const double dt = 0.1, vmax = 1.0, wmax = 2.0, acc = 1.0, wacc = 3.0, horizon = 1.5;
  Vector2d final_goal = goal;
  for (int k = 0; k < 600; ++k) {
    if (guide) {  // carrot: the first path point 1.5 m away, past the closest point of the path
      size_t c = 0;
      for (size_t i = 0; i < guide->size(); ++i)
        if (((*guide)[i] - Vector2d(s.x, s.y)).norm() < ((*guide)[c] - Vector2d(s.x, s.y)).norm()) c = i;
      goal = guide->back();
      for (size_t i = c; i < guide->size(); ++i)
        if (((*guide)[i] - Vector2d(s.x, s.y)).norm() > 1.5) { goal = (*guide)[i]; break; }
    }
    double best = -kInf, bv = 0, bw = 0;
    for (int i = 0; i <= 10; ++i)
      for (int j = 0; j <= 20; ++j) {
        double v = std::clamp(s.v - acc * dt + 2 * acc * dt * i / 10, 0.0, vmax);
        double w = std::clamp(s.w - wacc * dt + 2 * wacc * dt * j / 20, -wmax, wmax);
        State p = s;
        double clear = kInf;
        for (double t = 0; t < horizon; t += dt) {
          p.x += v * std::cos(p.th) * dt, p.y += v * std::sin(p.th) * dt, p.th += w * dt;
          for (auto& o : obs) clear = std::min(clear, std::hypot(p.x - o.x, p.y - o.y) - o.r - robot_r);
        }
        if (clear < 0.02) continue;  // inadmissible: cannot stop before the obstacle
        // score progress (distance to the goal at the end of the rollout), clearance while it is small, speed.
        // Two weaker versions of this demo stalled: a heading-angle term made turning away from an obstacle dead
        // ahead cost more than standing still, and an uncapped clearance term made stopping beat moving.
        double progress = -std::hypot(goal.x() - p.x, goal.y() - p.y);
        double score = 1.0 * progress + 0.3 * std::min(clear, 0.5) + 0.2 * v;
        if (score > best) best = score, bv = v, bw = w;
      }
    s.v = bv, s.w = bw;
    s.x += s.v * std::cos(s.th) * dt, s.y += s.v * std::sin(s.th) * dt, s.th += s.w * dt;
    for (auto& o : obs)
      if (std::hypot(s.x - o.x, s.y - o.y) < o.r + robot_r) return ++g_collisions, false;
    if (std::hypot(s.x - final_goal.x(), s.y - final_goal.y()) < 0.2) { *steps = k; return true; }
  }
  return false;
}

int main() {
  header("pure pursuit on a sine path at 1 m/s: lookahead trades cutting corners against oscillation");
  std::vector<double> e;
  for (double L : {0.3, 0.6, 1.0, 2.0}) {
    double mx, r = pursuit(L, &mx);
    e.push_back(r);
    std::printf("  lookahead %.1f m: RMS cross-track error %.3f m, max %.3f m\n", L, r, mx);
  }
  check("long lookahead cuts corners (larger error)", e.back() > 2 * e[1]);

  header("DWA in a random field of 25 discs, 20 fields: alone, and following a global A* path");
  Rng rng(4);
  int ok = 0, ok_g = 0;
  std::vector<double> steps, steps_g;
  for (int trial = 0; trial < 20; ++trial) {
    std::vector<Disc> obs;
    while (obs.size() < 25) {
      Disc d{rng.uniform(1, 9), rng.uniform(-3, 3), rng.uniform(0.15, 0.4)};
      if (std::hypot(d.x, d.y) > 1.0 && std::hypot(d.x - 10, d.y) > 1.0) obs.push_back(d);
    }
    int st;
    if (dwa(obs, {10, 0}, {0, 0, 0, 0, 0}, &st)) ++ok, steps.push_back(st * 0.1);
    auto path = global_path(obs, {0, 0}, {10, 0}, 0.3);
    if (dwa(obs, {10, 0}, {0, 0, 0, 0, 0}, &st, 0.2, &path)) ++ok_g, steps_g.push_back(st * 0.1);
  }
  std::printf("  DWA alone           : reached the goal 10 m away in %2d / 20 fields (median %.1f s)\n", ok, median(steps));
  std::printf("  DWA + global A* path: reached the goal 10 m away in %2d / 20 fields (median %.1f s)\n", ok_g, median(steps_g));
  std::printf("  collisions in the 40 runs: %d\n", g_collisions);
  check("no run collides (rollouts closer than 2 cm to an obstacle are rejected)", g_collisions == 0);
  check("DWA alone gets stuck in local minima of its score", ok < 20);
  check("a global path removes most of them", ok_g >= 18 && ok_g > ok);

  header("DWA in front of a U-shaped trap (a local minimum of its progress score)");
  std::vector<Disc> trap;
  for (double y = -1.5; y <= 1.5; y += 0.15) trap.push_back({4.0, y, 0.1});
  for (double x = 2.5; x < 4.0; x += 0.15) trap.push_back({x, 1.5, 0.1}), trap.push_back({x, -1.5, 0.1});
  int st;
  bool got = dwa(trap, {10, 0}, {0, 0, 0, 0, 0}, &st);
  auto upath = global_path(trap, {0, 0}, {10, 0}, 0.3);
  bool got_g = dwa(trap, {10, 0}, {0, 0, 0, 0, 0}, &st, 0.2, &upath);
  std::printf("  goal behind a U: DWA alone %s; with the global path %s\n", got ? "reached" : "stuck in the U",
              got_g ? fmt("reached in %.1f s", st * 0.1).c_str() : "not reached");
  check("a purely local planner is trapped", !got);
  check("the global path leads it around", got_g);
  return done();
}
