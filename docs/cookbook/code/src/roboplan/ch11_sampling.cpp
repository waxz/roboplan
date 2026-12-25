// Chapter 11: sampling-based planning. (a) Our own RRT, RRT-Connect, RRT* and PRM in the 2D C-space of a planar arm
// with a narrow passage, every edge checked exactly; (b) roboplan's RRT family on the UR5 with a shelf and a pillar,
// with path shortcutting.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>

using namespace mc;

// ------------------------------------------------------------------ (a) planners for a point robot in the unit square
// A wall at x = 0.5 with one gap of width `gap` centred at y = 0.5: for a point robot the C-space is the workspace,
// and every path from (0.1, 0.9) to (0.9, 0.9) must pass through the gap.
struct World {
  std::vector<Capsule> obs;
  long checks = 0;
  bool free(const VectorXd& q) {
    ++checks;
    if (q.minCoeff() < 0 || q.maxCoeff() > 1) return false;
    for (auto& o : obs) if (pt_seg(q, o.a, o.b) <= o.r) return false;
    return true;
  }
  bool edge(const VectorXd& a, const VectorXd& b) {  // exact: segment vs capsule distance
    ++checks;
    if (!free(b)) return false;
    for (auto& o : obs) if (seg_seg(a, b, o.a, o.b) <= o.r) return false;
    return true;
  }
};
VectorXd v2(double a, double b) { VectorXd q(2); q << a, b; return q; }
VectorXd sample(Rng& r) { return v2(r.uniform(), r.uniform()); }
VectorXd steer(const VectorXd& a, const VectorXd& b, double step) {
  double d = (b - a).norm();
  return d <= step ? b : VectorXd(a + (b - a) * (step / d));
}
struct Tree {
  std::vector<VectorXd> q;
  std::vector<int> parent;
  std::vector<double> cost;
  std::vector<std::vector<int>> children = {{}};
  int nearest(const VectorXd& x) const {  // linear scan: fine for a few thousand nodes (roboplan uses a k-d tree)
    int best = 0;
    double bd = kInf;
    for (size_t i = 0; i < q.size(); ++i)
      if (double d = (q[i] - x).squaredNorm(); d < bd) bd = d, best = int(i);
    return best;
  }
  double path_cost(int i) const { return cost[i]; }
};
struct Result { bool ok; double length; int nodes; long checks; };

Result rrt(World& w, VectorXd s, VectorXd g, Rng& r, int max_nodes, bool star, double step = 0.05) {
  Tree t{{s}, {-1}, {0.0}};
  double best = kInf;
  int goal_parent = -1;
  for (int it = 0; it < max_nodes; ++it) {
    VectorXd x = r.uniform() < 0.1 ? g : sample(r);
    int n = t.nearest(x);
    VectorXd y = steer(t.q[n], x, step);
    if (!w.edge(t.q[n], y)) continue;
    int parent = n;
    double c = t.cost[n] + (y - t.q[n]).norm();
    std::vector<int> near;
    if (star) {  // choose the best parent among neighbours, then rewire them through the new node
      // shrinking radius gamma sqrt(log n / n) (Karaman & Frazzoli 2011, d = 2)
      double rad = std::min(0.15, 1.0 * std::sqrt(std::log(t.q.size() + 1.0) / (t.q.size() + 1.0)));
      for (size_t i = 0; i < t.q.size(); ++i)
        if ((t.q[i] - y).norm() < rad) near.push_back(int(i));
      for (int i : near)
        if (double ci = t.cost[i] + (y - t.q[i]).norm(); ci < c && w.edge(t.q[i], y)) c = ci, parent = i;
    }
    t.q.push_back(y), t.parent.push_back(parent), t.cost.push_back(c), t.children.push_back({});
    int id = int(t.q.size()) - 1;
    t.children[parent].push_back(id);
    if (star)
      for (int i : near)
        if (double ci = c + (y - t.q[i]).norm(); ci < t.cost[i] && w.edge(y, t.q[i])) {
          double delta = t.cost[i] - ci;
          auto& sib = t.children[t.parent[i]];
          sib.erase(std::find(sib.begin(), sib.end(), i));
          t.parent[i] = id, t.children[id].push_back(i);
          std::vector<int> stack = {i};  // propagate the improvement to the whole subtree
          while (!stack.empty()) {
            int u = stack.back();
            stack.pop_back();
            t.cost[u] -= delta;
            for (int v : t.children[u]) stack.push_back(v);
          }
        }
    if ((y - g).norm() < step && w.edge(y, g)) {
      double cg = c + (g - y).norm();
      if (cg < best) best = cg, goal_parent = id;
      if (!star) break;
    }
  }
  if (goal_parent >= 0 && star) {  // recompute the final cost after rewiring
    double cg = t.cost[goal_parent] + (g - t.q[goal_parent]).norm();
    best = std::min(best, cg);
  }
  return {goal_parent >= 0, best, int(t.q.size()), w.checks};
}

Result rrt_connect(World& w, VectorXd s, VectorXd g, Rng& r, int max_nodes, double step = 0.05) {
  Tree a{{s}, {-1}, {0.0}}, b{{g}, {-1}, {0.0}};  // (children unused here)
  bool swapped = false;
  for (int it = 0; it < max_nodes; ++it) {
    VectorXd x = sample(r);
    int n = a.nearest(x);
    VectorXd y = steer(a.q[n], x, step);
    if (w.edge(a.q[n], y)) {
      a.q.push_back(y), a.parent.push_back(n), a.cost.push_back(a.cost[n] + (y - a.q[n]).norm());
      // CONNECT: grow the other tree toward y until it arrives or hits something
      int m = b.nearest(y);
      while (true) {
        VectorXd z = steer(b.q[m], y, step);
        if (!w.edge(b.q[m], z)) break;
        b.q.push_back(z), b.parent.push_back(m), b.cost.push_back(b.cost[m] + (z - b.q[m]).norm());
        m = int(b.q.size()) - 1;
        if ((z - y).norm() < 1e-12)
          return {true, a.cost.back() + b.cost[m], int(a.q.size() + b.q.size()), w.checks};
      }
    }
    std::swap(a, b), swapped = !swapped;
  }
  return {false, kInf, int(a.q.size() + b.q.size()), w.checks};
}

int main() {
  auto world_with_gap = [](double gap) {
    World w;
    w.obs = {{{0.5, 0.0}, {0.5, 0.5 - gap / 2}, 0.0}, {{0.5, 0.5 + gap / 2}, {0.5, 1.0}, 0.0}};
    return w;
  };
  VectorXd s = v2(0.1, 0.9), g = v2(0.9, 0.9);  // the straight line is blocked: the path must dip through the gap
  header("(a) point robot, wall with one gap; 50 seeds, 5000-iteration budget (RRT* 3000, keeps improving)");
  auto opt = [](double gap) { return 2 * std::hypot(0.4, 0.4 - gap / 2); };  // over the upper edge of the gap
  std::vector<int> solved_rrt;
  double star_len = 0, rrt_len = 0;
  for (double gap : {0.2, 0.05, 0.01}) {
    std::printf("  gap %.2f (shortest path %.3f):\n", gap, opt(gap));
    for (std::string name : {"RRT", "RRT-Connect", "RRT*"}) {
      int ok = 0;
      std::vector<double> len, nodes, checks;
      for (int seed = 0; seed < 50; ++seed) {
        World w = world_with_gap(gap);
        Rng r(seed);
        Result res = name == "RRT-Connect" ? rrt_connect(w, s, g, r, 5000) : rrt(w, s, g, r, name == "RRT*" ? 3000 : 5000, name == "RRT*");
        if (res.ok) ++ok, len.push_back(res.length), nodes.push_back(res.nodes), checks.push_back(res.checks);
      }
      std::printf("    %-12s solved %2d/50, median length %.3f, median nodes %5.0f, collision queries %7.0f\n",
                  name.c_str(), ok, median(len), median(nodes), median(checks));
      if (name == "RRT") solved_rrt.push_back(ok);
      if (gap == 0.2 && name == "RRT*") star_len = median(len);
      if (gap == 0.2 && name == "RRT") rrt_len = median(len);
    }
  }
  check("narrow passages hurt uniform sampling", solved_rrt.back() < solved_rrt.front());
  check("RRT* paths are shorter than RRT paths", star_len < rrt_len, fmt("%.3f vs %.3f", star_len, rrt_len));
  check("RRT* approaches the optimum", star_len < 1.05 * opt(0.2), fmt("%.1f %% above", 100 * (star_len / opt(0.2) - 1)));

  // PRM: multi-query. Build once, answer many queries.
  World w = world_with_gap(0.05);
  Rng r(0);
  std::vector<VectorXd> V;
  while (V.size() < 1000) if (auto q = sample(r); w.free(q)) V.push_back(q);
  std::vector<std::vector<std::pair<int, double>>> E(V.size());
  const double R = 0.08;
  for (size_t i = 0; i < V.size(); ++i)
    for (size_t j = i + 1; j < V.size(); ++j)
      if (double d = (V[i] - V[j]).norm(); d < R && w.edge(V[i], V[j])) E[i].push_back({int(j), d}), E[j].push_back({int(i), d});
  long build_checks = w.checks;
  std::vector<int> comp(V.size(), -1);
  int ncomp = 0;
  for (size_t i = 0; i < V.size(); ++i) {
    if (comp[i] >= 0) continue;
    std::vector<int> st = {int(i)};
    comp[i] = ncomp;
    while (!st.empty()) { int u = st.back(); st.pop_back(); for (auto [v, d] : E[u]) if (comp[v] < 0) comp[v] = ncomp, st.push_back(v); }
    ++ncomp;
  }
  auto connect = [&](const VectorXd& x) { for (size_t i = 0; i < V.size(); ++i) if ((V[i] - x).norm() < R && w.edge(x, V[i])) return int(i); return -1; };
  int same_side = 0, across = 0, n_same = 0, n_across = 0;
  for (int k = 0; k < 200; ++k) {
    VectorXd a = sample(r), b = sample(r);
    if (!w.free(a) || !w.free(b)) continue;
    int ia = connect(a), ib = connect(b);
    bool ok = ia >= 0 && ib >= 0 && comp[ia] == comp[ib];
    if ((a[0] < 0.5) == (b[0] < 0.5)) ++n_same, same_side += ok; else ++n_across, across += ok;
  }
  std::printf("  PRM, 1000 nodes, radius %.2f, gap 0.05: %ld collision queries to build, %d components;\n"
              "    answers %d/%d queries on one side of the wall, %d/%d across it\n", R, build_checks, ncomp,
              same_side, n_same, across, n_across);
  check("PRM answers queries on one side after one build", same_side >= 0.9 * n_same);

  // ------------------------------------------------------------------ (b) roboplan on the UR5
  header("(b) UR5 with a shelf and a pillar; 100 random collision-free queries, 2 s budget");
  auto scene = ur5_scene(1, true);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  std::vector<std::pair<VectorXd, VectorXd>> queries;
  while (queries.size() < 100) {
    VectorXd a = scene->randomCollisionFreePositions().value()(qi), b = scene->randomCollisionFreePositions().value()(qi);
    queries.push_back({a, b});
  }
  int straight_free = 0;
  for (auto& [a, b] : queries) {
    bool ok = true;
    for (int k = 0; k <= 100 && ok; ++k) ok = !scene->hasCollisions(a + (b - a) * (k / 100.0));
    straight_free += ok;
  }
  std::printf("  straight joint-space line collision-free for %d/100 queries\n", straight_free);
  struct Cfg { const char* name; bool connect, star, fast; };
  std::vector<double> med_time;
  double len_rrt = 0, len_star = 0;
  for (auto c : {Cfg{"RRT", false, false, true}, Cfg{"RRT-Connect", true, false, true},
                 Cfg{"RRT*-Connect, 0.2 s", true, true, false}}) {
    roboplan::RRTOptions o;
    o.group_name = "arm", o.max_nodes = 100000, o.max_planning_time = c.star ? 0.2 : 2.0;
    o.max_connection_distance = 1.0, o.rrt_connect = c.connect, o.rrt_star = c.star, o.fast_return = c.fast;
    o.rewire_distance = 1.5;
    roboplan::RRT planner(scene, o);
    planner.setRngSeed(7);
    roboplan::PathShortcuttingOptions so;
    so.group_name = "arm", so.max_iters = 200;
    roboplan::PathShortcutter sc(scene, so);
    int ok = 0;
    std::vector<double> times, len, len_sc;
    for (auto& [a, b] : queries) {
      roboplan::JointConfiguration js, jg;
      js.positions = a, jg.positions = b;
      double t0 = now();
      auto p = planner.plan(js, jg);
      double dt = now() - t0;
      if (!p) continue;
      ++ok, times.push_back(dt);
      len.push_back(sc.getPathLengths(*p).value().tail(1)[0]);
      auto p2 = sc.shortcut(*p);
      len_sc.push_back(sc.getPathLengths(p2.value()).value().tail(1)[0]);
    }
    std::printf("  %-20s solved %3d/100, time median %6.1f ms p95 %6.1f ms; path %.2f rad, after shortcutting %.2f rad\n",
                c.name, ok, 1e3 * median(times), 1e3 * percentile(times, 95), median(len), median(len_sc));
    med_time.push_back(median(times));
    if (std::string(c.name) == "RRT") len_rrt = median(len);
    if (c.star) len_star = median(len);
  }
  check_timed("RRT-Connect is faster than RRT", med_time[1] < med_time[0]);
  check("RRT* returns shorter paths than RRT", len_star < len_rrt);
  return done();
}
