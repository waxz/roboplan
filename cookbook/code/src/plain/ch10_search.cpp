// Chapter 10: graph search on a grid. Dijkstra vs A* vs weighted A*: the same optimal cost for A* with an admissible
// heuristic and far fewer expansions; weighted A* is bounded by w times the optimum. (The ir-sim planning cookbook
// goes deeper.)
#include <mc/common.hpp>

#include <queue>

using namespace mc;

const int N = 120;
std::vector<char> grid(N* N);
bool blocked(int x, int y) { return x < 0 || y < 0 || x >= N || y >= N || grid[x * N + y]; }
double octile(int x, int y) {
  int dx = std::abs(x - (N - 1)), dy = std::abs(y - (N - 1));
  return std::max(dx, dy) + (std::sqrt(2.0) - 1) * std::min(dx, dy);
}

std::pair<double, int> search(double w) {
  std::vector<double> g(N * N, kInf);
  std::vector<char> closed(N * N, 0);
  using E = std::pair<double, int>;
  std::priority_queue<E, std::vector<E>, std::greater<E>> open;
  g[0] = 0, open.push({w * octile(0, 0), 0});
  int exp = 0;
  const int mv[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  while (!open.empty()) {
    int u = open.top().second;
    open.pop();
    if (closed[u]) continue;
    closed[u] = 1, ++exp;
    int x = u / N, y = u % N;
    if (x == N - 1 && y == N - 1) return {g[u], exp};
    for (auto& m : mv) {
      int nx = x + m[0], ny = y + m[1];
      if (blocked(nx, ny)) continue;
      if (m[0] && m[1] && (blocked(x + m[0], y) || blocked(x, y + m[1]))) continue;  // no corner cutting
      double ng = g[u] + ((m[0] && m[1]) ? std::sqrt(2.0) : 1.0);
      if (ng < g[nx * N + ny]) g[nx * N + ny] = ng, open.push({ng + w * octile(nx, ny), nx * N + ny});
    }
  }
  return {kInf, exp};
}

int main() {
  Rng rng(2);
  for (auto& c : grid) c = rng.uniform() < 0.25;
  grid[0] = grid[N * N - 1] = 0;
  header("120 x 120 grid, 25 % random obstacles, corner to corner, 8-connected");
  auto dij = search(0), ast = search(1), wa = search(2);
  std::printf("  Dijkstra        : cost %7.2f, %6d expansions\n", dij.first, dij.second);
  std::printf("  A*              : cost %7.2f, %6d expansions\n", ast.first, ast.second);
  std::printf("  weighted A* w=2 : cost %7.2f, %6d expansions\n", wa.first, wa.second);
  check("A* is optimal (same cost as Dijkstra)", std::abs(ast.first - dij.first) < 1e-9);
  check("A* expands fewer nodes", ast.second < dij.second);
  check("weighted A* within w x optimal", wa.first <= 2 * ast.first);
  check("weighted A* expands fewer still", wa.second < ast.second);
  return done();
}
