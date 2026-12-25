// Chapter 24: benchmarking planners honestly. Planning times are heavy-tailed: the mean is not the median, and the
// tail decides whether a robot stalls. With few queries, rankings are noise. Uses roboplan RRT-Connect on the UR5.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan_rrt/rrt.hpp>

using namespace mc;

int main() {
  auto scene = ur5_scene(11, true);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  std::vector<std::pair<VectorXd, VectorXd>> Q;
  while (Q.size() < 300)
    Q.push_back({scene->randomCollisionFreePositions().value()(qi), scene->randomCollisionFreePositions().value()(qi)});
  auto run = [&](double step, unsigned seed, std::vector<double>& t, int& fails) {
    roboplan::RRTOptions o;
    o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = step, o.max_planning_time = 1.0;
    o.max_nodes = 1000000;
    roboplan::RRT planner(scene, o);
    planner.setRngSeed(seed);
    fails = 0;
    for (auto& [a, b] : Q) {
      roboplan::JointConfiguration s, g;
      s.positions = a, g.positions = b;
      double t0 = now();
      auto p = planner.plan(s, g);
      double dt = now() - t0;
      if (p) t.push_back(dt); else ++fails;
    }
  };
  std::vector<double> tA, tB;
  int fA, fB;
  run(1.0, 1, tA, fA);
  run(0.3, 1, tB, fB);
  header("RRT-Connect on 300 UR5 queries (shelf + pillar), 1 s timeout");
  for (auto [name, t, f] : {std::tuple{"step 1.0 rad", &tA, fA}, std::tuple{"step 0.3 rad", &tB, fB}})
    std::printf("  %-12s failures %d; time mean %.2f ms, median %.2f ms, p95 %.2f ms, p99 %.2f ms, max %.1f ms\n", name, f,
                1e3 * mean(*t), 1e3 * median(*t), 1e3 * percentile(*t, 95), 1e3 * percentile(*t, 99),
                1e3 * *std::max_element(t->begin(), t->end()));
  // (a first version asserted p99 > 10 x median; runs give 9.8-10.9: a claim must not sit on its own noise)
  check_timed("heavy tail: p99 > 5 x median and max > 20 x median",
              percentile(tA, 99) > 5 * median(tA) && *std::max_element(tA.begin(), tA.end()) > 20 * median(tA),
              fmt("p99 %.1fx, max %.1fx", percentile(tA, 99) / median(tA), *std::max_element(tA.begin(), tA.end()) / median(tA)));
  check_timed("mean > median (skewed)", mean(tA) > median(tA));

  header("small benchmarks: how often 10 random queries rank the two settings the other way round");
  Rng r(0);
  bool A_better = median(tA) < median(tB);
  int flips = 0;
  for (int k = 0; k < 1000; ++k) {
    std::vector<double> a, b;
    for (int i = 0; i < 10; ++i) a.push_back(tA[r.integer(int(tA.size()))]), b.push_back(tB[r.integer(int(tB.size()))]);
    flips += (median(a) < median(b)) != A_better;
  }
  // bootstrap 95 % interval for the ratio of medians with all queries
  std::vector<double> ratios;
  for (int k = 0; k < 2000; ++k) {
    std::vector<double> a, b;
    for (size_t i = 0; i < tA.size(); ++i) a.push_back(tA[r.integer(int(tA.size()))]);
    for (size_t i = 0; i < tB.size(); ++i) b.push_back(tB[r.integer(int(tB.size()))]);
    ratios.push_back(median(b) / median(a));
  }
  std::printf("  full benchmark: median(step 0.3) / median(step 1.0) = %.2f, bootstrap 95 %% interval [%.2f, %.2f]\n",
              median(tB) / median(tA), percentile(ratios, 2.5), percentile(ratios, 97.5));
  std::printf("  with 10 queries per setting the ranking flips in %.1f %% of resamples\n", flips / 10.0);
  check_timed("a 10-query benchmark is unreliable", flips > 20);
  return done();
}
