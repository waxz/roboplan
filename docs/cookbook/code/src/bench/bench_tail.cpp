// Benchmark: planning-time distributions of roboplan's RRT and RRT-Connect on the UR5 shelf scene (4 cm shelf,
// 0.005 rad edge checks so that results are valid). 3 seeds x N queries; timeouts counted, not dropped.
// Writes out/bench_tail.csv.   ./bench_tail [queries = 500]
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan_rrt/rrt.hpp>

using namespace mc;

int main(int argc, char** argv) {
  const int Q = argc > 1 ? std::atoi(argv[1]) : 500;
  auto scene = ur5_scene(23, true);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  std::vector<std::pair<VectorXd, VectorXd>> queries;
  while (int(queries.size()) < Q)
    queries.push_back({scene->randomCollisionFreePositions().value()(qi), scene->randomCollisionFreePositions().value()(qi)});
  Csv csv("bench_tail.csv", "planner,seed,query,solved,ms");
  std::printf("planner        seed  timeouts  median    p90      p99      max (ms)   [timeouts counted as 1000 ms]\n");
  for (auto [name, connect] : {std::pair{"RRT", false}, std::pair{"RRT-Connect", true}}) {
    std::vector<double> all;
    int all_to = 0;
    for (unsigned seed : {1u, 2u, 3u}) {
      roboplan::RRTOptions o;
      o.group_name = "arm", o.rrt_connect = connect, o.max_connection_distance = 1.0, o.max_planning_time = 1.0;
      o.max_nodes = 1000000, o.collision_check_step_size = 0.005;
      roboplan::RRT planner(scene, o);
      planner.setRngSeed(seed);
      std::vector<double> t;
      int to = 0;
      for (int k = 0; k < Q; ++k) {
        roboplan::JointConfiguration s, g;
        s.positions = queries[k].first, g.positions = queries[k].second;
        double t0 = now();
        bool ok = bool(planner.plan(s, g));
        double ms = 1e3 * (now() - t0);
        csv.row(name, seed, k, int(ok), ms);
        if (!ok) ++to, ms = 1000.0;  // censored at the budget
        t.push_back(ms);
      }
      all.insert(all.end(), t.begin(), t.end()), all_to += to;
      std::printf("%-13s  %4u  %8d  %6.2f  %7.2f  %7.2f  %8.1f\n", name, seed, to, median(t), percentile(t, 90), percentile(t, 99),
                  *std::max_element(t.begin(), t.end()));
    }
    std::printf("%-13s   all  %8d  %6.2f  %7.2f  %7.2f  %8.1f   mean %.2f\n", name, all_to, median(all), percentile(all, 90),
                percentile(all, 99), *std::max_element(all.begin(), all.end()), mean(all));
  }
  return 0;
}
