// Benchmark: how roboplan's edge collision-check step decides whether planned paths pass through thin obstacles.
// UR5 with a shelf of thickness d (2, 4, 8 cm) and a pillar; RRT-Connect + shortcutting with the same check step;
// every returned path re-checked at 0.0005 rad against the true geometry. Last rows: planning against obstacles
// padded by p (shelf and pillar grown by p on every side), validated against the unpadded ones.
// Writes out/bench_edge_check.csv.
//   ./bench_edge_check [queries per cell = 100]
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>

using namespace mc;

std::shared_ptr<roboplan::Scene> scene_with_shelf(double thickness, double pad = 0) {
  auto scene = ur5_scene(0, false);
  for (auto r : {scene->addBoxGeometry("shelf", "universe", roboplan::Box(0.6 + 2 * pad, 1.2 + 2 * pad, thickness + 2 * pad),
                                       translation(0.55, 0.0, 0.35), Eigen::Vector4d(0.6, 0.4, 0.2, 1.0)),
                 scene->addBoxGeometry("pillar", "universe", roboplan::Box(0.08 + 2 * pad, 0.08 + 2 * pad, 1.2 + 2 * pad),
                                       translation(0.35, 0.35, 0.6),
                                       Eigen::Vector4d(0.3, 0.3, 0.3, 1.0), {"shelf"})})
    if (!r) throw std::runtime_error(r.error());
  return scene;
}

int main(int argc, char** argv) {
  const int Q = argc > 1 ? std::atoi(argv[1]) : 100;
  Csv csv("bench_edge_check.csv", "thickness_m,step_rad,pad_m,query,solved,invalid,plan_ms,shortcut_ms,length_rad");
  std::printf("thickness  step   pad     solved  invalid paths  (95%% CI)        plan+shortcut median / p95 (ms)\n");
  for (double d : {0.02, 0.04, 0.08}) {
    auto scene = scene_with_shelf(d);
    auto qi = scene->getJointGroupInfo("arm")->q_indices;
    scene->setRngSeed(17);
    std::vector<std::pair<VectorXd, VectorXd>> queries;  // the same queries for every step size
    while (int(queries.size()) < Q)
      queries.push_back({scene->randomCollisionFreePositions().value()(qi), scene->randomCollisionFreePositions().value()(qi)});
    auto dense_invalid = [&](const roboplan::JointPath& p) {
      for (size_t i = 0; i + 1 < p.positions.size(); ++i) {
        const VectorXd &a = p.positions[i], &b = p.positions[i + 1];
        int n = int((b - a).norm() / 5e-4) + 1;
        for (int k = 0; k <= n; ++k)
          if (scene->hasCollisions(scene->toFullJointPositions("arm", a + (b - a) * (double(k) / n)))) return true;
      }
      return false;
    };
    // queries must be valid for the padded scenes too: keep those whose endpoints are free with the largest padding
    auto padded_max = scene_with_shelf(d, 0.02);
    std::erase_if(queries, [&](auto& q) {
      return padded_max->hasCollisions(padded_max->toFullJointPositions("arm", q.first)) ||
             padded_max->hasCollisions(padded_max->toFullJointPositions("arm", q.second));
    });
    for (auto [step, pad] : std::vector<std::pair<double, double>>{{0.05, 0}, {0.02, 0}, {0.01, 0}, {0.005, 0}, {0.05, 0.01}, {0.05, 0.02}}) {
      auto plan_scene = pad > 0 ? scene_with_shelf(d, pad) : scene;
      roboplan::RRTOptions o;
      o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 1.0, o.max_planning_time = 2.0;
      o.max_nodes = 1000000, o.collision_check_step_size = step;
      roboplan::RRT planner(plan_scene, o);
      planner.setRngSeed(5);
      roboplan::PathShortcuttingOptions so;
      so.group_name = "arm", so.max_iters = 200, so.max_step_size = step;
      roboplan::PathShortcutter sc(plan_scene, so);
      int solved = 0, invalid = 0;
      std::vector<double> times;
      for (int k = 0; k < int(queries.size()); ++k) {
        roboplan::JointConfiguration s, g;
        s.positions = queries[k].first, g.positions = queries[k].second;
        double t0 = now();
        auto p = planner.plan(s, g);
        double t1 = now();
        if (!p) { csv.row(d, step, pad, k, 0, 0, 1e3 * (t1 - t0), 0, 0); continue; }
        auto p2 = sc.shortcut(*p).value();
        double t2 = now();
        bool bad = dense_invalid(p2);
        ++solved, invalid += bad, times.push_back(t2 - t0);
        csv.row(d, step, pad, k, 1, int(bad), 1e3 * (t1 - t0), 1e3 * (t2 - t1), sc.getPathLengths(p2).value().tail(1)[0]);
      }
      // Wilson 95 % interval for the invalid fraction
      double pf = solved ? double(invalid) / solved : 0, z = 1.96, nn = std::max(solved, 1);
      double c = (pf + z * z / (2 * nn)) / (1 + z * z / nn), h = z * std::sqrt(pf * (1 - pf) / nn + z * z / (4 * nn * nn)) / (1 + z * z / nn);
      std::printf("  %.2f m   %.3f  %.2f m   %3d/%zu   %3d (%5.1f %%)   [%4.1f, %4.1f] %%   %7.2f / %7.2f\n", d, step, pad, solved, queries.size(), invalid,
                  100 * pf, 100 * std::max(0.0, c - h), 100 * (c + h), 1e3 * median(times), 1e3 * percentile(times, 95));
    }
  }
  return 0;
}
