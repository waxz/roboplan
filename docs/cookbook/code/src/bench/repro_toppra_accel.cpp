// Minimal reproduction: roboplan TOPP-RA reports accelerations above the limit at a few samples, while the
// positions' second difference stays within it. Prints every offending sample with its context.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>
#include <roboplan_toppra/toppra.hpp>

using namespace mc;

int main(int argc, char** argv) {
  bool verbose = argc > 1;
  auto scene = ur5_scene(2, true);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  auto [alo, ahi] = scene->getAccelerationLimitVectors("arm").value();
  roboplan::RRTOptions o;
  o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 1.0, o.max_planning_time = 2.0,
  o.max_nodes = 100000, o.collision_check_step_size = 0.005;
  roboplan::RRT planner(scene, o);
  planner.setRngSeed(3);
  roboplan::PathShortcuttingOptions so;
  so.group_name = "arm", so.max_iters = 200, so.max_step_size = 0.005;
  roboplan::PathShortcutter sc(scene, so);
  roboplan::PathParameterizerTOPPRA tp(scene, "arm");
  const char* names[4] = {"Hermite", "Cubic", "Adaptive", "LinearBlend"};
  int paths = 0, total_samples = 0, spikes = 0;
  for (int k = 0; paths < 100 && k < 300; ++k) {
    roboplan::JointConfiguration s, g;
    s.positions = scene->randomCollisionFreePositions().value()(qi);
    g.positions = scene->randomCollisionFreePositions().value()(qi);
    auto p = planner.plan(s, g);
    if (!p) continue;
    auto p2 = sc.shortcut(*p).value();
    ++paths;
    for (int m = 0; m < 4; ++m) {
      roboplan::TOPPRAOptions to;
      to.dt = 0.01, to.mode = roboplan::SplineFittingMode(m), to.max_adaptive_step_size = 0.005;
      auto tr = tp.generate(p2, to);
      if (!tr) continue;
      size_t n = tr->times.size();
      total_samples += n;
      for (size_t i = 0; i < n; ++i) {
        double r = (tr->accelerations[i].cwiseAbs().array() / ahi.array()).maxCoeff();
        if (r <= 1.02) continue;
        ++spikes;
        double rfd = 0;
        if (i > 0 && i + 1 < n) {
          VectorXd a = (tr->positions[i + 1] - 2 * tr->positions[i] + tr->positions[i - 1]) / (to.dt * to.dt);
          rfd = (a.cwiseAbs().array() / ahi.array()).maxCoeff();
        }
        std::printf("path %3d %-11s waypoints %zu  sample %zu/%zu  t=%.4f (T=%.4f)  |a|/limit reported %.3f, from positions %.3f  |v| %.4f\n",
                    paths, names[m], p2.positions.size(), i, n, tr->times[i], tr->times.back(), r, rfd, tr->velocities[i].norm());
        if (verbose) {
          for (size_t j = (i > 2 ? i - 2 : 0); j < std::min(n, i + 3); ++j)
            std::printf("      t=%.4f a=[%s] v=[%s]\n", tr->times[j], fmt("%.2f %.2f %.2f", tr->accelerations[j][0], tr->accelerations[j][1], tr->accelerations[j][2]).c_str(),
                        fmt("%.3f %.3f %.3f", tr->velocities[j][0], tr->velocities[j][1], tr->velocities[j][2]).c_str());
        }
      }
    }
  }
  std::printf("%d paths, %d trajectory samples, %d samples with reported |a| > 1.02 x limit\n", paths, total_samples, spikes);
  return 0;
}
