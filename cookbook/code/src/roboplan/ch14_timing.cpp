// Chapter 14: from path to trajectory. (a) Trapezoidal velocity profile in closed form. (b) Our own time-optimal
// path parameterisation (TOPP) by forward-backward integration in the (s, sdot^2) phase plane, on a curved path,
// against uniform time scaling. (c) roboplan's TOPP-RA on a UR5 RRT path, four spline modes.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan_rrt/rrt.hpp>
#include <roboplan_toppra/toppra.hpp>

using namespace mc;

int main() {
  header("(a) trapezoidal profile: distance D, limits v, a");
  {
    double D = 1.0, v = 1.0, a = 2.0;
    double T = D / v + v / a;  // cruise reached since D > v^2/a
    double D2 = 0.2, T2 = 2 * std::sqrt(D2 / a);  // triangular: never reaches v
    std::printf("  D=1.0 m, v=1.0 m/s, a=2.0 m/s^2: T = D/v + v/a = %.2f s; D=0.2 m: triangular, T = 2 sqrt(D/a) = %.2f s\n", T, T2);
    // integrate to check
    double x = 0, xd = 0, t = 0, dt = 1e-5;
    while (x < D - 1e-9 && t < 5) {
      double brake = xd * xd / (2 * a);
      double acc = (D - x <= brake) ? -a : (xd < v ? a : 0);
      xd = std::clamp(xd + acc * dt, 0.0, v), x += xd * dt, t += dt;
      if (xd == 0 && acc < 0) break;
    }
    check("bang-coast-bang reaches D at T", std::abs(t - T) < 2e-3, fmt("%.4f s", t));
  }

  header("(b) TOPP for a 2-joint path: a straight sweep with a wiggle in the middle; |qd| <= 2 rad/s, |qdd| <= 5 rad/s^2");
  const int N = 2000;
  const double ds = 1.0 / N, vmax = 2.0, amax = 5.0;
  // q(s) = (2 s, 2 s + 0.15 sin(8 pi s) exp(-((s - 0.5) / 0.08)^2)); derivatives by central differences
  auto qs = [](double s) { return Vector2d(2 * s, 2 * s + 0.15 * std::sin(8 * kPi * s) * std::exp(-std::pow((s - 0.5) / 0.08, 2))); };
  auto qp = [&](double s) { const double h = 1e-5; return Vector2d((qs(s + h) - qs(s - h)) / (2 * h)); };
  auto qpp = [&](double s) { const double h = 1e-4; return Vector2d((qs(s + h) - 2 * qs(s) + qs(s - h)) / (h * h)); };
  // joint acceleration = q'(s) u + q''(s) x with x = sdot^2, u = sddot. For a given x, each joint bounds u.
  auto ubounds = [&](double s, double x, double& ulo, double& uhi) {
    ulo = -kInf, uhi = kInf;
    Vector2d a = qp(s), b = qpp(s);
    for (int j = 0; j < 2; ++j) {
      if (std::abs(a[j]) < 1e-9) { if (std::abs(b[j] * x) > amax) ulo = kInf, uhi = -kInf; continue; }
      double l = (-amax - b[j] * x) / a[j], h = (amax - b[j] * x) / a[j];
      if (l > h) std::swap(l, h);
      ulo = std::max(ulo, l), uhi = std::min(uhi, h);
    }
  };
  std::vector<double> xmax(N + 1);  // velocity limit curve, also the curve where accelerations are feasible at all
  for (int i = 0; i <= N; ++i) {
    double s = i * ds;
    double xv = kInf;
    for (int j = 0; j < 2; ++j) xv = std::min(xv, std::pow(vmax / std::max(std::abs(qp(s)[j]), 1e-9), 2));
    double lo = 0, hi = xv;  // largest x with a non-empty u interval (bisection)
    for (int it = 0; it < 60; ++it) {
      double m = 0.5 * (lo + hi), ul, uh;
      ubounds(s, m, ul, uh);
      (ul <= uh ? lo : hi) = m;
    }
    xmax[i] = lo;
  }
  std::vector<double> x(N + 1, 0.0);
  x[N] = 0;  // start and end at rest
  for (int i = N; i > 0; --i) {  // backward pass: the most we can have at i-1 and still brake to x[i]
    double ul, uh;
    ubounds(i * ds, x[i], ul, uh);  // bounds at the known, feasible point (an earlier version used s_{i-1}: NaN)
    x[i - 1] = std::min(xmax[i - 1], x[i] - 2 * ds * ul);
  }
  std::vector<double> xf(N + 1, 0.0);
  for (int i = 0; i < N; ++i) {  // forward pass: accelerate as hard as possible within the backward bound
    double ul, uh;
    ubounds(i * ds, xf[i], ul, uh);
    xf[i + 1] = std::min(x[i + 1], std::max(0.0, xf[i] + 2 * ds * uh));
  }
  double T = 0, worst_v = 0, worst_a = 0;
  Csv csv("topp.csv", "s,sdot,sdot_max");
  for (int i = 0; i < N; ++i) {
    T += 2 * ds / (std::sqrt(xf[i]) + std::sqrt(xf[i + 1]) + 1e-15);
    double s = i * ds, u = (xf[i + 1] - xf[i]) / (2 * ds);
    worst_v = std::max(worst_v, (qp(s) * std::sqrt(xf[i])).cwiseAbs().maxCoeff() / vmax);
    if (i > 0) worst_a = std::max(worst_a, (qp(s) * u + qpp(s) * xf[i]).cwiseAbs().maxCoeff() / amax);
    csv.row(s, std::sqrt(xf[i]), std::sqrt(xmax[i]));
  }
  // uniform scaling: constant sdot = c with trapezoidal ramps would need s-dependent limits; the simplest safe
  // baseline is the constant speed allowed everywhere (min of the limit curve), ramps ignored
  double c = std::sqrt(*std::min_element(xmax.begin() + 1, xmax.end() - 1));
  std::printf("  time-optimal: %.3f s (peak |qd|/vmax %.3f, peak |qdd|/amax %.3f)\n", T, worst_v, worst_a);
  std::printf("  one constant path speed that is safe everywhere: %.3f s (without its start/stop ramps)\n", 1.0 / c);
  check("TOPP respects the velocity limit", worst_v < 1.0 + 1e-6);
  check("TOPP respects the acceleration limit (within 2 % discretisation error)", worst_a < 1.02);
  check("TOPP is much faster than one uniform speed", T < 0.7 / c, fmt("%.0f %% of it", 100 * T * c));

  header("(c) roboplan TOPP-RA on shortcut UR5 RRT-Connect paths (thin shelf + pillar), four spline modes");
  auto scene = ur5_scene(2, true);
  auto qi = scene->getJointGroupInfo("arm")->q_indices;
  auto [vlo, vhi] = scene->getVelocityLimitVectors("arm").value();
  auto [alo, ahi] = scene->getAccelerationLimitVectors("arm").value();
  std::printf("  limits |v| <= %.2f rad/s, |a| <= %.1f rad/s^2 (first joint)\n", vhi[0], ahi[0]);
  // a straight joint-space segment checked at 0.001 rad: our reference for "really collision-free"
  auto seg_collides = [&](const VectorXd& a, const VectorXd& b) {
    int n = int((b - a).norm() / 1e-3) + 1;
    for (int k = 0; k <= n; ++k)
      if (scene->hasCollisions(scene->toFullJointPositions("arm", a + (b - a) * (double(k) / n)))) return true;
    return false;
  };
  struct M { const char* name; roboplan::SplineFittingMode m; };
  std::vector<M> modes = {{"Hermite", roboplan::SplineFittingMode::Hermite}, {"Cubic", roboplan::SplineFittingMode::Cubic},
                          {"Adaptive", roboplan::SplineFittingMode::Adaptive}, {"LinearBlend", roboplan::SplineFittingMode::LinearBlend}};
  std::vector<int> bad_traj;
  std::vector<double> hermite_T, blend_T, cubic_T;
  for (double step : {0.05, 0.005}) {  // roboplan's default check step, and a fine one
    roboplan::RRTOptions o;
    o.group_name = "arm", o.rrt_connect = true, o.max_connection_distance = 1.0, o.max_planning_time = 2.0;
    o.max_nodes = 100000, o.collision_check_step_size = step;
    roboplan::RRT planner(scene, o);
    planner.setRngSeed(3);
    scene->setRngSeed(2);
    roboplan::PathShortcuttingOptions so;
    so.group_name = "arm", so.max_iters = 200, so.max_step_size = step;
    roboplan::PathShortcutter sc(scene, so);
    roboplan::PathParameterizerTOPPRA tp(scene, "arm");
    int paths = 0, bad_paths = 0, bad = 0, spikes = 0;
    double worst_v = 0, worst_afd = 0, worst_arep = 0;
    for (int k = 0; paths < 20 && k < 60; ++k) {
      roboplan::JointConfiguration s, g;
      s.positions = scene->randomCollisionFreePositions().value()(qi);
      g.positions = scene->randomCollisionFreePositions().value()(qi);
      auto p = planner.plan(s, g);
      if (!p) continue;
      auto p2 = sc.shortcut(*p).value();
      if (p2.positions.size() < 3) continue;  // want at least one corner
      ++paths;
      for (size_t i = 0; i + 1 < p2.positions.size(); ++i)
        if (seg_collides(p2.positions[i], p2.positions[i + 1])) { ++bad_paths; break; }
      for (auto& md : modes) {
        roboplan::TOPPRAOptions to;
        to.dt = 0.01, to.mode = md.m, to.max_adaptive_step_size = step;
        auto tr = tp.generate(p2, to);
        if (!tr) continue;
        if (step < 0.01) (md.m == roboplan::SplineFittingMode::Hermite ? hermite_T : md.m == roboplan::SplineFittingMode::Cubic ? cubic_T : md.m == roboplan::SplineFittingMode::LinearBlend ? blend_T : hermite_T).push_back(tr->times.back());
        bool hit = false;
        for (size_t i = 0; i < tr->times.size(); ++i) {
          worst_v = std::max(worst_v, (tr->velocities[i].cwiseAbs().array() / vhi.array()).maxCoeff());
          double ar = (tr->accelerations[i].cwiseAbs().array() / ahi.array()).maxCoeff();
          worst_arep = std::max(worst_arep, ar), spikes += ar > 1.02;
          if (i > 0 && i + 1 < tr->times.size()) {  // acceleration the positions actually have
            VectorXd a = (tr->positions[i + 1] - 2 * tr->positions[i] + tr->positions[i - 1]) / (to.dt * to.dt);
            worst_afd = std::max(worst_afd, (a.cwiseAbs().array() / ahi.array()).maxCoeff());
          }
          if (!hit && i + 1 < tr->times.size()) hit = seg_collides(tr->positions[i], tr->positions[i + 1]);
        }
        bad += hit;
      }
    }
    bad_traj.push_back(bad);
    std::printf("  check step %.3f rad: %d paths; shortcut paths colliding at 0.001 rad: %d; trajectories colliding: %d of %d\n",
                step, paths, bad_paths, bad, 4 * paths);
    std::printf("    peak |v|/limit %.3f; peak |a|/limit from positions %.3f, as reported %.3f (%d samples above 1.02)\n",
                worst_v, worst_afd, worst_arep, spikes);
    check(fmt("velocity and position-derived acceleration within limits (step %.3f)", step), worst_v < 1.02 && worst_afd < 1.05);
  }
  std::printf("  durations (fine step): Hermite %.2f s, Cubic %.2f s, LinearBlend %.2f s (medians)\n", median(hermite_T), median(cubic_T), median(blend_T));
  check("not stopping at every waypoint is faster", median(cubic_T) < median(hermite_T) && median(blend_T) < median(hermite_T));
  check("with the default 0.05 rad check step some trajectories pass through the 4 cm shelf", bad_traj[0] > 0);
  check("a 0.005 rad check step removes those", bad_traj[1] < bad_traj[0]);
  return done();
}
