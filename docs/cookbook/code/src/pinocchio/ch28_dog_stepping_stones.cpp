// Chapter 28: a robot dog crosses a 50 cm gap on stepping stones (Unitree Go2, example-robot-data, 15-16 kg).
// A static crawl gait: footstep search over valid footholds within leg reach, a CoM shift into the support triangle
// before each step, swing trajectories that clear the stones, leg IK on the full model, and per-sample checks of
// stability margin, ZMP (cart-table), contact forces (friction cone) and joint torques against the motor limits.
// Baseline: the same gait with terrain-blind footholds.
#include <mc/erd.hpp>

#include <array>
#include <optional>

using namespace mc;
using Eigen::Vector3d;

namespace {

const std::array<std::string, 4> kLegs = {"FL", "FR", "RL", "RR"};
const std::array<int, 4> kCrawl = {2, 0, 3, 1};  // RL, FL, RR, FR: each lift leaves a triangle under the CoM
constexpr double kFootR = 0.023;                 // foot collision mesh: bottom 2.3 cm below the foot frame
constexpr double kMu = 0.6, kG = 9.81;

struct Stone { double x, y, half, h; };
struct Terrain {
  double gap0 = 0.40, gap1 = 0.90;  // no ground for gap0 < x < gap1
  std::vector<Stone> stones;
  // ground height if p is a foothold with at least `margin` to every edge
  std::optional<double> foothold(const Vector2d& p, double margin) const {
    if (p.x() <= gap0 - margin || p.x() >= gap1 + margin) return 0.0;
    for (auto& s : stones)
      if (std::abs(p.x() - s.x) <= s.half - margin && std::abs(p.y() - s.y) <= s.half - margin) return s.h;
    return std::nullopt;
  }
  // terrain height under p (no margin); -1 over the gap
  double height(const Vector2d& p) const {
    for (auto& s : stones)
      if (std::abs(p.x() - s.x) <= s.half && std::abs(p.y() - s.y) <= s.half) return s.h;
    return (p.x() <= gap0 || p.x() >= gap1) ? 0.0 : -1.0;
  }
};

struct Sample {
  Vector3d base;
  std::array<Vector3d, 4> feet;
  std::array<bool, 4> stance;
};

}  // namespace

int main() {
  header("model: Unitree Go2 (example-robot-data, from unitree_ros)");
  auto model = erd_floating("go2_description/urdf/go2.urdf", "Go2");
  pinocchio::Data data(model);
  double mass = total_mass(model);
  check("mass near Unitree's ~15 kg (within 10 %)", std::abs(mass - 15.0) / 15.0 < 0.1, fmt("%.2f kg", mass));
  std::array<pinocchio::FrameIndex, 4> foot_id;
  std::array<std::array<int, 3>, 4> qj, vj;
  for (int l = 0; l < 4; ++l) {
    foot_id[l] = model.getFrameId(kLegs[l] + "_foot");
    int k = 0;
    for (auto j : {"_hip_joint", "_thigh_joint", "_calf_joint"}) qj[l][k] = qidx(model, kLegs[l] + j), vj[l][k++] = vidx(model, kLegs[l] + j);
  }
  // standing pose: thigh 0.8, calf -1.5 rad; feet below the hips
  Eigen::VectorXd q = pinocchio::neutral(model);
  for (int l = 0; l < 4; ++l) q[qj[l][1]] = 0.8, q[qj[l][2]] = -1.5;
  pinocchio::framesForwardKinematics(model, data, q);
  std::array<Vector2d, 4> off;  // foot xy relative to the base
  for (int l = 0; l < 4; ++l) off[l] = data.oMf[foot_id[l]].translation().head<2>();
  const double h0 = -data.oMf[foot_id[0]].translation().z() + kFootR;  // base height above the ground
  Vector3d com_off = pinocchio::centerOfMass(model, data, q);
  std::printf("  standing: base %.3f m above the ground, feet at x = %+.3f / %+.3f m, y = +-%.3f m; CoM %+.4f m from the base\n",
              h0, off[0].x(), off[2].x(), off[0].y(), com_off.x());
  std::printf("  torque limits (URDF): hip/thigh %.1f N m, calf %.1f N m\n", model.effortLimit[vj[0][1]], model.effortLimit[vj[0][2]]);

  // terrain: a 50 cm gap with two rows of 8 cm stones, 0-4 cm high, irregular in x and y
  Terrain ter;
  Rng rng(5);
  for (int side : {+1, -1})
    for (int i = 0; i < 5; ++i)
      ter.stones.push_back({0.45 + 0.10 * i + rng.uniform(-0.015, 0.015), side * (0.142 + rng.uniform(-0.02, 0.02)), 0.04,
                            0.02 * rng.integer(3)});

  {
    Csv sc("dog_stones.csv", "x,y,half,h,gap0,gap1");
    for (auto& st : ter.stones) sc.row(st.x, st.y, st.half, st.h, ter.gap0, ter.gap1);
  }
  header("1. footstep plan: crawl RL, FL, RR, FR; 10 cm stride; footholds >= 2.5 cm inside a stone edge");
  const double stride = 0.10, margin_foot = 0.025, com_margin = 0.035;
  // kinematic reachability by leg IK on the model (level body at `base`): reached and >= 0.1 rad from every limit
  pinocchio::Data dk(model);
  auto reach_ok = [&](const Vector3d& base, int l, const Vector3d& foot) {
    Eigen::VectorXd qk = q;
    qk.head<3>() = base;
    for (int it = 0; it < 40; ++it) {
      pinocchio::framesForwardKinematics(model, dk, qk);
      Vector3d e = foot - dk.oMf[foot_id[l]].translation();
      if (e.norm() < 1e-5) break;
      pinocchio::computeJointJacobians(model, dk, qk);
      MatrixXd J = MatrixXd::Zero(6, model.nv);
      pinocchio::getFrameJacobian(model, dk, foot_id[l], pinocchio::LOCAL_WORLD_ALIGNED, J);
      Eigen::Matrix3d Jl;
      for (int k = 0; k < 3; ++k) Jl.col(k) = J.block<3, 1>(0, vj[l][k]);
      Vector3d dq = (Jl.transpose() * Jl + 1e-6 * Eigen::Matrix3d::Identity()).ldlt().solve(Jl.transpose() * e);
      for (int k = 0; k < 3; ++k)
        qk[qj[l][k]] = std::clamp(qk[qj[l][k]] + dq[k], model.lowerPositionLimit[qj[l][k]], model.upperPositionLimit[qj[l][k]]);
    }
    pinocchio::framesForwardKinematics(model, dk, qk);
    double lim = kInf;
    for (int k = 0; k < 3; ++k) lim = std::min({lim, qk[qj[l][k]] - model.lowerPositionLimit[qj[l][k]], model.upperPositionLimit[qj[l][k]] - qk[qj[l][k]]});
    // and the thigh-joint-to-foot distance at most 0.36 m: the calf stops at -0.84 rad, so the straightest leg is
    // 2 x 0.213 cos(0.42) = 0.389 m, and a foot near that is reachable only on a branch the tracking IK may not be on
    double len = (foot - dk.oMi[model.getJointId(kLegs[l] + "_thigh_joint")].translation()).norm();
    return (foot - dk.oMf[foot_id[l]].translation()).norm() < 1e-4 && lim > 0.1 && len < 0.36;
  };
  std::vector<Sample> traj;
  std::vector<int> phase_of;  // 0 = shift (4 feet), 1 = swing
  Sample cur;
  cur.base = Vector3d(0, 0, h0);
  for (int l = 0; l < 4; ++l) cur.feet[l] = Vector3d(off[l].x(), off[l].y(), kFootR), cur.stance[l] = true;
  const double dt = 0.01, T_shift = 0.6, T_swing = 0.4;
  int steps = 0, blind_bad = 0, on_stones = 0;
  Csv steps_csv("dog_steps.csv", "leg,x,y,z");
  for (int l = 0; l < 4; ++l) steps_csv.row(l, cur.feet[l].x(), cur.feet[l].y(), cur.feet[l].z() - kFootR);
  bool planned = true;
  for (int cycle = 0; cycle < 30 && cur.base.x() < 1.25; ++cycle) {
    for (int l : kCrawl) {
      Vector2d bxy = cur.base.head<2>();
      // nominal foothold: 3/4 stride ahead of the leg's standing position
      Vector2d nom = bxy + off[l] + Vector2d(0.75 * stride, 0);
      blind_bad += !ter.foothold(nom, margin_foot).has_value();
      std::optional<Vector3d> best;
      double bd = kInf;
      for (double dx = -0.16; dx <= 0.06 + 1e-9; dx += 0.01)
        for (double dy = -0.04; dy <= 0.04 + 1e-9; dy += 0.01) {
          Vector2d p = nom + Vector2d(dx, dy);
          auto h = ter.foothold(p, margin_foot);
          if (!h || p.x() < cur.feet[l].x() - 0.01) continue;
          // reachable now and after the body has moved one stride on (the foot stays put until its next step)
          Vector3d fp(p.x(), p.y(), *h + kFootR), b = cur.base;
          b.z() = h0 + *h;
          if (!reach_ok(b, l, fp) || !reach_ok(b + Vector3d(stride, 0, 0), l, fp)) continue;
          double d = (p - nom).norm();
          if (d < bd) bd = d, best = Vector3d(p.x(), p.y(), *h + kFootR);
        }
      if (!best) { planned = false; std::printf("  no foothold for %s at x = %.2f\n", kLegs[l].c_str(), nom.x()); break; }
      on_stones += best->x() > ter.gap0 && best->x() < ter.gap1;
      // shift: move the CoM into the triangle of the other three feet, shrunk by com_margin
      std::vector<Vector2d> tri;
      for (int k = 0; k < 4; ++k) if (k != l) tri.push_back(cur.feet[k].head<2>());
      Vector2d inc = (tri[0] + tri[1] + tri[2]) / 3.0;
      // the body follows the feet (it never outruns them): centre it over all four footholds after this step
      Vector2d mean_feet = 0.25 * (best->head<2>() - off[l]);
      for (int k = 0; k < 4; ++k) if (k != l) mean_feet += 0.25 * (cur.feet[k].head<2>() - off[k]);
      Vector2d target = mean_feet + com_off.head<2>();
      for (int it = 0; it < 200 && poly_margin(tri, target) < com_margin; ++it) target += 0.01 * (inc - target).normalized();
      Vector3d b0 = cur.base, b1 = cur.base;
      b1.head<2>() = target - com_off.head<2>();
      double hmean = 0;
      for (int k = 0; k < 4; ++k) hmean += (k == l ? best->z() : cur.feet[k].z()) / 4;
      b1.z() = h0 + hmean - kFootR;
      for (int k = 0; k < 4; ++k)
        if (k != l && !reach_ok(b1, k, cur.feet[k])) { planned = false; std::printf("  %s out of reach after the shift\n", kLegs[k].c_str()); }
      for (double t = dt; t <= T_shift + 1e-9; t += dt) {
        Sample s = cur;
        s.base = b0 + (b1 - b0) * minjerk(t / T_shift);
        traj.push_back(s), phase_of.push_back(0);
      }
      cur.base = b1;
      // swing: xy along a min-jerk blend, z over a bump clearing the highest terrain under the path by 4 cm
      Vector3d f0 = cur.feet[l], f1 = *best;
      double top = std::max(f0.z(), f1.z()) - kFootR;
      for (int k = 0; k <= 20; ++k) top = std::max(top, ter.height((f0 + (f1 - f0) * (k / 20.0)).head<2>()));
      double apex = top + 0.04 + kFootR;
      for (double t = dt; t <= T_swing + 1e-9; t += dt) {
        double u = t / T_swing, sxy = minjerk(u);
        Sample s = cur;
        s.stance[l] = false;
        s.feet[l].head<2>() = f0.head<2>() + (f1 - f0).head<2>() * sxy;
        // two min-jerk pieces: up to the apex, then down onto the foothold
        s.feet[l].z() = u < 0.5 ? f0.z() + (apex - f0.z()) * minjerk(2 * u) : apex + (f1.z() - apex) * minjerk(2 * u - 1);
        traj.push_back(s), phase_of.push_back(1);
      }
      cur.feet[l] = f1;
      ++steps;
      steps_csv.row(l, f1.x(), f1.y(), f1.z() - kFootR);
    }
    if (!planned) break;
  }
  check("a foothold was found for every step", planned);
  std::printf("  %d steps (%d on stones), base from x = 0 to %.2f m, %.1f s of walking\n", steps, on_stones, cur.base.x(), traj.size() * dt);
  std::printf("  terrain-blind footholds (the nominal 3/4-stride spot): %d of %d steps land in the gap or on an edge\n", blind_bad, steps);
  check("the robot crossed the gap (hind feet beyond it)", cur.feet[2].x() > ter.gap1 && cur.feet[3].x() > ter.gap1);
  check("terrain-blind stepping would fail", blind_bad > 0);

  header("2. leg IK on the full model (3 joints per leg, base pose given), at every 10 ms sample");
  double worst_err = 0, worst_lim = kInf;
  std::vector<Vector3d> com;
  std::vector<Eigen::VectorXd> qs;
  for (auto& s : traj) {
    q.head<3>() = s.base;
    q.segment<4>(3) << 0, 0, 0, 1;  // level body
    for (int it = 0; it < 30; ++it) {
      pinocchio::framesForwardKinematics(model, data, q);
      pinocchio::computeJointJacobians(model, data, q);
      double e_max = 0;
      for (int l = 0; l < 4; ++l) {
        Vector3d e = s.feet[l] - data.oMf[foot_id[l]].translation();
        e_max = std::max(e_max, e.norm());
        MatrixXd J = MatrixXd::Zero(6, model.nv);
        pinocchio::getFrameJacobian(model, data, foot_id[l], pinocchio::LOCAL_WORLD_ALIGNED, J);
        Eigen::Matrix3d Jl;
        for (int k = 0; k < 3; ++k) Jl.col(k) = J.block<3, 1>(0, vj[l][k]);
        Vector3d dq = (Jl.transpose() * Jl + 1e-8 * Eigen::Matrix3d::Identity()).ldlt().solve(Jl.transpose() * e);
        for (int k = 0; k < 3; ++k)
          q[qj[l][k]] = std::clamp(q[qj[l][k]] + dq[k], model.lowerPositionLimit[qj[l][k]], model.upperPositionLimit[qj[l][k]]);
      }
      if (e_max < 1e-6) break;
    }
    pinocchio::framesForwardKinematics(model, data, q);
    for (int l = 0; l < 4; ++l) {
      double el = (s.feet[l] - data.oMf[foot_id[l]].translation()).norm();
      worst_err = std::max(worst_err, el);
      for (int k = 0; k < 3; ++k)
        worst_lim = std::min({worst_lim, q[qj[l][k]] - model.lowerPositionLimit[qj[l][k]], model.upperPositionLimit[qj[l][k]] - q[qj[l][k]]});
    }
    com.push_back(pinocchio::centerOfMass(model, data, q));
    qs.push_back(q);
  }
  std::printf("  largest foot error %.3f mm; closest approach to a joint limit %.3f rad\n", 1e3 * worst_err, worst_lim);
  check("every foot target reached (< 0.5 mm)", worst_err < 5e-4);
  check("joints stay off their limits", worst_lim > 0.05);

  header("3. balance: static margin, ZMP (cart-table), contact forces and torques at every sample");
  double min_static = kInf, min_zmp = kInf, worst_fric = 0, min_fz = kInf, worst_tau = 0, worst_clear = kInf;
  std::array<double, 3> peak_tau = {0, 0, 0};
  std::vector<std::vector<Vector2d>> polys;
  std::vector<double> heights;
  Csv csv("dog_walk.csv", "t,com_x,com_y,zmp_x,zmp_y,margin_static,margin_zmp,phase");
  for (size_t i = 0; i < traj.size(); ++i) {
    auto& s = traj[i];
    std::vector<Vector2d> poly;
    double hz = 0;
    int ns = 0;
    for (int l = 0; l < 4; ++l)
      if (s.stance[l]) poly.push_back(s.feet[l].head<2>()), hz += s.feet[l].z() - kFootR, ++ns;
    hz /= ns;
    polys.push_back(poly), heights.push_back(com[i].z() - hz);
    Vector2d c = com[i].head<2>(), acc = Vector2d::Zero();
    if (i > 0 && i + 1 < traj.size()) acc = (com[i + 1] - 2 * com[i] + com[i - 1]).head<2>() / (dt * dt);
    Vector2d zmp = c - (com[i].z() - hz) / kG * acc;
    double ms = poly_margin(poly, c), mz = poly_margin(poly, zmp);
    min_static = std::min(min_static, ms), min_zmp = std::min(min_zmp, mz);
    csv.row(i * dt, c.x(), c.y(), zmp.x(), zmp.y(), ms, mz, phase_of[i]);
    // quasi-static contact forces: the stance feet carry gravity (minimum-norm solution of the 6 base equations)
    Eigen::VectorXd g = pinocchio::computeGeneralizedGravity(model, data, qs[i]);
    pinocchio::computeJointJacobians(model, data, qs[i]);
    pinocchio::framesForwardKinematics(model, data, qs[i]);
    MatrixXd Jc(3 * ns, model.nv);
    int r = 0;
    for (int l = 0; l < 4; ++l) {
      if (!s.stance[l]) continue;
      MatrixXd J = MatrixXd::Zero(6, model.nv);
      pinocchio::getFrameJacobian(model, data, foot_id[l], pinocchio::LOCAL_WORLD_ALIGNED, J);
      Jc.middleRows(3 * r++, 3) = J.topRows(3);
    }
    Eigen::VectorXd f = Jc.leftCols(6).transpose().completeOrthogonalDecomposition().solve(g.head(6));
    Eigen::VectorXd tau = g.tail(model.nv - 6) - Jc.rightCols(model.nv - 6).transpose() * f;
    for (int k = 0; k < ns; ++k) {
      min_fz = std::min(min_fz, f[3 * k + 2]);
      worst_fric = std::max(worst_fric, f.segment<2>(3 * k).norm() / std::max(f[3 * k + 2], 1e-9));
    }
    for (int l = 0; l < 4; ++l)
      for (int k = 0; k < 3; ++k) {
        double t = std::abs(tau[vj[l][k] - 6]);
        peak_tau[k] = std::max(peak_tau[k], t);
        worst_tau = std::max(worst_tau, t / model.effortLimit[vj[l][k]]);
      }
    for (int l = 0; l < 4; ++l)  // swing feet above the terrain under them (the gap counts as no obstacle)
      if (!s.stance[l]) worst_clear = std::min(worst_clear, s.feet[l].z() - kFootR - std::max(0.0, ter.height(s.feet[l].head<2>())));
  }
  std::printf("  smallest static margin %.1f cm, smallest ZMP margin %.1f cm (support polygon of the stance feet)\n", 100 * min_static, 100 * min_zmp);
  std::printf("  smallest vertical contact force %.1f N (weight %.1f N); largest |f_t|/f_z %.3f (mu = %.1f)\n", min_fz, mass * kG, worst_fric, kMu);
  std::printf("  peak torque: hip %.1f, thigh %.1f, calf %.1f N m (%.0f %% of a limit at worst)\n", peak_tau[0], peak_tau[1], peak_tau[2], 100 * worst_tau);
  std::printf("  lowest swing foot above the terrain under it: %.1f mm\n", 1e3 * worst_clear);
  // speeding the same motion up by k multiplies the CoM acceleration by k^2: the ZMP moves away from the CoM
  double fastest = 1;
  for (double k = 1.0; k <= 4.0 + 1e-9; k += 0.25) {
    double mz = kInf;
    for (size_t i = 1; i + 1 < com.size(); ++i) {
      Vector2d acc = (com[i + 1] - 2 * com[i] + com[i - 1]).head<2>() / (dt * dt) * k * k;
      mz = std::min(mz, poly_margin(polys[i], com[i].head<2>() - heights[i] / kG * acc));
    }
    if (mz > 0) fastest = k;
    if (std::fmod(k, 1.0) == 0) std::printf("  played %.0fx faster (%.1f s): smallest ZMP margin %+.1f cm\n", k, traj.size() * dt / k, 100 * mz);
  }
  std::printf("  the same crawl stays balanced up to %.2fx speed; faster needs a dynamic gait (chapter 21)\n", fastest);
  check("a static crawl has a speed limit set by the ZMP", fastest > 1 && fastest < 4);
  check("CoM stays >= 3 cm inside the support polygon", min_static >= 0.03 - 1e-3);
  check("ZMP stays inside the support polygon (the motion is slow enough)", min_zmp > 0);
  check("every stance foot pushes (f_z > 0) inside the friction cone", min_fz > 0 && worst_fric < kMu);
  check("torques within the motor limits", worst_tau < 1.0);
  check("swing feet clear the stones", worst_clear > -1e-9);
  return done();
}
