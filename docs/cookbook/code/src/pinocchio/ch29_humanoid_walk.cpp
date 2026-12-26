// Chapter 29: humanoid walking, planned end to end on the Unitree G1 (29 DoF, example-robot-data).
// (1) Footstep planning by A* over a lattice of step actions, around an obstacle; (2) ZMP preview control (LIPM) in
// x and y; (3) swing-foot trajectories; (4) whole-body IK (feet, CoM, pelvis, torso, posture) at every 10 ms;
// (5) checks on the full model: the multibody ZMP from the centroidal momentum against the LIPM's, the stance-foot
// centre of pressure from inverse dynamics with contacts, and joint torques against the motor limits.
#include <mc/erd.hpp>
#include <mc/preview.hpp>

#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/spatial/explog.hpp>

#include <map>
#include <optional>
#include <queue>

using namespace mc;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace {

constexpr double kG = 9.81;
// G1 sole (ankle_roll_link frame): four contact spheres r = 5 mm at x = -0.05 / 0.12, y = +-0.025 / +-0.03, z = -0.03
constexpr double kSoleZ = 0.035, kSoleX0 = -0.05, kSoleX1 = 0.12, kSoleY = 0.025;
constexpr double kWidth = 0.237;  // nominal distance between the feet (standing pose)

struct Pose2 { double x, y, th; };
Pose2 compose(const Pose2& a, double dx, double dy, double dth) {
  return {a.x + std::cos(a.th) * dx - std::sin(a.th) * dy, a.y + std::sin(a.th) * dx + std::cos(a.th) * dy, wrap(a.th + dth)};
}
// sole rectangle corners in the world (foot pose = ankle frame projected on the ground), optionally inflated
std::vector<Vector2d> sole(const Pose2& f, double infl = 0) {
  std::vector<Vector2d> c;
  for (auto [x, y] : std::vector<std::pair<double, double>>{{kSoleX0 - infl, -kSoleY - infl}, {kSoleX1 + infl, -kSoleY - infl},
                                                            {kSoleX1 + infl, kSoleY + infl}, {kSoleX0 - infl, kSoleY + infl}})
    c.push_back({f.x + std::cos(f.th) * x - std::sin(f.th) * y, f.y + std::sin(f.th) * x + std::cos(f.th) * y});
  return c;
}
std::vector<Vector2d> hull(std::vector<Vector2d> p) {  // Andrew's monotone chain
  std::sort(p.begin(), p.end(), [](auto& a, auto& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
  std::vector<Vector2d> h(2 * p.size());
  size_t k = 0;
  for (size_t i = 0; i < p.size(); ++i) { while (k >= 2 && cross2(h[k - 2], h[k - 1], p[i]) <= 0) --k; h[k++] = p[i]; }
  for (size_t i = p.size() - 1, t = k + 1; i-- > 0;) { while (k >= t && cross2(h[k - 2], h[k - 1], p[i]) <= 0) --k; h[k++] = p[i]; }
  h.resize(k - 1);
  return h;
}

struct Box2 { double x0, x1, y0, y1; bool inside(const Vector2d& p) const { return p.x() > x0 && p.x() < x1 && p.y() > y0 && p.y() < y1; } };
bool foot_hits(const Pose2& f, const Box2& b, double infl) {
  auto c = sole(f, infl);
  for (int i = 0; i <= 4; ++i)
    for (int j = 0; j <= 2; ++j) {  // a 5 x 3 grid over the (inflated) sole
      Vector2d p = c[0] + (c[1] - c[0]) * (i / 4.0) + (c[3] - c[0]) * (j / 2.0);
      if (b.inside(p)) return true;
    }
  return false;
}

// ---- footstep A*: state = the stance foot (pose, side); actions place the other foot in the stance foot's frame
struct Step { Pose2 foot; int side; };  // side +1 left, -1 right
std::optional<std::vector<Step>> plan_footsteps(const Step& start_stance, const Step& start_swing, const Vector2d& goal,
                                                const Box2& obstacle, int* expanded) {
  struct Node { Step st; double g; int parent; };
  std::vector<Node> nodes{{start_stance, 0, -1}};
  auto mid = [](const Step& a, const Step& b) { return Vector2d(0.5 * (a.foot.x + b.foot.x), 0.5 * (a.foot.y + b.foot.y)); };
  auto key = [](const Step& s) { return std::make_tuple(std::lround(s.foot.x / 0.02), std::lround(s.foot.y / 0.02), std::lround(s.foot.th / 0.13), s.side); };
  std::map<decltype(key(start_stance)), double> best;
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<>> open;
  open.push({(goal - mid(start_stance, start_swing)).norm() / 0.2, 0});
  std::vector<double> dxs = {-0.05, 0.0, 0.05, 0.10, 0.15, 0.20}, dys = {0.0, 0.04}, dths = {-0.26, 0.0, 0.26};
  *expanded = 0;
  while (!open.empty() && *expanded < 200000) {
    auto [f, i] = open.top();
    open.pop();
    Node n = nodes[i];
    ++*expanded;
    for (double dx : dxs)
      for (double dy : dys)
        for (double dth : dths) {
          int side = -n.st.side;  // the new foot is on the other side
          // the lateral offset is never below the nominal width, so the feet cannot cross; 3 cm clearance to the box
          Pose2 p = compose(n.st.foot, dx, side * (kWidth + dy), dth);
          if (foot_hits(p, obstacle, 0.03)) continue;
          Step s{p, side};
          double g = n.g + 1.0 + 0.3 * std::abs(dth) + 0.5 * dy;
          auto k = key(s);
          if (best.count(k) && best[k] <= g) continue;
          best[k] = g;
          nodes.push_back({s, g, i});
          int id = int(nodes.size()) - 1;
          if ((mid(n.st, s) - goal).norm() < 0.08) {
            std::vector<Step> out;
            for (int j = id; j >= 0; j = nodes[j].parent) out.push_back(nodes[j].st);
            std::reverse(out.begin(), out.end());
            return out;
          }
          open.push({g + (goal - mid(n.st, s)).norm() / 0.2, id});
        }
  }
  return std::nullopt;
}

}  // namespace

int main() {
  header("model: Unitree G1, 29 DoF (example-robot-data, from unitree_ros)");
  auto model = erd_floating("g1_description/urdf/g1_29dof_rev_1_0.urdf", "G1");
  pinocchio::Data data(model);
  const double mass = total_mass(model);
  check("mass near Unitree's ~35 kg (within 10 %)", std::abs(mass - 35.0) / 35.0 < 0.1, fmt("%.2f kg", mass));
  const auto fL = model.getFrameId("left_ankle_roll_link"), fR = model.getFrameId("right_ankle_roll_link");
  const auto fPelvis = model.getFrameId("pelvis"), fTorso = model.getFrameId("torso_link");
  // standing posture: knees bent 0.6 rad, arms slightly down; base raised so the soles touch z = 0
  Eigen::VectorXd q = pinocchio::neutral(model);
  auto set = [&](Eigen::VectorXd& qq, const std::string& j, double v) { qq[qidx(model, j)] = v; };
  for (std::string s : {"left", "right"}) {
    set(q, s + "_hip_pitch_joint", -0.3), set(q, s + "_knee_joint", 0.6), set(q, s + "_ankle_pitch_joint", -0.3);
    set(q, s + "_shoulder_roll_joint", s == "left" ? 0.25 : -0.25), set(q, s + "_elbow_joint", 0.9);
  }
  pinocchio::framesForwardKinematics(model, data, q);
  q[2] -= data.oMf[fL].translation().z() - kSoleZ;
  const Eigen::VectorXd q_nom = q;
  Vector3d com0 = pinocchio::centerOfMass(model, data, q);
  pinocchio::framesForwardKinematics(model, data, q);
  const Vector3d footL0 = data.oMf[fL].translation(), footR0 = data.oMf[fR].translation();
  const double zc = com0.z();
  std::printf("  standing: CoM %.3f m above the ground, %.3f m ahead of the ankles; feet %.3f m apart\n", zc,
              com0.x() - footL0.x(), footL0.y() - footR0.y());
  std::printf("  sole %.0f x %.0f mm (contact spheres); torque limits: knee %.0f, hip pitch %.0f, ankle %.0f N m\n",
              1e3 * (kSoleX1 - kSoleX0), 2e3 * kSoleY, model.effortLimit[vidx(model, "left_knee_joint")],
              model.effortLimit[vidx(model, "left_hip_pitch_joint")], model.effortLimit[vidx(model, "left_ankle_pitch_joint")]);

  header("1. footstep plan: A* over step actions (dx -5..20 cm, widen 0/4 cm, turn 0/+-15 deg) around a box");
  const Box2 obstacle{0.55, 0.95, -0.40, 0.12};
  const Vector2d goal(1.6, 0.0);
  Step stanceR{{footR0.x(), footR0.y(), 0}, -1}, swingL{{footL0.x(), footL0.y(), 0}, +1};
  int expanded = 0;
  double t0 = now();
  auto steps = plan_footsteps(stanceR, swingL, goal, obstacle, &expanded);
  check("footstep plan found", steps.has_value());
  // the walk: start standing on both feet; then each planned step places one foot; end with the feet side by side
  std::vector<Step> seq{swingL};
  for (auto& s : *steps) seq.push_back(s);
  {
    Step last = seq.back();
    seq.push_back({compose(last.foot, 0, -last.side * kWidth, 0), -last.side});  // square up
  }
  bool clear = true;
  for (auto& s : seq) clear &= !foot_hits(s.foot, obstacle, 0.0);
  std::printf("  %zu steps, %d nodes expanded, %.1f ms; final midpoint (%.2f, %.2f)\n", seq.size() - 2, expanded, 1e3 * (now() - t0),
              0.5 * (seq.end()[-1].foot.x + seq.end()[-2].foot.x), 0.5 * (seq.end()[-1].foot.y + seq.end()[-2].foot.y));
  check("no foot on the obstacle", clear);
  Csv fcsv("humanoid_steps.csv", "i,side,x,y,th");
  fcsv.row(-1, -1, stanceR.foot.x, stanceR.foot.y, 0.0);
  for (size_t i = 0; i < seq.size(); ++i) fcsv.row(i, seq[i].side, seq[i].foot.x, seq[i].foot.y, seq[i].foot.th);

  const double dt = 0.01, T_ss = 0.6, T_ds = 0.2, T_start = 1.5, T_end = 1.5;
  const int NL = 160;
  // timeline: double support (start) -> [single support on stance, double support onto the new foot] per step
  // feet[k]: the latest pose of each foot; stance changes at every step
  Pose2 cur_foot[2] = {stanceR.foot, swingL.foot};  // index 0 right, 1 left
  auto sidx = [](int side) { return side > 0 ? 1 : 0; };
  auto sole_c = [](const Pose2& f) { return Vector2d(compose(f, 0.5 * (kSoleX0 + kSoleX1), 0, 0).x, compose(f, 0.5 * (kSoleX0 + kSoleX1), 0, 0).y); };
  struct Phase { double T; int swing; Pose2 from, to; };  // swing = -1: double support
  std::vector<Phase> phases{{T_start, -1, {}, {}}};
  // the first planned "step" (seq[0]) is the initial left foot (already placed): skip it
  for (size_t i = 1; i < seq.size(); ++i) {
    int s = sidx(seq[i].side);
    phases.push_back({T_ss, s, cur_foot[s], seq[i].foot});
    cur_foot[s] = seq[i].foot;
    phases.push_back({T_ds, -1, {}, {}});
  }
  phases.back().T = T_end;
  // sample the timeline
  struct Sample { Pose2 foot[2]; bool contact[2]; Vector2d zref; double lift[2]; };
  std::vector<Sample> S;
  Pose2 f[2] = {stanceR.foot, swingL.foot};
  Vector2d z_prev = 0.5 * (sole_c(f[0]) + sole_c(f[1]));
  for (size_t pi = 0; pi < phases.size(); ++pi) {
    auto& ph = phases[pi];
    int n = int(std::lround(ph.T / dt));
    // ZMP target of a double support phase: the foot that will be stance next (or the middle at the end)
    Vector2d z_next = Vector2d::Zero();
    if (ph.swing < 0) {
      if (pi + 1 < phases.size()) z_next = sole_c(f[1 - phases[pi + 1].swing]);
      else z_next = 0.5 * (sole_c(f[0]) + sole_c(f[1]));
    }
    for (int k = 1; k <= n; ++k) {
      Sample s;
      double u = double(k) / n;
      for (int j = 0; j < 2; ++j) s.foot[j] = f[j], s.contact[j] = true, s.lift[j] = 0;
      if (ph.swing >= 0) {
        int j = ph.swing;
        double m = minjerk(u);
        s.foot[j] = {ph.from.x + (ph.to.x - ph.from.x) * m, ph.from.y + (ph.to.y - ph.from.y) * m, ph.from.th + wrap(ph.to.th - ph.from.th) * m};
        s.contact[j] = false;
        s.lift[j] = 0.06 * (u < 0.5 ? minjerk(2 * u) : 1 - minjerk(2 * u - 1));
        s.zref = sole_c(f[1 - j]);
      } else {
        // first 0.5 s of the start stays in the middle; then the ZMP moves to the next stance foot (linearly)
        double ramp = pi == 0 ? std::clamp((k * dt - 0.5) / (ph.T - 0.5), 0.0, 1.0) : u;
        s.zref = z_prev + (z_next - z_prev) * ramp;
      }
      S.push_back(s);
    }
    if (ph.swing >= 0) f[ph.swing] = ph.to;
    z_prev = S.back().zref;
  }
  const int N = int(S.size());
  std::vector<double> prx(N + NL), pry(N + NL), ex(N, 0.0), ey(N, 0.0);
  PreviewController pc(zc, dt, NL);
  auto support = [&](const Sample& s) {
    std::vector<Vector2d> pts;
    for (int j = 0; j < 2; ++j)
      if (s.contact[j]) for (auto& c : sole(s.foot[j])) pts.push_back(c);
    return hull(pts);
  };
  const int nv = model.nv;
  auto foot_target = [&](const Pose2& p, double lift) {
    return pinocchio::SE3(Eigen::AngleAxisd(p.th, Vector3d::UnitZ()).toRotationMatrix(), Vector3d(p.x, p.y, kSoleZ + lift));
  };
  const Vector2d c_start = 0.5 * (sole_c(stanceR.foot) + sole_c(swingL.foot));
  // Two-stage preview control (Kajita et al. 2003): plan with the LIPM, run the full model, measure how far its ZMP is
  // from the LIPM's, subtract that error from the reference, and plan again.
  const int passes = 3;
  for (int pass = 0; pass < passes; ++pass) {
    const bool last = pass == passes - 1;
    if (pass == 0) header("2. ZMP preview control (LIPM, zc from the model) on the footstep timing");
    else header(fmt("pass %d: preview control on the reference corrected by the full model's ZMP error", pass + 1));
    for (int k = 0; k < N + NL; ++k) {
      int i = std::min(k, N - 1);
      prx[k] = S[i].zref.x() - ex[i], pry[k] = S[i].zref.y() - ey[i];
    }
    auto cx = pc.run(prx, N, c_start.x());
    auto cy = pc.run(pry, N, c_start.y());
    if (pass == 0) {
      double lipm_margin = kInf;
      for (int k = 0; k < N; ++k) lipm_margin = std::min(lipm_margin, poly_margin(support(S[k]), Vector2d(pc.zmp(cx[k]), pc.zmp(cy[k]))));
      std::printf("  %d samples (%.1f s), preview 1.6 s; LIPM ZMP margin to the support polygon: %.1f mm at worst\n", N, N * dt, 1e3 * lipm_margin);
      check("LIPM ZMP stays on the feet", lipm_margin > 0);
      header("3. whole-body IK at every sample: feet 6D, CoM xy (height soft), pelvis and torso upright, posture");
    }
    std::vector<Eigen::VectorXd> qs;
    double worst_foot = 0, worst_com = 0, com_dz = 0, worst_lim = kInf;
    q = q_nom;
    for (int k = 0; k < N; ++k) {
      auto& s = S[k];
      pinocchio::SE3 TL = foot_target(s.foot[1], s.lift[1]), TR = foot_target(s.foot[0], s.lift[0]);
      Vector3d c_ref(cx[k][0], cy[k][0], zc);
      double yaw = s.foot[0].th + 0.5 * wrap(s.foot[1].th - s.foot[0].th);
      Matrix3d R_up = Eigen::AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
      for (int it = 0; it < 40; ++it) {
        pinocchio::computeJointJacobians(model, data, q);
        pinocchio::updateFramePlacements(model, data);
        MatrixXd Jc = pinocchio::jacobianCenterOfMass(model, data, q, false);
        std::vector<std::pair<MatrixXd, Eigen::VectorXd>> rows;
        std::vector<double> wts;
        for (auto [fid, T] : {std::pair{fL, TL}, std::pair{fR, TR}}) {
          MatrixXd J = MatrixXd::Zero(6, nv);
          pinocchio::getFrameJacobian(model, data, fid, pinocchio::LOCAL, J);
          rows.push_back({J, pinocchio::log6(data.oMf[fid].actInv(T)).toVector()}), wts.push_back(1000);
        }
        // the CoM's xy is the plan; its height is only a preference (the legs cannot keep it exactly on long steps)
        rows.push_back({Jc.topRows(2), (c_ref - data.com[0]).head<2>()}), wts.push_back(300);
        rows.push_back({Jc.bottomRows(1), (c_ref - data.com[0]).tail<1>()}), wts.push_back(1);
        for (auto fid : {fPelvis, fTorso}) {
          MatrixXd J = MatrixXd::Zero(6, nv);
          pinocchio::getFrameJacobian(model, data, fid, pinocchio::LOCAL, J);
          rows.push_back({J.bottomRows(3), pinocchio::log3(data.oMf[fid].rotation().transpose() * R_up)}), wts.push_back(3);
        }
        MatrixXd Jp = MatrixXd::Zero(nv - 6, nv);
        Jp.rightCols(nv - 6).setIdentity();
        rows.push_back({Jp, q_nom.tail(nv - 6) - q.tail(nv - 6)}), wts.push_back(0.03);
        MatrixXd H = 1e-6 * MatrixXd::Identity(nv, nv);
        Eigen::VectorXd gr = Eigen::VectorXd::Zero(nv);
        double emax = 0;
        for (size_t r = 0; r < rows.size(); ++r) {
          H += wts[r] * rows[r].first.transpose() * rows[r].first;
          gr += wts[r] * rows[r].first.transpose() * rows[r].second;
          if (r < 3) emax = std::max(emax, rows[r].second.norm());
        }
        q = pinocchio::integrate(model, q, H.ldlt().solve(gr));
        for (int i = 7; i < model.nq; ++i) q[i] = std::clamp(q[i], model.lowerPositionLimit[i], model.upperPositionLimit[i]);
        if (emax < 1e-8) break;
      }
      pinocchio::framesForwardKinematics(model, data, q);
      Vector3d c = pinocchio::centerOfMass(model, data, q);
      worst_foot = std::max({worst_foot, pinocchio::log6(data.oMf[fL].actInv(TL)).toVector().norm(),
                             pinocchio::log6(data.oMf[fR].actInv(TR)).toVector().norm()});
      worst_com = std::max(worst_com, (c - c_ref).head<2>().norm()), com_dz = std::max(com_dz, std::abs(c.z() - zc));
      for (int i = 7; i < model.nq; ++i) worst_lim = std::min({worst_lim, q[i] - model.lowerPositionLimit[i], model.upperPositionLimit[i] - q[i]});
      qs.push_back(q);
    }
    if (pass == 0 || last) {
      std::printf("  worst foot pose error %.1e, CoM xy error %.3f mm, CoM height varies by %.1f mm, closest joint limit %.3f rad\n",
                  worst_foot, 1e3 * worst_com, 1e3 * com_dz, worst_lim);
    }
    if (last) {
      check("feet on their targets (< 0.5 mm / 0.5 mrad)", worst_foot < 5e-4);
      check("CoM xy on the plan (< 0.5 mm)", worst_com < 5e-4);
      check("no joint at a limit", worst_lim > 1e-3);
      header("4. the full model: multibody ZMP, stance-foot CoP, joint torques (inverse dynamics with contacts)");
    }
    // velocities and accelerations of the IK solution; ZMP from the rate of change of the centroidal momentum
    std::vector<Eigen::VectorXd> vs(N, Eigen::VectorXd::Zero(nv)), as(N, Eigen::VectorXd::Zero(nv));
    for (int k = 1; k + 1 < N; ++k) {
      vs[k] = pinocchio::difference(model, qs[k - 1], qs[k + 1]) / (2 * dt);
      as[k] = (pinocchio::difference(model, qs[k], qs[k + 1]) - pinocchio::difference(model, qs[k - 1], qs[k])) / (dt * dt);
    }
    double max_dev = 0, se_ref = 0, se_lipm = 0, mb_margin = kInf, cop_err = 0, worst_tau = 0, min_fz = kInf;
    std::string worst_joint;
    std::map<std::string, double> peak;
    Csv zcsv(fmt("humanoid_zmp_pass%d.csv", pass + 1), "t,zref_x,zref_y,lipm_x,lipm_y,mb_x,mb_y,com_x,com_y,margin_mb");
    for (int k = 1; k + 1 < N; ++k) {
      pinocchio::computeCentroidalMomentumTimeVariation(model, data, qs[k], vs[k], as[k]);
      Vector3d c = data.com[0], F = data.dhg.linear(), Ld = data.dhg.angular();  // dhg: about the CoM, world axes
      double Fz = F.z() + mass * kG;
      Vector2d mb(c.x() - (c.z() * F.x() + Ld.y()) / Fz, c.y() - (c.z() * F.y() - Ld.x()) / Fz);
      Vector2d lp(pc.zmp(cx[k]), pc.zmp(cy[k]));
      ex[k] += mb.x() - S[k].zref.x(), ey[k] += mb.y() - S[k].zref.y();  // accumulate the correction for the next pass
      double m = poly_margin(support(S[k]), mb);
      max_dev = std::max(max_dev, (mb - lp).norm()), mb_margin = std::min(mb_margin, m);
      se_ref += (mb - S[k].zref).squaredNorm(), se_lipm += (lp - S[k].zref).squaredNorm();
      zcsv.row(k * dt, S[k].zref.x(), S[k].zref.y(), lp.x(), lp.y(), mb.x(), mb.y(), c.x(), c.y(), m);
      // contact wrenches from the 6 base rows of the equations of motion: tau_base = J_c,base^T w (stance feet, LOCAL)
      Eigen::VectorXd tau_all = pinocchio::rnea(model, data, qs[k], vs[k], as[k]);
      pinocchio::computeJointJacobians(model, data, qs[k]);
      pinocchio::updateFramePlacements(model, data);
      std::vector<pinocchio::FrameIndex> st;
      if (S[k].contact[1]) st.push_back(fL);
      if (S[k].contact[0]) st.push_back(fR);
      MatrixXd Jcon(6 * st.size(), nv);
      for (size_t i = 0; i < st.size(); ++i) {
        MatrixXd J = MatrixXd::Zero(6, nv);
        pinocchio::getFrameJacobian(model, data, st[i], pinocchio::LOCAL, J);
        Jcon.middleRows(6 * i, 6) = J;
      }
      // (double support: the minimum-norm split; a real controller would choose it with a QP, chapter 21)
      Eigen::VectorXd w = Jcon.leftCols(6).transpose().completeOrthogonalDecomposition().solve(tau_all.head(6));
      Eigen::VectorXd tau = tau_all.tail(nv - 6) - Jcon.rightCols(nv - 6).transpose() * w;
      for (size_t i = 0; i < st.size(); ++i) min_fz = std::min(min_fz, w[6 * i + 2]);
      if (st.size() == 1) {  // single support: the wrench is unique; its CoP on the sole must equal the multibody ZMP
        Vector3d fo = w.head<3>(), to = w.segment<3>(3);
        Vector3d ts = to - Vector3d(0, 0, -kSoleZ).cross(fo);  // moment about the sole point below the ankle
        const auto& M = data.oMf[st[0]];
        Vector2d cop = (M.translation() + M.rotation() * Vector3d(-ts.y() / fo.z(), ts.x() / fo.z(), -kSoleZ)).head<2>();
        cop_err = std::max(cop_err, (cop - mb).norm());
      }
      for (int j = 1; j < model.njoints; ++j) {
        if (model.joints[j].nv() != 1) continue;
        int iv = model.joints[j].idx_v();
        double r = std::abs(tau[iv - 6]) / model.effortLimit[iv];
        peak[model.names[j]] = std::max(peak[model.names[j]], std::abs(tau[iv - 6]));
        if (r > worst_tau) worst_tau = r, worst_joint = model.names[j];
      }
    }
    auto pk = [&](const char* j) { return std::max(peak[std::string("left_") + j], peak[std::string("right_") + j]); };
    double rms_ref = std::sqrt(se_ref / (N - 2)), rms_lipm = std::sqrt(se_lipm / (N - 2));
    std::printf("  ZMP vs the footstep reference, RMS: LIPM plan %.1f mm, full model %.1f mm; full model vs LIPM up to %.1f mm\n",
                1e3 * rms_lipm, 1e3 * rms_ref, 1e3 * max_dev);
    std::printf("  full-model ZMP margin to the support polygon %+.1f mm at worst\n", 1e3 * mb_margin);
    std::printf("  peak torques (N m): knee %.1f, hip pitch %.1f, hip roll %.1f, ankle pitch %.1f, ankle roll %.1f; worst %.0f %% of a limit (%s)\n",
                pk("knee_joint"), pk("hip_pitch_joint"), pk("hip_roll_joint"), pk("ankle_pitch_joint"), pk("ankle_roll_joint"),
                100 * worst_tau, worst_joint.c_str());
    static double first_rms = 0;
    if (pass == 0) {
      first_rms = rms_ref;
      check("the LIPM alone puts the full model's ZMP centimetres off the LIPM's", max_dev > 0.02, fmt("%.1f mm", 1e3 * max_dev));
      check("... and off the feet", mb_margin < 0, fmt("%+.1f mm", 1e3 * mb_margin));
    }
    if (last) {
      std::printf("  single support: stance-foot CoP from inverse dynamics vs multibody ZMP: %.1e m apart at most\n", cop_err);
      std::printf("  smallest vertical contact force %.1f N (weight %.1f N)\n", min_fz, mass * kG);
      check("the inverse-dynamics CoP equals the multibody ZMP (< 0.1 mm; two computations, one answer)", cop_err < 1e-4);
      check("the corrected plan brings the full model's ZMP closer to the reference (RMS at least 2x smaller)", rms_ref < first_rms / 2,
            fmt("%.1f -> %.1f mm", 1e3 * first_rms, 1e3 * rms_ref));
      check("the multibody ZMP stays on the feet", mb_margin > 0);
      check("torques within the motor limits", worst_tau < 1.0);
      check("the feet push on the ground", min_fz > 0);
    }
  }
  return done();
}
