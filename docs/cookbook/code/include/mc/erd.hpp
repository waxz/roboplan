// Robot models from example-robot-data (Gepetto/LAAS; `pip install example-robot-data`), the models of chapters 28
// and 29: Unitree Go2 (quadruped) and Unitree G1 (humanoid, 29 DoF). Loaded with a free-flyer base; the compiled
// model's total mass is always printed. EXAMPLE_ROBOT_DATA overrides the robots folder; missing models skip the demo.
#pragma once

#include <mc/common.hpp>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace mc {

inline std::filesystem::path erd_dir() {
  const char* e = std::getenv("EXAMPLE_ROBOT_DATA");
  return e ? std::filesystem::path(e) : std::filesystem::path(MC_ERD_DIR);
}

inline pinocchio::Model erd_floating(const std::string& rel, const char* label) {
  auto p = erd_dir() / rel;
  if (!std::filesystem::exists(p)) skip(std::string(label) + " model not found (pip install example-robot-data, or set EXAMPLE_ROBOT_DATA): " + p.string());
  pinocchio::Model m;
  pinocchio::urdf::buildModel(p.string(), pinocchio::JointModelFreeFlyer(), m);
  double mass = 0;
  for (auto& I : m.inertias) mass += I.mass();
  std::printf("  compiled %s model (example-robot-data): total mass %.2f kg, nq=%d, nv=%d\n", label, mass, m.nq, m.nv);
  return m;
}
inline double total_mass(const pinocchio::Model& m) {
  double s = 0;
  for (auto& I : m.inertias) s += I.mass();
  return s;
}
inline int qidx(const pinocchio::Model& m, const std::string& joint) { return m.joints[m.getJointId(joint)].idx_q(); }
inline int vidx(const pinocchio::Model& m, const std::string& joint) { return m.joints[m.getJointId(joint)].idx_v(); }

// signed distance from p to the boundary of a convex polygon (any vertex order); positive inside
inline double poly_margin(std::vector<Vector2d> poly, const Vector2d& p) {
  Vector2d c = Vector2d::Zero();
  for (auto& v : poly) c += v / double(poly.size());
  std::sort(poly.begin(), poly.end(), [&](const Vector2d& a, const Vector2d& b) {
    return std::atan2(a.y() - c.y(), a.x() - c.x()) < std::atan2(b.y() - c.y(), b.x() - c.x());
  });
  double m = kInf;
  for (size_t i = 0; i < poly.size(); ++i) {
    Vector2d a = poly[i], b = poly[(i + 1) % poly.size()], e = (b - a).normalized();
    m = std::min(m, e.x() * (p.y() - a.y()) - e.y() * (p.x() - a.x()));
  }
  return m;
}

// minimum-jerk (quintic) blend 0 -> 1 and its second derivative (for T = 1)
inline double minjerk(double s) { s = std::clamp(s, 0.0, 1.0); return s * s * s * (10 - 15 * s + 6 * s * s); }
inline double minjerk_dd(double s) { s = std::clamp(s, 0.0, 1.0); return 60 * s - 180 * s * s + 120 * s * s * s; }

}  // namespace mc
