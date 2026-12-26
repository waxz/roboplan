// The reBot Arm B601-RS (Seeed Studio; 6 DoF + gripper, open hardware): the arm of chapter 27.
// The model comes from Seeed's own repository (github.com/Seeed-Projects/reBot-DevArm, Rebot_Arm_description/RS);
// ./tools/get_rebot.sh fetches it and writes a convex-hull collision copy and an SRDF to code/out/rebot/.
// REBOT_URDF overrides the location; the demo is skipped when the model is missing.
#pragma once

#include <mc/common.hpp>

#include <roboplan/core/scene.hpp>
#include <yaml-cpp/yaml.h>

#include <memory>
#include <stdexcept>

namespace mc {

inline std::filesystem::path rebot_urdf() {
  const char* e = std::getenv("REBOT_URDF");
  return e ? std::filesystem::path(e) : std::filesystem::path(MC_SOURCE_DIR "/out/rebot/ReBot_Arm_RS_hull.urdf");
}

// Product page (2026-12): 6.7 kg, reach 754 mm, rated payload 2.5 kg (5 kg short tests), 3x RobStride 06 (J1-J3)
// and 4x RobStride 00 (J4-J6 and the gripper). The URDF's torque limits are 36 and 14 N m (peak torques of those
// motors); its velocity limits (40-50 rad/s) are motor no-load speeds, not arm limits, and the vendor gives no joint
// speed or acceleration limits. We therefore plan with assumed, conservative limits, stated here and in chapter 27.
constexpr double kRebotVmax = 2.0;   // rad/s, assumed
constexpr double kRebotAmax = 8.0;   // rad/s^2, assumed
constexpr double kRebotJmax = 100.0; // rad/s^3, assumed

inline Eigen::Matrix4d tf(double x, double y, double z, const Eigen::Matrix3d& R = Eigen::Matrix3d::Identity()) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = R;
  T.block<3, 1>(0, 3) << x, y, z;
  return T;
}

// A table at z = 0, a wall between the pick and place spots, and a 4 x 4 x 8 cm object at the pick spot.
// pad inflates the wall (the planning scene); pad = 0 is the true geometry, used to verify.
struct PickPlaceWorld {
  double wall_h = 0.20, wall_x0 = 0.12, wall_x1 = 0.46, wall_t = 0.02;
  Eigen::Vector3d pick{0.30, -0.20, 0.0}, place{0.30, 0.20, 0.0};
  Eigen::Vector3d obj{0.04, 0.04, 0.08};
};

inline std::shared_ptr<roboplan::Scene> rebot_scene(const PickPlaceWorld& w, double pad, bool with_object = true) {
  if (!std::filesystem::exists(rebot_urdf()))
    skip("reBot B601-RS model not found: run ./tools/get_rebot.sh (or set REBOT_URDF); looked at " + rebot_urdf().string());
  auto desc = roboplan::loadUrdfSceneDescription(rebot_urdf());
  auto scene = std::make_shared<roboplan::Scene>("rebot", desc);
  auto srdf = rebot_urdf().parent_path() / "ReBot_Arm_RS.srdf";
  if (auto r = scene->importSrdf(roboplan::loadTextFile(srdf)); !r) throw std::runtime_error(r.error());
  std::string y = "joint_limits:\n";
  for (int i = 1; i <= 6; ++i)
    y += fmt("  joint%d:\n    max_velocity: [%g]\n    max_acceleration: [%g]\n    max_jerk: [%g]\n", i, kRebotVmax,
             kRebotAmax, kRebotJmax);
  scene->importJointLimitsFromConfig(YAML::Load(y));
  auto chk = [](const tl::expected<void, std::string>& r) { if (!r) throw std::runtime_error(r.error()); };
  chk(scene->addBoxGeometry("table", "universe", roboplan::Box(1.2, 1.2, 0.04), tf(0.25, 0, -0.02),
                            Eigen::Vector4d(0.7, 0.6, 0.5, 1), {"base_link"}));
  chk(scene->addBoxGeometry("wall", "universe",
                            roboplan::Box(w.wall_x1 - w.wall_x0 + 2 * pad, w.wall_t + 2 * pad, w.wall_h + pad),
                            tf(0.5 * (w.wall_x0 + w.wall_x1), 0, 0.5 * (w.wall_h + pad)),
                            Eigen::Vector4d(0.4, 0.4, 0.4, 1), {"table"}));
  if (with_object)
    chk(scene->addBoxGeometry("object", "universe", roboplan::Box(w.obj.x(), w.obj.y(), w.obj.z()),
                              tf(w.pick.x(), w.pick.y(), 0.5 * w.obj.z()), Eigen::Vector4d(0.9, 0.2, 0.2, 1),
                              {"table", "gripper_left", "gripper_right"}));
  return scene;
}

inline double rebot_mass(const pinocchio::Model& m) {
  double mass = 0;
  for (auto& I : m.inertias) mass += I.mass();
  return mass;
}

}  // namespace mc
