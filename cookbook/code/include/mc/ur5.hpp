// roboplan's UR5 (+ gripper) scene, used by the arm chapters. Requires roboplan (C++ libraries from the PyPI wheel).
#pragma once

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>

#include <memory>
#include <stdexcept>

namespace mc {

inline std::filesystem::path ur5_dir() {
  return roboplan::example_models::get_package_share_dir() / "roboplan_example_models" / "models" / "ur_robot_model";
}
inline std::string ur5_urdf() { return roboplan::loadTextFile(ur5_dir() / "ur5_gripper.urdf"); }

inline Eigen::Matrix4d translation(double x, double y, double z) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 1>(0, 3) << x, y, z;
  return T;
}

// obstacles = true adds a shelf and a pillar in front of the robot, so that straight joint-space moves often collide.
inline std::shared_ptr<roboplan::Scene> ur5_scene(unsigned seed = 0, bool obstacles = false) {
  const auto share = roboplan::example_models::get_package_share_dir();
  auto desc = roboplan::loadUrdfSceneDescription(ur5_dir() / "ur5_gripper.urdf", {share});
  auto scene = std::make_shared<roboplan::Scene>("cookbook", desc);
  scene->importJointLimitsFromConfig(roboplan::loadJointLimitsConfig(ur5_dir() / "ur5_config.yaml"));
  if (auto r = scene->importSrdf(roboplan::loadTextFile(ur5_dir() / "ur5_gripper.srdf")); !r)
    throw std::runtime_error(r.error());
  if (obstacles) {
    for (auto r : {scene->addBoxGeometry("shelf", "universe", roboplan::Box(0.6, 1.2, 0.04),
                                         translation(0.55, 0.0, 0.35), Eigen::Vector4d(0.6, 0.4, 0.2, 1.0)),
                   // the pillar passes through the shelf: without allowing that pair, roboplan reports *every*
                   // configuration in collision (obstacle-obstacle contact counts), a mistake made writing this book
                   scene->addBoxGeometry("pillar", "universe", roboplan::Box(0.08, 0.08, 1.2),
                                         translation(0.35, 0.35, 0.6), Eigen::Vector4d(0.3, 0.3, 0.3, 1.0),
                                         {"shelf"})})
      if (!r) throw std::runtime_error(r.error());
  }
  scene->setRngSeed(seed);
  return scene;
}

}  // namespace mc
