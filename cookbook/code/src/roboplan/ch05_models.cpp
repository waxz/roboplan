// Chapter 5: robot models in code. Load roboplan's UR5 (+ gripper) with Pinocchio and roboplan; print what a planner
// needs and what is easy to get wrong: total mass of the compiled model, limits, frames, the collision model.
#include <mc/common.hpp>
#include <mc/ur5.hpp>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

using namespace mc;

int main() {
  auto scene = ur5_scene();
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(ur5_urdf(), model);
  pinocchio::Data data(model);

  header("the compiled model");
  double mass = 0;
  for (auto& I : model.inertias) mass += I.mass();
  std::printf("  UR5 + gripper: nq=%d, nv=%d, total mass %.2f kg\n", model.nq, model.nv, mass);
  check("6 joints", model.nq == 6);
  check("mass plausible for a UR5 (18.4 kg) with a gripper", mass > 18 && mass < 25, fmt("%.2f kg", mass));
  std::printf("  joint                 lower   upper  vel (rad/s)  effort (N m)\n");
  for (int j = 1; j < model.njoints; ++j) {
    int k = model.joints[j].idx_q();
    std::printf("  %-20s %6.2f  %6.2f  %8.2f  %10.1f\n", model.names[j].c_str(), model.lowerPositionLimit[k],
                model.upperPositionLimit[k], model.velocityLimit[k], model.effortLimit[k]);
  }

  header("forward kinematics at the 'home' pose");
  VectorXd q(6);
  q << 0, -kPi / 2, kPi / 2, -kPi / 2, -kPi / 2, 0;
  pinocchio::framesForwardKinematics(model, data, q);
  auto p = data.oMf[model.getFrameId("tool0")].translation();
  std::printf("  tool0 at (%.4f, %.4f, %.4f) m\n", p.x(), p.y(), p.z());
  check("roboplan FK == Pinocchio FK", (scene->forwardKinematics(q, "tool0").block<3, 1>(0, 3) - p).norm() < 1e-9);

  header("collision model");
  int free = 0;
  for (int i = 0; i < 5000; ++i) free += !scene->hasCollisions(scene->randomPositions());
  std::printf("  %.1f %% of uniformly random configurations are free of self- and floor collisions\n", free / 50.0);
  check("a sizable share of random configurations collide", free < 4750);
  return done();
}
