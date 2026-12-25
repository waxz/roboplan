// ANYmal D (the book's numbers: GrandTour configuration with the Boxi sensor payload, 64.49 kg): Pinocchio model with a
// free-flyer base. Point ANYMAL_URDF at an ANYmal D URDF; the demos are skipped if it is not set. With another ANYmal
// model (e.g. without the payload) the printed numbers differ from the book's.
#pragma once

#include <mc/common.hpp>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace mc {

inline std::string anymal_urdf() {
  const char* e = std::getenv("ANYMAL_URDF");
  return e ? e : "";
}
inline const std::vector<std::string> kFeet = {"LF_FOOT", "LH_FOOT", "RF_FOOT", "RH_FOOT"};

inline pinocchio::Model anymal_model() {
  if (anymal_urdf().empty() || !std::filesystem::exists(anymal_urdf()))
    skip("set ANYMAL_URDF to an ANYmal D URDF (current: '" + anymal_urdf() + "')");
  pinocchio::Model m;
  pinocchio::urdf::buildModel(anymal_urdf(), pinocchio::JointModelFreeFlyer(), m);
  double mass = 0;
  for (auto& I : m.inertias) mass += I.mass();
  std::printf("  compiled ANYmal D model: total mass %.2f kg, nq=%d, nv=%d\n", mass, m.nq, m.nv);
  return m;
}

// A standing pose: hip flexion hfe and knee kfe (front legs; hind legs mirrored), base raised so the feet touch z = 0.
inline Eigen::VectorXd anymal_stand(const pinocchio::Model& m, double hfe = 0.6, double kfe = -1.2) {
  Eigen::VectorXd q = pinocchio::neutral(m);
  for (std::string leg : {"LF", "RF", "LH", "RH"}) {
    double s = leg[1] == 'F' ? 1 : -1;
    q[m.joints[m.getJointId(leg + "_HFE")].idx_q()] = s * hfe;
    q[m.joints[m.getJointId(leg + "_KFE")].idx_q()] = s * kfe;
  }
  pinocchio::Data d(m);
  pinocchio::framesForwardKinematics(m, d, q);
  double zmin = kInf;
  for (auto& f : kFeet) zmin = std::min(zmin, d.oMf[m.getFrameId(f)].translation().z());
  q[2] -= zmin;
  return q;
}

}  // namespace mc
