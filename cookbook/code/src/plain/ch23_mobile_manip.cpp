// Chapter 23: mobile manipulation. A planar base (x, y, heading) carrying a 2-link arm: 5 DoF for a 2D task.
// Weighted damped least squares decides who moves: with a cheap base the base drives, with an expensive base
// the arm reaches; a nullspace task keeps the arm away from its stretched singularity.
#include <mc/common.hpp>

using namespace mc;

const double l1 = 0.5, l2 = 0.4;
Vector2d ee(const VectorXd& q) {  // q = (x, y, th, q1, q2)
  double a = q[2] + q[3], b = a + q[4];
  return {q[0] + l1 * std::cos(a) + l2 * std::cos(b), q[1] + l1 * std::sin(a) + l2 * std::sin(b)};
}
MatrixXd jac(const VectorXd& q) {
  MatrixXd J(2, 5);
  for (int i = 0; i < 5; ++i) {
    VectorXd h = VectorXd::Zero(5);
    h[i] = 1e-7;
    J.col(i) = (ee(q + h) - ee(q - h)) / 2e-7;
  }
  return J;
}

struct Res { double base_travel, arm_travel, min_sin_q2; bool reached; };
Res reach(Vector2d goal, double w_base, bool posture) {
  VectorXd q = VectorXd::Zero(5);
  q[3] = 0.3, q[4] = 1.2;
  VectorXd W(5);
  W << w_base, w_base, w_base, 1, 1;
  Res r{0, 0, 1, false};
  for (int k = 0; k < 2000; ++k) {
    Vector2d e = goal - ee(q);
    if (e.norm() < 1e-4) { r.reached = true; break; }
    if (e.norm() > 0.02) e *= 0.02 / e.norm();  // bounded task speed
    MatrixXd J = jac(q);
    MatrixXd Wi = W.cwiseInverse().asDiagonal();
    MatrixXd Jw = Wi * J.transpose() * (J * Wi * J.transpose() + 1e-4 * MatrixXd::Identity(2, 2)).inverse();
    VectorXd dq = Jw * e;
    if (posture) {  // secondary task: push q2 toward 90 deg, projected into the task's nullspace
      VectorXd z = VectorXd::Zero(5);
      z[4] = 0.05 * (kPi / 2 - q[4]);
      dq += (MatrixXd::Identity(5, 5) - Jw * J) * z;
    }
    r.base_travel += dq.head<2>().norm(), r.arm_travel += dq.tail<2>().norm();
    q += dq;
    r.min_sin_q2 = std::min(r.min_sin_q2, std::abs(std::sin(q[4])));
  }
  return r;
}

int main() {
  Vector2d goal(3.0, 1.0);
  header("reaching a point 3.2 m away with a 0.9 m arm on a mobile base");
  auto cheap = reach(goal, 0.1, false), dear = reach(goal, 100, false), dear_post = reach(goal, 100, true);
  std::printf("  base weight 0.1 : base travel %.2f m, arm travel %.2f rad, min |sin q2| %.2f\n", cheap.base_travel, cheap.arm_travel, cheap.min_sin_q2);
  std::printf("  base weight 100 : base travel %.2f m, arm travel %.2f rad, min |sin q2| %.2f\n", dear.base_travel, dear.arm_travel, dear.min_sin_q2);
  std::printf("  base weight 100 + posture task: base travel %.2f m, min |sin q2| %.2f\n", dear_post.base_travel, dear_post.min_sin_q2);
  check("all reach the goal", cheap.reached && dear.reached && dear_post.reached);
  check("an expensive base makes the arm stretch toward its singularity", dear.min_sin_q2 < cheap.min_sin_q2);
  check("the nullspace posture task keeps the arm well-conditioned", dear_post.min_sin_q2 > dear.min_sin_q2);
  return done();
}
