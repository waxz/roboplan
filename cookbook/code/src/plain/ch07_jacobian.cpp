// Chapter 7: differential kinematics. Analytic vs numerical Jacobian, manipulability, and what a singularity does to
// joint speeds under the pseudo-inverse and under damped least squares (DLS).
#include <mc/common.hpp>

using namespace mc;

int main() {
  PlanarArm arm({1.0, 0.8});
  Rng rng(0);
  header("analytic Jacobian == central differences");
  double e = 0;
  for (int k = 0; k < 100; ++k) {
    VectorXd q(2);
    q << rng.uniform(-kPi, kPi), rng.uniform(-kPi, kPi);
    MatrixXd Jn(2, 2);
    for (int i = 0; i < 2; ++i) {
      VectorXd h = VectorXd::Zero(2);
      h[i] = 1e-6;
      Jn.col(i) = (arm.fk(q + h) - arm.fk(q - h)) / 2e-6;
    }
    e = std::max(e, (Jn - arm.jacobian(q)).cwiseAbs().maxCoeff());
  }
  check("max error < 1e-8", e < 1e-8, fmt("%.1e", e));

  header("manipulability w = sqrt(det(J J^T)) = l1 l2 |sin q2|");
  double werr = 0, wmax = 0;
  Csv csv("manipulability.csv", "q2,w");
  for (int k = 0; k <= 360; ++k) {
    VectorXd q(2);
    q << 0.3, -kPi + 2 * kPi * k / 360;
    MatrixXd J = arm.jacobian(q);
    double w = std::sqrt(std::max(0.0, (J * J.transpose()).determinant()));
    werr = std::max(werr, std::abs(w - 0.8 * std::abs(std::sin(q[1]))));
    wmax = std::max(wmax, w);
    csv.row(q[1], w);
  }
  check("matches l1 l2 |sin q2|", werr < 1e-6, fmt("%.1e", werr));
  std::printf("  best at q2 = +-90 deg (w = %.2f); zero when stretched (q2 = 0) or folded (180 deg)\n", wmax);

  header("joint speed for 0.1 m/s radially, approaching the stretched singularity");
  std::printf("  q2 (deg)   |qd| pinv (rad/s)   |qd| DLS (lambda 0.05)   DLS task error\n");
  std::vector<double> pinv_n, dls_n, dls_e;
  for (double q2deg : {30.0, 10.0, 3.0, 1.0, 0.3}) {
    VectorXd q(2);
    q << 0.0, q2deg * kPi / 180;
    MatrixXd J = arm.jacobian(q);
    Vector2d xd(0.1, 0.0);  // along the arm: the direction lost at q2 = 0
    VectorXd qp = J.completeOrthogonalDecomposition().pseudoInverse() * xd;
    VectorXd qd = J.transpose() * (J * J.transpose() + 0.05 * 0.05 * Eigen::Matrix2d::Identity()).ldlt().solve(xd);
    pinv_n.push_back(qp.norm()), dls_n.push_back(qd.norm()), dls_e.push_back((J * qd - xd).norm() / 0.1);
    std::printf("  %7.1f   %14.2f   %20.2f   %10.1f %%\n", q2deg, pinv_n.back(), dls_n.back(), 100 * dls_e.back());
  }
  check("pinv speed blows up like 1/q2", pinv_n.back() > 50 * pinv_n.front());
  check("DLS stays bounded", *std::max_element(dls_n.begin(), dls_n.end()) < 3.0);
  check("DLS pays with task error near the singularity", dls_e.back() > 0.5);
  return done();
}
