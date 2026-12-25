// Chapter 12: optimization-based planning (CHOMP-style). A point robot in 2D: smoothness (sum of squared
// accelerations) + obstacle cost from a distance field, gradient descent preconditioned by the smoothness metric.
// It converges fast from a good start and gets stuck in a local minimum from a symmetric one; random restarts help.
#include <mc/common.hpp>

using namespace mc;

struct Obs { Vector2d c; double r; };
const std::vector<Obs> obs = {{{0.5, 0.5}, 0.2}, {{0.25, 0.75}, 0.1}, {{0.75, 0.25}, 0.1}};
const Vector2d A(0, 0), B(1, 1);
const int T = 60;           // interior waypoints
const double eps = 0.08;    // obstacle cost acts within eps of the surface

double sdist(const Vector2d& x, Vector2d* grad) {
  double best = kInf;
  for (auto& o : obs) {
    double d = (x - o.c).norm() - o.r;
    if (d < best) { best = d; if (grad) *grad = (x - o.c).normalized(); }
  }
  return best;
}
double cost_c(double d) { return d < 0 ? -d + eps / 2 : d < eps ? (d - eps) * (d - eps) / (2 * eps) : 0; }
double dcost_c(double d) { return d < 0 ? -1 : d < eps ? (d - eps) / eps : 0; }

// finite-difference matrix K (T+1 x T) for velocities; A = K^T K is the smoothness metric
MatrixXd smooth_metric() {
  MatrixXd K = MatrixXd::Zero(T + 1, T);
  for (int i = 0; i < T; ++i) K(i, i) = 1, K(i + 1, i) = -1;
  return K.transpose() * K * (T + 1);
}

struct Out { double min_clear, length; int iters; };
Out chomp(MatrixXd xi, const MatrixXd& Am, const Eigen::LDLT<MatrixXd>& Ainv, double lam = 0.6, int iters = 1000) {
  for (int it = 0; it < iters; ++it) {
    // smoothness gradient: A xi + b (b holds the fixed endpoints)
    MatrixXd g = Am * xi;
    g.row(0) -= (T + 1) * A.transpose(), g.row(T - 1) -= (T + 1) * B.transpose();
    for (int i = 0; i < T; ++i) {  // obstacle gradient, weighted by speed as in CHOMP (simplified: no curvature term)
      Vector2d n;
      double d = sdist(xi.row(i).transpose(), &n);
      Vector2d prev = i ? Vector2d(xi.row(i - 1).transpose()) : A, next = i < T - 1 ? Vector2d(xi.row(i + 1).transpose()) : B;
      Vector2d vel = (next - prev) * (T + 1) / 2;
      Vector2d t = vel / std::max(vel.norm(), 1e-12);
      // CHOMP projects the workspace gradient orthogonally to the motion: without it, waypoints slide along the
      // path out of the obstacle and the segments between them still cross it (curvature term omitted).
      Vector2d gn = (Eigen::Matrix2d::Identity() - t * t.transpose()) * n;
      // Full CHOMP also multiplies by the speed |x'|. With that factor and a large weight this demo converged to zig-zag
      // paths up to 5 m long (zig-zags raise the speed, which raises the push); without it the paths are smooth.
      g.row(i) += 2.0 * dcost_c(d) * gn.transpose();
    }
    xi -= (1.0 / lam) * Ainv.solve(g) * 0.05;
  }
  Out o{kInf, 0, iters};
  Vector2d prev = A;
  for (int i = 0; i <= T; ++i) {
    Vector2d x = i < T ? Vector2d(xi.row(i).transpose()) : B;
    for (int k = 1; k <= 20; ++k) o.min_clear = std::min(o.min_clear, sdist(prev + (x - prev) * (k / 20.0), nullptr));
    o.length += (x - prev).norm(), prev = x;   // clearance is checked along the segments, not only at waypoints
  }
  return o;
}

int main() {
  MatrixXd Am = smooth_metric();
  Eigen::LDLT<MatrixXd> Ainv(Am);
  auto line = [&](double bend) {  // straight line A->B, bent sideways by `bend`
    MatrixXd xi(T, 2);
    for (int i = 0; i < T; ++i) {
      double s = double(i + 1) / (T + 1);
      xi.row(i) = ((1 - s) * A + s * B + bend * std::sin(kPi * s) * Vector2d(1, -1).normalized()).transpose();
    }
    return xi;
  };
  header("CHOMP on a point robot; obstacles sit on the straight line from (0,0) to (1,1)");
  auto sym = chomp(line(0.0), Am, Ainv);
  auto off = chomp(line(0.05), Am, Ainv);
  std::printf("  from the straight line (symmetric)   : min clearance %+.3f m, length %.3f\n", sym.min_clear, sym.length);
  std::printf("  from a line bent 5 cm to one side    : min clearance %+.3f m, length %.3f\n", off.min_clear, off.length);
  check("symmetric start: stuck in collision (gradient has no sideways component)", sym.min_clear < 0);
  check("perturbed start: collision-free", off.min_clear > 0);

  Rng rng(1);
  int ok = 0;
  const int R = 50;
  std::vector<double> lengths;
  for (int r = 0; r < R; ++r) {
    auto o = chomp(line(rng.normal(0, 0.1)), Am, Ainv);
    if (o.min_clear > 0) ++ok, lengths.push_back(o.length);
  }
  double lmin = *std::min_element(lengths.begin(), lengths.end()), lmax = *std::max_element(lengths.begin(), lengths.end());
  std::printf("  %d random bends (sigma 0.1 m): %d %% collision-free; lengths %.3f to %.3f m\n", R, 100 * ok / R, lmin, lmax);
  check("restarts from random bends usually succeed", ok > R / 2);
  check("the result depends on the start: different local optima", lmax > 1.05 * lmin, fmt("%.1f %% longer", 100 * (lmax / lmin - 1)));
  return done();
}
