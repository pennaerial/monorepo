// Optional kernels for the Hermite solver. Build once, never during planning.
#include <pybind11/numpy.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace py = pybind11;
using Input = py::array_t<double, py::array::c_style | py::array::forcecast>;
using Array = py::array_t<double>;
using Index = py::ssize_t;

namespace
{
// A lower band indexed by row and distance from the diagonal. Factor in
// place, storing reciprocal diagonals to reuse for all sensitivity columns.
template <int Width>
struct System {
  using Row = std::array<double, Width>;
  std::vector<Row> band;
  std::vector<double> rhs;

  void reset(Index n, Index cols)
  {
    band.assign(n, Row{});
    rhs.assign(n * cols, 0.);
  }

  void factor()
  {
    for (Index i = 0; i < static_cast<Index>(band.size()); ++i) {
      auto& row = band[i];
      const Index first = std::max<Index>(0, i - Width + 1);
      for (Index j = first; j <= i; ++j) {
        double value = row[i - j];
        for (Index k = first; k < j; ++k)
          value -= row[i - k] * band[j][j - k];
        if (i == j) {
          if (!(value > 0.) || !std::isfinite(value))
            throw std::runtime_error("Invalid minimum-snap Cholesky pivot");
          row[0] = 1. / std::sqrt(value);
        } else {
          row[i - j] = value * band[j][0];
        }
      }
    }
  }

  // Keep columns contiguous. One sweep solves for every duration and axis.
  void solve(Index cols)
  {
    const Index n = band.size();
    for (Index i = 0; i < n; ++i) {
      auto* x = rhs.data() + i * cols;
      for (Index k = 1; k < Width && k <= i; ++k) {
        const double a = band[i][k];
        const auto* y = x - k * cols;
        for (Index j = 0; j < cols; ++j)
          x[j] -= a * y[j];
      }
      for (Index j = 0; j < cols; ++j)
        x[j] *= band[i][0];
    }
    for (Index i = n; i-- > 0;) {
      auto* x = rhs.data() + i * cols;
      for (Index k = 1; k < Width && i + k < n; ++k) {
        const double a = band[i + k][k];
        const auto* y = x + k * cols;
        for (Index j = 0; j < cols; ++j)
          x[j] -= a * y[j];
      }
      for (Index j = 0; j < cols; ++j)
        x[j] *= band[i][0];
    }
  }
};

// P = free derivatives at a knot. Q and dQ are computed once in _hermite.
// Map leg k's two ends into the global knot indices, omitting the fixed ends.
template <int P, int D>
py::tuple endpoints(Input w, Input times, Input Q, Input dQ, bool gradient)
{
  constexpr Index K = 2 * P + 1;
  const Index M = times.size();
  if (M < 1 || times.ndim() != 1 || w.ndim() != 2 || w.shape(0) != M + 1 || w.shape(1) != D || Q.size() != 2 * P * K ||
      dQ.size() != 2 * P * K)
    throw py::value_error("Incompatible minimum-snap endpoint inputs");
  const Index n = P * (M - 1);
  const auto* T = times.data();
  Array data({M, K, Index(D)});
  auto* z = data.mutable_data();
  // Only storage capacity survives a call. New durations always need new entries.
  static thread_local System<2 * P> sys;
  sys.reset(n, D);
  for (Index k = 0; k < M; ++k) {
    double inv[K + 1] = {1.};
    for (int j = 1; j <= K; ++j)
      inv[j] = inv[j - 1] / T[k];
    for (int a = 0; a < D; ++a)
      z[k * K * D + a] = w.data()[(k + 1) * D + a] - w.data()[k * D + a];
    for (int i = 0; i < 2 * P; ++i) {
      const Index row = (k - 1) * P + i;
      if (row < 0 || row >= n)
        continue;
      const auto* q = Q.data() + i * K;
      const int power = K - (i % P + 1);
      for (int a = 0; a < D; ++a)
        sys.rhs[row * D + a] -= q[0] * inv[power] * z[k * K * D + a];
      for (int j = 0; j <= i; ++j)
        if (row >= i - j)
          sys.band[row][i - j] += q[1 + j] * inv[power - (j % P + 1)];
    }
  }
  sys.factor();
  sys.solve(D);
  for (Index k = 0; k < M; ++k) {
    double scale = 1.;
    for (int i = 0; i < 2 * P; ++i) {
      scale = (i % P == 0 ? 1. : scale) * T[k];
      const Index row = (k - 1) * P + i;
      for (int a = 0; a < D; ++a)
        z[(k * K + 1 + i) * D + a] = row < 0 || row >= n ? 0. : scale * sys.rhs[row * D + a];
    }
  }
  if (!gradient)
    return py::make_tuple(data, py::none());

  // Differentiate the two local blocks of K u = b and reuse the factor.
  Array dd({M, K, Index(D), M});
  sys.rhs.assign(n * D * M, 0.);
  for (Index k = 0; k < M; ++k) {
    double inv[K + 1] = {1.};
    for (int j = 1; j <= K; ++j)
      inv[j] = inv[j - 1] / T[k];
    for (int i = 0; i < 2 * P; ++i) {
      const Index row = (k - 1) * P + i;
      if (row < 0 || row >= n)
        continue;
      for (int a = 0; a < D; ++a) {
        double sum = 0.;
        for (int j = 0; j < K; ++j)
          sum += dQ.data()[i * K + j] * z[(k * K + j) * D + a];
        sys.rhs[(row * D + a) * M + k] = -sum * inv[K - i % P];
      }
    }
  }
  sys.solve(D * M);
  auto* out = dd.mutable_data();
  for (Index k = 0; k < M; ++k) {
    std::fill_n(out + k * K * D * M, D * M, 0.);
    double scale = 1.;
    for (int i = 0; i < 2 * P; ++i) {
      scale = (i % P == 0 ? 1. : scale) * T[k];
      const Index row = (k - 1) * P + i;
      auto* dest = out + (k * K + 1 + i) * D * M;
      if (row < 0 || row >= n) {
        std::fill_n(dest, D * M, 0.);
        continue;
      }
      for (Index j = 0; j < D * M; ++j)
        dest[j] = scale * sys.rhs[row * D * M + j];
      for (int a = 0; a < D; ++a)
        dest[a * M + k] += (i % P + 1) * z[(k * K + 1 + i) * D + a] / T[k];
    }
  }
  return py::make_tuple(data, dd);
}

// Fuse sampling and the derivative of the squared norm. Avoid a temporary
// velocity/acceleration vector for every (leg, sample, duration) triple.
py::tuple ratios(Input data, Input dd, Input times, Input bases, Input v, Input a)
{
  const Index M = times.size();
  if (M < 1 || bases.ndim() != 3 || bases.shape(0) != 2 || bases.shape(2) != 7 || data.size() != M * 21 ||
      dd.size() != M * 21 * M || v.size() != M || a.size() != M)
    throw py::value_error("Incompatible minimum-snap sample inputs");
  const Index S = bases.shape(1);
  Array g({Index(2), M, S}), jac({Index(2), M, S, M});
  for (int m = 1; m <= 2; ++m) {
    for (Index k = 0; k < M; ++k) {
      const double t = times.data()[k];
      const double lim = m == 1 ? t * v.data()[k] : t * t * a.data()[k];
      const double scale = 1. / (lim * lim);
      const auto* z = data.data() + k * 21;
      const auto* dz = dd.data() + k * 21 * M;
      for (Index s = 0; s < S; ++s) {
        const Index row = ((m - 1) * M + k) * S + s;
        const auto* b = bases.data() + ((m - 1) * S + s) * 7;
        double x[3] = {};
        for (int i = 0; i < 7; ++i)
          for (int d = 0; d < 3; ++d)
            x[d] += b[i] * z[i * 3 + d];
        const double value = scale * (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        g.mutable_data()[row] = value;
        auto* dst = jac.mutable_data() + row * M;
        std::fill_n(dst, M, 0.);
        for (int i = 1; i < 7; ++i) {
          if (b[i] == 0.)
            continue;
          for (int d = 0; d < 3; ++d) {
            const double weight = 2. * scale * b[i] * x[d];
            const auto* src = dz + (i * 3 + d) * M;
            for (Index j = 0; j < M; ++j)
              dst[j] += weight * src[j];
          }
        }
        dst[k] -= 2. * m * value / t;
      }
    }
  }
  return py::make_tuple(g, jac);
}
// Both maxima can be accumulated without a (legs, samples, xyz) temporary.
Array peaks(Input data, Input times, Input bases)
{
  const Index M = times.size();
  if (M < 1 || bases.ndim() != 3 || bases.shape(0) != 2 || bases.shape(2) != 7 || bases.shape(1) < 1 ||
      data.size() != M * 21)
    throw py::value_error("Incompatible minimum-snap peak inputs");
  const Index S = bases.shape(1);
  Array out({Index(2), M});
  for (int m = 0; m < 2; ++m) {
    for (Index k = 0; k < M; ++k) {
      const auto* z = data.data() + k * 21;
      double best = 0.;
      for (Index s = 0; s < S; ++s) {
        const auto* b = bases.data() + (m * S + s) * 7;
        double x[3] = {};
        for (int i = 0; i < 7; ++i)
          for (int d = 0; d < 3; ++d)
            x[d] += b[i] * z[i * 3 + d];
        const double value = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
        if (!std::isfinite(value))
          throw std::runtime_error("Nonfinite trajectory peak");
        best = std::max(best, value);
      }
      const double t = times.data()[k];
      out.mutable_data()[m * M + k] = std::sqrt(best) / (m == 0 ? t : t * t);
    }
  }
  return out;
}
}  // namespace

PYBIND11_MODULE(_min_snap_native, module)
{
  module.def("peaks", &peaks);
  module.def("position", &endpoints<3, 3>);
  module.def("yaw", &endpoints<1, 1>);
  module.def("ratios", &ratios);
}
