#include "vg_core/public_data.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <map>
#include <numeric>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include "vg_core/boundary.hpp"
#include "vg_core/ept.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/json.hpp"
#include "vg_core/public_colours.hpp"
#include "vg_core/public_soil.hpp"
#include "vg_core/public_world.hpp"
#include "vg_core/public_frost.hpp"
#include "vg_core/public_objects.hpp"
#include "vg_core/public_zone.hpp"
#include "vg_core/public_paved.hpp"
#include "vg_core/public_views.hpp"
#include "vg_core/version.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

std::string read_file(const std::filesystem::path& path, const char* what) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error(std::string(what) + ": cannot open " + path.string());
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string fmt(double v, int precision = 3) {
  if (!std::isfinite(v)) return "";
  std::ostringstream s;
  s << std::fixed << std::setprecision(precision) << v;
  return s.str();
}

std::string json_num(double v, int precision = 6) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s << std::setprecision(precision) << v;
  return s.str();
}

// ---- SHA-256 (FIPS 180-4)

struct Sha256 {
  std::array<std::uint32_t, 8> h{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
  std::array<std::uint8_t, 64> block{};
  std::size_t used = 0;
  std::uint64_t bits = 0;

  static std::uint32_t rotr(std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

  void compress() {
    static constexpr std::array<std::uint32_t, 64> k{
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
        0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
        0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
        0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
        0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
        0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
        0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
        0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
        0xc67178f2u};
    std::array<std::uint32_t, 64> w{};
    for (int i = 0; i < 16; ++i) {
      w[static_cast<std::size_t>(i)] =
          (std::uint32_t{block[static_cast<std::size_t>(4 * i)]} << 24) |
          (std::uint32_t{block[static_cast<std::size_t>(4 * i + 1)]} << 16) |
          (std::uint32_t{block[static_cast<std::size_t>(4 * i + 2)]} << 8) |
          std::uint32_t{block[static_cast<std::size_t>(4 * i + 3)]};
    }
    for (std::size_t i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    std::uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (std::size_t i = 0; i < 64; ++i) {
      const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ (~e & g);
      const std::uint32_t t1 = hh + s1 + ch + k[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  void add(const std::uint8_t* data, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
      block[used++] = data[i];
      if (used == 64) {
        compress();
        used = 0;
      }
    }
    bits += static_cast<std::uint64_t>(n) * 8u;
  }

  std::string hex() {
    const std::uint64_t total = bits;
    const std::uint8_t one = 0x80;
    add(&one, 1);
    const std::uint8_t zero = 0;
    while (used != 56) add(&zero, 1);
    for (int i = 7; i >= 0; --i) {
      const auto byte = static_cast<std::uint8_t>((total >> (8 * i)) & 0xFFu);
      add(&byte, 1);
    }
    std::ostringstream s;
    for (const std::uint32_t v : h) s << std::hex << std::setw(8) << std::setfill('0') << v;
    return s.str();
  }
};

// ---- geometry

double signed_area(const std::vector<Eigen::Vector2d>& ring) {
  double a = 0.0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const auto& p = ring[i];
    const auto& q = ring[(i + 1) % ring.size()];
    a += p.x() * q.y() - q.x() * p.y();
  }
  return 0.5 * a;
}

bool inside(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
  bool in = false;
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const auto& a = ring[i];
    const auto& b = ring[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      in = !in;
    }
  }
  return in;
}

double edge_distance(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const Eigen::Vector2d a = ring[i];
    const Eigen::Vector2d ab = ring[(i + 1) % ring.size()] - a;
    const double len2 = ab.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, (a + t * ab - p).norm());
  }
  return best;
}

// Whether segments ab and cd cross or touch (collinear overlaps too).
bool segments_meet(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c,
                   const Eigen::Vector2d& d) {
  auto cross = [](const Eigen::Vector2d& o, const Eigen::Vector2d& p, const Eigen::Vector2d& q) {
    return (p.x() - o.x()) * (q.y() - o.y()) - (p.y() - o.y()) * (q.x() - o.x());
  };
  auto on = [](const Eigen::Vector2d& p, const Eigen::Vector2d& q, const Eigen::Vector2d& r) {
    return std::min(p.x(), q.x()) <= r.x() && r.x() <= std::max(p.x(), q.x()) &&
           std::min(p.y(), q.y()) <= r.y() && r.y() <= std::max(p.y(), q.y());
  };
  const double d1 = cross(c, d, a), d2 = cross(c, d, b), d3 = cross(a, b, c), d4 = cross(a, b, d);
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
    return true;
  }
  return (d1 == 0 && on(c, d, a)) || (d2 == 0 && on(c, d, b)) || (d3 == 0 && on(a, b, c)) ||
         (d4 == 0 && on(a, b, d));
}

// A drawn boundary in the site frame, checked: a closing vertex equal to the
// first is dropped, as are repeats; then 3 vertices or more, no edge crossing
// another, at least 1 m^2, inside the seeded square. Counter-clockwise.
std::vector<Eigen::Vector2d> checked_boundary(std::vector<Eigen::Vector2d> ring, double half) {
  std::vector<Eigen::Vector2d> r;
  for (const auto& p : ring) {
    if (!p.allFinite())
      throw std::runtime_error("seed: the boundary has a vertex that isn't a number");
    if (r.empty() || (p - r.back()).norm() > 1e-3) r.push_back(p);
  }
  if (r.size() > 1 && (r.front() - r.back()).norm() <= 1e-3) r.pop_back();
  if (r.size() < 3) throw std::runtime_error("seed: the boundary needs 3 corners or more");
  const std::size_t n = r.size();
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      // Neighbouring edges share a corner; that's no crossing.
      if (j == i + 1 || (i == 0 && j == n - 1)) continue;
      if (segments_meet(r[i], r[(i + 1) % n], r[j], r[(j + 1) % n])) {
        throw std::runtime_error("seed: the boundary crosses itself");
      }
    }
  }
  const double area = signed_area(r);
  if (std::abs(area) < 1.0) throw std::runtime_error("seed: the boundary encloses under 1 m^2");
  if (area < 0) std::reverse(r.begin(), r.end());
  for (const auto& p : r) {
    if (std::abs(p.x()) > half || std::abs(p.y()) > half) {
      std::ostringstream m;
      m << "seed: the boundary reaches " << fmt(std::max(std::abs(p.x()), std::abs(p.y())), 1)
        << " m from the anchor, past the seeded square (half size " << fmt(half, 1)
        << " m): seed a larger square";
      throw std::runtime_error(m.str());
    }
  }
  return r;
}

double percentile(std::vector<double> v, double pct) {
  if (v.empty()) return kNaN;
  std::sort(v.begin(), v.end());
  const double r = pct / 100.0 * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(r));
  const std::size_t hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (r - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

HeightMap empty_grid(double half, double cell) {
  HeightMap m;
  m.cell_size = cell;
  m.width = m.height = static_cast<int>(std::round(2.0 * half / cell));
  m.origin = {-half, -half};
  m.heights.assign(static_cast<std::size_t>(m.width) * static_cast<std::size_t>(m.height), kNaNf);
  return m;
}

// The cell of (x, y), or -1 outside.
long cell_of(const HeightMap& m, double x, double y) {
  const auto cx = static_cast<long>(std::floor((x - m.origin.x()) / m.cell_size));
  const auto cy = static_cast<long>(std::floor((y - m.origin.y()) / m.cell_size));
  if (cx < 0 || cy < 0 || cx >= m.width || cy >= m.height) return -1;
  return cy * m.width + cx;
}

double bilinear(const HeightMap& m, double x, double y) {
  const double fx = std::clamp((x - m.origin.x()) / m.cell_size - 0.5, 0.0, m.width - 1.0);
  const double fy = std::clamp((y - m.origin.y()) / m.cell_size - 0.5, 0.0, m.height - 1.0);
  const int x0 = std::min(static_cast<int>(fx), m.width - 1);
  const int y0 = std::min(static_cast<int>(fy), m.height - 1);
  const int x1 = std::min(x0 + 1, m.width - 1);
  const int y1 = std::min(y0 + 1, m.height - 1);
  const double tx = fx - x0;
  const double ty = fy - y0;
  const double a = m.at(x0, y0), b = m.at(x1, y0), c = m.at(x0, y1), d = m.at(x1, y1);
  return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty;
}

// Fills NaN cells from their neighbors' mean, ring by ring.
void fill_holes(HeightMap& m) {
  const int w = m.width, h = m.height;
  for (int round = 0; round < w + h; ++round) {
    std::vector<float> next = m.heights;
    bool any_missing = false;
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const auto i = static_cast<std::size_t>(y * w + x);
        if (!std::isnan(m.heights[i])) continue;
        double sum = 0.0;
        int n = 0;
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; ++k) {
          const int nx = x + dx[k], ny = y + dy[k];
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          const float v = m.at(nx, ny);
          if (!std::isnan(v)) {
            sum += v;
            ++n;
          }
        }
        if (n > 0) {
          next[i] = static_cast<float>(sum / n);
        } else {
          any_missing = true;
        }
      }
    }
    m.heights.swap(next);
    if (!any_missing) return;
  }
}

std::vector<double> gaussian_kernel(double sigma) {
  const int r = std::max(1, static_cast<int>(std::ceil(3.0 * sigma)));
  std::vector<double> k(static_cast<std::size_t>(2 * r + 1));
  double sum = 0.0;
  for (int i = -r; i <= r; ++i) {
    const double v = std::exp(-0.5 * i * i / (sigma * sigma));
    k[static_cast<std::size_t>(i + r)] = v;
    sum += v;
  }
  for (double& v : k) v /= sum;
  return k;
}

// Separable Gaussian smoothing of a dense grid (no NaNs), reflecting at the edges.
std::vector<double> smooth(const std::vector<double>& g, int w, int h, double sigma) {
  if (sigma <= 0.0) return g;
  const auto k = gaussian_kernel(sigma);
  const int r = static_cast<int>(k.size() / 2);
  auto reflect = [](int i, int n) {
    if (i < 0) i = -i - 1;
    if (i >= n) i = 2 * n - i - 1;
    return std::clamp(i, 0, n - 1);
  };
  std::vector<double> tmp(g.size()), out(g.size());
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double s = 0.0;
      for (int i = -r; i <= r; ++i) {
        s += k[static_cast<std::size_t>(i + r)] *
             g[static_cast<std::size_t>(y * w + reflect(x + i, w))];
      }
      tmp[static_cast<std::size_t>(y * w + x)] = s;
    }
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      double s = 0.0;
      for (int i = -r; i <= r; ++i) {
        s += k[static_cast<std::size_t>(i + r)] *
             tmp[static_cast<std::size_t>(reflect(y + i, h) * w + x)];
      }
      out[static_cast<std::size_t>(y * w + x)] = s;
    }
  }
  return out;
}

// Grey-scale closing with a 3x3 square: the max then the min of the neighborhood.
std::vector<double> close3(const std::vector<double>& g, int w, int h) {
  auto pass = [w, h](const std::vector<double>& in, bool take_max) {
    std::vector<double> out(in.size());
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        double v = take_max ? -std::numeric_limits<double>::infinity()
                            : std::numeric_limits<double>::infinity();
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = std::clamp(x + dx, 0, w - 1), ny = std::clamp(y + dy, 0, h - 1);
            const double u = in[static_cast<std::size_t>(ny * w + nx)];
            v = take_max ? std::max(v, u) : std::min(v, u);
          }
        }
        out[static_cast<std::size_t>(y * w + x)] = v;
      }
    }
    return out;
  };
  return pass(pass(g, true), false);
}

struct Pt {
  Eigen::Vector3d p;   // Site frame (z: the source's height, until shifted).
  double above = 0.0;  // Over the ground.
  std::uint8_t cls = 0;
  bool first_of_many = false;  // Its pulse's first return of several.
};

constexpr std::uint8_t kGround = 2;

// Sequential RANSAC for roof planes.
// Sequential RANSAC; each plane's returns (indices into pts) into inliers.
std::vector<RoofPlane> fit_roof_planes(const std::vector<Eigen::Vector3d>& pts,
                                       const PublicSeedConfig& config,
                                       std::vector<std::vector<std::size_t>>& inliers) {
  std::vector<RoofPlane> planes;
  inliers.clear();
  std::vector<std::size_t> left(pts.size());
  std::iota(left.begin(), left.end(), 0);
  std::mt19937 rng(config.seed);
  const double min_nz = std::cos(config.max_roof_slope_deg * kPi / 180.0);
  auto refit = [&pts](const std::vector<std::size_t>& idx, Eigen::Vector3d& c, Eigen::Vector3d& n) {
    c.setZero();
    for (const auto i : idx) c += pts[i];
    c /= static_cast<double>(idx.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto i : idx) cov += (pts[i] - c) * (pts[i] - c).transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    n = es.eigenvectors().col(0);
    if (n.z() < 0) n = -n;
  };
  while (static_cast<int>(left.size()) >= config.min_plane_points &&
         static_cast<int>(planes.size()) < std::min(config.max_planes, 32)) {
    std::vector<std::size_t> best;
    std::uniform_int_distribution<std::size_t> pick(0, left.size() - 1);
    for (int it = 0; it < config.plane_iterations; ++it) {
      const auto& a = pts[left[pick(rng)]];
      const auto& b = pts[left[pick(rng)]];
      const auto& c = pts[left[pick(rng)]];
      Eigen::Vector3d n = (b - a).cross(c - a);
      if (n.norm() < 1e-6) continue;
      n.normalize();
      if (n.z() < 0) n = -n;
      if (n.z() < min_nz) continue;
      std::vector<std::size_t> on;
      for (const auto i : left) {
        if (std::abs((pts[i] - a).dot(n)) < config.plane_distance) on.push_back(i);
      }
      if (on.size() > best.size()) best.swap(on);
    }
    if (static_cast<int>(best.size()) < config.min_plane_points) break;
    Eigen::Vector3d c, n;
    refit(best, c, n);
    std::vector<std::size_t> on;
    for (const auto i : left) {
      if (std::abs((pts[i] - c).dot(n)) < config.plane_distance) on.push_back(i);
    }
    if (static_cast<int>(on.size()) < config.min_plane_points) break;
    refit(on, c, n);
    double ss = 0.0;
    for (const auto i : on) ss += std::pow((pts[i] - c).dot(n), 2);
    RoofPlane plane;
    plane.normal = n;
    plane.center = c;
    plane.points = static_cast<int>(on.size());
    plane.rms = std::sqrt(ss / static_cast<double>(on.size()));
    planes.push_back(plane);
    inliers.push_back(on);
    std::vector<std::size_t> rest;
    std::set_difference(left.begin(), left.end(), on.begin(), on.end(), std::back_inserter(rest));
    left.swap(rest);
  }
  return planes;
}

// Where each plane's returns are over the outline (RoofOwners): each cell
// with returns goes to the plane with most of them there.
RoofOwners roof_owners(const std::vector<Eigen::Vector2d>& outline,
                       const std::vector<Eigen::Vector3d>& pts,
                       const std::vector<std::vector<std::size_t>>& inliers, double margin,
                       double cell, double reach) {
  RoofOwners o;
  if (inliers.empty() || outline.empty()) return o;
  Eigen::AlignedBox2d box;
  for (const auto& p : outline) box.extend(p);
  box.min().array() -= margin + cell;
  box.max().array() += margin + cell;
  o.cell = cell;
  o.reach = std::max(1, static_cast<int>(std::lround(reach / cell)));
  o.x0 = std::floor(box.min().x() / cell) * cell;
  o.y0 = std::floor(box.min().y() / cell) * cell;
  o.width = static_cast<int>(std::ceil((box.max().x() - o.x0) / cell));
  o.height = static_cast<int>(std::ceil((box.max().y() - o.y0) / cell));
  const std::size_t n = static_cast<std::size_t>(o.width) * static_cast<std::size_t>(o.height);
  const std::size_t planes = inliers.size();
  std::vector<int> votes(n * planes, 0);
  for (std::size_t k = 0; k < planes; ++k) {
    for (const std::size_t i : inliers[k]) {
      const int c = static_cast<int>(std::floor((pts[i].x() - o.x0) / cell));
      const int r = static_cast<int>(std::floor((pts[i].y() - o.y0) / cell));
      if (c < 0 || r < 0 || c >= o.width || r >= o.height) continue;
      ++votes[(static_cast<std::size_t>(r) * o.width + c) * planes + k];
    }
  }
  o.plane.assign(n, -1);
  for (std::size_t i = 0; i < n; ++i) {
    int best = 0;
    for (std::size_t k = 0; k < planes; ++k) {
      if (votes[i * planes + k] > best) {
        best = votes[i * planes + k];
        o.plane[i] = static_cast<std::int8_t>(k);
      }
    }
  }
  return o;
}

}  // namespace

std::uint32_t RoofOwners::candidates_at(int col, int row) const {
  std::uint32_t bits = 0;
  for (int dr = -reach; dr <= reach; ++dr) {
    for (int dc = -reach; dc <= reach; ++dc) {
      if (dr * dr + dc * dc > 2 * reach * reach) continue;  // 3 x 3 at reach 1.
      const int c = col + dc, r = row + dr;
      if (c < 0 || r < 0 || c >= width || r >= height) continue;
      const int k = plane[static_cast<std::size_t>(r) * width + c];
      if (k >= 0) bits |= 1u << k;
    }
  }
  return bits;
}

std::uint32_t RoofOwners::candidates(double x, double y) const {
  if (plane.empty()) return 0;
  const int c = static_cast<int>(std::floor((x - x0) / cell));
  const int r = static_cast<int>(std::floor((y - y0) / cell));
  if (c < 0 || r < 0 || c >= width || r >= height) return 0;
  return candidates_at(c, r);
}

// ---- anchor

std::optional<SiteAnchor> load_site_anchor(const std::filesystem::path& site_dir) {
  const auto path = site_dir / site_file::kAnchor;
  if (!std::filesystem::is_regular_file(path)) return std::nullopt;
  const JsonValue doc = JsonValue::parse(read_file(path, "site"));
  const JsonValue* a = doc.find("anchor");
  if (!a) throw std::runtime_error("site: " + path.string() + " has no anchor");
  SiteAnchor anchor;
  anchor.latitude = a->number_or("latitude", kNaN);
  anchor.longitude = a->number_or("longitude", kNaN);
  anchor.ground_height = a->number_or("ground_height_m", 0.0);
  anchor.vertical_datum = a->string_or("vertical_datum", "");
  if (!std::isfinite(anchor.latitude) || !std::isfinite(anchor.longitude)) {
    throw std::runtime_error("site: " + path.string() + " has no anchor latitude and longitude");
  }
  return anchor;
}

void save_site_anchor(const std::filesystem::path& site_dir, const SiteAnchor& anchor) {
  std::filesystem::create_directories(site_dir);
  std::ofstream out(site_dir / site_file::kAnchor, std::ios::binary);
  out << "{\n  \"frame\": \"east-north-up at the anchor, meters; z 0 is the lidar's ground under "
         "the anchor\",\n"
      << "  \"anchor\": {\"latitude\": " << json_num(anchor.latitude, 10)
      << ", \"longitude\": " << json_num(anchor.longitude, 10)
      << ", \"ground_height_m\": " << json_num(anchor.ground_height, 8)
      << ", \"vertical_datum\": " << json_quote(anchor.vertical_datum) << "}\n}\n";
  if (!out)
    throw std::runtime_error("site: cannot write " + (site_dir / site_file::kAnchor).string());
}

GeoReference geo_reference_of(const SiteAnchor& anchor) {
  GeoReference geo;
  geo.latitude = anchor.latitude;
  geo.longitude = anchor.longitude;
  geo.altitude = anchor.ground_height;
  geo.heading = 0.0;
  geo.heading_sigma = 0.0;
  return geo;
}

// ---- lidar files

namespace {
constexpr char kLidarMagic[8] = {'V', 'G', 'L', 'I', 'D', 'A', 'R', '1'};
constexpr std::size_t kLidarRecord = 24;
}  // namespace

std::vector<LidarPoint> load_lidar_points(const std::filesystem::path& path) {
  const std::string bytes = read_file(path, "lidar");
  std::vector<LidarPoint> points;
  if (bytes.size() >= 16 && std::memcmp(bytes.data(), kLidarMagic, 8) == 0) {
    std::uint64_t count = 0;
    std::memcpy(&count, bytes.data() + 8, 8);
    if (bytes.size() != 16 + count * kLidarRecord) {
      throw std::runtime_error("lidar: " + path.string() + " is truncated");
    }
    points.resize(static_cast<std::size_t>(count));
    for (std::size_t i = 0; i < points.size(); ++i) {
      const char* r = bytes.data() + 16 + i * kLidarRecord;
      LidarPoint& p = points[i];
      std::memcpy(&p.latitude, r, 8);
      std::memcpy(&p.longitude, r + 8, 8);
      std::memcpy(&p.z, r + 16, 4);
      p.classification = static_cast<std::uint8_t>(r[20]);
      p.return_number = static_cast<std::uint8_t>(r[21]);
      p.returns = static_cast<std::uint8_t>(r[22]);
    }
    return points;
  }
  // CSV with a header.
  std::istringstream in(bytes);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("lidar: " + path.string() + " is empty");
  auto split = [](std::string s) {
    if (!s.empty() && s.back() == '\r') s.pop_back();
    std::vector<std::string> f;
    std::stringstream ss(s);
    std::string x;
    while (std::getline(ss, x, ',')) f.push_back(x);
    return f;
  };
  const auto head = split(line);
  std::map<std::string, std::size_t> col;
  for (std::size_t i = 0; i < head.size(); ++i) col[head[i]] = i;
  for (const char* need : {"latitude", "longitude", "z", "class"}) {
    if (!col.count(need)) {
      throw std::runtime_error(
          "lidar: " + path.string() + " has no column " + need +
          " (a lidar CSV needs latitude, longitude, z, class, return, returns)");
    }
  }
  while (std::getline(in, line)) {
    const auto f = split(line);
    if (f.size() < head.size()) continue;
    LidarPoint p;
    p.latitude = std::stod(f[col["latitude"]]);
    p.longitude = std::stod(f[col["longitude"]]);
    p.z = std::stof(f[col["z"]]);
    p.classification = static_cast<std::uint8_t>(std::stoi(f[col["class"]]));
    if (col.count("return"))
      p.return_number = static_cast<std::uint8_t>(std::stoi(f[col["return"]]));
    if (col.count("returns")) p.returns = static_cast<std::uint8_t>(std::stoi(f[col["returns"]]));
    points.push_back(p);
  }
  return points;
}

void save_lidar_points(const std::filesystem::path& path, const std::vector<LidarPoint>& points) {
  std::ofstream out(path, std::ios::binary);
  out.write(kLidarMagic, 8);
  const std::uint64_t count = points.size();
  out.write(reinterpret_cast<const char*>(&count), 8);
  for (const LidarPoint& p : points) {
    char r[kLidarRecord] = {};
    std::memcpy(r, &p.latitude, 8);
    std::memcpy(r + 8, &p.longitude, 8);
    std::memcpy(r + 16, &p.z, 4);
    r[20] = static_cast<char>(p.classification);
    r[21] = static_cast<char>(p.return_number);
    r[22] = static_cast<char>(p.returns);
    out.write(r, kLidarRecord);
  }
  if (!out) throw std::runtime_error("lidar: cannot write " + path.string());
}

// ---- footprints

std::vector<Footprint> load_footprints_geojson(const std::filesystem::path& path) {
  const JsonValue doc = JsonValue::parse(read_file(path, "footprints"));
  const JsonValue* features = doc.find("features");
  if (!features || !features->is_array()) {
    throw std::runtime_error("footprints: " + path.string() +
                             " is not a GeoJSON FeatureCollection");
  }
  std::vector<Footprint> out;
  std::size_t index = 0;
  for (const JsonValue& f : features->as_array()) {
    ++index;
    const JsonValue* geom = f.find("geometry");
    if (!geom || !geom->is_object()) continue;
    const std::string type = geom->string_or("type", "");
    const JsonValue* coords = geom->find("coordinates");
    if (!coords || !coords->is_array()) continue;
    std::vector<const JsonValue*> polygons;
    if (type == "Polygon") {
      polygons.push_back(coords);
    } else if (type == "MultiPolygon") {
      for (const JsonValue& p : coords->as_array()) polygons.push_back(&p);
    } else {
      continue;
    }
    std::string id = std::to_string(index);
    double height = kNaN;
    if (const JsonValue* props = f.find("properties"); props && props->is_object()) {
      for (const char* key : {"BUILD_ID", "id", "ID", "OBJECTID"}) {
        if (const JsonValue* v = props->find(key)) {
          if (v->is_number()) {
            std::ostringstream s;
            s << std::setprecision(15) << v->as_number();
            id = s.str();
            break;
          }
          if (v->is_string()) {
            id = v->as_string();
            break;
          }
        }
      }
      for (const char* key : {"HEIGHT", "height"}) {
        const double h = props->number_or(key, kNaN);
        if (std::isfinite(h) && h > 0) {
          height = h;
          break;
        }
      }
    }
    for (std::size_t k = 0; k < polygons.size(); ++k) {
      const auto& rings = polygons[k]->as_array();
      if (rings.empty()) continue;
      Footprint fp;
      fp.id = polygons.size() > 1 ? id + "-" + std::to_string(k + 1) : id;
      std::replace(fp.id.begin(), fp.id.end(), ',', ';');
      fp.height = height;
      for (const JsonValue& c : rings[0].as_array()) {
        const auto& xy = c.as_array();
        if (xy.size() < 2) continue;
        fp.ring.emplace_back(xy[0].as_number(), xy[1].as_number());
      }
      if (fp.ring.size() > 1 && fp.ring.front() == fp.ring.back()) fp.ring.pop_back();
      if (fp.ring.size() >= 3) out.push_back(std::move(fp));
    }
  }
  return out;
}

// ---- datasets and hashes

PublicDataset usgs_3dep_dataset() {
  PublicDataset d;
  d.role = "lidar";
  d.name = "USGS 3D Elevation Program (3DEP) lidar";
  d.licence = "public domain";
  d.attribution = "Lidar: U.S. Geological Survey, 3D Elevation Program";
  return d;
}

PublicDataset usgs_naip_dataset() {
  PublicDataset d;
  d.role = "imagery";
  d.name = "USDA NAIP orthoimagery (USGS The National Map)";
  d.licence = "public domain";
  d.attribution = "Imagery: USDA, USGS The National Map: Orthoimagery";
  return d;
}

PublicDataset usgs_naip_infrared_dataset() {
  PublicDataset d = usgs_naip_dataset();
  d.role = "infrared";
  d.name = "USDA NAIP orthoimagery, near infrared (USGS The National Map)";
  return d;
}

PublicDataset usa_structures_dataset() {
  PublicDataset d;
  d.role = "footprints";
  d.name = "USA Structures (FEMA, ORNL)";
  d.licence = "CC BY 4.0";
  d.attribution =
      "Building footprints: FEMA Response Geospatial Office and Oak Ridge National Laboratory, "
      "USA Structures";
  return d;
}

std::string sha256_hex_of(const std::string& bytes) {
  Sha256 h;
  h.add(reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size());
  return h.hex();
}

std::string sha256_hex(const std::filesystem::path& path) {
  return sha256_hex_of(read_file(path, "sha256"));
}

// ---- planes, layers

double RoofPlane::slope_deg() const {
  return std::acos(std::clamp(normal.z(), -1.0, 1.0)) * 180.0 / kPi;
}

double RoofPlane::facing_deg() const {
  double b = std::atan2(normal.x(), normal.y()) * 180.0 / kPi;
  if (b < 0) b += 360.0;
  return b;
}

double RoofPlane::z_at(double x, double y) const {
  return center.z() - (normal.x() * (x - center.x()) + normal.y() * (y - center.y())) / normal.z();
}

double PublicLayers::ground_at(double x, double y) const { return bilinear(ground, x, y); }

double PublicLayers::roof_z(const PublicBuilding& b, double x, double y) const {
  const double g = ground_at(x, y);
  if (b.planes.empty()) return g + b.flat_height;
  // The lowest plane at each spot, of those holding there (RoofOwners): right
  // for gable and hip roofs, where each plane runs up to the ridges it meets.
  std::uint32_t bits = b.owners.candidates(x, y);
  if (bits == 0) bits = ~0u;
  double z = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < b.planes.size() && i < 32; ++i) {
    if (bits & (1u << i)) z = std::min(z, b.planes[i].z_at(x, y));
  }
  return std::max(z, g + 1.0);
}

const PublicBuilding* PublicLayers::house() const {
  for (const auto& b : buildings) {
    if (b.house) return &b;
  }
  return nullptr;
}

PublicLayers build_public_layers(const std::vector<LidarPoint>& lidar,
                                 const std::vector<Footprint>& footprints, const SiteAnchor& anchor,
                                 const PublicSeedConfig& config, std::ostream& log) {
  PublicLayers out;
  out.anchor = anchor;
  const double half = config.half_size;
  const double lat0 = anchor.latitude, lon0 = anchor.longitude;
  auto to_site = [lat0, lon0](double lat, double lon) {
    const Eigen::Vector3d e = enu_offset(lat, lon, 0.0, lat0, lon0, 0.0);
    return Eigen::Vector2d(e.x(), e.y());
  };

  // The returns in the square.
  std::vector<Pt> pts;
  pts.reserve(lidar.size());
  for (const LidarPoint& l : lidar) {
    const Eigen::Vector2d xy = to_site(l.latitude, l.longitude);
    if (std::abs(xy.x()) >= half || std::abs(xy.y()) >= half) continue;
    Pt p;
    p.p = {xy.x(), xy.y(), static_cast<double>(l.z)};
    p.cls = l.classification;
    p.first_of_many = l.returns > 1 && l.return_number < l.returns;
    pts.push_back(p);
  }
  out.points = pts.size();
  out.density = static_cast<double>(pts.size()) / (4.0 * half * half);
  out.low_objects = out.density >= config.low_min_density;

  // The ground: the mean of the ground returns in each cell, holes filled.
  HeightMap ground = empty_grid(half, config.cell_size);
  std::vector<double> sum(ground.heights.size(), 0.0);
  std::vector<int> count(ground.heights.size(), 0);
  for (const Pt& p : pts) {
    if (p.cls != kGround) continue;
    const long c = cell_of(ground, p.p.x(), p.p.y());
    if (c < 0) continue;
    sum[static_cast<std::size_t>(c)] += p.p.z();
    ++count[static_cast<std::size_t>(c)];
    ++out.ground_points;
  }
  if (out.ground_points == 0) {
    throw std::runtime_error("public data: no lidar ground returns within " + fmt(half, 0) +
                             " m of the anchor");
  }
  out.ground_source.assign(ground.heights.size(), Provenance::PublicInferred);
  for (std::size_t i = 0; i < ground.heights.size(); ++i) {
    if (count[i] > 0) {
      ground.heights[i] = static_cast<float>(sum[i] / count[i]);
      out.ground_source[i] = Provenance::Public;
    }
  }
  fill_holes(ground);
  // z 0 at the ground under the anchor.
  out.anchor.ground_height = bilinear(ground, 0.0, 0.0);
  const double z0 = out.anchor.ground_height;
  for (float& h : ground.heights) h = static_cast<float>(h - z0);
  for (Pt& p : pts) p.p.z() -= z0;
  out.ground = ground;
  for (Pt& p : pts) p.above = p.p.z() - bilinear(ground, p.p.x(), p.p.y());

  // Footprints in the site frame, counter-clockwise; those reaching the square.
  struct Fp {
    const Footprint* src;
    std::vector<Eigen::Vector2d> ring;
    Eigen::AlignedBox2d box;
  };
  std::vector<Fp> fps;
  const double reach = std::max(config.building_buffer, config.roof_margin);
  for (const Footprint& f : footprints) {
    Fp fp{&f, {}, {}};
    for (const auto& ll : f.ring) fp.ring.push_back(to_site(ll.y(), ll.x()));
    if (signed_area(fp.ring) < 0) std::reverse(fp.ring.begin(), fp.ring.end());
    for (const auto& p : fp.ring) fp.box.extend(p);
    if (fp.box.min().x() > half || fp.box.max().x() < -half || fp.box.min().y() > half ||
        fp.box.max().y() < -half) {
      continue;
    }
    fp.box.min().array() -= reach;
    fp.box.max().array() += reach;
    fps.push_back(std::move(fp));
  }

  // Each return over min_height: a roof's (in or at a footprint), near a
  // building (left out of the canopy), or a tree's.
  // With dense lidar, the returns under 3 m not at a building: for walls,
  // fences and shrubs (find_low_objects).
  std::vector<std::vector<Eigen::Vector3d>> roof(fps.size());
  std::vector<std::size_t> canopy;  // Indices into pts.
  std::vector<LowReturn> low;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const Pt& p = pts[i];
    if (out.low_objects && p.above <= 3.0) {
      bool at_building = false;
      if (p.cls != kGround) {
        const Eigen::Vector2d xy = p.p.head<2>();
        for (std::size_t b = 0; b < fps.size() && !at_building; ++b) {
          if (!fps[b].box.contains(xy)) continue;
          at_building = inside(fps[b].ring, xy) ||
                        edge_distance(fps[b].ring, xy) <= config.building_buffer;
        }
      }
      if (!at_building) low.push_back({p.p.head<2>(), p.above, p.cls == kGround, p.first_of_many});
    }
    if (p.cls == kGround || p.above <= config.min_height) continue;
    const Eigen::Vector2d xy = p.p.head<2>();
    bool near_building = false;
    for (std::size_t b = 0; b < fps.size(); ++b) {
      if (!fps[b].box.contains(xy)) continue;
      const bool in = inside(fps[b].ring, xy);
      const double d = in ? 0.0 : edge_distance(fps[b].ring, xy);
      if (d <= config.roof_margin) roof[b].push_back(p.p);
      if (d <= config.building_buffer) near_building = true;
    }
    if (!near_building) canopy.push_back(i);
  }

  // Buildings: roof planes, eaves and ridge.
  std::size_t house = fps.size();
  double house_d = std::numeric_limits<double>::infinity();
  for (std::size_t b = 0; b < fps.size(); ++b) {
    const double d = inside(fps[b].ring, {0.0, 0.0}) ? 0.0 : edge_distance(fps[b].ring, {0.0, 0.0});
    if (d < house_d) {
      house_d = d;
      house = b;
    }
  }
  for (std::size_t b = 0; b < fps.size(); ++b) {
    PublicBuilding pb;
    pb.id = fps[b].src->id;
    pb.outline = fps[b].ring;
    pb.area = signed_area(pb.outline);
    pb.house = b == house;
    pb.roof_points = static_cast<int>(roof[b].size());
    out.roof_points += roof[b].size();
    if (pb.roof_points >= config.min_roof_points) {
      std::vector<std::vector<std::size_t>> inliers;
      pb.planes = fit_roof_planes(roof[b], config, inliers);
      pb.owners = roof_owners(pb.outline, roof[b], inliers, config.roof_margin,
                              config.roof_owner_cell, config.roof_owner_reach);
    }
    if (pb.planes.empty()) {
      pb.roof_source = Provenance::PublicInferred;
      if (pb.roof_points > 0) {
        std::vector<double> above;
        for (const auto& p : roof[b]) above.push_back(p.z() - bilinear(ground, p.x(), p.y()));
        pb.flat_height = percentile(above, 95.0);
      } else {
        pb.flat_height =
            std::isfinite(fps[b].src->height) ? fps[b].src->height : config.default_height;
      }
    }
    // Eaves: the roof's height along the outline; ridge: its highest inside.
    std::vector<double> eaves;
    for (std::size_t i = 0; i < pb.outline.size(); ++i) {
      const Eigen::Vector2d a = pb.outline[i];
      const Eigen::Vector2d d = pb.outline[(i + 1) % pb.outline.size()] - a;
      const int steps = std::max(1, static_cast<int>(d.norm() / 0.25));
      for (int s = 0; s < steps; ++s) {
        const Eigen::Vector2d q = a + d * (static_cast<double>(s) / steps);
        eaves.push_back(out.roof_z(pb, q.x(), q.y()) - out.ground_at(q.x(), q.y()));
      }
    }
    pb.eaves = percentile(eaves, 50.0);
    pb.ridge = pb.eaves;
    const Eigen::AlignedBox2d box(fps[b].box.min().array() + reach,
                                  fps[b].box.max().array() - reach);
    for (double y = box.min().y() + 0.125; y < box.max().y(); y += 0.25) {
      for (double x = box.min().x() + 0.125; x < box.max().x(); x += 0.25) {
        if (!inside(pb.outline, {x, y})) continue;
        pb.ridge = std::max(pb.ridge, out.roof_z(pb, x, y) - out.ground_at(x, y));
      }
    }
    out.buildings.push_back(std::move(pb));
  }

  // The canopy: the highest tree return over the ground per cell, gaps
  // between sparse returns closed.
  const int w = ground.width, h = ground.height;
  const std::size_t n = ground.heights.size();
  std::vector<double> chm(n, 0.0);
  std::vector<std::vector<double>> cell_above(n);
  std::vector<int> ground_hits(n, 0), canopy_hits(n, 0);
  for (const std::size_t i : canopy) {
    const long c = cell_of(ground, pts[i].p.x(), pts[i].p.y());
    if (c < 0) continue;
    const auto k = static_cast<std::size_t>(c);
    chm[k] = std::max(chm[k], pts[i].above);
    cell_above[k].push_back(pts[i].above);
    ++canopy_hits[k];
  }
  out.canopy_points = canopy.size();
  for (const Pt& p : pts) {
    if (p.cls != kGround) continue;
    const long c = cell_of(ground, p.p.x(), p.p.y());
    if (c >= 0) ++ground_hits[static_cast<std::size_t>(c)];
  }
  const std::vector<double> closed = close3(chm, w, h);
  const std::vector<double> smoothed = smooth(closed, w, h, config.smooth_sigma);
  std::vector<char> mask(n, 0);
  for (std::size_t i = 0; i < n; ++i) mask[i] = closed[i] > config.min_height ? 1 : 0;

  out.canopy_top = empty_grid(half, config.cell_size);
  out.canopy_base = empty_grid(half, config.cell_size);
  out.canopy_through = empty_grid(half, config.cell_size);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const auto i = static_cast<std::size_t>(y * w + x);
      if (!mask[i]) continue;
      out.canopy_top.heights[i] = static_cast<float>(closed[i]);
      std::vector<double> near;
      int g = 0, v = 0;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          const auto j = static_cast<std::size_t>(ny * w + nx);
          near.insert(near.end(), cell_above[j].begin(), cell_above[j].end());
          g += ground_hits[j];
          v += canopy_hits[j];
        }
      }
      if (near.size() >= 5) {
        out.canopy_base.heights[i] = static_cast<float>(percentile(near, config.base_percentile));
      }
      if (g + v > 0)
        out.canopy_through.heights[i] = static_cast<float>(static_cast<double>(g) / (g + v));
    }
  }

  // Tree tops: local maxima of the smoothed canopy.
  std::vector<int> label(n, 0);
  std::vector<std::size_t> tops;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const auto i = static_cast<std::size_t>(y * w + x);
      const double v = smoothed[i];
      if (!mask[i] || v < config.min_tree_top) continue;
      const int r = v < config.wide_top_above ? 2 : 3;
      bool top = true;
      for (int dy = -r; dy <= r && top; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          const auto j = static_cast<std::size_t>(ny * w + nx);
          // Higher, or as high and already a top (a plateau gets one).
          if (smoothed[j] > v || (smoothed[j] == v && label[j] > 0)) {
            top = false;
            break;
          }
        }
      }
      if (top) {
        tops.push_back(i);
        label[i] = static_cast<int>(tops.size());
      }
    }
  }
  // Crowns: flood down from the tops over the canopy, highest first.
  using Item = std::tuple<double, std::size_t>;
  std::priority_queue<Item> queue;
  for (const std::size_t t : tops) queue.emplace(smoothed[t], t);
  while (!queue.empty()) {
    const std::size_t i = std::get<1>(queue.top());
    queue.pop();
    const int x = static_cast<int>(i % static_cast<std::size_t>(w));
    const int y = static_cast<int>(i / static_cast<std::size_t>(w));
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; ++k) {
      const int nx = x + dx[k], ny = y + dy[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const auto j = static_cast<std::size_t>(ny * w + nx);
      if (!mask[j] || label[j] != 0) continue;
      label[j] = label[i];
      queue.emplace(smoothed[j], j);
    }
  }
  const double cell_area = config.cell_size * config.cell_size;
  std::vector<int> row_of(tops.size() + 1, 0);  // A top's label -> its tree's row (from 1).
  for (std::size_t t = 0; t < tops.size(); ++t) {
    const int id = static_cast<int>(t + 1);
    std::vector<double> above;
    double top = 0.0;
    int cells = 0, g = 0, v = 0, edge = 0, open = 0;
    bool cut = false;  // Reaches the square's edge: what's past it is unknown.
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const auto i = static_cast<std::size_t>(y * w + x);
        if (label[i] != id) continue;
        ++cells;
        top = std::max(top, chm[i]);
        above.insert(above.end(), cell_above[i].begin(), cell_above[i].end());
        g += ground_hits[i];
        v += canopy_hits[i];
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; ++k) {
          const int nx = x + dx[k], ny = y + dy[k];
          const bool off = nx < 0 || ny < 0 || nx >= w || ny >= h;
          if (!off && label[static_cast<std::size_t>(ny * w + nx)] == id) continue;
          if (off) {
            cut = true;
            continue;
          }
          ++edge;
          if (!mask[static_cast<std::size_t>(ny * w + nx)]) ++open;
        }
      }
    }
    const double area = cells * cell_area;
    if (area < config.min_crown_area) continue;
    PublicTree tree;
    const auto i = tops[t];
    tree.top = {ground.origin.x() +
                    (static_cast<double>(i % static_cast<std::size_t>(w)) + 0.5) * config.cell_size,
                ground.origin.y() + (static_cast<double>(i / static_cast<std::size_t>(w)) + 0.5) *
                                        config.cell_size};
    tree.height = top;
    tree.area = area;
    tree.radius = std::sqrt(area / kPi);
    if (above.size() >= 5) tree.base = percentile(above, config.base_percentile);
    tree.through = g + v > 0 ? static_cast<double>(g) / (g + v) : 0.0;
    tree.standalone = !cut && tree.radius <= config.standalone_max_radius && edge > 0 &&
                      static_cast<double>(open) / edge >= config.standalone_open_edge;
    out.trees.push_back(tree);
    row_of[static_cast<std::size_t>(id)] = static_cast<int>(out.trees.size());
  }
  out.crowns = empty_grid(half, config.cell_size);
  for (std::size_t i = 0; i < n; ++i) {
    if (mask[i]) out.crowns.heights[i] = static_cast<float>(row_of[static_cast<std::size_t>(label[i])]);
  }

  // Walls, fences and shrubs.
  if (out.low_objects) {
    std::vector<std::vector<Eigen::Vector2d>> outlines;
    for (const auto& b : out.buildings) outlines.push_back(b.outline);
    LowObjects lo = find_low_objects(low, half, out.canopy_top, outlines, config);
    out.walls = std::move(lo.walls);
    out.shrubs = std::move(lo.shrubs);
  }

  const PublicBuilding* hb = out.house();
  log << "public data: " << out.points << " lidar returns within " << fmt(half, 0) << " m (ground "
      << out.ground_points << ", roofs " << out.roof_points << ", trees " << out.canopy_points
      << "); the anchor's ground at " << fmt(z0, 2) << " m\n"
      << "public data: " << out.buildings.size() << " buildings";
  if (hb) {
    log << "; the house " << hb->id << ": " << fmt(hb->area, 1) << " m2, " << hb->planes.size()
        << " roof planes from " << hb->roof_points << " returns, eaves " << fmt(hb->eaves, 2)
        << " m, ridge " << fmt(hb->ridge, 2) << " m";
  }
  std::size_t standalone = 0;
  for (const auto& t : out.trees) standalone += t.standalone ? 1 : 0;
  log << "\npublic data: " << out.trees.size() << " tree crowns, " << standalone
      << " standing on their own\npublic data: ";
  if (out.low_objects) {
    std::size_t fences = 0;
    double wall_m = 0.0, fence_m = 0.0;
    for (const auto& wl : out.walls) {
      fences += wl.fence ? 1 : 0;
      (wl.fence ? fence_m : wall_m) += wl.length();
    }
    log << out.walls.size() - fences << " walls (" << fmt(wall_m, 0) << " m), " << fences
        << " fences (" << fmt(fence_m, 0) << " m), " << out.shrubs.size() << " shrubs";
  } else {
    log << "no walls, fences or shrubs: the lidar has " << fmt(out.density, 1)
        << " returns a m2, under " << fmt(config.low_min_density, 1);
  }
  log << std::endl;
  return out;
}

// ---- the model

std::vector<MeshPart> public_model(const PublicLayers& layers) {
  std::vector<MeshPart> parts;
  MeshPart ground{
      "ground",
      mesh_from_height_map(layers.ground,
                           [&layers](int x, int y) {
                             const auto i = static_cast<std::size_t>(y * layers.ground.width + x);
                             const bool tree = !std::isnan(layers.canopy_top.heights[i]);
                             return tree ? Rgba{70, 130, 60, 255} : Rgba{150, 140, 100, 255};
                           }),
      1.0f, false};
  parts.push_back(std::move(ground));

  Mesh m;
  auto quad = [&m](const std::array<Eigen::Vector3d, 4>& q, Rgba color) {
    Eigen::Vector3d n = (q[1] - q[0]).cross(q[2] - q[0]);
    if (n.norm() < 1e-12) n = (q[2] - q[0]).cross(q[3] - q[0]);
    if (n.norm() < 1e-12) return;
    n.normalize();
    const auto base = static_cast<std::uint32_t>(m.positions.size());
    for (const auto& p : q) {
      m.positions.push_back(p.cast<float>());
      m.normals.push_back(n.cast<float>());
      m.colors.push_back(color);
    }
    for (const std::uint32_t k : {0u, 1u, 2u, 0u, 2u, 3u}) m.indices.push_back(base + k);
  };
  const Rgba wall{225, 210, 175, 255}, roof{150, 95, 80, 255};
  for (const PublicBuilding& b : layers.buildings) {
    // Walls: the outline, stepped every 0.5 m so they follow a gable.
    for (std::size_t i = 0; i < b.outline.size(); ++i) {
      const Eigen::Vector2d a = b.outline[i];
      const Eigen::Vector2d d = b.outline[(i + 1) % b.outline.size()] - a;
      const int steps = std::max(1, static_cast<int>(std::ceil(d.norm() / 0.5)));
      for (int s = 0; s < steps; ++s) {
        const Eigen::Vector2d p = a + d * (static_cast<double>(s) / steps);
        const Eigen::Vector2d q = a + d * (static_cast<double>(s + 1) / steps);
        quad({Eigen::Vector3d(p.x(), p.y(), layers.ground_at(p.x(), p.y())),
              Eigen::Vector3d(q.x(), q.y(), layers.ground_at(q.x(), q.y())),
              Eigen::Vector3d(q.x(), q.y(), layers.roof_z(b, q.x(), q.y())),
              Eigen::Vector3d(p.x(), p.y(), layers.roof_z(b, p.x(), p.y()))},
             wall);
      }
    }
    // Roof: 0.25 m cells inside the outline, each corner at the roof.
    Eigen::AlignedBox2d box;
    for (const auto& p : b.outline) box.extend(p);
    const double c = 0.25;
    for (double y = box.min().y(); y < box.max().y(); y += c) {
      for (double x = box.min().x(); x < box.max().x(); x += c) {
        if (!inside(b.outline, {x + c / 2, y + c / 2})) continue;
        quad({Eigen::Vector3d(x, y, layers.roof_z(b, x, y)),
              Eigen::Vector3d(x + c, y, layers.roof_z(b, x + c, y)),
              Eigen::Vector3d(x + c, y + c, layers.roof_z(b, x + c, y + c)),
              Eigen::Vector3d(x, y + c, layers.roof_z(b, x, y + c))},
             roof);
      }
    }
  }
  parts.push_back(MeshPart{"buildings", std::move(m), 1.0f, true});
  return parts;
}

// ---- seeding

PublicLayers seed_site(const std::filesystem::path& site_dir, const PublicSeedInput& input,
                       const PublicSeedConfig& config, std::ostream& log) {
  {
    std::ifstream visits(site_dir / "site.csv");
    std::string line;
    int lines = 0;
    while (std::getline(visits, line)) {
      if (!line.empty() && line != "\r") ++lines;
    }
    if (lines > 1) {
      throw std::runtime_error("seed: " + site_dir.string() +
                               " already has walks, which set its frame; seed a new site");
    }
  }
  // The boundary and the image are checked before the lidar is read: they
  // fail fast.
  const double lat0 = input.latitude, lon0 = input.longitude;
  auto to_site = [lat0, lon0](double lat, double lon) {
    const Eigen::Vector3d e = enu_offset(lat, lon, 0.0, lat0, lon0, 0.0);
    return Eigen::Vector2d(e.x(), e.y());
  };
  std::vector<Eigen::Vector2d> boundary;
  if (!input.boundary.empty()) {
    std::vector<Eigen::Vector2d> ring;
    for (const auto& ll : input.boundary) ring.push_back(to_site(ll.x(), ll.y()));
    boundary = checked_boundary(ring, config.half_size);
  }
  std::string imagery_ext;
  PublicImagery imagery;
  if (!input.imagery.empty()) {
    imagery_ext = input.imagery.extension().string();
    std::transform(imagery_ext.begin(), imagery_ext.end(), imagery_ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (imagery_ext == ".jpeg") imagery_ext = ".jpg";
    if (imagery_ext != ".png" && imagery_ext != ".jpg") {
      throw std::runtime_error("seed: the imagery must be a .png or .jpg file, not " +
                               input.imagery.filename().string());
    }
    if (!std::filesystem::is_regular_file(input.imagery)) {
      throw std::runtime_error("seed: no imagery file " + input.imagery.string());
    }
    const auto& b = input.imagery_bounds;
    imagery.south = b[0];
    imagery.west = b[1];
    imagery.north = b[2];
    imagery.east = b[3];
    if (!(std::isfinite(b[0]) && std::isfinite(b[1]) && std::isfinite(b[2]) &&
          std::isfinite(b[3]) && b[0] < b[2] && b[1] < b[3] && b[0] >= -90 && b[2] <= 90 &&
          b[1] >= -180 && b[3] <= 180)) {
      throw std::runtime_error("seed: the imagery's bounds need south < north and west < east");
    }
    imagery.x0 = to_site(lat0, imagery.west).x();
    imagery.x1 = to_site(lat0, imagery.east).x();
    imagery.y0 = to_site(imagery.south, lon0).y();
    imagery.y1 = to_site(imagery.north, lon0).y();
  }
  std::string infrared_ext;
  if (!input.infrared.empty()) {
    if (input.imagery.empty()) {
      throw std::runtime_error("seed: the infrared image needs the imagery (its bounds)");
    }
    infrared_ext = input.infrared.extension().string();
    std::transform(infrared_ext.begin(), infrared_ext.end(), infrared_ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (infrared_ext == ".jpeg") infrared_ext = ".jpg";
    if (infrared_ext != ".png" && infrared_ext != ".jpg") {
      throw std::runtime_error("seed: the infrared image must be a .png or .jpg file, not " +
                               input.infrared.filename().string());
    }
    if (!std::filesystem::is_regular_file(input.infrared)) {
      throw std::runtime_error("seed: no infrared file " + input.infrared.string());
    }
  }

  // The lidar: a file, or a fetched EPT dataset's folder (its nodes cropped
  // to the square).
  const bool ept = std::filesystem::is_directory(input.lidar);
  const std::vector<LidarPoint> lidar =
      ept ? read_ept_points(input.lidar, input.latitude, input.longitude, config.half_size + 1.0)
          : load_lidar_points(input.lidar);
  std::vector<Footprint> footprints;
  if (!input.footprints.empty()) footprints = load_footprints_geojson(input.footprints);
  log << "seed: " << lidar.size() << " lidar returns from " << (ept ? "EPT " : "")
      << input.lidar.filename().string() << ", " << footprints.size() << " footprints"
      << (input.footprints.empty() ? "" : " from " + input.footprints.filename().string())
      << std::endl;

  SiteAnchor anchor;
  anchor.latitude = input.latitude;
  anchor.longitude = input.longitude;
  anchor.vertical_datum = input.vertical_datum;
  PublicLayers layers = build_public_layers(lidar, footprints, anchor, config, log);

  const auto dir = site_dir / site_file::kPublic;
  std::filesystem::create_directories(dir);
  save_site_anchor(site_dir, layers.anchor);

  // The inputs, kept (a rebuild, and placing walks, read them): the lidar
  // cropped to the square, the footprints as given.
  const auto input_dir = dir / public_file::kInput;
  std::filesystem::create_directories(input_dir);
  save_lidar_points(input_dir / public_file::kInputLidar, lidar);
  std::error_code same;  // A missing copy isn't the same file.
  if (!input.footprints.empty() &&
      !std::filesystem::equivalent(input.footprints, input_dir / public_file::kInputFootprints,
                                   same)) {
    std::filesystem::copy_file(input.footprints, input_dir / public_file::kInputFootprints,
                               std::filesystem::copy_options::overwrite_existing);
  }
  // A seed before this one may have left a boundary, an image and its views:
  // the site has no walks, so they were the seed's.
  std::error_code ignored;
  std::filesystem::remove(input_dir / public_file::kInputBoundary, ignored);
  std::filesystem::remove(input_dir / (std::string(public_file::kInputImagery) + ".png"), ignored);
  std::filesystem::remove(input_dir / (std::string(public_file::kInputImagery) + ".jpg"), ignored);
  std::filesystem::remove(dir / public_file::kImagery, ignored);
  std::filesystem::remove(dir / public_file::kViewCrowns, ignored);
  std::filesystem::remove(dir / public_file::kViewBare, ignored);
  std::filesystem::remove(input_dir / (std::string(public_file::kInputInfrared) + ".png"), ignored);
  std::filesystem::remove(input_dir / (std::string(public_file::kInputInfrared) + ".jpg"), ignored);
  std::filesystem::remove(dir / public_file::kPaved, ignored);
  std::filesystem::remove(dir / public_file::kPavedInfo, ignored);
  std::filesystem::remove(dir / public_file::kTreeColours, ignored);
  std::filesystem::remove(dir / public_file::kWorld, ignored);
  std::filesystem::remove(dir / public_file::kSoil, ignored);
  std::filesystem::remove(input_dir / public_file::kInputSoil, ignored);
  std::filesystem::remove(dir / public_file::kZone, ignored);
  std::filesystem::remove(input_dir / public_file::kInputZone, ignored);
  std::filesystem::remove(dir / public_file::kFrost, ignored);
  std::filesystem::remove(input_dir / public_file::kInputFrost, ignored);
  const auto boundary_file = site_dir / boundary_layer_file::kDir / boundary_layer_file::kBoundary;
  std::filesystem::remove(boundary_file, ignored);
  if (!boundary.empty()) {
    {
      std::ofstream out(input_dir / public_file::kInputBoundary, std::ios::binary);
      out << "latitude,longitude\n";
      for (const auto& ll : input.boundary) {
        out << json_num(ll.x(), 12) << ',' << json_num(ll.y(), 12) << '\n';
      }
    }
    std::filesystem::create_directories(boundary_file.parent_path());
    std::ofstream out(boundary_file, std::ios::binary);
    out << "x,y,edge,push_m\n";
    for (const auto& p : boundary) {
      out << fmt(p.x(), 3) << ',' << fmt(p.y(), 3) << ','
          << boundary_edge_name(BoundaryEdge::Edited) << ",0\n";
    }
    log << "seed: the boundary as drawn, " << boundary.size() << " corners, "
        << fmt(signed_area(boundary), 0) << " m^2" << std::endl;
  }
  const auto imagery_file = input_dir / (std::string(public_file::kInputImagery) + imagery_ext);
  if (!input.imagery.empty()) {
    if (!std::filesystem::equivalent(input.imagery, imagery_file, same)) {
      std::filesystem::copy_file(input.imagery, imagery_file,
                                 std::filesystem::copy_options::overwrite_existing);
    }
    std::ofstream out(dir / public_file::kImagery, std::ios::binary);
    out << "{\n  \"file\": "
        << json_quote(std::string(public_file::kInput) + "/" + imagery_file.filename().string())
        << ",\n  \"south\": " << json_num(imagery.south, 12)
        << ", \"west\": " << json_num(imagery.west, 12)
        << ", \"north\": " << json_num(imagery.north, 12)
        << ", \"east\": " << json_num(imagery.east, 12) << ",\n  \"x0\": " << json_num(imagery.x0)
        << ", \"y0\": " << json_num(imagery.y0) << ", \"x1\": " << json_num(imagery.x1)
        << ", \"y1\": " << json_num(imagery.y1) << "\n}\n";
  }

  const auto infrared_file =
      input_dir / (std::string(public_file::kInputInfrared) + infrared_ext);
  if (!input.infrared.empty() &&
      !std::filesystem::equivalent(input.infrared, infrared_file, same)) {
    std::filesystem::copy_file(input.infrared, infrared_file,
                               std::filesystem::copy_options::overwrite_existing);
  }

  // The soil, the hardiness zone and the frost dates: general facts about the site, from
  // answers the app fetched. Any can be missing or unreadable without failing the seed.
  std::optional<SiteSoil> soil;
  if (!input.soil.empty()) {
    try {
      soil = read_soil_survey(input.soil);
      std::filesystem::copy_file(input.soil, input_dir / public_file::kInputSoil,
                                 std::filesystem::copy_options::overwrite_existing);
    } catch (const std::exception& e) {
      soil.reset();
      log << "seed: the soil skipped: " << e.what() << std::endl;
    }
  }
  std::optional<HardinessZone> zone;
  if (!input.zone.empty()) {
    try {
      const HardinessGrid grid = load_hardiness_grid(input.zone);
      if (const auto low = hardiness_low_at(grid, input.latitude, input.longitude)) {
        zone = hardiness_zone(*low);
        std::filesystem::copy_file(input.zone, input_dir / public_file::kInputZone,
                                   std::filesystem::copy_options::overwrite_existing);
      } else {
        log << "seed: the hardiness zone skipped: the tile has no value at the site" << std::endl;
      }
    } catch (const std::exception& e) {
      zone.reset();
      log << "seed: the hardiness zone skipped: " << e.what() << std::endl;
    }
  }
  std::optional<SiteFrost> frost;
  if (!input.frost.empty()) {
    try {
      frost = site_frost(load_frost_cell(input.frost), input.latitude, input.longitude);
      if (frost) {
        std::filesystem::copy_file(input.frost, input_dir / public_file::kInputFrost,
                                   std::filesystem::copy_options::overwrite_existing);
      } else {
        log << "seed: the frost dates skipped: no station within 100 km" << std::endl;
      }
    } catch (const std::exception& e) {
      frost.reset();
      log << "seed: the frost dates skipped: " << e.what() << std::endl;
    }
  }

  // Sources.
  std::vector<PublicDataset> sets;
  PublicDataset l = input.lidar_dataset;
  l.file = std::string(public_file::kInput) + "/" + public_file::kInputLidar;
  l.sha256 = sha256_hex(input_dir / public_file::kInputLidar);
  sets.push_back(l);
  if (!input.footprints.empty()) {
    PublicDataset f = input.footprint_dataset;
    f.file = std::string(public_file::kInput) + "/" + public_file::kInputFootprints;
    f.sha256 = sha256_hex(input_dir / public_file::kInputFootprints);
    sets.push_back(f);
  }
  if (!input.imagery.empty()) {
    PublicDataset im = input.imagery_dataset;
    im.file = std::string(public_file::kInput) + "/" + imagery_file.filename().string();
    im.sha256 = sha256_hex(imagery_file);
    sets.push_back(im);
  }
  if (!input.infrared.empty()) {
    PublicDataset ir = input.infrared_dataset;
    ir.file = std::string(public_file::kInput) + "/" + infrared_file.filename().string();
    ir.sha256 = sha256_hex(infrared_file);
    sets.push_back(ir);
  }
  if (soil) {
    PublicDataset s = input.soil_dataset;
    s.file = std::string(public_file::kInput) + "/" + public_file::kInputSoil;
    s.sha256 = sha256_hex(input_dir / public_file::kInputSoil);
    if (s.captured.empty() && !soil->units.empty()) {
      // The survey's save date, without its time ("9/8/2026 6:28:55 PM").
      const std::string& saved = soil->units.front().saved;
      s.captured = saved.substr(0, saved.find(' '));
    }
    sets.push_back(s);
    save_public_soil(dir, *soil, s);
    if (soil->summary) {
      log << "seed: soil " << soil->summary->unit << " (" << soil->units.size()
          << (soil->units.size() == 1 ? " map unit)" : " map units)") << std::endl;
    } else {
      log << "seed: soil: the survey maps nothing under the boundary" << std::endl;
    }
  }
  if (zone) {
    PublicDataset z = input.zone_dataset;
    z.file = std::string(public_file::kInput) + "/" + public_file::kInputZone;
    z.sha256 = sha256_hex(input_dir / public_file::kInputZone);
    sets.push_back(z);
    save_hardiness_zone(dir, *zone, z);
    log << "seed: hardiness zone " << zone->zone << " (mean extreme low " << fmt(zone->extreme_low_f, 1)
        << " F)" << std::endl;
  }
  if (frost) {
    PublicDataset fr = input.frost_dataset;
    fr.file = std::string(public_file::kInput) + "/" + public_file::kInputFrost;
    fr.sha256 = sha256_hex(input_dir / public_file::kInputFrost);
    sets.push_back(fr);
    save_site_frost(dir, *frost, fr);
    log << "seed: frost dates from " << frost->stations.size()
        << (frost->stations.size() == 1 ? " station" : " stations") << " within "
        << fmt(frost->within_km, 0) << " km" << std::endl;
  }
  {
    std::ofstream out(dir / public_file::kSources, std::ios::binary);
    out << "{\n  \"datasets\": [\n";
    for (std::size_t i = 0; i < sets.size(); ++i) {
      const auto& d = sets[i];
      out << "    {\"id\": " << i + 1 << ", \"role\": " << json_quote(d.role)
          << ", \"name\": " << json_quote(d.name) << ", \"captured\": " << json_quote(d.captured)
          << ",\n     \"licence\": " << json_quote(d.licence)
          << ", \"attribution\": " << json_quote(d.attribution)
          << ",\n     \"file\": " << json_quote(d.file) << ", \"sha256\": " << json_quote(d.sha256)
          << "}" << (i + 1 < sets.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
  }

  // Grids.
  save_height_map(layers.ground, dir / public_file::kGround);
  HeightMap source = layers.ground;
  for (std::size_t i = 0; i < source.heights.size(); ++i) {
    source.heights[i] = static_cast<float>(layers.ground_source[i]);
  }
  save_height_map(source, dir / public_file::kGroundSource);
  save_height_map(layers.canopy_top, dir / public_file::kCanopyTop);
  save_height_map(layers.canopy_base, dir / public_file::kCanopyBase);
  save_height_map(layers.canopy_through, dir / public_file::kCanopyThrough);
  save_height_map(layers.crowns, dir / public_file::kCrowns);

  // Buildings, their roof planes, trees.
  {
    std::ofstream out(dir / public_file::kBuildings, std::ios::binary);
    out << "id,house,area_m2,roof_points,planes,roof_source,flat_height_m,eaves_m,ridge_m,"
           "ground_z,outline\n";
    for (const auto& b : layers.buildings) {
      Eigen::Vector2d c = Eigen::Vector2d::Zero();
      for (const auto& p : b.outline) c += p;
      c /= static_cast<double>(b.outline.size());
      out << b.id << ',' << (b.house ? 1 : 0) << ',' << fmt(b.area, 1) << ',' << b.roof_points
          << ',' << b.planes.size() << ',' << static_cast<int>(b.roof_source) << ','
          << (b.planes.empty() ? fmt(b.flat_height, 2) : "") << ',' << fmt(b.eaves, 2) << ','
          << fmt(b.ridge, 2) << ',' << fmt(layers.ground_at(c.x(), c.y()), 2) << ',';
      for (std::size_t i = 0; i < b.outline.size(); ++i) {
        out << (i ? ";" : "") << fmt(b.outline[i].x(), 2) << ' ' << fmt(b.outline[i].y(), 2);
      }
      out << '\n';
    }
  }
  {
    std::ofstream out(dir / public_file::kRoofPlanes, std::ios::binary);
    out << "building,plane,points,slope_deg,facing_deg,rms_m,center_x,center_y,center_z,normal_x,"
           "normal_y,normal_z\n";
    for (const auto& b : layers.buildings) {
      for (std::size_t i = 0; i < b.planes.size(); ++i) {
        const auto& p = b.planes[i];
        out << b.id << ',' << i + 1 << ',' << p.points << ',' << fmt(p.slope_deg(), 1) << ','
            << fmt(p.facing_deg(), 1) << ',' << fmt(p.rms, 3) << ',' << fmt(p.center.x(), 2) << ','
            << fmt(p.center.y(), 2) << ',' << fmt(p.center.z(), 2) << ',' << fmt(p.normal.x(), 4)
            << ',' << fmt(p.normal.y(), 4) << ',' << fmt(p.normal.z(), 4) << '\n';
      }
    }
  }
  {
    // Each building's RoofOwners: the planes numbered as in roof_planes.csv
    // (1-9, then a-w), "." for none.
    std::ofstream out(dir / public_file::kRoofOwners, std::ios::binary);
    out << "building,x0,y0,cell,width,height,reach,planes\n";
    for (const auto& b : layers.buildings) {
      if (b.owners.empty()) continue;
      out << b.id << ',' << fmt(b.owners.x0, 3) << ',' << fmt(b.owners.y0, 3) << ','
          << fmt(b.owners.cell, 3) << ',' << b.owners.width << ',' << b.owners.height << ','
          << b.owners.reach << ',';
      static constexpr char kDigits[] = "123456789abcdefghijklmnopqrstuvw";
      for (const std::int8_t k : b.owners.plane) out << (k < 0 ? '.' : kDigits[k]);
      out << '\n';
    }
  }
  {
    std::ofstream out(dir / public_file::kTrees, std::ios::binary);
    out << "tree,x,y,height_m,radius_m,area_m2,base_m,through,standalone\n";
    for (std::size_t i = 0; i < layers.trees.size(); ++i) {
      const auto& t = layers.trees[i];
      out << i + 1 << ',' << fmt(t.top.x(), 2) << ',' << fmt(t.top.y(), 2) << ','
          << fmt(t.height, 2) << ',' << fmt(t.radius, 2) << ',' << fmt(t.area, 1) << ','
          << fmt(t.base, 2) << ',' << fmt(t.through, 3) << ',' << (t.standalone ? 1 : 0) << '\n';
    }
  }
  {
    std::ofstream out(dir / public_file::kWalls, std::ios::binary);
    out << "wall,kind,x0,y0,x1,y1,length_m,height_m,first_share,returns\n";
    for (std::size_t i = 0; i < layers.walls.size(); ++i) {
      const auto& wl = layers.walls[i];
      out << i + 1 << ',' << (wl.fence ? "fence" : "wall") << ',' << fmt(wl.a.x(), 2) << ','
          << fmt(wl.a.y(), 2) << ',' << fmt(wl.b.x(), 2) << ',' << fmt(wl.b.y(), 2) << ','
          << fmt(wl.length(), 2) << ',' << fmt(wl.height, 2) << ',' << fmt(wl.first_share, 3)
          << ',' << wl.returns << '\n';
    }
  }
  {
    std::ofstream out(dir / public_file::kShrubs, std::ios::binary);
    out << "shrub,x,y,radius_m,area_m2,height_m\n";
    for (std::size_t i = 0; i < layers.shrubs.size(); ++i) {
      const auto& sh = layers.shrubs[i];
      out << i + 1 << ',' << fmt(sh.center.x(), 2) << ',' << fmt(sh.center.y(), 2) << ','
          << fmt(sh.radius, 2) << ',' << fmt(sh.area, 2) << ',' << fmt(sh.height, 2) << '\n';
    }
  }
  save_glb(public_model(layers), dir / public_file::kModel);

  // How it was made.
  {
    std::ofstream out(dir / public_file::kLayer, std::ios::binary);
    std::size_t standalone = 0;
    for (const auto& t : layers.trees) standalone += t.standalone ? 1 : 0;
    out << "{\n  \"vg_core_version\": " << json_quote(std::string(version_string())) << ",\n"
        << "  \"anchor\": {\"latitude\": " << json_num(layers.anchor.latitude, 10)
        << ", \"longitude\": " << json_num(layers.anchor.longitude, 10)
        << ", \"ground_height_m\": " << json_num(layers.anchor.ground_height, 8) << "},\n"
        << "  \"settings\": {\"half_size_m\": " << json_num(config.half_size)
        << ", \"cell_size_m\": " << json_num(config.cell_size)
        << ", \"min_height_m\": " << json_num(config.min_height)
        << ", \"building_buffer_m\": " << json_num(config.building_buffer)
        << ", \"roof_margin_m\": " << json_num(config.roof_margin)
        << ", \"plane_distance_m\": " << json_num(config.plane_distance)
        << ", \"min_plane_points\": " << config.min_plane_points
        << ", \"min_roof_points\": " << config.min_roof_points
        << ", \"min_tree_top_m\": " << json_num(config.min_tree_top)
        << ", \"min_crown_area_m2\": " << json_num(config.min_crown_area)
        << ", \"standalone_max_radius_m\": " << json_num(config.standalone_max_radius)
        << ", \"low_min_density\": " << json_num(config.low_min_density)
        << ", \"seed\": " << config.seed << "},\n"
        << "  \"counts\": {\"returns\": " << layers.points
        << ", \"ground\": " << layers.ground_points << ", \"roof\": " << layers.roof_points
        << ", \"canopy\": " << layers.canopy_points
        << ", \"buildings\": " << layers.buildings.size() << ", \"trees\": " << layers.trees.size()
        << ", \"standalone_trees\": " << standalone << ", \"walls\": " << layers.walls.size()
        << ", \"shrubs\": " << layers.shrubs.size() << "},\n"
        << "  \"density\": " << json_num(layers.density, 2)
        << ", \"low_objects\": " << (layers.low_objects ? "true" : "false") << "\n}\n";
  }
  log << "seed: wrote " << (site_dir / site_file::kAnchor).string() << " and " << dir.string()
      << std::endl;
  return layers;
}

}  // namespace vg
