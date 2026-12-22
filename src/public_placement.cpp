#include "vg_core/public_placement.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <ostream>
#include <stdexcept>
#include <utility>

#include "vg_core/geo_reference.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// Every k-th, so at most n are left (keeps the order: deterministic).
std::vector<Eigen::Vector3d> thin(const std::vector<Eigen::Vector3d>& points, std::size_t n) {
  if (points.size() <= n || n == 0) return points;
  std::vector<Eigen::Vector3d> out;
  out.reserve(n);
  const double step = static_cast<double>(points.size()) / static_cast<double>(n);
  for (std::size_t i = 0; i < n; ++i) {
    out.push_back(points[static_cast<std::size_t>(static_cast<double>(i) * step)]);
  }
  return out;
}

double median(std::vector<double> v) {
  if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

// Signed distance (m) from p to the polygon's outline: positive outside.
double signed_distance(const std::vector<Eigen::Vector2d>& poly, const Eigen::Vector2d& p) {
  double best = std::numeric_limits<double>::infinity();
  bool inside = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Eigen::Vector2d& a = poly[j];
    const Eigen::Vector2d& b = poly[i];
    const Eigen::Vector2d ab = b - a;
    const double t = std::clamp((p - a).dot(ab) / std::max(ab.squaredNorm(), 1e-12), 0.0, 1.0);
    best = std::min(best, (a + t * ab - p).norm());
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < a.x() + (p.y() - a.y()) * ab.x() / (ab.y() == 0.0 ? 1e-12 : ab.y())) {
      inside = !inside;
    }
  }
  return inside ? -best : best;
}

Eigen::Vector2d place_xy(double yaw, const Eigen::Vector2d& t, const Eigen::Vector3d& p) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * p.x() - s * p.y() + t.x(), s * p.x() + c * p.y() + t.y()};
}

// Nelder-Mead from x0 with the given first steps.
std::vector<double> minimize(const std::function<double(const std::vector<double>&)>& f,
                             const std::vector<double>& x0, const std::vector<double>& steps,
                             int iterations) {
  const std::size_t n = x0.size();
  std::vector<std::vector<double>> pts(n + 1, x0);
  for (std::size_t i = 0; i < n; ++i) pts[i + 1][i] += steps[i];
  std::vector<double> val(n + 1);
  for (std::size_t i = 0; i <= n; ++i) val[i] = f(pts[i]);
  for (int it = 0; it < iterations; ++it) {
    std::vector<std::size_t> order(n + 1);
    for (std::size_t i = 0; i <= n; ++i) order[i] = i;
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return val[a] < val[b]; });
    const std::size_t best = order.front(), worst = order.back(), second = order[n - 1];
    if (std::abs(val[worst] - val[best]) < 1e-7) break;
    std::vector<double> centroid(n, 0.0);
    for (std::size_t i = 0; i <= n; ++i) {
      if (i == worst) continue;
      for (std::size_t k = 0; k < n; ++k) centroid[k] += pts[i][k] / static_cast<double>(n);
    }
    const auto along = [&](double a) {
      std::vector<double> x(n);
      for (std::size_t k = 0; k < n; ++k) x[k] = centroid[k] + a * (pts[worst][k] - centroid[k]);
      return x;
    };
    const std::vector<double> reflected = along(-1.0);
    const double fr = f(reflected);
    if (fr < val[best]) {
      const std::vector<double> expanded = along(-2.0);
      const double fe = f(expanded);
      if (fe < fr) {
        pts[worst] = expanded, val[worst] = fe;
      } else {
        pts[worst] = reflected, val[worst] = fr;
      }
    } else if (fr < val[second]) {
      pts[worst] = reflected, val[worst] = fr;
    } else {
      const std::vector<double> contracted = along(0.5);
      const double fc = f(contracted);
      if (fc < val[worst]) {
        pts[worst] = contracted, val[worst] = fc;
      } else {
        for (std::size_t i = 0; i <= n; ++i) {
          if (i == best) continue;
          for (std::size_t k = 0; k < n; ++k)
            pts[i][k] = pts[best][k] + 0.5 * (pts[i][k] - pts[best][k]);
          val[i] = f(pts[i]);
        }
      }
    }
  }
  return pts[static_cast<std::size_t>(std::min_element(val.begin(), val.end()) - val.begin())];
}

struct Scorer {
  const PublicLayers& layers;
  const std::vector<Eigen::Vector2d>& house;
  const PublicPlacementConfig& config;
  Eigen::Vector2d start_t;
  double start_yaw;

  bool on_grid(const Eigen::Vector2d& p) const {
    const HeightMap& g = layers.ground;
    return p.x() >= g.origin.x() && p.y() >= g.origin.y() &&
           p.x() < g.origin.x() + g.width * g.cell_size &&
           p.y() < g.origin.y() + g.height * g.cell_size;
  }

  // Huber mean of the ground residuals about their median, and that median
  // (the walk's world z to the site's).
  std::pair<double, double> ground(const std::vector<Eigen::Vector3d>& pts, double yaw,
                                   const Eigen::Vector2d& t) const {
    std::vector<double> r;
    r.reserve(pts.size());
    for (const auto& p : pts) {
      const Eigen::Vector2d q = place_xy(yaw, t, p);
      if (!on_grid(q)) continue;
      const double g = layers.ground_at(q.x(), q.y());
      if (std::isfinite(g)) r.push_back(g - p.z());
    }
    if (r.size() < 100) return {10.0, 0.0};
    const double z0 = median(r);
    double sum = 0.0;
    for (const double v : r) {
      const double e = std::abs(v - z0) / config.ground_scale;
      sum += e < 1.0 ? 0.5 * e * e : e - 0.5;
    }
    return {sum / static_cast<double>(r.size()), z0};
  }

  double walls(const std::vector<Eigen::Vector3d>& pts, double yaw, const Eigen::Vector2d& t,
               double eave) const {
    if (pts.empty()) return 0.0;
    double sum = 0.0;
    for (const auto& p : pts) {
      const double d =
          std::min(std::abs(signed_distance(house, place_xy(yaw, t, p)) + eave), config.wall_cap);
      sum += d * d;
    }
    return sum / static_cast<double>(pts.size()) / (config.ground_scale * config.ground_scale) *
           0.5;
  }

  // x: (yaw offset, east, north offsets from the start, eave).
  double operator()(const std::vector<Eigen::Vector3d>& ground_pts,
                    const std::vector<Eigen::Vector3d>& wall_pts,
                    const std::vector<double>& x) const {
    const double eave = std::clamp(x[3], 0.0, config.max_eave);
    const double yaw = start_yaw + x[0];
    const Eigen::Vector2d t = start_t + Eigen::Vector2d(x[1], x[2]);
    return ground(ground_pts, yaw, t).first + walls(wall_pts, yaw, t, eave);
  }
};

std::vector<Eigen::Vector3d> near_house(const std::vector<Eigen::Vector3d>& walls,
                                        const std::vector<Eigen::Vector2d>& house, double yaw,
                                        const Eigen::Vector2d& t, double eave, double gate) {
  std::vector<Eigen::Vector3d> out;
  for (const auto& p : walls) {
    if (std::abs(signed_distance(house, place_xy(yaw, t, p)) + eave) < gate) out.push_back(p);
  }
  return out;
}

}  // namespace

PlacementEvidence placement_evidence(MapPackage& map, const SiteAnchor& anchor,
                                     const PublicPlacementConfig& config) {
  if (!map.volume().has_labels()) {
    throw std::runtime_error("placement: " + map.dir().string() +
                             " has no semantic labels (record with labels, or run vg segment)");
  }
  const double voxel = map.volume().config().voxel_size;
  std::vector<Eigen::Vector3d> ground, structure;
  for (const Eigen::Vector3d& c : map.occupied_centers()) {
    const Eigen::Vector3i v = (c / voxel).array().floor().cast<int>();
    const auto label = map.volume().label_of(v, 2);
    if (!label) continue;
    if (*label == SemanticClass::Ground) ground.push_back(c);
    if (*label == SemanticClass::Structure) structure.push_back(c);
  }
  // The walk's own ground under each structure voxel: its 1 m cells' medians.
  std::map<std::pair<int, int>, std::vector<double>> cells;
  std::vector<double> all;
  for (const auto& p : ground) {
    cells[{static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y()))}].push_back(
        p.z());
    all.push_back(p.z());
  }
  std::map<std::pair<int, int>, double> under;
  for (auto& [k, z] : cells) under[k] = median(z);
  const double base = median(all);
  PlacementEvidence out;
  for (const auto& p : structure) {
    const auto it =
        under.find({static_cast<int>(std::floor(p.x())), static_cast<int>(std::floor(p.y()))});
    const double h = p.z() - (it != under.end() ? it->second : base);
    if (h > config.min_wall_height && h < config.max_wall_height) out.walls.push_back(p);
  }
  out.ground = std::move(ground);
  const auto& geo = map.metadata().geo;
  if (geo && std::isfinite(geo->heading_sigma)) {
    out.has_gps = true;
    out.heading_sigma = geo->heading_sigma;
    out.start.yaw = geo->heading;  // The anchor's frame has heading 0.
    const Eigen::Vector3d e =
        enu_offset(geo->latitude, geo->longitude, 0.0, anchor.latitude, anchor.longitude, 0.0);
    out.start.translation = Eigen::Vector3d(e.x(), e.y(), 0.0);
  }
  return out;
}

PublicPlacement place_on_public_layers(const PublicLayers& layers,
                                       const PlacementEvidence& evidence,
                                       const PublicPlacementConfig& config, std::ostream& log) {
  PublicPlacement out;
  const PublicBuilding* house = layers.house();
  if (!evidence.has_gps) {
    out.problem = "the walk has no GPS to start from";
    return out;
  }
  if (house == nullptr || house->outline.size() < 3) {
    out.problem = "the public layers have no house";
    return out;
  }
  const std::vector<Eigen::Vector2d>& outline = house->outline;
  const Eigen::Vector2d start_t = evidence.start.translation.head<2>();
  const double start_yaw = evidence.start.yaw;
  const Scorer score{layers, outline, config, start_t, start_yaw};

  const std::vector<Eigen::Vector3d> ground = thin(evidence.ground, config.max_points);
  std::vector<Eigen::Vector3d> walls = thin(
      near_house(evidence.walls, outline, start_yaw, start_t, 0.0, config.gate), config.max_points);
  log << "placement: " << evidence.ground.size() << " ground and " << evidence.walls.size()
      << " wall voxels; " << walls.size() << " walls within " << config.gate
      << " m of the house at the GPS placement (heading +-" << evidence.heading_sigma / kDeg
      << " deg)" << std::endl;
  if (evidence.ground.size() < config.min_ground) {
    out.problem = "too little ground (" + std::to_string(evidence.ground.size()) + " voxels)";
    return out;
  }
  if (walls.size() < config.min_walls) {
    out.problem = "too few walls by the house (" + std::to_string(walls.size()) + " voxels)";
    return out;
  }

  // A coarse search on a sample, then Nelder-Mead from the best few.
  const std::vector<Eigen::Vector3d> g_sub = thin(ground, 1500), w_sub = thin(walls, 1500);
  struct Candidate {
    double score;
    std::vector<double> x;
  };
  std::vector<Candidate> best;
  for (double eave = 0.0; eave <= config.max_eave + 1e-9; eave += 0.4) {
    std::vector<Candidate> grid;
    for (double a = -config.span_deg; a <= config.span_deg + 1e-9; a += config.step_deg) {
      for (double dx = -config.span_m; dx <= config.span_m + 1e-9; dx += config.step_m) {
        for (double dy = -config.span_m; dy <= config.span_m + 1e-9; dy += config.step_m) {
          std::vector<double> x = {a * kDeg, dx, dy, eave};
          grid.push_back({score(g_sub, w_sub, x), x});
        }
      }
    }
    const std::size_t keep = std::min<std::size_t>(6, grid.size());
    std::partial_sort(grid.begin(), grid.begin() + static_cast<std::ptrdiff_t>(keep), grid.end(),
                      [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
    best.insert(best.end(), grid.begin(), grid.begin() + static_cast<std::ptrdiff_t>(keep));
  }
  std::sort(best.begin(), best.end(),
            [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
  best.resize(std::min<std::size_t>(best.size(), 8));
  const std::vector<double> steps = {0.01, 0.2, 0.2, 0.1};
  std::vector<Candidate> fits;
  for (const Candidate& c : best) {
    const auto f = [&](const std::vector<double>& x) { return score(ground, walls, x); };
    std::vector<double> x = minimize(f, c.x, steps, 800);
    fits.push_back({f(x), x});
  }
  std::sort(fits.begin(), fits.end(),
            [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
  std::vector<double> x = fits.front().x;

  // Again with only the walls near the fitted house: whatever else stood
  // within the first gate (a porch, a fence) no longer pulls.
  {
    const double eave = std::clamp(x[3], 0.0, config.max_eave);
    const std::vector<Eigen::Vector3d> close =
        thin(near_house(evidence.walls, outline, start_yaw + x[0],
                        start_t + Eigen::Vector2d(x[1], x[2]), eave, config.regate),
             config.max_points);
    if (close.size() >= config.min_walls) {
      walls = close;
      const auto f = [&](const std::vector<double>& v) { return score(ground, walls, v); };
      x = minimize(f, x, steps, 800);
    }
  }
  const auto f = [&](const std::vector<double>& v) { return score(ground, walls, v); };
  out.score = f(x);
  out.eave = std::clamp(x[3], 0.0, config.max_eave);
  const double yaw = start_yaw + x[0];
  const Eigen::Vector2d t = start_t + Eigen::Vector2d(x[1], x[2]);
  out.site_from_world.yaw = std::remainder(yaw, 2.0 * kPi);
  out.site_from_world.translation =
      Eigen::Vector3d(t.x(), t.y(), score.ground(ground, yaw, t).second);
  out.ground_points = ground.size();
  out.wall_points = walls.size();
  for (const Candidate& c : fits) {
    const double deg = std::abs(c.x[0] - fits.front().x[0]) / kDeg;
    const double m = std::hypot(c.x[1] - fits.front().x[1], c.x[2] - fits.front().x[2]);
    if (deg > 3.0 || m > 1.0) {
      out.rival_score = c.score, out.rival_deg = deg, out.rival_m = m;
      break;
    }
  }
  // How far from GPS, at the house's middle.
  Eigen::Vector2d middle = Eigen::Vector2d::Zero();
  for (const auto& p : outline) middle += p / static_cast<double>(outline.size());
  {
    MapTransform gps = evidence.start;
    const Eigen::Vector3d world =
        out.site_from_world.inverse().apply(Eigen::Vector3d(middle.x(), middle.y(), 0.0));
    out.moved_m = (gps.apply(world).head<2>() - middle).norm();
    out.moved_deg = std::remainder(x[0], 2.0 * kPi) / kDeg;
  }

  // The faces the walls touch.
  std::vector<Eigen::Vector2d> placed;
  for (const auto& p : walls) placed.push_back(place_xy(yaw, t, p));
  const bool ccw = [&] {
    double area = 0.0;
    for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++) {
      area += outline[j].x() * outline[i].y() - outline[i].x() * outline[j].y();
    }
    return area > 0.0;
  }();
  for (std::size_t i = 0; i < outline.size(); ++i) {
    HouseFace face;
    face.from = outline[i];
    face.to = outline[(i + 1) % outline.size()];
    const Eigen::Vector2d d = face.to - face.from;
    const double len = d.norm();
    if (len < 1e-6) continue;
    const Eigen::Vector2d u = d / len;
    const Eigen::Vector2d in =
        ccw ? Eigen::Vector2d(-u.y(), u.x()) : Eigen::Vector2d(u.y(), -u.x());
    std::vector<double> inside;
    std::vector<bool> bins(static_cast<std::size_t>(len / 0.5) + 1, false);
    for (const auto& p : placed) {
      const double s = (p - face.from).dot(u);
      const double depth = (p - face.from).dot(in);
      if (s > -0.5 && s < len + 0.5 && std::abs(depth - out.eave) < 0.6) {
        ++face.walls;
        bins[static_cast<std::size_t>(std::clamp(s, 0.0, len) / 0.5)] = true;
      }
      if (s > 0.5 && s < len - 0.5 && std::abs(depth) < 2.0) inside.push_back(depth);
    }
    face.seen = 0.5 * static_cast<double>(std::count(bins.begin(), bins.end(), true));
    if (inside.size() > 30) face.inside = median(inside);
    out.faces.push_back(face);
  }
  for (std::size_t i = 0; i < out.faces.size(); ++i) {
    for (std::size_t j = i + 1; j < out.faces.size(); ++j) {
      const HouseFace &a = out.faces[i], &b = out.faces[j];
      if (a.seen < config.min_face_seen || b.seen < config.min_face_seen) continue;
      const double c = (a.to - a.from).normalized().dot((b.to - b.from).normalized());
      if (std::abs(c) < std::cos(45.0 * kDeg)) out.corner = true;
      if (c < -std::cos(20.0 * kDeg)) out.opposite_faces = true;
    }
  }

  log << "placement: moved " << out.moved_deg << " deg and " << out.moved_m << " m from GPS; eave "
      << out.eave << " m; score " << out.score << "; " << out.wall_points << " walls, "
      << out.ground_points << " ground" << std::endl;
  for (const HouseFace& face : out.faces) {
    const Eigen::Vector2d d = face.to - face.from;
    log << "placement: face " << d.norm() << " m (bearing "
        << std::fmod(std::atan2(d.x(), d.y()) / kDeg + 360.0, 360.0) << " deg): walls along "
        << face.seen << " m";
    if (std::isfinite(face.inside)) log << ", " << face.inside << " m inside";
    log << std::endl;
  }
  if (std::isfinite(out.rival_score)) {
    log << "placement: next best " << out.rival_score << " at " << out.rival_deg << " deg, "
        << out.rival_m << " m away" << std::endl;
  }
  if (!out.corner) {
    out.problem = "the walls don't show a corner of the house: along the face, only GPS places it";
    return out;
  }
  if (!out.opposite_faces) {
    log << "placement: no two opposite faces seen: the eave is assumed from the fit, so the "
           "placement can be off along the corner's diagonal by the eave's error"
        << std::endl;
  }
  out.placed = true;
  return out;
}

}  // namespace vg
