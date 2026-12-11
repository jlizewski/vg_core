#include "vg_core/structures.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <fstream>
#include <locale>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>

#include "vg_core/height_map_io.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/site.hpp"

namespace vg {
namespace {

double quantile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  const double i = q * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(i));
  const auto hi = std::min(v.size() - 1, lo + 1);
  return v[lo] + (i - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

bool cell_of(const HeightMap& map, const Eigen::Vector2d& p, int& x, int& y) {
  if (map.width == 0 || map.cell_size <= 0.0) return false;
  x = static_cast<int>(std::floor((p.x() - map.origin.x()) / map.cell_size));
  y = static_cast<int>(std::floor((p.y() - map.origin.y()) / map.cell_size));
  return x >= 0 && y >= 0 && x < map.width && y < map.height;
}

Eigen::Vector2d center_of(const HeightMap& map, int x, int y) {
  return map.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * map.cell_size;
}

// The ground's height near p: the nearest cell with data within reach (m)
// (a wall's base can be just past where the ground was seen).
std::optional<double> ground_near(const HeightMap& map, const Eigen::Vector2d& p, double reach) {
  int cx = 0, cy = 0;
  if (map.width == 0 || map.cell_size <= 0.0) return std::nullopt;
  cx = static_cast<int>(std::floor((p.x() - map.origin.x()) / map.cell_size));
  cy = static_cast<int>(std::floor((p.y() - map.origin.y()) / map.cell_size));
  const int r = static_cast<int>(std::ceil(reach / map.cell_size));
  std::optional<double> best;
  int best_d = 0;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const int x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= map.width || y >= map.height || !map.has_data(x, y)) continue;
      const int d = dx * dx + dy * dy;
      if (!best || d < best_d) {
        best = map.at(x, y);
        best_d = d;
      }
    }
  }
  return best;
}

}  // namespace

std::vector<RooflineRay> roofline_rays(const DepthFrame& frame,
                                       const Eigen::Isometry3d& world_from_camera,
                                       const RooflineConfig& config) {
  std::vector<RooflineRay> rays;
  if (frame.labels.empty()) return rays;
  const auto& k = frame.intrinsics;
  if (k.fx <= 0.0 || k.fy <= 0.0) return rays;
  const auto sky = static_cast<std::uint8_t>(SemanticClass::Sky);
  const auto structure = static_cast<std::uint8_t>(SemanticClass::Structure);
  for (int u = 0; u < k.width; u += std::max(1, config.column_stride)) {
    for (int v = 1; v < k.height; ++v) {
      if (frame.labels[frame.index(u, v - 1)] != sky || frame.labels[frame.index(u, v)] == sky) {
        continue;
      }
      // The topmost edge of the sky in this column: is structure under it?
      bool found = false;
      for (int g = 0; g <= config.gap && v + g < k.height; ++g) {
        found = found || frame.labels[frame.index(u, v + g)] == structure;
      }
      if (found) {
        RooflineRay r;
        r.origin = world_from_camera.translation();
        r.direction = (world_from_camera.linear() *
                       Eigen::Vector3d((u + 0.5 - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0))
                          .normalized();
        rays.push_back(r);
      }
      break;
    }
  }
  return rays;
}

void save_roofline_rays(const std::vector<RooflineRay>& rays, const std::filesystem::path& path) {
  std::ofstream out(path);
  out.imbue(std::locale::classic());
  out.precision(7);
  out << "t,origin_x,origin_y,origin_z,direction_x,direction_y,direction_z\n";
  for (const RooflineRay& r : rays) {
    out << r.t << ',' << r.origin.x() << ',' << r.origin.y() << ',' << r.origin.z() << ','
        << r.direction.x() << ',' << r.direction.y() << ',' << r.direction.z() << '\n';
  }
  if (!out) throw std::runtime_error("rooflines: cannot write " + path.string());
}

std::vector<RooflineRay> load_roofline_rays(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("rooflines: cannot open " + path.string());
  std::string line;
  std::getline(in, line);
  std::vector<RooflineRay> rays;
  while (std::getline(in, line)) {
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    double v[7];
    char comma = 0;
    bool ok = true;
    for (int i = 0; i < 7 && ok; ++i) {
      ok = static_cast<bool>(row >> v[i]);
      if (ok && i < 6) ok = static_cast<bool>(row >> comma) && comma == ',';
    }
    if (!ok) continue;
    RooflineRay r;
    r.t = v[0];
    r.origin = {v[1], v[2], v[3]};
    r.direction = Eigen::Vector3d(v[4], v[5], v[6]).normalized();
    rays.push_back(r);
  }
  return rays;
}

std::vector<Facade> find_facades(const HeightMap& semantic, const FacadeConfig& config) {
  std::vector<Eigen::Vector2d> cells;
  for (int y = 0; y < semantic.height; ++y) {
    for (int x = 0; x < semantic.width; ++x) {
      if (semantic.has_data(x, y) &&
          static_cast<int>(std::lround(semantic.at(x, y))) == config.structure_class) {
        cells.push_back(center_of(semantic, x, y));
      }
    }
  }
  std::vector<Facade> facades;
  std::vector<bool> used(cells.size(), false);
  std::mt19937 rng(20261205);
  for (int n = 0; n < config.max_facades; ++n) {
    std::vector<std::size_t> left;
    for (std::size_t i = 0; i < cells.size(); ++i) {
      if (!used[i]) left.push_back(i);
    }
    if (left.size() < config.min_cells) break;
    // The best run: the longest contiguous stretch of cells along a line
    // through two of the cells left.
    std::vector<std::size_t> best_run;
    double best_length = 0.0;
    std::uniform_int_distribution<std::size_t> pick(0, left.size() - 1);
    for (int h = 0; h < config.hypotheses; ++h) {
      const Eigen::Vector2d p = cells[left[pick(rng)]];
      const Eigen::Vector2d q = cells[left[pick(rng)]];
      const double d = (q - p).norm();
      if (d < 0.5 || d > 8.0) continue;
      const Eigen::Vector2d u = (q - p) / d;
      const Eigen::Vector2d normal(-u.y(), u.x());
      std::vector<std::pair<double, std::size_t>> on;
      for (const std::size_t i : left) {
        const Eigen::Vector2d r = cells[i] - p;
        if (std::abs(r.dot(normal)) <= config.inlier_distance) on.emplace_back(r.dot(u), i);
      }
      std::sort(on.begin(), on.end());
      std::size_t start = 0;
      for (std::size_t i = 1; i <= on.size(); ++i) {
        if (i == on.size() || on[i].first - on[i - 1].first > config.max_gap) {
          const double length = on[i - 1].first - on[start].first;
          // The run with the most cells (a line a little askew across a
          // wall two cells thick is as long, but has fewer).
          if (i - start >= config.min_cells && length >= config.min_length &&
              i - start > best_run.size()) {
            best_length = length;
            best_run.clear();
            for (std::size_t j = start; j < i; ++j) best_run.push_back(on[j].second);
          }
          start = i;
        }
      }
    }
    if (best_run.empty() || best_length < config.min_length) break;
    // Refit: the run's principal axis, and its extent along it.
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const std::size_t i : best_run) mean += cells[i];
    mean /= static_cast<double>(best_run.size());
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    for (const std::size_t i : best_run) {
      const Eigen::Vector2d r = cells[i] - mean;
      cov += r * r.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
    const Eigen::Vector2d axis = eig.eigenvectors().col(1);
    double lo = 0.0, hi = 0.0;
    bool first = true;
    for (const std::size_t i : best_run) {
      const double t = (cells[i] - mean).dot(axis);
      lo = first ? t : std::min(lo, t);
      hi = first ? t : std::max(hi, t);
      first = false;
      used[i] = true;
    }
    // And every cell left along the refit line, within its extent: the
    // wall's own, not another facade's.
    const Eigen::Vector2d across(-axis.y(), axis.x());
    for (const std::size_t i : left) {
      const Eigen::Vector2d r = cells[i] - mean;
      const double t = r.dot(axis);
      if (std::abs(r.dot(across)) <= config.inlier_distance && t >= lo && t <= hi) used[i] = true;
    }
    Facade f;
    f.a = mean + lo * axis;
    f.b = mean + hi * axis;
    f.cells = best_run.size();
    if (f.length() >= config.min_length) facades.push_back(f);
  }
  std::sort(facades.begin(), facades.end(),
            [](const Facade& a, const Facade& b) { return a.length() > b.length(); });
  for (std::size_t i = 0; i < facades.size(); ++i) facades[i].id = "f" + std::to_string(i + 1);
  return facades;
}

bool cross_facades(const std::vector<Facade>& facades, const RooflineRay& ray, double min_distance,
                   double max_distance, FacadeHit& hit) {
  const Eigen::Vector2d o = ray.origin.head<2>();
  const double horizontal = ray.direction.head<2>().norm();
  if (horizontal < 1e-6) return false;
  const Eigen::Vector2d u = ray.direction.head<2>() / horizontal;
  bool found = false;
  for (std::size_t f = 0; f < facades.size(); ++f) {
    const Eigen::Vector2d a = facades[f].a;
    const Eigen::Vector2d e = facades[f].b - a;
    // o + t u = a + w e.
    const double den = u.x() * (-e.y()) - u.y() * (-e.x());
    if (std::abs(den) < 1e-9) continue;
    const Eigen::Vector2d r = a - o;
    const double t = (r.x() * (-e.y()) - r.y() * (-e.x())) / den;
    const double w = (u.x() * r.y() - u.y() * r.x()) / den;
    if (w < 0.0 || w > 1.0 || t < min_distance || t > max_distance) continue;
    if (found && t >= hit.distance) continue;
    hit.facade = f;
    hit.s = w * e.norm();
    hit.distance = t;
    hit.height = ray.origin.z() + t * ray.direction.z() / horizontal;
    found = true;
  }
  return found;
}

namespace {

// Why a stretch needs a station, if it does ("" if not).
std::string station_reason(const FacadeStretch& st, const StationConfig& config) {
  switch (st.source) {
    case FacadeStretch::Source::Unknown:
      return "unknown";
    case FacadeStretch::Source::Depth:
      // Rays passed over it (the sky seen above): depth reached its top.
      return st.height >= config.depth_reach_height && st.rays < config.min_rays ? "depth" : "";
    case FacadeStretch::Source::Traced:
      return st.walks < config.min_walks || st.q75 - st.q25 > config.max_spread ? "doubtful" : "";
    case FacadeStretch::Source::Edited:
    case FacadeStretch::Source::Carved:
      break;
  }
  return "";
}

bool walkable(const HeightMap& state, const Eigen::Vector2d& p) {
  int x = 0, y = 0;
  if (!cell_of(state, p, x, y) || !state.has_data(x, y)) return false;
  const int v = static_cast<int>(std::lround(state.at(x, y)));
  return v == static_cast<int>(GroundState::Measured) || v == static_cast<int>(GroundState::Filled);
}

}  // namespace

namespace {
std::vector<WallWalkLeg> order_legs(std::vector<WallWalkLeg> legs, double join);
}  // namespace

double WallWalkLeg::length() const {
  double sum = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) sum += (points[i] - points[i - 1]).head<2>().norm();
  return sum;
}

std::vector<WallWalkLeg> plan_wall_walk(const StructureLayer& layer, const HeightMap& ground_state,
                                        const HeightMap& ground, const WallWalkConfig& config) {
  std::vector<WallWalkLeg> legs;
  for (std::size_t fi = 0; fi < layer.facades.size(); ++fi) {
    const Facade& f = layer.facades[fi];
    bool needed = false;
    for (const FacadeStretch& st : layer.stretches[fi]) {
      needed = needed || !station_reason(st, config.stations).empty() ||
               st.rays < config.stations.min_rays;
    }
    if (!needed || f.length() < config.min_facade) continue;
    const Eigen::Vector2d u = (f.b - f.a).normalized();
    const Eigen::Vector2d n(-u.y(), u.x());
    // Points along the facade, `distance` out on each side; the side with
    // more walkable ground.
    std::vector<double> along;
    for (double s = -config.past; s <= f.length() + config.past + 1e-9; s += config.step) {
      along.push_back(s);
    }
    std::vector<Eigen::Vector2d> best;
    std::size_t best_walkable = 0;
    for (const double side : {1.0, -1.0}) {
      std::vector<Eigen::Vector2d> points;
      std::size_t count = 0;
      for (const double s : along) {
        points.push_back(f.a + u * s + n * (side * config.distance));
        count += walkable(ground_state, points.back()) ? 1 : 0;
      }
      if (count > best_walkable) {
        best_walkable = count;
        best = std::move(points);
      }
    }
    if (best_walkable == 0) continue;
    // The longest run of walkable points, across gaps up to max_gap.
    const auto gap_points = static_cast<std::size_t>(std::floor(config.max_gap / config.step));
    std::size_t run_start = 0, run_end = 0, best_start = 0, best_end = 0;
    bool in_run = false;
    std::size_t since = 0;
    for (std::size_t i = 0; i < best.size(); ++i) {
      if (walkable(ground_state, best[i])) {
        if (!in_run) {
          in_run = true;
          run_start = i;
        }
        run_end = i;
        since = 0;
        if (run_end - run_start > best_end - best_start) {
          best_start = run_start;
          best_end = run_end;
        }
      } else if (in_run && ++since > gap_points) {
        in_run = false;
      }
    }
    WallWalkLeg leg;
    leg.facade = f.id;
    for (std::size_t i = best_start; i <= best_end; ++i) {
      const double z = ground_near(ground, best[i], 1.5).value_or(0.0);
      leg.points.emplace_back(best[i].x(), best[i].y(), z);
    }
    if (leg.length() >= config.min_leg) legs.push_back(std::move(leg));
  }
  return order_legs(std::move(legs), config.join);
}

std::vector<WallWalkLeg> plan_boundary_walk(const std::vector<BoundaryVertex>& boundary,
                                            const StructureLayer& layer,
                                            const HeightMap& ground_state, const HeightMap& ground,
                                            const WallWalkConfig& config) {
  const std::size_t n = boundary.size();
  if (n < 3) return {};
  // Counter-clockwise (boundary.hpp), but checked: inside is on the left then.
  double area = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d& a = boundary[i].position;
    const Eigen::Vector2d& b = boundary[(i + 1) % n].position;
    area += a.x() * b.y() - b.x() * a.y();
  }
  const double inward = area >= 0.0 ? 1.0 : -1.0;
  auto near_facade = [&](const Eigen::Vector2d& p) {
    for (const Facade& f : layer.facades) {
      const Eigen::Vector2d e = f.b - f.a;
      const double t = std::clamp((p - f.a).dot(e) / std::max(e.squaredNorm(), 1e-12), 0.0, 1.0);
      if ((f.a + t * e - p).norm() <= config.facade_near) return true;
    }
    return false;
  };
  // Each vertex's walking point, if it's on a structure edge along a facade
  // and the ground there is walkable.
  std::vector<bool> along(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    along[i] = boundary[i].edge == BoundaryEdge::Structure && near_facade(boundary[i].position);
  }
  std::vector<std::optional<Eigen::Vector2d>> points(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (!along[i]) continue;
    const Eigen::Vector2d d =
        boundary[(i + 1) % n].position - boundary[(i + n - 1) % n].position;
    if (d.norm() < 1e-9) continue;
    const Eigen::Vector2d left(-d.y() / d.norm(), d.x() / d.norm());
    const Eigen::Vector2d p = boundary[i].position + left * (inward * config.distance);
    // In an inside corner the offset comes near the other wall: left out, so
    // the path turns the corner `distance` from both.
    bool clear = true;
    for (std::size_t j = 0; j < n && clear; ++j) {
      clear = !along[j] || (boundary[j].position - p).norm() >= 0.8 * config.distance;
    }
    if (clear && walkable(ground_state, p)) points[i] = p;
  }
  // Runs round the loop, across gaps up to max_gap; a run may wrap past the
  // first vertex, so start just after a vertex with no point.
  std::size_t start = 0;
  while (start < n && points[start]) ++start;
  if (start == n) start = 0;
  std::vector<WallWalkLeg> legs;
  WallWalkLeg leg;
  double gap = 0.0;
  auto finish = [&]() {
    if (leg.length() >= config.min_leg) {
      leg.facade = "boundary";
      legs.push_back(std::move(leg));
    }
    leg = WallWalkLeg{};
  };
  for (std::size_t k = 1; k <= n; ++k) {
    const std::size_t i = (start + k) % n;
    const std::size_t prev = (start + k - 1) % n;
    if (!points[i]) {
      gap += (boundary[i].position - boundary[prev].position).norm();
      if (gap > config.max_gap) finish();
      continue;
    }
    gap = 0.0;
    // Inside corners can fold the offset points back on themselves: skip a
    // point that doesn't move on.
    if (!leg.points.empty() &&
        (points[i]->head<2>() - leg.points.back().head<2>()).norm() < 0.5 * config.step) {
      continue;
    }
    const double z = ground_near(ground, *points[i], 1.5).value_or(0.0);
    leg.points.emplace_back(points[i]->x(), points[i]->y(), z);
  }
  finish();
  return order_legs(std::move(legs), config.join);
}

namespace {

// Walking order: the longest first, then the nearest end each time (a leg
// walked backwards if that end is nearer); a leg starting within `join` of
// the last one's end is walked on from it.
std::vector<WallWalkLeg> order_legs(std::vector<WallWalkLeg> legs, double join) {
  std::vector<WallWalkLeg> ordered;
  std::sort(legs.begin(), legs.end(),
            [](const WallWalkLeg& a, const WallWalkLeg& b) { return a.length() > b.length(); });
  std::vector<bool> used(legs.size(), false);
  for (std::size_t k = 0; k < legs.size(); ++k) {
    std::size_t pick = 0;
    bool reverse = false;
    if (ordered.empty()) {
      // The longest, walked towards the rest: ending at its end nearer them.
      pick = 0;
      double front = std::numeric_limits<double>::infinity(), back = front;
      for (std::size_t i = 1; i < legs.size(); ++i) {
        for (const auto* end : {&legs[i].points.front(), &legs[i].points.back()}) {
          front = std::min(front, (legs[0].points.front() - *end).head<2>().norm());
          back = std::min(back, (legs[0].points.back() - *end).head<2>().norm());
        }
      }
      reverse = front < back;
    } else {
      const Eigen::Vector2d at = ordered.back().points.back().head<2>();
      double nearest = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < legs.size(); ++i) {
        if (used[i]) continue;
        const double d0 = (legs[i].points.front().head<2>() - at).norm();
        const double d1 = (legs[i].points.back().head<2>() - at).norm();
        if (std::min(d0, d1) < nearest) {
          nearest = std::min(d0, d1);
          pick = i;
          reverse = d1 < d0;
        }
      }
    }
    used[pick] = true;
    WallWalkLeg leg = legs[pick];
    if (reverse) std::reverse(leg.points.begin(), leg.points.end());
    // Starting near where the last ended: one walk on from it.
    if (!ordered.empty() &&
        (leg.points.front() - ordered.back().points.back()).head<2>().norm() <= join) {
      ordered.back().facade += "+" + leg.facade;
      ordered.back().points.insert(ordered.back().points.end(), leg.points.begin(),
                                   leg.points.end());
    } else {
      ordered.push_back(std::move(leg));
    }
  }
  return ordered;
}

}  // namespace

std::vector<Station> plan_stations(const StructureLayer& layer, const HeightMap& ground_state,
                                   const StationConfig& config) {
  std::vector<Station> stations;
  for (std::size_t fi = 0; fi < layer.facades.size(); ++fi) {
    const Facade& f = layer.facades[fi];
    const Eigen::Vector2d u = (f.b - f.a).normalized();
    const Eigen::Vector2d normal(-u.y(), u.x());
    const auto& stretches = layer.stretches[fi];
    // Runs of stretches needing a station, the worst reason for the run.
    std::size_t i = 0;
    while (i < stretches.size()) {
      if (station_reason(stretches[i], config).empty()) {
        ++i;
        continue;
      }
      Station st;
      st.facade = f.id;
      st.s_from = stretches[i].s_from;
      double expected = 0.0;
      std::string reason;
      std::size_t j = i;
      while (j < stretches.size() && !station_reason(stretches[j], config).empty() &&
             stretches[j].s_to - st.s_from <= config.max_run + 1e-9) {
        const std::string r = station_reason(stretches[j], config);
        reason = reason == "unknown" || r == "unknown" ? "unknown" : reason.empty() ? r : reason;
        expected = std::max(expected, stretches[j].source == FacadeStretch::Source::Unknown
                                          ? config.assumed_height
                                          : stretches[j].height);
        st.s_to = stretches[j].s_to;
        ++j;
      }
      i = std::max(j, i + 1);
      if (st.s_to - st.s_from < config.min_run) continue;
      st.reason = reason;
      st.expected = std::max(expected, config.assumed_height * 0.5);
      const double back = std::clamp(st.expected, config.min_distance, config.max_distance);
      const Eigen::Vector2d middle = f.a + u * 0.5 * (st.s_from + st.s_to);
      // The nearest walkable spot at about that distance, either side,
      // shifting a little along the facade and nearer or farther.
      bool found = false;
      double best = std::numeric_limits<double>::infinity();
      for (const double side : {1.0, -1.0}) {
        for (const double dd : {0.0, 1.0, -1.0, 2.0}) {
          for (const double along : {0.0, 1.0, -1.0}) {
            const double d = back + dd;
            if (d < config.min_distance - 1e-9 || d > config.max_distance + 1e-9) continue;
            const Eigen::Vector2d p = middle + side * normal * d + u * along;
            if (!walkable(ground_state, p)) continue;
            const double cost = std::abs(dd) + std::abs(along);
            if (cost < best) {
              best = cost;
              st.position = p;
              found = true;
            }
          }
        }
      }
      if (!found) continue;
      const Eigen::Vector2d to = middle - st.position;
      st.distance = to.norm();
      st.heading = std::atan2(to.y(), to.x());
      st.look_up = std::atan2(st.expected - config.phone_height, st.distance);
      stations.push_back(st);
    }
  }
  // Unknown first, then depth, then doubtful; longer runs first.
  const auto rank = [](const std::string& r) { return r == "unknown" ? 0 : r == "depth" ? 1 : 2; };
  std::stable_sort(stations.begin(), stations.end(), [&](const Station& a, const Station& b) {
    if (rank(a.reason) != rank(b.reason)) return rank(a.reason) < rank(b.reason);
    return a.s_to - a.s_from > b.s_to - b.s_from;
  });
  if (static_cast<int>(stations.size()) > config.max_stations) {
    stations.resize(static_cast<std::size_t>(config.max_stations));
  }
  for (std::size_t k = 0; k < stations.size(); ++k) stations[k].id = "s" + std::to_string(k + 1);
  return stations;
}

namespace {

std::vector<std::string> split_row(const std::string& line) {
  std::vector<std::string> out;
  std::string field;
  std::istringstream row(line);
  while (std::getline(row, field, ',')) out.push_back(field);
  if (!line.empty() && line.back() == ',') out.emplace_back();
  return out;
}

double number(const std::string& s, const std::string& where) {
  std::istringstream in(s);
  in.imbue(std::locale::classic());
  double v = 0.0;
  if (!(in >> v)) throw std::runtime_error("structures: '" + s + "' isn't a number in " + where);
  return v;
}

FacadeStretch::Source source_of(const std::string& name) {
  if (name == "carved") return FacadeStretch::Source::Carved;
  if (name == "traced") return FacadeStretch::Source::Traced;
  if (name == "depth") return FacadeStretch::Source::Depth;
  if (name == "edited") return FacadeStretch::Source::Edited;
  return FacadeStretch::Source::Unknown;
}

}  // namespace

StructureLayer load_structure_layer(const std::filesystem::path& site_dir) {
  StructureLayer layer;
  const auto dir = site_dir / structure_layer_file::kDir;
  std::ifstream facades(dir / structure_layer_file::kFacades);
  if (!facades) return layer;
  std::string line;
  std::getline(facades, line);
  std::map<std::string, std::size_t> index;
  while (std::getline(facades, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto f = split_row(line);
    if (f.size() < 7) continue;
    Facade facade;
    facade.id = f[0];
    facade.a = {number(f[1], "facades.csv"), number(f[2], "facades.csv")};
    facade.b = {number(f[3], "facades.csv"), number(f[4], "facades.csv")};
    facade.cells = static_cast<std::size_t>(number(f[6], "facades.csv"));
    index[facade.id] = layer.facades.size();
    layer.facades.push_back(facade);
  }
  layer.stretches.resize(layer.facades.size());
  std::ifstream stretches(dir / structure_layer_file::kStretches);
  std::getline(stretches, line);
  while (std::getline(stretches, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto f = split_row(line);
    if (f.size() < 10) continue;
    const auto it = index.find(f[0]);
    if (it == index.end()) continue;
    FacadeStretch st;
    st.s_from = number(f[1], "stretches.csv");
    st.s_to = number(f[2], "stretches.csv");
    st.source = source_of(f[3]);
    st.height = number(f[4], "stretches.csv");
    st.q25 = number(f[5], "stretches.csv");
    st.q75 = number(f[6], "stretches.csv");
    st.hits = static_cast<std::size_t>(number(f[7], "stretches.csv"));
    st.walks = static_cast<std::size_t>(number(f[8], "stretches.csv"));
    st.depth_height = number(f[9], "stretches.csv");
    if (f.size() > 10) st.edit = f[10];
    if (f.size() > 13) {
      st.roof = number(f[11], "stretches.csv");
      st.roof_back = number(f[12], "stretches.csv");
      st.rays = static_cast<std::size_t>(number(f[13], "stretches.csv"));
    }
    layer.stretches[it->second].push_back(st);
  }
  return layer;
}

std::vector<WallWalkLeg> load_wall_walk(const std::filesystem::path& site_dir) {
  std::vector<WallWalkLeg> legs;
  std::ifstream in(site_dir / structure_layer_file::kDir / structure_layer_file::kWallWalk);
  if (!in) return legs;
  std::string line;
  std::getline(in, line);
  long current = -1;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto f = split_row(line);
    if (f.size() < 5) continue;
    const long leg = static_cast<long>(number(f[0], "wall_walk.csv"));
    if (leg != current) {
      current = leg;
      legs.emplace_back();
      legs.back().facade = f[1];
    }
    legs.back().points.emplace_back(number(f[2], "wall_walk.csv"), number(f[3], "wall_walk.csv"),
                                    number(f[4], "wall_walk.csv"));
  }
  return legs;
}

std::vector<Station> load_stations(const std::filesystem::path& site_dir) {
  std::vector<Station> stations;
  std::ifstream in(site_dir / structure_layer_file::kDir / structure_layer_file::kStations);
  if (!in) return stations;
  std::string line;
  std::getline(in, line);
  constexpr double kDeg = 3.14159265358979323846 / 180.0;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto f = split_row(line);
    if (f.size() < 11) continue;
    Station s;
    s.id = f[0];
    s.position = {number(f[1], "stations.csv"), number(f[2], "stations.csv")};
    s.heading = number(f[3], "stations.csv") * kDeg;
    s.distance = number(f[4], "stations.csv");
    s.look_up = number(f[5], "stations.csv") * kDeg;
    s.expected = number(f[6], "stations.csv");
    s.facade = f[7];
    s.s_from = number(f[8], "stations.csv");
    s.s_to = number(f[9], "stations.csv");
    s.reason = f[10];
    stations.push_back(s);
  }
  return stations;
}

LiveRooflines::LiveRooflines(StructureLayer layer, std::vector<Station> stations, HeightMap ground,
                             const MapTransform& site_from_world, const StructureConfig& config)
    : layer_(std::move(layer)),
      ground_(std::move(ground)),
      site_from_world_(site_from_world),
      config_(config) {
  const MapTransform world_from_site = site_from_world_.inverse();
  const auto to_world = [&](const Eigen::Vector2d& p) {
    const double z = ground_near(ground_, p, 1.0).value_or(0.0);
    return world_from_site.apply(Eigen::Vector3d(p.x(), p.y(), z));
  };
  for (std::size_t fi = 0; fi < layer_.facades.size(); ++fi) {
    const Facade& f = layer_.facades[fi];
    const Eigen::Vector2d u = (f.b - f.a).normalized();
    first_.push_back(stretches_.size());
    for (const FacadeStretch& st : layer_.stretches[fi]) {
      Stretch s;
      s.facade = fi;
      s.from = to_world(f.a + u * st.s_from);
      s.to = to_world(f.a + u * st.s_to);
      s.height = st.height;
      s.source = st.source;
      stretches_.push_back(s);
    }
  }
  live_.resize(stretches_.size());
  for (const Station& st : stations) {
    WorldStation w;
    w.station = st;
    for (std::size_t fi = 0; fi < layer_.facades.size(); ++fi) {
      if (layer_.facades[fi].id != st.facade) continue;
      w.facade = fi;
      const Facade& f = layer_.facades[fi];
      w.target = to_world(f.a + (f.b - f.a).normalized() * 0.5 * (st.s_from + st.s_to));
    }
    w.position = to_world(st.position);
    w.heading = st.heading - site_from_world_.yaw;
    stations_.push_back(w);
  }
}

LiveRooflines LiveRooflines::for_site(const std::filesystem::path& site_dir,
                                      const std::string& tracking_frame,
                                      const StructureConfig& config) {
  StructureLayer layer = load_structure_layer(site_dir);
  if (layer.facades.empty()) {
    throw std::runtime_error("structures: " + site_dir.string() +
                             " has no facades yet (vg site structures)");
  }
  const std::optional<MapTransform> placement =
      Site(site_dir).placement_of_tracking_frame(tracking_frame);
  if (!placement) {
    throw std::runtime_error("structures: no walk of " + site_dir.string() +
                             " was recorded in tracking frame '" + tracking_frame +
                             "', so this one can't be placed in the site while it runs");
  }
  const auto ground_file = site_dir / ground_layer_file::kDir / ground_layer_file::kHeights;
  HeightMap ground;
  if (std::filesystem::is_regular_file(ground_file)) ground = load_height_map(ground_file);
  return LiveRooflines(std::move(layer), load_stations(site_dir), std::move(ground), *placement,
                       config);
}

void LiveRooflines::add_frame(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera) {
  for (const RooflineRay& world : roofline_rays(frame, world_from_camera)) {
    const RooflineRay ray = to_site(world, site_from_world_);
    FacadeHit hit;
    if (!cross_facades(layer_.facades, ray, config_.min_distance, config_.max_distance, hit)) {
      continue;
    }
    const Facade& f = layer_.facades[hit.facade];
    const auto g = ground_near(ground_, f.a + (f.b - f.a).normalized() * hit.s, 1.0);
    if (!g) continue;
    const double h = hit.height - *g;
    if (h < config_.min_height) continue;
    const auto& stretches = layer_.stretches[hit.facade];
    for (std::size_t k = 0; k < stretches.size(); ++k) {
      if (hit.s >= stretches[k].s_from && hit.s < stretches[k].s_to + 1e-9) {
        live_[first_[hit.facade] + k].push_back(h);
        ++rays_;
        dirty_ = true;
        break;
      }
    }
  }
}

const std::vector<LiveRooflines::Stretch>& LiveRooflines::stretches() {
  if (dirty_) {
    for (std::size_t i = 0; i < stretches_.size(); ++i) {
      stretches_[i].live_hits = live_[i].size();
      stretches_[i].live_height = live_[i].empty() ? 0.0 : quantile(live_[i], 0.5);
    }
    dirty_ = false;
  }
  return stretches_;
}

RooflineRay to_site(const RooflineRay& ray, const MapTransform& site_from_map) {
  RooflineRay r = ray;
  r.origin = site_from_map.apply(ray.origin);
  const Eigen::Vector2d d =
      Eigen::Rotation2Dd(site_from_map.yaw).toRotationMatrix() * ray.direction.head<2>();
  r.direction = Eigen::Vector3d(d.x(), d.y(), ray.direction.z());
  return r;
}

const char* stretch_source_name(FacadeStretch::Source source) {
  switch (source) {
    case FacadeStretch::Source::Traced:
      return "traced";
    case FacadeStretch::Source::Depth:
      return "depth";
    case FacadeStretch::Source::Edited:
      return "edited";
    case FacadeStretch::Source::Carved:
      return "carved";
    case FacadeStretch::Source::Unknown:
      break;
  }
  return "unknown";
}

namespace {

bool inside(const std::vector<Eigen::Vector2d>& polygon, const Eigen::Vector2d& p) {
  bool in = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Eigen::Vector2d& a = polygon[i];
    const Eigen::Vector2d& b = polygon[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      in = !in;
    }
  }
  return in;
}

// The nearest point to p of the polyline's segments running within 30
// degrees of direction u (a facade's: a line drawn along one wall doesn't set
// the wall it meets at a corner): its distance (infinite if none), and the
// height there, interpolated between the points' heights.
std::pair<double, double> nearest_on(const GroundEdit& line, const Eigen::Vector2d& p,
                                     const Eigen::Vector2d& u) {
  constexpr double kCos30 = 0.8660254037844386;
  double best = std::numeric_limits<double>::infinity();
  double height = 0.0;
  for (std::size_t i = 0; i + 1 < line.polygon.size(); ++i) {
    const Eigen::Vector2d a = line.polygon[i];
    const Eigen::Vector2d e = line.polygon[i + 1] - a;
    const double len2 = e.squaredNorm();
    if (len2 <= 0.0 || std::abs(e.dot(u)) < kCos30 * std::sqrt(len2)) continue;
    const double w = std::clamp((p - a).dot(e) / len2, 0.0, 1.0);
    const double d = (a + w * e - p).norm();
    if (d < best) {
      best = d;
      height = line.heights[i] + w * (line.heights[i + 1] - line.heights[i]);
    }
  }
  return {best, height};
}

}  // namespace


const char* facade_kind_name(Facade::Kind kind) {
  switch (kind) {
    case Facade::Kind::Wall:
      return "wall";
    case Facade::Kind::Raised:
      return "raised";
    case Facade::Kind::Label:
      break;
  }
  return "label";
}

double WallColumns::filled(int x, int y) const {
  std::uint64_t bits = at(x, y);
  int n = 0;
  while (bits != 0) {
    bits &= bits - 1;
    ++n;
  }
  return static_cast<double>(n) * bin;
}

double WallColumns::top(int x, int y) const {
  const std::uint64_t bits = at(x, y);
  if (bits == 0) return 0.0;
  int b = 63;
  while (((bits >> b) & 1U) == 0) --b;
  return low + (b + 1) * bin;
}

WallColumns wall_columns(const std::vector<std::vector<Eigen::Vector3d>>& walks,
                         const HeightMap& ground, const WallConfig& config) {
  WallColumns c;
  if (ground.width == 0 || ground.cell_size <= 0.0) return c;
  const int m = static_cast<int>(std::ceil(config.margin / ground.cell_size));
  c.cell_size = ground.cell_size;
  c.width = ground.width + 2 * m;
  c.height = ground.height + 2 * m;
  c.origin = ground.origin - Eigen::Vector2d::Constant(m * ground.cell_size);
  c.low = config.low;
  c.bin = config.bin;
  c.bins = std::min(64, static_cast<int>(std::lround((config.high - config.low) / config.bin)));
  const auto cells = static_cast<std::size_t>(c.width) * static_cast<std::size_t>(c.height);
  c.occupied.assign(cells, 0);
  // The ground per cell: the layer's, else the nearest known (breadth first).
  std::vector<double> g(cells, std::numeric_limits<double>::quiet_NaN());
  std::vector<std::size_t> queue;
  for (int y = 0; y < ground.height; ++y) {
    for (int x = 0; x < ground.width; ++x) {
      if (!ground.has_data(x, y)) continue;
      const std::size_t i = static_cast<std::size_t>(y + m) * static_cast<std::size_t>(c.width) +
                            static_cast<std::size_t>(x + m);
      g[i] = ground.at(x, y);
      queue.push_back(i);
    }
  }
  for (std::size_t q = 0; q < queue.size(); ++q) {
    const std::size_t i = queue[q];
    const int x = static_cast<int>(i % static_cast<std::size_t>(c.width));
    const int y = static_cast<int>(i / static_cast<std::size_t>(c.width));
    const int steps[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& d : steps) {
      const int nx = x + d[0], ny = y + d[1];
      if (nx < 0 || ny < 0 || nx >= c.width || ny >= c.height) continue;
      const std::size_t n = static_cast<std::size_t>(ny) * static_cast<std::size_t>(c.width) +
                            static_cast<std::size_t>(nx);
      if (std::isnan(g[n])) {
        g[n] = g[i];
        queue.push_back(n);
      }
    }
  }
  for (const auto& walk : walks) {
    for (const Eigen::Vector3d& p : walk) {
      const int x = static_cast<int>(std::floor((p.x() - c.origin.x()) / c.cell_size));
      const int y = static_cast<int>(std::floor((p.y() - c.origin.y()) / c.cell_size));
      if (x < 0 || y < 0 || x >= c.width || y >= c.height) continue;
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(c.width) +
                            static_cast<std::size_t>(x);
      if (std::isnan(g[i])) continue;
      const double h = p.z() - g[i];
      const int b = static_cast<int>(std::floor((h - c.low) / c.bin));
      if (b < 0 || b >= c.bins) continue;
      c.occupied[i] |= std::uint64_t{1} << b;
    }
  }
  return c;
}

namespace {

struct WallCell {
  Eigen::Vector2d p;
  std::uint64_t bits = 0;
};

// How peaky the cells' histogram across direction theta is.
double peakiness(const std::vector<WallCell>& cells, double theta, double bin) {
  const Eigen::Vector2d n(std::cos(theta), std::sin(theta));
  std::map<long, int> h;
  for (const WallCell& c : cells) ++h[static_cast<long>(std::floor(c.p.dot(n) / bin))];
  double score = 0.0;
  for (const auto& [_, k] : h) score += static_cast<double>(k) * k;
  return score;
}

// Share of the bins from h0 to h1 (m over the ground) occupied, over the
// cells that hold anything.
double fill_share(const std::vector<WallCell>& cells, const WallColumns& c, double h0, double h1) {
  const int b0 = std::max(0, static_cast<int>(std::lround((h0 - c.low) / c.bin)));
  const int b1 = std::min(c.bins, static_cast<int>(std::lround((h1 - c.low) / c.bin)));
  if (b1 <= b0) return 0.0;
  double sum = 0.0;
  std::size_t n = 0;
  for (const WallCell& cell : cells) {
    if (cell.bits == 0) continue;
    int k = 0;
    for (int b = b0; b < b1; ++b) k += ((cell.bits >> b) & 1U) != 0 ? 1 : 0;
    sum += static_cast<double>(k) / (b1 - b0);
    ++n;
  }
  return n > 0 ? sum / static_cast<double>(n) : 0.0;
}

}  // namespace

std::vector<Facade> find_walls(const WallColumns& columns, const HeightMap& semantic,
                               const WallConfig& config) {
  const auto plant = static_cast<int>(SemanticClass::Plant);
  const auto tree = static_cast<int>(SemanticClass::Tree);
  std::vector<WallCell> cells;
  for (int y = 0; y < columns.height; ++y) {
    for (int x = 0; x < columns.width; ++x) {
      if (columns.filled(x, y) < config.min_filled - 1e-9) continue;
      const Eigen::Vector2d p =
          columns.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * columns.cell_size;
      int sx = 0, sy = 0;
      if (cell_of(semantic, p, sx, sy) && semantic.has_data(sx, sy)) {
        const int k = static_cast<int>(std::lround(semantic.at(sx, sy)));
        if (k == plant || k == tree) continue;
      }
      cells.push_back({p, columns.at(x, y)});
    }
  }
  std::vector<Facade> walls;
  if (cells.size() < config.min_cells) return walls;
  constexpr double kPi = 3.14159265358979323846;
  double theta = 0.0, best = -1.0;
  for (int i = 0; i < 180; ++i) {
    const double t = i * 0.5 * kPi / 180.0;
    const double score =
        peakiness(cells, t, config.peak_bin) + peakiness(cells, t + kPi / 2, config.peak_bin);
    if (score > best) {
      best = score;
      theta = t;
    }
  }
  struct Candidate {
    Facade facade;
    std::vector<WallCell> cells;
  };
  std::vector<Candidate> found;
  for (const double t : {theta, theta + kPi / 2}) {
    const Eigen::Vector2d n(std::cos(t), std::sin(t));
    const Eigen::Vector2d u(-n.y(), n.x());
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const WallCell& c : cells) {
      lo = std::min(lo, c.p.dot(n));
      hi = std::max(hi, c.p.dot(n));
    }
    const double start = lo - config.peak_bin;
    const auto bins = static_cast<std::size_t>(std::ceil((hi - start) / config.peak_bin)) + 2;
    std::vector<double> h(bins, 0.0);
    for (const WallCell& c : cells) {
      h[static_cast<std::size_t>((c.p.dot(n) - start) / config.peak_bin)] += 1.0;
    }
    std::vector<double> smooth(bins, 0.0);
    for (std::size_t i = 1; i + 1 < bins; ++i) smooth[i] = (h[i - 1] + 2.0 * h[i] + h[i + 1]) / 4.0;
    for (std::size_t i = 1; i + 1 < bins; ++i) {
      if (smooth[i] < config.min_peak || smooth[i] < smooth[i - 1] || smooth[i] < smooth[i + 1]) {
        continue;
      }
      const double centre = start + (static_cast<double>(i) + 0.5) * config.peak_bin;
      std::vector<const WallCell*> band;
      std::vector<double> across;
      for (const WallCell& c : cells) {
        if (std::abs(c.p.dot(n) - centre) <= config.band) {
          band.push_back(&c);
          across.push_back(c.p.dot(n));
        }
      }
      if (band.size() < config.min_cells) continue;
      const double mid = quantile(across, 0.5);
      std::sort(band.begin(), band.end(),
                [&](const WallCell* x, const WallCell* y) { return x->p.dot(u) < y->p.dot(u); });
      std::size_t run = 0;
      for (std::size_t k = 1; k <= band.size(); ++k) {
        if (k < band.size() && band[k]->p.dot(u) - band[k - 1]->p.dot(u) <= config.max_gap) continue;
        const double s0 = band[run]->p.dot(u), s1 = band[k - 1]->p.dot(u);
        if (s1 - s0 >= config.min_length && k - run >= config.min_cells) {
          Candidate cand;
          cand.facade.a = n * mid + u * s0;
          cand.facade.b = n * mid + u * s1;
          cand.facade.cells = k - run;
          for (std::size_t j = run; j < k; ++j) cand.cells.push_back(*band[j]);
          found.push_back(std::move(cand));
        }
        run = k;
      }
    }
  }
  // Parallel walls nearer than same_wall that overlap are one: the one fit
  // to more cells.
  std::sort(found.begin(), found.end(), [](const Candidate& x, const Candidate& y) {
    return x.facade.cells > y.facade.cells;
  });
  std::vector<Candidate> kept;
  for (Candidate& c : found) {
    const Eigen::Vector2d cu = (c.facade.b - c.facade.a).normalized();
    bool same = false;
    for (const Candidate& k : kept) {
      const Eigen::Vector2d ku = (k.facade.b - k.facade.a).normalized();
      if (std::abs(cu.dot(ku)) < 0.99) continue;
      const Eigen::Vector2d kn(-ku.y(), ku.x());
      if (std::abs((c.facade.a - k.facade.a).dot(kn)) >= config.same_wall) continue;
      double s0 = (c.facade.a - k.facade.a).dot(ku), s1 = (c.facade.b - k.facade.a).dot(ku);
      if (s0 > s1) std::swap(s0, s1);
      if (s1 > -0.5 && s0 < k.facade.length() + 0.5) {
        same = true;
        break;
      }
    }
    if (!same) kept.push_back(std::move(c));
  }
  std::sort(kept.begin(), kept.end(), [](const Candidate& x, const Candidate& y) {
    return x.facade.length() > y.facade.length();
  });
  const auto classify = [&](Facade& f, const std::vector<WallCell>& cells) {
    f.fill_low = fill_share(cells, columns, 0.5, 1.5);
    f.fill_mid = fill_share(cells, columns, 1.5, 2.5);
    f.fill_top = fill_share(cells, columns, 3.2, 4.0);
    f.kind = f.fill_low < config.raised_ratio * f.fill_mid && f.fill_top < config.raised_top
                 ? Facade::Kind::Raised
                 : Facade::Kind::Wall;
  };
  // Each cut where its kind changes (a deck along a house's wall), per piece
  // of kind_piece along it; pieces too short to stand alone join the one
  // before.
  for (const Candidate& c : kept) {
    const Eigen::Vector2d a = c.facade.a;
    const Eigen::Vector2d u = (c.facade.b - c.facade.a).normalized();
    const double length = c.facade.length();
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / config.kind_piece)));
    std::vector<std::vector<WallCell>> by_piece(static_cast<std::size_t>(pieces));
    for (const WallCell& w : c.cells) {
      const int k = std::clamp(static_cast<int>((w.p - a).dot(u) / config.kind_piece), 0, pieces - 1);
      by_piece[static_cast<std::size_t>(k)].push_back(w);
    }
    std::vector<Facade::Kind> kinds;
    for (const auto& piece : by_piece) {
      Facade f;
      classify(f, piece);
      kinds.push_back(piece.size() < 3 && !kinds.empty() ? kinds.back() : f.kind);
    }
    int start = 0;
    for (int k = 1; k <= pieces; ++k) {
      if (k < pieces && kinds[static_cast<std::size_t>(k)] == kinds[static_cast<std::size_t>(start)]) continue;
      const double s0 = start * config.kind_piece;
      const double s1 = std::min(length, k * config.kind_piece);
      // Too short alone: carried on with the next run instead.
      if (s1 - s0 < config.min_length && k < pieces) continue;
      Facade f;
      f.a = a + u * s0;
      f.b = a + u * s1;
      std::vector<WallCell> run;
      for (int j = start; j < k; ++j) {
        run.insert(run.end(), by_piece[static_cast<std::size_t>(j)].begin(),
                   by_piece[static_cast<std::size_t>(j)].end());
      }
      f.cells = run.size();
      classify(f, run);
      if (f.length() >= config.min_length && f.cells >= config.min_cells) walls.push_back(f);
      start = k;
    }
  }
  std::sort(walls.begin(), walls.end(),
            [](const Facade& x, const Facade& y) { return x.length() > y.length(); });
  for (std::size_t i = 0; i < walls.size(); ++i) walls[i].id = "f" + std::to_string(i + 1);
  return walls;
}

namespace {

// A facade's carved grid: s along it (0..length), e from -before in front
// to behind into it; the lowest ray over each cell, and how many rays
// crossed it; and per s cell, the rays that passed over the wall's line.
struct Carved {
  bool ok = false;
  Eigen::Vector2d u, n;  // n points from the front into the structure.
  int ns = 0, ne = 0;
  std::vector<double> top;
  std::vector<int> hits;
  std::vector<int> over;
  double at(int s, int e) const { return top[static_cast<std::size_t>(s * ne + e)]; }
  int hit(int s, int e) const { return hits[static_cast<std::size_t>(s * ne + e)]; }
};

Carved carve(const Facade& f, const std::vector<WalkRooflines>& walks, const CarveConfig& config) {
  Carved c;
  const double length = f.length();
  if (length <= 0.0) return c;
  c.u = (f.b - f.a) / length;
  c.n = Eigen::Vector2d(-c.u.y(), c.u.x());
  // The front: where the cameras near it were.
  std::vector<double> sides;
  for (const WalkRooflines& w : walks) {
    for (const RooflineRay& r : w.rays) {
      const Eigen::Vector2d q = r.origin.head<2>() - f.a;
      const double s = q.dot(c.u), e = q.dot(c.n);
      if (s >= 0.0 && s <= length && std::abs(e) < config.front_reach) sides.push_back(e);
    }
  }
  if (sides.empty()) return c;
  if (quantile(sides, 0.5) > 0.0) c.n = -c.n;
  c.ns = std::max(1, static_cast<int>(std::ceil(length / config.cell)));
  c.ne = static_cast<int>(std::ceil((config.before + config.behind) / config.cell));
  const auto cells = static_cast<std::size_t>(c.ns) * static_cast<std::size_t>(c.ne);
  c.top.assign(cells, std::numeric_limits<double>::infinity());
  c.hits.assign(cells, 0);
  c.over.assign(static_cast<std::size_t>(c.ns), 0);
  const double step = config.cell / 2.0;
  for (const WalkRooflines& w : walks) {
    for (const RooflineRay& r : w.rays) {
      const Eigen::Vector3d d = r.direction.normalized();
      const double towards = d.head<2>().dot(c.n);  // Horizontal speed into it.
      const double e0 = (r.origin.head<2>() - f.a).dot(c.n);
      if (d.z() <= 0.0 || towards <= 1e-6 || e0 >= 0.0) continue;
      const double tw = -e0 / towards;
      const Eigen::Vector3d pw = r.origin + tw * d;
      const double sw = (pw.head<2>() - f.a).dot(c.u);
      if (sw < 0.0 || sw > length || tw * d.head<2>().norm() > config.max_distance) continue;
      c.over[static_cast<std::size_t>(std::min(c.ns - 1, static_cast<int>(sw / config.cell)))] += 1;
      for (double e = std::max(e0, -config.before); e < config.behind; e += step) {
        const Eigen::Vector3d p = r.origin + ((e - e0) / towards) * d;
        const double s = (p.head<2>() - f.a).dot(c.u);
        const int si = static_cast<int>(std::floor(s / config.cell));
        const int ei = static_cast<int>(std::floor((e + config.before) / config.cell));
        if (si < 0 || si >= c.ns || ei < 0 || ei >= c.ne) continue;
        const std::size_t i = static_cast<std::size_t>(si * c.ne + ei);
        c.top[i] = std::min(c.top[i], p.z());
        c.hits[i] += 1;
      }
    }
  }
  c.ok = true;
  return c;
}

// The stretch from s0 to s1 carved: the eave (the carved top at the wall's
// line, the median along the stretch), the roof (the highest carved top
// behind it where enough rays crossed) and how far behind, the rays over
// the wall. NaN eave when too few rays.
struct CarvedStretch {
  double eave = std::numeric_limits<double>::quiet_NaN();
  double roof = std::numeric_limits<double>::quiet_NaN();
  double roof_back = 0.0;
  std::size_t rays = 0;
};

CarvedStretch carved_stretch(const Carved& c, double s0, double s1, const CarveConfig& config) {
  CarvedStretch out;
  if (!c.ok) return out;
  const int a = std::max(0, static_cast<int>(std::floor(s0 / config.cell)));
  const int b = std::min(c.ns, static_cast<int>(std::ceil(s1 / config.cell)));
  const int e0 = static_cast<int>(std::floor(config.before / config.cell));
  const int e1 = static_cast<int>(std::floor((config.before + config.eave_band) / config.cell));
  std::vector<double> eaves;
  for (int s = a; s < b; ++s) {
    out.rays += static_cast<std::size_t>(c.over[static_cast<std::size_t>(s)]);
    double lowest = std::numeric_limits<double>::infinity();
    for (int e = e0; e <= std::min(e1, c.ne - 1); ++e) {
      if (c.hit(s, e) >= static_cast<int>(config.min_rays)) lowest = std::min(lowest, c.at(s, e));
    }
    if (std::isfinite(lowest)) eaves.push_back(lowest);
    for (int e = e1 + 1; e < c.ne; ++e) {
      if (c.hit(s, e) < static_cast<int>(config.min_rays) || !std::isfinite(c.at(s, e))) continue;
      if (std::isnan(out.roof) || c.at(s, e) > out.roof) {
        out.roof = c.at(s, e);
        out.roof_back = (e + 0.5) * config.cell - config.before;
      }
    }
  }
  if (!eaves.empty() && out.rays >= config.min_rays) out.eave = quantile(eaves, 0.5);
  return out;
}

}  // namespace

StructureLayer estimate_structures(const HeightMap& semantic, const HeightMap& ground,
                                   const HeightMap& features,
                                   const std::vector<WalkRooflines>& walks,
                                   const StructureConfig& config,
                                   const std::vector<GroundEdit>& edits) {
  return estimate_structures(find_facades(semantic, config.facades), ground, features, walks,
                             config, edits);
}

namespace {

// Depth's top of a stretch from the columns: the 90th percentile of the
// highest occupied bins within reach of its line; NaN with too few cells.
double depth_top(const WallColumns& c, const Eigen::Vector2d& a, const Eigen::Vector2d& u,
                 double s0, double s1, const CarveConfig& config) {
  const Eigen::Vector2d n(-u.y(), u.x());
  std::vector<double> tops;
  for (double s = s0 + c.cell_size / 2; s < s1; s += c.cell_size) {
    for (double e = -config.depth_reach; e <= config.depth_reach + 1e-9; e += c.cell_size) {
      const Eigen::Vector2d p = a + u * s + n * e;
      const int x = static_cast<int>(std::floor((p.x() - c.origin.x()) / c.cell_size));
      const int y = static_cast<int>(std::floor((p.y() - c.origin.y()) / c.cell_size));
      if (x < 0 || y < 0 || x >= c.width || y >= c.height) continue;
      const double t = c.top(x, y);
      if (t > 0.0) tops.push_back(t);
    }
  }
  if (tops.size() < config.depth_cells) return std::numeric_limits<double>::quiet_NaN();
  return quantile(tops, 0.9);
}

}  // namespace

StructureLayer estimate_structures(std::vector<Facade> facades, const HeightMap& ground,
                                   const HeightMap& features,
                                   const std::vector<WalkRooflines>& walks,
                                   const StructureConfig& config,
                                   const std::vector<GroundEdit>& edits,
                                   const WallColumns* columns) {
  StructureLayer layer;
  layer.facades = std::move(facades);
  // Per facade, per stretch: heights over the ground, and which walks.
  std::vector<std::map<long, std::vector<double>>> heights(layer.facades.size());
  std::vector<std::map<long, std::set<std::string>>> seen_by(layer.facades.size());
  for (const WalkRooflines& w : walks) {
    for (const RooflineRay& ray : w.rays) {
      FacadeHit hit;
      if (!cross_facades(layer.facades, ray, config.min_distance, config.max_distance, hit)) {
        continue;
      }
      const Facade& f = layer.facades[hit.facade];
      const Eigen::Vector2d base = f.a + (f.b - f.a).normalized() * hit.s;
      const auto g = ground_near(ground, base, 1.0);
      if (!g) continue;
      const double h = hit.height - *g;
      if (h < config.min_height) continue;
      const long bin = static_cast<long>(std::floor(hit.s / config.bin));
      heights[hit.facade][bin].push_back(h);
      seen_by[hit.facade][bin].insert(w.walk);
    }
  }
  for (std::size_t fi = 0; fi < layer.facades.size(); ++fi) {
    const Facade& f = layer.facades[fi];
    const Eigen::Vector2d u = (f.b - f.a).normalized();
    const Eigen::Vector2d normal(-u.y(), u.x());
    // Carving needs rays over the wall from its front: the walls found in
    // the 3D map have them (a wall walk); a label facade may too.
    const Carved carved = carve(f, walks, config.carve);
    std::vector<FacadeStretch> stretches;
    const long bins = std::max(1L, static_cast<long>(std::ceil(f.length() / config.bin)));
    for (long b = 0; b < bins; ++b) {
      FacadeStretch st;
      st.s_from = static_cast<double>(b) * config.bin;
      st.s_to = std::min(f.length(), st.s_from + config.bin);
      // Depth's: the highest feature near the base line along the stretch.
      for (double s = st.s_from; s <= st.s_to + 1e-9; s += features.cell_size > 0 ? features.cell_size : 0.15) {
        for (double n = -config.depth_reach; n <= config.depth_reach + 1e-9;
             n += features.cell_size > 0 ? features.cell_size : 0.15) {
          int x = 0, y = 0;
          if (cell_of(features, f.a + u * s + normal * n, x, y) && features.has_data(x, y)) {
            st.depth_height = std::max(st.depth_height, static_cast<double>(features.at(x, y)));
          }
        }
      }
      const auto it = heights[fi].find(b);
      if (it != heights[fi].end()) {
        st.hits = it->second.size();
        st.walks = seen_by[fi][b].size();
      }
      if (st.hits >= config.min_hits) {
        st.source = FacadeStretch::Source::Traced;
        st.height = quantile(it->second, 0.5);
        st.q25 = quantile(it->second, 0.25);
        st.q75 = quantile(it->second, 0.75);
      } else if (st.depth_height >= config.min_height) {
        st.source = FacadeStretch::Source::Depth;
        st.height = st.depth_height;
      }
      // Carved, where enough rays passed over the wall: the eave at its line
      // (crossing rays with the wall's plane reads the overhang and the
      // roof's slope high), and the roof behind it.
      const CarvedStretch cut = carved_stretch(carved, st.s_from, st.s_to, config.carve);
      st.rays = cut.rays;
      // Depth's top from the columns, where it reached: the eave, more
      // exact than the carved one (which the overhang reads high).
      const double top = columns != nullptr
                             ? depth_top(*columns, f.a, u, st.s_from, st.s_to, config.carve)
                             : std::numeric_limits<double>::quiet_NaN();
      if (!std::isnan(top)) st.depth_height = top;
      if (!std::isnan(cut.eave)) {
        const auto g = ground_near(ground, f.a + u * 0.5 * (st.s_from + st.s_to), 1.5);
        if (g && cut.eave - *g >= config.min_height) {
          st.source = FacadeStretch::Source::Carved;
          st.height = cut.eave - *g;
          // Depth's top, where it reached, is measured: it wins (carving reads
          // an overhang high, and a railing low, through its balusters).
          if (!std::isnan(top) && top >= config.min_height) st.height = top;
          if (!std::isnan(cut.roof)) {
            st.roof = std::max(st.height, cut.roof - *g);
            st.roof_back = cut.roof_back;
          }
        }
      }
      // Not carved: depth's top from the columns, where it reached, over a
      // traced height (a few rays crossed with the wall's plane read a roof
      // behind it high: 6-7 m on yard7's house, eaves 4.27 m by tape).
      if (st.source != FacadeStretch::Source::Carved && !std::isnan(top) &&
          top >= config.min_height) {
        st.source = FacadeStretch::Source::Depth;
        st.height = top;
      }
      // The edits win: a height drawn along the facade, or no structure.
      const Eigen::Vector2d middle = f.a + u * 0.5 * (st.s_from + st.s_to);
      bool removed = false;
      for (const GroundEdit& e : edits) {
        if (e.kind == GroundEdit::Kind::NotStructure && e.polygon.size() >= 3 &&
            inside(e.polygon, middle)) {
          removed = true;
        } else if (e.kind == GroundEdit::Kind::StructureHeight && e.polygon.size() >= 2 &&
                   e.heights.size() == e.polygon.size()) {
          const auto [d, h] = nearest_on(e, middle, u);
          if (d <= config.edit_reach) {
            st.source = FacadeStretch::Source::Edited;
            st.height = h;
            st.edit = e.id;
          }
        }
      }
      if (!removed) stretches.push_back(st);
    }
    if (stretches.empty()) {
      layer.removed.push_back(f.id);
    }
    layer.stretches.push_back(std::move(stretches));
  }
  // Facades a not_structure edit took out whole go.
  for (std::size_t i = layer.facades.size(); i-- > 0;) {
    if (layer.stretches[i].empty()) {
      layer.facades.erase(layer.facades.begin() + static_cast<std::ptrdiff_t>(i));
      layer.stretches.erase(layer.stretches.begin() + static_cast<std::ptrdiff_t>(i));
    }
  }
  return layer;
}

}  // namespace vg
