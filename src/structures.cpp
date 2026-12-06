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
      return st.height >= config.depth_reach_height ? "depth" : "";
    case FacadeStretch::Source::Traced:
      return st.walks < config.min_walks || st.q75 - st.q25 > config.max_spread ? "doubtful" : "";
    case FacadeStretch::Source::Edited:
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
    layer.stretches[it->second].push_back(st);
  }
  return layer;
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

StructureLayer estimate_structures(const HeightMap& semantic, const HeightMap& ground,
                                   const HeightMap& features,
                                   const std::vector<WalkRooflines>& walks,
                                   const StructureConfig& config,
                                   const std::vector<GroundEdit>& edits) {
  StructureLayer layer;
  layer.facades = find_facades(semantic, config.facades);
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
