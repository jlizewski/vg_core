#include "vg_core/skyline.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double quantile(std::vector<double> v, double q) {
  if (v.empty()) return kNaN;
  std::sort(v.begin(), v.end());
  const double i = q * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(i));
  const auto hi = std::min(v.size() - 1, lo + 1);
  return v[lo] + (i - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

}  // namespace

double SkylineRay::elevation_deg() const {
  return std::asin(std::clamp(direction.z(), -1.0, 1.0)) * 180.0 / kPi;
}

std::vector<SkylineRay> skyline_rays(const DepthFrame& frame,
                                     const Eigen::Isometry3d& world_from_camera,
                                     const SkylineConfig& config) {
  std::vector<SkylineRay> rays;
  const CameraIntrinsics& k = frame.intrinsics;
  const auto pixels = static_cast<std::size_t>(k.width) * static_cast<std::size_t>(k.height);
  if (frame.labels.size() != pixels || pixels == 0 || k.fx <= 0.0 || k.fy <= 0.0) return rays;
  const auto sky = static_cast<std::uint8_t>(SemanticClass::Sky);
  const auto unknown = static_cast<std::uint8_t>(SemanticClass::Unknown);
  const bool with_depth = frame.depth.size() == pixels;
  // The world's up in the image: along columns or rows, and which way.
  const Eigen::Vector3d up = world_from_camera.linear().transpose() * Eigen::Vector3d::UnitZ();
  const bool columns = std::abs(up.y()) >= std::abs(up.x());
  const bool increasing = (columns ? up.y() : up.x()) > 0.0;
  const int lines = columns ? k.width : k.height;
  const int length = columns ? k.height : k.width;
  // Pixel (u, v) of the i'th pixel up the world along a line.
  const auto pixel = [&](int line, int i) {
    const int along = increasing ? i : length - 1 - i;
    return columns ? std::pair{line, along} : std::pair{along, line};
  };
  const double min_up = std::sin(config.min_elevation_deg * kPi / 180.0);
  const int stride = std::max(1, config.stride);
  for (int line = stride / 2; line < lines; line += stride) {
    {
      const auto [u, v] = pixel(line, length - 1);
      if (frame.labels[frame.index(u, v)] != sky) continue;
    }
    for (int i = length - 2; i >= 0; --i) {
      const auto [ub, vb] = pixel(line, i);
      const std::uint8_t below = frame.labels[frame.index(ub, vb)];
      if (below == sky) continue;  // Off the frame's lower edge: no ray.
      if (below == unknown) break;
      const auto [u, v] = pixel(line, i + 1);
      SkylineRay r;
      r.origin = world_from_camera.translation();
      // Between the two pixels.
      const double pu = (u + ub) / 2.0 + 0.5, pv = (v + vb) / 2.0 + 0.5;
      r.direction = (world_from_camera.linear() *
                     Eigen::Vector3d((pu - k.cx) / k.fx, (pv - k.cy) / k.fy, 1.0))
                        .normalized();
      r.under = below;
      if (with_depth) {
        const float d = frame.depth[frame.index(ub, vb)];
        r.near = std::isfinite(d) && d > 0.0f && d <= config.depth_reach;
      }
      if (r.direction.z() >= min_up) rays.push_back(r);
      break;
    }
  }
  return rays;
}

void save_skyline_rays(const std::vector<SkylineRay>& rays, const std::filesystem::path& path) {
  std::ofstream out(path);
  out.imbue(std::locale::classic());
  out.precision(7);
  out << "t,origin_x,origin_y,origin_z,direction_x,direction_y,direction_z,under,near\n";
  for (const SkylineRay& r : rays) {
    out << r.t << ',' << r.origin.x() << ',' << r.origin.y() << ',' << r.origin.z() << ','
        << r.direction.x() << ',' << r.direction.y() << ',' << r.direction.z() << ',' << r.under
        << ',' << (r.near ? 1 : 0) << '\n';
  }
  if (!out) throw std::runtime_error("skyline: cannot write " + path.string());
}

std::vector<SkylineRay> load_skyline_rays(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("skyline: cannot open " + path.string());
  std::string line;
  std::getline(in, line);
  std::vector<SkylineRay> rays;
  while (std::getline(in, line)) {
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    double v[9];
    char comma = 0;
    bool ok = true;
    for (int i = 0; i < 9 && ok; ++i) {
      ok = static_cast<bool>(row >> v[i]);
      if (ok && i < 8) ok = static_cast<bool>(row >> comma) && comma == ',';
    }
    if (!ok) continue;
    SkylineRay r;
    r.t = v[0];
    r.origin = {v[1], v[2], v[3]};
    r.direction = Eigen::Vector3d(v[4], v[5], v[6]).normalized();
    r.under = static_cast<int>(v[7]);
    r.near = v[8] != 0.0;
    rays.push_back(r);
  }
  return rays;
}

SkylineStation::SkylineStation(const SkylineStationConfig& config) : config_(config) {
  if (!(config_.bin_deg > 0.0 && config_.bin_deg <= 90.0)) {
    throw std::invalid_argument("skyline station: bad bin");
  }
  bins_ = static_cast<std::size_t>(std::lround(360.0 / config_.bin_deg));
}

void SkylineStation::add(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera) {
  const std::vector<SkylineRay> rays = skyline_rays(frame, world_from_camera, config_.rays);
  if (frame.labels.empty()) return;
  // Which spot: the nearest (level) within the spacing, else a new one here.
  const Eigen::Vector3d eye = world_from_camera.translation();
  int spot = -1;
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < spots_.size(); ++i) {
    const double d = (spots_[i].position - eye).head<2>().norm();
    if (d < nearest) {
      nearest = d;
      spot = static_cast<int>(i);
    }
  }
  if (spot < 0 || nearest >= config_.spot_spacing) {
    if (rays.empty()) return;  // No new spot for a frame that saw no skyline.
    SkylineSpot s;
    s.position = eye;
    s.horizon_deg = kNaN;
    spots_.push_back(s);
    edges_.emplace_back(bins_);
    spot = static_cast<int>(spots_.size()) - 1;
  }
  current_ = spot;
  if (rays.empty()) return;
  auto& bins = edges_[static_cast<std::size_t>(spot)];
  for (const SkylineRay& r : rays) {
    double azimuth = std::atan2(r.direction.y(), r.direction.x()) * 180.0 / kPi;
    if (azimuth < 0.0) azimuth += 360.0;
    const auto b = std::min(bins_ - 1, static_cast<std::size_t>(azimuth / config_.bin_deg));
    bins[b].push_back(r.elevation_deg());
  }
  ++spots_[static_cast<std::size_t>(spot)].frames;
  refresh(static_cast<std::size_t>(spot));
}

std::vector<double> SkylineStation::lowest(std::size_t spot) const {
  std::vector<double> out(bins_, kNaN);
  if (spot >= edges_.size()) return out;
  for (std::size_t b = 0; b < bins_; ++b) {
    const auto& e = edges_[spot][b];
    // The 10th percentile: the lowest, past a stray mislabel.
    if (static_cast<int>(e.size()) >= config_.min_edges) out[b] = quantile(e, 0.1);
  }
  return out;
}

void SkylineStation::refresh(std::size_t spot) {
  const std::vector<double> low = lowest(spot);
  std::vector<double> seen;
  for (const double e : low) {
    if (!std::isnan(e)) seen.push_back(e);
  }
  SkylineSpot& s = spots_[spot];
  s.seen = static_cast<double>(seen.size()) / static_cast<double>(bins_);
  s.horizon_deg = quantile(seen, 0.5);
}

int SkylineStation::spots_done() const {
  return static_cast<int>(std::count_if(spots_.begin(), spots_.end(), [&](const SkylineSpot& s) {
    return s.seen >= config_.done_seen;
  }));
}

double SkylineStation::far_share() const {
  std::vector<std::vector<double>> low;
  for (std::size_t i = 0; i < spots_.size(); ++i) low.push_back(lowest(i));
  std::size_t shared = 0, far = 0;
  for (std::size_t b = 0; b < bins_; ++b) {
    double lo = 90.0, hi = -90.0;
    int n = 0;
    for (const auto& l : low) {
      if (std::isnan(l[b])) continue;
      lo = std::min(lo, l[b]);
      hi = std::max(hi, l[b]);
      ++n;
    }
    if (n < 2) continue;
    ++shared;
    far += hi - lo <= config_.far_within_deg ? 1 : 0;
  }
  return shared < 2 ? 0.0 : static_cast<double>(far) / static_cast<double>(shared);
}

namespace {

const char* source_name(SkylineSegment::Source s) {
  switch (s) {
    case SkylineSegment::Source::Far:
      return "far";
    case SkylineSegment::Source::Placed:
      return "placed";
    case SkylineSegment::Source::Single:
      return "single";
    case SkylineSegment::Source::Unknown:
      break;
  }
  return "unknown";
}

SkylineSegment::Source source_of(const std::string& s) {
  if (s == "far") return SkylineSegment::Source::Far;
  if (s == "placed") return SkylineSegment::Source::Placed;
  if (s == "single") return SkylineSegment::Source::Single;
  return SkylineSegment::Source::Unknown;
}

// The bin of a direction (radians, counter-clockwise from x).
std::size_t bin_of(double azimuth, double bin_deg, std::size_t bins) {
  double deg = azimuth * 180.0 / kPi;
  deg = std::fmod(deg, 360.0);
  if (deg < 0.0) deg += 360.0;
  return std::min(bins - 1, static_cast<std::size_t>(deg / bin_deg));
}

// Distance along u (unit, level) from p to where it leaves the circle of
// radius r around c; negative if it doesn't (p outside, facing away).
double leave_circle(const Eigen::Vector2d& p, const Eigen::Vector2d& u, const Eigen::Vector2d& c,
                    double r) {
  const Eigen::Vector2d d = p - c;
  const double b = u.dot(d);
  const double disc = b * b - (d.squaredNorm() - r * r);
  if (disc < 0.0) return -1.0;
  return -b + std::sqrt(disc);
}

// A spot's lowest edge in one direction.
struct SpotEdge {
  int spot = 0;
  Eigen::Vector2d xy;
  double z = 0.0;
  double azimuth = 0.0;    // Radians.
  double elevation = 0.0;  // Radians.
};

}  // namespace

bool Skyline::blocked(const Eigen::Vector3d& point, const Eigen::Vector3d& dir) const {
  const double h = dir.head<2>().norm();
  if (h < 1e-9 || segments.empty()) return false;
  const Eigen::Vector2d u = dir.head<2>() / h;
  const Eigen::Vector2d p = point.head<2>();
  const std::size_t bins = segments.size();
  // Only the directions the ray can leave through: near its own, by as much
  // as the point is off center against the nearest segment.
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& s : segments) {
    if (s.source != SkylineSegment::Source::Unknown) nearest = std::min(nearest, s.distance);
  }
  if (!std::isfinite(nearest)) return false;
  const double off = (p - center).norm();
  const double spread = (off >= nearest ? kPi : std::asin(off / nearest)) * 180.0 / kPi + bin_deg;
  const auto own = static_cast<long>(bin_of(std::atan2(u.y(), u.x()), bin_deg, bins));
  const auto reach = std::min(static_cast<long>(bins / 2), static_cast<long>(spread / bin_deg) + 1);
  for (long k = -reach; k <= reach; ++k) {
    const auto b = static_cast<std::size_t>(((own + k) % static_cast<long>(bins) +
                                             static_cast<long>(bins)) %
                                            static_cast<long>(bins));
    const SkylineSegment& s = segments[b];
    if (s.source == SkylineSegment::Source::Unknown) continue;
    const double t = leave_circle(p, u, center, s.distance);
    if (t <= 0.0) continue;
    const Eigen::Vector2d at = p + t * u - center;
    if (bin_of(std::atan2(at.y(), at.x()), bin_deg, bins) != b) continue;
    if (point.z() + t * dir.z() / h < s.height) return true;
  }
  return false;
}

std::size_t Skyline::known() const {
  return static_cast<std::size_t>(
      std::count_if(segments.begin(), segments.end(), [](const SkylineSegment& s) {
        return s.source != SkylineSegment::Source::Unknown;
      }));
}

Skyline make_skyline(const std::vector<SkylineRay>& rays, const Eigen::Vector2d& center,
                     double min_radius, const SkylineLayerConfig& config) {
  Skyline sky;
  sky.center = center;
  sky.bin_deg = config.bin_deg;
  const auto bins = static_cast<std::size_t>(std::lround(360.0 / config.bin_deg));
  sky.segments.assign(bins, SkylineSegment{});
  // Spots: the rays' origins, grouped.
  std::vector<Eigen::Vector2d> spots;
  std::map<std::pair<int, std::size_t>, std::vector<const SkylineRay*>> by_spot_bin;
  for (const SkylineRay& r : rays) {
    const Eigen::Vector2d o = r.origin.head<2>();
    int spot = -1;
    double best = config.spot_spacing;
    for (std::size_t i = 0; i < spots.size(); ++i) {
      const double d = (spots[i] - o).norm();
      if (d < best) {
        best = d;
        spot = static_cast<int>(i);
      }
    }
    if (spot < 0) {
      spots.push_back(o);
      spot = static_cast<int>(spots.size()) - 1;
    }
    const double az = std::atan2(r.direction.y(), r.direction.x());
    by_spot_bin[{spot, bin_of(az, config.bin_deg, bins)}].push_back(&r);
  }
  std::vector<SpotEdge> edges;
  for (const auto& [key, rs] : by_spot_bin) {
    if (static_cast<int>(rs.size()) < config.min_edges) continue;
    std::vector<double> elevations, azimuths, zs;
    Eigen::Vector2d xy = Eigen::Vector2d::Zero();
    for (const SkylineRay* r : rs) {
      elevations.push_back(r->elevation_deg() * kPi / 180.0);
      azimuths.push_back(std::atan2(r->direction.y(), r->direction.x()));
      zs.push_back(r->origin.z());
      xy += r->origin.head<2>();
    }
    SpotEdge e;
    e.spot = key.first;
    e.xy = xy / static_cast<double>(rs.size());
    e.z = quantile(zs, 0.5);
    e.elevation = quantile(elevations, 0.1);
    // The direction: the bin's rays' mean (as a vector, across the wrap).
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const double a : azimuths) mean += Eigen::Vector2d(std::cos(a), std::sin(a));
    e.azimuth = std::atan2(mean.y(), mean.x());
    edges.push_back(e);
  }
  // Each distance tried: where each spot's edge meets the ring, the height it
  // implies there, by the ring's direction.
  std::vector<double> radii;
  for (const double b : config.beyond) radii.push_back(min_radius + b);
  radii.push_back(std::max(config.far_distance, min_radius + 1.0));
  struct Hit {
    int spot;
    double t, z, elevation, height;
  };
  std::vector<std::vector<std::vector<Hit>>> hits(radii.size(),
                                                  std::vector<std::vector<Hit>>(bins));
  for (std::size_t k = 0; k < radii.size(); ++k) {
    for (const SpotEdge& e : edges) {
      const Eigen::Vector2d u(std::cos(e.azimuth), std::sin(e.azimuth));
      const double t = leave_circle(e.xy, u, center, radii[k]);
      if (t <= 0.0) continue;
      const Eigen::Vector2d at = e.xy + t * u - center;
      const std::size_t b = bin_of(std::atan2(at.y(), at.x()), config.bin_deg, bins);
      hits[k][b].push_back({e.spot, t, e.z, e.elevation, e.z + t * std::tan(e.elevation)});
    }
  }
  // Per direction: the distance whose segment fits the spots best.
  for (std::size_t b = 0; b < bins; ++b) {
    struct Fit {
      double height = 0.0, misfit = 0.0;
      int spots = 0;
    };
    const auto fit = [&](std::size_t k) {
      Fit f;
      const auto& h = hits[k][b];
      std::set<int> distinct;
      std::vector<double> heights;
      for (const Hit& x : h) {
        distinct.insert(x.spot);
        heights.push_back(x.height);
      }
      f.spots = static_cast<int>(distinct.size());
      if (h.empty()) return f;
      f.height = quantile(heights, 0.5);
      std::vector<double> misfits;
      for (const Hit& x : h) {
        misfits.push_back(std::abs(x.elevation - std::atan2(f.height - x.z, x.t)) * 180.0 / kPi);
      }
      // The mean: one spot seeing a house the others see past is the
      // evidence (each spot's edge is already its lowest, past mislabels).
      double sum = 0.0;
      for (const double m : misfits) sum += m;
      f.misfit = sum / static_cast<double>(misfits.size());
      return f;
    };
    const std::size_t far = radii.size() - 1;
    const Fit at_far = fit(far);
    SkylineSegment& s = sky.segments[b];
    if (at_far.spots == 0) continue;  // Unknown.
    s.spots = at_far.spots;
    s.distance = radii[far];
    s.height = at_far.height;
    s.misfit_deg = at_far.misfit;
    if (at_far.spots < 2) {
      s.source = SkylineSegment::Source::Single;
      continue;
    }
    s.source = SkylineSegment::Source::Far;
    for (std::size_t k = 0; k < far; ++k) {
      const Fit f = fit(k);
      if (f.spots < 2) continue;
      if (f.misfit + config.min_gain_deg <= at_far.misfit && f.misfit < s.misfit_deg) {
        s.source = SkylineSegment::Source::Placed;
        s.distance = radii[k];
        s.height = f.height;
        s.misfit_deg = f.misfit;
        s.spots = f.spots;
      }
    }
  }
  return sky;
}

void save_skyline(const Skyline& skyline, const std::filesystem::path& path) {
  std::ofstream out(path);
  out.imbue(std::locale::classic());
  out.precision(10);
  out << "bin,from_deg,source,distance_m,height_m,spots,misfit_deg,center_x,center_y\n";
  for (std::size_t b = 0; b < skyline.segments.size(); ++b) {
    const SkylineSegment& s = skyline.segments[b];
    out << b << ',' << static_cast<double>(b) * skyline.bin_deg << ',' << source_name(s.source)
        << ',' << s.distance << ',' << s.height << ',' << s.spots << ',' << s.misfit_deg << ','
        << skyline.center.x() << ',' << skyline.center.y() << '\n';
  }
  if (!out) throw std::runtime_error("skyline: cannot write " + path.string());
}

Skyline load_skyline(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("skyline: cannot open " + path.string());
  std::string line;
  std::getline(in, line);
  Skyline sky;
  std::vector<std::pair<double, SkylineSegment>> rows;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::vector<std::string> f;
    std::stringstream row(line);
    std::string cell;
    while (std::getline(row, cell, ',')) f.push_back(cell);
    if (f.size() < 9) continue;
    const auto num = [](const std::string& s) {
      std::istringstream in(s);
      in.imbue(std::locale::classic());
      double v = 0.0;
      in >> v;
      return v;
    };
    SkylineSegment s;
    s.source = source_of(f[2]);
    s.distance = num(f[3]);
    s.height = num(f[4]);
    s.spots = static_cast<int>(num(f[5]));
    s.misfit_deg = num(f[6]);
    sky.center = {num(f[7]), num(f[8])};
    rows.emplace_back(num(f[1]), s);
  }
  if (rows.size() >= 2) sky.bin_deg = rows[1].first - rows[0].first;
  for (auto& [from, s] : rows) sky.segments.push_back(s);
  return sky;
}

}  // namespace vg
