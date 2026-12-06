#include "vg_core/skyline.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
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

}  // namespace vg
