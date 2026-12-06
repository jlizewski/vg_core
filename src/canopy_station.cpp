#include "vg_core/canopy_station.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;

}  // namespace

CanopyStation::CanopyStation(const CanopyStationConfig& config) : config_(config) {
  if (config_.elevation_bands < 1 || config_.azimuth_sectors < 1 ||
      !(config_.min_elevation_deg >= 0.0 && config_.min_elevation_deg < 90.0)) {
    throw std::invalid_argument("canopy station: bad dome");
  }
}

void CanopyStation::add(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera) {
  const CameraIntrinsics& k = frame.intrinsics;
  const auto pixels = static_cast<std::size_t>(k.width) * static_cast<std::size_t>(k.height);
  if (frame.labels.size() != pixels || pixels == 0 || k.fx <= 0.0 || k.fy <= 0.0) {
    return;
  }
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
  const auto bins = static_cast<std::size_t>(config_.elevation_bands * config_.azimuth_sectors);
  if (spot < 0 || nearest >= config_.spot_spacing) {
    CanopySpot s;
    s.position = eye;
    spots_.push_back(s);
    bins_.emplace_back(bins);
    spot = static_cast<int>(spots_.size()) - 1;
  }
  current_ = spot;
  // This frame's look through each bin: whether it saw any of it, and
  // whether most of what it saw there was sky.
  std::vector<std::size_t> seen(bins, 0), sky(bins, 0);
  const double low = std::sin(config_.min_elevation_deg * kPi / 180.0);
  const Eigen::Matrix3d r = world_from_camera.linear();
  const auto sky_label = static_cast<std::uint8_t>(SemanticClass::Sky);
  const auto unknown = static_cast<std::uint8_t>(SemanticClass::Unknown);
  const int stride = std::max(1, config_.pixel_stride);
  bool up = false;
  for (int v = stride / 2; v < k.height; v += stride) {
    for (int u = stride / 2; u < k.width; u += stride) {
      const std::uint8_t label =
          frame.labels[static_cast<std::size_t>(v) * static_cast<std::size_t>(k.width) +
                       static_cast<std::size_t>(u)];
      if (label == unknown) continue;
      const Eigen::Vector3d d =
          r * Eigen::Vector3d((u + 0.5 - k.cx) / k.fx, (v + 0.5 - k.cy) / k.fy, 1.0).normalized();
      if (d.z() < low) continue;
      // Bands of equal area: equal steps of sin(elevation).
      const int band = std::min(config_.elevation_bands - 1,
                                static_cast<int>((d.z() - low) / (1.0 - low) *
                                                 config_.elevation_bands));
      const int sector = std::min(config_.azimuth_sectors - 1,
                                  static_cast<int>((std::atan2(d.y(), d.x()) + kPi) /
                                                   (2.0 * kPi) * config_.azimuth_sectors));
      const auto b = static_cast<std::size_t>(band * config_.azimuth_sectors + sector);
      ++seen[b];
      sky[b] += label == sky_label ? 1 : 0;
      up = true;
    }
  }
  if (!up) return;
  ++spots_[static_cast<std::size_t>(spot)].frames;
  auto& spot_bins = bins_[static_cast<std::size_t>(spot)];
  for (std::size_t b = 0; b < bins; ++b) {
    if (seen[b] == 0) continue;
    ++spot_bins[b].frames;
    spot_bins[b].sky_frames += 2 * sky[b] >= seen[b] ? 1 : 0;
  }
  refresh(static_cast<std::size_t>(spot));
}

void CanopyStation::refresh(std::size_t spot) {
  std::size_t seen = 0, blocked = 0;
  for (const Bin& b : bins_[spot]) {
    if (static_cast<int>(b.frames) < config_.min_frames) continue;
    ++seen;
    blocked += 2 * b.sky_frames < b.frames ? 1 : 0;
  }
  CanopySpot& s = spots_[spot];
  s.seen = static_cast<double>(seen) / static_cast<double>(bins_[spot].size());
  s.cover = seen > 0 ? static_cast<double>(blocked) / static_cast<double>(seen) : 0.0;
}

int CanopyStation::spots_done() const {
  return static_cast<int>(std::count_if(spots_.begin(), spots_.end(), [&](const CanopySpot& s) {
    return s.seen >= config_.done_seen;
  }));
}

}  // namespace vg
