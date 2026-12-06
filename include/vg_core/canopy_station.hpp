#pragma once

// A canopy station (stage 4.4): the user stands under a tree and looks up,
// then does the same from a few spots around it, so the canopy's sky
// evidence (sky.hpp) is seen from more than one place. One spot's blocked
// rays say only that something is up there along them; rays from other
// spots, through the gaps and past the edges, carve where it is.
//
// This follows the station live, for the phone: which spots the user has
// stood at, and at each how much of the sky overhead (the dome above
// min_elevation) the frames have seen, and how much of what was seen is
// blocked (the canopy's cover there). The station's recording, added to the
// site as a walk, is the evidence that counts: its frames add to the site's
// sky evidence like any walk's.

#include <Eigen/Geometry>
#include <cstddef>
#include <vector>

#include "vg_core/sensor_data.hpp"

namespace vg {

struct CanopyStationConfig {
  // The dome overhead: directions at least this far up (degrees).
  double min_elevation_deg = 30.0;
  // The dome in bins of equal area: bands of elevation, each in sectors.
  int elevation_bands = 4;
  int azimuth_sectors = 12;
  // A bin is seen once this many frames looked through it.
  int min_frames = 2;
  // Spots: a new one once the camera is this far (m, level) from every spot
  // so far.
  double spot_spacing = 1.5;
  // Every Nth pixel in each direction counts.
  int pixel_stride = 4;
  // The station is done with this many spots that have each seen this share
  // of the dome.
  int done_spots = 3;
  double done_seen = 0.6;
};

struct CanopySpot {
  // Where the camera was when the spot began (the world frame).
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  // Frames looking up from here.
  std::size_t frames = 0;
  // Share of the dome's bins seen from here (0..1).
  double seen = 0.0;
  // Of those, the share mostly blocked: not sky (0..1).
  double cover = 0.0;
};

class CanopyStation {
 public:
  explicit CanopyStation(const CanopyStationConfig& config = {});

  // A frame with labels (without, nothing), seen from world_from_camera
  // (optical frame, z forward).
  void add(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera);

  // The spots so far, in the order stood at.
  const std::vector<CanopySpot>& spots() const { return spots_; }
  // The spot of the last frame (-1 before any).
  int current() const { return current_; }
  // Spots that have seen enough of the dome.
  int spots_done() const;
  bool done() const { return spots_done() >= config_.done_spots; }

  const CanopyStationConfig& config() const { return config_; }

 private:
  struct Bin {
    std::size_t frames = 0;
    std::size_t sky_frames = 0;
  };
  void refresh(std::size_t spot);

  CanopyStationConfig config_;
  std::vector<CanopySpot> spots_;
  std::vector<std::vector<Bin>> bins_;  // Per spot, per dome bin.
  int current_ = -1;
};

}  // namespace vg
