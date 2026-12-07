#pragma once

// The skyline: where the sky meets what stands against it, in every
// direction (stage 4, docs/design/sun.md).
//
// In a labeled frame, along each image line running up the world (columns
// or rows, whichever is nearer upright), the sky from the frame's upper edge
// down to where it stops is the sky's lowest edge there: a ray from the
// camera at the skyline's elevation in that direction (sky not reaching the
// frame's upper edge is a gap in a canopy or a mislabel; sky running off the
// frame's lower edge says only that the skyline is lower: neither is a ray).
// Gathered while a walk is built (skyline.csv in its package).
//
// One frame's edge under a tree is often a gap in the canopy, so the skyline
// at a spot is the lowest edge seen there in each direction. Walks rarely
// look at the horizon (4.2: they look down), so a skyline station
// (SkylineStation, stage 4.4) asks for it: at two or three spots several
// metres apart, the phone a little over level, a full circle at each. Spots
// that agree on a direction see something far; where they differ, the
// parallax says how near.

#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <filesystem>
#include <vector>

#include "vg_core/sensor_data.hpp"

namespace vg {

struct SkylineRay {
  double t = 0.0;  // Seconds into the walk (when gathered from a recording).
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d direction = Eigen::Vector3d::UnitX();  // Unit, the world frame.
  int under = 0;      // The class (SemanticClass) under the edge.
  bool near = false;  // Depth reached what's under the edge.

  // Degrees over level.
  double elevation_deg() const;
};

struct SkylineConfig {
  // Every Nth image line.
  int stride = 4;
  // What's under the edge with a depth reading this near (m) is "near".
  double depth_reach = 3.5;
  // Edges more than this far under level are mislabels (a bright path or
  // wall labeled sky), not a skyline: left out (degrees).
  double min_elevation_deg = -3.0;
};

// The frame's skyline rays (none without labels), seen from
// world_from_camera (optical frame, z forward).
std::vector<SkylineRay> skyline_rays(const DepthFrame& frame,
                                     const Eigen::Isometry3d& world_from_camera,
                                     const SkylineConfig& config = {});

// skyline.csv: t, origin, direction, under, near per ray. Throw
// std::runtime_error if it can't be written or read.
void save_skyline_rays(const std::vector<SkylineRay>& rays, const std::filesystem::path& path);
std::vector<SkylineRay> load_skyline_rays(const std::filesystem::path& path);

struct SkylineStationConfig {
  // Directions: bins of this many degrees around the circle.
  double bin_deg = 5.0;
  // A direction is seen from a spot with this many edges there.
  int min_edges = 3;
  // Spots: a new one once the camera is this far (m, level) from every
  // spot so far.
  double spot_spacing = 3.0;
  // The station is done with this many spots that have each seen this share
  // of the circle.
  int done_spots = 2;
  double done_seen = 0.75;
  // Two spots agree on a direction (something far) when their lowest edges
  // there are within this (degrees).
  double far_within_deg = 2.0;
  SkylineConfig rays;
};

struct SkylineSpot {
  // Where the camera was when the spot began (the world frame).
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  std::size_t frames = 0;  // Frames with skyline edges from here.
  double seen = 0.0;       // Share of the circle's directions seen (0..1).
  // The median direction's lowest edge (degrees over level; NaN if none).
  double horizon_deg = 0.0;
};

class SkylineStation {
 public:
  explicit SkylineStation(const SkylineStationConfig& config = {});

  // A frame with labels (without, nothing), seen from world_from_camera
  // (optical frame, z forward).
  void add(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera);

  const std::vector<SkylineSpot>& spots() const { return spots_; }
  // The spot of the last frame (-1 before any).
  int current() const { return current_; }
  int spots_done() const;
  bool done() const { return spots_done() >= config_.done_spots; }
  // Of the directions two spots or more have seen, the share where they all
  // agree (something far; 0 with fewer than two such directions).
  double far_share() const;
  // A spot's lowest edge per direction (degrees; NaN where not seen),
  // direction b covering [b, b + 1) * bin_deg counter-clockwise from the
  // world's x.
  std::vector<double> lowest(std::size_t spot) const;

  const SkylineStationConfig& config() const { return config_; }

 private:
  void refresh(std::size_t spot);

  SkylineStationConfig config_;
  std::size_t bins_;
  std::vector<SkylineSpot> spots_;
  std::vector<std::vector<std::vector<double>>> edges_;  // Per spot, per bin.
  int current_ = -1;
};

// The skyline layer (stage 4.3): what stands against the sky beyond what the
// site has mapped, as a ring around it. Per direction (from the ring's
// center), a segment at a distance and up to a height: far where the spots
// that saw it agree (the same elevation from each: a hill, a far treeline),
// placed nearer where they don't, at the distance that best explains them
// all (a neighbour's house, whose elevation changes across the yard), and
// taken as far where only one spot saw it.
struct SkylineLayerConfig {
  // Directions: bins of this many degrees around the center.
  double bin_deg = 5.0;
  // The rays' origins are grouped into spots this far apart (m).
  double spot_spacing = 1.5;
  // A spot sees a direction with this many edges there (its lowest: the
  // 10th percentile).
  int min_edges = 3;
  // Distances tried past the site's farthest ground (m), and the far one.
  std::vector<double> beyond = {2.0, 5.0, 10.0, 20.0, 40.0, 80.0};
  double far_distance = 2000.0;
  // A nearer distance is kept only if it explains the spots this much
  // better than far (the mean misfit, degrees).
  double min_gain_deg = 1.0;
};

struct SkylineSegment {
  enum class Source { Unknown, Far, Placed, Single };
  Source source = Source::Unknown;
  double distance = 0.0;      // From the center (m).
  double height = 0.0;        // Its top: the site frame's z (m).
  int spots = 0;              // Spots that saw it.
  double misfit_deg = 0.0;    // Mean, between the spots' edges and the segment.
};

struct Skyline {
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  double bin_deg = 5.0;
  // Per direction, counter-clockwise from the frame's x: bin b covers
  // [b, b + 1) * bin_deg.
  std::vector<SkylineSegment> segments;

  // Whether a ray from point toward dir (unit) passes under a segment.
  bool blocked(const Eigen::Vector3d& point, const Eigen::Vector3d& dir) const;
  // Directions with a segment.
  std::size_t known() const;
};

// The skyline from rays (in one frame, the edges the site's own model
// doesn't explain), around center, its segments at least min_radius away
// (past the site's ground).
Skyline make_skyline(const std::vector<SkylineRay>& rays, const Eigen::Vector2d& center,
                     double min_radius, const SkylineLayerConfig& config = {});

// layers/skyline/skyline.csv. Throw std::runtime_error if it can't be
// written or read.
void save_skyline(const Skyline& skyline, const std::filesystem::path& path);
Skyline load_skyline(const std::filesystem::path& path);

}  // namespace vg
