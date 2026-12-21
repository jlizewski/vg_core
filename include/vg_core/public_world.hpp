#pragma once

// A seeded site as a world to show in 3D (docs/design/day-zero.md, D3): the
// site's ground, the buildings as clean minimal geometry (walls up to the
// roof, the roof as one flat polygon per plane), the trees, the walls,
// fences and shrubs, the boundary,
// and the ground past the site (featureless, from the lidar's coarse levels)
// for the view to run on into the distance. The app builds its meshes from
// it; vg_core keeps it engine-neutral.
//
// On disk: <site>/layers/public/world.json (docs/formats.md), written by
// config::seed_site after the other public layers. It holds every object,
// each with its id (public_objects.hpp); the app leaves out those the user
// took out (layers/objects/removed.json).

#include <Eigen/Core>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/height_map.hpp"
#include "vg_core/public_data.hpp"

namespace vg {

namespace public_file {
inline constexpr const char* kWorld = "world.json";
}  // namespace public_file

struct PublicWorldConfig {
  // Building outlines are simplified to within this (m: Douglas-Peucker),
  // so walls come out as a few clean faces.
  double outline_tolerance = 0.4;
  // A crown with no base from the lidar (or one too near its top) starts at
  // this share of its height.
  double default_base_share = 0.35;
  // The ground past the site: this far each way from the anchor (m), in
  // cells of this size.
  double far_half_size = 600.0;
  double far_cell = 5.0;
};

struct WorldBuilding {
  std::string id;
  std::string object;  // Its object id (building_object_id).
  bool house = false;
  double base = 0.0;  // Site z where the walls start: the lowest ground round it.
  // The walls' tops, counter-clockwise: the simplified outline with points
  // added where the roof's planes change along an edge (so a gable end is
  // one wall), each at the roof's height there.
  std::vector<Eigen::Vector3d> wall;
  // One flat polygon per roof plane (where it's the lowest of them), or the
  // flat roof; counter-clockwise from above.
  std::vector<std::vector<Eigen::Vector3d>> roofs;
};

struct WorldTree {
  std::string object;                              // tree/<n>.
  Eigen::Vector3d foot = Eigen::Vector3d::Zero();  // Site frame: the ground under its top.
  double height = 0.0;                             // Over foot, m.
  double radius = 0.0;
  double base = 0.0;  // Where the crown starts over foot, m.
  // Its colour in the aerial image when it stands out from the greens
  // (PublicTree::distinct_colour), sRGB 0-1; otherwise the view's greens.
  std::optional<Eigen::Vector3f> colour;
};

struct WorldWall {
  std::string object;  // wall/<n>.
  bool fence = false;  // See-through; else solid.
  // Its ends on the ground (site frame), and its height over it (m).
  Eigen::Vector3d a = Eigen::Vector3d::Zero(), b = Eigen::Vector3d::Zero();
  double height = 0.0;
};

struct WorldShrub {
  std::string object;                              // shrub/<n>.
  Eigen::Vector3d foot = Eigen::Vector3d::Zero();  // The ground at its center.
  double radius = 0.0, height = 0.0;               // m.
};

// A grid of heights (site z, m), lower-left origin, row-major from the
// bottom row; NaN where unknown.
struct WorldGrid {
  double x0 = 0.0, y0 = 0.0, cell = 0.0;
  int width = 0, height = 0;
  std::vector<float> heights;
};

struct PublicWorld {
  std::string name;  // The site's.
  SiteAnchor anchor;
  WorldGrid site;  // The seed's ground (its cells).
  WorldGrid far;   // Past the site; empty (width 0) without the coarse lidar.
  std::vector<WorldBuilding> buildings;
  std::vector<WorldTree> trees;
  std::vector<WorldWall> walls;
  std::vector<WorldShrub> shrubs;
  std::vector<Eigen::Vector2d> boundary;  // Site frame, counter-clockwise; may be empty.
  std::string tree_colours;               // Where the colours are from, e.g. "NAIP 2022-05-09".
};

// The world from a site's public layers and its boundary (may be empty).
PublicWorld build_public_world(const PublicLayers& layers,
                               const std::vector<Eigen::Vector2d>& boundary,
                               const PublicWorldConfig& config = {});

// The ground past the site, from the lidar's coarse levels: ground returns
// (class 2) averaged into config.far_cell cells over config.far_half_size m
// each way from the anchor (site z: less the anchor's ground height), gaps
// filled from their neighbours. Empty (width 0) without ground returns.
WorldGrid far_ground(const std::vector<LidarPoint>& lidar, const SiteAnchor& anchor,
                     const PublicWorldConfig& config = {});

// The site's boundary (layers/boundary/boundary.csv), site frame; empty
// without one.
std::vector<Eigen::Vector2d> load_site_boundary(const std::filesystem::path& site_dir);

// Writes dir/world.json.
void save_public_world(const std::filesystem::path& dir, const PublicWorld& world);

}  // namespace vg
