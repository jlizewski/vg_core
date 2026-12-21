#pragma once

// A seeded site's objects: the house and the other buildings (from the
// footprints), the trees (the lidar's crowns), and with dense enough lidar
// the walls, fences and shrubs (its returns under the trees' and roofs'
// min_height; experiment 22). Each has an id, so the user can take out one
// that's gone or was mapped wrong, and the sun and the world leave it out.
//
// Ids, stable while the site isn't seeded again:
//   building/<id>  the footprint's id (buildings.csv's id)
//   tree/<n>       trees.csv's row n (from 1)
//   wall/<n>       walls.csv's row n: a wall or a fence
//   shrub/<n>      shrubs.csv's row n
//
// The ones taken out: <site>/layers/objects/removed.json (docs/formats.md),
// apart from layers/public/ so seeding again keeps them (an id that no
// longer names anything is skipped).

#include <Eigen/Core>
#include <filesystem>
#include <ostream>
#include <string>
#include <vector>

#include "vg_core/height_map.hpp"
#include "vg_core/public_data.hpp"

namespace vg {

namespace objects_file {
inline constexpr const char* kDir = "layers/objects";
inline constexpr const char* kRemoved = "removed.json";
}  // namespace objects_file

std::string building_object_id(const PublicBuilding& b);
std::string tree_object_id(std::size_t index);  // index into PublicLayers::trees.
std::string wall_object_id(std::size_t index);
std::string shrub_object_id(std::size_t index);

// The ids in layers/objects/removed.json; empty without it. Throws
// std::runtime_error if it's there but can't be read.
std::vector<std::string> load_removed_objects(const std::filesystem::path& site_dir);
// Writes it (ids sorted, once each), replacing what was there.
void save_removed_objects(const std::filesystem::path& site_dir, std::vector<std::string> ids);

// Sets the objects taken out (save_removed_objects) and makes the site's sun
// again without them (make_public_sun_layer, with the settings its sun layer
// was made with). Throws std::runtime_error if the site wasn't seeded.
void set_removed_objects(const std::filesystem::path& site_dir,
                         const std::vector<std::string>& ids, std::ostream& log);

// Takes the objects with these ids out of layers: buildings, trees (and
// their crowns' cells of the canopy grids; without the crowns grid, a site
// seeded before it, the canopy within the tree's radius of its top), walls
// and shrubs.
// Ids naming nothing are skipped. Returns how many were taken out.
std::size_t remove_objects(PublicLayers& layers, const std::vector<std::string>& ids);

// One lidar return low enough to be a wall, fence or shrub, or the ground
// beside it (site frame).
struct LowReturn {
  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  double above = 0.0;          // Over the ground, m.
  bool ground = false;         // Classified ground.
  bool first_of_many = false;  // Its pulse's first return of several.
};

struct LowObjects {
  std::vector<PublicWall> walls;
  std::vector<PublicShrub> shrubs;
};

// Walls, fences and shrubs (PublicSeedConfig's low_* and wall_*): from the
// returns under 3 m over the ground in the square of half size half (none
// at a building), the canopy (canopy_top: NaN off it) and the buildings'
// outlines (for the lots' directions).
LowObjects find_low_objects(const std::vector<LowReturn>& returns, double half,
                            const HeightMap& canopy_top,
                            const std::vector<std::vector<Eigen::Vector2d>>& outlines,
                            const PublicSeedConfig& config);

}  // namespace vg
