#pragma once

// A day-zero site from public data (docs/design/day-zero.md): before anyone
// walks the yard, the USGS 3DEP lidar and the buildings' footprints (FEMA and
// ORNL's USA Structures) around the phone's GPS give the ground, the house and
// the buildings near it, and the trees as a canopy surface.
//
// The site's frame is then east-north-up at an anchor (the spot the user
// confirmed): x east, y north, z up in meters, z 0 at the lidar's ground
// under the anchor. site.json keeps the anchor, so the site is placed on the
// Earth exactly. Seeding writes
//
//   site.json           the anchor (site_file::kAnchor)
//   layers/public/
//     sources.json      each dataset: what it is, its date and licence, the
//                       attribution to show, the file and its SHA-256
//     ground.asc        the lidar's ground, site z
//     ground_source.asc 5 where lidar ground points fell in the cell, 6
//                       where it was filled from around (Provenance codes)
//     canopy_top.asc    trees' height over the ground, m (the highest return)
//     canopy_base.asc   where their crowns start over the ground, m
//     canopy_through.asc the share of the lidar's pulses there that reached
//                       the ground, 0-1 (leaf-off lidar: an upper bound for
//                       summer)
//     buildings.csv     every building: its footprint, ground, eaves, ridge
//     roof_planes.csv   the roof planes fitted to the lidar, per building
//     trees.csv         crowns, and whether each stands on its own
//     model.glb         the ground and the buildings in 3D, for viewing
//     layer.json        how it was made: settings, counts, vg_core version
//
// vg_core reads files the app fetched; it never fetches (architecture.md).

#include <Eigen/Core>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "vg_core/geo_reference.hpp"
#include "vg_core/ground_layer.hpp"
#include "vg_core/height_map.hpp"
#include "vg_core/surface_mesh.hpp"

namespace vg {

namespace site_file {
inline constexpr const char* kAnchor = "site.json";
inline constexpr const char* kPublic = "layers/public";
}  // namespace site_file

namespace public_file {
inline constexpr const char* kSources = "sources.json";
inline constexpr const char* kGround = "ground.asc";
inline constexpr const char* kGroundSource = "ground_source.asc";
inline constexpr const char* kCanopyTop = "canopy_top.asc";
inline constexpr const char* kCanopyBase = "canopy_base.asc";
inline constexpr const char* kCanopyThrough = "canopy_through.asc";
inline constexpr const char* kBuildings = "buildings.csv";
inline constexpr const char* kRoofPlanes = "roof_planes.csv";
inline constexpr const char* kTrees = "trees.csv";
inline constexpr const char* kModel = "model.glb";
inline constexpr const char* kLayer = "layer.json";
}  // namespace public_file

// Where a seeded site's frame is on the Earth.
struct SiteAnchor {
  double latitude = 0.0;  // WGS84 degrees.
  double longitude = 0.0;
  // The height of z 0 in the lidar's vertical datum (m): its ground under
  // the anchor.
  double ground_height = 0.0;
  std::string vertical_datum;  // As the lidar's source gives it, e.g. "NAVD88".
};

// The site's anchor from site_dir/site.json, if it was seeded.
std::optional<SiteAnchor> load_site_anchor(const std::filesystem::path& site_dir);
void save_site_anchor(const std::filesystem::path& site_dir, const SiteAnchor& anchor);
// The anchor as a geo-reference of the site frame: x east (heading 0),
// exactly (heading_sigma 0); altitude is the ground height.
GeoReference geo_reference_of(const SiteAnchor& anchor);

// One lidar return.
struct LidarPoint {
  double latitude = 0.0;  // WGS84 degrees.
  double longitude = 0.0;
  float z = 0.0f;                   // Height in the source's vertical datum, m.
  std::uint8_t classification = 0;  // ASPRS: 2 ground, 6 building, ...
  std::uint8_t return_number = 1;
  std::uint8_t returns = 1;  // Number of returns of its pulse.
};

// Reads lidar returns: a .csv with a header and columns latitude, longitude,
// z, class, return, returns (in any order, by name); or the binary file
// save_lidar_points() writes (docs/formats.md, "Lidar points"). Throws
// std::runtime_error if it can't.
std::vector<LidarPoint> load_lidar_points(const std::filesystem::path& path);
void save_lidar_points(const std::filesystem::path& path, const std::vector<LidarPoint>& points);

// A building's outline from a footprint dataset.
struct Footprint {
  std::string id;                     // The dataset's id for it (BUILD_ID, ...), else its index.
  std::vector<Eigen::Vector2d> ring;  // (longitude, latitude), degrees; not closed.
  double height = std::numeric_limits<double>::quiet_NaN();  // The dataset's, m, if any.
};

// Every polygon's outer ring in a GeoJSON file (Polygon and MultiPolygon
// features, WGS84). Throws std::runtime_error if it can't read it.
std::vector<Footprint> load_footprints_geojson(const std::filesystem::path& path);

// What a dataset is, for sources.json and the attribution the app shows.
struct PublicDataset {
  std::string role;         // "lidar" or "footprints".
  std::string name;         // e.g. "USGS 3DEP PA_WesternPA_1_2019".
  std::string captured;     // When the data was captured (a year or date), as known.
  std::string licence;      // e.g. "public domain", "US government work".
  std::string attribution;  // The line to show with anything made from it.
  std::string file;         // The file seeded from (its name only).
  std::string sha256;       // The file's content hash (hex).
};

// The usual descriptions of the two datasets the design uses (name and
// captured left for the caller).
PublicDataset usgs_3dep_dataset();
PublicDataset usa_structures_dataset();

// A file's SHA-256, as lower-case hex. Throws std::runtime_error if it can't
// read it.
std::string sha256_hex(const std::filesystem::path& path);
std::string sha256_hex_of(const std::string& bytes);

struct PublicSeedConfig {
  // The square seeded: this far from the anchor east, west, north and south (m).
  double half_size = 55.0;
  // Cell size of the ground and canopy grids (m). The lidar has about 5
  // returns a square meter, fewer on the ground.
  double cell_size = 1.0;
  // Returns lower than this over the ground aren't trees or roofs (m).
  double min_height = 2.0;
  // Canopy returns closer than this to a footprint are the building's (m).
  double building_buffer = 1.0;
  // Roof returns are those inside a footprint or this close outside it (m):
  // the footprint traces the roof's edge, give or take.
  double roof_margin = 0.3;
  // Roof planes: sequential RANSAC.
  int plane_iterations = 3000;
  double plane_distance = 0.15;  // A return this close to a plane is on it (m).
  int min_plane_points = 25;
  int max_planes = 6;
  double max_roof_slope_deg = 66.0;
  // Under this many roof returns, a flat roof at their 95th percentile.
  int min_roof_points = 30;
  // Without roof returns: the footprint's own height, else this (m).
  double default_height = 3.0;
  // Trees: tops are local maxima of the canopy (smoothed by this sigma, in
  // cells) at least this high (m), within 2 cells (3 for trees over
  // wide_top_above).
  double smooth_sigma = 1.0;
  double min_tree_top = 2.5;
  double wide_top_above = 12.0;
  double min_crown_area = 4.0;  // m^2.
  // A crown stands on its own if it's no wider than this (equivalent
  // radius, m) and at least this share of its edge borders open ground,
  // not other crowns. A crown reaching the seeded square's edge never does:
  // what's past it is unknown.
  double standalone_max_radius = 6.0;
  double standalone_open_edge = 0.5;
  // Crown base: this percentile of its returns' heights over the ground.
  double base_percentile = 10.0;
  // Seed for RANSAC, so a seed gives the same site every time.
  std::uint32_t seed = 1;
};

struct RoofPlane {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  // Unit, pointing up.
  Eigen::Vector3d center = Eigen::Vector3d::Zero();   // Site frame.
  int points = 0;
  double rms = 0.0;  // m.
  double slope_deg() const;
  double facing_deg() const;  // Compass bearing the plane faces down to.
  // The plane's height at (x, y).
  double z_at(double x, double y) const;
};

struct PublicBuilding {
  std::string id;                        // The footprint's.
  std::vector<Eigen::Vector2d> outline;  // Site frame, counter-clockwise.
  bool house = false;                    // The building at (or nearest) the anchor.
  int roof_points = 0;
  std::vector<RoofPlane> planes;  // Empty: a flat roof at flat_height.
  double flat_height = 0.0;       // Over the ground, m; with no planes.
  // Where the roof is: Public (planes fitted to lidar returns), or
  // PublicInferred (a flat roof from few returns, or the footprint's height).
  Provenance roof_source = Provenance::Public;
  // Over the lidar's ground (m): the roof's height at the outline (median)
  // and its highest.
  double eaves = 0.0;
  double ridge = 0.0;
  double area = 0.0;  // m^2.
};

struct PublicTree {
  Eigen::Vector2d top = Eigen::Vector2d::Zero();  // Site frame.
  double height = 0.0;                            // Over the ground, m.
  double radius = 0.0;                            // Of a circle of the crown's area, m.
  double area = 0.0;
  double base = std::numeric_limits<double>::quiet_NaN();  // Over the ground, m.
  double through = 0.0;  // Share of the crown's returns that are ground.
  bool standalone = false;
};

struct PublicLayers {
  SiteAnchor anchor;
  HeightMap ground;                                   // Site z.
  std::vector<Provenance> ground_source;              // Per cell: Public or PublicInferred.
  HeightMap canopy_top, canopy_base, canopy_through;  // NaN off the canopy.
  std::vector<PublicBuilding> buildings;
  std::vector<PublicTree> trees;
  std::size_t points = 0, ground_points = 0, roof_points = 0, canopy_points = 0;

  // The roof's height over the site frame's z 0 at (x, y) of building b,
  // from its planes (the lowest at each spot) or its flat roof.
  double roof_z(const PublicBuilding& b, double x, double y) const;
  // The ground's height (site z) at (x, y), bilinear between cell centers.
  double ground_at(double x, double y) const;
  // The house, if any.
  const PublicBuilding* house() const;
};

// Builds the public layers around anchor (its latitude and longitude; the
// ground height is found from the lidar and set in the result's anchor).
// Throws std::runtime_error without lidar ground returns near the anchor.
PublicLayers build_public_layers(const std::vector<LidarPoint>& lidar,
                                 const std::vector<Footprint>& footprints, const SiteAnchor& anchor,
                                 const PublicSeedConfig& config, std::ostream& log);

// The ground and the buildings (walls from the outlines, roofs from the
// planes), as parts "ground" and "buildings".
std::vector<MeshPart> public_model(const PublicLayers& layers);

struct PublicSeedInput {
  double latitude = 0.0;  // The anchor.
  double longitude = 0.0;
  std::string vertical_datum = "NAVD88";
  std::filesystem::path lidar;       // load_lidar_points()
  std::filesystem::path footprints;  // GeoJSON; may be empty: no buildings.
  PublicDataset lidar_dataset = usgs_3dep_dataset();
  PublicDataset footprint_dataset = usa_structures_dataset();
};

// Seeds site_dir from public data: builds the layers and writes site.json
// and layers/public/ (above). The site must have no walks yet (its frame
// would be theirs); seeding again replaces the public layers and the anchor.
// Throws std::runtime_error if it can't.
PublicLayers seed_site(const std::filesystem::path& site_dir, const PublicSeedInput& input,
                       const PublicSeedConfig& config, std::ostream& log);

}  // namespace vg
