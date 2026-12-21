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
//     roof_owners.csv   which plane's returns are nearest, over each building
//                       with planes (RoofOwners)
//     trees.csv         crowns, and whether each stands on its own
//     crowns.asc        which tree's crown each canopy cell is (its row in
//                       trees.csv), so a tree removed takes its shade along
//     walls.csv         walls and fences, from the returns under min_height,
//                       with dense enough lidar (PublicWall)
//     shrubs.csv        shrubs, the same way (PublicShrub)
//     model.glb         the ground and the buildings in 3D, for viewing
//     layer.json        how it was made: settings, counts, vg_core version
//     imagery.json      with an aerial image: its extent (PublicImagery)
//     paved.asc, paved.json  with its infrared too: paved ground
//                       (public_paved.hpp; config::seed_site writes them)
//     tree_colours.csv  with an aerial image: the crowns' colours in it
//                       (public_colours.hpp; config::seed_site writes it)
//     soil.json         with the soil survey's answers: the soil
//                       (public_soil.hpp)
//     zone.json         with the hardiness grid's tile: the hardiness zone
//                       (public_zone.hpp)
//     frost.json        with the stations' cell: the frost dates
//                       (public_frost.hpp)
//     input/            what it was made from: lidar.vgl (cropped),
//                       footprints.geojson, boundary.csv (as drawn),
//                       imagery.png or .jpg, infrared.png or .jpg,
//                       soil_sda.json, zone.json, frost.json
//   layers/boundary/boundary.csv  with a drawn boundary: the site's boundary
//                       (boundary.hpp's format, every vertex "edited")
//
// vg_core reads files the app fetched; it never fetches (architecture.md).

#include <Eigen/Core>
#include <array>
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
inline constexpr const char* kRoofOwners = "roof_owners.csv";
inline constexpr const char* kTrees = "trees.csv";
inline constexpr const char* kCrowns = "crowns.asc";
inline constexpr const char* kWalls = "walls.csv";
inline constexpr const char* kShrubs = "shrubs.csv";
inline constexpr const char* kModel = "model.glb";
inline constexpr const char* kLayer = "layer.json";
// The seed's inputs, kept: the lidar cropped to the square (save_lidar_points),
// and the footprints as given.
inline constexpr const char* kInput = "input";
inline constexpr const char* kInputLidar = "lidar.vgl";
inline constexpr const char* kInputFootprints = "footprints.geojson";
// The boundary as the user drew it (latitude,longitude per line), and the
// image they drew it over ("imagery" and the image's own extension).
inline constexpr const char* kInputBoundary = "boundary.csv";
inline constexpr const char* kInputImagery = "imagery";
// The image's extent (imagery.json): geographic and in the site frame.
inline constexpr const char* kImagery = "imagery.json";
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
  std::string role;  // "lidar", "footprints", "imagery", "infrared", "soil", "zone"
                    // or "frost".
  std::string name;         // e.g. "USGS 3DEP PA_WesternPA_1_2019".
  std::string captured;     // When the data was captured (a year or date), as known.
  std::string licence;      // e.g. "public domain", "CC BY 4.0".
  std::string attribution;  // The line to show with anything made from it.
  std::string file;         // The file seeded from (its name only).
  std::string sha256;       // The file's content hash (hex).
};

// The usual descriptions of the two datasets the design uses (name and
// captured left for the caller).
PublicDataset usgs_3dep_dataset();
PublicDataset usa_structures_dataset();
// USDA NAIP aerial imagery as USGS's National Map serves it (public domain).
PublicDataset usgs_naip_dataset();
// Its near-infrared band (role "infrared"), for paved ground (public_paved.hpp).
PublicDataset usgs_naip_infrared_dataset();
// USDA's soil survey, SSURGO (role "soil"; public_soil.hpp).
PublicDataset usda_ssurgo_dataset();
// The 2023 USDA Plant Hardiness Zone Map's grid (role "zone"; public_zone.hpp).
PublicDataset usda_hardiness_dataset();
// NOAA NCEI's U.S. Climate Normals 1991-2020 (role "frost"; public_frost.hpp).
PublicDataset noaa_normals_dataset();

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
  int max_planes = 6;  // At most 32.
  // Where each plane holds (RoofOwners): cells this size (m), and how near
  // a plane's returns must be to a spot for the plane to count there (m).
  double roof_owner_cell = 0.5;
  double roof_owner_reach = 0.5;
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
  // Walls, fences and shrubs: from the returns low_bottom to low_top over the
  // ground (not ground, not at a building), on low_cell cells, with lidar of
  // at least low_min_density returns a m^2 (sparser lidar can't trace them;
  // experiment 22). A cell holds something low with at least 1 such return
  // (2 under a tree's crown, where the understory is) making at least
  // low_share of its returns under 3 m.
  double low_min_density = 8.0;
  double low_cell = 0.5;
  double low_bottom = 0.3;
  double low_top = 2.5;
  double low_share = 0.2;
  // A wall or fence: cells in a line (within 0.36 m of it) at least
  // wall_min_length long once its pieces are joined (gaps up to wall_join),
  // with gaps between cells under wall_gap, wall_fill of its cells taken,
  // open on both sides (occupied cells 0.75-1.5 m off it under wall_side
  // of its own), and running within wall_align_deg of the lots: the
  // buildings' main directions (with no buildings, any way).
  double wall_min_length = 4.0;
  double wall_piece = 3.0;  // m: the shortest piece found before joining.
  double wall_gap = 1.0;
  double wall_join = 3.0;
  double wall_fill = 0.7;
  double wall_side = 0.35;
  double wall_align_deg = 8.0;
  // A fence (see-through) where at least this share of its low returns are
  // a pulse's first of several (the rest went on to the ground); else a
  // wall (solid: masonry, or a privacy fence).
  double fence_first_share = 0.35;
  // A shrub: what's left, 8-connected cells with at least 2 low returns
  // each, this big (m^2) and this high (m); bigger clumps are understory or
  // clutter.
  double shrub_min_area = 1.0;
  double shrub_max_area = 20.0;
  double shrub_min_height = 0.5;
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

// Where each roof plane's returns are, over a building: a grid of cells
// (cell m, the lower-left corner at x0, y0, row-major from the bottom row),
// each holding the plane with most returns in it. A spot's roof is the
// lowest of the planes with returns within reach cells of it, or, with none
// that near, of all the planes (a pitched roof's rule). So where the lidar
// saw the roof, a plane counts only near its own returns: a stray plane
// fitted to a tree or a wall over part of a roof doesn't cut the whole roof
// down (experiment 20), while two planes meeting at a ridge or a valley still
// meet where they cross.
struct RoofOwners {
  double x0 = 0.0, y0 = 0.0, cell = 0.5;
  int width = 0, height = 0;
  int reach = 1;                   // Cells.
  std::vector<std::int8_t> plane;  // Row-major; -1: no returns.
  bool empty() const { return plane.empty(); }
  // The planes that hold at (x, y), as bits (plane i: bit i); 0: no returns
  // near, or off the grid (every plane holds).
  std::uint32_t candidates(double x, double y) const;
  // The same for the cell (col, row).
  std::uint32_t candidates_at(int col, int row) const;
};

struct PublicBuilding {
  std::string id;                        // The footprint's.
  std::vector<Eigen::Vector2d> outline;  // Site frame, counter-clockwise.
  bool house = false;                    // The building at (or nearest) the anchor.
  int roof_points = 0;
  std::vector<RoofPlane> planes;  // Empty: a flat roof at flat_height.
  RoofOwners owners;              // Where each plane holds; empty: all, everywhere.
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
  // The crown's colour in the aerial image (public_colours.hpp; the seed
  // writes it with an image it can decode): sRGB 0-1, and whether it stands
  // out from the greens (a red maple, a tree in bloom on the image's day).
  bool has_colour = false;
  Eigen::Vector3f colour = Eigen::Vector3f::Zero();
  bool distinct_colour = false;
};

// A wall or a fence along a line, from the lidar's low returns.
struct PublicWall {
  Eigen::Vector2d a = Eigen::Vector2d::Zero(), b = Eigen::Vector2d::Zero();  // Its ends.
  double height = 0.0;  // Over the ground, m: its returns' 95th percentile.
  // See-through (chain-link, wire, pickets): most of its returns were a
  // pulse's first of several. Otherwise solid.
  bool fence = false;
  double first_share = 0.0;  // That share.
  int returns = 0;
  double length() const { return (b - a).norm(); }
};

// A shrub, from the lidar's low returns.
struct PublicShrub {
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  double radius = 0.0;  // Of a circle of its area, m.
  double area = 0.0;    // m^2.
  double height = 0.0;  // Over the ground, m.
};

struct PublicLayers {
  SiteAnchor anchor;
  HeightMap ground;                                   // Site z.
  std::vector<Provenance> ground_source;              // Per cell: Public or PublicInferred.
  HeightMap canopy_top, canopy_base, canopy_through;  // NaN off the canopy.
  // Which tree each canopy cell's crown is: its index in trees plus 1; NaN
  // off the canopy, 0 in a crown too small to be a tree. Empty for sites
  // seeded before it.
  HeightMap crowns;
  std::vector<PublicBuilding> buildings;
  std::vector<PublicTree> trees;
  std::vector<PublicWall> walls;
  std::vector<PublicShrub> shrubs;
  // The lidar's returns a m^2 over the square; whether it was dense enough
  // for walls and shrubs (PublicSeedConfig::low_min_density).
  double density = 0.0;
  bool low_objects = false;
  std::size_t points = 0, ground_points = 0, roof_points = 0, canopy_points = 0;

  // The roof's height over the site frame's z 0 at (x, y) of building b,
  // from its planes (the lowest of those that hold there: RoofOwners) or its
  // flat roof.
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
  // load_lidar_points(), or a folder with a fetched EPT dataset
  // (read_ept_points(), vg_core/ept.hpp).
  std::filesystem::path lidar;
  std::filesystem::path footprints;  // GeoJSON; may be empty: no buildings.
  PublicDataset lidar_dataset = usgs_3dep_dataset();
  PublicDataset footprint_dataset = usa_structures_dataset();
  // The site's boundary as the user drew it, (latitude, longitude) per
  // vertex; empty: none. It must be a simple polygon inside the seeded
  // square; it becomes the site's boundary (layers/boundary/boundary.csv,
  // every vertex "edited") and the sun is sampled inside it.
  std::vector<Eigen::Vector2d> boundary;
  // An aerial image of the site (PNG or JPEG; may be empty: none), north up
  // in Web Mercator, covering imagery_bounds: south, west, north, east
  // (WGS84 degrees). Kept as layers/public/input/imagery.<ext>, for the map,
  // with the lidar's views of the same bounds beside it (public_views.hpp;
  // config::seed_site writes them).
  std::filesystem::path imagery;
  std::array<double, 4> imagery_bounds{};
  PublicDataset imagery_dataset = usgs_naip_dataset();
  // The same bounds in near infrared, red and green (NAIP's bands 4, 1, 2 as
  // the image's red, green and blue; PNG or JPEG; may be empty: none; needs
  // imagery). Kept as layers/public/input/infrared.<ext>; config::seed_site
  // finds the paved ground from it (public_paved.hpp).
  std::filesystem::path infrared;
  PublicDataset infrared_dataset = usgs_naip_infrared_dataset();
  // The soil survey's answers for the boundary (public_soil.hpp; may be empty: none). Kept
  // as layers/public/input/soil_sda.json; soil.json is made from it. Answers that won't
  // read are skipped, with a line in the log.
  std::filesystem::path soil;
  PublicDataset soil_dataset = usda_ssurgo_dataset();
  // The hardiness grid's tile round the anchor (public_zone.hpp; may be empty: none). Kept
  // as layers/public/input/zone.json; zone.json is the zone at the anchor. A tile that
  // won't read, or has no value there, is skipped, with a line in the log.
  std::filesystem::path zone;
  PublicDataset zone_dataset = usda_hardiness_dataset();
  // The climate normals' frost-date cell round the anchor (public_frost.hpp; may be empty:
  // none). Kept as layers/public/input/frost.json; frost.json is the frost dates of the
  // stations near the anchor. A cell that won't read, or has no station near enough, is
  // skipped, with a line in the log.
  std::filesystem::path frost;
  PublicDataset frost_dataset = noaa_normals_dataset();
};

// A seeded site's aerial image: its file and where it lies.
struct PublicImagery {
  std::filesystem::path file;
  double south = 0.0, west = 0.0, north = 0.0, east = 0.0;  // WGS84 degrees.
  // The same in the site frame: the image's left, bottom, right, top (m).
  // Web Mercator's scale differs from the site frame's by under 0.01% over a
  // site, so the image is drawn straight onto these.
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
  // The lidar's views of the same bounds, with and without the tree crowns
  // (vg_core/public_views.hpp), beside imagery.json; empty if there are none.
  std::filesystem::path crowns, bare;
};

// The image seed_site() kept, if any.
std::optional<PublicImagery> load_public_imagery(const std::filesystem::path& site_dir);

// Seeds site_dir from public data: builds the layers and writes site.json
// and layers/public/ (above). The site must have no walks yet (its frame
// would be theirs); seeding again replaces the public layers and the anchor.
// Throws std::runtime_error if it can't.
PublicLayers seed_site(const std::filesystem::path& site_dir, const PublicSeedInput& input,
                       const PublicSeedConfig& config, std::ostream& log);

// The public layers seed_site() wrote (site.json and layers/public/). Throws
// std::runtime_error if the site wasn't seeded or a file is unreadable.
PublicLayers load_public_layers(const std::filesystem::path& site_dir);
// The datasets a seeded site was made from (layers/public/sources.json): for
// the attribution the app shows. Empty if the site wasn't seeded.
std::vector<PublicDataset> load_public_datasets(const std::filesystem::path& site_dir);

// ---- The sun over a seeded site (day zero, D2)

// What shades a seeded site, for rays: the lidar's ground, the buildings
// (their walls and roofs), the walls (solid), fences (letting about 70% of
// the light through as a ray crosses one) and shrubs (as crowns, from the
// ground up), and the canopy between its base and top. Crowns
// can be solid, or let light through as the leaf-off lidar did: a ray
// through d meters of a crown whose returns reached the ground a share t of
// the time keeps exp(ln(t) d / depth) of its light (Beer-Lambert, depth the
// crown's top less its base). Past the seeded square: open.
class PublicScene {
 public:
  explicit PublicScene(const PublicLayers& layers);

  // The light reaching point (site frame) from the unit direction dir, each
  // 0 (blocked) to 1 (open): [with the ground, buildings, walls and fences
  // alone, with the crowns and shrubs solid too, with them leaf-off].
  std::array<double, 3> light(const Eigen::Vector3d& point, const Eigen::Vector3d& dir) const;
  // Whether (x, y) is inside a building.
  bool in_building(double x, double y) const;
  double ground_at(double x, double y) const;

 private:
  const PublicLayers* layers_;
  static constexpr std::uint8_t kShrub = 1, kFence = 2, kWall = 3;
  static constexpr double kFencePerStep = 0.85;  // A ray crosses a fence in about 2 steps.
  static constexpr double kShrubThrough = 0.3;   // Over a meter of shrub, leaf-off.
  HeightMap roofs_;     // The roof's site z where a building is, NaN elsewhere.
  HeightMap low_;       // Walls', fences' and shrubs' tops (site z), NaN elsewhere.
  std::vector<std::uint8_t> low_kind_;  // kShrub, kFence or kWall; 0 none.
  double top_z_ = 0.0;  // The highest anything reaches (site z).
};

struct PublicSunConfig {
  int year = 2026;
  double time_step = 1800.0;  // s, each month's 15th.
  // The sun is sampled on ground cells within this of the anchor (m), not
  // in buildings; the rest of the square only shades.
  double sample_radius = 30.0;
  double sample_height = 0.1;  // Over the ground, m.
  double step = 0.25;          // Ray march step, m.
  // Sky view: rays over the hemisphere.
  int sky_azimuths = 16;
  int sky_elevations = 6;
  int threads = 0;  // 0: all hardware threads.
};

struct PublicSun {
  // Hours of direct sun on each month's 15th, and over the year: with the
  // crowns solid (summer, full leaf: the least sun), and letting light
  // through as the leaf-off lidar did (winter: the most).
  std::vector<HeightMap> months, months_leaf_off;
  HeightMap year, year_leaf_off;
  HeightMap sky_view;  // Crowns solid.
  // Mean hours over the year per sampled cell: open sky, with the ground,
  // buildings, walls and fences, then with the crowns (and shrubs) solid,
  // and leaf-off.
  double open = 0.0, terrain_and_buildings = 0.0, solid = 0.0, leaf_off = 0.0;
  std::size_t cells = 0;
};

// The sun over a seeded site, without the objects the user took out
// (public_objects.hpp), written to layers/sun/ (as Site's sun layer,
// so the same readers work): hours_MM.asc and hours_year.asc (crowns solid),
// hours_MM_leaf_off.asc and hours_year_leaf_off.asc, sky_view.asc,
// layer.json. Throws std::runtime_error if the site wasn't seeded.
PublicSun make_public_sun_layer(const std::filesystem::path& site_dir,
                                const PublicSunConfig& config, std::ostream& log);

}  // namespace vg
