#pragma once

// Structures: what stands in or at the edge of a site and is too tall for the
// phone's depth (the house, a garage, a tall fence), as facades: a wall's base
// line in the site frame, and the height of what stands on it along its
// length (stage 3, docs/design/structures.md).
//
// The height comes from where structure meets the sky in the frames' labels:
// each such pixel is a ray from the camera (roofline evidence, gathered while
// a walk is built: rooflines.csv in its package), and where it crosses a
// facade's base line it meets the facade's vertical plane, at the roofline's
// height there. The base is within depth's reach, so the distance is measured,
// not guessed. On the yard's walks (3.1) these heights matched depth's on
// fence tops to 0.21 m within 5 m, with no bias. Where no ray reached a
// stretch, a low structure's height comes from depth (the features map), and
// a stretch with neither is unknown: a target for a station.

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "vg_core/boundary.hpp"
#include "vg_core/ground_layer.hpp"
#include "vg_core/height_map.hpp"
#include "vg_core/registration.hpp"
#include "vg_core/sensor_data.hpp"

namespace vg {

namespace structure_layer_file {
inline constexpr const char* kDir = "layers/structures";
inline constexpr const char* kFacades = "facades.csv";
inline constexpr const char* kStretches = "stretches.csv";
inline constexpr const char* kInfo = "layer.json";
inline constexpr const char* kEdits = "edits.csv";
inline constexpr const char* kStations = "stations.csv";
inline constexpr const char* kWallWalk = "wall_walk.csv";
}  // namespace structure_layer_file

// A ray from a camera through a pixel where structure meets the sky above it.
struct RooflineRay {
  double t = 0.0;  // Seconds into the recording (for showing it).
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();  // Unit length.
};

struct RooflineConfig {
  // Every Nth image column.
  int column_stride = 2;
  // Structure within this many pixels under the sky's lowest edge counts: a
  // fringe of tree or unknown pixels often lies between (3.1).
  int gap = 3;
};

// The frame's roofline rays (none without labels): per image column, at the
// topmost edge of the sky, if structure lies within config.gap pixels under
// it; in the frame of world_from_camera (camera optical frame).
std::vector<RooflineRay> roofline_rays(const DepthFrame& frame,
                                       const Eigen::Isometry3d& world_from_camera,
                                       const RooflineConfig& config = {});

// rooflines.csv: t, origin, direction per ray. Throw std::runtime_error if it
// can't be written or read.
void save_roofline_rays(const std::vector<RooflineRay>& rays, const std::filesystem::path& path);
std::vector<RooflineRay> load_roofline_rays(const std::filesystem::path& path);

// A facade's base line, in the site frame.
struct Facade {
  std::string id;  // f1, f2, ... in the order found (longest first).
  Eigen::Vector2d a = Eigen::Vector2d::Zero();
  Eigen::Vector2d b = Eigen::Vector2d::Zero();
  std::size_t cells = 0;  // Structure cells it was fit to.
  // What it is: from the semantic map's structure cells (label), or from the
  // 3D map's columns (part 2): a wall (full from the ground up) or raised (a
  // deck or porch: open under its floor, then full).
  enum class Kind { Label, Wall, Raised } kind = Kind::Label;
  // From the 3D map: how full its column is, 0.5-1.5 m, 1.5-2.5 m and
  // 3.2-4 m over the ground (0-1).
  double fill_low = 0.0, fill_mid = 0.0, fill_top = 0.0;
  double length() const { return (b - a).norm(); }
};

const char* facade_kind_name(Facade::Kind kind);

// Walls from the 3D map (structures part 2, S1; docs/design/structures.md):
// per map cell, which 0.1 m bins of the column between `low` and `high` over
// the ground hold an occupied voxel, over every walk of the site. A cell with
// min_filled metres of its column full, not plant or tree, is a wall cell.
// Walls are found square to the site's dominant direction (the one whose
// projection makes the wall cells' histogram peakiest) and at right angles
// to it: each a peak across them, through its band's middle, split along it
// at gaps. On yard7's free walks along the house (2026-12-11) these were the
// house's and the deck's edges, where the label cells gave dozens of pieces.
struct WallConfig {
  // The column's bins (at most 64): to 6 m, so a wall's top within depth's
  // reach (yard7's eaves, 4.27 m, from 2-3 m away) is in them.
  double low = 0.5;
  double high = 6.0;
  double bin = 0.1;
  double min_filled = 1.2;
  // The grid reaches this far past the ground layer (walls stand where the
  // ground seen ends), its ground there the nearest known.
  double margin = 3.0;
  double peak_bin = 0.15;
  int min_peak = 6;        // Cells in a peak (smoothed).
  double band = 0.3;       // A wall's cells: within this of its line.
  double max_gap = 1.0;
  double min_length = 1.2;
  std::size_t min_cells = 8;
  double same_wall = 0.45;  // Parallel walls nearer than this are one.
  // Raised: its column under 1.5 m less full than this share of 1.5-2.5 m,
  // and over 3.2 m less full than raised_top.
  double raised_ratio = 0.7;
  double raised_top = 0.25;
  // A wall is cut where its kind changes, judged per piece this long (m).
  double kind_piece = 1.0;
};

struct WallColumns {
  Eigen::Vector2d origin = Eigen::Vector2d::Zero();  // Of cell (0, 0)'s lower left.
  double cell_size = 0.0;
  int width = 0;
  int height = 0;
  int bins = 0;
  double low = 0.0;
  double bin = 0.1;
  std::vector<std::uint64_t> occupied;  // Per cell, bit i: bin i holds something.
  std::uint64_t at(int x, int y) const {
    return occupied[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                    static_cast<std::size_t>(x)];
  }
  double filled(int x, int y) const;  // Metres of the column occupied.
  // The top of the highest occupied bin (m over the ground); 0 if none.
  double top(int x, int y) const;
};

// The columns of the voxels given (site frame, one list per walk) over the
// ground (the ground layer's heights, cell for cell).
WallColumns wall_columns(const std::vector<std::vector<Eigen::Vector3d>>& walks,
                         const HeightMap& ground, const WallConfig& config = {});

// Walls from the columns; semantic: the site's semantic map (plant and tree
// cells aren't walls), may be empty.
std::vector<Facade> find_walls(const WallColumns& columns, const HeightMap& semantic,
                               const WallConfig& config = {});

// Carving the top (part 2, S2): a roofline ray passes above everything it
// crosses, so a column of space is no taller than the lowest ray over it.
// Per facade, rays from cameras in front of it that pass over it (within
// its length) carve a grid from `before` in front to `behind` it; per
// stretch, the eave is the carved top at the wall's line and the roof the
// highest carved top behind it where at least min_rays crossed. On yard7's
// house (tape: eaves 4.27 m, ridge 5.49 m): 4.25-4.59 m and 5.3-5.6 m.
struct CarveConfig {
  double cell = 0.2;
  double before = 1.0;
  double behind = 8.0;
  double max_distance = 30.0;
  std::size_t min_rays = 10;
  double eave_band = 0.2;    // The wall's line: from it to this far behind.
  double front_reach = 8.0;  // Cameras this near tell the facade's front.
  // Depth's top of a wall, from the columns (when given): the highest
  // occupied bins within this of its line (the overhang), their 90th
  // percentile, over at least depth_cells cells. It's the eave where it
  // reaches one (yard7: 4.0-4.7 m against the tape's 4.27 m), carving then
  // giving the roof.
  double depth_reach = 0.6;
  std::size_t depth_cells = 3;
};

struct FacadeConfig {
  // The semantic map's class value for structure (SemanticClass::Structure).
  int structure_class = 4;
  // A cell is on a line within this distance of it (m).
  double inlier_distance = 0.2;
  // Cells along a line farther apart than this (m) are separate facades.
  double max_gap = 1.0;
  // Facades shorter than this (m), or fit to fewer cells, are left out.
  double min_length = 1.5;
  std::size_t min_cells = 8;
  int max_facades = 60;
  // Line hypotheses tried per facade found.
  int hypotheses = 400;
};

// Straight runs of the semantic map's structure cells (a site's
// current/semantic.asc), found one at a time, longest first (an L-shaped wall
// is two facades).
std::vector<Facade> find_facades(const HeightMap& semantic, const FacadeConfig& config = {});

// Where a ray first crosses a facade's base line, in front of it.
struct FacadeHit {
  std::size_t facade = 0;
  double s = 0.0;          // Along the facade from a (m).
  double height = 0.0;     // Site frame z of the roofline point.
  double distance = 0.0;   // Horizontal, from the ray's origin (m).
};
bool cross_facades(const std::vector<Facade>& facades, const RooflineRay& ray, double min_distance,
                   double max_distance, FacadeHit& hit);

struct StructureConfig {
  // Where facades come from: the 3D map's walls (part 2), else (none found,
  // or chosen) the semantic map's structure cells.
  enum class Walls { Voxels, Labels } walls = Walls::Voxels;
  WallConfig wall;
  CarveConfig carve;
  FacadeConfig facades;
  // Stretches along a facade the height is estimated over (m).
  double bin = 0.5;
  // Rays meeting a facade nearer than this or farther (m) aren't used: too
  // near, the base's error dominates; too far, the angle's.
  double min_distance = 1.0;
  double max_distance = 30.0;
  // A hit lower than this over the ground (m) isn't a roofline.
  double min_height = 0.5;
  // A stretch is traced with at least this many hits.
  std::size_t min_hits = 5;
  // Depth's height of a stretch: the highest feature within this of its
  // base line (m).
  double depth_reach = 0.4;
  // A structure_height edit's line sets the stretches whose middle is within
  // this of it (m).
  double edit_reach = 0.75;
};

// One stretch of a facade.
struct FacadeStretch {
  double s_from = 0.0;
  double s_to = 0.0;
  // Where its height came from: traced (rooflines), depth (the features map:
  // the structure is within depth's reach), or unknown.
  // edited: a structure_height edit set it (it wins over the walks).
  // carved: from carving (part 2), the eave at the wall's line.
  enum class Source { Traced, Depth, Unknown, Edited, Carved } source = Source::Unknown;
  double height = 0.0;  // Over the ground at the base (m); 0 if unknown.
  double q25 = 0.0;     // Of the traced heights, when traced.
  double q75 = 0.0;
  std::size_t hits = 0;
  std::size_t walks = 0;  // Walks with a hit here.
  double depth_height = 0.0;  // Depth's, when it has one (0 if not).
  std::string edit;  // The edit that set or removed it, if one did.
  // Carving: the roof's top behind the wall, and how far behind; the rays
  // that passed over it (0 when not carved).
  double roof = 0.0;
  double roof_back = 0.0;
  std::size_t rays = 0;
};

struct StructureLayer {
  std::vector<Facade> facades;
  std::vector<std::vector<FacadeStretch>> stretches;  // Per facade.
  // Facades a not_structure edit took out whole (ids), and stretches it
  // took out of the rest are left out of stretches.
  std::vector<std::string> removed;
};

// A walk's rays, moved into the site frame.
struct WalkRooflines {
  std::string walk;
  std::vector<RooflineRay> rays;
};

// The layer: facades from the semantic map, each stretch's height from every
// walk's rays (robust: the median), else depth's (features: height over the
// terrain), else unknown. ground: the site's ground heights (the roofline's
// height is over the ground at the base).
// Edits (structure_height, not_structure; others are ignored) win: a
// stretch within edit_reach of a structure_height line takes its height there
// (interpolated along the line), and one whose middle is in a not_structure
// area is left out.
// The same with the facades given (e.g. find_walls()'s), and the columns
// they came from (for depth's top of each stretch; may be null).
StructureLayer estimate_structures(std::vector<Facade> facades, const HeightMap& ground,
                                   const HeightMap& features,
                                   const std::vector<WalkRooflines>& walks,
                                   const StructureConfig& config = {},
                                   const std::vector<GroundEdit>& edits = {},
                                   const WallColumns* columns = nullptr);

StructureLayer estimate_structures(const HeightMap& semantic, const HeightMap& ground,
                                   const HeightMap& features,
                                   const std::vector<WalkRooflines>& walks,
                                   const StructureConfig& config = {},
                                   const std::vector<GroundEdit>& edits = {});

// Where to stand to trace a facade's top (stage 3.3): a spot on the site's
// ground about as far back from the facade as it's likely tall, looking at a
// run of stretches whose height is unknown or doubtful.
struct Station {
  std::string id;  // s1, s2, ... in order of need (unknown first, longest first).
  std::string facade;
  double s_from = 0.0;  // The run of the facade it looks at (m along it).
  double s_to = 0.0;
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double heading = 0.0;    // Radians, counter-clockwise from x: at the run's middle.
  double distance = 0.0;   // To the run's middle (m).
  double look_up = 0.0;    // Elevation to the expected top from the phone's height (rad).
  double expected = 0.0;   // The height it's expected to be (m), for the look up.
  // unknown (no height), depth (depth measured it, and it may be taller than
  // depth reaches), or doubtful (traced by one walk, or widely spread).
  std::string reason;
};

struct StationConfig {
  // A run of stretches looked at from one station is at most this long (m).
  double max_run = 6.0;
  // Runs shorter than this (m) aren't worth a station.
  double min_run = 1.0;
  // A depth height at or over this (m) may be the top of what depth reaches,
  // not of the structure: doubtful; unless at least min_rays rays passed
  // over it (the sky seen above it).
  double depth_reach_height = 2.0;
  std::size_t min_rays = 10;
  // A traced stretch is doubtful seen by fewer walks than this, or spread
  // (q75 - q25) over max_spread (m).
  std::size_t min_walks = 2;
  double max_spread = 0.5;
  // The height assumed of an unknown stretch (m), for where to stand.
  double assumed_height = 4.0;
  // How far back to stand: the expected height, within these (m).
  double min_distance = 3.0;
  double max_distance = 8.0;
  // The phone's height over the ground (m), for the look up.
  double phone_height = 1.5;
  int max_stations = 20;
};

// Stations for the layer's unknown and doubtful stretches. ground_state: the
// ground layer's states (state.asc): a station stands on measured or filled
// ground (inside the site, walkable), on the facade's side that has it.
// Runs no spot fits are left out.
std::vector<Station> plan_stations(const StructureLayer& layer, const HeightMap& ground_state,
                                   const StationConfig& config = {});

// The wall walk (structures part 2, S3): where to walk to see the walls that
// still need it, each a leg along a facade about `distance` out on the side
// with the site's walkable ground (measured or filled), from a metre before
// it to a metre past, the longest walkable run of it. A facade needs one
// when a stretch of it would need a station, or no rays have passed over it
// yet (its top never seen against the sky with its base in depth's reach).
// Legs in walking order: the longest first, then the nearest each time, one
// joined on to the last where it starts near its end.
struct WallWalkConfig {
  double distance = 3.0;
  double past = 1.0;      // Past each end (m).
  // The boundary fallback: structure edges within this of a facade (m).
  double facade_near = 2.0;
  double step = 0.5;      // Points along a leg (m).
  double max_gap = 1.0;   // Unwalkable gaps a leg may cross (m).
  double min_leg = 1.5;
  double min_facade = 2.0;  // Shorter facades (fragments) get no leg.
  double join = 1.5;        // A leg starting this near the last one's end continues it.
  StationConfig stations;
};

struct WallWalkLeg {
  std::string facade;
  std::vector<Eigen::Vector3d> points;  // Site frame, on the ground.
  double length() const;
};

std::vector<WallWalkLeg> plan_wall_walk(const StructureLayer& layer, const HeightMap& ground_state,
                                        const HeightMap& ground, const WallWalkConfig& config = {});

// With no walls from the 3D maps (no walk looked at one): the boundary's
// structure edges where a facade runs along them, `distance` inside the
// boundary. Legs are named "boundary".
std::vector<WallWalkLeg> plan_boundary_walk(const std::vector<BoundaryVertex>& boundary,
                                            const StructureLayer& layer,
                                            const HeightMap& ground_state, const HeightMap& ground,
                                            const WallWalkConfig& config = {});

// wall_walk.csv: leg, facade, x, y, z per point. Empty when there's none.
std::vector<WallWalkLeg> load_wall_walk(const std::filesystem::path& site_dir);

// A site's structures layer as last made (layers/structures/: facades.csv,
// stretches.csv; stations.csv). Empty if it hasn't been made. Throws
// std::runtime_error on a malformed file.
StructureLayer load_structure_layer(const std::filesystem::path& site_dir);
std::vector<Station> load_stations(const std::filesystem::path& site_dir);

// Tracing a site's facades live (stage 3.4), in the world frame of the AR
// session being recorded: the frames' roofline rays, as they come, crossed
// with the facades; per stretch, the heights traced so far. For drawing the
// roofline over the camera while the user pans along it at a station. The
// evidence that counts is the station's recording itself, added to the site
// as a walk (its rooflines.csv): this is only feedback.
class LiveRooflines {
 public:
  // A stretch as drawn: its base line's ends in the session's world frame
  // (z on the ground), the layer's height and source, and the live trace.
  struct Stretch {
    std::size_t facade = 0;
    Eigen::Vector3d from = Eigen::Vector3d::Zero();
    Eigen::Vector3d to = Eigen::Vector3d::Zero();
    double height = 0.0;
    FacadeStretch::Source source = FacadeStretch::Source::Unknown;
    std::size_t live_hits = 0;
    double live_height = 0.0;  // Median of the live hits (0 without).
  };
  // A station in the session's world frame: where to stand (z on the
  // ground), the heading to face (radians from the world's x), and the
  // middle of the stretch it looks at.
  struct WorldStation {
    Station station;
    std::size_t facade = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double heading = 0.0;
    Eigen::Vector3d target = Eigen::Vector3d::Zero();
  };

  // site_from_world: where the session's world sits in the site.
  LiveRooflines(StructureLayer layer, std::vector<Station> stations, HeightMap ground,
                const MapTransform& site_from_world, const StructureConfig& config = {});
  // For the site in site_dir (its structures layer as last made) and the
  // tracking frame of the walk being recorded (placed as live guidance is:
  // by a walk of that session in the site, or by relocalization). Throws
  // std::runtime_error, saying why, without a layer or a placement.
  static LiveRooflines for_site(const std::filesystem::path& site_dir,
                                const std::string& tracking_frame,
                                const StructureConfig& config = {});

  // A frame's rays (none without labels), seen from world_from_camera
  // (optical frame, the session's world).
  void add_frame(const DepthFrame& frame, const Eigen::Isometry3d& world_from_camera);

  const std::vector<Stretch>& stretches();
  const std::vector<WorldStation>& stations() const { return stations_; }
  std::size_t rays() const { return rays_; }

 private:
  StructureLayer layer_;
  HeightMap ground_;
  MapTransform site_from_world_;
  StructureConfig config_;
  std::vector<WorldStation> stations_;
  std::vector<Stretch> stretches_;
  // Per stretch (index into stretches_): live heights.
  std::vector<std::vector<double>> live_;
  // Per facade, the index of its first stretch in stretches_.
  std::vector<std::size_t> first_;
  std::size_t rays_ = 0;
  bool dirty_ = true;
};

// A ray moved by a site placement.
RooflineRay to_site(const RooflineRay& ray, const MapTransform& site_from_map);

const char* stretch_source_name(FacadeStretch::Source source);

}  // namespace vg
