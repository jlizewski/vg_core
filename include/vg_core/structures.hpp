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
#include <filesystem>
#include <string>
#include <vector>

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
  double length() const { return (b - a).norm(); }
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
  enum class Source { Traced, Depth, Unknown, Edited } source = Source::Unknown;
  double height = 0.0;  // Over the ground at the base (m); 0 if unknown.
  double q25 = 0.0;     // Of the traced heights, when traced.
  double q75 = 0.0;
  std::size_t hits = 0;
  std::size_t walks = 0;  // Walks with a hit here.
  double depth_height = 0.0;  // Depth's, when it has one (0 if not).
  std::string edit;  // The edit that set or removed it, if one did.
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
  // not of the structure: doubtful.
  double depth_reach_height = 2.0;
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
