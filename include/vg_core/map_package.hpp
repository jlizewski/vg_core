#pragma once

// A map package: a directory holding the 3D map of one capture session and
// the maps derived from it.
//
//   map.vgm         the 3D map (TSDF volume + geo-reference), see volume_io.hpp
//   voxels.ply      its occupied voxels, for viewing        <- voxels stage
//   labels.ply      the same, colored by semantic class      <- voxels stage, when labeled
//   semantic.asc    class of the top labeled voxel per cell  <- semantic stage
//   surface.asc     top surface height per cell (m)        <- surface stage
//   ground.asc      bare ground height per cell (m)        <- ground stage
//   ground_state.asc   what's known of the ground per cell (vg::GroundCell)  <- ground stage
//   ground_weight.asc  how much the measured ground was seen  <- ground stage
//   ground_object.asc  the object over each cell (objects.csv id)  <- ground stage
//   objects.ply     everything on or over the ground       <- ground stage
//   objects.csv     each object: class, height, bounds, footprint  <- ground stage
//   elements.csv    what stands through waist height: posts, fences, walls  <- ground stage
//   terrain.asc     smooth contour of the ground (m)       <- terrain stage
//   features.asc    surface height above the terrain (m)   <- terrain stage
//   sky.vgs         where sky was seen, and blocked beyond depth  <- build, when labeled
//   rooflines.csv   rays where structure meets the sky (structures.hpp)  <- build, when labeled
//   skyline.csv     rays at the sky's lowest edge (skyline.hpp)  <- build, when labeled
//   canopy.asc      lowest canopy over the terrain (m)     <- sky stage
//   canopy_top.asc  highest canopy over the terrain (m)    <- sky stage
//   canopy.ply      the canopy's coarse cells              <- sky stage
//   sun_hours.asc   hours of direct sun per cell           <- sun stage
//   sun_energy.asc  clear-sky direct energy (kWh/m^2)      <- sun stage
//   layers.asc      gap to a second surface above (m)      <- layers stage (diagnostic)
//   trajectory.csv  the camera's path while mapping (t, x, y, z)  <- build
//   config.yaml     the settings it was made with (vg_core/config/mapping_config.hpp)
//   manifest.json   what each file is, and the settings each stage last ran with
//
// The 3D map is the core: it is built once from the recording (see
// vg::io::build_map_package), and each derived map is a stage that reads only
// map.vgm and the files of the stages before it, so any stage can be re-run
// with new settings without replaying the recording. The sun stage reads
// ground.asc, so re-run it after the ground stage to pick up a new ground; the
// terrain stage reads ground.asc, surface.asc and trajectory.csv.

#include <Eigen/Core>
#include <filesystem>
#include <optional>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "vg_core/ground_segmentation.hpp"
#include "vg_core/sky.hpp"
#include "vg_core/terrain.hpp"
#include "vg_core/volume_io.hpp"

namespace vg {

namespace package_file {
inline constexpr const char* kMap = "map.vgm";
inline constexpr const char* kVoxels = "voxels.ply";
inline constexpr const char* kSurface = "surface.asc";
inline constexpr const char* kGround = "ground.asc";
inline constexpr const char* kGroundPatched = "ground_patched.asc";
inline constexpr const char* kGroundState = "ground_state.asc";
inline constexpr const char* kGroundWeight = "ground_weight.asc";
inline constexpr const char* kGroundObject = "ground_object.asc";
inline constexpr const char* kObjects = "objects.ply";
inline constexpr const char* kObjectsTable = "objects.csv";
inline constexpr const char* kElements = "elements.csv";
inline constexpr const char* kTerrain = "terrain.asc";
inline constexpr const char* kFeatures = "features.asc";
inline constexpr const char* kSky = "sky.vgs";
inline constexpr const char* kRooflines = "rooflines.csv";
inline constexpr const char* kSkyline = "skyline.csv";
inline constexpr const char* kCanopy = "canopy.asc";
inline constexpr const char* kCanopyTop = "canopy_top.asc";
inline constexpr const char* kCanopyCells = "canopy.ply";
inline constexpr const char* kSunHours = "sun_hours.asc";
inline constexpr const char* kSunEnergy = "sun_energy.asc";
inline constexpr const char* kLayers = "layers.asc";
inline constexpr const char* kTrajectory = "trajectory.csv";
inline constexpr const char* kLabels = "labels.ply";
inline constexpr const char* kSemantic = "semantic.asc";
inline constexpr const char* kConfig = "config.yaml";
inline constexpr const char* kManifest = "manifest.json";
}  // namespace package_file

// Settings a stage ran with, recorded in the manifest. Values are kept as JSON
// text; use the add() overloads to build them.
class StageSettings {
 public:
  StageSettings& add(const std::string& key, double value);
  StageSettings& add(const std::string& key, float value);
  StageSettings& add(const std::string& key, int value);
  StageSettings& add(const std::string& key, std::size_t value);
  StageSettings& add(const std::string& key, bool value);
  StageSettings& add(const std::string& key, const std::string& value);
  StageSettings& add(const std::string& key, const char* value);

  // As a one-line JSON object.
  std::string json() const;

 private:
  std::vector<std::pair<std::string, std::string>> entries_;
};

struct SurfaceOptions {
  // Cell size in meters; the package's if unset.
  std::optional<double> cell_size;
};

struct GroundOptions {
  // config.cell_size is replaced by cell_size, or the package's if unset.
  GroundConfig config;
  std::optional<double> cell_size;
};

struct TerrainOptions {
  TerrainConfig config;
};

struct SkyOptions {
  CanopyConfig config;
};

struct SunOptions {
  int year = 2026;
  double step_minutes = 60.0;
  // Override the location and heading from the session's GPS.
  std::optional<double> latitude;
  std::optional<double> longitude;
  // Compass bearing of the map's +x axis, in degrees clockwise from north.
  std::optional<double> x_bearing_deg;
  // Height above the ground the sun rays start from, in meters; by default
  // one voxel, and at least 4 cm.
  std::optional<double> sample_height;
  // The sun counts only when at least this high, in degrees.
  double min_elevation_deg = 0.0;
};

struct LayersOptions {
  // Cell size in meters; the package's if unset.
  std::optional<double> cell_size;
  // Runs of voxels separated by fewer empty voxels than this count as one.
  int min_gap_voxels = 2;
};

// Starts a package in dir (created if needed) from a freshly built 3D map:
// clears any earlier package there, writes map.vgm and a new manifest
// recording build_settings.
void create_map_package(const std::filesystem::path& dir, const TsdfVolume& volume,
                        const MapMetadata& metadata, const StageSettings& build_settings,
                        std::ostream& log);

// An existing package, for running its derived stages. Progress and timings
// are written to log.
class MapPackage {
 public:
  // Loads dir/map.vgm. Throws std::runtime_error if it can't.
  MapPackage(std::filesystem::path dir, std::ostream& log);

  const std::filesystem::path& dir() const { return dir_; }
  const TsdfVolume& volume() const { return map_.volume; }
  const MapMetadata& metadata() const { return map_.metadata; }

  // Re-tunes how much fused weight a voxel needs to count as part of the map
  // (TsdfConfig::min_weight; the map's own value by default) for the stages
  // run after this. Higher drops more floating noise, and more faint detail.
  void set_min_weight(float min_weight);

  // Specks: groups of voxels connected to nothing else, smaller than this
  // many cubic meters, are left out of every stage run after this (0 keeps
  // them). They're mostly left by noisy depth.
  void set_min_blob_volume(double volume);

  // Votes a voxel needs before its semantic class counts (labels.ply,
  // semantic.asc); fewer leave it unknown.
  void set_min_label_votes(int votes) { min_label_votes_ = votes; }
  static constexpr double kDefaultMinBlobVolume = 0.01;

  // Centers of the occupied voxels (specks left out), in meters.
  std::vector<Eigen::Vector3d> occupied_centers();

  // voxels.ply: the occupied voxels, for viewing; and labels.ply, colored by
  // semantic class, when the map has label votes.
  void make_voxels();

  // semantic.asc: per cell, the semantic class (a SemanticClass value) of
  // the highest occupied voxel with one, i.e. what's seen from above. Returns
  // false, writing nothing, if the map has no labels.
  bool make_semantic(const SurfaceOptions& options = {});

  // surface.asc: the highest surface point per cell.
  void make_surface(const SurfaceOptions& options = {});

  // ground.asc and objects.ply: see segment_ground(); and what each walk
  // knows of the ground per cell, for combining walks in a site:
  // ground_state.asc (GroundCell; no data for None), ground_weight.asc
  // (measured cells only), ground_object.asc (the objects.csv id of the
  // largest object over the cell) and objects.csv.
  void make_ground(const GroundOptions& options = {});

  // terrain.asc: a smooth contour of the ground fitted to ground.asc's seen
  // cells and the walked path (trajectory.csv), see fit_terrain(); and
  // features.asc: surface.asc above it, when there is one. Returns false,
  // writing nothing, if there is no ground map (run the ground stage first).
  bool make_terrain(const TerrainOptions& options = {});

  // canopy.asc, canopy_top.asc and canopy.ply: the canopy beyond depth's
  // reach, from sky.vgs over terrain.asc (see make_canopy()). Returns false,
  // writing nothing, without them (a recording without labels, or no terrain
  // stage yet).
  bool make_sky(const SkyOptions& options = {});

  // sun_hours.asc and sun_energy.asc over ground.asc. Returns false, writing
  // nothing, if the package has no ground map or its location is unknown (no
  // GPS in the session and no latitude/longitude given).
  bool make_sun(const SunOptions& options);

  // layers.asc: a diagnostic of ghost surfaces, see find_surface_layers().
  void make_layers(const LayersOptions& options = {});

 private:
  // All occupied voxels, sorted, computed once.
  const std::vector<Eigen::Vector3i>& occupied();
  std::filesystem::path path(const char* file) const { return dir_ / file; }
  void save_ground_cells(const GroundSegmentation& split, double voxel_size) const;

  std::filesystem::path dir_;
  std::ostream& log_;
  SavedMap map_;
  std::optional<std::vector<Eigen::Vector3i>> occupied_;
  // Voxels left out as specks, for the stages that work from the TSDF.
  std::vector<Eigen::Vector3i> specks_;
  double min_blob_volume_ = kDefaultMinBlobVolume;
  int min_label_votes_ = 2;
};

// Rewrites dir's manifest.json, recording settings for stage (replacing what
// it last ran with) and keeping the other stages' entries. Done by each stage.
void update_manifest(const std::filesystem::path& dir, const MapMetadata& metadata,
                     double voxel_size, const std::string& stage, const StageSettings& settings);

}  // namespace vg
