#pragma once

// The pipeline's jobs as functions: what vg replay, vg map and vg site do,
// callable from any program (the command-line apps, the C API, a desktop or
// phone app). Each takes its settings as command-line arguments, applied in
// order over the defaults (params.hpp):
//
//   --config FILE     a YAML settings file
//   --set PATH=VALUE  any setting
//   --FLAG VALUE      a setting's short flag
//
// and writes its progress to log. Bad settings throw ConfigError before any
// work starts; other failures (a recording or package that can't be read,
// a file that can't be written) throw std::runtime_error.

#include <filesystem>
#include <ostream>
#include <string>
#include <vector>

#include "vg_core/ground_layer.hpp"

namespace vg::config {

// vg replay: builds a map package in package_dir from a recording (replacing
// any package there), runs the stages in the `pipeline` setting, and saves
// the settings it was made with in the package's config.yaml. Returns false
// if a stage couldn't run (the sun stage, with no location).
bool replay(const std::filesystem::path& session, const std::filesystem::path& package_dir,
            const std::vector<std::string>& settings, std::ostream& log);

// vg map: re-runs derived stages of a package from its saved 3D map. Settings
// start from the package's config.yaml; build settings can't change (that
// needs replay), and trying throws ConfigError. "all" runs the `pipeline`
// setting. Returns false if a stage couldn't run.
bool rerun_stages(const std::filesystem::path& package_dir, std::vector<std::string> stages,
                  const std::vector<std::string>& settings, std::ostream& log);

// vg site add: registers each package into the site in site_dir (created if
// needed), running the stages registration needs on any package missing
// them, then remakes the site's current maps. A package that doesn't line up
// convincingly isn't added unless force. Returns false if one wasn't added.
bool add_to_site(const std::filesystem::path& site_dir,
                 const std::vector<std::filesystem::path>& packages, bool force,
                 const std::vector<std::string>& settings, std::ostream& log);

// vg site maps: remakes the site's current maps.
void make_site_maps(const std::filesystem::path& site_dir,
                    const std::vector<std::string>& settings, std::ostream& log);

// vg site edit: adds a user's edit to the site, then remakes its layers
// (make_site_ground). kind is `ground`, `not_ground` (an area) or `boundary`
// (a line); points in the site frame as `x y;x y;...`. The edit gets the next
// id (edit-N) and the time now (UTC). Returns its id. Throws ConfigError on a
// bad kind or points.
std::string add_site_edit(const std::filesystem::path& site_dir, const std::string& kind,
                          const std::string& points, const std::string& note,
                          std::ostream& log);

// The same with the edit's kind and points given (its id and time are set
// here). Throws ConfigError on too few points or a note of several lines.
std::string add_site_edit(const std::filesystem::path& site_dir, GroundEdit edit,
                          std::ostream& log);

// vg site delete-edit: takes the edit with this id out of the site's edits
// (either layer's), then remakes its layers. Throws ConfigError if there's
// no such edit.
void delete_site_edit(const std::filesystem::path& site_dir, const std::string& id,
                      std::ostream& log);

// vg site ground: builds the site's ground layer (layers/ground/) and feature
// elements (layers/features/) with the ground_layer and features settings,
// first running the ground stage on any visit whose package predates its
// per-cell outputs or footprint boxes.
void make_site_ground(const std::filesystem::path& site_dir,
                      const std::vector<std::string>& settings, std::ostream& log);

// vg site seed: a day-zero site from public data (public_data.hpp): the
// anchor's frame, the public layers from the lidar file and the footprint
// GeoJSON (may be empty), then the sun over them. flags, in order, each
// with a value: --lidar-name, --lidar-captured, --footprints-name, --footprints-captured,
// --vertical-datum, --half-size M, --cell M, --min-tree-top M,
// --sample-radius M and --sample-height M (where the sun is sampled), --boundary
// "LAT,LON;LAT,LON;..." (the user's, drawn), --imagery FILE, --imagery-bounds S,W,N,E,
// --imagery-name and --imagery-captured (an aerial image, kept). Throws ConfigError on an
// unknown flag or a bad value.
void seed_site(const std::filesystem::path& site_dir, double latitude, double longitude,
               const std::filesystem::path& lidar, const std::filesystem::path& footprints,
               const std::vector<std::string>& flags, std::ostream& log);

}  // namespace vg::config
