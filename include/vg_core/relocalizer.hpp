#pragma once

// Relocalization (guided mapping stage 5, docs/design/relocalization.md):
// placing a new walk's world in the site while it's walked, before any of it
// is added. The live map so far is registered against the site's reference
// every few meters walked; a placement is clear once the best fit stays the
// same over tries in a row, each fitting well and beating its rivals by the
// geometry alone, as the map grows: short maps are often ambiguous, and a
// wrong placement would mislead every later step. A wrong match tends to move
// as the map grows; a right one stays (measured: vg reloc eval, 5.2).
//
// The live map comes as registration takes it (RegistrationInput: features,
// terrain, standing voxels), whatever made it: on the PC, replays of the walk
// so far (vg reloc eval); on the phone, the live map builder.

#include <optional>
#include <ostream>
#include <vector>

#include "vg_core/geo_reference.hpp"
#include "vg_core/ground_segmentation.hpp"
#include "vg_core/registration.hpp"
#include "vg_core/site.hpp"
#include "vg_core/terrain.hpp"
#include "vg_core/tsdf_volume.hpp"

namespace vg {

struct RelocalizationConfig {
  RelocalizationConfig() {
    registration.rivals_weighed_by_prior = false;
    registration.free_space_weight = 1.0;
  }
  // How each try registers: the site's settings, with GPS or the compass as
  // a prior that narrows the search but can't make a fit clear, and fits
  // judged by free-space consistency too (on the yard's trials it placed 14
  // of 39 right within 60 m instead of 12, none wrongly; stronger weights
  // placed some wrongly).
  RegistrationConfig registration;
  // A placement is clear when the best fits of this many tries in a row
  // (this one and the ones before it) agree to within agree_distance and
  // agree_yaw_deg, and each fits well enough: at least min_overlap of the
  // live map within 1 m of the site, min_inliers of that within 0.3 m, and
  // min_rival_ratio times the points of its best rival (by the geometry
  // alone, see rivals_weighed_by_prior). Each try alone needn't pass the
  // site's own, stricter checks (min_rival_ratio 1.3): the agreement over
  // tries is the stronger test. On the yard's walks (14 walks, 39 trials,
  // with GPS) this rule placed 17 trials right within 60 m and none wrongly,
  // of 36 rules tried; requiring single accepted tries placed 6.
  int agree_tries = 2;
  double agree_distance = 0.5;  // m
  double agree_yaw_deg = 3.0;
  double min_overlap = 0.5;
  double min_inliers = 0.7;
  double min_rival_ratio = 1.1;
  // With a position hint, each try must also fit no better with the walker
  // outside the circle than this many times its fit inside (see
  // RegistrationConfig::max_outside_ratio): else the geometry disagrees with
  // the hint.
  double max_outside_ratio = 0.9;
};

// Which way the walk's world is turned in the site, from the compass: the
// site-from-world yaw and its 1-sigma (radians). Narrows the heading search
// to within RegistrationConfig::prior_sigmas of it, and weighs the fits, as a
// GPS heading would; it replaces the GPS heading, which is far less sure over
// a short walk.
struct HeadingPrior {
  double yaw = 0.0;
  double sigma = 0.0;
};

// Where the walker was when the walk began, in the site, to within radius
// meters (a kick-starter: the user's tap on the site's map, near GPS's
// circle), and where that is in the walk's world (its first position).
// Narrows the search to placements putting it inside the circle; it can't
// make a fit clear.
struct PositionHint {
  Eigen::Vector2d site = Eigen::Vector2d::Zero();
  Eigen::Vector2d world = Eigen::Vector2d::Zero();
  double radius = 5.0;
};

struct RelocalizationTry {
  RegistrationResult result;  // reference_from_map: the site from the walk's world.
  double walked = 0.0;        // Meters walked when it was tried.
  bool clear = false;         // This try made (or kept) the placement clear.
};

class Relocalizer {
 public:
  // Against the site's visits as they are now (Site::reference()).
  Relocalizer(const Site& site, RelocalizationConfig config, std::ostream& log);

  // One try: registers the live map against the site. geo is where the live
  // map sits on the Earth from the walk's GPS so far (for the prior), if any.
  // After the placement is clear, tries still run and are recorded, but the
  // placement stays the first clear one.
  const RelocalizationTry& attempt(const RegistrationInput& live,
                                   const std::optional<GeoReference>& geo, double walked,
                                   const std::optional<HeadingPrior>& compass = std::nullopt,
                                   const std::optional<PositionHint>& position = std::nullopt);

  // The user says the placement is wrong (it doesn't line up over the
  // camera): it's dropped, and neither it nor one agreeing with it is made
  // clear again; the tries go on.
  void reject();

  // The site from the walk's world, once clear.
  const std::optional<MapTransform>& placement() const { return placement_; }
  // Meters walked when it became clear.
  double placed_at() const { return placed_at_; }
  const std::vector<RelocalizationTry>& tries() const { return tries_; }
  // Where a GPS position (degrees) is in the site (site_position_of_gps):
  // where to draw GPS's circle for the user to drag to where they are.
  std::optional<Eigen::Vector2d> site_position_of_gps(double latitude, double longitude) const;
  const RelocalizationConfig& config() const { return config_; }

 private:
  const Site& site_;
  RelocalizationConfig config_;
  SiteReference reference_;
  std::vector<RelocalizationTry> tries_;
  std::optional<MapTransform> placement_;
  double placed_at_ = 0.0;
  std::vector<MapTransform> rejected_;
};

// The placement the last tries make clear, if they do: the latest try and
// the config.agree_tries - 1 before it each fitting well enough (see
// RelocalizationConfig) and agreeing with the latest.
std::optional<MapTransform> clear_placement(const std::vector<RelocalizationTry>& tries,
                                            const RelocalizationConfig& config);

// How a live map becomes registration's input: the map package's stages
// (surface, ground, terrain, features) done in memory.
struct LiveInputConfig {
  double cell_size = 0.1524;     // The 2D maps', as the packages' (m).
  double min_blob_volume = 0.01;  // Specks smaller than this (m^3) are left out.
  int min_label_votes = 2;        // A voxel's class needs this many votes.
  GroundConfig ground;
  TerrainConfig terrain;
};

// What registration takes from a live map: its occupied voxels (specks left
// out), its features (the surface over the terrain) and terrain, made as the
// package stages make them, from the volume and the walked path (camera or
// body positions, for the terrain).
RegistrationInput live_registration_input(const TsdfVolume& volume,
                                          const std::vector<Eigen::Vector3d>& path,
                                          const LiveInputConfig& config = {});

// Whether two placements agree to within distance (m, of the translation in
// the plane) and yaw_deg.
bool placements_agree(const MapTransform& a, const MapTransform& b, double distance,
                      double yaw_deg);

}  // namespace vg
