#pragma once

// The localizability map (guided mapping 5.3, docs/design/relocalization.md):
// per place in the site, how well a short walk there can be placed by
// matching its map against the site's. Relocalization guides a new run's
// first metres toward places that match well.
//
// Computed from the site's own walks (Site::make_localizability_layer): on a
// grid, a disc of one walk's map (what a short walk there sees) is registered
// against a site of the other days' walks, as the relocalizer registers a
// live map. Its true place is known (the walk's placement), so each says
// whether that part of the site, seen on another day, is placed right; a
// place's score is the mean over the walks that saw it. Patches of one walk
// against other days carry what a real walk meets: the tracker's drift,
// another season, a partial view.
//
// make_localizability() is the self version: discs of the site's combined
// map registered back against it. It has no drift or change in it, and on
// the yard didn't predict which walks would place (5.3); kept for
// comparison.

#include <Eigen/Core>
#include <vector>

#include "vg_core/height_map.hpp"
#include "vg_core/registration.hpp"

namespace vg {

struct LocalizabilityConfig {
  // Patches every this many meters, each a disc of this radius (m): about
  // what a walk's first 20-30 m sees.
  double spacing = 2.0;
  double radius = 6.0;
  // A patch needs this many standing voxels and feature cells to be tried;
  // fewer is nothing to match (score 0).
  int min_points = 200;
  int min_feature_cells = 20;
  // How each patch registers: the relocalizer's settings (rivals by the
  // geometry alone, no GPS).
  RegistrationConfig registration;
  // A patch placed within these of where it was cut from is placed right.
  double right_distance = 0.5;
  double right_yaw_deg = 3.0;
  // Its score: 0 if placed wrong (or not judged), else rising from 0 at a
  // rival ratio of 1 to 1 at full_rival_ratio.
  double full_rival_ratio = 1.5;
  // Threads for the patches (each registers on its own); 0 for all cores.
  int threads = 0;

  LocalizabilityConfig() {
    registration.use_gps = false;
    registration.use_tracking_frame = false;
    registration.rivals_weighed_by_prior = false;
  }
};

struct LocalizabilityPatch {
  Eigen::Vector2d center = Eigen::Vector2d::Zero();  // Site frame, m.
  int source = -1;      // The walk (visit index) it was cut from; -1: the site.
  bool tried = false;   // Enough there to match.
  bool right = false;   // Placed where it was cut from.
  double rival_ratio = 0.0;
  double inliers_30cm = 0.0;
  double score = 0.0;   // 0-1.
};

struct LocalizabilityMap {
  // Each patch's score at its center, on a grid of `spacing` cells; NaN
  // where the site has no map.
  HeightMap scores;
  std::vector<LocalizabilityPatch> patches;
};

// The localizability of the site whose combined map is reference
// (Site::reference().input).
LocalizabilityMap make_localizability(const RegistrationInput& reference,
                                      const LocalizabilityConfig& config = {});

// Patches of source (in the site frame, as reference is) at centers, each
// registered against reference; right if placed within the config's
// tolerance of where it was cut from. In parallel (config.threads).
std::vector<LocalizabilityPatch> try_patches(const RegistrationInput& reference,
                                             const RegistrationInput& source,
                                             const std::vector<Eigen::Vector2d>& centers,
                                             const LocalizabilityConfig& config);

// Centers on a grid of config.spacing (aligned to origin) where map has data
// within half a spacing.
std::vector<Eigen::Vector2d> patch_centers(const HeightMap& map, const Eigen::Vector2d& origin,
                                           const LocalizabilityConfig& config);

// The mean score of the patches in each cell of a grid of config.spacing
// cells from origin, width x height; NaN where none.
HeightMap patch_scores(const std::vector<LocalizabilityPatch>& patches,
                       const Eigen::Vector2d& origin, int width, int height,
                       const LocalizabilityConfig& config);

// The part of input within radius of center: grids cropped to the disc's
// bounds (cells outside it NaN), and the points within it.
RegistrationInput crop(const RegistrationInput& input, const Eigen::Vector2d& center,
                       double radius);

}  // namespace vg
