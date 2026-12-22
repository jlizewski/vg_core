#pragma once

// Placing a walk's AR session in a site seeded from public data (day zero,
// D4; experiment 23, reports/2026-12-21-yard11-run-placement.md).
//
// A seeded site's frame is east-north-up at its anchor, and it starts with no
// walks to register against: the first walk of each AR session is placed
// against the public layers instead. Two kinds of evidence, fitted together
// (yaw, east, north, up), starting from the walk's GPS:
//   - ground: the walk's ground voxels against the lidar's ground;
//   - the house: its wall voxels (0.3-3 m over its own ground) against the
//     house's footprint, standing inside it by an eave width the fit also
//     chooses. A footprint traced from imagery is the roof's outline: yard11's
//     is about 1.1 m a side bigger than the walls.
//
// What pins it: a walk along one face fixes the heading and the distance from
// that face, not where along it (experiment 7: about 1 m, 1-3 deg). A corner
// fixes both, but only with the eave known: moving the walls in on two
// adjacent faces is the same as sliding the walk along the diagonal. Opposite
// faces separate the eave from the position. The result says which faces the
// walls touched, so a caller can say how sure each direction is.
//
// Walls of things the footprint doesn't hold (sheds, porches, decks, fences)
// pull the fit: walls are kept near the house at the GPS placement, then again,
// closer, at the first fit.
//
// The placement is the AR session's (site_from_world): Site::place_tracking_frame()
// keeps it, and every walk recorded in that session is then added there
// (Site::add). vg_site place does both.

#include <Eigen/Core>
#include <cstddef>
#include <iosfwd>
#include <limits>
#include <string>
#include <vector>

#include "vg_core/public_data.hpp"
#include "vg_core/registration.hpp"

namespace vg {

class MapPackage;

struct PublicPlacementConfig {
  // The search round the GPS placement: +-span_deg and +-span_m (experiment 14:
  // a wider window let a walk slip onto a false fit).
  double span_deg = 10.0;
  double span_m = 4.0;
  double step_deg = 1.0;
  double step_m = 0.5;
  // Walls this near the house's outline (m) at the GPS placement are evidence;
  // then, after a first fit, those this near the outline less the eave.
  double gate = 2.5;
  double regate = 1.0;
  // The eave: walls stand this far inside the footprint (m), fitted in [0, max].
  double max_eave = 1.5;
  // Structure voxels this high over the walk's own ground (m) are walls.
  double min_wall_height = 0.3;
  double max_wall_height = 3.0;
  // The scores' scales (m): ground residuals (Huber), and the wall distance's cap.
  double ground_scale = 0.15;
  double wall_cap = 1.0;
  // Evidence kept, at most (evenly thinned), and needed, at least.
  std::size_t max_points = 8000;
  std::size_t min_ground = 300;
  std::size_t min_walls = 200;
  // A face counts as seen with walls along this much of it (m).
  double min_face_seen = 2.0;
};

// What a walk offers, in its world (its AR session's frame).
struct PlacementEvidence {
  std::vector<Eigen::Vector3d> ground;
  std::vector<Eigen::Vector3d> walls;
  // Where its GPS puts the session (site_from_world; z 0), and how sure the
  // heading is (radians; infinite without GPS).
  MapTransform start;
  double heading_sigma = std::numeric_limits<double>::infinity();
  bool has_gps = false;
};

// A face of the house's footprint and the walls along it, at the placement.
struct HouseFace {
  Eigen::Vector2d from = Eigen::Vector2d::Zero(), to = Eigen::Vector2d::Zero();  // Site frame.
  std::size_t walls = 0;  // Wall voxels within 0.6 m of the face less the eave.
  double seen = 0.0;      // Length along the face they cover (m).
  double inside = std::numeric_limits<double>::quiet_NaN();  // Their median depth inside it (m).
};

struct PublicPlacement {
  bool placed = false;
  std::string problem;  // Why not, when not placed.
  MapTransform site_from_world;
  double eave = 0.0;
  double score = 0.0;  // Lower is better.
  // How far the fit moved from the GPS placement (at the house's middle).
  double moved_deg = 0.0;
  double moved_m = 0.0;
  std::size_t ground_points = 0, wall_points = 0;  // Used, after the gates.
  std::vector<HouseFace> faces;
  // Two seen faces at least 45 degrees apart; two seen faces facing opposite
  // ways (the eave is then measured, not assumed).
  bool corner = false;
  bool opposite_faces = false;
  // The best fit more than 3 deg or 1 m away: its score (NaN if none), and how far.
  double rival_score = std::numeric_limits<double>::quiet_NaN();
  double rival_deg = 0.0, rival_m = 0.0;
};

// The evidence in a package: its labeled voxels (ground; structure 0.3-3 m
// over the walk's ground) and its GPS (manifest geo_reference) as a start in
// the anchor's frame. Throws std::runtime_error if the map has no labels.
PlacementEvidence placement_evidence(MapPackage& map, const SiteAnchor& anchor,
                                     const PublicPlacementConfig& config = {});

// Fits the evidence to the public layers' ground and house. Not placed (with
// the problem) without GPS, a house, enough ground or walls by the house, or a
// corner of it.
PublicPlacement place_on_public_layers(const PublicLayers& layers,
                                       const PlacementEvidence& evidence,
                                       const PublicPlacementConfig& config, std::ostream& log);

}  // namespace vg
