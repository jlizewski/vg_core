#pragma once

// What the phone draws over its camera image (guided mapping stage 2.6): the
// site's boundary as a line on the ground, and the ground layer's states as
// colored cells on the ground, so the user can check by looking what the site
// thinks its boundary and ground are.
//
// Both are placed in the world frame of a tracking session: the AR session the
// phone is running. That works once a walk recorded in that session has been
// added to the site (D17): its placement places the session (as for live
// guidance, live_guidance.hpp).
//
// Heights come from the ground layer. Holes (Unknown cells, no height yet) and
// the boundary, which runs where the measured ground ends, take the height of
// the nearest measured ground, spread outward cell by cell.

#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <string>
#include <vector>

#include "vg_core/boundary.hpp"
#include "vg_core/ground_layer.hpp"
#include "vg_core/registration.hpp"

namespace vg {

struct SiteOverlayConfig {
  // The boundary gets a point at least this often (m), so the line follows
  // the ground between its vertices.
  double boundary_step = 0.25;
  // How far (in cells) heights spread into holes and past the ground's edge.
  int fill_cells = 40;
};

struct SiteOverlay {
  struct Point {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  // World frame, m.
    BoundaryEdge edge = BoundaryEdge::Assumed;            // Of the stretch it's on.
  };
  struct Cell {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();  // World frame, m; on the ground.
    // Its corners, counter-clockwise from the site's (-x, -y) one, each at the
    // mean height of the cells sharing it: neighboring cells meet, so the
    // cells draw as one surface over the ground without cracks.
    std::array<Eigen::Vector3d, 4> corners{};
    GroundState state = GroundState::Unknown;
  };

  // The boundary as a closed line (the last point repeats the first); empty
  // with no boundary.
  std::vector<Point> boundary;
  // Every cell inside the boundary with a height (all states but Outside).
  std::vector<Cell> cells;
  // The cells' size (m) and the direction of the site's x axis in the world
  // (radians, counter-clockwise about z).
  double cell_size = 0.0;
  double yaw = 0.0;
};

// From a ground layer (its heights and states), the site's boundary and the
// placement of the tracking session in the site.
SiteOverlay make_site_overlay(const GroundLayer& ground, const std::vector<BoundaryVertex>& boundary,
                              const MapTransform& site_from_world,
                              const SiteOverlayConfig& config = {});

// The overlay of the site in site_dir for tracking session tracking_frame.
// Throws std::runtime_error if the site has no ground layer yet or no walk
// recorded in that session.
SiteOverlay site_overlay(const std::filesystem::path& site_dir, const std::string& tracking_frame,
                         const SiteOverlayConfig& config = {});

// The overlay of the site in site_dir for a world placed in it by
// site_from_world (a visit's placement, or a candidate's while
// relocalizing). Throws std::runtime_error if the site has no ground layer.
SiteOverlay site_overlay(const std::filesystem::path& site_dir, const MapTransform& site_from_world,
                         const SiteOverlayConfig& config = {});

}  // namespace vg
