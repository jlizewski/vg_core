// The C API's site overlay: vg::site_overlay behind a handle.

#include <vector>

#include "common.hpp"
#include "vg_core/site_overlay.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_site_overlay {
  std::vector<vg_overlay_point> boundary;
  std::vector<vg_overlay_cell> cells;
  double cell_size = 0.0;
  double yaw = 0.0;
};

namespace {

// The handle of an overlay.
vg_site_overlay* to_handle(const vg::SiteOverlay& overlay) {
    auto* o = new vg_site_overlay;
    o->boundary.reserve(overlay.boundary.size());
    for (const auto& p : overlay.boundary) {
      o->boundary.push_back({p.position.x(), p.position.y(), p.position.z(),
                             static_cast<int32_t>(p.edge)});
    }
    o->cells.reserve(overlay.cells.size());
    for (const auto& c : overlay.cells) {
      vg_overlay_cell cell{};
      cell.x = c.center.x();
      cell.y = c.center.y();
      cell.z = c.center.z();
      for (int k = 0; k < 4; ++k) {
        for (int d = 0; d < 3; ++d) {
          cell.corners[k][d] = c.corners[static_cast<std::size_t>(k)][d];
        }
      }
      cell.state = static_cast<int32_t>(c.state);
      o->cells.push_back(cell);
    }
    o->cell_size = overlay.cell_size;
    o->yaw = overlay.yaw;
    return o;
}

}  // namespace

vg_status vg_site_overlay_open(const char* site_dir, const char* tracking_frame,
                               vg_site_overlay** out) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    require(tracking_frame, "tracking_frame");
    require(out, "out");
    *out = to_handle(vg::site_overlay(site, tracking_frame));
  });
}

vg_status vg_site_overlay_open_placed(const char* site_dir, const vg_site_placement* placement,
                                      vg_site_overlay** out) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    require(placement, "placement");
    require(out, "out");
    vg::MapTransform t;
    t.yaw = placement->yaw;
    t.translation = Eigen::Vector3d(placement->x, placement->y, placement->z);
    *out = to_handle(vg::site_overlay(site, t));
  });
}

void vg_site_overlay_free(vg_site_overlay* overlay) { delete overlay; }

vg_status vg_site_overlay_boundary(const vg_site_overlay* overlay, const vg_overlay_point** points,
                                   size_t* count) {
  return guard([&] {
    require(overlay, "overlay");
    require(points, "points");
    require(count, "count");
    *points = overlay->boundary.data();
    *count = overlay->boundary.size();
  });
}

vg_status vg_site_overlay_cells(const vg_site_overlay* overlay, const vg_overlay_cell** cells,
                                size_t* count, double* cell_size, double* yaw) {
  return guard([&] {
    require(overlay, "overlay");
    require(cells, "cells");
    require(count, "count");
    *cells = overlay->cells.data();
    *count = overlay->cells.size();
    if (cell_size != nullptr) {
      *cell_size = overlay->cell_size;
    }
    if (yaw != nullptr) {
      *yaw = overlay->yaw;
    }
  });
}
