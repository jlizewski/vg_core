#include "vg_core/site_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "vg_core/height_map_io.hpp"
#include "vg_core/site.hpp"
#include "vg_core/site_layers.hpp"

namespace vg {
namespace {

// heights with NaN cells filled from their neighbors, one ring of cells per
// pass: each empty cell next to filled ones takes their mean.
std::vector<float> spread_heights(const HeightMap& map, int passes) {
  std::vector<float> h = map.heights;
  const int w = map.width;
  const int rows = map.height;
  std::vector<float> next;
  for (int pass = 0; pass < passes; ++pass) {
    next = h;
    bool changed = false;
    for (int y = 0; y < rows; ++y) {
      for (int x = 0; x < w; ++x) {
        const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
                              static_cast<std::size_t>(x);
        if (!std::isnan(h[i])) {
          continue;
        }
        double sum = 0.0;
        int n = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx;
            const int ny = y + dy;
            if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= rows) {
              continue;
            }
            const float v = h[static_cast<std::size_t>(ny) * static_cast<std::size_t>(w) +
                              static_cast<std::size_t>(nx)];
            if (!std::isnan(v)) {
              sum += v;
              ++n;
            }
          }
        }
        if (n > 0) {
          next[i] = static_cast<float>(sum / n);
          changed = true;
        }
      }
    }
    h.swap(next);
    if (!changed) {
      break;
    }
  }
  return h;
}

}  // namespace

SiteOverlay make_site_overlay(const GroundLayer& ground, const std::vector<BoundaryVertex>& boundary,
                              const MapTransform& site_from_world,
                              const SiteOverlayConfig& config) {
  const HeightMap& map = ground.heights;
  if (ground.state.size() != map.heights.size()) {
    throw std::invalid_argument("site overlay: the ground's states and heights don't match");
  }
  const MapTransform world_from_site = site_from_world.inverse();
  SiteOverlay overlay;
  overlay.cell_size = map.cell_size;
  overlay.yaw = world_from_site.yaw;

  const std::vector<float> heights = spread_heights(map, config.fill_cells);
  // Somewhere to put what no ground reaches: the middle of the ground's heights.
  double fallback = 0.0;
  {
    std::vector<float> known;
    for (const float v : map.heights) {
      if (!std::isnan(v)) {
        known.push_back(v);
      }
    }
    if (!known.empty()) {
      std::nth_element(known.begin(), known.begin() + static_cast<std::ptrdiff_t>(known.size() / 2),
                       known.end());
      fallback = known[known.size() / 2];
    }
  }
  const auto height_at = [&](const Eigen::Vector2d& p) {
    if (map.width == 0 || map.height == 0 || !(map.cell_size > 0.0)) {
      return fallback;
    }
    const int x = std::clamp(static_cast<int>(std::floor((p.x() - map.origin.x()) / map.cell_size)),
                             0, map.width - 1);
    const int y = std::clamp(static_cast<int>(std::floor((p.y() - map.origin.y()) / map.cell_size)),
                             0, map.height - 1);
    const float v = heights[static_cast<std::size_t>(y) * static_cast<std::size_t>(map.width) +
                            static_cast<std::size_t>(x)];
    return std::isnan(v) ? fallback : static_cast<double>(v);
  };

  // The boundary, closed, with points between far-apart vertices.
  const std::size_t n = boundary.size();
  if (n >= 2) {
    const double step = config.boundary_step > 0.0 ? config.boundary_step : 0.25;
    for (std::size_t i = 0; i < n; ++i) {
      const BoundaryVertex& a = boundary[i];
      const BoundaryVertex& b = boundary[(i + 1) % n];
      const double length = (b.position - a.position).norm();
      const int pieces = std::max(1, static_cast<int>(std::ceil(length / step)));
      for (int k = 0; k < pieces; ++k) {
        const double t = static_cast<double>(k) / pieces;
        const Eigen::Vector2d p = a.position + t * (b.position - a.position);
        SiteOverlay::Point point;
        point.position = world_from_site.apply(Eigen::Vector3d(p.x(), p.y(), height_at(p)));
        point.edge = t < 0.5 ? a.edge : b.edge;
        overlay.boundary.push_back(point);
      }
    }
    overlay.boundary.push_back(overlay.boundary.front());
  }

  // Corner heights: the mean of the (up to four) cells around each corner.
  // Corner (i, j) is cell (i, j)'s lower left.
  const int cw = map.width + 1;
  std::vector<float> corner_z(static_cast<std::size_t>(cw) * static_cast<std::size_t>(map.height + 1),
                              std::numeric_limits<float>::quiet_NaN());
  for (int j = 0; j <= map.height; ++j) {
    for (int i = 0; i <= map.width; ++i) {
      double sum = 0.0;
      int count = 0;
      for (int y = j - 1; y <= j; ++y) {
        for (int x = i - 1; x <= i; ++x) {
          if (x < 0 || y < 0 || x >= map.width || y >= map.height) {
            continue;
          }
          const float v = heights[static_cast<std::size_t>(y) * static_cast<std::size_t>(map.width) +
                                  static_cast<std::size_t>(x)];
          if (!std::isnan(v)) {
            sum += v;
            ++count;
          }
        }
      }
      if (count > 0) {
        corner_z[static_cast<std::size_t>(j) * static_cast<std::size_t>(cw) +
                 static_cast<std::size_t>(i)] = static_cast<float>(sum / count);
      }
    }
  }

  // The cells with a state, on the ground.
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(map.width) +
                            static_cast<std::size_t>(x);
      const GroundState state = ground.state[i];
      if (state == GroundState::Outside || std::isnan(heights[i])) {
        continue;
      }
      const Eigen::Vector2d c = map.origin + map.cell_size * Eigen::Vector2d(x + 0.5, y + 0.5);
      SiteOverlay::Cell cell;
      cell.center = world_from_site.apply(Eigen::Vector3d(c.x(), c.y(), heights[i]));
      const std::array<std::pair<int, int>, 4> offsets{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
      for (std::size_t k = 0; k < 4; ++k) {
        const int ci = x + offsets[k].first;
        const int cj = y + offsets[k].second;
        // A cell with a height gives each of its corners one.
        const float z = corner_z[static_cast<std::size_t>(cj) * static_cast<std::size_t>(cw) +
                                 static_cast<std::size_t>(ci)];
        const Eigen::Vector2d corner = map.origin + map.cell_size * Eigen::Vector2d(ci, cj);
        cell.corners[k] = world_from_site.apply(Eigen::Vector3d(corner.x(), corner.y(), z));
      }
      cell.state = state;
      overlay.cells.push_back(cell);
    }
  }
  return overlay;
}

SiteOverlay site_overlay(const std::filesystem::path& site_dir, const std::string& tracking_frame,
                         const SiteOverlayConfig& config) {
  const std::optional<MapTransform> placement =
      Site(site_dir).placement_of_tracking_frame(tracking_frame);
  if (!placement) {
    throw std::runtime_error("site overlay: no walk of " + site_dir.string() +
                             " was recorded in tracking frame '" + tracking_frame +
                             "', so the site can't be placed in it");
  }
  return site_overlay(site_dir, *placement, config);
}

SiteOverlay site_overlay(const std::filesystem::path& site_dir, const MapTransform& site_from_world,
                         const SiteOverlayConfig& config) {
  const auto dir = site_dir / ground_layer_file::kDir;
  if (!std::filesystem::is_regular_file(dir / ground_layer_file::kState)) {
    throw std::runtime_error("site overlay: " + site_dir.string() +
                             " has no ground layer yet (vg site ground)");
  }
  GroundLayer ground;
  ground.heights = load_height_map(dir / ground_layer_file::kHeights);
  const HeightMap states = load_height_map(dir / ground_layer_file::kState);
  if (states.width != ground.heights.width || states.height != ground.heights.height) {
    throw std::runtime_error("site overlay: the ground layer's grids don't match");
  }
  ground.state.reserve(states.heights.size());
  for (const float v : states.heights) {
    ground.state.push_back(std::isnan(v) ? GroundState::Outside
                                         : static_cast<GroundState>(static_cast<int>(v)));
  }
  return make_site_overlay(ground, load_site_layers(site_dir).boundary, site_from_world, config);
}

}  // namespace vg
