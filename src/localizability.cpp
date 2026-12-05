#include "vg_core/localizability.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <thread>

#include "vg_core/relocalizer.hpp"

namespace vg {
namespace {

HeightMap crop_grid(const HeightMap& map, const Eigen::Vector2d& center, double radius) {
  HeightMap out;
  if (map.width == 0 || map.height == 0 || !(map.cell_size > 0.0)) {
    return out;
  }
  const auto cell = [&](double v, double origin) {
    return static_cast<int>(std::floor((v - origin) / map.cell_size));
  };
  const int x0 = std::max(0, cell(center.x() - radius, map.origin.x()));
  const int y0 = std::max(0, cell(center.y() - radius, map.origin.y()));
  const int x1 = std::min(map.width - 1, cell(center.x() + radius, map.origin.x()));
  const int y1 = std::min(map.height - 1, cell(center.y() + radius, map.origin.y()));
  if (x1 < x0 || y1 < y0) {
    return out;
  }
  out.cell_size = map.cell_size;
  out.origin = map.origin + map.cell_size * Eigen::Vector2d(x0, y0);
  out.width = x1 - x0 + 1;
  out.height = y1 - y0 + 1;
  out.heights.assign(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height),
                     std::numeric_limits<float>::quiet_NaN());
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const Eigen::Vector2d c = map.origin + map.cell_size * Eigen::Vector2d(x + 0.5, y + 0.5);
      if ((c - center).norm() <= radius) {
        out.heights[static_cast<std::size_t>(y - y0) * static_cast<std::size_t>(out.width) +
                    static_cast<std::size_t>(x - x0)] = map.at(x, y);
      }
    }
  }
  return out;
}

int count_cells(const HeightMap& map) {
  int n = 0;
  for (const float v : map.heights) {
    n += std::isnan(v) ? 0 : 1;
  }
  return n;
}

}  // namespace

RegistrationInput crop(const RegistrationInput& input, const Eigen::Vector2d& center,
                       double radius) {
  RegistrationInput out;
  out.features = crop_grid(input.features, center, radius);
  out.terrain = crop_grid(input.terrain, center, radius);
  for (const Eigen::Vector3d& p : input.points) {
    if ((p.head<2>() - center).norm() <= radius) {
      out.points.push_back(p);
    }
  }
  return out;
}

std::vector<Eigen::Vector2d> patch_centers(const HeightMap& map, const Eigen::Vector2d& origin,
                                           const LocalizabilityConfig& config) {
  std::vector<Eigen::Vector2d> out;
  if (map.width == 0 || map.height == 0 || !(map.cell_size > 0.0)) {
    return out;
  }
  const double spacing = config.spacing > 0.0 ? config.spacing : 2.0;
  const Eigen::Vector2d lo = map.origin;
  const Eigen::Vector2d hi = map.origin + map.cell_size * Eigen::Vector2d(map.width, map.height);
  const int gx0 = static_cast<int>(std::floor((lo.x() - origin.x()) / spacing));
  const int gy0 = static_cast<int>(std::floor((lo.y() - origin.y()) / spacing));
  const int gx1 = static_cast<int>(std::ceil((hi.x() - origin.x()) / spacing));
  const int gy1 = static_cast<int>(std::ceil((hi.y() - origin.y()) / spacing));
  const int r = std::max(0, static_cast<int>(std::ceil(spacing / map.cell_size / 2)));
  for (int gy = gy0; gy < gy1; ++gy) {
    for (int gx = gx0; gx < gx1; ++gx) {
      const Eigen::Vector2d c = origin + spacing * Eigen::Vector2d(gx + 0.5, gy + 0.5);
      const int fx = static_cast<int>(std::floor((c.x() - map.origin.x()) / map.cell_size));
      const int fy = static_cast<int>(std::floor((c.y() - map.origin.y()) / map.cell_size));
      bool mapped = false;
      for (int y = std::max(0, fy - r); y <= std::min(map.height - 1, fy + r) && !mapped; ++y) {
        for (int x = std::max(0, fx - r); x <= std::min(map.width - 1, fx + r) && !mapped; ++x) {
          mapped = map.has_data(x, y);
        }
      }
      if (mapped) {
        out.push_back(c);
      }
    }
  }
  return out;
}

std::vector<LocalizabilityPatch> try_patches(const RegistrationInput& reference,
                                             const RegistrationInput& source,
                                             const std::vector<Eigen::Vector2d>& centers,
                                             const LocalizabilityConfig& config) {
  std::vector<LocalizabilityPatch> out(centers.size());
  const MapTransform identity;
  std::atomic<std::size_t> next{0};
  const auto work = [&] {
    for (std::size_t k = next++; k < centers.size(); k = next++) {
      LocalizabilityPatch& patch = out[k];
      patch.center = centers[k];
      const RegistrationInput piece = crop(source, patch.center, config.radius);
      int feature_cells = 0;
      for (const float v : piece.features.heights) {
        feature_cells += !std::isnan(v) && v >= config.registration.min_feature_height ? 1 : 0;
      }
      if (static_cast<int>(piece.points.size()) < config.min_points ||
          feature_cells < config.min_feature_cells || count_cells(piece.terrain) == 0) {
        continue;
      }
      patch.tried = true;
      const RegistrationResult r = register_map(reference, piece, config.registration);
      patch.rival_ratio = r.rival_ratio;
      patch.inliers_30cm = r.inliers_30cm;
      patch.right = r.judged && placements_agree(r.reference_from_map, identity,
                                                 config.right_distance, config.right_yaw_deg);
      if (patch.right) {
        const double ratio = r.rival_ratio == 0.0 ? config.full_rival_ratio : r.rival_ratio;
        patch.score = std::clamp((ratio - 1.0) / (config.full_rival_ratio - 1.0), 0.0, 1.0);
      }
    }
  };
  const unsigned threads = config.threads > 0 ? static_cast<unsigned>(config.threads)
                                              : std::max(1u, std::thread::hardware_concurrency());
  std::vector<std::thread> workers;
  for (unsigned t = 1; t < threads; ++t) {
    workers.emplace_back(work);
  }
  work();
  for (auto& w : workers) {
    w.join();
  }
  return out;
}

HeightMap patch_scores(const std::vector<LocalizabilityPatch>& patches,
                       const Eigen::Vector2d& origin, int width, int height,
                       const LocalizabilityConfig& config) {
  HeightMap grid;
  grid.cell_size = config.spacing > 0.0 ? config.spacing : 2.0;
  grid.origin = origin;
  grid.width = width;
  grid.height = height;
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<double> sum(n, 0.0);
  std::vector<int> count(n, 0);
  for (const LocalizabilityPatch& p : patches) {
    const int x = static_cast<int>(std::floor((p.center.x() - origin.x()) / grid.cell_size));
    const int y = static_cast<int>(std::floor((p.center.y() - origin.y()) / grid.cell_size));
    if (x < 0 || y < 0 || x >= width || y >= height) continue;
    const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                          static_cast<std::size_t>(x);
    sum[i] += p.score;
    ++count[i];
  }
  grid.heights.assign(n, std::numeric_limits<float>::quiet_NaN());
  for (std::size_t i = 0; i < n; ++i) {
    if (count[i] > 0) grid.heights[i] = static_cast<float>(sum[i] / count[i]);
  }
  return grid;
}

LocalizabilityMap make_localizability(const RegistrationInput& reference,
                                      const LocalizabilityConfig& config) {
  LocalizabilityMap out;
  const HeightMap& f = reference.features;
  if (f.width == 0 || f.height == 0) {
    return out;
  }
  const double spacing = config.spacing > 0.0 ? config.spacing : 2.0;
  const int width = std::max(1, static_cast<int>(std::ceil(f.width * f.cell_size / spacing)));
  const int height = std::max(1, static_cast<int>(std::ceil(f.height * f.cell_size / spacing)));
  out.patches = try_patches(reference, reference, patch_centers(f, f.origin, config), config);
  out.scores = patch_scores(out.patches, f.origin, width, height, config);
  return out;
}

}  // namespace vg
