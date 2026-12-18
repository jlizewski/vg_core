#pragma once

// Writing the lidar's views (vg_core/public_views.hpp) as PNGs.

#include <array>
#include <filesystem>
#include <ostream>

#include "vg_core/public_views.hpp"

namespace vg::io {

// Writes public_file::kViewCrowns and kViewBare (PNG) into dir, making it if
// need be. Throws std::runtime_error if it can't.
void save_public_views(const std::filesystem::path& dir, const PublicViews& views);

// Reads the lidar (a file, or a fetched EPT dataset's folder: its nodes
// cropped to the bounds) and the footprints (GeoJSON; may be empty), renders
// the views over bounds (south, west, north, east; WGS84 degrees) and writes
// them into dir. Throws std::invalid_argument for bad bounds,
// std::runtime_error if a file can't be read or written.
PublicViews write_public_views(const std::filesystem::path& lidar,
                               const std::filesystem::path& footprints,
                               const std::array<double, 4>& bounds,
                               const std::filesystem::path& dir, std::ostream& log,
                               const PublicViewsConfig& config = {});

}  // namespace vg::io
