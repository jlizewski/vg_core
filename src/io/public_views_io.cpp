#include "vg_core/io/public_views_io.hpp"

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "vg_core/ept.hpp"
#include "vg_core/geo_reference.hpp"
#include "vg_core/io/image_encode.hpp"

namespace vg::io {

void save_public_views(const std::filesystem::path& dir, const PublicViews& views) {
  std::filesystem::create_directories(dir);
  for (const auto& [name, pixels] : {std::pair{public_file::kViewCrowns, &views.crowns},
                                     {public_file::kViewBare, &views.bare}}) {
    const auto png = encode_png(pixels->data(), views.width, views.height, 4);
    if (png.empty()) throw std::runtime_error(std::string("views: couldn't encode ") + name);
    std::ofstream out(dir / name, std::ios::binary);
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    if (!out) throw std::runtime_error("views: couldn't write " + (dir / name).string());
  }
}

PublicViews write_public_views(const std::filesystem::path& lidar,
                               const std::filesystem::path& footprints,
                               const std::array<double, 4>& bounds,
                               const std::filesystem::path& dir, std::ostream& log,
                               const PublicViewsConfig& config) {
  std::vector<LidarPoint> points;
  if (std::filesystem::is_directory(lidar)) {
    const double lat0 = 0.5 * (bounds[0] + bounds[2]), lon0 = 0.5 * (bounds[1] + bounds[3]);
    const Eigen::Vector3d ne = enu_offset(bounds[2], bounds[3], 0.0, lat0, lon0, 0.0);
    points = read_ept_points(lidar, lat0, lon0,
                             std::max(std::abs(ne.x()), std::abs(ne.y())) + config.cell_size);
  } else {
    points = load_lidar_points(lidar);
  }
  std::vector<Footprint> fps;
  if (!footprints.empty()) fps = load_footprints_geojson(footprints);
  PublicViews views = render_public_views(points, fps, bounds, config);
  save_public_views(dir, views);
  log << "views: " << views.width << " x " << views.height << " px from " << views.points
      << " returns (" << views.crown_points << " in crowns, " << views.building_points
      << " on buildings), " << fps.size() << " footprints" << std::endl;
  return views;
}

}  // namespace vg::io
