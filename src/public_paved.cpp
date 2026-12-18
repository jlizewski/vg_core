#include "vg_core/public_paved.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include "vg_core/height_map_io.hpp"
#include "vg_core/json.hpp"
#include "vg_core/version.hpp"

namespace vg {

namespace {

constexpr float kNoData = std::numeric_limits<float>::quiet_NaN();

std::string json_num(double v, int precision = 6) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s << std::setprecision(precision) << v;
  return s.str();
}

bool inside(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
  bool in = false;
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const auto& a = ring[i];
    const auto& b = ring[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      in = !in;
    }
  }
  return in;
}

double distance_to_edge(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const Eigen::Vector2d d = ring[i] - ring[j];
    const double len2 = d.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((p - ring[j]).dot(d) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, (ring[j] + t * d - p).norm());
  }
  return best;
}

// One pass of a 4-neighbour dilation (grow) or erosion (!grow) of mask.
std::vector<std::uint8_t> morph(const std::vector<std::uint8_t>& mask, int w, int h, bool grow) {
  std::vector<std::uint8_t> out(mask.size(), 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t i =
          static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x);
      auto at = [&](int xx, int yy) -> bool {
        if (xx < 0 || yy < 0 || xx >= w || yy >= h) return false;  // Off the grid: not paved.
        return mask[static_cast<std::size_t>(yy) * static_cast<std::size_t>(w) +
                    static_cast<std::size_t>(xx)] != 0;
      };
      const bool n[4] = {at(x - 1, y), at(x + 1, y), at(x, y - 1), at(x, y + 1)};
      const bool self = mask[i] != 0;
      out[i] =
          grow ? (self || n[0] || n[1] || n[2] || n[3]) : (self && n[0] && n[1] && n[2] && n[3]);
    }
  }
  return out;
}

}  // namespace

PublicPaved find_public_paved(const PublicLayers& layers, const InfraredImage& image,
                              const PublicPavedConfig& config) {
  if (image.width <= 0 || image.height <= 0 ||
      image.pixels.size() !=
          static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height) * 3) {
    throw std::invalid_argument("paved: the infrared image has no pixels");
  }
  if (!(image.x1 > image.x0 && image.y1 > image.y0)) {
    throw std::invalid_argument("paved: the infrared image's extent is empty");
  }
  if (!(config.cell_size > 0.0) || !(config.shift_step > 0.0)) {
    throw std::invalid_argument("paved: the cell size and shift step must be positive");
  }

  // The vegetation index and brightness of each pixel.
  const std::size_t pixel_count =
      static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height);
  std::vector<float> ndvi(pixel_count), bright(pixel_count);
  for (std::size_t i = 0; i < pixel_count; ++i) {
    const double nir = image.pixels[3 * i], red = image.pixels[3 * i + 1],
                 green = image.pixels[3 * i + 2];
    ndvi[i] = nir + red > 0.0 ? static_cast<float>((nir - red) / (nir + red)) : 0.0f;
    bright[i] = static_cast<float>((red + green) / (2.0 * 255.0));
  }
  // The pixel that shows site point (x, y) once the image is moved by
  // (dx, dy); -1 off the image.
  auto pixel = [&](double x, double y, double dx, double dy) -> long {
    const double u = (x - dx - image.x0) / (image.x1 - image.x0) * image.width;
    const double v = (image.y1 - (y - dy)) / (image.y1 - image.y0) * image.height;
    if (!(u >= 0.0 && v >= 0.0 && u < image.width && v < image.height)) return -1;
    return static_cast<long>(std::floor(v)) * image.width + static_cast<long>(std::floor(u));
  };

  // The grid: the ground grid's square, at the configured cell.
  PublicPaved out;
  const HeightMap& ground = layers.ground;
  const double c = config.cell_size;
  const int w = std::max(1, static_cast<int>(std::lround(ground.width * ground.cell_size / c)));
  const int h = std::max(1, static_cast<int>(std::lround(ground.height * ground.cell_size / c)));
  out.grid.origin = ground.origin;
  out.grid.cell_size = c;
  out.grid.width = w;
  out.grid.height = h;
  const std::size_t cells = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
  auto centre = [&](std::size_t i) {
    return Eigen::Vector2d(
        ground.origin.x() + (static_cast<double>(i % static_cast<std::size_t>(w)) + 0.5) * c,
        ground.origin.y() + (static_cast<double>(i / static_cast<std::size_t>(w)) + 0.5) * c);
  };

  // Each cell's place against the footprints: on a roof, within the
  // clearance, in the ring round the roofs (for the shift), or clear.
  enum : std::uint8_t { kClear = 0, kRoof = 1, kNear = 2 };
  std::vector<std::uint8_t> place(cells, kClear);
  std::vector<std::uint8_t> ring(cells, 0);
  const double ring_from = c, ring_to = 4.0 * c + 0.5;  // About 0.5-2.5 m out.
  const double reach = std::max(config.building_clearance, ring_to);
  for (const PublicBuilding& b : layers.buildings) {
    if (b.outline.size() < 3) continue;
    Eigen::AlignedBox2d box;
    for (const auto& p : b.outline) box.extend(p);
    const int ix0 =
        std::max(0, static_cast<int>(std::floor((box.min().x() - reach - ground.origin.x()) / c)));
    const int iy0 =
        std::max(0, static_cast<int>(std::floor((box.min().y() - reach - ground.origin.y()) / c)));
    const int ix1 = std::min(
        w - 1, static_cast<int>(std::floor((box.max().x() + reach - ground.origin.x()) / c)));
    const int iy1 = std::min(
        h - 1, static_cast<int>(std::floor((box.max().y() + reach - ground.origin.y()) / c)));
    for (int y = iy0; y <= iy1; ++y) {
      for (int x = ix0; x <= ix1; ++x) {
        const std::size_t i =
            static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x);
        const Eigen::Vector2d p = centre(i);
        if (inside(b.outline, p)) {
          place[i] = kRoof;
          ring[i] = 0;
          continue;
        }
        if (place[i] == kRoof) continue;
        const double d = distance_to_edge(b.outline, p);
        if (d <= config.building_clearance) place[i] = kNear;
        if (d > ring_from && d <= ring_to) ring[i] = 1;
      }
    }
  }
  for (std::size_t i = 0; i < cells; ++i) {
    if (place[i] == kRoof) ring[i] = 0;
  }

  // The shift: where the image's roofs stand out most from the ground round them.
  std::size_t roof_cells = 0;
  for (auto p : place) roof_cells += p == kRoof ? 1 : 0;
  if (static_cast<double>(roof_cells) * c * c >= config.min_roof_area) {
    double best = -std::numeric_limits<double>::infinity();
    double best_dx = 0.0, best_dy = 0.0;
    const int steps = static_cast<int>(std::floor(config.max_shift / config.shift_step + 1e-9));
    for (int sy = -steps; sy <= steps; ++sy) {
      for (int sx = -steps; sx <= steps; ++sx) {
        const double dx = sx * config.shift_step, dy = sy * config.shift_step;
        double on = 0.0, round = 0.0;
        std::size_t n_on = 0, n_round = 0;
        for (std::size_t i = 0; i < cells; ++i) {
          if (place[i] != kRoof && !ring[i]) continue;
          const Eigen::Vector2d p = centre(i);
          const long k = pixel(p.x(), p.y(), dx, dy);
          if (k < 0) continue;
          if (place[i] == kRoof) {
            on += ndvi[static_cast<std::size_t>(k)];
            ++n_on;
          } else {
            round += ndvi[static_cast<std::size_t>(k)];
            ++n_round;
          }
        }
        if (n_on * 2 < roof_cells || n_round == 0) continue;  // Roofs mostly off the image.
        const double contrast =
            round / static_cast<double>(n_round) - on / static_cast<double>(n_on);
        // Ties go to the smaller shift.
        const double size = std::hypot(dx, dy), best_size = std::hypot(best_dx, best_dy);
        if (contrast > best + 1e-9 || (std::abs(contrast - best) <= 1e-9 && size < best_size)) {
          best = contrast;
          best_dx = dx;
          best_dy = dy;
        }
      }
    }
    if (std::isfinite(best)) out.contrast = best;
    if (best >= config.min_contrast) {
      out.shifted = true;
      out.shift_east = best_dx;
      out.shift_north = best_dy;
    }
  }

  // The cells: no plant, seen, clear of buildings, and no canopy over them.
  out.grid.heights.assign(cells, kNoData);
  std::vector<std::uint8_t> paved(cells, 0);
  for (std::size_t i = 0; i < cells; ++i) {
    const Eigen::Vector2d p = centre(i);
    const long k = pixel(p.x(), p.y(), out.shift_east, out.shift_north);
    if (k < 0) continue;
    out.grid.heights[i] = 0.0f;
    const auto ki = static_cast<std::size_t>(k);
    if (place[i] != kClear || ndvi[ki] >= config.max_ndvi || bright[ki] < config.min_brightness) {
      continue;
    }
    const long gx = static_cast<long>(
        std::floor((p.x() - layers.canopy_top.origin.x()) / layers.canopy_top.cell_size));
    const long gy = static_cast<long>(
        std::floor((p.y() - layers.canopy_top.origin.y()) / layers.canopy_top.cell_size));
    if (gx >= 0 && gy >= 0 && gx < layers.canopy_top.width && gy < layers.canopy_top.height) {
      const int ix = static_cast<int>(gx), iy = static_cast<int>(gy);
      if (layers.canopy_top.has_data(ix, iy)) continue;
    }
    paved[i] = 1;
  }
  // Close one-cell gaps, then drop one-cell specks.
  paved = morph(morph(paved, w, h, true), w, h, false);
  paved = morph(morph(paved, w, h, false), w, h, true);
  // Drop patches under min_area (4-connected).
  std::vector<int> label(cells, 0);
  std::vector<std::size_t> stack;
  int next = 0;
  for (std::size_t s = 0; s < cells; ++s) {
    if (!paved[s] || label[s]) continue;
    ++next;
    std::vector<std::size_t> patch;
    stack.assign(1, s);
    label[s] = next;
    while (!stack.empty()) {
      const std::size_t i = stack.back();
      stack.pop_back();
      patch.push_back(i);
      const int x = static_cast<int>(i % static_cast<std::size_t>(w)),
                y = static_cast<int>(i / static_cast<std::size_t>(w));
      const int nx[4] = {x - 1, x + 1, x, x}, ny[4] = {y, y, y - 1, y + 1};
      for (int k = 0; k < 4; ++k) {
        if (nx[k] < 0 || ny[k] < 0 || nx[k] >= w || ny[k] >= h) continue;
        const std::size_t j = static_cast<std::size_t>(ny[k]) * static_cast<std::size_t>(w) +
                              static_cast<std::size_t>(nx[k]);
        if (paved[j] && !label[j]) {
          label[j] = next;
          stack.push_back(j);
        }
      }
    }
    const double area = static_cast<double>(patch.size()) * c * c;
    if (area < config.min_area) continue;
    ++out.patches;
    out.area += area;
    for (std::size_t i : patch) {
      if (!std::isnan(out.grid.heights[i])) out.grid.heights[i] = 1.0f;
    }
  }
  return out;
}

void save_public_paved(const std::filesystem::path& dir, const PublicPaved& paved,
                       const PublicPavedConfig& config) {
  std::filesystem::create_directories(dir);
  save_height_map(paved.grid, dir / public_file::kPaved);
  std::ofstream out(dir / public_file::kPavedInfo, std::ios::binary);
  out << "{\n  \"vg_core_version\": " << json_quote(std::string(version_string())) << ",\n"
      << "  \"settings\": {\"cell_size_m\": " << json_num(config.cell_size)
      << ", \"max_ndvi\": " << json_num(config.max_ndvi)
      << ", \"min_brightness\": " << json_num(config.min_brightness)
      << ", \"building_clearance_m\": " << json_num(config.building_clearance)
      << ", \"min_area_m2\": " << json_num(config.min_area)
      << ", \"max_shift_m\": " << json_num(config.max_shift)
      << ", \"shift_step_m\": " << json_num(config.shift_step) << "},\n"
      << "  \"image_shift\": {\"shifted\": " << (paved.shifted ? "true" : "false")
      << ", \"east_m\": " << json_num(paved.shift_east)
      << ", \"north_m\": " << json_num(paved.shift_north)
      << ", \"contrast\": " << json_num(paved.contrast, 4) << "},\n"
      << "  \"counts\": {\"area_m2\": " << json_num(std::round(paved.area * 10.0) / 10.0, 10)
      << ", \"patches\": " << paved.patches << "}\n}\n";
  if (!out)
    throw std::runtime_error("paved: couldn't write " + (dir / public_file::kPavedInfo).string());
}

}  // namespace vg
