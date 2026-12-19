#include "vg_core/public_colours.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace vg {

namespace {

// Hue (degrees) and saturation of an sRGB colour, as HLS (colorsys's).
void hue_saturation(double r, double g, double b, double& hue, double& saturation) {
  const double hi = std::max({r, g, b}), lo = std::min({r, g, b});
  const double light = 0.5 * (hi + lo);
  hue = 0.0;
  saturation = 0.0;
  if (hi - lo < 1e-9) return;
  const double d = hi - lo;
  saturation = light <= 0.5 ? d / (hi + lo) : d / (2.0 - hi - lo);
  double h;
  if (hi == r) {
    h = (g - b) / d;
  } else if (hi == g) {
    h = 2.0 + (b - r) / d;
  } else {
    h = 4.0 + (r - g) / d;
  }
  hue = std::fmod(h * 60.0 + 360.0, 360.0);
}

float median(std::vector<float>& v) {
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  float m = *mid;
  if (v.size() % 2 == 0) {
    m = 0.5f * (m + *std::max_element(v.begin(), mid));
  }
  return m;
}

}  // namespace

std::vector<PublicTreeColour> public_tree_colours(const PublicLayers& layers,
                                                  const SiteImage& image, double shift_east,
                                                  double shift_north,
                                                  const PublicTreeColoursConfig& config) {
  if (image.width <= 0 || image.height <= 0 ||
      image.pixels.size() !=
          static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height) * 3) {
    throw std::invalid_argument("tree colours: the image has no pixels");
  }
  if (!(image.x1 > image.x0 && image.y1 > image.y0)) {
    throw std::invalid_argument("tree colours: the image's extent is empty");
  }
  if (!(config.step > 0.0)) throw std::invalid_argument("tree colours: the step must be positive");
  std::vector<PublicTreeColour> out;
  out.reserve(layers.trees.size());
  std::vector<float> rs, gs, bs;
  for (const PublicTree& t : layers.trees) {
    rs.clear();
    gs.clear();
    bs.clear();
    const double reach = config.inner_share * t.radius;
    const int n = static_cast<int>(std::floor(reach / config.step));
    for (int j = -n; j <= n; ++j) {
      for (int i = -n; i <= n; ++i) {
        const double dx = i * config.step, dy = j * config.step;
        if (dx * dx + dy * dy > reach * reach) continue;
        // The pixel showing (x, y) once the image is moved onto the footprints.
        const double x = t.top.x() + dx - shift_east, y = t.top.y() + dy - shift_north;
        const double u = (x - image.x0) / (image.x1 - image.x0) * image.width;
        const double v = (image.y1 - y) / (image.y1 - image.y0) * image.height;
        if (!(u >= 0.0 && v >= 0.0 && u < image.width && v < image.height)) continue;
        const std::size_t k = (static_cast<std::size_t>(v) * static_cast<std::size_t>(image.width) +
                               static_cast<std::size_t>(u)) *
                              3;
        rs.push_back(image.pixels[k] / 255.0f);
        gs.push_back(image.pixels[k + 1] / 255.0f);
        bs.push_back(image.pixels[k + 2] / 255.0f);
      }
    }
    PublicTreeColour c;
    c.samples = static_cast<int>(rs.size());
    if (c.samples >= config.min_samples) {
      c.has_colour = true;
      c.red = median(rs);
      c.green = median(gs);
      c.blue = median(bs);
      double hue = 0.0, saturation = 0.0;
      hue_saturation(c.red, c.green, c.blue, hue, saturation);
      c.distinct = saturation >= config.min_saturation &&
                   !(hue >= config.green_hue_min && hue <= config.green_hue_max);
    }
    out.push_back(c);
  }
  return out;
}

void save_public_tree_colours(const std::filesystem::path& dir,
                              const std::vector<PublicTreeColour>& colours) {
  std::filesystem::create_directories(dir);
  std::ofstream out(dir / public_file::kTreeColours, std::ios::binary);
  out.imbue(std::locale::classic());
  out << "tree,red,green,blue,samples,distinct\n" << std::fixed << std::setprecision(3);
  for (std::size_t i = 0; i < colours.size(); ++i) {
    const auto& c = colours[i];
    out << i + 1 << ',';
    if (c.has_colour)
      out << c.red << ',' << c.green << ',' << c.blue;
    else
      out << ",,";
    out << ',' << c.samples << ',' << (c.distinct ? 1 : 0) << '\n';
  }
  if (!out) {
    throw std::runtime_error("tree colours: couldn't write " +
                             (dir / public_file::kTreeColours).string());
  }
}

}  // namespace vg
