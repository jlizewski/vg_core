#include "vg_core/public_zone.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

#include "vg_core/json.hpp"

namespace vg {

namespace {

std::string read_text(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("zone: can't read " + path.string());
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string num(double v, int precision) {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::fixed << std::setprecision(precision) << v;
  return s.str();
}

}  // namespace

HardinessGrid load_hardiness_grid(const std::filesystem::path& path) {
  const JsonValue doc = JsonValue::parse(read_text(path));
  HardinessGrid g;
  g.x0 = doc.number_or("x0", std::numeric_limits<double>::quiet_NaN());
  g.y0 = doc.number_or("y0", std::numeric_limits<double>::quiet_NaN());
  g.cell = doc.number_or("cell", 0.0);
  g.width = static_cast<int>(doc.number_or("width", 0.0));
  g.height = static_cast<int>(doc.number_or("height", 0.0));
  const JsonValue* values = doc.find("values");
  if (!std::isfinite(g.x0) || !std::isfinite(g.y0) || !(g.cell > 0.0) || g.width <= 0 ||
      g.height <= 0 || values == nullptr || !values->is_array() ||
      values->as_array().size() != static_cast<std::size_t>(g.width) * g.height) {
    throw std::runtime_error("zone: " + path.filename().string() +
                             " isn't a hardiness zone tile (x0, y0, cell, width, height, values)");
  }
  g.values.reserve(values->as_array().size());
  for (const JsonValue& v : values->as_array()) {
    g.values.push_back(v.is_number() ? v.as_number() : std::numeric_limits<double>::quiet_NaN());
  }
  return g;
}

std::optional<double> hardiness_low_at(const HardinessGrid& grid, double latitude,
                                       double longitude) {
  const int i = static_cast<int>(std::floor((longitude - grid.x0) / grid.cell));
  const int j = static_cast<int>(std::floor((latitude - grid.y0) / grid.cell));
  if (i < 0 || j < 0 || i >= grid.width || j >= grid.height) return std::nullopt;
  auto at = [&](int x, int y) { return grid.values[static_cast<std::size_t>(y) * grid.width + x]; };
  if (std::isfinite(at(i, j))) return at(i, j);
  // On the coast: the nearest cell with a value, within two cells.
  double best = std::numeric_limits<double>::infinity();
  std::optional<double> value;
  for (int y = std::max(0, j - 2); y <= std::min(grid.height - 1, j + 2); ++y) {
    for (int x = std::max(0, i - 2); x <= std::min(grid.width - 1, i + 2); ++x) {
      if (!std::isfinite(at(x, y))) continue;
      const double d = std::hypot(x - i, y - j);
      if (d < best) {
        best = d;
        value = at(x, y);
      }
    }
  }
  return value;
}

HardinessZone hardiness_zone(double extreme_low_f) {
  const int half = std::clamp(static_cast<int>(std::floor((extreme_low_f + 60.0) / 5.0)), 0, 25);
  HardinessZone z;
  z.zone = std::to_string(half / 2 + 1) + (half % 2 == 0 ? "a" : "b");
  z.extreme_low_f = extreme_low_f;
  z.low_f = -60.0 + 5.0 * half;
  z.high_f = z.low_f + 5.0;
  return z;
}

PublicDataset usda_hardiness_dataset() {
  PublicDataset d;
  d.role = "zone";
  d.name = "USDA Plant Hardiness Zone Map (2023)";
  d.captured = "1991-2020";
  d.licence = "free to reproduce and redistribute (USDA-ARS and Oregon State University terms)";
  d.attribution =
      "Hardiness zone: USDA Agricultural Research Service and Oregon State University PRISM "
      "Climate Group, 2023 USDA Plant Hardiness Zone Map";
  return d;
}

void save_hardiness_zone(const std::filesystem::path& dir, const HardinessZone& zone,
                         const PublicDataset& source) {
  std::ofstream out(dir / public_file::kZone, std::ios::binary);
  out << "{\n  \"zone\": " << json_quote(zone.zone)
      << ",\n  \"extreme_low_f\": " << num(zone.extreme_low_f, 2) << ", \"range_f\": ["
      << num(zone.low_f, 0) << ", " << num(zone.high_f, 0) << "],\n  \"source\": "
      << json_quote(source.name) << ", \"years\": " << json_quote(source.captured)
      << ",\n  \"attribution\": " << json_quote(source.attribution) << "\n}\n";
}

}  // namespace vg
