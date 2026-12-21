// The sun over a site seeded from public data (day zero, D2;
// docs/design/day-zero.md): rays marched through the lidar's ground, the
// buildings and the canopy.

#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "vg_core/boundary.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/json.hpp"
#include "vg_core/public_colours.hpp"
#include "vg_core/public_data.hpp"
#include "vg_core/public_objects.hpp"
#include "vg_core/public_views.hpp"
#include "vg_core/solar.hpp"
#include "vg_core/version.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

std::vector<std::string> split(std::string line, char sep) {
  if (!line.empty() && line.back() == '\r') line.pop_back();
  std::vector<std::string> f;
  std::string cur;
  for (const char c : line) {
    if (c == sep) {
      f.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  f.push_back(cur);
  return f;
}

double num(const std::string& s) {
  if (s.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::istringstream in(s);
  in.imbue(std::locale::classic());
  double v = 0.0;
  in >> v;
  return v;
}

// Rows of a CSV with a header, as name -> value maps.
std::vector<std::map<std::string, std::string>> read_csv(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("public data: cannot open " + path.string());
  std::string line;
  std::getline(in, line);
  const auto head = split(line, ',');
  std::vector<std::map<std::string, std::string>> rows;
  while (std::getline(in, line)) {
    if (line.empty() || line == "\r") continue;
    const auto f = split(line, ',');
    std::map<std::string, std::string> row;
    for (std::size_t i = 0; i < head.size() && i < f.size(); ++i) row[head[i]] = f[i];
    rows.push_back(std::move(row));
  }
  return rows;
}

float cell_value(const HeightMap& m, double x, double y) {
  if (m.width == 0) return kNaNf;
  const int cx = static_cast<int>(std::floor((x - m.origin.x()) / m.cell_size));
  const int cy = static_cast<int>(std::floor((y - m.origin.y()) / m.cell_size));
  if (cx < 0 || cy < 0 || cx >= m.width || cy >= m.height) return kNaNf;
  return m.at(cx, cy);
}

double utc_midnight(int year, int month, int day) {
  const int y = year - (month <= 2 ? 1 : 0);
  const int era = (y >= 0 ? y : y - 399) / 400;
  const int yoe = y - era * 400;
  const int mp = (month + 9) % 12;
  const int doy = (153 * mp + 2) / 5 + day - 1;
  const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  const long days = static_cast<long>(era) * 146097 + doe - 719468;
  return static_cast<double>(days) * 86400.0;
}

int days_in_month(int year, int month) {
  static const int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
  return month == 2 && leap ? 29 : days[month - 1];
}

double mean_of(const HeightMap& m) {
  double sum = 0.0;
  std::size_t n = 0;
  for (const float v : m.heights) {
    if (!std::isnan(v)) {
      sum += v;
      ++n;
    }
  }
  return n == 0 ? 0.0 : sum / static_cast<double>(n);
}

// Runs f(row) for rows [0, rows) on threads.
template <typename F>
void parallel_rows(int rows, int threads, F f) {
  int n = threads > 0 ? threads : static_cast<int>(std::thread::hardware_concurrency());
  n = std::max(1, std::min(n, rows));
  std::atomic<int> next{0};
  std::vector<std::thread> pool;
  for (int t = 0; t < n; ++t) {
    pool.emplace_back([&]() {
      for (int r = next++; r < rows; r = next++) f(r);
    });
  }
  for (auto& t : pool) t.join();
}

}  // namespace

PublicLayers load_public_layers(const std::filesystem::path& site_dir) {
  const auto anchor = load_site_anchor(site_dir);
  if (!anchor) {
    throw std::runtime_error("public data: " + site_dir.string() +
                             " wasn't seeded from public data (no site.json)");
  }
  const auto dir = site_dir / site_file::kPublic;
  PublicLayers out;
  out.anchor = *anchor;
  out.ground = load_height_map(dir / public_file::kGround);
  const HeightMap source = load_height_map(dir / public_file::kGroundSource);
  out.ground_source.resize(source.heights.size());
  for (std::size_t i = 0; i < source.heights.size(); ++i) {
    out.ground_source[i] = std::isnan(source.heights[i])
                               ? Provenance::None
                               : static_cast<Provenance>(static_cast<int>(source.heights[i]));
  }
  out.canopy_top = load_height_map(dir / public_file::kCanopyTop);
  out.canopy_base = load_height_map(dir / public_file::kCanopyBase);
  out.canopy_through = load_height_map(dir / public_file::kCanopyThrough);
  std::map<std::string, std::size_t> by_id;
  for (const auto& r : read_csv(dir / public_file::kBuildings)) {
    PublicBuilding b;
    b.id = r.at("id");
    b.house = r.at("house") == "1";
    b.area = num(r.at("area_m2"));
    b.roof_points = static_cast<int>(num(r.at("roof_points")));
    b.roof_source = static_cast<Provenance>(static_cast<int>(num(r.at("roof_source"))));
    b.flat_height = num(r.at("flat_height_m"));
    if (std::isnan(b.flat_height)) b.flat_height = 0.0;
    b.eaves = num(r.at("eaves_m"));
    b.ridge = num(r.at("ridge_m"));
    for (const auto& p : split(r.at("outline"), ';')) {
      const auto xy = split(p, ' ');
      if (xy.size() == 2) b.outline.emplace_back(num(xy[0]), num(xy[1]));
    }
    by_id[b.id] = out.buildings.size();
    out.buildings.push_back(std::move(b));
  }
  for (const auto& r : read_csv(dir / public_file::kRoofPlanes)) {
    const auto it = by_id.find(r.at("building"));
    if (it == by_id.end()) continue;
    RoofPlane p;
    p.points = static_cast<int>(num(r.at("points")));
    p.rms = num(r.at("rms_m"));
    p.center = {num(r.at("center_x")), num(r.at("center_y")), num(r.at("center_z"))};
    p.normal = Eigen::Vector3d(num(r.at("normal_x")), num(r.at("normal_y")), num(r.at("normal_z")))
                   .normalized();
    out.buildings[it->second].planes.push_back(p);
  }
  // Where each plane holds; sites seeded before it have none (every plane
  // everywhere).
  if (std::filesystem::is_regular_file(dir / public_file::kRoofOwners)) {
    for (const auto& r : read_csv(dir / public_file::kRoofOwners)) {
      const auto it = by_id.find(r.at("building"));
      if (it == by_id.end()) continue;
      RoofOwners o;
      o.x0 = num(r.at("x0"));
      o.y0 = num(r.at("y0"));
      o.cell = num(r.at("cell"));
      o.width = static_cast<int>(num(r.at("width")));
      o.height = static_cast<int>(num(r.at("height")));
      o.reach = std::max(1, static_cast<int>(num(r.at("reach"))));
      const std::string& cells = r.at("planes");
      if (o.width <= 0 || o.height <= 0 || !(o.cell > 0.0) ||
          cells.size() != static_cast<std::size_t>(o.width) * static_cast<std::size_t>(o.height)) {
        continue;
      }
      const auto planes = out.buildings[it->second].planes.size();
      o.plane.reserve(cells.size());
      for (const char ch : cells) {
        int k = ch >= '1' && ch <= '9' ? ch - '1' : ch >= 'a' && ch <= 'w' ? ch - 'a' + 9 : -1;
        if (k >= static_cast<int>(planes)) k = -1;
        o.plane.push_back(static_cast<std::int8_t>(k));
      }
      out.buildings[it->second].owners = std::move(o);
    }
  }
  for (const auto& r : read_csv(dir / public_file::kTrees)) {
    PublicTree t;
    t.top = {num(r.at("x")), num(r.at("y"))};
    t.height = num(r.at("height_m"));
    t.radius = num(r.at("radius_m"));
    t.area = num(r.at("area_m2"));
    t.base = num(r.at("base_m"));
    t.through = num(r.at("through"));
    t.standalone = r.at("standalone") == "1";
    out.trees.push_back(t);
  }
  // Sites seeded before them have no crowns grid, walls or shrubs.
  if (std::filesystem::is_regular_file(dir / public_file::kCrowns)) {
    out.crowns = load_height_map(dir / public_file::kCrowns);
  }
  if (std::filesystem::is_regular_file(dir / public_file::kWalls)) {
    for (const auto& r : read_csv(dir / public_file::kWalls)) {
      PublicWall w;
      w.fence = r.at("kind") == "fence";
      w.a = {num(r.at("x0")), num(r.at("y0"))};
      w.b = {num(r.at("x1")), num(r.at("y1"))};
      w.height = num(r.at("height_m"));
      w.first_share = num(r.at("first_share"));
      w.returns = static_cast<int>(num(r.at("returns")));
      out.walls.push_back(w);
    }
  }
  if (std::filesystem::is_regular_file(dir / public_file::kShrubs)) {
    for (const auto& r : read_csv(dir / public_file::kShrubs)) {
      PublicShrub sh;
      sh.center = {num(r.at("x")), num(r.at("y"))};
      sh.radius = num(r.at("radius_m"));
      sh.area = num(r.at("area_m2"));
      sh.height = num(r.at("height_m"));
      out.shrubs.push_back(sh);
    }
  }
  if (std::filesystem::is_regular_file(dir / public_file::kTreeColours)) {
    for (const auto& r : read_csv(dir / public_file::kTreeColours)) {
      const double row = num(r.at("tree"));
      if (!(row >= 1.0 && row <= static_cast<double>(out.trees.size()))) continue;
      PublicTree& t = out.trees[static_cast<std::size_t>(row) - 1];
      const double red = num(r.at("red")), green = num(r.at("green")), blue = num(r.at("blue"));
      if (std::isnan(red) || std::isnan(green) || std::isnan(blue)) continue;
      t.has_colour = true;
      t.colour = Eigen::Vector3f(static_cast<float>(red), static_cast<float>(green),
                                 static_cast<float>(blue));
      t.distinct_colour = r.at("distinct") == "1";
    }
  }
  return out;
}

std::vector<PublicDataset> load_public_datasets(const std::filesystem::path& site_dir) {
  const auto path = site_dir / site_file::kPublic / public_file::kSources;
  std::vector<PublicDataset> out;
  std::ifstream in(path, std::ios::binary);
  if (!in) return out;
  std::ostringstream text;
  text << in.rdbuf();
  const JsonValue doc = JsonValue::parse(text.str());
  const JsonValue* sets = doc.find("datasets");
  if (!sets || !sets->is_array()) return out;
  for (const JsonValue& d : sets->as_array()) {
    PublicDataset p;
    p.role = d.string_or("role", "");
    p.name = d.string_or("name", "");
    p.captured = d.string_or("captured", "");
    p.licence = d.string_or("licence", "");
    p.attribution = d.string_or("attribution", "");
    p.file = d.string_or("file", "");
    p.sha256 = d.string_or("sha256", "");
    out.push_back(std::move(p));
  }
  return out;
}

std::optional<PublicImagery> load_public_imagery(const std::filesystem::path& site_dir) {
  const auto dir = site_dir / site_file::kPublic;
  std::ifstream in(dir / public_file::kImagery, std::ios::binary);
  if (!in) return std::nullopt;
  std::ostringstream text;
  text << in.rdbuf();
  const JsonValue doc = JsonValue::parse(text.str());
  PublicImagery im;
  im.file = dir / doc.string_or("file", "");
  im.south = doc.number_or("south", 0.0);
  im.west = doc.number_or("west", 0.0);
  im.north = doc.number_or("north", 0.0);
  im.east = doc.number_or("east", 0.0);
  im.x0 = doc.number_or("x0", 0.0);
  im.y0 = doc.number_or("y0", 0.0);
  im.x1 = doc.number_or("x1", 0.0);
  im.y1 = doc.number_or("y1", 0.0);
  if (!std::filesystem::is_regular_file(im.file)) return std::nullopt;
  if (std::filesystem::is_regular_file(dir / public_file::kViewCrowns)) {
    im.crowns = dir / public_file::kViewCrowns;
  }
  if (std::filesystem::is_regular_file(dir / public_file::kViewBare)) {
    im.bare = dir / public_file::kViewBare;
  }
  return im;
}

namespace {

// The site's boundary (layers/boundary/boundary.csv: x,y,... per vertex), if
// it has one: a seeded site's is the one drawn.
std::vector<Eigen::Vector2d> read_boundary(const std::filesystem::path& site_dir) {
  std::vector<Eigen::Vector2d> ring;
  std::ifstream in(site_dir / boundary_layer_file::kDir / boundary_layer_file::kBoundary);
  std::string line;
  std::getline(in, line);  // Header.
  while (std::getline(in, line)) {
    std::istringstream row(line);
    row.imbue(std::locale::classic());
    double x = 0.0, y = 0.0;
    char comma = 0;
    if (row >> x >> comma >> y) ring.emplace_back(x, y);
  }
  return ring.size() >= 3 ? ring : std::vector<Eigen::Vector2d>{};
}

bool in_ring(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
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

double ring_distance(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const Eigen::Vector2d a = ring[i];
    const Eigen::Vector2d ab = ring[(i + 1) % ring.size()] - a;
    const double len2 = ab.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, (a + t * ab - p).norm());
  }
  return best;
}

}  // namespace

PublicScene::PublicScene(const PublicLayers& layers) : layers_(&layers) {
  const HeightMap& g = layers.ground;
  // Roofs on 0.25 m cells.
  roofs_.cell_size = 0.25;
  roofs_.origin = g.origin;
  roofs_.width = static_cast<int>(std::round(g.width * g.cell_size / roofs_.cell_size));
  roofs_.height = static_cast<int>(std::round(g.height * g.cell_size / roofs_.cell_size));
  roofs_.heights.assign(
      static_cast<std::size_t>(roofs_.width) * static_cast<std::size_t>(roofs_.height), kNaNf);
  for (const PublicBuilding& b : layers.buildings) {
    Eigen::AlignedBox2d box;
    for (const auto& p : b.outline) box.extend(p);
    const int x0 =
        std::max(0, static_cast<int>(std::floor((box.min().x() - roofs_.origin.x()) / 0.25)));
    const int y0 =
        std::max(0, static_cast<int>(std::floor((box.min().y() - roofs_.origin.y()) / 0.25)));
    const int x1 =
        std::min(roofs_.width - 1, static_cast<int>((box.max().x() - roofs_.origin.x()) / 0.25));
    const int y1 =
        std::min(roofs_.height - 1, static_cast<int>((box.max().y() - roofs_.origin.y()) / 0.25));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double px = roofs_.origin.x() + (x + 0.5) * 0.25;
        const double py = roofs_.origin.y() + (y + 0.5) * 0.25;
        bool in = false;
        for (std::size_t i = 0, j = b.outline.size() - 1; i < b.outline.size(); j = i++) {
          const auto& a = b.outline[i];
          const auto& c = b.outline[j];
          if ((a.y() > py) != (c.y() > py) &&
              px < (c.x() - a.x()) * (py - a.y()) / (c.y() - a.y()) + a.x()) {
            in = !in;
          }
        }
        if (!in) continue;
        const float z = static_cast<float>(layers.roof_z(b, px, py));
        float& cell = roofs_.heights[static_cast<std::size_t>(y * roofs_.width + x)];
        cell = std::isnan(cell) ? z : std::max(cell, z);
        top_z_ = std::max(top_z_, static_cast<double>(z));
      }
    }
  }
  // Walls, fences and shrubs, on the same cells: their tops (site z) and
  // what they are.
  low_ = roofs_;
  std::fill(low_.heights.begin(), low_.heights.end(), kNaNf);
  low_kind_.assign(low_.heights.size(), 0);
  auto mark = [&](int x, int y, double z, std::uint8_t kind) {
    if (x < 0 || y < 0 || x >= low_.width || y >= low_.height) return;
    const auto i = static_cast<std::size_t>(y) * low_.width + x;
    // A wall over a fence over a shrub where they meet.
    if (low_kind_[i] > kind) return;
    low_.heights[i] = std::isnan(low_.heights[i]) || low_kind_[i] != kind
                          ? static_cast<float>(z)
                          : std::max(low_.heights[i], static_cast<float>(z));
    low_kind_[i] = kind;
  };
  for (const PublicWall& w : layers.walls) {
    const Eigen::Vector2d d = w.b - w.a;
    const int steps = std::max(1, static_cast<int>(std::ceil(d.norm() / 0.1)));
    for (int k = 0; k <= steps; ++k) {
      const Eigen::Vector2d q = w.a + d * (static_cast<double>(k) / steps);
      const int x = static_cast<int>(std::floor((q.x() - low_.origin.x()) / 0.25));
      const int y = static_cast<int>(std::floor((q.y() - low_.origin.y()) / 0.25));
      mark(x, y, layers.ground_at(q.x(), q.y()) + w.height, w.fence ? kFence : kWall);
    }
  }
  for (const PublicShrub& sh : layers.shrubs) {
    const int r = static_cast<int>(std::ceil(sh.radius / 0.25));
    const int cx = static_cast<int>(std::floor((sh.center.x() - low_.origin.x()) / 0.25));
    const int cy = static_cast<int>(std::floor((sh.center.y() - low_.origin.y()) / 0.25));
    for (int y = cy - r; y <= cy + r; ++y) {
      for (int x = cx - r; x <= cx + r; ++x) {
        const double px = low_.origin.x() + (x + 0.5) * 0.25;
        const double py = low_.origin.y() + (y + 0.5) * 0.25;
        if ((Eigen::Vector2d(px, py) - sh.center).norm() > sh.radius) continue;
        mark(x, y, layers.ground_at(px, py) + sh.height, kShrub);
      }
    }
  }
  for (int y = 0; y < g.height; ++y) {
    for (int x = 0; x < g.width; ++x) {
      const float gz = g.at(x, y);
      const float t = layers.canopy_top.width > 0 ? layers.canopy_top.at(x, y) : kNaNf;
      top_z_ = std::max(top_z_, static_cast<double>(gz) + (std::isnan(t) ? 0.0 : t));
    }
  }
  top_z_ += 0.5;
}

double PublicScene::ground_at(double x, double y) const { return layers_->ground_at(x, y); }

bool PublicScene::in_building(double x, double y) const {
  return !std::isnan(cell_value(roofs_, x, y));
}

std::array<double, 3> PublicScene::light(const Eigen::Vector3d& point,
                                         const Eigen::Vector3d& dir) const {
  if (dir.z() <= 0.0) return {0.0, 0.0, 0.0};
  const HeightMap& g = layers_->ground;
  const double x_lo = g.origin.x(), y_lo = g.origin.y();
  const double x_hi = x_lo + g.width * g.cell_size, y_hi = y_lo + g.height * g.cell_size;
  constexpr double kStep = 0.25;
  bool crown = false;
  double depth = 0.0;  // Optical depth through crowns, leaf-off.
  double fence = 1.0;  // What fences let through.
  for (double t = kStep;; t += kStep) {
    const Eigen::Vector3d p = point + dir * t;
    if (p.z() > top_z_ || p.x() < x_lo || p.y() < y_lo || p.x() >= x_hi || p.y() >= y_hi) break;
    const double gz = layers_->ground_at(p.x(), p.y());
    if (p.z() < gz) return {0.0, 0.0, 0.0};
    const float roof = cell_value(roofs_, p.x(), p.y());
    if (!std::isnan(roof) && p.z() < roof) return {0.0, 0.0, 0.0};
    // Walls, fences and shrubs, past the point's own spot (one standing in
    // a wall's cell isn't inside it).
    const float low = cell_value(low_, p.x(), p.y());
    if (!std::isnan(low) && p.z() < low && (p - point).head<2>().norm() >= 0.3) {
      const int cx = static_cast<int>(std::floor((p.x() - low_.origin.x()) / low_.cell_size));
      const int cy = static_cast<int>(std::floor((p.y() - low_.origin.y()) / low_.cell_size));
      const std::uint8_t kind = low_kind_[static_cast<std::size_t>(cy) * low_.width + cx];
      if (kind == kWall) return {0.0, 0.0, 0.0};
      if (kind == kFence) fence *= kFencePerStep;
      if (kind == kShrub) {
        crown = true;
        depth += -std::log(kShrubThrough) / 1.0 * kStep;
      }
    }
    const float top = cell_value(layers_->canopy_top, p.x(), p.y());
    if (std::isnan(top)) continue;
    const double above = p.z() - gz;
    float base = cell_value(layers_->canopy_base, p.x(), p.y());
    if (std::isnan(base) || base >= top) base = 0.4f * top;
    if (above < base || above > top) continue;
    crown = true;
    float through = cell_value(layers_->canopy_through, p.x(), p.y());
    if (std::isnan(through)) through = 0.3f;
    const double tr = std::clamp(static_cast<double>(through), 0.02, 1.0);
    depth += -std::log(tr) / std::max(1.0, static_cast<double>(top - base)) * kStep;
  }
  return {fence, crown ? 0.0 : fence, fence * std::exp(-depth)};
}

PublicSun make_public_sun_layer(const std::filesystem::path& site_dir,
                                const PublicSunConfig& config, std::ostream& log) {
  const auto start = std::chrono::steady_clock::now();
  PublicLayers layers = load_public_layers(site_dir);
  // Without the objects the user took out.
  const std::size_t removed = remove_objects(layers, load_removed_objects(site_dir));
  const PublicScene scene(layers);
  const GeoReference geo = geo_reference_of(layers.anchor);
  const HeightMap& g = layers.ground;

  // Where the sun is sampled: inside the site's boundary (and the cells its
  // edge runs through), or without one within sample_radius of the anchor.
  const std::vector<Eigen::Vector2d> boundary = read_boundary(site_dir);
  auto sampled = [&](const Eigen::Vector2d& c) {
    if (boundary.empty()) return c.norm() <= config.sample_radius;
    return in_ring(boundary, c) || ring_distance(boundary, c) <= 0.75 * g.cell_size;
  };
  HeightMap sample = g;
  std::size_t cells = 0;
  for (int y = 0; y < g.height; ++y) {
    for (int x = 0; x < g.width; ++x) {
      const Eigen::Vector2d c =
          g.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * g.cell_size;
      float& s = sample.heights[static_cast<std::size_t>(y * g.width + x)];
      if (!sampled(c) || scene.in_building(c.x(), c.y())) {
        s = kNaNf;
      } else {
        ++cells;
      }
    }
  }

  PublicSun sun;
  sun.cells = cells;
  auto zeroed = [&sample]() {
    HeightMap m = sample;
    for (float& h : m.heights) {
      if (!std::isnan(h)) h = 0.0f;
    }
    return m;
  };
  sun.year = zeroed();
  sun.year_leaf_off = zeroed();
  double open_year = 0.0;
  std::vector<double> terrain_sum(sample.heights.size(), 0.0);
  const int steps = static_cast<int>(std::round(86400.0 / config.time_step));
  for (int month = 1; month <= 12; ++month) {
    // The sun's directions over the 15th.
    std::vector<Eigen::Vector3d> dirs;
    const double day = utc_midnight(config.year, month, 15);
    for (int k = 0; k < steps; ++k) {
      const SunPosition s =
          sun_position(day + (k + 0.5) * config.time_step, geo.latitude, geo.longitude);
      if (s.elevation_deg > 0.0) dirs.push_back(s.direction_enu);
    }
    const double hours_per_step = config.time_step / 3600.0;
    HeightMap solid = zeroed(), leaf_off = zeroed();
    std::vector<double> terrain(sample.heights.size(), 0.0);
    parallel_rows(g.height, config.threads, [&](int y) {
      for (int x = 0; x < g.width; ++x) {
        const auto i = static_cast<std::size_t>(y * g.width + x);
        if (std::isnan(sample.heights[i])) continue;
        const Eigen::Vector3d p(g.origin.x() + (x + 0.5) * g.cell_size,
                                g.origin.y() + (y + 0.5) * g.cell_size,
                                sample.heights[i] + config.sample_height);
        double a = 0.0, b = 0.0, c = 0.0;
        for (const auto& d : dirs) {
          const auto l = scene.light(p, d);
          a += l[0];
          b += l[1];
          c += l[2];
        }
        terrain[i] = a * hours_per_step;
        solid.heights[i] = static_cast<float>(b * hours_per_step);
        leaf_off.heights[i] = static_cast<float>(c * hours_per_step);
      }
    });
    const int days = days_in_month(config.year, month);
    open_year += static_cast<double>(dirs.size()) * hours_per_step * days;
    for (std::size_t i = 0; i < sample.heights.size(); ++i) {
      if (std::isnan(sample.heights[i])) continue;
      sun.year.heights[i] += solid.heights[i] * static_cast<float>(days);
      sun.year_leaf_off.heights[i] += leaf_off.heights[i] * static_cast<float>(days);
      terrain_sum[i] += terrain[i] * days;
    }
    sun.months.push_back(std::move(solid));
    sun.months_leaf_off.push_back(std::move(leaf_off));
  }
  sun.open = open_year;
  double tsum = 0.0;
  for (std::size_t i = 0; i < sample.heights.size(); ++i) {
    if (!std::isnan(sample.heights[i])) tsum += terrain_sum[i];
  }
  sun.terrain_and_buildings = cells ? tsum / static_cast<double>(cells) : 0.0;
  sun.solid = mean_of(sun.year);
  sun.leaf_off = mean_of(sun.year_leaf_off);

  // Sky view, crowns solid: rings of rays weighted by cos * sin of the zenith angle.
  std::vector<std::pair<Eigen::Vector3d, double>> rays;
  double wsum = 0.0;
  for (int e = 0; e < config.sky_elevations; ++e) {
    const double el = (e + 0.5) / config.sky_elevations * kPi / 2.0;
    const double zen = kPi / 2.0 - el;
    const double w = std::cos(zen) * std::sin(zen);
    for (int a = 0; a < config.sky_azimuths; ++a) {
      const double az = 2.0 * kPi * (a + 0.5 * (e % 2)) / config.sky_azimuths;
      rays.emplace_back(
          Eigen::Vector3d(std::sin(az) * std::cos(el), std::cos(az) * std::cos(el), std::sin(el)),
          w);
      wsum += w;
    }
  }
  sun.sky_view = zeroed();
  parallel_rows(g.height, config.threads, [&](int y) {
    for (int x = 0; x < g.width; ++x) {
      const auto i = static_cast<std::size_t>(y * g.width + x);
      if (std::isnan(sample.heights[i])) continue;
      const Eigen::Vector3d p(g.origin.x() + (x + 0.5) * g.cell_size,
                              g.origin.y() + (y + 0.5) * g.cell_size,
                              sample.heights[i] + config.sample_height);
      double v = 0.0;
      for (const auto& [d, w] : rays) v += w * scene.light(p, d)[1];
      sun.sky_view.heights[i] = static_cast<float>(v / wsum);
    }
  });

  const auto out = site_dir / "layers" / "sun";
  std::filesystem::create_directories(out);
  for (int month = 1; month <= 12; ++month) {
    std::ostringstream name;
    name << "hours_" << (month < 10 ? "0" : "") << month;
    save_height_map(sun.months[static_cast<std::size_t>(month - 1)], out / (name.str() + ".asc"));
    save_height_map(sun.months_leaf_off[static_cast<std::size_t>(month - 1)],
                    out / (name.str() + "_leaf_off.asc"));
  }
  save_height_map(sun.year, out / "hours_year.asc");
  save_height_map(sun.year_leaf_off, out / "hours_year_leaf_off.asc");
  save_height_map(sun.sky_view, out / "sky_view.asc");
  {
    std::ofstream info(out / "layer.json");
    info.imbue(std::locale::classic());
    info.precision(10);
    info << "{\n  \"layer\": \"sun\",\n  \"source\": \"public\",\n  \"vg_core_version\": "
         << json_quote(std::string(version_string())) << ",\n  \"year\": " << config.year
         << ",\n  \"days\": \"each month's 15th, its hours times the month's days for the year\""
         << ",\n  \"time_step_s\": " << config.time_step
         << ",\n  \"geo_reference\": {\"latitude\": " << geo.latitude
         << ", \"longitude\": " << geo.longitude
         << ", \"x_axis_bearing_deg\": 90, \"bearing_sigma_deg\": 0},\n  \"sampled\": "
         << (boundary.empty() ? "\"within sample_radius_m of the anchor\""
                              : "\"inside the site's boundary\"")
         << ",\n  \"sample_radius_m\": " << config.sample_radius
         << ",\n  \"sample_height_m\": " << config.sample_height
         << ",\n  \"objects_removed\": " << removed << ",\n  \"cells\": " << sun.cells
         << ",\n  \"mean_year_hours\": {\"open\": " << sun.open
         << ", \"terrain_and_buildings\": " << sun.terrain_and_buildings
         << ", \"canopy\": " << sun.solid << ", \"canopy_leaf_off\": " << sun.leaf_off
         << "},\n  \"assumes\": \"clear sky; from public data (lidar, footprints); crowns solid "
            "(hours_*.asc) or letting light through as the leaf-off lidar did "
            "(hours_*_leaf_off.asc); walls solid, fences letting some through, shrubs as "
            "crowns; past the seeded square, open\"\n}\n";
  }
  log << "sun: " << sun.cells << " cells "
      << (boundary.empty() ? "within " + std::to_string(static_cast<int>(config.sample_radius)) +
                                 " m of the anchor"
                           : std::string("inside the boundary"))
      << "; mean hours a year " << std::fixed << std::setprecision(0) << sun.solid
      << " with crowns solid, " << sun.leaf_off << " leaf-off, of " << sun.open
      << " open (the ground and buildings take " << sun.open - sun.terrain_and_buildings
      << ", the crowns " << sun.terrain_and_buildings - sun.solid << " solid, "
      << sun.terrain_and_buildings - sun.leaf_off << " leaf-off); sky view " << std::setprecision(2)
      << mean_of(sun.sky_view) << " -> layers/sun/ (" << std::setprecision(1)
      << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << " s)"
      << std::defaultfloat << std::endl;
  return sun;
}

}  // namespace vg
