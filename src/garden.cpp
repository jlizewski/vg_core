#include "vg_core/garden.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>

#include "vg_core/ground_layer.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/site.hpp"

namespace vg::garden {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr const char* kHeader = "seq,time_utc,edit,place,name,kind,group,height_m,outline,note";
constexpr int kFields = 10;

std::filesystem::path log_path(const std::filesystem::path& site) {
  return site / "garden" / "edits.csv";
}

std::string now_utc() {
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &t);
#else
  gmtime_r(&t, &tm);
#endif
  std::ostringstream out;
  out << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return out.str();
}

// CSV, quoted where needed.
std::string quote(const std::string& s) {
  if (s.find_first_of(",\"\n\r") == std::string::npos) return s;
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"') out += '"';
    out += c;
  }
  return out + "\"";
}

// A CSV line's fields; nullopt if a quote never closes (a torn line).
std::optional<std::vector<std::string>> split(const std::string& line) {
  std::vector<std::string> out(1);
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        out.back() += '"';
        ++i;
      } else if (c == '"') {
        quoted = false;
      } else {
        out.back() += c;
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == ',') {
      out.emplace_back();
    } else {
      out.back() += c;
    }
  }
  if (quoted) return std::nullopt;
  return out;
}

double number(const std::string& s) {
  std::istringstream in(s);
  in.imbue(std::locale::classic());
  double v = 0.0;
  if (!(in >> v)) throw std::invalid_argument("garden: bad number '" + s + "'");
  return v;
}

std::string format_number(double v) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(10) << v;
  return out.str();
}

Polygon checked(Polygon p) {
  if (p.size() < 3) throw std::invalid_argument("garden: an outline needs 3 points or more");
  if (std::abs(area(p)) < 0.01) throw std::invalid_argument("garden: the outline has no area");
  if (area(p) < 0.0) std::reverse(p.begin(), p.end());
  return p;
}

double weighted_quantile(std::vector<std::pair<double, double>> v, double q) {
  if (v.empty()) return kNaN;
  std::sort(v.begin(), v.end());
  double total = 0.0;
  for (const auto& [x, w] : v) total += w;
  double run = 0.0;
  for (const auto& [x, w] : v) {
    run += w;
    if (run >= q * total) return x;
  }
  return v.back().first;
}

// The cells of a grid a polygon overlaps, with the share of each inside it
// (8 x 8 samples a cell).
struct Cell {
  int x, y;
  double weight;
};
std::vector<Cell> cells_under(const HeightMap& grid, const Polygon& outline) {
  std::vector<Cell> out;
  if (grid.width == 0 || outline.size() < 3) return out;
  Eigen::Vector2d lo = outline[0], hi = outline[0];
  for (const auto& p : outline) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  const double c = grid.cell_size;
  const int x0 = std::max(0, static_cast<int>(std::floor((lo.x() - grid.origin.x()) / c)));
  const int y0 = std::max(0, static_cast<int>(std::floor((lo.y() - grid.origin.y()) / c)));
  const int x1 = std::min(grid.width - 1, static_cast<int>(std::floor((hi.x() - grid.origin.x()) / c)));
  const int y1 = std::min(grid.height - 1, static_cast<int>(std::floor((hi.y() - grid.origin.y()) / c)));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      int in = 0;
      for (int j = 0; j < 8; ++j) {
        for (int i = 0; i < 8; ++i) {
          const Eigen::Vector2d p = grid.origin + Eigen::Vector2d(x + (i + 0.5) / 8.0,
                                                                  y + (j + 0.5) / 8.0) * c;
          in += contains(outline, p) ? 1 : 0;
        }
      }
      if (in > 0) out.push_back({x, y, in / 64.0});
    }
  }
  return out;
}

double distance_to(const Polygon& outline, const Eigen::Vector2d& p) {
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++) {
    const Eigen::Vector2d a = outline[j], b = outline[i];
    const Eigen::Vector2d ab = b - a;
    const double t = std::clamp((p - a).dot(ab) / std::max(1e-12, ab.squaredNorm()), 0.0, 1.0);
    best = std::min(best, (a + t * ab - p).norm());
  }
  return best;
}

HeightMap load_if(const std::filesystem::path& p) {
  return std::filesystem::is_regular_file(p) ? load_height_map(p) : HeightMap{};
}

std::string json_string(const std::string& s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (c == '\n') {
      out += "\\n";
      continue;
    }
    out += c;
  }
  return out + "\"";
}

std::string json_number(double v) { return std::isfinite(v) ? format_number(v) : "null"; }

}  // namespace

double area(const Polygon& polygon) {
  double a = 0.0;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    a += polygon[j].x() * polygon[i].y() - polygon[i].x() * polygon[j].y();
  }
  return polygon.size() < 3 ? 0.0 : a / 2.0;
}

bool contains(const Polygon& polygon, const Eigen::Vector2d& p) {
  bool in = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto& a = polygon[i];
    const auto& b = polygon[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      in = !in;
    }
  }
  return in;
}

std::string format_polygon(const Polygon& polygon) {
  std::string out;
  for (const auto& p : polygon) {
    if (!out.empty()) out += ';';
    out += format_number(std::round(p.x() * 1000.0) / 1000.0) + ' ' +
           format_number(std::round(p.y() * 1000.0) / 1000.0);
  }
  return out;
}

Polygon parse_polygon(const std::string& text) {
  Polygon out;
  std::stringstream points(text);
  std::string point;
  while (std::getline(points, point, ';')) {
    std::istringstream in(point);
    in.imbue(std::locale::classic());
    double x = 0.0, y = 0.0;
    if (!(in >> x >> y)) {
      if (point.find_first_not_of(" \t") == std::string::npos) continue;
      throw std::invalid_argument("garden: bad point '" + point + "' in an outline");
    }
    out.emplace_back(x, y);
  }
  return out;
}

bool is_place_kind(const std::string& kind) {
  return std::find_if(kPlaceKinds.begin(), kPlaceKinds.end(),
                      [&](const char* k) { return kind == k; }) != kPlaceKinds.end();
}

Garden Garden::open(const std::filesystem::path& site_dir) {
  Garden g(site_dir);
  std::ifstream in(log_path(site_dir), std::ios::binary);
  if (!in) return g;
  std::string line;
  std::getline(in, line);  // Header.
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    const auto fields = split(line);
    if (!fields || static_cast<int>(fields->size()) != kFields) continue;  // Torn.
    try {
      g.apply(*fields, false);
    } catch (const std::invalid_argument&) {
      // A line this version can't apply: skipped, the rest stand.
    }
  }
  return g;
}

std::vector<Place> Garden::active() const {
  std::vector<Place> out;
  for (const auto& p : places_) {
    if (p.active()) out.push_back(p);
  }
  return out;
}

const Place* Garden::find(const std::string& id) const {
  for (const auto& p : places_) {
    if (p.id == id) return &p;
  }
  return nullptr;
}

void Garden::apply(const std::vector<std::string>& f, bool strict) {
  // seq, time, edit, place, name, kind, group, height, outline, note
  sequence_ = std::max(sequence_, static_cast<long>(std::lround(f[0].empty() ? 0 : number(f[0]))));
  const std::string& edit = f[2];
  const std::string& id = f[3];
  if (edit == "add_place") {
    if (find(id) != nullptr) throw std::invalid_argument("garden: " + id + " exists already");
    Place p;
    p.id = id;
    p.name = f[4];
    p.kind = f[5].empty() ? "other" : f[5];
    if (!is_place_kind(p.kind)) throw std::invalid_argument("garden: unknown kind " + p.kind);
    p.group = f[6];
    if (!f[7].empty()) p.height = number(f[7]);
    p.outline = checked(parse_polygon(f[8]));
    p.note = f[9];
    p.created = f[1];
    places_.push_back(p);
    if (id.size() > 1 && id[0] == 'p') {
      try {
        next_ = std::max(next_, std::stoi(id.substr(1)) + 1);
      } catch (const std::exception&) {
      }
    }
    return;
  }
  Place* p = nullptr;
  for (auto& q : places_) {
    if (q.id == id) p = &q;
  }
  if (p == nullptr) throw std::invalid_argument("garden: no place " + id);
  if (strict && !p->active()) throw std::invalid_argument("garden: " + id + " has ended");
  if (edit == "set_place") {
    if (!f[4].empty()) p->name = f[4];
    if (!f[5].empty()) {
      if (!is_place_kind(f[5])) throw std::invalid_argument("garden: unknown kind " + f[5]);
      p->kind = f[5];
    }
    if (!f[6].empty()) p->group = f[6] == "none" ? "" : f[6];
    if (!f[7].empty()) {
      if (f[7] == "none") {
        p->height.reset();
      } else {
        p->height = number(f[7]);
      }
    }
    if (!f[8].empty()) p->outline = checked(parse_polygon(f[8]));
    if (!f[9].empty()) p->note = f[9] == "none" ? "" : f[9];
  } else if (edit == "end_place") {
    p->ended = f[1];
  } else {
    throw std::invalid_argument("garden: unknown edit " + edit);
  }
}

void Garden::append(const std::vector<std::string>& fields) {
  apply(fields, true);  // Validates (throws before anything's written).
  const auto path = log_path(site_dir_);
  std::filesystem::create_directories(path.parent_path());
  const bool fresh = !std::filesystem::exists(path) || std::filesystem::file_size(path) == 0;
  // A last line torn by a kill has no newline: end it, so this one stands
  // on its own (the torn one stays skipped).
  bool torn = false;
  if (!fresh) {
    std::ifstream last(path, std::ios::binary | std::ios::ate);
    last.seekg(-1, std::ios::end);
    char c = '\n';
    last.get(c);
    torn = c != '\n';
  }
  std::ofstream out(path, std::ios::binary | std::ios::app);
  if (fresh) out << kHeader << '\n';
  if (torn) out << '\n';
  for (std::size_t i = 0; i < fields.size(); ++i) out << (i > 0 ? "," : "") << quote(fields[i]);
  out << '\n';
  out.flush();
  if (!out) throw std::runtime_error("garden: cannot write " + path.string());
}

std::string Garden::add_place(Place place, const std::string& time) {
  const std::string id = "p" + std::to_string(next_);
  const Polygon outline = checked(place.outline);
  append({std::to_string(sequence_ + 1), time.empty() ? now_utc() : time, "add_place", id,
          place.name, place.kind, place.group, place.height ? format_number(*place.height) : "",
          format_polygon(outline), place.note});
  return id;
}

void Garden::set_place(const std::string& id, const PlaceChange& c, const std::string& time) {
  // An empty name, group or note is "unchanged" in the log: clearing a group
  // or note is "none".
  std::string height;
  if (c.height) height = *c.height ? format_number(**c.height) : "none";
  const auto clearable = [](const std::optional<std::string>& v) {
    return !v ? std::string() : v->empty() ? std::string("none") : *v;
  };
  append({std::to_string(sequence_ + 1), time.empty() ? now_utc() : time, "set_place", id,
          c.name.value_or(""), c.kind.value_or(""), clearable(c.group), height,
          c.outline ? format_polygon(checked(*c.outline)) : "", clearable(c.note)});
}

void Garden::end_place(const std::string& id, const std::string& time) {
  append({std::to_string(sequence_ + 1), time.empty() ? now_utc() : time, "end_place", id, "",
          "", "", "", "", ""});
}

Summary summarize(const HeightMap& grid, const Polygon& outline, const HeightMap* visit) {
  Summary s;
  s.area_m2 = std::abs(area(outline));
  if (s.area_m2 <= 0.0) return s;
  std::vector<std::pair<double, double>> values;
  double sum = 0.0, weights = 0.0;
  s.min = std::numeric_limits<double>::infinity();
  s.max = -s.min;
  int newest = 0, oldest = std::numeric_limits<int>::max();
  const bool visits = visit != nullptr && visit->width == grid.width &&
                      visit->height == grid.height && visit->cell_size == grid.cell_size &&
                      (visit->origin - grid.origin).norm() < 1e-6;
  for (const Cell& c : cells_under(grid, outline)) {
    if (!grid.has_data(c.x, c.y)) continue;
    const double v = grid.at(c.x, c.y);
    values.emplace_back(v, c.weight);
    sum += v * c.weight;
    weights += c.weight;
    s.min = std::min(s.min, v);
    s.max = std::max(s.max, v);
    if (visits && visit->has_data(c.x, c.y)) {
      const int k = static_cast<int>(std::lround(visit->at(c.x, c.y)));
      if (k > 0) {
        newest = std::max(newest, k);
        oldest = std::min(oldest, k);
      }
    }
  }
  if (weights <= 0.0) {
    s.min = s.max = 0.0;
    return s;
  }
  s.mean = sum / weights;
  s.p10 = weighted_quantile(values, 0.1);
  s.p50 = weighted_quantile(values, 0.5);
  s.p90 = weighted_quantile(values, 0.9);
  s.coverage = std::min(1.0, weights * grid.cell_size * grid.cell_size / s.area_m2);
  s.newest_visit = newest;
  s.oldest_visit = newest > 0 ? oldest : 0;
  return s;
}

PlaceSummary summarize_place(const std::filesystem::path& site_dir, const Place& place) {
  PlaceSummary out;
  out.place = place.id;
  out.area_m2 = std::abs(area(place.outline));
  const auto sun = site_dir / "layers" / "sun";
  // The sun layer's grids are on the ground layer's cells: their age is the
  // ground's (the ground layer has no visit grid; current/visit.asc is on
  // the current maps' cells).
  for (int m = 1; m <= 12; ++m) {
    std::ostringstream name;
    name << "hours_" << (m < 10 ? "0" : "") << m << ".asc";
    out.sun_months[static_cast<std::size_t>(m - 1)] =
        summarize(load_if(sun / name.str()), place.outline);
  }
  out.sun_year = summarize(load_if(sun / "hours_year.asc"), place.outline);
  out.sky_view = summarize(load_if(sun / "sky_view.asc"), place.outline);
  if (out.sun_year.has_data()) {
    const double a_day = out.sun_year.p50 / 365.0;
    out.sun_class = a_day >= 6.0 ? "full_sun" : a_day >= 3.0 ? "part_sun" : "shade";
  }
  out.status = out.sun_year.coverage >= 0.8   ? "mapped"
               : out.sun_year.coverage >= 0.5 ? "partly_mapped"
                                              : "unmapped";
  {
    std::ifstream info(sun / "layer.json");
    std::stringstream text;
    text << info.rdbuf();
    const std::string s = text.str();
    const std::string key = "\"assumes\": \"";
    const auto at = s.find(key);
    if (at != std::string::npos) {
      const auto end = s.find('"', at + key.size());
      out.sun_assumes = s.substr(at + key.size(), end - at - key.size());
    }
  }
  // The ground's states.
  const HeightMap state = load_if(site_dir / ground_layer_file::kDir / ground_layer_file::kState);
  if (out.area_m2 > 0.0) {
    double counted = 0.0;
    for (const Cell& c : cells_under(state, place.outline)) {
      const double a = c.weight * state.cell_size * state.cell_size / out.area_m2;
      const int k = state.has_data(c.x, c.y) ? static_cast<int>(std::lround(state.at(c.x, c.y))) : 0;
      out.ground[static_cast<std::size_t>(std::clamp(k, 0, 4))] += a;
      counted += a;
    }
    out.ground[0] += std::max(0.0, 1.0 - counted);
    // Sampling makes the shares add to a little over 1 at most: back to 1.
    double total = 0.0;
    for (const double g : out.ground) total += g;
    if (total > 0.0) {
      for (double& g : out.ground) g /= total;
    }
  }
  // Raised: the surface over the ground inside (its lower quarter: the soil,
  // past plants) against just outside (over the ground there too, so a
  // slope doesn't count).
  const HeightMap ground = load_if(site_dir / ground_layer_file::kDir / ground_layer_file::kHeights);
  const HeightMap surface = load_if(site_dir / site_file::kCurrent / package_file::kSurface);
  const HeightMap visit = load_if(site_dir / site_file::kCurrent / site_file::kVisit);
  const auto ground_at = [&](const Eigen::Vector2d& p) -> double {
    if (ground.width == 0) return 0.0;
    const int x = static_cast<int>(std::floor((p.x() - ground.origin.x()) / ground.cell_size));
    const int y = static_cast<int>(std::floor((p.y() - ground.origin.y()) / ground.cell_size));
    if (x < 0 || y < 0 || x >= ground.width || y >= ground.height || !ground.has_data(x, y)) {
      return kNaN;
    }
    return ground.at(x, y);
  };
  if (surface.width > 0) {
    const Summary inside = summarize(surface, place.outline, &visit);
    std::vector<std::pair<double, double>> ring;
    Eigen::Vector2d lo = place.outline[0], hi = place.outline[0];
    for (const auto& p : place.outline) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    const double c = surface.cell_size;
    for (int y = 0; y < surface.height; ++y) {
      const double cy = surface.origin.y() + (y + 0.5) * c;
      if (cy < lo.y() - 0.8 || cy > hi.y() + 0.8) continue;
      for (int x = 0; x < surface.width; ++x) {
        const double cx = surface.origin.x() + (x + 0.5) * c;
        if (cx < lo.x() - 0.8 || cx > hi.x() + 0.8 || !surface.has_data(x, y)) continue;
        const Eigen::Vector2d p(cx, cy);
        if (contains(place.outline, p)) continue;
        const double d = distance_to(place.outline, p);
        const double g = ground_at(p);
        if (d >= 0.3 && d <= 0.8 && !std::isnan(g)) ring.emplace_back(surface.at(x, y) - g, 1.0);
      }
    }
    if (inside.coverage >= 0.5 && ring.size() >= 4) {
      std::vector<std::pair<double, double>> in;
      for (const Cell& cell : cells_under(surface, place.outline)) {
        if (!surface.has_data(cell.x, cell.y)) continue;
        const Eigen::Vector2d p = surface.origin +
                                  (Eigen::Vector2d(cell.x, cell.y) + Eigen::Vector2d::Constant(0.5)) *
                                      surface.cell_size;
        const double g = ground_at(p);
        if (!std::isnan(g)) in.emplace_back(surface.at(cell.x, cell.y) - g, cell.weight);
      }
      if (!in.empty()) out.raised_m = weighted_quantile(in, 0.25) - weighted_quantile(ring, 0.5);
    }
    // Its age, from the current maps' visits.
    const Site site(site_dir);
    const auto when = [&](int k) {
      return k > 0 && static_cast<std::size_t>(k) <= site.visits().size()
                 ? site.visits()[static_cast<std::size_t>(k - 1)].recorded
                 : std::string();
    };
    out.newest = when(inside.newest_visit);
    out.oldest = when(inside.oldest_visit);
  }
  // The ground's slope: a plane fitted to its heights under the place.
  out.slope_deg = 0.0;
  out.downhill_deg = out.downhill_compass_deg = kNaN;
  {
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    int n = 0;
    for (const Cell& c : cells_under(ground, place.outline)) {
      if (!ground.has_data(c.x, c.y)) continue;
      const Eigen::Vector3d r(ground.origin.x() + (c.x + 0.5) * ground.cell_size,
                              ground.origin.y() + (c.y + 0.5) * ground.cell_size, 1.0);
      a += c.weight * r * r.transpose();
      b += c.weight * r * ground.at(c.x, c.y);
      ++n;
    }
    if (n >= 6 && std::abs(a.determinant()) > 1e-9) {
      const Eigen::Vector3d k = a.ldlt().solve(b);  // z = k0 x + k1 y + k2.
      const double rise = std::hypot(k.x(), k.y());
      out.slope_deg = std::atan(rise) * 180.0 / kPi;
      if (rise > 1e-6) {
        const Eigen::Vector3d down(-k.x(), -k.y(), 0.0);
        out.downhill_deg = std::atan2(down.y(), down.x()) * 180.0 / kPi;
        const Site site(site_dir);
        if (const auto geo = site_geo_reference(site_dir, site.visits())) {
          const Eigen::Vector3d enu = geo->enu_from_world(down);
          out.downhill_compass_deg =
              std::fmod(std::atan2(enu.x(), enu.y()) * 180.0 / kPi + 360.0, 360.0);
        }
      }
    }
  }
  return out;
}

std::vector<PlaceSummary> write_summaries(const Garden& garden) {
  std::vector<PlaceSummary> all;
  for (const Place& p : garden.active()) all.push_back(summarize_place(garden.site_dir(), p));
  const auto path = garden.site_dir() / "garden" / "summaries.json";
  std::filesystem::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary);
  const auto summary = [](const Summary& s) {
    if (!s.has_data()) return std::string("null");
    return "{\"mean\": " + json_number(s.mean) + ", \"min\": " + json_number(s.min) +
           ", \"max\": " + json_number(s.max) + ", \"p10\": " + json_number(s.p10) +
           ", \"p50\": " + json_number(s.p50) + ", \"p90\": " + json_number(s.p90) +
           ", \"coverage\": " + json_number(s.coverage) + "}";
  };
  out << "{\n  \"places\": [";
  for (std::size_t i = 0; i < all.size(); ++i) {
    const PlaceSummary& s = all[i];
    const Place* p = garden.find(s.place);
    out << (i > 0 ? "," : "") << "\n    {\"id\": " << json_string(s.place)
        << ", \"name\": " << json_string(p->name) << ", \"kind\": " << json_string(p->kind)
        << ", \"area_m2\": " << json_number(s.area_m2) << ", \"status\": " << json_string(s.status)
        << ", \"sun_class\": " << json_string(s.sun_class) << ",\n     \"sun_year_hours\": "
        << summary(s.sun_year) << ",\n     \"sun_month_hours\": [";
    for (std::size_t m = 0; m < 12; ++m) out << (m > 0 ? ", " : "") << summary(s.sun_months[m]);
    out << "],\n     \"sky_view\": " << summary(s.sky_view) << ",\n     \"ground\": {\"unmapped\": "
        << json_number(s.ground[0]) << ", \"measured\": " << json_number(s.ground[1])
        << ", \"filled\": " << json_number(s.ground[2]) << ", \"covered\": "
        << json_number(s.ground[3]) << ", \"unknown\": " << json_number(s.ground[4])
        << "},\n     \"raised_m\": " << (s.raised_m ? json_number(*s.raised_m) : "null")
        << ", \"slope_deg\": " << json_number(s.slope_deg)
        << ", \"downhill_compass_deg\": " << json_number(s.downhill_compass_deg)
        << ",\n     \"newest\": " << json_string(s.newest) << ", \"oldest\": "
        << json_string(s.oldest) << ", \"sun_assumes\": " << json_string(s.sun_assumes) << "}";
  }
  out << "\n  ]\n}\n";
  if (!out) throw std::runtime_error("garden: cannot write " + path.string());
  return all;
}

}  // namespace vg::garden
