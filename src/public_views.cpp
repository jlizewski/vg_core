#include "vg_core/public_views.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "vg_core/ept.hpp"
#include "vg_core/geo_reference.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

bool noise(std::uint8_t c) { return c == 7 || c == 18; }  // ASPRS low and high noise.
bool vegetation(std::uint8_t c) { return c >= 3 && c <= 5; }
constexpr std::uint8_t kGround = 2;
constexpr std::uint8_t kBuilding = 6;

// What a cell of the view without crowns shows.
enum class Cover : std::uint8_t { Ground, Low, Building };

// Row-major index of (x, y) in a grid w wide.
std::size_t idx(int x, int y, int w) {
  return static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x);
}

struct Grid {
  double x0 = 0.0, y0 = 0.0, cell = 1.0;  // The south-west corner, site frame.
  int w = 0, h = 0;
  std::vector<float> v;

  long index(double x, double y) const {
    const auto cx = static_cast<long>(std::floor((x - x0) / cell));
    const auto cy = static_cast<long>(std::floor((y - y0) / cell));
    if (cx < 0 || cy < 0 || cx >= w || cy >= h) return -1;
    return cy * w + cx;
  }
  float at(int x, int y) const { return v[idx(x, y, w)]; }
  double bilinear(double x, double y) const {
    const double fx = std::clamp((x - x0) / cell - 0.5, 0.0, w - 1.0);
    const double fy = std::clamp((y - y0) / cell - 0.5, 0.0, h - 1.0);
    const int ax = std::min(static_cast<int>(fx), w - 1),
              ay = std::min(static_cast<int>(fy), h - 1);
    const int bx = std::min(ax + 1, w - 1), by = std::min(ay + 1, h - 1);
    const double tx = fx - ax, ty = fy - ay;
    return (at(ax, ay) * (1 - tx) + at(bx, ay) * tx) * (1 - ty) +
           (at(ax, by) * (1 - tx) + at(bx, by) * tx) * ty;
  }
};

// Fills NaN cells from their neighbours' mean, ring by ring.
void fill_holes(Grid& g) {
  for (int round = 0; round < g.w + g.h; ++round) {
    std::vector<float> next = g.v;
    bool missing = false;
    for (int y = 0; y < g.h; ++y) {
      for (int x = 0; x < g.w; ++x) {
        const auto i = idx(x, y, g.w);
        if (!std::isnan(g.v[i])) continue;
        double sum = 0.0;
        int n = 0;
        const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; ++k) {
          const int nx = x + dx[k], ny = y + dy[k];
          if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h || std::isnan(g.at(nx, ny))) continue;
          sum += g.at(nx, ny);
          ++n;
        }
        if (n > 0) {
          next[i] = static_cast<float>(sum / n);
        } else {
          missing = true;
        }
      }
    }
    g.v.swap(next);
    if (!missing) return;
  }
}

// Closes the gaps in the crowns: at 5 returns a m^2 some cells under a crown
// get only ground returns. A cell with at least 5 of its 8 neighbours under a
// crown takes their mean, twice over.
void close_crowns(Grid& g) {
  for (int round = 0; round < 2; ++round) {
    std::vector<float> next = g.v;
    for (int y = 1; y + 1 < g.h; ++y) {
      for (int x = 1; x + 1 < g.w; ++x) {
        if (!std::isnan(g.at(x, y))) continue;
        double sum = 0.0;
        int n = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const float c = g.at(x + dx, y + dy);
            if ((dx != 0 || dy != 0) && !std::isnan(c)) {
              sum += c;
              ++n;
            }
          }
        }
        if (n >= 5) next[idx(x, y, g.w)] = static_cast<float>(sum / n);
      }
    }
    g.v.swap(next);
  }
}

// Lambert shading of a surface, 0..1, its heights scaled by exaggeration.
std::vector<float> hillshade(const Grid& z, const PublicViewsConfig& config) {
  const double az = config.light_azimuth_deg * kPi / 180.0;
  const double el = config.light_elevation_deg * kPi / 180.0;
  const Eigen::Vector3d light(std::cos(el) * std::sin(az), std::cos(el) * std::cos(az),
                              std::sin(el));
  std::vector<float> s(z.v.size());
  for (int y = 0; y < z.h; ++y) {
    for (int x = 0; x < z.w; ++x) {
      const int xa = std::max(x - 1, 0), xb = std::min(x + 1, z.w - 1);
      const int ya = std::max(y - 1, 0), yb = std::min(y + 1, z.h - 1);
      const double gx = (z.at(xb, y) - z.at(xa, y)) / ((xb - xa) * z.cell);
      const double gy = (z.at(x, yb) - z.at(x, ya)) / ((yb - ya) * z.cell);
      const Eigen::Vector3d n =
          Eigen::Vector3d(-gx * config.exaggeration, -gy * config.exaggeration, 1.0).normalized();
      s[idx(x, y, z.w)] = static_cast<float>(std::max(0.0, n.dot(light)));
    }
  }
  return s;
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

double edge_distance(const std::vector<Eigen::Vector2d>& ring, const Eigen::Vector2d& p) {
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

struct Rgb {
  double r, g, b;
};
const Rgb kGroundColour{222, 216, 200};
const Rgb kLowColour{170, 164, 142};
const Rgb kBuildingColour{198, 132, 108};
const Rgb kCrownLow{132, 180, 100};  // A crown low over the ground...
const Rgb kCrownHigh{44, 102, 56};   // ...and 25 m or more.

Rgb mix(const Rgb& a, const Rgb& b, double t) {
  return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t};
}

void put(std::vector<std::uint8_t>& image, std::size_t i, const Rgb& c, double light) {
  auto byte = [](double v) { return static_cast<std::uint8_t>(std::clamp(v, 0.0, 255.0) + 0.5); };
  image[4 * i] = byte(c.r * light);
  image[4 * i + 1] = byte(c.g * light);
  image[4 * i + 2] = byte(c.b * light);
  image[4 * i + 3] = 255;
}

}  // namespace

PublicViews render_public_views(const std::vector<LidarPoint>& lidar,
                                const std::vector<Footprint>& footprints,
                                const std::array<double, 4>& bounds,
                                const PublicViewsConfig& config) {
  const double south = bounds[0], west = bounds[1], north = bounds[2], east = bounds[3];
  if (!(std::isfinite(south) && std::isfinite(west) && std::isfinite(north) &&
        std::isfinite(east) && south < north && west < east && south >= -85 && north <= 85 &&
        west >= -180 && east <= 180)) {
    throw std::invalid_argument("views: the bounds need south < north and west < east");
  }
  if (!(config.cell_size > 0.0 && config.pixel_size > 0.0 && config.max_pixels > 0)) {
    throw std::invalid_argument("views: the cell and pixel sizes must be positive");
  }
  // The site frame at the bounds' middle.
  const double lat0 = 0.5 * (south + north), lon0 = 0.5 * (west + east);
  auto to_site = [lat0, lon0](double lat, double lon) {
    const Eigen::Vector3d e = enu_offset(lat, lon, 0.0, lat0, lon0, 0.0);
    return Eigen::Vector2d(e.x(), e.y());
  };
  const double width_m = to_site(lat0, east).x() - to_site(lat0, west).x();
  const double height_m = to_site(north, lon0).y() - to_site(south, lon0).y();
  if (width_m > 2000.0 || height_m > 2000.0) {
    throw std::invalid_argument("views: the bounds are over 2 km across");
  }

  PublicViews out;
  double pixel = config.pixel_size;
  if (std::max(width_m, height_m) / pixel > config.max_pixels) {
    pixel = std::max(width_m, height_m) / config.max_pixels;
  }
  out.width = std::max(1, static_cast<int>(std::lround(width_m / pixel)));
  out.height = std::max(1, static_cast<int>(std::lround(height_m / pixel)));

  // The grids cover the bounds and a margin, for the shading at the edges.
  Grid ground;
  ground.cell = config.cell_size;
  ground.x0 = -0.5 * width_m - 2.0 * ground.cell;
  ground.y0 = -0.5 * height_m - 2.0 * ground.cell;
  ground.w = static_cast<int>(std::ceil(width_m / ground.cell)) + 4;
  ground.h = static_cast<int>(std::ceil(height_m / ground.cell)) + 4;
  ground.v.assign(idx(0, ground.h, ground.w), kNaNf);
  Grid bare = ground, crowns = ground;
  const std::size_t cells = ground.v.size();

  struct P {
    Eigen::Vector2d xy;
    double z;
    std::uint8_t cls;
    long cell;
  };
  std::vector<P> pts;
  pts.reserve(lidar.size());
  std::vector<double> sum(cells, 0.0);
  std::vector<int> count(cells, 0), hits(cells, 0);
  for (const LidarPoint& l : lidar) {
    if (noise(l.classification)) continue;
    const Eigen::Vector2d xy = to_site(l.latitude, l.longitude);
    const long c = ground.index(xy.x(), xy.y());
    if (c < 0) continue;
    ++hits[static_cast<std::size_t>(c)];
    pts.push_back({xy, l.z, l.classification, c});
    if (l.classification == kGround) {
      sum[static_cast<std::size_t>(c)] += l.z;
      ++count[static_cast<std::size_t>(c)];
    }
  }
  out.points = pts.size();
  for (std::size_t i = 0; i < cells; ++i) {
    if (count[i] > 0) ground.v[i] = static_cast<float>(sum[i] / count[i]);
  }
  const bool any_ground = std::any_of(count.begin(), count.end(), [](int n) { return n > 0; });

  std::vector<std::uint8_t> rgba(4 * idx(0, out.height, out.width), 0);
  if (!any_ground) {  // Nothing to shade: both views transparent.
    out.crowns = rgba;
    out.bare = rgba;
    return out;
  }
  fill_holes(ground);

  // Footprints in the frame, with their boxes grown by the margin.
  struct Fp {
    std::vector<Eigen::Vector2d> ring;
    Eigen::Vector2d lo, hi;
  };
  std::vector<Fp> fps;
  for (const Footprint& f : footprints) {
    if (f.ring.size() < 3) continue;
    Fp fp;
    fp.lo = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
    fp.hi = -fp.lo;
    for (const auto& ll : f.ring) {
      fp.ring.push_back(to_site(ll.y(), ll.x()));
      fp.lo = fp.lo.cwiseMin(fp.ring.back());
      fp.hi = fp.hi.cwiseMax(fp.ring.back());
    }
    fp.lo.array() -= config.building_margin;
    fp.hi.array() += config.building_margin;
    fps.push_back(std::move(fp));
  }
  auto building = [&](const P& p) {
    if (p.cls == kBuilding) return true;
    if (vegetation(p.cls)) return false;
    for (const Fp& f : fps) {
      if ((p.xy.array() < f.lo.array()).any() || (p.xy.array() > f.hi.array()).any()) continue;
      if (inside(f.ring, p.xy) || edge_distance(f.ring, p.xy) <= config.building_margin) {
        return true;
      }
    }
    return false;
  };

  // The view without crowns takes each cell's highest return of the ground,
  // the buildings and what's low; the crowns' grid the rest.
  std::vector<Cover> cover(cells, Cover::Ground);
  for (const P& p : pts) {
    const auto c = static_cast<std::size_t>(p.cell);
    if (p.cls == kGround) {
      if (std::isnan(bare.v[c]) || p.z > bare.v[c]) {
        bare.v[c] = static_cast<float>(p.z);
        cover[c] = Cover::Ground;
      }
      continue;
    }
    const double above = p.z - ground.bilinear(p.xy.x(), p.xy.y());
    const bool is_building = building(p);
    if (is_building || above < config.low_height) {
      if (is_building) ++out.building_points;
      if (std::isnan(bare.v[c]) || p.z > bare.v[c]) {
        bare.v[c] = static_cast<float>(p.z);
        cover[c] = is_building ? Cover::Building : (above > 0.3 ? Cover::Low : Cover::Ground);
      }
    } else {
      ++out.crown_points;
      if (std::isnan(crowns.v[c]) || p.z > crowns.v[c]) crowns.v[c] = static_cast<float>(p.z);
    }
  }
  // A low return on its own is a branch or a bin, not a hedge or a fence:
  // a low cell needs 3 of its 8 neighbours low or a building's.
  std::vector<Cover> kept = cover;
  for (int y = 0; y < ground.h; ++y) {
    for (int x = 0; x < ground.w; ++x) {
      const auto i = idx(x, y, ground.w);
      if (cover[i] != Cover::Low) continue;
      int n = 0;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= ground.w || ny >= ground.h) {
            continue;
          }
          n += cover[idx(nx, ny, ground.w)] != Cover::Ground ? 1 : 0;
        }
      }
      if (n < 3) {
        kept[i] = Cover::Ground;
        bare.v[i] = ground.v[i];
      }
    }
  }
  cover.swap(kept);
  // Cells with no return of these (under a dense crown, or a roof's gaps)
  // take their neighbours'.
  {
    Grid filled = bare;
    fill_holes(filled);
    // A filled cell takes the cover of a neighbour that had one.
    for (int y = 0; y < ground.h; ++y) {
      for (int x = 0; x < ground.w; ++x) {
        const auto i = idx(x, y, ground.w);
        if (!std::isnan(bare.v[i])) continue;
        int votes[3] = {0, 0, 0};
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= ground.w || ny >= ground.h) continue;
            const auto j = idx(nx, ny, ground.w);
            if (!std::isnan(bare.v[j])) ++votes[static_cast<int>(cover[j])];
          }
        }
        if (votes[2] > votes[0] && votes[2] >= votes[1]) {
          cover[i] = Cover::Building;
        } else if (votes[1] > votes[0]) {
          cover[i] = Cover::Low;
        }
      }
    }
    bare.v.swap(filled.v);
  }
  close_crowns(crowns);
  Grid top = bare;
  for (std::size_t i = 0; i < cells; ++i) {
    if (!std::isnan(crowns.v[i]) && crowns.v[i] > top.v[i]) top.v[i] = crowns.v[i];
  }

  // Cells within reach of a return have data.
  const int r = std::max(0, static_cast<int>(std::ceil(config.reach / ground.cell)));
  std::vector<std::uint8_t> row(cells, 0), seen(cells, 0);
  for (int y = 0; y < ground.h; ++y) {
    for (int x = 0; x < ground.w; ++x) {
      bool any = false;
      for (int k = std::max(0, x - r); k <= std::min(ground.w - 1, x + r) && !any; ++k) {
        any = hits[idx(k, y, ground.w)] > 0;
      }
      row[idx(x, y, ground.w)] = any ? 1 : 0;
    }
  }
  for (int y = 0; y < ground.h; ++y) {
    for (int x = 0; x < ground.w; ++x) {
      bool any = false;
      for (int k = std::max(0, y - r); k <= std::min(ground.h - 1, y + r) && !any; ++k) {
        any = row[idx(x, k, ground.w)] > 0;
      }
      seen[idx(x, y, ground.w)] = any ? 1 : 0;
    }
  }

  Grid shade_bare = bare, shade_top = top;
  shade_bare.v = hillshade(bare, config);
  shade_top.v = hillshade(top, config);
  // Flat ground at full colour; slopes facing the light brighter, away darker.
  const double flat = std::sin(config.light_elevation_deg * kPi / 180.0);
  auto light = [flat](double s) { return 0.25 + 0.75 * s / flat; };

  // Each pixel's middle in the frame. North up in Web Mercator: a column is a
  // longitude, a row a latitude (a pixel's x hardly moves with its latitude,
  // under 1 cm in 2 km).
  double mx0, my0, mx1, my1;
  wgs84_to_mercator(south, west, mx0, my0);
  wgs84_to_mercator(north, east, mx1, my1);
  std::vector<double> col_x(static_cast<std::size_t>(out.width));
  std::vector<double> row_y(static_cast<std::size_t>(out.height));
  for (int c = 0; c < out.width; ++c) {
    double lat, lon;
    mercator_to_wgs84(mx0 + (c + 0.5) / out.width * (mx1 - mx0), 0.5 * (my0 + my1), lat, lon);
    col_x[static_cast<std::size_t>(c)] = to_site(lat0, lon).x();
  }
  for (int rr = 0; rr < out.height; ++rr) {
    double lat, lon;
    mercator_to_wgs84(0.5 * (mx0 + mx1), my1 - (rr + 0.5) / out.height * (my1 - my0), lat, lon);
    row_y[static_cast<std::size_t>(rr)] = to_site(lat, lon0).y();
  }

  out.crowns = rgba;
  out.bare = rgba;
  for (int rr = 0; rr < out.height; ++rr) {
    for (int c = 0; c < out.width; ++c) {
      const double x = col_x[static_cast<std::size_t>(c)], y = row_y[static_cast<std::size_t>(rr)];
      const long cell = ground.index(x, y);
      if (cell < 0 || !seen[static_cast<std::size_t>(cell)]) continue;
      const auto k = static_cast<std::size_t>(cell);
      const std::size_t i = idx(c, rr, out.width);
      const Rgb base = cover[k] == Cover::Building ? kBuildingColour
                       : cover[k] == Cover::Low    ? kLowColour
                                                   : kGroundColour;
      put(out.bare, i, base, light(shade_bare.bilinear(x, y)));
      Rgb with = base;
      if (!std::isnan(crowns.v[k]) && crowns.v[k] >= bare.v[k]) {
        const double h = crowns.v[k] - ground.v[k];
        with = mix(kCrownLow, kCrownHigh, std::clamp((h - config.low_height) / 25.0, 0.0, 1.0));
      }
      put(out.crowns, i, with, light(shade_top.bilinear(x, y)));
    }
  }
  return out;
}

}  // namespace vg
