#include "vg_core/public_world.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

#include "vg_core/boundary.hpp"
#include "vg_core/geo_reference.hpp"
#include "vg_core/json.hpp"
#include "vg_core/public_objects.hpp"

namespace vg {

namespace {

using Ring = std::vector<Eigen::Vector2d>;

double signed_area(const Ring& ring) {
  double a = 0.0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const auto& p = ring[i];
    const auto& q = ring[(i + 1) % ring.size()];
    a += p.x() * q.y() - q.x() * p.y();
  }
  return 0.5 * a;
}

// Douglas-Peucker on an open polyline; keeps both ends.
Ring douglas_peucker(const Ring& pts, double tol) {
  if (pts.size() < 3) return pts;
  const Eigen::Vector2d a = pts.front(), ab = pts.back() - a;
  const double len = ab.norm();
  double best = 0.0;
  std::size_t at = 0;
  for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
    const Eigen::Vector2d ap = pts[i] - a;
    const double d = len > 0.0 ? std::abs(ab.x() * ap.y() - ab.y() * ap.x()) / len : ap.norm();
    if (d > best) {
      best = d;
      at = i;
    }
  }
  if (best <= tol) return {pts.front(), pts.back()};
  Ring left =
      douglas_peucker(Ring(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(at) + 1), tol);
  const Ring right =
      douglas_peucker(Ring(pts.begin() + static_cast<std::ptrdiff_t>(at), pts.end()), tol);
  left.pop_back();
  left.insert(left.end(), right.begin(), right.end());
  return left;
}

// A closed ring simplified: split at the point farthest from the first, so
// both halves have ends.
Ring simplify_ring(const Ring& ring, double tol) {
  if (ring.size() < 4) return ring;
  std::size_t far = 0;
  for (std::size_t i = 1; i < ring.size(); ++i) {
    if ((ring[i] - ring[0]).norm() > (ring[far] - ring[0]).norm()) far = i;
  }
  Ring first(ring.begin(), ring.begin() + static_cast<std::ptrdiff_t>(far) + 1);
  Ring second(ring.begin() + static_cast<std::ptrdiff_t>(far), ring.end());
  second.push_back(ring[0]);
  Ring out = douglas_peucker(first, tol);
  out.pop_back();
  Ring rest = douglas_peucker(second, tol);
  rest.pop_back();
  out.insert(out.end(), rest.begin(), rest.end());
  return out.size() >= 3 ? out : ring;
}

// The part of poly where a x + b y + c <= 0 (Sutherland-Hodgman, one
// half-plane), repeats dropped.
Ring clip(const Ring& poly, double a, double b, double c) {
  Ring out;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto& p = poly[i];
    const auto& q = poly[(i + 1) % poly.size()];
    const double fp = a * p.x() + b * p.y() + c, fq = a * q.x() + b * q.y() + c;
    if (fp <= 0.0) out.push_back(p);
    if ((fp < 0.0 && fq > 0.0) || (fq < 0.0 && fp > 0.0))
      out.push_back(p + (q - p) * (fp / (fp - fq)));
  }
  Ring clean;
  for (const auto& p : out) {
    if (clean.empty() || (p - clean.back()).norm() > 1e-4) clean.push_back(p);
  }
  if (clean.size() > 1 && (clean.front() - clean.back()).norm() <= 1e-4) clean.pop_back();
  return clean;
}

// The roofs and walls' tops of a building whose planes hold only where their
// returns are (RoofOwners). The owner grid is cut into rectangles of cells
// with the same planes to choose from (runs along each row, stacked where
// the next row's run matches); in each, the outline's part is split between
// those planes where each is the lowest, exactly, as for a roof without
// owners. The walls' tops follow the outline every quarter metre.
WorldBuilding owned_roofs(const PublicLayers& layers, const PublicBuilding& b, const Ring& ring,
                          WorldBuilding w) {
  const RoofOwners& o = b.owners;
  const auto& planes = b.planes;
  // Where no plane's returns are near, every plane holds.
  const std::uint32_t all =
      planes.size() >= 32 ? ~0u : (1u << static_cast<unsigned>(planes.size())) - 1u;
  std::vector<std::uint32_t> mask(static_cast<std::size_t>(o.width) * o.height);
  for (int r = 0; r < o.height; ++r) {
    for (int c = 0; c < o.width; ++c) {
      const std::uint32_t bits = o.candidates_at(c, r);
      mask[static_cast<std::size_t>(r) * o.width + c] = bits ? bits : all;
    }
  }
  struct Rect {
    int c0, c1, r0, r1;  // Columns [c0, c1), rows [r0, r1).
    std::uint32_t bits;
  };
  std::vector<Rect> rects, open;
  for (int r = 0; r <= o.height; ++r) {
    std::vector<Rect> runs;
    for (int c = 0; r < o.height && c < o.width;) {
      const std::uint32_t m = mask[static_cast<std::size_t>(r) * o.width + c];
      int e = c + 1;
      while (e < o.width && mask[static_cast<std::size_t>(r) * o.width + e] == m) ++e;
      if (m != 0) runs.push_back({c, e, r, r + 1, m});
      c = e;
    }
    std::vector<Rect> next;
    for (auto& run : runs) {
      auto it = std::find_if(open.begin(), open.end(), [&](const Rect& q) {
        return q.c0 == run.c0 && q.c1 == run.c1 && q.bits == run.bits;
      });
      if (it != open.end()) {
        run.r0 = it->r0;
        open.erase(it);
      }
      next.push_back(run);
    }
    rects.insert(rects.end(), open.begin(), open.end());
    open = std::move(next);
  }
  for (const Rect& q : rects) {
    const double x0 = o.x0 + q.c0 * o.cell, x1 = o.x0 + q.c1 * o.cell;
    const double y0 = o.y0 + q.r0 * o.cell, y1 = o.y0 + q.r1 * o.cell;
    Ring part = clip(clip(clip(clip(ring, -1.0, 0.0, x0), 1.0, 0.0, -x1), 0.0, -1.0, y0), 0.0, 1.0, -y1);
    if (part.size() < 3 || std::abs(signed_area(part)) <= 1e-3) continue;
    for (std::size_t i = 0; i < planes.size() && i < 32; ++i) {
      if (!(q.bits & (1u << i))) continue;
      Ring poly = part;
      for (std::size_t j = 0; j < planes.size() && j < 32 && !poly.empty(); ++j) {
        if (i == j || !(q.bits & (1u << j))) continue;
        const double c0 = planes[i].z_at(0, 0) - planes[j].z_at(0, 0);
        const double ax = planes[i].z_at(1, 0) - planes[j].z_at(1, 0) - c0;
        const double by = planes[i].z_at(0, 1) - planes[j].z_at(0, 1) - c0;
        poly = clip(poly, ax, by, c0);
      }
      if (poly.size() < 3 || std::abs(signed_area(poly)) <= 1e-3) continue;
      std::vector<Eigen::Vector3d> roof;
      for (const auto& p : poly) roof.emplace_back(p.x(), p.y(), planes[i].z_at(p.x(), p.y()));
      w.roofs.push_back(roof);
    }
  }
  for (std::size_t k = 0; k < ring.size(); ++k) {
    const auto& p = ring[k];
    const auto& q = ring[(k + 1) % ring.size()];
    const int steps = std::max(1, static_cast<int>(std::ceil((q - p).norm() / 0.25)));
    for (int t = 0; t < steps; ++t) {
      const Eigen::Vector2d m = p + (q - p) * (static_cast<double>(t) / steps);
      w.wall.emplace_back(m.x(), m.y(), layers.roof_z(b, m.x(), m.y()));
    }
  }
  return w;
}

WorldBuilding world_building(const PublicLayers& layers, const PublicBuilding& b,
                             const PublicWorldConfig& config) {
  WorldBuilding w;
  w.id = b.id;
  w.object = building_object_id(b);
  w.house = b.house;
  Ring ring = simplify_ring(b.outline, config.outline_tolerance);
  if (signed_area(ring) < 0.0) std::reverse(ring.begin(), ring.end());
  w.base = std::numeric_limits<double>::infinity();
  for (const auto& p : ring) w.base = std::min(w.base, layers.ground_at(p.x(), p.y()));

  const auto& planes = b.planes;
  if (planes.empty()) {
    // A flat roof at the building's height over its lowest ground.
    std::vector<Eigen::Vector3d> roof;
    for (const auto& p : ring) roof.emplace_back(p.x(), p.y(), w.base + b.flat_height);
    w.roofs.push_back(roof);
    for (const auto& p : ring) w.wall.emplace_back(p.x(), p.y(), w.base + b.flat_height);
    return w;
  }
  if (!b.owners.empty()) return owned_roofs(layers, b, ring, std::move(w));
  // Each plane's share of the outline: where it's the lowest of them.
  for (std::size_t i = 0; i < planes.size(); ++i) {
    Ring poly = ring;
    for (std::size_t j = 0; j < planes.size() && !poly.empty(); ++j) {
      if (i == j) continue;
      // plane_i - plane_j <= 0: linear in x and y.
      const double c0 = planes[i].z_at(0, 0) - planes[j].z_at(0, 0);
      const double ax = planes[i].z_at(1, 0) - planes[j].z_at(1, 0) - c0;
      const double by = planes[i].z_at(0, 1) - planes[j].z_at(0, 1) - c0;
      poly = clip(poly, ax, by, c0);
    }
    if (poly.size() < 3 || std::abs(signed_area(poly)) <= 0.05) continue;
    std::vector<Eigen::Vector3d> roof;
    for (const auto& p : poly) roof.emplace_back(p.x(), p.y(), planes[i].z_at(p.x(), p.y()));
    w.roofs.push_back(roof);
  }
  auto roof_z = [&](const Eigen::Vector2d& p) {
    double z = std::numeric_limits<double>::infinity();
    for (const auto& pl : planes) z = std::min(z, pl.z_at(p.x(), p.y()));
    return z;
  };
  // The walls' tops: the outline, with the points where the lowest plane
  // changes along each edge.
  for (std::size_t k = 0; k < ring.size(); ++k) {
    const auto& p = ring[k];
    const auto& q = ring[(k + 1) % ring.size()];
    w.wall.emplace_back(p.x(), p.y(), roof_z(p));
    std::set<double> ts;
    for (std::size_t i = 0; i < planes.size(); ++i) {
      for (std::size_t j = i + 1; j < planes.size(); ++j) {
        const double fp = planes[i].z_at(p.x(), p.y()) - planes[j].z_at(p.x(), p.y());
        const double fq = planes[i].z_at(q.x(), q.y()) - planes[j].z_at(q.x(), q.y());
        if ((fp < 0.0 && fq > 0.0) || (fq < 0.0 && fp > 0.0)) ts.insert(fp / (fp - fq));
      }
    }
    for (const double t : ts) {
      const Eigen::Vector2d m = p + (q - p) * t;
      w.wall.emplace_back(m.x(), m.y(), roof_z(m));
    }
  }
  return w;
}

std::string num(double v, int decimals) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::fixed << std::setprecision(decimals) << v;
  std::string out = s.str();
  if (out.find('.') != std::string::npos) {
    while (out.back() == '0') out.pop_back();
    if (out.back() == '.') out.pop_back();
  }
  return out == "-0" ? "0" : out;
}

void write_grid(std::ostream& out, const WorldGrid& g) {
  out << "{\"x0\":" << num(g.x0, 3) << ",\"y0\":" << num(g.y0, 3) << ",\"cell\":" << num(g.cell, 3)
      << ",\"width\":" << g.width << ",\"height\":" << g.height << ",\"heights\":[";
  for (std::size_t i = 0; i < g.heights.size(); ++i) out << (i ? "," : "") << num(g.heights[i], 2);
  out << "]}";
}

void write_points(std::ostream& out, const std::vector<Eigen::Vector3d>& pts) {
  out << '[';
  for (std::size_t i = 0; i < pts.size(); ++i) {
    out << (i ? "," : "") << '[' << num(pts[i].x(), 3) << ',' << num(pts[i].y(), 3) << ','
        << num(pts[i].z(), 3) << ']';
  }
  out << ']';
}

}  // namespace

PublicWorld build_public_world(const PublicLayers& layers,
                               const std::vector<Eigen::Vector2d>& boundary,
                               const PublicWorldConfig& config) {
  PublicWorld world;
  world.anchor = layers.anchor;
  const HeightMap& g = layers.ground;
  world.site = {g.origin.x(), g.origin.y(), g.cell_size, g.width, g.height, g.heights};
  for (const PublicBuilding& b : layers.buildings) {
    if (b.outline.size() >= 3) world.buildings.push_back(world_building(layers, b, config));
  }
  for (std::size_t i = 0; i < layers.trees.size(); ++i) {
    const PublicTree& t = layers.trees[i];
    WorldTree w;
    w.object = tree_object_id(i);
    w.foot = {t.top.x(), t.top.y(), layers.ground_at(t.top.x(), t.top.y())};
    w.height = t.height;
    w.radius = t.radius;
    w.base = std::isfinite(t.base) && t.base < t.height - 0.5
                 ? t.base
                 : config.default_base_share * t.height;
    if (t.has_colour && t.distinct_colour) w.colour = t.colour;
    world.trees.push_back(w);
  }
  for (std::size_t i = 0; i < layers.walls.size(); ++i) {
    const PublicWall& l = layers.walls[i];
    WorldWall w;
    w.object = wall_object_id(i);
    w.fence = l.fence;
    w.a = {l.a.x(), l.a.y(), layers.ground_at(l.a.x(), l.a.y())};
    w.b = {l.b.x(), l.b.y(), layers.ground_at(l.b.x(), l.b.y())};
    w.height = l.height;
    world.walls.push_back(w);
  }
  for (std::size_t i = 0; i < layers.shrubs.size(); ++i) {
    const PublicShrub& s = layers.shrubs[i];
    WorldShrub w;
    w.object = shrub_object_id(i);
    w.foot = {s.center.x(), s.center.y(), layers.ground_at(s.center.x(), s.center.y())};
    w.radius = s.radius;
    w.height = s.height;
    world.shrubs.push_back(w);
  }
  world.boundary = boundary;
  if (boundary.size() >= 3 && signed_area(world.boundary) < 0.0) {
    std::reverse(world.boundary.begin(), world.boundary.end());
  }
  return world;
}

WorldGrid far_ground(const std::vector<LidarPoint>& lidar, const SiteAnchor& anchor,
                     const PublicWorldConfig& config) {
  if (!(config.far_cell > 0.0) || !(config.far_half_size > 0.0)) {
    throw std::invalid_argument("far ground: the cell and the size must be positive");
  }
  const int n = static_cast<int>(std::ceil(2.0 * config.far_half_size / config.far_cell));
  WorldGrid w{-config.far_half_size, -config.far_half_size, config.far_cell, n, n, {}};
  std::vector<double> sum(static_cast<std::size_t>(n) * n, 0.0);
  std::vector<int> count(sum.size(), 0);
  std::size_t used = 0;
  for (const LidarPoint& p : lidar) {
    if (p.classification != 2) continue;
    const Eigen::Vector3d e =
        enu_offset(p.latitude, p.longitude, 0.0, anchor.latitude, anchor.longitude, 0.0);
    const int ix = static_cast<int>(std::floor((e.x() - w.x0) / w.cell));
    const int iy = static_cast<int>(std::floor((e.y() - w.y0) / w.cell));
    if (ix < 0 || iy < 0 || ix >= n || iy >= n) continue;
    const auto i = static_cast<std::size_t>(iy) * n + static_cast<std::size_t>(ix);
    sum[i] += p.z - anchor.ground_height;
    ++count[i];
    ++used;
  }
  if (used == 0) return {};
  w.heights.assign(sum.size(), std::numeric_limits<float>::quiet_NaN());
  for (std::size_t i = 0; i < sum.size(); ++i) {
    if (count[i] > 0) w.heights[i] = static_cast<float>(sum[i] / count[i]);
  }
  // Gaps (water, buildings, no returns) from the cells round them.
  for (int pass = 0; pass < 2 * n; ++pass) {
    bool any = false;
    std::vector<float> next = w.heights;
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) {
        const auto i = static_cast<std::size_t>(y) * n + static_cast<std::size_t>(x);
        if (!std::isnan(w.heights[i])) continue;
        double s = 0.0;
        int k = 0;
        for (const auto [dx, dy] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
          const int xx = x + dx, yy = y + dy;
          if (xx < 0 || yy < 0 || xx >= n || yy >= n) continue;
          const float v =
              w.heights[static_cast<std::size_t>(yy) * n + static_cast<std::size_t>(xx)];
          if (std::isnan(v)) continue;
          s += v;
          ++k;
        }
        if (k > 0)
          next[i] = static_cast<float>(s / k);
        else
          any = true;
      }
    }
    w.heights.swap(next);
    if (!any) break;
  }
  return w;
}

std::vector<Eigen::Vector2d> load_site_boundary(const std::filesystem::path& site_dir) {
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

void save_public_world(const std::filesystem::path& dir, const PublicWorld& world) {
  std::filesystem::create_directories(dir);
  const auto path = dir / public_file::kWorld;
  std::ofstream out(path, std::ios::binary);
  out.imbue(std::locale::classic());
  out << "{\"name\":" << json_quote(world.name)
      << ",\"frame\":\"east-north-up at the anchor, m; z 0 the ground under it\""
      << ",\"anchor\":{\"latitude\":" << num(world.anchor.latitude, 9)
      << ",\"longitude\":" << num(world.anchor.longitude, 9) << "},\"site\":";
  write_grid(out, world.site);
  if (world.far.width > 0) {
    out << ",\"world\":";
    write_grid(out, world.far);
  }
  out << ",\"buildings\":[";
  for (std::size_t i = 0; i < world.buildings.size(); ++i) {
    const auto& b = world.buildings[i];
    out << (i ? "," : "") << "{\"id\":" << json_quote(b.id)
        << ",\"object\":" << json_quote(b.object) << ",\"house\":" << (b.house ? "true" : "false") << ",\"base\":" << num(b.base, 3)
        << ",\"wall\":";
    write_points(out, b.wall);
    out << ",\"roofs\":[";
    for (std::size_t r = 0; r < b.roofs.size(); ++r) {
      if (r) out << ',';
      write_points(out, b.roofs[r]);
    }
    out << "]}";
  }
  out << "],\"trees\":[";
  for (std::size_t i = 0; i < world.trees.size(); ++i) {
    const auto& t = world.trees[i];
    out << (i ? "," : "") << "{\"object\":" << json_quote(t.object)
        << ",\"x\":" << num(t.foot.x(), 2) << ",\"y\":" << num(t.foot.y(), 2)
        << ",\"z\":" << num(t.foot.z(), 3) << ",\"height\":" << num(t.height, 2)
        << ",\"radius\":" << num(t.radius, 2) << ",\"base\":" << num(t.base, 2);
    if (t.colour) {
      out << ",\"colour\":[" << num(t.colour->x(), 3) << ',' << num(t.colour->y(), 3) << ','
          << num(t.colour->z(), 3) << ']';
    }
    out << '}';
  }
  out << "],\"walls\":[";
  for (std::size_t i = 0; i < world.walls.size(); ++i) {
    const auto& w = world.walls[i];
    out << (i ? "," : "") << "{\"object\":" << json_quote(w.object)
        << ",\"kind\":" << (w.fence ? "\"fence\"" : "\"wall\"") << ",\"a\":[" << num(w.a.x(), 2)
        << ',' << num(w.a.y(), 2) << ',' << num(w.a.z(), 3) << "],\"b\":[" << num(w.b.x(), 2)
        << ',' << num(w.b.y(), 2) << ',' << num(w.b.z(), 3) << "],\"height\":" << num(w.height, 2)
        << '}';
  }
  out << "],\"shrubs\":[";
  for (std::size_t i = 0; i < world.shrubs.size(); ++i) {
    const auto& s = world.shrubs[i];
    out << (i ? "," : "") << "{\"object\":" << json_quote(s.object)
        << ",\"x\":" << num(s.foot.x(), 2) << ",\"y\":" << num(s.foot.y(), 2)
        << ",\"z\":" << num(s.foot.z(), 3) << ",\"radius\":" << num(s.radius, 2)
        << ",\"height\":" << num(s.height, 2) << '}';
  }
  out << "],\"tree_colours\":" << json_quote(world.tree_colours) << ",\"boundary\":[";
  for (std::size_t i = 0; i < world.boundary.size(); ++i) {
    out << (i ? "," : "") << '[' << num(world.boundary[i].x(), 3) << ','
        << num(world.boundary[i].y(), 3) << ']';
  }
  out << "]}\n";
  if (!out) throw std::runtime_error("world: couldn't write " + path.string());
}

}  // namespace vg
