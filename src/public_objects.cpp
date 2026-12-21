// A seeded site's objects: their ids, the ones the user took out, and the
// walls, fences and shrubs found in the lidar's low returns (experiment 22).

#include "vg_core/public_objects.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>

#include "vg_core/json.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

double percentile_of(std::vector<double> v, double pct) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const double r = pct / 100.0 * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(r));
  const auto hi = std::min(v.size() - 1, lo + 1);
  return v[lo] + (v[hi] - v[lo]) * (r - static_cast<double>(lo));
}

// The number after prefix in id ("tree/3" -> 3), or 0.
std::size_t number_after(const std::string& id, const std::string& prefix) {
  if (id.rfind(prefix, 0) != 0 || id.size() == prefix.size()) return 0;
  std::size_t n = 0;
  for (std::size_t i = prefix.size(); i < id.size(); ++i) {
    if (id[i] < '0' || id[i] > '9' || n > 100000000) return 0;
    n = n * 10 + static_cast<std::size_t>(id[i] - '0');
  }
  return n;
}

// The line through points: (center, unit direction), by their principal axis.
std::pair<Eigen::Vector2d, Eigen::Vector2d> fit_line(const std::vector<Eigen::Vector2d>& pts) {
  Eigen::Vector2d c = Eigen::Vector2d::Zero();
  for (const auto& p : pts) c += p;
  c /= static_cast<double>(pts.size());
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto& p : pts) cov += (p - c) * (p - c).transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
  return {c, eig.eigenvectors().col(1).normalized()};
}

// The lots' main directions, degrees mod 90: peaks of the buildings' edges'
// directions, weighted by length, smoothed over about 5 degrees. Empty
// without buildings.
std::vector<int> lot_directions(const std::vector<std::vector<Eigen::Vector2d>>& outlines) {
  std::vector<double> hist(90, 0.0);
  for (const auto& r : outlines) {
    for (std::size_t k = 0; k < r.size(); ++k) {
      const Eigen::Vector2d d = r[(k + 1) % r.size()] - r[k];
      double deg = std::fmod(std::atan2(d.y(), d.x()) * 180.0 / kPi, 90.0);
      if (deg < 0.0) deg += 90.0;
      hist[static_cast<std::size_t>(deg) % 90] += d.norm();
    }
  }
  std::vector<double> sm(90, 0.0);
  for (int i = 0; i < 90; ++i) {
    for (int k = -6; k <= 6; ++k) sm[i] += hist[(i + k + 90) % 90] * std::exp(-k * k / 8.0);
  }
  const double top = *std::max_element(sm.begin(), sm.end());
  std::vector<int> peaks;
  if (top <= 0.0) return peaks;
  for (int i = 0; i < 90; ++i) {
    if (sm[i] >= sm[(i + 89) % 90] && sm[i] >= sm[(i + 1) % 90] && sm[i] >= 0.3 * top) {
      peaks.push_back(i);
    }
  }
  return peaks;
}

}  // namespace

std::string building_object_id(const PublicBuilding& b) { return "building/" + b.id; }
std::string tree_object_id(std::size_t index) { return "tree/" + std::to_string(index + 1); }
std::string wall_object_id(std::size_t index) { return "wall/" + std::to_string(index + 1); }
std::string shrub_object_id(std::size_t index) { return "shrub/" + std::to_string(index + 1); }

std::vector<std::string> load_removed_objects(const std::filesystem::path& site_dir) {
  const auto path = site_dir / objects_file::kDir / objects_file::kRemoved;
  std::vector<std::string> ids;
  if (!std::filesystem::is_regular_file(path)) return ids;
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("objects: cannot open " + path.string());
  std::ostringstream text;
  text << in.rdbuf();
  const JsonValue doc = JsonValue::parse(text.str());
  const JsonValue* list = doc.find("removed");
  if (!list || !list->is_array()) {
    throw std::runtime_error("objects: " + path.string() + " has no \"removed\" list");
  }
  for (const JsonValue& v : list->as_array()) {
    if (v.is_string()) ids.push_back(v.as_string());
  }
  return ids;
}

void save_removed_objects(const std::filesystem::path& site_dir, std::vector<std::string> ids) {
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  const auto dir = site_dir / objects_file::kDir;
  std::filesystem::create_directories(dir);
  const auto path = dir / objects_file::kRemoved;
  const auto tmp = dir / (std::string(objects_file::kRemoved) + ".tmp");
  {
    std::ofstream out(tmp, std::ios::binary);
    if (!out) throw std::runtime_error("objects: cannot write " + tmp.string());
    out << "{\n  \"format\": \"vg-removed-objects/1\",\n  \"removed\": [";
    for (std::size_t i = 0; i < ids.size(); ++i) {
      out << (i ? ",\n    " : "\n    ") << json_quote(ids[i]);
    }
    out << (ids.empty() ? "]\n}\n" : "\n  ]\n}\n");
    if (!out) throw std::runtime_error("objects: cannot write " + tmp.string());
  }
  std::filesystem::rename(tmp, path);
}

void set_removed_objects(const std::filesystem::path& site_dir,
                         const std::vector<std::string>& ids, std::ostream& log) {
  if (!load_site_anchor(site_dir)) {
    throw std::runtime_error("objects: " + site_dir.string() + " wasn't seeded from public data");
  }
  save_removed_objects(site_dir, ids);
  // The sun as it was made, less the objects.
  PublicSunConfig sun;
  const auto info = site_dir / "layers" / "sun" / "layer.json";
  if (std::ifstream in{info, std::ios::binary}) {
    std::ostringstream text;
    text << in.rdbuf();
    const JsonValue doc = JsonValue::parse(text.str());
    sun.year = static_cast<int>(doc.number_or("year", sun.year));
    sun.time_step = doc.number_or("time_step_s", sun.time_step);
    sun.sample_radius = doc.number_or("sample_radius_m", sun.sample_radius);
    sun.sample_height = doc.number_or("sample_height_m", sun.sample_height);
  }
  log << "objects: " << ids.size() << " taken out; the sun again" << std::endl;
  make_public_sun_layer(site_dir, sun, log);
}

std::size_t remove_objects(PublicLayers& layers, const std::vector<std::string>& ids) {
  const std::set<std::string> gone(ids.begin(), ids.end());
  std::size_t removed = 0;

  const auto before = layers.buildings.size();
  layers.buildings.erase(std::remove_if(layers.buildings.begin(), layers.buildings.end(),
                                        [&](const PublicBuilding& b) {
                                          return gone.count(building_object_id(b)) > 0;
                                        }),
                         layers.buildings.end());
  removed += before - layers.buildings.size();

  // Trees: their crowns' cells leave the canopy; the rest are renumbered.
  std::vector<char> tree_gone(layers.trees.size(), 0);
  std::vector<char> wall_gone(layers.walls.size(), 0);
  std::vector<char> shrub_gone(layers.shrubs.size(), 0);
  for (const auto& id : gone) {
    if (const auto n = number_after(id, "tree/"); n >= 1 && n <= tree_gone.size()) {
      tree_gone[n - 1] = 1;
    } else if (const auto w = number_after(id, "wall/"); w >= 1 && w <= wall_gone.size()) {
      wall_gone[w - 1] = 1;
    } else if (const auto s = number_after(id, "shrub/"); s >= 1 && s <= shrub_gone.size()) {
      shrub_gone[s - 1] = 1;
    }
  }
  // Sites seeded before the crowns grid: the canopy within a removed tree's radius of its
  // top goes instead.
  if (layers.crowns.width == 0) {
    HeightMap& top = layers.canopy_top;
    for (std::size_t i = 0; i < layers.trees.size(); ++i) {
      if (!tree_gone[i] || top.width == 0) continue;
      const PublicTree& t = layers.trees[i];
      for (int y = 0; y < top.height; ++y) {
        for (int x = 0; x < top.width; ++x) {
          const Eigen::Vector2d c =
              top.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * top.cell_size;
          if ((c - t.top).norm() > t.radius) continue;
          const auto k = static_cast<std::size_t>(y) * top.width + x;
          for (HeightMap* m : {&layers.canopy_top, &layers.canopy_base, &layers.canopy_through}) {
            if (k < m->heights.size()) m->heights[k] = kNaNf;
          }
        }
      }
    }
  }
  std::vector<float> renumber(layers.trees.size() + 1, 0.0f);
  std::vector<PublicTree> kept;
  for (std::size_t i = 0; i < layers.trees.size(); ++i) {
    if (tree_gone[i]) {
      renumber[i + 1] = kNaNf;
      ++removed;
      continue;
    }
    kept.push_back(layers.trees[i]);
    renumber[i + 1] = static_cast<float>(kept.size());
  }
  layers.trees = std::move(kept);
  if (layers.crowns.width > 0) {
    for (std::size_t c = 0; c < layers.crowns.heights.size(); ++c) {
      const float v = layers.crowns.heights[c];
      if (std::isnan(v) || v < 1.0f) continue;
      const auto k = static_cast<std::size_t>(v);
      if (k >= renumber.size()) continue;
      if (std::isnan(renumber[k])) {
        layers.crowns.heights[c] = kNaNf;
        for (HeightMap* m : {&layers.canopy_top, &layers.canopy_base, &layers.canopy_through}) {
          if (c < m->heights.size()) m->heights[c] = kNaNf;
        }
      } else {
        layers.crowns.heights[c] = renumber[k];
      }
    }
  }
  auto drop = [&removed](auto& v, const std::vector<char>& out) {
    std::size_t k = 0;
    for (std::size_t i = 0; i < v.size(); ++i) {
      if (out[i]) {
        ++removed;
      } else {
        v[k++] = v[i];
      }
    }
    v.resize(k);
  };
  drop(layers.walls, wall_gone);
  drop(layers.shrubs, shrub_gone);
  return removed;
}

LowObjects find_low_objects(const std::vector<LowReturn>& returns, double half,
                            const HeightMap& canopy_top,
                            const std::vector<std::vector<Eigen::Vector2d>>& outlines,
                            const PublicSeedConfig& config) {
  LowObjects out;
  const double cell = config.low_cell;
  const int w = std::max(1, static_cast<int>(std::lround(2.0 * half / cell)));
  const auto n = static_cast<std::size_t>(w) * static_cast<std::size_t>(w);
  auto cell_of = [&](const Eigen::Vector2d& p) -> long {
    const int i = static_cast<int>(std::floor((p.x() + half) / cell));
    const int j = static_cast<int>(std::floor((p.y() + half) / cell));
    if (i < 0 || j < 0 || i >= w || j >= w) return -1;
    return static_cast<long>(j) * w + i;
  };
  auto centre = [&](std::size_t k) {
    return Eigen::Vector2d(-half + (static_cast<double>(k % static_cast<std::size_t>(w)) + 0.5) * cell,
                           -half + (static_cast<double>(k / static_cast<std::size_t>(w)) + 0.5) * cell);
  };

  // Low returns per cell, and all returns under 3 m.
  std::vector<int> lows(n, 0), unders(n, 0);
  std::vector<std::vector<std::size_t>> in_cell(n);
  for (std::size_t r = 0; r < returns.size(); ++r) {
    const LowReturn& lr = returns[r];
    if (lr.above > 3.0) continue;
    const long c = cell_of(lr.xy);
    if (c < 0) continue;
    const auto k = static_cast<std::size_t>(c);
    ++unders[k];
    if (!lr.ground && lr.above > config.low_bottom && lr.above <= config.low_top) {
      ++lows[k];
      in_cell[k].push_back(r);
    }
  }
  auto under_crown = [&](const Eigen::Vector2d& p) {
    const HeightMap& m = canopy_top;
    if (m.width == 0) return false;
    const int cx = static_cast<int>(std::floor((p.x() - m.origin.x()) / m.cell_size));
    const int cy = static_cast<int>(std::floor((p.y() - m.origin.y()) / m.cell_size));
    if (cx < 0 || cy < 0 || cx >= m.width || cy >= m.height) return false;
    return !std::isnan(m.at(cx, cy));
  };
  std::vector<std::size_t> cells;  // Occupied, for lines.
  std::vector<long> at(n, -1);
  std::vector<char> two(n, 0);  // At least 2 low returns: for shrubs.
  for (std::size_t k = 0; k < n; ++k) {
    if (lows[k] == 0) continue;
    const bool share = lows[k] >= config.low_share * std::max(unders[k], 1);
    if (!share) continue;
    two[k] = lows[k] >= 2 ? 1 : 0;
    if (lows[k] < (under_crown(centre(k)) ? 2 : 1)) continue;
    at[k] = static_cast<long>(cells.size());
    cells.push_back(k);
  }
  std::vector<Eigen::Vector2d> pts(cells.size());
  for (std::size_t i = 0; i < cells.size(); ++i) pts[i] = centre(cells[i]);
  std::vector<char> free(cells.size(), 1);

  // Pieces of lines: from each free cell in turn (a shuffled order, seeded),
  // the longest run along a line through it and a cell 1.5-5 m off.
  struct Piece {
    Eigen::Vector2d a, b;
    std::vector<std::size_t> cells;  // Indices into cells.
  };
  std::vector<Piece> pieces;
  std::vector<std::size_t> order(cells.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::mt19937 rng(config.seed);
  std::shuffle(order.begin(), order.end(), rng);
  const int R = static_cast<int>(std::lround(20.0 / cell));
  const double fill = config.wall_fill / cell;  // Cells a metre.
  std::vector<std::size_t> win;
  std::vector<Eigen::Vector2d> rel;
  std::vector<double> along_on;
  for (const std::size_t seed : order) {
    if (!free[seed]) continue;
    const int i0 = static_cast<int>(cells[seed] % static_cast<std::size_t>(w));
    const int j0 = static_cast<int>(cells[seed] / static_cast<std::size_t>(w));
    win.clear();
    rel.clear();
    for (int j = std::max(0, j0 - R); j <= std::min(w - 1, j0 + R); ++j) {
      for (int i = std::max(0, i0 - R); i <= std::min(w - 1, i0 + R); ++i) {
        const long a = at[static_cast<std::size_t>(j) * w + i];
        if (a < 0 || !free[static_cast<std::size_t>(a)]) continue;
        win.push_back(static_cast<std::size_t>(a));
        rel.push_back(pts[static_cast<std::size_t>(a)] - pts[seed]);
      }
    }
    std::vector<Eigen::Vector2d> cand;
    for (const auto& d : rel) {
      const double dist = d.norm();
      if (dist >= 1.5 && dist <= 5.0) cand.push_back(d);
    }
    if (cand.size() < 3) continue;
    double best_len = 0.0, best_a0 = 0.0, best_a1 = 0.0;
    Eigen::Vector2d best_u = Eigen::Vector2d::Zero();
    for (const auto& d : cand) {
      const Eigen::Vector2d u = d.normalized();
      const Eigen::Vector2d nrm(-u.y(), u.x());
      along_on.clear();
      for (const auto& q : rel) {
        if (std::abs(q.dot(nrm)) <= 0.36) along_on.push_back(q.dot(u));
      }
      std::sort(along_on.begin(), along_on.end());
      auto k0 = static_cast<std::size_t>(
          std::lower_bound(along_on.begin(), along_on.end(), 0.0) - along_on.begin());
      if (k0 >= along_on.size()) continue;
      std::size_t lo = k0, hi = k0;
      while (lo > 0 && along_on[lo] - along_on[lo - 1] <= config.wall_gap) --lo;
      while (hi + 1 < along_on.size() && along_on[hi + 1] - along_on[hi] <= config.wall_gap) ++hi;
      const double a0 = along_on[lo], a1 = along_on[hi];
      const double length = a1 - a0 + cell;
      const auto count = static_cast<double>(hi - lo + 1);
      if (length < config.wall_piece || count / length < fill) continue;
      double side = 0.0;
      for (const auto& q : rel) {
        const double off = std::abs(q.dot(nrm)), al = q.dot(u);
        if (off >= 0.75 && off <= 1.5 && al >= a0 && al <= a1) side += 1.0;
      }
      if (side > config.wall_side * count) continue;
      if (length > best_len) {
        best_len = length;
        best_u = u;
        best_a0 = a0;
        best_a1 = a1;
      }
    }
    if (best_len <= 0.0) continue;
    const Eigen::Vector2d nrm(-best_u.y(), best_u.x());
    Piece piece;
    std::vector<Eigen::Vector2d> taken;
    for (std::size_t k = 0; k < win.size(); ++k) {
      const double off = std::abs(rel[k].dot(nrm)), al = rel[k].dot(best_u);
      if (off <= 0.6 && al >= best_a0 - 0.3 && al <= best_a1 + 0.3) {
        piece.cells.push_back(win[k]);
        taken.push_back(pts[win[k]]);
        free[win[k]] = 0;
      }
    }
    const auto [c, u] = fit_line(taken);
    double t0 = 0.0, t1 = 0.0;
    for (const auto& q : taken) {
      t0 = std::min(t0, (q - c).dot(u));
      t1 = std::max(t1, (q - c).dot(u));
    }
    piece.a = c + u * t0;
    piece.b = c + u * t1;
    pieces.push_back(std::move(piece));
  }

  // Pieces of one line joined: nearly parallel, in line, ends near.
  const double cos10 = std::cos(10.0 * kPi / 180.0);
  for (bool joined = true; joined;) {
    joined = false;
    for (std::size_t x = 0; x < pieces.size() && !joined; ++x) {
      for (std::size_t y = x + 1; y < pieces.size() && !joined; ++y) {
        const Piece& p = pieces[x];
        const Piece& q = pieces[y];
        if ((p.b - p.a).norm() <= 0.0 || (q.b - q.a).norm() <= 0.0) continue;
        const Eigen::Vector2d up = (p.b - p.a).normalized(), uq = (q.b - q.a).normalized();
        if (std::abs(up.dot(uq)) < cos10) continue;
        const Eigen::Vector2d np(-up.y(), up.x());
        if (std::max(std::abs((q.a - p.a).dot(np)), std::abs((q.b - p.a).dot(np))) > 0.6) continue;
        const double pa = 0.0, pb = (p.b - p.a).dot(up);
        const double qa = std::min((q.a - p.a).dot(up), (q.b - p.a).dot(up));
        const double qb = std::max((q.a - p.a).dot(up), (q.b - p.a).dot(up));
        if (qa - std::max(pa, pb) > config.wall_join || std::min(pa, pb) - qb > config.wall_join) {
          continue;
        }
        Piece m;
        m.cells = p.cells;
        m.cells.insert(m.cells.end(), q.cells.begin(), q.cells.end());
        std::vector<Eigen::Vector2d> all;
        for (const auto k : m.cells) all.push_back(pts[k]);
        const auto [c, u] = fit_line(all);
        double t0 = 0.0, t1 = 0.0;
        for (const auto& v : all) {
          t0 = std::min(t0, (v - c).dot(u));
          t1 = std::max(t1, (v - c).dot(u));
        }
        m.a = c + u * t0;
        m.b = c + u * t1;
        pieces[x] = std::move(m);
        pieces.erase(pieces.begin() + static_cast<long>(y));
        joined = true;
      }
    }
  }

  // Kept: long enough, and running with the lots.
  const std::vector<int> lots = lot_directions(outlines);
  auto aligned = [&](const Eigen::Vector2d& d) {
    if (lots.empty()) return true;
    double deg = std::fmod(std::atan2(d.y(), d.x()) * 180.0 / kPi, 90.0);
    if (deg < 0.0) deg += 90.0;
    for (const int q : lots) {
      const double off = std::abs(deg - q);
      if (std::min(off, 90.0 - off) <= config.wall_align_deg) return true;
    }
    return false;
  };
  for (const Piece& p : pieces) {
    if ((p.b - p.a).norm() < config.wall_min_length || !aligned(p.b - p.a)) continue;
    std::vector<double> above;
    int first = 0;
    for (const auto k : p.cells) {
      for (const auto r : in_cell[cells[k]]) {
        above.push_back(returns[r].above);
        first += returns[r].first_of_many ? 1 : 0;
      }
    }
    if (above.empty()) continue;
    PublicWall wall;
    wall.a = p.a;
    wall.b = p.b;
    wall.height = percentile_of(above, 95.0);
    wall.returns = static_cast<int>(above.size());
    wall.first_share = static_cast<double>(first) / static_cast<double>(above.size());
    wall.fence = wall.first_share >= config.fence_first_share;
    out.walls.push_back(wall);
  }

  // Shrubs: what's left with 2 low returns a cell, 8-connected.
  std::vector<char> left(n, 0), seen(n, 0);
  for (std::size_t i = 0; i < cells.size(); ++i) {
    if (free[i] && two[cells[i]]) left[cells[i]] = 1;
  }
  std::vector<std::size_t> stack, comp;
  for (std::size_t k0 = 0; k0 < n; ++k0) {
    if (!left[k0] || seen[k0]) continue;
    stack.assign(1, k0);
    comp.clear();
    seen[k0] = 1;
    while (!stack.empty()) {
      const std::size_t k = stack.back();
      stack.pop_back();
      comp.push_back(k);
      const int i = static_cast<int>(k % static_cast<std::size_t>(w));
      const int j = static_cast<int>(k / static_cast<std::size_t>(w));
      for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          const int ni = i + di, nj = j + dj;
          if (ni < 0 || nj < 0 || ni >= w || nj >= w) continue;
          const auto m = static_cast<std::size_t>(nj) * w + ni;
          if (left[m] && !seen[m]) {
            seen[m] = 1;
            stack.push_back(m);
          }
        }
      }
    }
    const double area = static_cast<double>(comp.size()) * cell * cell;
    if (area < config.shrub_min_area || area > config.shrub_max_area) continue;
    std::vector<double> above;
    Eigen::Vector2d c = Eigen::Vector2d::Zero();
    for (const auto k : comp) {
      c += centre(k);
      for (const auto r : in_cell[k]) above.push_back(returns[r].above);
    }
    const double height = percentile_of(above, 95.0);
    if (height < config.shrub_min_height) continue;
    PublicShrub shrub;
    shrub.center = c / static_cast<double>(comp.size());
    shrub.area = area;
    shrub.radius = std::sqrt(area / kPi);
    shrub.height = height;
    out.shrubs.push_back(shrub);
  }
  return out;
}

}  // namespace vg
