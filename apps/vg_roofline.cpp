// vg_roofline: structures' heights from the walks a site already has (stage
// 3.1, docs/design/structures.md).
//
//   vg_roofline <site_dir> <out_dir> --recordings DIR [--recordings DIR ...]
//               [--base cells|boundary] [--gap N] [--every-edge] [--bin M]
//               [--min-height M]
//
// Each walk's recording is replayed; in every depth frame with labels, the
// structure/sky boundary (per image column, the sky's lowest pixel at its
// topmost edge, with structure within --gap pixels under it; default 3: a
// fringe of tree or unknown pixels often lies between) gives rays from the
// camera, each moved into the site by the walk's placement. Where a ray meets
// a wall's base, it meets the wall's vertical plane: the height of the
// roofline there, above the ground layer's height at the base.
//
// The wall's base: with --base cells (the default), the first cell of the
// site's semantic map (current/semantic.asc) labeled structure along the ray,
// 1 to 30 m out; with --base boundary, the boundary's structure stretches
// (runs of boundary points on a structure edge), as polylines (--every-edge:
// the whole boundary). On the yard the boundary's structure stretches are
// mostly fences: rays to the house's roofline cross the boundary elsewhere
// (structures.md, 3.1).
//
// Writes out_dir/heights.csv (every hit: facade and s along it on a boundary
// base, the base's x and y, walk, height, distance, elevation) and
// out_dir/profile.csv (per --bin meters (default 1): squares of the map on the
// cells base, stretches along a facade on the boundary base; per walk: hits,
// median height, quartiles), and prints how well the walks agree where two or
// more saw the same place.

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <streambuf>
#include <string>
#include <variant>
#include <vector>

#include "vg_core/height_map_io.hpp"
#include "vg_core/io/session_player.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/pose_jumps.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/site.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

class NullBuffer : public std::streambuf {
 protected:
  int overflow(int c) override { return c; }
};

std::string flag(int argc, char** argv, const std::string& name, const std::string& fallback) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (argv[i] == name) return argv[i + 1];
  }
  return fallback;
}

std::vector<std::string> flags(int argc, char** argv, const std::string& name) {
  std::vector<std::string> out;
  for (int i = 1; i + 1 < argc; ++i) {
    if (argv[i] == name) out.push_back(argv[i + 1]);
  }
  return out;
}

// A facade: its base line's points in order, and each point's distance along
// it (m).
struct Facade {
  std::vector<Eigen::Vector2d> points;
  std::vector<double> s;
};

// The boundary's structure stretches, from layers/boundary/boundary.csv (a
// closed loop: a stretch running over its end continues at its start).
std::vector<Facade> read_facades(const std::filesystem::path& csv, std::size_t min_points,
                                 bool every_edge) {
  std::ifstream in(csv);
  if (!in) throw std::runtime_error("no boundary: " + csv.string() + " (vg site ground)");
  std::string line;
  std::getline(in, line);
  std::vector<std::pair<Eigen::Vector2d, bool>> loop;
  while (std::getline(in, line)) {
    std::stringstream row(line);
    std::string x, y, edge;
    std::getline(row, x, ',');
    std::getline(row, y, ',');
    std::getline(row, edge, ',');
    if (y.empty()) continue;
    loop.emplace_back(Eigen::Vector2d(std::stod(x), std::stod(y)), every_edge || edge == "structure");
  }
  std::vector<Facade> out;
  if (loop.empty()) return out;
  // Start the walk round the loop just after a non-structure point, so no
  // stretch is cut in two by the loop's start.
  std::size_t start = 0;
  for (std::size_t i = 0; i < loop.size(); ++i) {
    if (!loop[i].second) {
      start = (i + 1) % loop.size();
      break;
    }
  }
  Facade current;
  const auto finish = [&] {
    if (current.points.size() >= min_points) out.push_back(current);
    current = Facade{};
  };
  for (std::size_t k = 0; k < loop.size(); ++k) {
    const auto& [p, structure] = loop[(start + k) % loop.size()];
    if (!structure) {
      finish();
      continue;
    }
    current.s.push_back(current.points.empty()
                            ? 0.0
                            : current.s.back() + (p - current.points.back()).norm());
    current.points.push_back(p);
  }
  finish();
  return out;
}

struct Hit {
  std::size_t facade = 0;
  double s = 0.0;
  Eigen::Vector2d base;
  double z = 0.0;         // Site frame height of the roofline point.
  double distance = 0.0;  // Horizontal, camera to the base line (m).
  double elevation = 0.0;  // Of the ray, radians.
};

// The nearest crossing, in front of the camera, of the ray's horizontal
// direction with a facade's base line, at least min_distance away.
std::optional<Hit> cross(const std::vector<Facade>& facades, const Eigen::Vector3d& origin,
                         const Eigen::Vector3d& direction, double min_distance) {
  const Eigen::Vector2d o = origin.head<2>();
  const Eigen::Vector2d d = direction.head<2>();
  const double horizontal = d.norm();
  if (horizontal < 1e-6) return std::nullopt;
  const Eigen::Vector2d u = d / horizontal;
  std::optional<Hit> best;
  for (std::size_t f = 0; f < facades.size(); ++f) {
    const auto& pts = facades[f].points;
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      const Eigen::Vector2d a = pts[i];
      const Eigen::Vector2d e = pts[i + 1] - a;
      // o + t u = a + w e.
      const double den = u.x() * (-e.y()) - u.y() * (-e.x());
      if (std::abs(den) < 1e-9) continue;
      const Eigen::Vector2d r = a - o;
      const double t = (r.x() * (-e.y()) - r.y() * (-e.x())) / den;
      const double w = (u.x() * r.y() - u.y() * r.x()) / den;
      if (w < 0.0 || w > 1.0 || t < min_distance) continue;
      if (best && t >= best->distance) continue;
      Hit h;
      h.facade = f;
      h.s = facades[f].s[i] + w * e.norm();
      h.base = a + w * e;
      h.distance = t;
      h.elevation = std::atan2(direction.z(), horizontal);
      h.z = origin.z() + t * direction.z() / horizontal;
      best = h;
    }
  }
  return best;
}

// The first cell labeled structure (the site's semantic map) along the ray's
// horizontal path, from min_distance to max_distance: where it meets a wall.
std::optional<Hit> first_structure_cell(const vg::HeightMap& semantic, const Eigen::Vector3d& origin,
                                        const Eigen::Vector3d& direction, double min_distance,
                                        double max_distance) {
  const double horizontal = direction.head<2>().norm();
  if (horizontal < 1e-6 || semantic.width == 0) return std::nullopt;
  const Eigen::Vector2d u = direction.head<2>() / horizontal;
  const double step = semantic.cell_size / 2.0;
  for (double t = min_distance; t <= max_distance; t += step) {
    const Eigen::Vector2d p = origin.head<2>() + t * u;
    const int x = static_cast<int>(std::floor((p.x() - semantic.origin.x()) / semantic.cell_size));
    const int y = static_cast<int>(std::floor((p.y() - semantic.origin.y()) / semantic.cell_size));
    if (x < 0 || y < 0 || x >= semantic.width || y >= semantic.height || !semantic.has_data(x, y)) {
      continue;
    }
    if (static_cast<int>(semantic.at(x, y)) != static_cast<int>(vg::SemanticClass::Structure)) {
      continue;
    }
    Hit h;
    h.s = 0.0;
    h.base = p;
    h.distance = t;
    h.elevation = std::atan2(direction.z(), horizontal);
    h.z = origin.z() + t * direction.z() / horizontal;
    return h;
  }
  return std::nullopt;
}

std::optional<double> height_at(const vg::HeightMap& map, const Eigen::Vector2d& p) {
  if (map.width == 0 || map.cell_size <= 0.0) return std::nullopt;
  // The nearest cell with data within a meter (a boundary point is pushed out
  // to the edge, where the ground may stop).
  const int cx = static_cast<int>(std::floor((p.x() - map.origin.x()) / map.cell_size));
  const int cy = static_cast<int>(std::floor((p.y() - map.origin.y()) / map.cell_size));
  const int reach = static_cast<int>(std::ceil(1.0 / map.cell_size));
  std::optional<double> best;
  int best_d = 0;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const int x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= map.width || y >= map.height || !map.has_data(x, y)) continue;
      const int d = dx * dx + dy * dy;
      if (!best || d < best_d) {
        best = map.at(x, y);
        best_d = d;
      }
    }
  }
  return best;
}

double quantile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  const double i = q * static_cast<double>(v.size() - 1);
  const auto lo = static_cast<std::size_t>(std::floor(i));
  const auto hi = std::min(v.size() - 1, lo + 1);
  return v[lo] + (i - static_cast<double>(lo)) * (v[hi] - v[lo]);
}

std::string manifest_session(const std::filesystem::path& package) {
  std::ifstream in(package / vg::package_file::kManifest);
  std::stringstream text;
  text << in.rdbuf();
  const std::string s = text.str();
  const std::string key = "\"session\": \"";
  const auto at = s.find(key);
  if (at == std::string::npos) return "";
  const auto end = s.find('"', at + key.size());
  return s.substr(at + key.size(), end - at - key.size());
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::cerr << "usage: vg_roofline <site_dir> <out_dir> --recordings DIR [...] [--bin M] "
                   "[--min-height M]\n";
      return 2;
    }
    const std::filesystem::path site_dir = argv[1];
    const std::filesystem::path out = argv[2];
    const auto recording_dirs = flags(argc, argv, "--recordings");
    // Bins: m along a facade, or the side of a square of the map.
    const double bin = std::stod(flag(argc, argv, "--bin", "1"));
    // Hits lower than this over the ground aren't rooflines (a bed, a chair).
    const double min_height = std::stod(flag(argc, argv, "--min-height", "0.5"));
    // Every Nth image column.
    const int stride = 2;

    const vg::Site site(site_dir);
    // --every-edge: the whole boundary as one facade (a check: where rooflines are).
    bool every_edge = false;
    for (int i = 1; i < argc; ++i) every_edge = every_edge || std::string(argv[i]) == "--every-edge";
    // --gap N: structure within N pixels under the sky's edge counts (a tree's
    // or an unknown pixel's fringe between them).
    const int gap = std::stoi(flag(argc, argv, "--gap", "3"));
    // --base cells: a ray meets a wall at the first structure cell of the
    // site's semantic map along it, instead of at a boundary stretch.
    const bool base_on_cells = flag(argc, argv, "--base", "cells") == "cells";
    vg::HeightMap semantic;
    if (base_on_cells) semantic = vg::load_height_map(site_dir / "current" / "semantic.asc");
    const auto facades =
        read_facades(site_dir / "layers" / "boundary" / "boundary.csv", 4, every_edge);
    vg::HeightMap ground;
    const auto ground_file = site_dir / "layers" / "ground" / "ground.asc";
    if (std::filesystem::is_regular_file(ground_file)) ground = vg::load_height_map(ground_file);
    std::cout << facades.size() << " facades (boundary structure stretches):";
    for (const auto& f : facades) std::cout << ' ' << std::fixed << std::setprecision(1) << f.s.back() << " m";
    std::cout << std::defaultfloat << std::endl;

    std::filesystem::create_directories(out);
    std::ofstream heights_csv(out / "heights.csv");
    heights_csv << "facade,s_m,x,y,walk,height_m,distance_m,elevation_deg\n";
    // (facade, bin) -> walk -> heights.
    // Keyed (facade, bin along it) on a boundary base; (x bin, y bin) of the
    // base on the semantic map's cells.
    std::map<std::pair<long, long>, std::map<std::string, std::vector<double>>> bins;

    for (const vg::SiteVisit& visit : site.visits()) {
      const auto package = site.package_dir(visit);
      const std::string session = manifest_session(package);
      std::optional<std::filesystem::path> file;
      for (const auto& d : recording_dirs) {
        const auto f = std::filesystem::path(d) / session;
        if (!session.empty() && std::filesystem::is_regular_file(f)) file = f;
      }
      const std::string walk = package.filename().string();
      if (!file) {
        std::cout << walk << ": recording " << session << " not found, skipped" << std::endl;
        continue;
      }
      Eigen::Isometry3d site_from_world = Eigen::Isometry3d::Identity();
      site_from_world.linear() =
          Eigen::AngleAxisd(visit.site_from_map.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      site_from_world.translation() = visit.site_from_map.translation;

      vg::io::SessionReader reader(*file);
      vg::PoseJumpFilter jumps;
      std::optional<vg::PoseStamped> pose;
      Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
      std::size_t frames = 0, labeled = 0, boundary_pixels = 0, hits = 0;
      std::size_t with_sky = 0, with_structure = 0, with_both = 0;
      std::size_t under_sky[8] = {};  // What's right under the sky's edge, by class.
      int width = 0, height = 0;
      vg::io::PlaybackOptions playback;
      playback.rate = 0.0;
      vg::io::play(
          reader,
          [&](const vg::io::SessionMessage& m) {
            if (const auto* p = std::get_if<vg::PoseStamped>(&m)) {
              pose = jumps.correct(*p);
            } else if (const auto* tf = std::get_if<vg::io::StaticTransforms>(&m)) {
              for (const auto& t : tf->transforms) {
                if (t.parent_frame == "body" && t.child_frame.rfind("cam/", 0) == 0) {
                  body_from_camera = t.parent_from_child;
                }
              }
            } else if (const auto* depth = std::get_if<vg::io::DepthImage>(&m)) {
              ++frames;
              const vg::DepthFrame& f = depth->frame;
              if (!pose || f.labels.empty()) return true;
              ++labeled;
              width = f.intrinsics.width;
              height = f.intrinsics.height;
              {
                bool s1 = false, s2 = false;
                for (const auto l : f.labels) {
                  s1 = s1 || l == static_cast<std::uint8_t>(vg::SemanticClass::Sky);
                  s2 = s2 || l == static_cast<std::uint8_t>(vg::SemanticClass::Structure);
                }
                with_sky += s1;
                with_structure += s2;
                with_both += s1 && s2;
              }
              const Eigen::Isometry3d site_from_camera =
                  site_from_world * pose->world_from_frame * body_from_camera;
              const auto& k = f.intrinsics;
              const auto sky = static_cast<std::uint8_t>(vg::SemanticClass::Sky);
              const auto structure = static_cast<std::uint8_t>(vg::SemanticClass::Structure);
              for (int u = 0; u < k.width; u += stride) {
                for (int v = 1; v < k.height; ++v) {
                  // The topmost edge of the sky in this column: what's under it.
                  if (f.labels[f.index(u, v - 1)] != sky || f.labels[f.index(u, v)] == sky) {
                    continue;
                  }
                  ++under_sky[std::min<std::uint8_t>(f.labels[f.index(u, v)], 7)];
                  bool found = false;
                  for (int g = 0; g <= gap && v + g < k.height; ++g) {
                    found = found || f.labels[f.index(u, v + g)] == structure;
                  }
                  if (!found) break;
                  ++boundary_pixels;
                  const Eigen::Vector3d ray_camera((u + 0.5 - k.cx) / k.fx,
                                                   (v - k.cy) / k.fy, 1.0);
                  const Eigen::Vector3d origin = site_from_camera.translation();
                  const Eigen::Vector3d direction = site_from_camera.linear() * ray_camera;
                  const auto hit = base_on_cells
                                       ? first_structure_cell(semantic, origin, direction, 1.0, 30.0)
                                       : cross(facades, origin, direction, 1.0);
                  if (hit) {
                    const auto base = height_at(ground, hit->base);
                    const double h = hit->z - base.value_or(0.0);
                    if (base && h >= min_height) {
                      ++hits;
                      heights_csv << hit->facade << ',' << hit->s << ',' << hit->base.x() << ','
                                  << hit->base.y() << ',' << walk << ',' << h << ','
                                  << hit->distance << ',' << hit->elevation * 180.0 / kPi << '\n';
                      const std::pair<long, long> key =
                          base_on_cells
                              ? std::pair<long, long>{static_cast<long>(std::floor(hit->base.x() / bin)),
                                                      static_cast<long>(std::floor(hit->base.y() / bin))}
                              : std::pair<long, long>{static_cast<long>(hit->facade),
                                                      static_cast<long>(std::floor(hit->s / bin))};
                      bins[key][walk]
                          .push_back(h);
                    }
                  }
                  break;
                }
              }
            }
            return true;
          },
          playback);
      std::cout << walk << ": " << frames << " depth frames (" << width << "x" << height
                << "), " << labeled << " labeled; with sky " << with_sky << ", structure "
                << with_structure << ", both " << with_both << "; "
                << boundary_pixels << " structure/sky pixels, " << hits << " on a facade"
                << "; under the sky's edge: ground " << under_sky[1] << ", plant "
                << under_sky[2] << ", tree " << under_sky[3] << ", structure " << under_sky[4]
                << ", unknown " << under_sky[0] << ", other " << under_sky[6] + under_sky[7]
                << std::endl;
    }

    std::ofstream profile(out / "profile.csv");
    profile << (base_on_cells ? "x_from_m,y_from_m," : "facade,s_from_m,")
            << "walk,hits,median_m,q25_m,q75_m\n";
    std::vector<double> disagreements;
    std::size_t shared = 0;
    for (const auto& [key, walks] : bins) {
      std::vector<double> medians;
      for (const auto& [walk, h] : walks) {
        const double med = quantile(h, 0.5);
        profile << (base_on_cells ? static_cast<double>(key.first) * bin
                                  : static_cast<double>(key.first))
                << ',' << static_cast<double>(key.second) * bin << ','
                << walk << ',' << h.size() << ',' << med << ',' << quantile(h, 0.25) << ','
                << quantile(h, 0.75) << '\n';
        if (h.size() >= 5) medians.push_back(med);
      }
      if (medians.size() >= 2) {
        ++shared;
        disagreements.push_back(*std::max_element(medians.begin(), medians.end()) -
                                *std::min_element(medians.begin(), medians.end()));
      }
    }
    std::cout << bins.size() << (base_on_cells ? " squares of " : " stretches of ") << bin
              << " m with hits; " << shared
              << " seen by two walks or more (5 hits each)";
    if (!disagreements.empty()) {
      std::cout << ": walks' medians differ by " << quantile(disagreements, 0.5)
                << " m (median), " << quantile(disagreements, 0.9) << " m (90%)";
    }
    std::cout << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_roofline: " << e.what() << "\n";
    return 1;
  }
}
