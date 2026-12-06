// vg_skyline: the skyline from the walks a site already has (stage 4.2, docs/design/sun.md).
//
//   vg_skyline <site_dir> <out_dir> --recordings DIR [--recordings DIR ...]
//              [--every S] [--stride N] [--bin DEG] [--year Y]
//
// Each walk's recording is replayed; in every labeled depth frame (one each
// --every seconds, default 0.25), along every --stride'th line of the image
// running up the world (columns or rows, whichever is nearer upright), the
// sky's lowest edge: from the frame's upper edge, where the sky stops (as
// 3.1's rooflines; sky not reaching the upper edge is a gap in a canopy or a
// mislabel, so it isn't used). That's a ray from the camera, moved into the
// site by the walk's placement, at the skyline's elevation in that direction
// from there (the sky running off the frame's lower edge says nothing: no
// ray).
//
// Each ray is tested against what the sun layer already has shading the site
// (Site::occluders(): the surface, the structures' walls, the canopy): cast a
// little under the edge, is it blocked? If so, the edge is mapped; if not,
// what's under the edge is missing from the site's model: beyond what's
// mapped (the skyline proper), or a canopy or roof the walks never saw.
//
// Then, printed and written to out_dir:
//   rays.csv      every ray: walk, t, origin, azimuth and elevation (degrees,
//                 clockwise from true north; over level), the class under the
//                 edge, whether depth reached it, and whether it's mapped
//                 (edges more than 3 degrees under level are then left out:
//                 mislabels);
//   placed.csv    unmapped rays crossed by three or more rays from spots 2 m
//                 apart, at consistent heights, with a null (the same with
//                 the elevations shuffled) printed beside it;
//   spots.csv     per 1.5 m spot, walk and --bin degrees of azimuth (default
//                 5): the lowest unmapped edge seen there (a frame's edge
//                 under a tree is often a gap in the canopy);
//   horizon.csv   per direction: rays, walks, spots, and the median spot's
//                 lowest edge (the horizon);
//   months.csv    on each month's middle day, at the site: hours of sun, how
//                 many under that horizon, and how many in directions without
//                 one.
// Coverage (how much of the circle the walks saw) and agreement (rays in the
// same direction from spots within 1 m, between walks and within one) are
// printed. Results on the yard: docs/design/sun.md, 4.2.

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

#include "vg_core/boundary.hpp"
#include "vg_core/io/session_player.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/pose_jumps.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/site.hpp"
#include "vg_core/solar.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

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

double quantile(std::vector<double> v, double q) {
  if (v.empty()) return std::nan("");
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

// UTC seconds of a date's midnight (proleptic Gregorian).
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

std::vector<Eigen::Vector2d> read_boundary(const std::filesystem::path& csv) {
  std::vector<Eigen::Vector2d> loop;
  std::ifstream in(csv);
  std::string line;
  std::getline(in, line);
  while (std::getline(in, line)) {
    std::stringstream row(line);
    std::string x, y;
    std::getline(row, x, ',');
    std::getline(row, y, ',');
    if (!y.empty()) loop.emplace_back(std::stod(x), std::stod(y));
  }
  return loop;
}

bool inside(const std::vector<Eigen::Vector2d>& loop, const Eigen::Vector2d& p) {
  bool in = false;
  for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
    const auto& a = loop[i];
    const auto& b = loop[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      in = !in;
    }
  }
  return in;
}

struct Ray {
  int walk = 0;
  double t = 0.0;
  Eigen::Vector3d origin;
  Eigen::Vector3d direction;  // Site frame, unit.
  double azimuth = 0.0;       // Degrees clockwise from true north.
  double elevation = 0.0;     // Degrees over level.
  int under = 0;              // Class of the pixel under the edge.
  bool near = false;          // Depth reached what's under the edge.
  bool mapped = false;        // The site's occluders block just under it.
};

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      std::cerr << "usage: vg_skyline <site_dir> <out_dir> --recordings DIR [...] [--every S] "
                   "[--stride N] [--bin DEG] [--year Y]\n";
      return 2;
    }
    const std::filesystem::path site_dir = argv[1];
    const std::filesystem::path out = argv[2];
    const auto recording_dirs = flags(argc, argv, "--recordings");
    const double every = std::stod(flag(argc, argv, "--every", "0.25"));
    const int stride = std::stoi(flag(argc, argv, "--stride", "4"));
    const double bin = std::stod(flag(argc, argv, "--bin", "5"));
    const int year = std::stoi(flag(argc, argv, "--year", "2026"));
    const int bins = static_cast<int>(std::lround(360.0 / bin));
    // How far under the edge the mapped test looks (degrees), and how near
    // a depth reading must be for depth to have reached it (m).
    const double under_edge = 1.5;
    const double depth_reach = 3.5;

    const vg::Site site(site_dir);
    const auto geo = vg::site_geo_reference(site_dir, site.visits());
    if (!geo) throw std::runtime_error("no walk of the site has GPS: no true north");
    std::cout << "site: " << site.visits().size() << " visits; north "
              << std::setprecision(3) << geo->heading_sigma / kDeg << " deg (1 sigma)"
              << std::endl;
    const vg::OccluderRays occluders = site.occluders();
    const auto boundary =
        read_boundary(site_dir / vg::boundary_layer_file::kDir / vg::boundary_layer_file::kBoundary);

    std::filesystem::create_directories(out);
    std::vector<Ray> rays;
    std::vector<std::string> walks;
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
      const int w = static_cast<int>(walks.size());
      walks.push_back(walk);
      Eigen::Isometry3d site_from_world = Eigen::Isometry3d::Identity();
      site_from_world.linear() =
          Eigen::AngleAxisd(visit.site_from_map.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      site_from_world.translation() = visit.site_from_map.translation;

      vg::io::SessionReader reader(*file);
      vg::PoseJumpFilter jumps;
      std::optional<vg::PoseStamped> pose;
      std::optional<vg::Timestamp> first;
      double last_t = -1e9;
      Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
      std::size_t labeled = 0, used = 0, with_sky = 0, off_frame = 0;
      const std::size_t before = rays.size();
      vg::io::PlaybackOptions playback;
      playback.rate = 0.0;
      vg::io::play(
          reader,
          [&](const vg::io::SessionMessage& m) {
            if (const auto* p = std::get_if<vg::PoseStamped>(&m)) {
              pose = jumps.correct(*p);
              if (!first) first = p->timestamp;
            } else if (const auto* tf = std::get_if<vg::io::StaticTransforms>(&m)) {
              for (const auto& tr : tf->transforms) {
                if (tr.parent_frame == "body" && tr.child_frame.rfind("cam/", 0) == 0) {
                  body_from_camera = tr.parent_from_child;
                }
              }
            } else if (const auto* depth = std::get_if<vg::io::DepthImage>(&m)) {
              const vg::DepthFrame& f = depth->frame;
              if (!pose || !first || f.labels.empty()) return true;
              ++labeled;
              const double t = static_cast<double>(f.timestamp - *first) * 1e-9;
              if (t - last_t < every) return true;
              last_t = t;
              ++used;
              const auto& k = f.intrinsics;
              const auto sky = static_cast<std::uint8_t>(vg::SemanticClass::Sky);
              const auto unknown = static_cast<std::uint8_t>(vg::SemanticClass::Unknown);
              bool any_sky = false;
              for (const auto l : f.labels) any_sky = any_sky || l == sky;
              if (!any_sky) return true;
              ++with_sky;
              const Eigen::Isometry3d site_from_camera =
                  site_from_world * pose->world_from_frame * body_from_camera;
              // The world's up in the image: along columns or rows, and which way.
              const Eigen::Vector3d up = site_from_camera.linear().transpose() * Eigen::Vector3d::UnitZ();
              const bool columns = std::abs(up.y()) >= std::abs(up.x());
              const int up_sign = (columns ? up.y() : up.x()) > 0.0 ? 1 : -1;
              const int lines = columns ? k.width : k.height;
              const int length = columns ? k.height : k.width;
              const auto pixel = [&](int line, int i) {
                // i counts up the world from the line's bottom end.
                const int along = up_sign > 0 ? i : length - 1 - i;
                return columns ? std::pair{line, along} : std::pair{along, line};
              };
              for (int line = stride / 2; line < lines; line += stride) {
                // The sky from the frame's upper edge down: where it stops.
                // (Sky not at the upper edge is a gap in a canopy, or a
                // mislabel: a bright wall.)
                {
                  const auto [ut, vt] = pixel(line, length - 1);
                  if (f.labels[f.index(ut, vt)] != sky) continue;
                }
                for (int i = length - 2; i >= 0; --i) {
                  const auto [u, v] = pixel(line, i + 1);
                  const auto [ub, vb] = pixel(line, i);
                  const std::uint8_t below = f.labels[f.index(ub, vb)];
                  if (below == sky) {
                    if (i == 0) ++off_frame;  // Sky down to the frame's edge.
                    continue;
                  }
                  if (below == unknown) break;
                  Ray r;
                  r.walk = w;
                  r.t = t;
                  r.origin = site_from_camera.translation();
                  // Between the two pixels.
                  const double pu = (u + ub) / 2.0 + 0.5, pv = (v + vb) / 2.0 + 0.5;
                  r.direction = (site_from_camera.linear() *
                                 Eigen::Vector3d((pu - k.cx) / k.fx, (pv - k.cy) / k.fy, 1.0))
                                    .normalized();
                  const Eigen::Vector3d enu = geo->enu_from_world(r.direction);
                  r.azimuth = std::fmod(std::atan2(enu.x(), enu.y()) / kDeg + 360.0, 360.0);
                  r.elevation = std::asin(std::clamp(r.direction.z(), -1.0, 1.0)) / kDeg;
                  r.under = below;
                  const float d = f.depth.empty() ? 0.0f : f.depth[f.index(ub, vb)];
                  r.near = std::isfinite(d) && d > 0.0f && d <= depth_reach;
                  // Mapped: the site's occluders block a ray a little under it.
                  const double h = std::hypot(r.direction.x(), r.direction.y());
                  if (h > 1e-6) {
                    const double e = (r.elevation - under_edge) * kDeg;
                    const Eigen::Vector3d lower(r.direction.x() / h * std::cos(e),
                                                r.direction.y() / h * std::cos(e), std::sin(e));
                    r.mapped = occluders.blocked(r.origin, lower);
                  }
                  rays.push_back(r);
                  break;
                }
              }
            }
            return true;
          },
          playback);
      std::cout << walk << ": " << labeled << " labeled frames, " << used << " used, "
                << with_sky << " with sky; " << rays.size() - before << " skyline rays, "
                << off_frame << " lines with sky to the frame's lower edge" << std::endl;
    }
    if (rays.empty()) {
      std::cout << "no skyline rays" << std::endl;
      return 0;
    }

    // rays.csv, and what's under the edges.
    {
      std::ofstream csv(out / "rays.csv");
      csv << "walk,t_s,x,y,z,azimuth_deg,elevation_deg,under,near,mapped\n";
      csv << std::fixed << std::setprecision(3);
      for (const Ray& r : rays) {
        csv << walks[static_cast<std::size_t>(r.walk)] << ',' << r.t << ',' << r.origin.x() << ','
            << r.origin.y() << ',' << r.origin.z() << ',' << r.azimuth << ',' << r.elevation
            << ',' << vg::semantic_class_name(static_cast<vg::SemanticClass>(r.under)) << ','
            << r.near << ',' << r.mapped << '\n';
      }
    }
    std::map<int, std::array<std::size_t, 3>> by_class;  // class -> rays, near, mapped
    for (const Ray& r : rays) {
      auto& c = by_class[r.under];
      ++c[0];
      c[1] += r.near;
      c[2] += r.mapped;
    }
    std::cout << rays.size() << " rays; under the edge (rays, depth reached it, mapped):";
    for (const auto& [c, n] : by_class) {
      std::cout << ' ' << vg::semantic_class_name(static_cast<vg::SemanticClass>(c)) << ' '
                << n[0] << '/' << n[1] << '/' << n[2];
    }
    std::cout << std::endl;

    // A flat yard's skyline isn't far under level: edges there are
    // mislabels (a bright wall or path labeled sky). Left out.
    std::size_t implausible = 0;
    {
      std::vector<Ray> kept;
      for (const Ray& r : rays) {
        if (r.elevation < -3.0) {
          ++implausible;
        } else {
          kept.push_back(r);
        }
      }
      rays.swap(kept);
    }
    std::cout << implausible << " rays more than 3 deg under level left out (mislabels)"
              << std::endl;
    const auto bin_of = [&](double azimuth) {
      return static_cast<std::size_t>(static_cast<int>(azimuth / bin) % bins);
    };

    // Coverage: azimuths seen, by how many walks.
    std::vector<std::size_t> all_rays(static_cast<std::size_t>(bins), 0);
    std::vector<std::set<int>> all_walks(static_cast<std::size_t>(bins));
    for (const Ray& r : rays) {
      ++all_rays[bin_of(r.azimuth)];
      all_walks[bin_of(r.azimuth)].insert(r.walk);
    }
    std::size_t seen = 0, seen_two = 0;
    for (int b = 0; b < bins; ++b) {
      seen += all_walks[static_cast<std::size_t>(b)].empty() ? 0 : 1;
      seen_two += all_walks[static_cast<std::size_t>(b)].size() >= 2 ? 1 : 0;
    }
    std::cout << std::fixed << std::setprecision(1) << "coverage: " << seen << " of " << bins
              << " bins of " << bin << " deg seen (" << 100.0 * seen / bins << "%), "
              << seen_two << " by two walks or more" << std::endl;

    // Agreement: rays in the same direction (within half a bin) from spots
    // within 1 m of each other, from different walks, and from the same
    // walk 10 s or more apart.
    {
      std::vector<double> across, within;
      std::vector<std::vector<const Ray*>> by_bin(static_cast<std::size_t>(bins));
      for (const Ray& r : rays) by_bin[bin_of(r.azimuth)].push_back(&r);
      std::mt19937 pick(1);
      for (auto& in_bin : by_bin) {
        std::shuffle(in_bin.begin(), in_bin.end(), pick);
        if (in_bin.size() > 400) in_bin.resize(400);
        for (std::size_t i = 0; i < in_bin.size(); ++i) {
          for (std::size_t j = i + 1; j < in_bin.size(); ++j) {
            const Ray& a = *in_bin[i];
            const Ray& b = *in_bin[j];
            double da = std::abs(a.azimuth - b.azimuth);
            da = std::min(da, 360.0 - da);
            if (da > bin / 2.0 || (a.origin - b.origin).head<2>().norm() > 1.0) continue;
            const double d = std::abs(a.elevation - b.elevation);
            if (a.walk != b.walk) {
              across.push_back(d);
            } else if (std::abs(a.t - b.t) >= 10.0) {
              within.push_back(d);
            }
          }
        }
      }
      std::cout << "agreement (same direction, spots within 1 m): different walks "
                << across.size() << " pairs, " << quantile(across, 0.5) << " deg (median), "
                << quantile(across, 0.9) << " (90%); the same walk 10 s apart " << within.size()
                << " pairs, " << quantile(within, 0.5) << " deg, " << quantile(within, 0.9)
                << std::endl;
    }

    // Placing the unmapped edges where rays from different spots cross: the
    // rays, and the same rays with their elevations shuffled (a null: how
    // many cross by chance).
    std::vector<Ray> unmapped;
    for (const Ray& r : rays) {
      if (!r.mapped && r.elevation > 1.0) unmapped.push_back(r);
    }
    std::mt19937 rng(20261206);
    std::shuffle(unmapped.begin(), unmapped.end(), rng);
    if (unmapped.size() > 6000) unmapped.resize(6000);
    const auto place = [&](const std::vector<Ray>& set) {
      std::vector<std::vector<double>> distances(set.size());
      for (std::size_t i = 0; i < set.size(); ++i) {
        const Ray& a = set[i];
        const Eigen::Vector2d oa = a.origin.head<2>();
        const double ha = a.direction.head<2>().norm();
        if (ha < 1e-6) continue;
        const Eigen::Vector2d ua = a.direction.head<2>() / ha;
        for (std::size_t j = i + 1; j < set.size(); ++j) {
          const Ray& b = set[j];
          const Eigen::Vector2d ob = b.origin.head<2>();
          if ((ob - oa).norm() < 2.0) continue;
          const double hb = b.direction.head<2>().norm();
          if (hb < 1e-6) continue;
          const Eigen::Vector2d ub = b.direction.head<2>() / hb;
          const double cross = ua.x() * ub.y() - ua.y() * ub.x();
          if (std::abs(cross) < std::sin(5.0 * kDeg)) continue;
          // oa + s ua = ob + q ub.
          const Eigen::Vector2d r = ob - oa;
          const double s = (r.x() * ub.y() - r.y() * ub.x()) / cross;
          const double q = (r.x() * ua.y() - r.y() * ua.x()) / cross;
          if (s < 3.0 || q < 3.0 || s > 150.0 || q > 150.0) continue;
          const double za = a.origin.z() + s * a.direction.z() / ha;
          const double zb = b.origin.z() + q * b.direction.z() / hb;
          if (std::abs(za - zb) > std::max(0.3, 0.02 * std::max(s, q))) continue;
          distances[i].push_back(s);
          distances[j].push_back(q);
        }
      }
      return distances;
    };
    // Placed: crossed by three rays or more (fewer could be chance).
    const std::size_t min_crossings = 3;
    const auto distances = place(unmapped);
    std::size_t null_placed = 0;
    {
      std::vector<Ray> shuffled = unmapped;
      std::vector<double> elevations;
      for (const Ray& r : shuffled) elevations.push_back(r.elevation);
      std::shuffle(elevations.begin(), elevations.end(), rng);
      for (std::size_t i = 0; i < shuffled.size(); ++i) {
        Ray& r = shuffled[i];
        const double h = r.direction.head<2>().norm();
        const double e = elevations[i] * kDeg;
        r.direction = Eigen::Vector3d(r.direction.x() / h * std::cos(e),
                                      r.direction.y() / h * std::cos(e), std::sin(e));
        r.elevation = elevations[i];
      }
      for (const auto& d : place(shuffled)) null_placed += d.size() >= min_crossings ? 1 : 0;
    }
    {
      std::ofstream csv(out / "placed.csv");
      csv << "walk,azimuth_deg,elevation_deg,under,crossings,distance_m,x,y,z,inside\n";
      csv << std::fixed << std::setprecision(2);
      std::vector<double> placed_distance;
      std::size_t placed = 0, in_boundary = 0;
      for (std::size_t i = 0; i < unmapped.size(); ++i) {
        if (distances[i].size() < min_crossings) continue;
        ++placed;
        const double d = quantile(distances[i], 0.5);
        placed_distance.push_back(d);
        const Ray& a = unmapped[i];
        const double ha = a.direction.head<2>().norm();
        const Eigen::Vector3d p(a.origin.x() + d * a.direction.x() / ha,
                                a.origin.y() + d * a.direction.y() / ha,
                                a.origin.z() + d * a.direction.z() / ha);
        const bool in = boundary.size() >= 3 && inside(boundary, p.head<2>());
        in_boundary += in;
        csv << walks[static_cast<std::size_t>(a.walk)] << ',' << a.azimuth << ',' << a.elevation
            << ',' << vg::semantic_class_name(static_cast<vg::SemanticClass>(a.under)) << ','
            << distances[i].size() << ',' << d << ',' << p.x() << ',' << p.y() << ',' << p.z()
            << ',' << in << '\n';
      }
      std::cout << "placed: " << placed << " of " << unmapped.size()
                << " unmapped rays (sampled) crossed by " << min_crossings
                << " or more rays from spots 2 m apart (by chance, with elevations shuffled: "
                << null_placed << ")";
      if (!placed_distance.empty()) {
        std::cout << ", at " << quantile(placed_distance, 0.5) << " m (median; "
                  << quantile(placed_distance, 0.1) << "-" << quantile(placed_distance, 0.9)
                  << " m, 10-90%); "
                  << (boundary.size() >= 3 ? std::to_string(in_boundary) : std::string("(no boundary)"))
                  << " inside the boundary";
      }
      std::cout << std::endl;
    }

    // The skyline at a spot: a frame's sky edge is often a gap in a canopy
    // (the sky touching the frame's top), so per spot (1.5 m squares), walk
    // and azimuth bin, the lowest edge seen there (the 10th percentile of 3
    // or more): the sky is open from there up, at least. Unmapped edges only.
    std::vector<double> horizon(static_cast<std::size_t>(bins), std::nan(""));
    {
      std::map<std::tuple<int, long, long, std::size_t>, std::vector<double>> spot;
      for (const Ray& r : rays) {
        if (r.mapped) continue;
        spot[{r.walk, static_cast<long>(std::floor(r.origin.x() / 1.5)),
              static_cast<long>(std::floor(r.origin.y() / 1.5)), bin_of(r.azimuth)}]
            .push_back(r.elevation);
      }
      std::map<std::tuple<long, long, std::size_t>, std::map<int, double>> shared;
      std::vector<std::vector<double>> lowest(static_cast<std::size_t>(bins));
      std::ofstream csv(out / "spots.csv");
      csv << "walk,x,y,azimuth_from_deg,rays,lowest_deg\n";
      csv << std::fixed << std::setprecision(2);
      for (const auto& [key, e] : spot) {
        if (e.size() < 3) continue;
        const auto& [w, x, y, b] = key;
        const double low = quantile(e, 0.1);
        lowest[b].push_back(low);
        shared[{x, y, b}][w] = low;
        csv << walks[static_cast<std::size_t>(w)] << ',' << (x + 0.5) * 1.5 << ','
            << (y + 0.5) * 1.5 << ',' << static_cast<double>(b) * bin << ',' << e.size() << ','
            << low << '\n';
      }
      std::vector<double> spreads, lows;
      for (const auto& [k, by_walk] : shared) {
        if (by_walk.size() < 2) continue;
        double lo = 90.0, hi = -90.0;
        for (const auto& [w, e] : by_walk) {
          lo = std::min(lo, e);
          hi = std::max(hi, e);
        }
        spreads.push_back(hi - lo);
      }
      std::size_t spot_bins = 0;
      for (std::size_t b = 0; b < lowest.size(); ++b) {
        spot_bins += lowest[b].size();
        lows.insert(lows.end(), lowest[b].begin(), lowest[b].end());
        if (!lowest[b].empty()) horizon[b] = quantile(lowest[b], 0.5);
      }
      std::size_t horizon_bins = 0;
      for (const double h : horizon) horizon_bins += std::isnan(h) ? 0 : 1;
      std::cout << "spots: " << spot_bins << " (spot, walk, direction) with 3 unmapped edges or "
                << "more, lowest edge " << quantile(lows, 0.5) << " deg (median; "
                << quantile(lows, 0.1) << "-" << quantile(lows, 0.9) << ", 10-90%); "
                << horizon_bins << " of " << bins << " directions; " << spreads.size()
                << " seen by two walks from the same spot";
      if (!spreads.empty()) {
        std::cout << ", differing by " << quantile(spreads, 0.5) << " deg (median)";
      }
      std::cout << std::endl;
      std::ofstream h(out / "horizon.csv");
      h << "azimuth_from_deg,rays,walks,spots,horizon_deg\n";
      for (std::size_t b = 0; b < static_cast<std::size_t>(bins); ++b) {
        h << static_cast<double>(b) * bin << ',' << all_rays[b] << ',' << all_walks[b].size()
          << ',' << lowest[b].size() << ',' << horizon[b] << '\n';
      }
    }

    // What that horizon (per direction, the median spot's lowest unmapped
    // edge) would take of the sun, on each month's middle day.
    {
      std::ofstream csv(out / "months.csv");
      csv << "month,sun_h,under_horizon_h,unseen_azimuth_h\n";
      std::cout << "sun by month (hours on the 15th with the sun up; under the unmapped "
                   "horizon; in directions with no horizon):"
                << std::endl;
      const double step = 600.0;
      for (int month = 1; month <= 12; ++month) {
        double sun = 0.0, under = 0.0, unseen = 0.0;
        const double start = utc_midnight(year, month, 15);
        for (double t = start; t < start + 86400.0; t += step) {
          const vg::SunPosition s = vg::sun_position(t, geo->latitude, geo->longitude);
          if (s.elevation_deg <= 0.0) continue;
          sun += step / 3600.0;
          const auto b = bin_of(s.azimuth_deg);
          if (std::isnan(horizon[b])) {
            unseen += step / 3600.0;
          } else if (s.elevation_deg < horizon[b]) {
            under += step / 3600.0;
          }
        }
        csv << month << ',' << sun << ',' << under << ',' << unseen << '\n';
        std::cout << "  " << std::setw(2) << month << ": " << std::setw(5) << sun << " h, "
                  << std::setw(5) << under << ", " << std::setw(5) << unseen << std::endl;
      }
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_skyline: " << e.what() << "\n";
    return 1;
  }
}
