// vg_reloc_eval: how relocalization would have done on recorded walks
// (guided mapping 5.2, docs/design/relocalization.md).
//
//   vg_reloc_eval <truth.csv> <walks_dir> <out_dir> --recordings DIR [--recordings DIR ...]
//                 [--step M] [--max M] [--starts N] [--agree N] [--gps on|off]
//                 [--day YYYYMMDD] [--walk NAME] [--full] [--compass-sim DEG]
//                 [--input package|live] [--cache DIR] [--free-space W]
//                 [--tap-sim M | --tap-wrong M] [--tap-radius R]
//
// truth.csv is a truth set (vg_sites/archive/reloc/truth.csv): per walk, its
// placement in one site frame. For each day, a site of the other days' walks
// is written (at their true placements) to out_dir/sites/<day>; each walk of
// the day left out is then played as a walk that starts there, from N
// starting points along it (default 3: its start, a third and two thirds in).
// Every --step meters walked (default 5, up to --max, default 80), the walk so
// far is replayed (depth fused only from the start point on, as a phone would
// have it, GPS from those fixes only) and the relocalizer tries to place it.
// A trial ends when the placement is clear (with --full, it goes on to --max,
// so stricter rules can be tried on tries.csv afterwards), or the walk or
// --max runs out.
//
// A placement is judged where the walker stood when it was tried: the walk's
// position then, placed by the try and by the truth, within 1 m, and the turn
// within 3 degrees: right; more than 3 m or 10 degrees: gross (the wrong
// place); between: near. (At the walk's world origin, where its recording
// began, a small turn error grows with the distance from it.)
//
// --input live builds each window's 3D map as usual but makes registration's
// input in memory (live_registration_input(), as the phone does from its
// live map) instead of with the package stages: to check the two agree.
//
// --cache DIR keeps each try's live map (registration's input) there, by
// day, walk, start and meters walked, and reads it back on later runs instead
// of replaying: a matcher change can then be measured in minutes.
//
// --free-space W sets the matcher's free-space consistency
// (RegistrationConfig::free_space_weight; the relocalizer's default is 1).
//
// --tap-sim M tries a kick-starter that isn't there: the user taps the
// site's map where they stood when the walk began, M meters off (normal, per
// axis, a fixed seed; fixed per trial), and the search keeps to a circle of
// --tap-radius R meters (default 5) around it. --tap-wrong M taps exactly M
// meters off instead, in a random direction: what a wrong tap does.
// --outside-ratio X refuses tries fitting X times better with the walker
// outside the circle (RelocalizationConfig::max_outside_ratio); off by
// default here, since tries.csv's outside_ratio lets the scorer replay it.
//
// --refine (5.6, a return visit): each try fitting well enough to count
// towards a clear placement (overlap, inliers, rival as the relocalizer's
// rule) is refined with the whole walk (refine_alignment(), as adding the
// walk to the site would), and both judged against the truth over the whole
// walk: out_dir/refine.csv.
//
// --compass-sim DEG tries a compass that isn't there: a heading prior of
// the true heading plus a fixed error per trial (normal, DEG typical, a fixed
// seed), searched within 3 x 10 degrees of it, as a what-if for walks recorded
// without a magnetometer.
//
// Writes out_dir/tries.csv (every try) and out_dir/trials.csv (per trial: where
// the placement became clear and how right it was), and prints a summary.

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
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
#include <streambuf>
#include <string>
#include <variant>
#include <vector>

#include "vg_core/config/jobs.hpp"
#include "vg_core/geo_reference.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/relocalizer.hpp"
#include "vg_core/site.hpp"
#include "vg_core/volume_io.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRightDistance = 1.0;  // m
constexpr double kRightYawDeg = 3.0;
constexpr double kGrossDistance = 3.0;  // m
constexpr double kGrossYawDeg = 10.0;

// right, near or gross: a placement got against the truth, where the walker
// stood (here, in the walk's world).
struct Verdict {
  double error_m = 0.0;
  double error_deg = 0.0;
  std::string kind;
};

struct Truth {
  std::string walk;
  std::string day;
  vg::MapTransform site_from_walk;
};

// One CSV line's fields, with quoted fields (commas inside) read whole.
std::vector<std::string> split_csv(const std::string& line) {
  std::vector<std::string> out;
  std::string field;
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        field += '"';
        ++i;
      } else if (c == '"') {
        quoted = false;
      } else {
        field += c;
      }
    } else if (c == '"') {
      quoted = true;
    } else if (c == ',') {
      out.push_back(field);
      field.clear();
    } else if (c != '\r') {
      field += c;
    }
  }
  out.push_back(field);
  return out;
}

std::vector<Truth> read_truth(const std::filesystem::path& file) {
  std::ifstream in(file);
  if (!in) {
    throw std::runtime_error("can't read " + file.string());
  }
  std::string line;
  std::getline(in, line);
  const auto header = split_csv(line);
  const auto column = [&](const std::string& name) {
    const auto it = std::find(header.begin(), header.end(), name);
    if (it == header.end()) {
      throw std::runtime_error(file.string() + " has no column " + name);
    }
    return static_cast<std::size_t>(it - header.begin());
  };
  const std::size_t walk = column("walk"), day = column("day"), yaw = column("yaw_deg"),
                    x = column("x"), y = column("y"), z = column("z");
  std::vector<Truth> out;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = split_csv(line);
    Truth t;
    t.walk = f.at(walk);
    t.day = f.at(day);
    t.site_from_walk.yaw = std::stod(f.at(yaw)) * kPi / 180.0;
    t.site_from_walk.translation = {std::stod(f.at(x)), std::stod(f.at(y)), std::stod(f.at(z))};
    out.push_back(t);
  }
  return out;
}

// A site of the given walks at their true placements: site.csv only.
void write_site(const std::filesystem::path& dir, const std::vector<Truth>& walks,
                const std::filesystem::path& walks_dir) {
  std::filesystem::create_directories(dir);
  std::ofstream out(dir / "site.csv");
  out << "package,recorded,yaw_deg,x,y,z,used_gps,peak,rival_ratio,overlap,inliers_10cm,"
         "inliers_30cm,median_m\n"
      << std::setprecision(10);
  for (const Truth& t : walks) {
    out << std::filesystem::absolute(walks_dir / t.walk).generic_string() << ',' << t.walk << ','
        << t.site_from_walk.yaw * 180.0 / kPi << ',' << t.site_from_walk.translation.x() << ','
        << t.site_from_walk.translation.y() << ',' << t.site_from_walk.translation.z()
        << ",,,,,,,\n";
  }
}

// What a recording holds for a trial: its poses and GPS fixes, timed from its
// first sensor reading (as build.from and build.to are).
struct Recording {
  std::filesystem::path file;
  std::vector<vg::PoseStamped> poses;
  std::vector<vg::GpsFix> fixes;
  vg::Timestamp first = 0;
  double seconds(vg::Timestamp t) const { return static_cast<double>(t - first) * 1e-9; }
};

Recording read_recording(const std::filesystem::path& file) {
  Recording r;
  r.file = file;
  vg::io::SessionReader reader(file);
  bool started = false;
  while (const auto m = reader.next()) {
    const bool sensor = std::holds_alternative<vg::PoseStamped>(*m) ||
                        std::holds_alternative<vg::io::DepthImage>(*m) ||
                        std::holds_alternative<vg::ImuSample>(*m);
    if (sensor && !started) {
      started = true;
      r.first = vg::io::timestamp_of(*m);
    }
    if (const auto* p = std::get_if<vg::PoseStamped>(&*m)) {
      r.poses.push_back(*p);
    } else if (const auto* g = std::get_if<vg::GpsFix>(&*m)) {
      r.fixes.push_back(*g);
    }
  }
  return r;
}

// The time (s) at which the walk from `from` has covered `meters` of path in
// the plane; nullopt if it never does.
std::optional<double> time_after(const Recording& r, double from, double meters) {
  double walked = 0.0;
  const vg::PoseStamped* last = nullptr;
  for (const auto& p : r.poses) {
    if (r.seconds(p.timestamp) < from) continue;
    if (last) {
      walked += (p.world_from_frame.translation() - last->world_from_frame.translation())
                    .head<2>()
                    .norm();
      if (walked >= meters) return r.seconds(p.timestamp);
    }
    last = &p;
  }
  return std::nullopt;
}

struct NullBuffer : std::streambuf {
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

double wrap_deg(double a) {
  a = std::fmod(a + 180.0, 360.0);
  if (a < 0) a += 360.0;
  return a - 180.0;
}

// A cached live map: features.asc, terrain.asc and points.bin (x, y, z doubles).
void save_input(const std::filesystem::path& dir, const vg::RegistrationInput& in) {
  std::filesystem::create_directories(dir);
  vg::save_height_map(in.features, dir / "features.asc");
  vg::save_height_map(in.terrain, dir / "terrain.asc");
  std::ofstream points(dir / "points.bin", std::ios::binary);
  for (const auto& p : in.points) {
    points.write(reinterpret_cast<const char*>(p.data()), 3 * sizeof(double));
  }
}

std::optional<vg::RegistrationInput> load_input(const std::filesystem::path& dir) {
  if (!std::filesystem::is_regular_file(dir / "points.bin")) return std::nullopt;
  vg::RegistrationInput in;
  in.features = vg::load_height_map(dir / "features.asc");
  in.terrain = vg::load_height_map(dir / "terrain.asc");
  std::ifstream points(dir / "points.bin", std::ios::binary);
  Eigen::Vector3d p;
  while (points.read(reinterpret_cast<char*>(p.data()), 3 * sizeof(double))) in.points.push_back(p);
  return in;
}

// How far a placement puts the walk's points from where the truth does, in
// the plane: their mean and the largest (m), over an even pick of them.
std::pair<double, double> walk_error(const vg::MapTransform& got, const vg::MapTransform& truth,
                                     const vg::RegistrationInput& walk) {
  double sum = 0.0, most = 0.0;
  std::size_t n = 0;
  const std::size_t every = std::max<std::size_t>(1, walk.points.size() / 5000);
  for (std::size_t i = 0; i < walk.points.size(); i += every) {
    const double d = (got.apply(walk.points[i]) - truth.apply(walk.points[i])).head<2>().norm();
    sum += d;
    most = std::max(most, d);
    ++n;
  }
  return {n == 0 ? 0.0 : sum / static_cast<double>(n), most};
}

Verdict judge(const vg::MapTransform& got, const vg::MapTransform& truth,
              const Eigen::Vector3d& here) {
  Verdict v;
  v.error_m = (got.apply(here) - truth.apply(here)).head<2>().norm();
  v.error_deg = wrap_deg((got.yaw - truth.yaw) * 180.0 / kPi);
  const double turn = std::abs(v.error_deg);
  v.kind = v.error_m <= kRightDistance && turn <= kRightYawDeg       ? "right"
           : v.error_m > kGrossDistance || turn > kGrossYawDeg ? "gross"
                                                                     : "near";
  return v;
}

// Where the walk was at time t (s): its latest pose by then.
Eigen::Vector3d position_at(const Recording& r, double t) {
  Eigen::Vector3d p = r.poses.front().world_from_frame.translation();
  for (const auto& pose : r.poses) {
    if (r.seconds(pose.timestamp) > t) break;
    p = pose.world_from_frame.translation();
  }
  return p;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: vg_reloc_eval <truth.csv> <walks_dir> <out_dir> --recordings DIR ... "
                 "[--step M] [--max M] [--starts N] [--agree N] [--gps on|off] [--day D] "
                 "[--walk NAME]\n";
    return 2;
  }
  try {
    const std::filesystem::path truth_file = argv[1];
    const std::filesystem::path walks_dir = argv[2];
    const std::filesystem::path out = argv[3];
    const double step = std::stod(flag(argc, argv, "--step", "5"));
    const double max_walk = std::stod(flag(argc, argv, "--max", "80"));
    const int starts = std::stoi(flag(argc, argv, "--starts", "3"));
    const std::string only_day = flag(argc, argv, "--day", "");
    const std::string only_walk = flag(argc, argv, "--walk", "");
    const auto recording_dirs = flags(argc, argv, "--recordings");
    const double compass_sim_deg = std::stod(flag(argc, argv, "--compass-sim", "0"));
    const double tap_sim = std::stod(flag(argc, argv, "--tap-sim", "-1"));
    const double tap_wrong = std::stod(flag(argc, argv, "--tap-wrong", "-1"));
    const double tap_radius = std::stod(flag(argc, argv, "--tap-radius", "5"));
    std::mt19937 tap_rng(20261205);
    std::normal_distribution<double> tap_error(0.0, tap_sim > 0.0 ? tap_sim : 1.0);
    std::uniform_real_distribution<double> tap_direction(0.0, 2.0 * kPi);
    std::mt19937 rng(20261204);
    std::normal_distribution<double> compass_error(0.0, compass_sim_deg);
    const bool live_input = flag(argc, argv, "--input", "package") == "live";
    const std::string cache = flag(argc, argv, "--cache", "");
    bool full_path = false;  // --full-path: the whole walk's path for the terrain (a check).
    for (int i = 1; i < argc; ++i) full_path = full_path || std::string(argv[i]) == "--full-path";
    bool full = false;
    bool refine = false;
    for (int i = 1; i < argc; ++i) refine = refine || std::string(argv[i]) == "--refine";
    for (int i = 1; i < argc; ++i) full = full || std::string(argv[i]) == "--full";
    vg::RelocalizationConfig config;
    config.agree_tries = std::stoi(flag(argc, argv, "--agree", "2"));
    // Off unless given: the scorer replays the outside check from tries.csv.
    config.max_outside_ratio = std::stod(flag(argc, argv, "--outside-ratio", "1e9"));
    config.registration.max_outside_ratio = config.max_outside_ratio;
    config.registration.use_gps = flag(argc, argv, "--gps", "on") == "on";
    config.registration.use_tracking_frame = false;
    config.registration.free_space_weight =
        std::stod(flag(argc, argv, "--free-space", std::to_string(config.registration.free_space_weight)));

    const auto truth = read_truth(truth_file);
    std::set<std::string> days;
    for (const auto& t : truth) days.insert(t.day);
    std::filesystem::create_directories(out);
    std::ofstream tries_csv(out / "tries.csv");
    tries_csv << "day,walk,start_s,walked_m,to_s,accepted,clear,yaw_deg,x,y,error_m,error_deg,"
                 "kind,overlap,inliers_10cm,inliers_30cm,median_m,rival_ratio,used_prior,problem,"
                 "seconds,outside_ratio\n";
    std::ofstream refine_csv;
    if (refine) {
      refine_csv.open(out / "refine.csv");
      refine_csv << "day,walk,start_s,walked_m,clear,kind,error_mean_m,error_max_m,accepted,"
                    "inliers_30cm,moved_m,turned_deg,refined_mean_m,refined_max_m,refined_kind,"
                    "refined_error_deg\n";
    }
    std::ofstream trials_csv(out / "trials.csv");
    trials_csv << "day,walk,start_s,placed_at_m,kind,error_m,error_deg,first_accepted_m,"
                  "first_accepted_kind,walked_m,tries\n";
    NullBuffer null_buffer;
    std::ostream quiet(&null_buffer);

    int trials = 0, placed = 0, right = 0, near = 0, gross = 0, within30 = 0, within60 = 0;
    for (const std::string& day : days) {
      if (!only_day.empty() && day != only_day) continue;
      std::vector<Truth> others;
      std::vector<Truth> left_out;
      for (const auto& t : truth) (t.day == day ? left_out : others).push_back(t);
      const auto site_dir = out / "sites" / day;
      write_site(site_dir, others, walks_dir);
      const vg::Site site(site_dir);
      std::optional<vg::RegistrationInput> reference_input;  // --refine: the site, once.
      std::cout << "day " << day << ": against " << others.size() << " walks of other days"
                << std::endl;

      for (const Truth& walk : left_out) {
        if (!only_walk.empty() && walk.walk != only_walk) continue;
        std::optional<std::filesystem::path> file;
        for (const auto& d : recording_dirs) {
          const auto f = std::filesystem::path(d) / ("recording-" + walk.walk + ".vgcap.mcap");
          if (std::filesystem::is_regular_file(f)) file = f;
        }
        if (!file) {
          std::cout << "  " << walk.walk << ": no recording found, skipped" << std::endl;
          continue;
        }
        const Recording rec = read_recording(*file);
        if (rec.poses.size() < 2) continue;
        // --refine: the whole walk, in its own frame (a site of it alone).
        std::optional<vg::RegistrationInput> whole_walk;
        if (refine) {
          const auto alone = out / "alone" / walk.walk;
          write_site(alone, {Truth{walk.walk, walk.day, {}}}, walks_dir);
          whole_walk = vg::Site(alone).visit_input(0, quiet);
          if (!reference_input) reference_input = site.reference(quiet).input;
        }
        const double duration = rec.seconds(rec.poses.back().timestamp);
        for (int s = 0; s < starts; ++s) {
          const double start = duration * s / starts;
          vg::Relocalizer relocalizer(site, config, quiet);
          std::optional<vg::PositionHint> tap;
          if (tap_sim >= 0.0 || tap_wrong >= 0.0) {
            // Where the walk begins (this trial's start), and the user's tap
            // there in the site, with its error.
            const Eigen::Vector3d begin = position_at(rec, start);
            Eigen::Vector2d error = Eigen::Vector2d::Zero();
            if (tap_wrong >= 0.0) {
              const double a = tap_direction(tap_rng);
              error = tap_wrong * Eigen::Vector2d(std::cos(a), std::sin(a));
            } else if (tap_sim > 0.0) {
              error = Eigen::Vector2d(tap_error(tap_rng), tap_error(tap_rng));
            }
            tap = vg::PositionHint{walk.site_from_walk.apply(begin).head<2>() + error,
                                   begin.head<2>(), tap_radius};
          }
          std::optional<vg::HeadingPrior> compass;
          if (compass_sim_deg > 0.0) {
            compass = vg::HeadingPrior{
                walk.site_from_walk.yaw + compass_error(rng) * kPi / 180.0, 10.0 * kPi / 180.0};
          }
          std::optional<double> first_accepted;
          std::string first_accepted_kind;
          std::optional<Verdict> clear_verdict;
          double walked_last = 0.0;
          for (double walked = step; walked <= max_walk + 1e-9; walked += step) {
            const auto to = time_after(rec, start, walked);
            if (!to) break;
            walked_last = walked;
            const auto clock = std::chrono::steady_clock::now();
            const auto package = out / "window";
            std::ostringstream key;
            key << day << '/' << walk.walk << '/' << static_cast<long long>(std::lround(start))
                << '/' << static_cast<long long>(std::lround(walked))
                << (live_input ? "-live" : "-package");
            const std::filesystem::path cached = cache.empty() ? "" : std::filesystem::path(cache) / key.str();
            std::optional<vg::RegistrationInput> from_cache;
            if (!cache.empty()) from_cache = load_input(cached);
            std::ostringstream from_s, to_s;
            from_s << std::setprecision(10) << "build.from=" << start;
            to_s << std::setprecision(10) << "build.to=" << *to;
            if (!from_cache) {
              vg::config::replay(*file, package,
                                 {"--set", from_s.str(), "--set", to_s.str(), "--pipeline",
                                  live_input ? "voxels" : "surface,ground,terrain"},
                                 quiet);
            }
            vg::RegistrationInput live;
            if (from_cache) {
              live = std::move(*from_cache);
            } else if (live_input) {
              // As the phone: from the 3D map and the walked path, in memory.
              std::vector<Eigen::Vector3d> walked_path;
              for (const auto& p : rec.poses) {
                const double t = rec.seconds(p.timestamp);
                if ((t >= start && t <= *to) || full_path) {
                  walked_path.push_back(p.world_from_frame.translation());
                }
              }
              const vg::SavedMap saved = vg::load_map(package / vg::package_file::kMap);
              live = vg::live_registration_input(saved.volume, walked_path);
            } else {
              vg::MapPackage map(package, quiet);
              live.points = map.occupied_centers();
              if (std::filesystem::is_regular_file(package / vg::package_file::kFeatures)) {
                live.features = vg::load_height_map(package / vg::package_file::kFeatures);
              }
              if (std::filesystem::is_regular_file(package / vg::package_file::kTerrain)) {
                live.terrain = vg::load_height_map(package / vg::package_file::kTerrain);
              }
            }
            if (!cache.empty() && !from_cache) save_input(cached, live);
            // GPS so far: the fixes and poses in the window only.
            std::vector<vg::GpsFix> fixes;
            std::vector<vg::PoseStamped> poses;
            for (const auto& f : rec.fixes) {
              const double t = rec.seconds(f.timestamp);
              if (t >= start && t <= *to) fixes.push_back(f);
            }
            for (const auto& p : rec.poses) {
              const double t = rec.seconds(p.timestamp);
              if (t >= start && t <= *to) poses.push_back(p);
            }
            const auto geo = vg::estimate_geo_reference(fixes, poses);

            const vg::RelocalizationTry& t = relocalizer.attempt(live, geo, walked, compass, tap);
            const vg::MapTransform& got = t.result.reference_from_map;
            const Verdict v = judge(got, walk.site_from_walk, position_at(rec, *to));
            if (t.result.accepted && !first_accepted) {
              first_accepted = walked;
              first_accepted_kind = v.kind;
            }
            if (t.clear && !clear_verdict) {
              clear_verdict = judge(*relocalizer.placement(), walk.site_from_walk,
                                    position_at(rec, *to));
            }
            const bool counts = t.result.judged && t.result.overlap >= config.min_overlap &&
                                t.result.inliers_30cm >= config.min_inliers &&
                                (t.result.rival_ratio == 0.0 ||
                                 t.result.rival_ratio >= config.min_rival_ratio);
            if (refine && counts) {
              const auto [mean, most] = walk_error(got, walk.site_from_walk, *whole_walk);
              const vg::RegistrationResult r =
                  vg::refine_alignment(*reference_input, *whole_walk, got, config.registration);
              const auto [mean_after, most_after] =
                  walk_error(r.reference_from_map, walk.site_from_walk, *whole_walk);
              const Verdict after =
                  judge(r.reference_from_map, walk.site_from_walk, position_at(rec, *to));
              refine_csv << day << ',' << walk.walk << ',' << start << ',' << walked << ','
                         << t.clear << ',' << v.kind << ',' << mean << ',' << most << ','
                         << r.accepted << ',' << r.inliers_30cm << ',' << r.moved << ','
                         << r.turned * 180.0 / kPi << ',' << mean_after << ',' << most_after
                         << ',' << after.kind << ',' << after.error_deg << std::endl;
            }
            const double seconds =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
            tries_csv << day << ',' << walk.walk << ',' << start << ',' << walked << ',' << *to
                      << ',' << t.result.accepted << ',' << t.clear << ','
                      << got.yaw * 180.0 / kPi << ',' << got.translation.x() << ','
                      << got.translation.y() << ',' << v.error_m << ',' << v.error_deg << ','
                      << v.kind << ',' << t.result.overlap << ',' << t.result.inliers_10cm << ','
                      << t.result.inliers_30cm << ',' << t.result.median_distance << ','
                      << t.result.rival_ratio << ',' << t.result.used_prior << ",\""
                      << t.result.problem << "\"," << seconds << ','
                      << t.result.outside_ratio << std::endl;
            if (relocalizer.placement() && !full) break;
          }
          ++trials;
          trials_csv << day << ',' << walk.walk << ',' << start << ',';
          std::string verdict = "not placed";
          if (clear_verdict) {
            const Verdict& v = *clear_verdict;
            ++placed;
            if (v.kind == "right") {
              ++right;
              if (relocalizer.placed_at() <= 30.0 + 1e-9) ++within30;
              if (relocalizer.placed_at() <= 60.0 + 1e-9) ++within60;
            } else {
              v.kind == "gross" ? ++gross : ++near;
            }
            trials_csv << relocalizer.placed_at() << ',' << v.kind << ',' << v.error_m << ','
                       << v.error_deg << ',';
            std::ostringstream o;
            o << (v.kind == "gross" ? "PLACED WRONG" : "placed " + v.kind) << " at "
              << relocalizer.placed_at() << " m (" << std::setprecision(2) << v.error_m
              << " m, " << v.error_deg << " deg off where the walker stood)";
            verdict = o.str();
          } else {
            trials_csv << ",,,,";
          }
          trials_csv << (first_accepted ? std::to_string(*first_accepted) : "") << ','
                     << first_accepted_kind << ','
                     << walked_last << ',' << relocalizer.tries().size() << std::endl;
          std::cout << "  " << walk.walk << " from " << std::fixed << std::setprecision(0)
                    << start << " s: " << verdict << std::defaultfloat << std::endl;
        }
      }
    }
    std::filesystem::remove_all(out / "window");
    std::cout << "\n" << trials << " trials: placed " << placed << " (right " << right
              << ", near " << near << ", gross " << gross << "); right within 30 m " << within30
              << ", within 60 m " << within60 << std::endl;
    return gross > 0 ? 3 : 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_reloc_eval: " << e.what() << "\n";
    return 1;
  }
}
