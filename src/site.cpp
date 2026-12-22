#include "vg_core/site.hpp"
#include "vg_core/site_layers.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>

#include <Eigen/Geometry>

#include "vg_core/ground_layer.hpp"
#include "vg_core/ground_segmentation.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/version.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/voxel_map_io.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
// Cell size of the site's maps when no visit has any (m).
constexpr double kDefaultCell = 0.1524;
constexpr const char* kHeader =
    "package,recorded,yaw_deg,x,y,z,used_gps,peak,rival_ratio,overlap,inliers_10cm,inliers_30cm,"
    "median_m";

// The site's maps: file, and whether its values are heights (moved by the
// visit's z shift) rather than classes or heights above the terrain.
constexpr std::array<std::pair<const char*, bool>, 5> kMaps = {{
    {package_file::kSurface, true},
    {package_file::kGround, true},
    {package_file::kTerrain, true},
    {package_file::kFeatures, false},
    {package_file::kSemantic, false},
}};

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> fields;
  std::string field;
  std::istringstream in(line);
  while (std::getline(in, field, ',')) {
    fields.push_back(field);
  }
  if (!line.empty() && line.back() == ',') {
    fields.emplace_back();
  }
  return fields;
}

double number(const std::string& text) {
  std::istringstream in(text);
  in.imbue(std::locale::classic());
  double value = 0.0;
  if (!(in >> value)) {
    throw std::runtime_error("site: bad number " + text + " in " + std::string(site_file::kVisits));
  }
  return value;
}

double seconds_since(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// A visit's maps in the site frame, the latest visit first per cell.
struct Layered {
  HeightMap latest;
  HeightMap previous;  // The value from the visit before, where one saw it too.
  std::vector<int> visit;  // 1-based visit of each latest value, 0 for none.
};

Layered resample(const std::vector<std::pair<HeightMap, MapTransform>>& maps,
                 bool heights) {
  Layered out;
  // The site grid: the first map's cell size, covering every map.
  double cell = 0.0;
  Eigen::Vector2d lo = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
  Eigen::Vector2d hi = -lo;
  for (const auto& [map, t] : maps) {
    if (map.width == 0 || map.height == 0) {
      continue;
    }
    if (cell == 0.0) {
      cell = map.cell_size;
    }
    const Eigen::Vector2d size = Eigen::Vector2d(map.width, map.height) * map.cell_size;
    for (const Eigen::Vector2d corner :
         {Eigen::Vector2d(0, 0), Eigen::Vector2d(size.x(), 0), Eigen::Vector2d(0, size.y()),
          size}) {
      const Eigen::Vector2d p = t.apply_xy(map.origin + corner);
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
  }
  if (cell == 0.0) {
    out.latest.cell_size = out.previous.cell_size = kDefaultCell;
    return out;
  }
  HeightMap& latest = out.latest;
  latest.cell_size = cell;
  latest.origin = (lo / cell).array().floor().matrix() * cell;
  latest.width = static_cast<int>(std::ceil((hi.x() - latest.origin.x()) / cell));
  latest.height = static_cast<int>(std::ceil((hi.y() - latest.origin.y()) / cell));
  latest.heights.assign(static_cast<std::size_t>(latest.width) *
                            static_cast<std::size_t>(latest.height),
                        std::numeric_limits<float>::quiet_NaN());
  out.previous = latest;
  out.visit.assign(latest.heights.size(), 0);

  std::vector<MapTransform> inverses;
  for (const auto& entry : maps) {
    inverses.push_back(entry.second.inverse());
  }
  for (int y = 0; y < latest.height; ++y) {
    for (int x = 0; x < latest.width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(latest.width) +
                            static_cast<std::size_t>(x);
      const Eigen::Vector2d center = latest.origin + Eigen::Vector2d(x + 0.5, y + 0.5) * cell;
      int found = 0;
      for (std::size_t k = maps.size(); k-- > 0 && found < 2;) {
        const HeightMap& map = maps[k].first;
        if (map.width == 0) {
          continue;
        }
        const Eigen::Vector2d f = (inverses[k].apply_xy(center) - map.origin) / map.cell_size;
        const int mx = static_cast<int>(std::floor(f.x()));
        const int my = static_cast<int>(std::floor(f.y()));
        if (mx < 0 || my < 0 || mx >= map.width || my >= map.height || !map.has_data(mx, my)) {
          continue;
        }
        const float value =
            map.at(mx, my) + (heights ? static_cast<float>(maps[k].second.translation.z()) : 0.0f);
        if (found == 0) {
          latest.heights[i] = value;
          out.visit[i] = static_cast<int>(k) + 1;
        } else {
          out.previous.heights[i] = value;
        }
        ++found;
      }
    }
  }
  return out;
}

std::string format_fit(const SiteVisit& v) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out.precision(9);
  const MapTransform& t = v.site_from_map;
  out << v.package.generic_string() << ',' << v.recorded << ',' << t.yaw * 180.0 / kPi << ','
      << t.translation.x() << ',' << t.translation.y() << ',' << t.translation.z();
  if (v.fit) {
    out.precision(4);
    const RegistrationResult& f = *v.fit;
    out << ',' << (f.used_prior ? 1 : 0) << ',' << f.peak << ',' << f.rival_ratio << ','
        << f.overlap << ',' << f.inliers_10cm << ',' << f.inliers_30cm << ','
        << f.median_distance;
  } else {
    out << ",,,,,,,";
  }
  return out.str();
}

}  // namespace

std::optional<std::string> recorded_time(const std::string& session) {
  const auto digits = [&](std::size_t at, std::size_t n) {
    return std::all_of(session.begin() + static_cast<std::ptrdiff_t>(at),
                       session.begin() + static_cast<std::ptrdiff_t>(at + n),
                       [](char c) { return c >= '0' && c <= '9'; });
  };
  for (std::size_t i = 0; i + 15 <= session.size(); ++i) {
    if (digits(i, 8) && session[i + 8] == '-' && digits(i + 9, 6)) {
      return session.substr(i, 15);
    }
  }
  return std::nullopt;
}

Site::Site(std::filesystem::path dir) : dir_(std::move(dir)) {
  std::filesystem::create_directories(dir_);
  std::ifstream in(dir_ / site_file::kVisits);
  std::string line;
  if (!std::getline(in, line)) {
    return;
  }
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    const auto f = split(line);
    if (f.size() != 13) {
      throw std::runtime_error("site: bad line in " + (dir_ / site_file::kVisits).string() +
                               ": " + line);
    }
    SiteVisit v;
    v.package = std::filesystem::path(f[0]);
    v.recorded = f[1];
    v.site_from_map.yaw = number(f[2]) * kPi / 180.0;
    v.site_from_map.translation = {number(f[3]), number(f[4]), number(f[5])};
    if (!f[6].empty()) {
      RegistrationResult fit;
      fit.reference_from_map = v.site_from_map;
      fit.used_prior = f[6] == "1";
      fit.peak = number(f[7]);
      fit.rival_ratio = number(f[8]);
      fit.overlap = number(f[9]);
      fit.inliers_10cm = number(f[10]);
      fit.inliers_30cm = number(f[11]);
      fit.median_distance = number(f[12]);
      fit.accepted = true;
      v.fit = fit;
    }
    visits_.push_back(v);
  }
}

std::filesystem::path Site::package_dir(const SiteVisit& visit) const {
  return visit.package.is_absolute() ? visit.package : dir_ / visit.package;
}

void Site::save() const {
  std::ofstream out(dir_ / site_file::kVisits, std::ios::binary);
  out << kHeader << '\n';
  for (const SiteVisit& v : visits_) {
    out << format_fit(v) << '\n';
  }
  if (!out) {
    throw std::runtime_error("site: cannot write " + (dir_ / site_file::kVisits).string());
  }
}

namespace {

void require_site_maps(const std::filesystem::path& package) {
  for (const char* file : {package_file::kFeatures, package_file::kTerrain}) {
    if (!std::filesystem::is_regular_file(package / file)) {
      throw std::runtime_error("site: " + (package / file).string() +
                               " is missing (run the surface, ground and terrain stages)");
    }
  }
}

// A string value from a package's manifest.json ("" if it has none): a
// plain lookup, enough for the flat string fields the build writes.
std::string manifest_string(const std::filesystem::path& package, const std::string& key) {
  std::ifstream in(package / package_file::kManifest);
  const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  const std::string marker = "\"" + key + "\": \"";
  const std::size_t at = text.find(marker);
  if (at == std::string::npos) {
    return {};
  }
  const std::size_t from = at + marker.size();
  const std::size_t to = text.find('"', from);
  return to == std::string::npos ? std::string() : text.substr(from, to - from);
}

RegistrationInput registration_input(const std::filesystem::path& package, MapPackage& map) {
  RegistrationInput input;
  input.points = map.occupied_centers();
  input.features = load_height_map(package / package_file::kFeatures);
  input.terrain = load_height_map(package / package_file::kTerrain);
  return input;
}

}  // namespace

RegistrationResult Site::locate(const std::filesystem::path& package,
                                const RegistrationConfig& config, std::ostream& log) const {
  if (visits_.empty()) {
    throw std::runtime_error("site: " + dir_.string() + " has no visits to line up with");
  }
  require_site_maps(package);
  MapPackage map(package, log);
  return fit(package, map, registration_input(package, map), config, log);
}

RegistrationResult Site::add(const std::filesystem::path& package, const RegistrationConfig& config,
                             std::ostream& log, bool force) {
  if (package.generic_string().find(',') != std::string::npos) {
    throw std::runtime_error("site: package paths can't contain commas: " + package.string());
  }
  require_site_maps(package);
  MapPackage map(package, log);

  SiteVisit visit;
  // Kept relative to the site when it's inside it, so the site can move.
  const auto absolute = std::filesystem::absolute(package).lexically_normal();
  const auto relative = absolute.lexically_relative(std::filesystem::absolute(dir_));
  visit.package = !relative.empty() && *relative.begin() != ".." ? relative : absolute;
  visit.recorded = recorded_time(map.metadata().session).value_or("");
  for (const SiteVisit& v : visits_) {
    if (std::filesystem::exists(package_dir(v)) &&
        std::filesystem::equivalent(package_dir(v), package)) {
      throw std::runtime_error("site: " + package.string() + " is already a visit");
    }
  }

  RegistrationResult result;
  if (visits_.empty() && load_site_anchor(dir_)) {
    // Its frame is east-north-up at the anchor: there's nothing to register
    // against yet, so the walk's AR session must already be placed in it,
    // against the public layers (vg_site place, public_placement.hpp) or by
    // relocalization.
    const std::string frame = manifest_string(package, "tracking_frame");
    const std::optional<MapTransform> session = relocalized_placement(frame);
    if (!session) {
      throw std::runtime_error(
          "site: " + dir_.string() + " was seeded from public data and " + package.string() +
          "'s AR session isn't placed in it yet: place it first (vg_site place <site_dir> "
          "<package>, with a walk that saw a corner of the house)");
    }
    result.accepted = true;
    result.reference_from_map = *session;
    visit.site_from_map = *session;
    log << "site: " << package.string()
        << " is the first visit of a seeded site: placed where its AR session was placed"
        << std::endl;
  } else if (visits_.empty()) {
    result.accepted = true;
    log << "site: " << package.string() << " is the first visit: it sets the site's frame"
        << std::endl;
  } else {
    const RegistrationInput input = registration_input(package, map);
    // Recorded in the same tracking session as a visit already here: its
    // poses are in that visit's frame, so it's placed as that visit, if it
    // fits there (a tracker can still jump within a session).
    const std::string frame = manifest_string(package, "tracking_frame");
    const SiteVisit* same = nullptr;
    for (const SiteVisit& v : visits_) {
      if (config.use_tracking_frame && !frame.empty() &&
          manifest_string(package_dir(v), "tracking_frame") == frame) {
        same = &v;
        break;
      }
    }
    // Its tracking session's placement: a visit's of the same session, else
    // where relocalization placed the session.
    std::optional<MapTransform> session;
    std::string session_source;
    bool relocalized = false;
    if (same != nullptr) {
      session = same->site_from_map;
      session_source = "the same tracking session as " + same->package.generic_string();
    } else if (config.use_tracking_frame) {
      session = relocalized_placement(frame);
      session_source = "a tracking session relocalization placed";
      relocalized = session.has_value();
    }
    if (session) {
      result = fit(package, map, input, config, log, *session,
                   relocalized && config.refine_relocalized);
      if (result.accepted || !result.judged) {
        // Too little to judge isn't evidence against the tracking session.
        log << "site: " << package.string() << " was recorded in " << session_source
            << ": placed in its frame"
            << (result.judged ? "" : " (too little to check the fit there)") << std::endl;
        result.accepted = true;
        result.problem.clear();
      } else {
        log << "site: " << package.string() << " was recorded in " << session_source
            << " but doesn't fit well in its frame (" << result.problem << "); searching"
            << std::endl;
        RegistrationResult searched = fit(package, map, input, config, log);
        // A relocalized session was placed by the user, confirming it over
        // the camera (from a landmark, or relocalization's candidate): a
        // search may only refine that, not overrule it. yard7 (2026-12-11):
        // a confirmed landmark placement, right by every landmark fix since,
        // was replaced by a search's wrong one 14 degrees and 2.4 m off.
        const double apart_m =
            (searched.reference_from_map.translation - session->translation).norm();
        const double apart_rad =
            std::abs(std::remainder(searched.reference_from_map.yaw - session->yaw, 2.0 * kPi));
        const bool overrules = relocalized && (apart_m > config.max_refine_move ||
                                               apart_rad > config.max_refine_turn_deg * kPi / 180.0);
        if (searched.accepted && overrules) {
          log << "site: " << package.string() << ": the search's placement is " << apart_m
              << " m and " << apart_rad * 180.0 / kPi
              << " deg from where the user confirmed the session: kept the confirmed one"
              << std::endl;
          result.reference_from_map = *session;
          result.accepted = true;
          result.problem.clear();
        } else if (searched.accepted) {
          // A placement that fits convincingly elsewhere: the tracker jumped.
          result = searched;
        } else {
          // Nothing fits better: the session is still the best evidence of
          // where the walk is (D17). On a yard with little standing on it the
          // fit at 30 cm is weak everywhere (measured 2026-11-21: 48% in the
          // session's frame, 49% at the best other placement, 2.5 m off).
          log << "site: " << package.string() << ": no other placement fits convincingly ("
              << searched.problem << "): placed by its tracking session" << std::endl;
          result.reference_from_map = *session;  // Not a refinement that wandered.
          result.accepted = true;
          result.problem.clear();
        }
      }
    } else {
      result = fit(package, map, input, config, log);
    }
    visit.site_from_map = result.reference_from_map;
    visit.fit = result;
    if (!result.accepted) {
      log << "site: " << (force ? "adding anyway (forced): " : "not added: ") << result.problem
          << std::endl;
      if (!force) {
        return result;
      }
    }
  }

  // Oldest first; visits with no known time keep the order added, last.
  const auto at = std::find_if(visits_.begin(), visits_.end(), [&](const SiteVisit& v) {
    return !visit.recorded.empty() && (v.recorded.empty() || v.recorded > visit.recorded);
  });
  visits_.insert(at, visit);
  save();
  return result;
}

RegistrationInput Site::visit_input(std::size_t visit, std::ostream& log) const {
  return reference(log, [visit](std::size_t i) { return i == visit; }).input;
}

StructureLayer Site::make_structure_layer(std::ostream& log,
                                          const StructureConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto current = dir_ / site_file::kCurrent;
  const auto load = [](const std::filesystem::path& path) {
    return std::filesystem::is_regular_file(path) ? load_height_map(path) : HeightMap{};
  };
  const HeightMap semantic = load(current / package_file::kSemantic);
  const HeightMap features = load(current / package_file::kFeatures);
  const HeightMap ground =
      load(dir_ / ground_layer_file::kDir / ground_layer_file::kHeights);
  std::vector<WalkRooflines> walks;
  std::size_t rays = 0;
  for (const SiteVisit& v : visits_) {
    const auto file = package_dir(v) / package_file::kRooflines;
    if (!std::filesystem::is_regular_file(file)) continue;
    WalkRooflines w;
    w.walk = v.package.filename().string();
    for (const RooflineRay& r : load_roofline_rays(file)) w.rays.push_back(to_site(r, v.site_from_map));
    rays += w.rays.size();
    walks.push_back(std::move(w));
  }
  const auto dir = dir_ / structure_layer_file::kDir;
  const std::vector<GroundEdit> edits = load_ground_edits(dir / structure_layer_file::kEdits);
  // The walls from the walks' 3D maps (part 2); none found (no walk looked
  // at a wall), the semantic map's structure cells as before.
  std::vector<Facade> walls;
  WallColumns columns;
  if (config.walls == StructureConfig::Walls::Voxels && ground.width > 0) {
    std::vector<std::vector<Eigen::Vector3d>> points;
    for (const SiteVisit& v : visits_) {
      std::ostringstream quiet;
      try {
        MapPackage package(package_dir(v), quiet);
        std::vector<Eigen::Vector3d> walk = package.occupied_centers();
        for (Eigen::Vector3d& q : walk) q = v.site_from_map.apply(q);
        points.push_back(std::move(walk));
      } catch (const std::exception& e) {
        log << "structures: " << v.package.string() << ": no 3D map (" << e.what() << ")"
            << std::endl;
      }
    }
    columns = wall_columns(points, ground, config.wall);
    walls = find_walls(columns, semantic, config.wall);
    std::size_t raised = 0;
    for (const Facade& f : walls) raised += f.kind == Facade::Kind::Raised ? 1 : 0;
    log << "structures: " << walls.size() << " walls from the walks' 3D maps (" << raised
        << " raised: a deck or porch)"
        << (walls.empty() ? "; none: facades from the semantic map's structure cells" : "")
        << std::endl;
  }
  const bool walls_from_voxels = !walls.empty();
  const StructureLayer layer =
      walls.empty() ? estimate_structures(semantic, ground, features, walks, config, edits)
                    : estimate_structures(std::move(walls), ground, features, walks, config, edits,
                                          &columns);

  std::filesystem::create_directories(dir);
  std::size_t traced = 0, depth = 0, unknown = 0, edited = 0, carved = 0;
  {
    std::ofstream out(dir / structure_layer_file::kFacades);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "id,a_x,a_y,b_x,b_y,length_m,cells,height_m,traced_or_edited_m,depth_m,unknown_m,"
           "kind,fill_low,fill_mid,fill_top,roof_m\n";
    for (std::size_t i = 0; i < layer.facades.size(); ++i) {
      const Facade& f = layer.facades[i];
      double top = 0.0, t = 0.0, d = 0.0, u = 0.0, roof = 0.0;
      for (const FacadeStretch& st : layer.stretches[i]) {
        const double len = st.s_to - st.s_from;
        top = std::max(top, st.height);
        roof = std::max(roof, st.roof);
        (st.source == FacadeStretch::Source::Unknown ? u
         : st.source == FacadeStretch::Source::Depth ? d
                                                     : t) += len;
      }
      out << f.id << ',' << f.a.x() << ',' << f.a.y() << ',' << f.b.x() << ',' << f.b.y() << ','
          << f.length() << ',' << f.cells << ',' << top << ',' << t << ',' << d << ',' << u
          << ',' << facade_kind_name(f.kind) << ',' << f.fill_low << ',' << f.fill_mid << ','
          << f.fill_top << ',' << roof << '\n';
    }
  }
  {
    std::ofstream out(dir / structure_layer_file::kStretches);
    out.imbue(std::locale::classic());
    out.precision(6);
    out << "facade,s_from_m,s_to_m,source,height_m,q25_m,q75_m,hits,walks,depth_height_m,edit,"
           "roof_m,roof_back_m,rays\n";
    for (std::size_t i = 0; i < layer.facades.size(); ++i) {
      for (const FacadeStretch& st : layer.stretches[i]) {
        out << layer.facades[i].id << ',' << st.s_from << ',' << st.s_to << ','
            << stretch_source_name(st.source) << ',' << st.height << ',' << st.q25 << ','
            << st.q75 << ',' << st.hits << ',' << st.walks << ',' << st.depth_height << ','
            << st.edit << ',' << st.roof << ',' << st.roof_back << ',' << st.rays << '\n';
        (st.source == FacadeStretch::Source::Carved   ? carved
         : st.source == FacadeStretch::Source::Traced ? traced
         : st.source == FacadeStretch::Source::Depth  ? depth
         : st.source == FacadeStretch::Source::Edited ? edited
                                                      : unknown) += 1;
      }
    }
  }
  {
    std::ofstream out(dir / structure_layer_file::kInfo);
    out.imbue(std::locale::classic());
    out << "{\n  \"layer\": \"structures\",\n  \"facades\": " << layer.facades.size()
        << ",\n  \"walks_with_rooflines\": " << walks.size() << ",\n  \"rays\": " << rays
        << ",\n  \"stretch_m\": " << config.bin << ",\n  \"stretches\": {\"traced\": " << traced
        << ", \"depth\": " << depth << ", \"edited\": " << edited << ", \"unknown\": "
        << unknown << "},\n  \"edits\": " << edits.size() << ",\n  \"removed_facades\": "
        << layer.removed.size() << "\n}\n";
  }
  // Where to stand to trace what's unknown or doubtful (3.3).
  const auto state = load(dir_ / ground_layer_file::kDir / ground_layer_file::kState);
  const std::vector<Station> stations = plan_stations(layer, state);
  {
    std::ofstream out(dir / structure_layer_file::kStations);
    out.imbue(std::locale::classic());
    out.precision(6);
    out << "station,x,y,heading_deg,distance_m,look_up_deg,expected_m,facade,s_from_m,s_to_m,"
           "reason" << std::endl;
    for (const Station& s : stations) {
      out << s.id << ',' << s.position.x() << ',' << s.position.y() << ','
          << s.heading * 180.0 / kPi << ',' << s.distance << ',' << s.look_up * 180.0 / kPi
          << ',' << s.expected << ',' << s.facade << ',' << s.s_from << ',' << s.s_to << ','
          << s.reason << std::endl;
    }
  }
  log << "structures: " << stations.size() << " stations to trace from -> "
      << structure_layer_file::kDir << "/" << structure_layer_file::kStations << std::endl;
  // The wall walk (part 2, S3): along the walls that still need seeing.
  // With no walls from the 3D maps, the boundary's structure edges along the
  // semantic map's facades.
  const std::vector<WallWalkLeg> legs =
      walls_from_voxels ? plan_wall_walk(layer, state, ground)
                        : plan_boundary_walk(load_site_layers(dir_).boundary, layer, state, ground);
  {
    std::ofstream out(dir / structure_layer_file::kWallWalk);
    out.imbue(std::locale::classic());
    out.precision(6);
    out << "leg,facade,x,y,z\n";
    double walk = 0.0;
    for (std::size_t i = 0; i < legs.size(); ++i) {
      walk += legs[i].length();
      for (const Eigen::Vector3d& p : legs[i].points) {
        out << i + 1 << ',' << legs[i].facade << ',' << p.x() << ',' << p.y() << ',' << p.z()
            << '\n';
      }
    }
    log << "structures: a wall walk of " << legs.size() << " legs, " << walk << " m -> "
        << structure_layer_file::kDir << "/" << structure_layer_file::kWallWalk << std::endl;
  }
  log << "structures: " << layer.facades.size() << " facades from " << walks.size()
      << " walks' rooflines (" << rays << " rays); stretches of " << config.bin << " m: "
      << carved << " carved, " << traced << " traced, " << depth << " from depth, " << edited
      << " edited, " << unknown << " unknown -> "
      << structure_layer_file::kDir << "/ (" << seconds_since(start) << " s)" << std::endl;
  // The model shows the structures (model(): from the files just written).
  write_model(log);
  return layer;
}

LocalizabilityMap Site::make_localizability_layer(std::ostream& log,
                                                 const LocalizabilityConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  // Each visit's day; one with no recorded time is a day of its own.
  std::vector<std::string> day(visits_.size());
  std::vector<std::string> days;
  for (std::size_t i = 0; i < visits_.size(); ++i) {
    day[i] = visits_[i].recorded.size() >= 8 ? visits_[i].recorded.substr(0, 8)
                                             : "visit-" + std::to_string(i);
    if (std::find(days.begin(), days.end(), day[i]) == days.end()) days.push_back(day[i]);
  }
  if (days.size() < 2) {
    throw std::runtime_error("site: localizability needs walks from two days or more");
  }
  // The grid: the whole site's features.
  const SiteReference whole = this->reference(log);
  const HeightMap& f = whole.input.features;
  const double spacing = config.spacing > 0.0 ? config.spacing : 2.0;
  const int width = std::max(1, static_cast<int>(std::ceil(f.width * f.cell_size / spacing)));
  const int height = std::max(1, static_cast<int>(std::ceil(f.height * f.cell_size / spacing)));
  LocalizabilityMap map;
  for (const std::string& d : days) {
    const SiteReference others =
        this->reference(log, [&](std::size_t i) { return day[i] != d; });
    for (std::size_t v = 0; v < visits_.size(); ++v) {
      if (day[v] != d) continue;
      const RegistrationInput walk = visit_input(v, log);
      auto patches = try_patches(others.input, walk, patch_centers(walk.features, f.origin, config),
                                 config);
      for (auto& p : patches) {
        p.source = static_cast<int>(v);
        map.patches.push_back(p);
      }
    }
  }
  map.scores = patch_scores(map.patches, f.origin, width, height, config);
  const auto dir = dir_ / "layers" / "localizability";
  std::filesystem::create_directories(dir);
  save_height_map(map.scores, dir / "localizability.asc");
  std::ofstream csv(dir / "patches.csv");
  csv.imbue(std::locale::classic());
  csv << "x,y,walk,tried,right,rival_ratio,inliers_30cm,score\n";
  int tried = 0;
  int right = 0;
  for (const LocalizabilityPatch& p : map.patches) {
    csv << p.center.x() << ',' << p.center.y() << ','
        << (p.source >= 0 ? visits_[static_cast<std::size_t>(p.source)].recorded : std::string())
        << ',' << p.tried << ',' << p.right << ','
        << p.rival_ratio << ',' << p.inliers_30cm << ',' << p.score << '\n';
    tried += p.tried ? 1 : 0;
    right += p.right ? 1 : 0;
  }
  log << "site: localizability of " << map.patches.size() << " patches (" << tried
      << " with enough to match, " << right << " placed right) in " << seconds_since(start)
      << " s, to " << dir.string() << std::endl;
  return map;
}

SiteReference Site::reference(std::ostream& log) const {
  return reference(log, [](std::size_t) { return true; });
}

SiteReference Site::reference(std::ostream& log,
                              const std::function<bool(std::size_t)>& include) const {
  SiteReference out;
  std::vector<std::pair<HeightMap, MapTransform>> features;
  std::vector<std::pair<HeightMap, MapTransform>> terrains;
  for (std::size_t i = 0; i < visits_.size(); ++i) {
    const SiteVisit& v = visits_[i];
    if (!include(i)) {
      out.visit_geo.emplace_back();
      continue;
    }
    const auto dir = package_dir(v);
    MapPackage earlier(dir, log);
    out.visit_geo.push_back(earlier.metadata().geo);
    for (const Eigen::Vector3d& p : earlier.occupied_centers()) {
      out.input.points.push_back(v.site_from_map.apply(p));
    }
    features.emplace_back(load_height_map(dir / package_file::kFeatures), v.site_from_map);
    terrains.emplace_back(load_height_map(dir / package_file::kTerrain), v.site_from_map);
  }
  out.input.features = resample(features, false).latest;
  out.input.terrain = resample(terrains, true).latest;
  return out;
}

namespace {

// East and north (m) of a GPS position from a visit's world origin, in that
// visit's world frame (enu = Rz(heading) world).
Eigen::Vector2d visit_world_of_gps(const GeoReference& visit, double latitude, double longitude) {
  constexpr double kMetersPerDegree = 111'320.0;
  const Eigen::Vector2d enu(
      (longitude - visit.longitude) * kMetersPerDegree * std::cos(visit.latitude * kPi / 180.0),
      (latitude - visit.latitude) * kMetersPerDegree);
  return Eigen::Rotation2Dd(-visit.heading) * enu;
}

}  // namespace

std::optional<Eigen::Vector2d> site_position_of_gps(
    const std::vector<SiteVisit>& visits,
    const std::vector<std::optional<GeoReference>>& visit_geo, double latitude,
    double longitude) {
  std::optional<Eigen::Vector2d> best;
  double best_sigma = 0.0;
  for (std::size_t i = 0; i < visits.size() && i < visit_geo.size(); ++i) {
    const auto& geo = visit_geo[i];
    if (!geo || !std::isfinite(geo->heading_sigma)) {
      continue;
    }
    if (!best || geo->heading_sigma < best_sigma) {
      best = visits[i].site_from_map.apply_xy(visit_world_of_gps(*geo, latitude, longitude));
      best_sigma = geo->heading_sigma;
    }
  }
  return best;
}

RegistrationPrior Site::gps_prior(const SiteReference& reference,
                                  const std::optional<GeoReference>& geo,
                                  const RegistrationConfig& config) const {
  RegistrationPrior prior;
  if (!config.use_gps || !geo || !std::isfinite(geo->heading_sigma)) {
    return prior;
  }
  for (std::size_t i = 0; i < visits_.size() && i < reference.visit_geo.size(); ++i) {
    const SiteVisit& v = visits_[i];
    const auto& other = reference.visit_geo[i];
    if (!other || !std::isfinite(other->heading_sigma)) {
      continue;
    }
    const double sigma = std::hypot(geo->heading_sigma, other->heading_sigma);
    if (!prior.yaw || sigma < prior.yaw_sigma) {
      prior.yaw = v.site_from_map.yaw + geo->heading - other->heading;
      prior.yaw_sigma = sigma;
      // The map's origin in the visit's frame, then the site's.
      prior.origin =
          v.site_from_map.apply_xy(visit_world_of_gps(*other, geo->latitude, geo->longitude));
      prior.origin_sigma = config.gps_position_sigma;
    }
  }
  return prior;
}

RegistrationResult Site::fit(const std::filesystem::path& package, MapPackage& map,
                             const RegistrationInput& input, const RegistrationConfig& config,
                             std::ostream& log, const std::optional<MapTransform>& known,
                             bool refine) const {
  const auto start = std::chrono::steady_clock::now();
  const SiteReference site_reference = this->reference(log);
  const RegistrationInput& reference = site_reference.input;
  const RegistrationPrior prior = gps_prior(site_reference, map.metadata().geo, config);

  if (known && refine) {
    RegistrationResult result = refine_alignment(reference, input, *known, config);
    log << "site: " << package.string() << " refined from where relocalization placed it: moved "
        << result.moved << " m, turned " << result.turned * 180.0 / kPi << " deg; overlap "
        << 100.0 * result.overlap << "%, of it within 10 cm " << 100.0 * result.inliers_10cm
        << "%, within 30 cm " << 100.0 * result.inliers_30cm << "%, median "
        << 100.0 * result.median_distance << " cm (" << seconds_since(start) << " s)" << std::endl;
    if (result.judged && (result.moved > config.max_refine_move ||
                          std::abs(result.turned) > config.max_refine_turn_deg * kPi / 180.0)) {
      std::ostringstream problem;
      problem << "refining moved it " << result.moved << " m and turned it "
              << result.turned * 180.0 / kPi << " deg from where relocalization placed it";
      result.problem = problem.str();
      result.accepted = false;
    }
    return result;
  }
  if (known) {
    const RegistrationResult result = evaluate_alignment(reference, input, *known, config);
    log << "site: " << package.string() << " checked in its tracking session's frame: overlap "
        << 100.0 * result.overlap << "%, of it within 10 cm " << 100.0 * result.inliers_10cm
        << "%, within 30 cm " << 100.0 * result.inliers_30cm << "%, median "
        << 100.0 * result.median_distance << " cm (" << seconds_since(start) << " s)" << std::endl;
    return result;
  }
  const RegistrationResult result = register_map(reference, input, config, prior);
  const MapTransform& t = result.reference_from_map;
  log << "site: " << package.string() << " -> yaw " << t.yaw * 180.0 / kPi << " deg, shift ("
      << t.translation.x() << ", " << t.translation.y() << ", " << t.translation.z()
      << ") m; heading " << (result.used_prior ? "searched near GPS" : "searched all round")
      << ", peak " << result.peak;
  if (result.rival_ratio > 0.0) {
    log << ", lines up " << result.rival_ratio << "x as well as turned "
        << result.rival_yaw * 180.0 / kPi << " deg";
  }
  log << "; overlap " << 100.0 * result.overlap << "%, of it within 10 cm "
      << 100.0 * result.inliers_10cm << "%, within 30 cm " << 100.0 * result.inliers_30cm
      << "%, median " << 100.0 * result.median_distance << " cm (" << seconds_since(start) << " s)"
      << std::endl;
  return result;
}

void Site::make_maps(std::ostream& log, const CanopyConfig& canopy_config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto out = dir_ / site_file::kCurrent;
  std::filesystem::create_directories(out);
  for (const auto& [file, heights] : kMaps) {
    std::vector<std::pair<HeightMap, MapTransform>> maps;
    for (const SiteVisit& v : visits_) {
      const auto path = package_dir(v) / file;
      maps.emplace_back(
          std::filesystem::is_regular_file(path) ? load_height_map(path) : HeightMap{},
          v.site_from_map);
    }
    const Layered layered = resample(maps, heights);
    save_height_map(layered.latest, out / file);
    if (std::string(file) != package_file::kSurface) {
      continue;
    }
    HeightMap visit = layered.latest;
    HeightMap changes = layered.latest;
    for (std::size_t i = 0; i < visit.heights.size(); ++i) {
      visit.heights[i] = layered.visit[i] > 0 ? static_cast<float>(layered.visit[i])
                                              : std::numeric_limits<float>::quiet_NaN();
      changes.heights[i] = layered.latest.heights[i] - layered.previous.heights[i];
    }
    save_height_map(visit, out / site_file::kVisit);
    save_height_map(changes, out / site_file::kChanges);
  }
  // The canopy: every visit's sky evidence in the site frame, together.
  std::optional<SkyEvidence> sky;
  for (const SiteVisit& v : visits_) {
    const auto path = package_dir(v) / package_file::kSky;
    if (std::filesystem::is_regular_file(path)) {
      const SkyEvidence evidence = load_sky(path);
      if (!sky) {
        sky.emplace(evidence.cell_size());
      }
      sky->add(evidence, v.site_from_map);
    }
  }
  if (sky) {
    const Canopy canopy =
        make_canopy(*sky, load_height_map(out / package_file::kTerrain), canopy_config);
    save_height_map(canopy.bottom, out / package_file::kCanopy);
    save_height_map(canopy.top, out / package_file::kCanopyTop);
    save_voxels_ply(canopy.cells, canopy.cell_size, out / package_file::kCanopyCells);
    log << "site: canopy " << canopy.cells.size() << " cells of " << canopy.observed
        << " judged, from " << sky->frames() << " labeled frames" << std::endl;
  }
  write_model(log);
  log << "site: " << visits_.size() << " visits -> " << site_file::kCurrent << "/ ("
      << seconds_since(start) << " s)" << std::endl;
}

std::vector<MeshPart> Site::model() const {
  const auto dir = dir_ / site_file::kCurrent;
  const auto load = [&](const char* file) {
    const auto path = dir / file;
    return std::filesystem::is_regular_file(path) ? load_height_map(path) : HeightMap{};
  };
  const HeightMap surface = load(package_file::kSurface);
  const HeightMap semantic = load(package_file::kSemantic);
  const HeightMap terrain = load(package_file::kTerrain);
  // Its underside, over the terrain: what's measured (the top is only an
  // upper bound; see sky.hpp).
  HeightMap canopy = load(package_file::kCanopy);

  // other's value at the center of map's cell (x, y), NaN if none (the maps'
  // grids may cover different extents).
  const auto sample = [](const HeightMap& map, const HeightMap& other, int x, int y) {
    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    if (other.width == 0) {
      return kNone;
    }
    const Eigen::Vector2d p =
        map.origin + (Eigen::Vector2d(x, y).array() + 0.5).matrix() * map.cell_size;
    const Eigen::Vector2d q = (p - other.origin) / other.cell_size;
    const int ox = static_cast<int>(std::floor(q.x()));
    const int oy = static_cast<int>(std::floor(q.y()));
    return ox >= 0 && oy >= 0 && ox < other.width && oy < other.height ? other.at(ox, oy) : kNone;
  };
  const auto rgba = [](const std::array<std::uint8_t, 3>& c) {
    return Rgba{c[0], c[1], c[2], 255};
  };

  std::vector<MeshPart> parts(2);
  parts[0].name = "surface";
  parts[0].mesh = mesh_from_height_map(surface, [&](int x, int y) {
    const float v = sample(surface, semantic, x, y);
    const auto c = v >= 0.0f && v < static_cast<float>(kSemanticClasses)
                       ? static_cast<SemanticClass>(static_cast<int>(v))
                       : SemanticClass::Unknown;
    return rgba(semantic_class_color(c));
  });

  for (int y = 0; y < canopy.height; ++y) {
    for (int x = 0; x < canopy.width; ++x) {
      float& h = canopy.heights[static_cast<std::size_t>(y) * static_cast<std::size_t>(canopy.width) +
                                static_cast<std::size_t>(x)];
      h += sample(canopy, terrain, x, y);  // NaN where there's no terrain.
    }
  }
  parts[1].name = "canopy";
  parts[1].opacity = 0.45f;
  parts[1].double_sided = true;
  const Rgba leaves = rgba(semantic_class_color(SemanticClass::Tree));
  parts[1].mesh = mesh_from_height_map(canopy, [&](int, int) { return leaves; });

  // With a ground layer: its clean ground, what stands on it, and the
  // boundary, in place of the latest walk's surface.
  const auto layer_dir = dir_ / ground_layer_file::kDir;
  if (!std::filesystem::is_regular_file(layer_dir / ground_layer_file::kHeights) ||
      !std::filesystem::is_regular_file(layer_dir / ground_layer_file::kState)) {
    return parts;
  }
  HeightMap ground = load_height_map(layer_dir / ground_layer_file::kHeights);
  const HeightMap state = load_height_map(layer_dir / ground_layer_file::kState);
  if (state.width != ground.width || state.height != ground.height) {
    return parts;
  }
  // Unknown holes get heights from around them, for showing only.
  std::vector<char> hole(ground.heights.size(), 0);
  for (std::size_t i = 0; i < hole.size(); ++i) {
    hole[i] = state.heights[i] == static_cast<float>(GroundState::Unknown) &&
              std::isnan(ground.heights[i]);
  }
  std::vector<std::uint8_t> filled(ground.heights.size(), 0);
  fill_height_holes(ground, hole, filled);

  const auto class_color = [&](const HeightMap& map, int x, int y) {
    const float v = sample(map, semantic, x, y);
    const auto c = v >= 0.0f && v < static_cast<float>(kSemanticClasses)
                       ? static_cast<SemanticClass>(static_cast<int>(v))
                       : SemanticClass::Ground;
    return semantic_class_color(c);
  };
  MeshPart ground_part;
  ground_part.name = "ground";
  ground_part.mesh = mesh_from_height_map(ground, [&](int x, int y) {
    switch (static_cast<GroundState>(static_cast<int>(state.at(x, y)))) {
      case GroundState::Filled: {  // A lighter tint: inferred.
        const auto c = class_color(ground, x, y);
        return Rgba{static_cast<std::uint8_t>(c[0] + (255 - c[0]) * 3 / 10),
                    static_cast<std::uint8_t>(c[1] + (255 - c[1]) * 3 / 10),
                    static_cast<std::uint8_t>(c[2] + (255 - c[2]) * 3 / 10), 255};
      }
      case GroundState::Covered:
        return Rgba{90, 80, 70, 255};
      case GroundState::Unknown:
        return Rgba{250, 220, 40, 255};  // A place to go and look.
      default:
        return rgba(class_color(ground, x, y));
    }
  });

  // What stands on the ground: the surface where it's over the ground, and
  // the cells around it at the ground's height (its sides).
  constexpr float kStandsAbove = 0.1f;
  HeightMap objects = surface;
  std::vector<char> standing(objects.heights.size(), 0);
  for (int y = 0; y < surface.height; ++y) {
    for (int x = 0; x < surface.width; ++x) {
      const float g = sample(surface, ground, x, y);
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(surface.width) +
                            static_cast<std::size_t>(x);
      // Seen from above as ground, it's the ground's own texture (soil, mulch).
      const float seen = sample(surface, semantic, x, y);
      const bool ground_seen = seen == static_cast<float>(SemanticClass::Ground);
      standing[i] = !std::isnan(g) && !ground_seen && surface.has_data(x, y) &&
                    surface.at(x, y) > g + kStandsAbove;
    }
  }
  for (int y = 0; y < surface.height; ++y) {
    for (int x = 0; x < surface.width; ++x) {
      const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(surface.width) +
                            static_cast<std::size_t>(x);
      if (standing[i]) {
        continue;
      }
      bool beside = false;
      for (int dy = -1; dy <= 1 && !beside; ++dy) {
        for (int dx = -1; dx <= 1 && !beside; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          beside = nx >= 0 && ny >= 0 && nx < surface.width && ny < surface.height &&
                   standing[static_cast<std::size_t>(ny) * static_cast<std::size_t>(surface.width) +
                            static_cast<std::size_t>(nx)];
        }
      }
      objects.heights[i] = beside ? sample(surface, ground, x, y)
                                  : std::numeric_limits<float>::quiet_NaN();
    }
  }
  MeshPart objects_part;
  objects_part.name = "objects";
  objects_part.mesh = mesh_from_height_map(
      objects, [&](int x, int y) { return rgba(class_color(surface, x, y)); });

  // The boundary: a low white kerb on the ground.
  MeshPart kerb;
  kerb.name = "boundary";
  kerb.double_sided = true;
  const auto boundary_file = dir_ / boundary_layer_file::kDir / boundary_layer_file::kBoundary;
  std::vector<Eigen::Vector2d> outline;
  {
    std::ifstream in(boundary_file);
    std::string line;
    std::getline(in, line);  // Header.
    while (std::getline(in, line)) {
      std::istringstream fields(line);
      fields.imbue(std::locale::classic());
      double x = 0.0;
      double y = 0.0;
      char comma = 0;
      if (fields >> x >> comma >> y) {
        outline.emplace_back(x, y);
      }
    }
  }
  // The ground's height near a point: its cell, else the nearest cell with
  // one within a meter.
  const auto ground_near = [&](const Eigen::Vector2d& p) {
    const Eigen::Vector2d f = (p - ground.origin) / ground.cell_size;
    const int cx = static_cast<int>(std::floor(f.x()));
    const int cy = static_cast<int>(std::floor(f.y()));
    const int reach = static_cast<int>(std::ceil(1.0 / ground.cell_size));
    for (int r = 0; r <= reach; ++r) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int x = cx + dx;
          const int y = cy + dy;
          if ((std::abs(dx) == r || std::abs(dy) == r) && x >= 0 && y >= 0 && x < ground.width &&
              y < ground.height && ground.has_data(x, y)) {
            return ground.at(x, y);
          }
        }
      }
    }
    return std::numeric_limits<float>::quiet_NaN();
  };
  constexpr float kKerb = 0.08f;
  const Rgba white{245, 245, 245, 255};
  for (std::size_t i = 0, j = outline.size() > 0 ? outline.size() - 1 : 0; i < outline.size();
       j = i++) {
    const float hj = ground_near(outline[j]);
    const float hi = ground_near(outline[i]);
    if (std::isnan(hi) || std::isnan(hj)) {
      continue;
    }
    const auto base = static_cast<std::uint32_t>(kerb.mesh.positions.size());
    const Eigen::Vector3f a(static_cast<float>(outline[j].x()), static_cast<float>(outline[j].y()), hj);
    const Eigen::Vector3f b(static_cast<float>(outline[i].x()), static_cast<float>(outline[i].y()), hi);
    const Eigen::Vector3f up(0.0f, 0.0f, kKerb);
    kerb.mesh.positions.insert(kerb.mesh.positions.end(), {a, b, b + up, a + up});
    const Eigen::Vector3f side = (b - a).cross(up).normalized();
    kerb.mesh.normals.insert(kerb.mesh.normals.end(), 4, side);
    kerb.mesh.colors.insert(kerb.mesh.colors.end(), 4, white);
    kerb.mesh.indices.insert(kerb.mesh.indices.end(),
                             {base, base + 1, base + 2, base, base + 2, base + 3});
  }
  // The structures: each stretch of each facade a wall of its height
  // (layers/structures/), warm grey where traced or edited, lighter where
  // from depth; unknown stretches aren't drawn.
  MeshPart walls;
  walls.name = "structures";
  walls.double_sided = true;
  {
    std::map<std::string, std::pair<Eigen::Vector2d, Eigen::Vector2d>> ends;
    std::ifstream facades(dir_ / structure_layer_file::kDir / structure_layer_file::kFacades);
    std::string line;
    std::getline(facades, line);  // Header.
    while (std::getline(facades, line)) {
      std::istringstream row(line);
      row.imbue(std::locale::classic());
      std::string id;
      double ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0;
      char comma = 0;
      if (std::getline(row, id, ',') && row >> ax >> comma >> ay >> comma >> bx >> comma >> by) {
        ends[id] = {{ax, ay}, {bx, by}};
      }
    }
    std::ifstream stretches(dir_ / structure_layer_file::kDir / structure_layer_file::kStretches);
    std::getline(stretches, line);  // Header.
    const Rgba known{176, 160, 146, 255};
    const Rgba shallow{214, 206, 196, 255};
    while (std::getline(stretches, line)) {
      std::istringstream row(line);
      row.imbue(std::locale::classic());
      std::string id, from, to, source, height;
      std::getline(row, id, ',');
      std::getline(row, from, ',');
      std::getline(row, to, ',');
      std::getline(row, source, ',');
      std::getline(row, height, ',');
      const auto it = ends.find(id);
      if (it == ends.end() || source == "unknown" || height.empty()) continue;
      const double h = std::strtod(height.c_str(), nullptr);
      if (!(h > 0.0)) continue;
      const Eigen::Vector2d a = it->second.first;
      const Eigen::Vector2d u = (it->second.second - a).normalized();
      const Eigen::Vector2d p = a + u * std::strtod(from.c_str(), nullptr);
      const Eigen::Vector2d q = a + u * std::strtod(to.c_str(), nullptr);
      const float gp = ground_near(p);
      const float gq = ground_near(q);
      if (std::isnan(gp) || std::isnan(gq)) continue;
      const auto base = static_cast<std::uint32_t>(walls.mesh.positions.size());
      const Eigen::Vector3f p0(static_cast<float>(p.x()), static_cast<float>(p.y()), gp);
      const Eigen::Vector3f q0(static_cast<float>(q.x()), static_cast<float>(q.y()), gq);
      const Eigen::Vector3f up(0.0f, 0.0f, static_cast<float>(h));
      walls.mesh.positions.insert(walls.mesh.positions.end(), {p0, q0, q0 + up, p0 + up});
      const Eigen::Vector3f side = (q0 - p0).cross(up).normalized();
      walls.mesh.normals.insert(walls.mesh.normals.end(), 4, side);
      walls.mesh.colors.insert(walls.mesh.colors.end(), 4, source == "depth" ? shallow : known);
      walls.mesh.indices.insert(walls.mesh.indices.end(),
                                {base, base + 1, base + 2, base, base + 2, base + 3});
    }
  }
  return {ground_part, objects_part, parts[1], kerb, walls};
}

void Site::write_model(std::ostream& log) const {
  const auto out = dir_ / site_file::kCurrent;
  std::filesystem::create_directories(out);
  const std::vector<MeshPart> parts = model();
  save_glb(parts, out / site_file::kModel);
  log << "site: model";
  for (const MeshPart& part : parts) {
    log << ' ' << part.name << ' ' << part.mesh.triangles();
  }
  log << " triangles -> " << site_file::kCurrent << "/" << site_file::kModel << std::endl;
}

namespace {

// A layer's per-cell values as a grid on its heights' layout, no data where
// value gives NaN.
template <typename T, typename F>
HeightMap layer_grid(const HeightMap& heights, const std::vector<T>& values, F value) {
  HeightMap grid = heights;
  for (std::size_t i = 0; i < values.size(); ++i) {
    grid.heights[i] = value(values[i]);
  }
  return grid;
}

}  // namespace

void Site::make_boundary(GroundLayer& ground, const BoundaryConfig& config, std::ostream& log,
                         double max_fill_area) const {
  const auto dir = dir_ / boundary_layer_file::kDir;
  struct Walk {
    std::string id;
    Boundary boundary;
  };
  std::vector<Walk> walks;
  for (const SiteVisit& v : visits_) {
    const auto package = package_dir(v);
    // vg::io::session_type::kBoundaryWalk (the I/O library isn't a dependency here).
    if (manifest_string(package, "session_type") != "boundary_walk") {
      continue;
    }
    std::vector<Eigen::Vector2d> path = load_path(package);
    for (Eigen::Vector2d& p : path) {
      p = v.site_from_map.apply_xy(p);
    }
    walks.push_back({package.filename().string(), estimate_boundary(path, ground, config)});
  }
  if (walks.empty()) {
    // No boundary walk (any more): no boundary. The user's edits stay.
    std::error_code ignored;
    std::filesystem::remove(dir / boundary_layer_file::kBoundary, ignored);
    std::filesystem::remove(dir / boundary_layer_file::kWalks, ignored);
    return;
  }
  std::filesystem::create_directories(dir);
  // The site's: the first boundary walk that closed its loop.
  const Walk* site = nullptr;
  for (const Walk& w : walks) {
    if (w.boundary.loop.closed && site == nullptr) {
      site = &w;
    }
  }

  {
    std::ofstream out(dir / boundary_layer_file::kWalks);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "walk,closed,loop_m,gap_m,overlap_offset_m,drift_per_100m,vertices,area_m2,"
           "perimeter_m,structure,ground_end,assumed,site,median_apart_m,p90_apart_m,overlap\n";
    for (const Walk& w : walks) {
      const Boundary& b = w.boundary;
      std::array<std::size_t, 4> by_edge{};
      for (const BoundaryVertex& v : b.vertices) {
        ++by_edge[static_cast<std::size_t>(v.edge)];
      }
      BoundaryAgreement agree;
      const bool is_site = &w == site;
      if (site != nullptr && !is_site && b.loop.closed) {
        agree = compare_boundaries(site->boundary, b, 0.2);
      }
      out << w.id << ',' << (b.loop.closed ? 1 : 0) << ',' << b.loop.length << ',' << b.loop.gap
          << ',' << b.loop.overlap_offset << ',' << b.loop.drift_per_100m << ','
          << b.vertices.size() << ',' << b.area << ',' << b.perimeter << ',' << by_edge[0] << ','
          << by_edge[1] << ',' << by_edge[2] << ',' << (is_site ? 1 : 0) << ',';
      if (site != nullptr && !is_site && b.loop.closed) {
        out << agree.median_distance << ',' << agree.p90_distance << ',' << agree.overlap;
      } else {
        out << ",,";
      }
      out << '\n';
      if (b.loop.closed) {  // Each walk's own outline, to compare.
        std::ofstream walk(dir / ("walk-" + w.id + ".csv"));
        walk.imbue(std::locale::classic());
        walk.precision(10);
        walk << "x,y,edge,push_m\n";
        for (const BoundaryVertex& v : b.vertices) {
          walk << v.position.x() << ',' << v.position.y() << ',' << boundary_edge_name(v.edge)
               << ',' << v.push << '\n';
        }
      }
      log << "boundary: " << w.id << ": ";
      if (!b.loop.closed) {
        log << "didn't come back to its start (" << b.loop.length
            << " m walked): no boundary from it" << std::endl;
        continue;
      }
      log << "loop " << b.loop.length << " m, back within " << 100.0 * b.loop.gap
          << " cm of its start (" << b.loop.drift_per_100m << "% of the loop; its overlap "
          << 100.0 * b.loop.overlap_offset << " cm off the start); " << b.area << " m^2 inside; "
          << "edge found at a structure " << by_edge[0] << ", where the ground ends "
          << by_edge[1] << ", assumed " << by_edge[2] << " of " << b.vertices.size()
          << " vertices";
      if (is_site) {
        log << " (the site's boundary)";
      } else if (site != nullptr) {
        log << "; against the site's: " << 100.0 * agree.median_distance << " cm apart (median), "
            << 100.0 * agree.p90_distance << " cm (90%), areas overlap " << 100.0 * agree.overlap
            << "%";
      }
      log << std::endl;
    }
  }
  if (site == nullptr) {
    std::filesystem::remove(dir / boundary_layer_file::kBoundary);
    return;
  }
  // The user's edits win over the walks.
  Boundary boundary = site->boundary;
  const std::vector<GroundEdit> edits = load_ground_edits(dir / boundary_layer_file::kEdits);
  const std::size_t applied = edit_boundary(boundary, edits);
  if (!edits.empty()) {
    log << "boundary: " << applied << " of " << edits.size() << " edits applied; " << boundary.area
        << " m^2 inside" << std::endl;
  }
  {
    std::ofstream out(dir / boundary_layer_file::kBoundary);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "x,y,edge,push_m\n";
    for (const BoundaryVertex& v : boundary.vertices) {
      out << v.position.x() << ',' << v.position.y() << ',' << boundary_edge_name(v.edge) << ','
          << v.push << '\n';
    }
  }
  apply_boundary(ground, boundary, max_fill_area);
  for (const BoundaryVertex& v : boundary.vertices) {
    ground.boundary.push_back(v.position);
  }
}

GroundLayer Site::make_ground_layer(std::ostream& log, const GroundLayerConfig& config,
                                   const BoundaryConfig& boundary_config,
                                   const GuidanceConfig& guidance_config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto dir = dir_ / ground_layer_file::kDir;
  std::filesystem::create_directories(dir);

  std::vector<WalkGround> walks;
  for (const SiteVisit& v : visits_) {
    WalkGround walk = load_walk_ground(package_dir(v));
    walk.recorded = v.recorded;
    walk.site_from_map = v.site_from_map;
    walk.sets_frame = !v.fit.has_value();  // Only the first visit added has no fit.
    walks.push_back(std::move(walk));
  }
  const std::vector<GroundEdit> edits = load_ground_edits(dir / ground_layer_file::kEdits);
  GroundLayer layer = estimate_ground(walks, edits, config);
  make_boundary(layer, boundary_config, log, config.max_fill_area);

  constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
  save_height_map(layer.heights, dir / ground_layer_file::kHeights);
  save_height_map(layer_grid(layer.heights, layer.state,
                             [](GroundState s) {
                               return s == GroundState::Outside ? kNone : static_cast<float>(s);
                             }),
                  dir / ground_layer_file::kState);
  save_height_map(layer_grid(layer.heights, layer.provenance,
                             [](Provenance p) {
                               return p == Provenance::None ? kNone : static_cast<float>(p);
                             }),
                  dir / ground_layer_file::kProvenance);
  save_height_map(layer_grid(layer.heights, layer.observations,
                             [](std::uint16_t n) { return n == 0 ? kNone : static_cast<float>(n); }),
                  dir / ground_layer_file::kObservations);
  save_height_map(layer_grid(layer.heights, layer.source,
                             [](int k) { return k < 0 ? kNone : static_cast<float>(k + 1); }),
                  dir / ground_layer_file::kSource);
  save_height_map(layer_grid(layer.heights, layer.spread, [](float s) { return s; }),
                  dir / ground_layer_file::kSpread);

  // The evidence used: each walk, where it was placed, and how its ground was
  // aligned to the walks before it.
  {
    std::ofstream out(dir / ground_layer_file::kEvidence);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "id,package,recorded,yaw_deg,x,y,z,align_cells,align_offset_m,align_center_x,"
           "align_center_y,align_slope_x,align_slope_y,align_before_m,align_after_m\n";
    for (std::size_t k = 0; k < walks.size(); ++k) {
      const MapTransform& t = walks[k].site_from_map;
      const WalkAlignment& a = layer.alignment[k];
      out << k + 1 << ',' << visits_[k].package.generic_string() << ',' << walks[k].recorded
          << ',' << t.yaw * 180.0 / kPi << ',' << t.translation.x() << ',' << t.translation.y()
          << ',' << t.translation.z() << ',' << a.cells << ',' << a.offset << ','
          << a.center.x() << ',' << a.center.y() << ',' << a.slope.x() << ',' << a.slope.y()
          << ',' << a.before << ',' << a.after << '\n';
    }
  }
  for (std::size_t k = 1; k < walks.size(); ++k) {
    const WalkAlignment& a = layer.alignment[k];
    log << "ground layer: " << walks[k].id << ": ";
    if (a.cells == 0) {
      log << "no ground shared with the walks before it" << std::endl;
      continue;
    }
    log << "moved " << 100.0 * a.offset << " cm, tilted " << a.tilt_deg() << " deg, from "
        << a.cells << " shared cells; apart " << 100.0 * a.before << " cm -> "
        << 100.0 * a.after << " cm (median)" << std::endl;
  }

  // How it was made. No timestamps: the same inputs give the same files.
  std::array<std::size_t, 5> by_state{};
  for (const GroundState s : layer.state) {
    ++by_state[static_cast<std::size_t>(s)];
  }
  {
    std::ofstream out(dir / ground_layer_file::kInfo);
    out.imbue(std::locale::classic());
    out << "{\n  \"layer\": \"ground\",\n  \"vg_core_version\": \"" << version_string()
        << "\",\n  \"combine\": \"" << (config.latest_wins ? "latest" : "robust")
        << "\",\n  \"agree_within_m\": " << config.agree_within
        << ",\n  \"align\": " << (config.align ? "true" : "false")
        << ",\n  \"align_min_cells\": " << config.align_min_cells
        << ",\n  \"align_max_tilt_deg\": " << config.align_max_tilt_deg
        << ",\n  \"cover_min_height_m\": " << config.cover_min_height
        << ",\n  \"max_fill_area_m2\": " << config.max_fill_area
        << ",\n  \"cell_size_m\": " << layer.heights.cell_size
        << ",\n  \"walks\": " << walks.size() << ",\n  \"edits\": [";
    for (std::size_t e = 0; e < edits.size(); ++e) {
      out << (e > 0 ? ", " : "") << '"' << edits[e].id << '"';
    }
    out << "],\n  \"cells\": {\"measured\": " << by_state[1] << ", \"filled\": " << by_state[2]
        << ", \"covered\": " << by_state[3] << ", \"unknown\": " << by_state[4]
        << ", \"outside\": " << by_state[0] << "}\n}\n";
  }
  // Each area edit, against the walks recorded after it.
  {
    std::ofstream out(dir / ground_layer_file::kEditReviews);
    out << "id,kind,cells,disagreeing_cells,walks\n";
    for (const GroundLayer::EditReview& r : layer.reviews) {
      out << r.id << ',' << edit_kind_name(r.kind) << ',' << r.cells << ',' << r.disagreeing << ',';
      for (std::size_t k = 0; k < r.walks.size(); ++k) {
        out << (k > 0 ? ";" : "") << r.walks[k];
      }
      out << '\n';
      if (r.disagreeing > 0) {
        log << "ground layer: edit " << r.id << " (" << edit_kind_name(r.kind) << "): "
            << r.disagreeing << " of its " << r.cells << " cells disagree with walks since ("
            << r.walks.size() << ": ";
        for (std::size_t k = 0; k < r.walks.size(); ++k) {
          log << (k > 0 ? ", " : "") << r.walks[k];
        }
        log << "); the edit stands, have a look" << std::endl;
      }
    }
  }
  // current/ shows the site's ground from the layer.
  {
    const auto current = dir_ / site_file::kCurrent;
    std::filesystem::create_directories(current);
    std::filesystem::copy_file(dir / ground_layer_file::kHeights, current / package_file::kGround,
                               std::filesystem::copy_options::overwrite_existing);
    std::filesystem::copy_file(dir / ground_layer_file::kState, current / site_file::kGroundState,
                               std::filesystem::copy_options::overwrite_existing);
  }
  log << "ground layer: " << layer.heights.width << " x " << layer.heights.height
      << " cells from " << walks.size() << " walks and " << edits.size() << " edits: measured "
      << by_state[1] << ", filled " << by_state[2] << ", covered " << by_state[3]
      << ", unknown " << by_state[4] << " -> " << ground_layer_file::kDir << "/ ("
      << seconds_since(start) << " s)" << std::endl;

  // Where to go and look: from the site's origin, where its first walk began.
  const Guidance guidance = plan_guidance(layer, Eigen::Vector2d::Zero(), guidance_config);
  {
    const auto guidance_dir = dir_ / guidance_file::kDir;
    std::filesystem::create_directories(guidance_dir);
    std::ofstream out(guidance_dir / guidance_file::kTargets);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "target,order,area_m2,cells,center_x,center_y,seen,spot,spot_x,spot_y,heading_deg,"
           "distance_m,sees\n";
    double unknown = 0.0;
    std::size_t spots = 0;
    for (const GuidanceTarget& t : guidance.targets) {
      unknown += t.area;
      const auto head = [&](std::ostream& o) {
        o << t.rank << ',' << t.order << ',' << t.area << ',' << t.cells << ',' << t.center.x()
          << ',' << t.center.y() << ',' << t.seen << ',';
      };
      if (t.spots.empty()) {
        head(out);
        out << ",,,,,\n";
      }
      for (std::size_t k = 0; k < t.spots.size(); ++k) {
        const LookSpot& s = t.spots[k];
        head(out);
        out << k + 1 << ',' << s.position.x() << ',' << s.position.y() << ','
            << s.heading * 180.0 / kPi << ',' << s.distance << ',' << s.sees << '\n';
        ++spots;
      }
    }
    std::ofstream summary(guidance_dir / guidance_file::kSummary);
    summary.imbue(std::locale::classic());
    summary << "{\n  \"done\": " << (guidance.done ? "true" : "false")
            << ",\n  \"targets\": " << guidance.targets.size() << ",\n  \"spots\": " << spots
            << ",\n  \"unknown_m2\": " << unknown << "\n}\n";
    log << "guidance: " << (guidance.done ? "the ground is done" : "the ground isn't done") << ": "
        << guidance.targets.size() << " holes (" << unknown << " m^2) to look at, from " << spots
        << " spots -> " << guidance_file::kDir << "/" << std::endl;
    for (const GuidanceTarget& t : guidance.targets) {
      log << "guidance: #" << t.order << " (hole " << t.rank << ", " << t.area << " m^2 at "
          << t.center.x() << ", " << t.center.y() << "): ";
      if (t.spots.empty()) {
        log << "no spot to see it from" << std::endl;
        continue;
      }
      for (std::size_t k = 0; k < t.spots.size(); ++k) {
        const LookSpot& s = t.spots[k];
        log << (k > 0 ? "; " : "") << "stand at " << s.position.x() << ", " << s.position.y()
            << " facing " << s.heading * 180.0 / kPi << " deg (sees " << 100.0 * s.sees << "%)";
      }
      log << "; " << 100.0 * t.seen << "% in view" << std::endl;
    }
  }
  write_model(log);
  return layer;
}

FeatureLayer Site::make_feature_layer(std::ostream& log, const FeatureConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto dir = dir_ / feature_layer_file::kDir;
  std::filesystem::create_directories(dir);

  std::vector<WalkGround> grounds;
  for (const SiteVisit& v : visits_) {
    grounds.push_back(load_walk_ground(package_dir(v)));
  }
  std::vector<WalkFeatures> walks;
  for (std::size_t k = 0; k < visits_.size(); ++k) {
    const SiteVisit& v = visits_[k];
    const WalkGround& g = grounds[k];
    WalkFeatures w;
    w.id = g.id;
    w.recorded = v.recorded;
    for (const Feature& f : walk_features(g.elements, config)) {
      w.features.push_back(to_site(f, v.site_from_map));
    }
    // The walk covered a spot if its ground stage knew anything of it.
    const MapTransform map_from_site = v.site_from_map.inverse();
    w.covers = [&g, map_from_site](const Eigen::Vector2d& site) {
      const HeightMap& h = g.heights;
      const Eigen::Vector2d f = (map_from_site.apply_xy(site) - h.origin) / h.cell_size;
      const int x = static_cast<int>(std::floor(f.x()));
      const int y = static_cast<int>(std::floor(f.y()));
      return x >= 0 && y >= 0 && x < h.width && y < h.height &&
             g.state[static_cast<std::size_t>(y) * static_cast<std::size_t>(h.width) +
                     static_cast<std::size_t>(x)] != 0;
    };
    walks.push_back(std::move(w));
  }
  const FeatureLayer layer = match_features(walks, config);

  {
    std::ofstream out(dir / feature_layer_file::kElements);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "id,kind,class,center_x,center_y,length_m,width_m,axis_deg,height_m,seen,missed,"
           "first_seen,last_seen,status,spread_m\n";
    for (const SiteFeature& e : layer.elements) {
      const Feature& f = e.feature;
      out << e.id << ',' << feature_kind_name(f.kind) << ',' << semantic_class_name(f.label) << ','
          << f.center.x() << ',' << f.center.y() << ',' << f.length << ',' << f.width << ','
          << f.axis * 180.0 / kPi << ',' << f.height << ',' << e.seen << ',' << e.missed << ','
          << e.first_seen << ',' << e.last_seen << ',' << (e.retired ? "retired" : "current")
          << ',' << e.spread << '\n';
    }
  }
  {
    std::ofstream out(dir / feature_layer_file::kObservations);
    out.imbue(std::locale::classic());
    out.precision(10);
    out << "walk,element,kind,class,center_x,center_y,length_m,width_m,axis_deg,height_m\n";
    for (const FeatureSighting& s : layer.sightings) {
      const Feature& f = s.feature;
      out << s.walk << ',' << s.element << ',' << feature_kind_name(f.kind) << ','
          << semantic_class_name(f.label) << ',' << f.center.x() << ',' << f.center.y() << ','
          << f.length << ',' << f.width << ',' << f.axis * 180.0 / kPi << ',' << f.height << '\n';
    }
  }

  std::array<std::size_t, 3> by_kind{};
  std::array<std::size_t, 3> repeated{};  // Seen by more than one walk.
  std::array<std::vector<double>, 3> spreads;
  std::size_t retired = 0;
  for (const SiteFeature& e : layer.elements) {
    const auto k = static_cast<std::size_t>(e.feature.kind);
    ++by_kind[k];
    retired += e.retired ? 1 : 0;
    if (e.seen > 1) {
      ++repeated[k];
      spreads[k].push_back(e.spread);
    }
  }
  log << "features: " << layer.elements.size() << " elements from " << walks.size()
      << " walks (" << retired << " retired) -> " << feature_layer_file::kDir << "/ ("
      << seconds_since(start) << " s)" << std::endl;
  for (std::size_t k = 0; k < 3; ++k) {
    std::vector<double>& s = spreads[k];
    std::sort(s.begin(), s.end());
    log << "features: " << feature_kind_name(static_cast<FeatureKind>(k)) << "s " << by_kind[k]
        << ", seen by more than one walk " << repeated[k];
    if (!s.empty()) {
      log << ", their sightings within " << 100.0 * s[s.size() / 2] << " cm (median), "
          << 100.0 * s.back() << " cm (farthest)";
    }
    log << std::endl;
  }
  return layer;
}

std::optional<MapTransform> Site::placement_of_tracking_frame(const std::string& frame) const {
  if (frame.empty()) {
    return std::nullopt;
  }
  for (auto v = visits_.rbegin(); v != visits_.rend(); ++v) {
    if (manifest_string(package_dir(*v), "tracking_frame") == frame) {
      return v->site_from_map;
    }
  }
  return relocalized_placement(frame);
}

namespace {

constexpr const char* kRelocalized = "relocalized.csv";

// relocalized.csv: tracking_frame,yaw_deg,x,y,z per line after the header.
std::vector<std::pair<std::string, MapTransform>> read_relocalized(
    const std::filesystem::path& file) {
  std::vector<std::pair<std::string, MapTransform>> out;
  std::ifstream in(file);
  std::string line;
  std::getline(in, line);
  while (std::getline(in, line)) {
    std::istringstream fields(line);
    fields.imbue(std::locale::classic());
    std::string frame;
    if (!std::getline(fields, frame, ',')) continue;
    double yaw = 0.0;
    MapTransform t;
    char comma = 0;
    if (fields >> yaw >> comma >> t.translation.x() >> comma >> t.translation.y() >> comma >>
        t.translation.z()) {
      t.yaw = yaw * kPi / 180.0;
      out.emplace_back(frame, t);
    }
  }
  return out;
}

}  // namespace

std::optional<MapTransform> Site::relocalized_placement(const std::string& frame) const {
  if (frame.empty()) {
    return std::nullopt;
  }
  for (const auto& [f, t] : read_relocalized(dir_ / kRelocalized)) {
    if (f == frame) {
      return t;
    }
  }
  return std::nullopt;
}

void Site::place_tracking_frame(const std::string& frame,
                                const MapTransform& site_from_world) const {
  if (frame.empty() || frame.find(',') != std::string::npos ||
      frame.find('\n') != std::string::npos) {
    throw std::invalid_argument("site: a tracking frame can't be empty or hold a comma");
  }
  auto all = read_relocalized(dir_ / kRelocalized);
  all.erase(std::remove_if(all.begin(), all.end(),
                           [&](const auto& entry) { return entry.first == frame; }),
            all.end());
  all.emplace_back(frame, site_from_world);
  std::filesystem::create_directories(dir_);
  std::ofstream out(dir_ / kRelocalized);
  out.imbue(std::locale::classic());
  out << std::setprecision(10) << "tracking_frame,yaw_deg,x,y,z\n";
  for (const auto& [f, t] : all) {
    out << f << ',' << t.yaw * 180.0 / kPi << ',' << t.translation.x() << ',' << t.translation.y()
        << ',' << t.translation.z() << '\n';
  }
}

}  // namespace vg
