// The site's sun layer (stage 4.1, docs/design/sun.md).

#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <locale>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>

#include "vg_core/ground_layer.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/site.hpp"
#include "vg_core/solar.hpp"
#include "vg_core/structures.hpp"
#include "vg_core/sun_map.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;

// A number after "key": in a manifest's text, if there.
std::optional<double> json_number_after(const std::string& text, const std::string& key) {
  const auto at = text.find("\"" + key + "\":");
  if (at == std::string::npos) return std::nullopt;
  std::istringstream in(text.substr(at + key.size() + 3));
  in.imbue(std::locale::classic());
  double v = 0.0;
  if (!(in >> v)) return std::nullopt;
  return v;
}

// UTC seconds of a date's midnight (proleptic Gregorian).
double utc_midnight(int year, int month, int day) {
  // Days from 1970-01-01 (civil from days, inverse).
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

double seconds_since(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// What shades the site, as voxels, with the occluders added one kind at a
// time: none, the surface, then the structures' walls, then the canopy; and
// where the sun is sampled on each ground cell.
struct SunScene {
  HeightMap sample;
  std::vector<std::vector<Eigen::Vector3i>> stages;
  std::size_t surface_voxels = 0, wall_voxels = 0, canopy_voxels = 0;
};

SunScene build_scene(const std::filesystem::path& dir, const std::filesystem::path& ground_file,
                     const SiteSunConfig& config) {
  SunScene scene;
  const HeightMap ground = load_height_map(ground_file);
  const auto current = dir / site_file::kCurrent;
  const auto load = [](const std::filesystem::path& p) {
    return std::filesystem::is_regular_file(p) ? load_height_map(p) : HeightMap{};
  };
  const HeightMap surface = load(current / package_file::kSurface);
  const HeightMap canopy = load(current / package_file::kCanopy);
  const HeightMap canopy_top = load(current / package_file::kCanopyTop);
  const double v = config.voxel_size;
  const auto vz = [&](double z) { return static_cast<int>(std::floor(z / v)); };
  const auto at = [](const HeightMap& m, const Eigen::Vector2d& p) -> float {
    if (m.width == 0) return std::numeric_limits<float>::quiet_NaN();
    const int x = static_cast<int>(std::floor((p.x() - m.origin.x()) / m.cell_size));
    const int y = static_cast<int>(std::floor((p.y() - m.origin.y()) / m.cell_size));
    if (x < 0 || y < 0 || x >= m.width || y >= m.height) return std::numeric_limits<float>::quiet_NaN();
    return m.at(x, y);
  };
  const auto ground_at = [&](const Eigen::Vector2d& p) {
    // The nearest ground within a metre.
    const int r = static_cast<int>(std::ceil(1.0 / ground.cell_size));
    const int cx = static_cast<int>(std::floor((p.x() - ground.origin.x()) / ground.cell_size));
    const int cy = static_cast<int>(std::floor((p.y() - ground.origin.y()) / ground.cell_size));
    for (int k = 0; k <= r; ++k) {
      for (int dy = -k; dy <= k; ++dy) {
        for (int dx = -k; dx <= k; ++dx) {
          const int x = cx + dx, y = cy + dy;
          if ((std::abs(dx) == k || std::abs(dy) == k) && x >= 0 && y >= 0 && x < ground.width &&
              y < ground.height && ground.has_data(x, y)) {
            return ground.at(x, y);
          }
        }
      }
    }
    return std::numeric_limits<float>::quiet_NaN();
  };

  // The occluders, one kind at a time, as voxels.
  std::set<std::array<int, 3>> surface_voxels, wall_voxels, canopy_voxels;
  // Where the sun is sampled: a low object's top, else the ground.
  HeightMap& sample = scene.sample;
  sample = ground;
  for (int y = 0; y < ground.height; ++y) {
    for (int x = 0; x < ground.width; ++x) {
      if (!ground.has_data(x, y)) continue;
      const Eigen::Vector2d p = ground.origin + (Eigen::Vector2d(x, y) +
                                                 Eigen::Vector2d::Constant(0.5)) * ground.cell_size;
      const int ix = static_cast<int>(std::floor(p.x() / v));
      const int iy = static_cast<int>(std::floor(p.y() / v));
      const double g = ground.at(x, y);
      // Not the bare ground itself: rounded to the voxels, its own bumps
      // would stop low sun grazing across a flat yard (they took a quarter
      // of the year's sun); what stands on it shades.
      const float s = at(surface, p);
      if (!std::isnan(s) && s > g + v) {
        for (int z = vz(g) + 1; z <= vz(s); ++z) surface_voxels.insert({ix, iy, z});
        if (s - g < config.sample_on_top_below) {
          sample.heights[static_cast<std::size_t>(y * ground.width + x)] = s;
        }
      }
    }
  }
  const StructureLayer structures = load_structure_layer(dir);
  for (std::size_t fi = 0; fi < structures.facades.size(); ++fi) {
    const Facade& f = structures.facades[fi];
    const Eigen::Vector2d u = (f.b - f.a).normalized();
    for (const FacadeStretch& st : structures.stretches[fi]) {
      if (st.source == FacadeStretch::Source::Unknown || st.height <= 0.0) continue;
      for (double s = st.s_from; s <= st.s_to; s += v / 2.0) {
        const Eigen::Vector2d p = f.a + u * s;
        const float g = ground_at(p);
        if (std::isnan(g)) continue;
        const int ix = static_cast<int>(std::floor(p.x() / v));
        const int iy = static_cast<int>(std::floor(p.y() / v));
        for (int z = vz(g); z <= vz(g + st.height); ++z) wall_voxels.insert({ix, iy, z});
      }
    }
  }
  if (canopy.width > 0) {
    for (int y = 0; y < canopy.height; ++y) {
      for (int x = 0; x < canopy.width; ++x) {
        if (!canopy.has_data(x, y)) continue;
        const Eigen::Vector2d lo = canopy.origin + Eigen::Vector2d(x, y) * canopy.cell_size;
        const Eigen::Vector2d mid = lo + Eigen::Vector2d::Constant(0.5 * canopy.cell_size);
        const float g = ground_at(mid);
        if (std::isnan(g)) continue;
        const double bottom = canopy.at(x, y);
        const float top_raw = at(canopy_top, mid);
        const double top = std::min(std::isnan(top_raw) ? bottom : static_cast<double>(top_raw),
                                    bottom + config.canopy_depth);
        for (double px = lo.x(); px < lo.x() + canopy.cell_size; px += v) {
          for (double py = lo.y(); py < lo.y() + canopy.cell_size; py += v) {
            const int ix = static_cast<int>(std::floor(px / v));
            const int iy = static_cast<int>(std::floor(py / v));
            for (int z = vz(g + bottom); z <= vz(g + top); ++z) canopy_voxels.insert({ix, iy, z});
          }
        }
      }
    }
  }
  const auto as_vector = [](std::initializer_list<const std::set<std::array<int, 3>>*> sets) {
    std::vector<Eigen::Vector3i> out;
    for (const auto* s : sets) {
      for (const auto& a : *s) out.emplace_back(a[0], a[1], a[2]);
    }
    return out;
  };

  scene.stages = {
      {},
      as_vector({&surface_voxels}),
      as_vector({&surface_voxels, &wall_voxels}),
      as_vector({&surface_voxels, &wall_voxels, &canopy_voxels})};
  scene.surface_voxels = surface_voxels.size();
  scene.wall_voxels = wall_voxels.size();
  scene.canopy_voxels = canopy_voxels.size();
  return scene;
}

}  // namespace

std::optional<GeoReference> site_geo_reference(const std::filesystem::path& site_dir,
                                               const std::vector<SiteVisit>& visits) {
  // A site seeded from public data is placed exactly by its anchor.
  if (const auto anchor = load_site_anchor(site_dir)) {
    return geo_reference_of(*anchor);
  }
  std::optional<GeoReference> best;
  double best_sigma = 0.0;
  for (const SiteVisit& v : visits) {
    const auto dir = v.package.is_absolute() ? v.package : site_dir / v.package;
    std::ifstream in(dir / package_file::kManifest);
    if (!in) continue;
    std::stringstream text;
    text << in.rdbuf();
    const std::string s = text.str();
    const auto geo_at = s.find("\"geo_reference\": {");
    if (geo_at == std::string::npos) continue;
    const std::string g = s.substr(geo_at, s.find('}', geo_at) - geo_at);
    const auto lat = json_number_after(g, "latitude");
    const auto lon = json_number_after(g, "longitude");
    const auto alt = json_number_after(g, "altitude_m");
    const auto bearing = json_number_after(g, "x_axis_bearing_deg");
    const auto sigma = json_number_after(g, "bearing_sigma_deg");
    if (!lat || !lon || !bearing || !sigma || !std::isfinite(*sigma)) continue;
    if (best && *sigma >= best_sigma) continue;
    // The visit's world: enu = Rz(heading) world, heading = 90 - bearing.
    const double heading = (90.0 - *bearing) * kPi / 180.0;
    // The site: world = Rz(-yaw) (site - t), so enu = Rz(heading - yaw)
    // (site - t): the site's origin is Rz(heading - yaw)(-t) east and north
    // of the visit's.
    const double turn = heading - v.site_from_map.yaw;
    const Eigen::Vector2d t = v.site_from_map.translation.head<2>();
    const Eigen::Vector2d origin = Eigen::Rotation2Dd(turn) * (-t);
    GeoReference geo;
    constexpr double kMetersPerDegree = 111'320.0;
    geo.latitude = *lat + origin.y() / kMetersPerDegree;
    geo.longitude = *lon + origin.x() / (kMetersPerDegree * std::cos(*lat * kPi / 180.0));
    geo.altitude = alt.value_or(0.0);
    geo.heading = turn;
    geo.heading_sigma = *sigma * kPi / 180.0;
    best = geo;
    best_sigma = *sigma;
  }
  return best;
}

// The site's skyline layer, if it has one.
std::optional<Skyline> load_site_skyline(const std::filesystem::path& dir) {
  const auto file = dir / "layers" / "skyline" / "skyline.csv";
  if (!std::filesystem::is_regular_file(file)) return std::nullopt;
  Skyline sky = load_skyline(file);
  if (sky.known() == 0) return std::nullopt;
  return sky;
}

SiteSkyline Site::make_skyline_layer(std::ostream& log, const SiteSunConfig& sun,
                                     const SkylineLayerConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto ground_file = dir_ / ground_layer_file::kDir / ground_layer_file::kHeights;
  if (!std::filesystem::is_regular_file(ground_file)) {
    throw std::runtime_error("skyline: " + dir_.string() + " has no ground layer yet");
  }
  // The ring's center and inner reach: the ground's middle, and past its
  // farthest cell.
  const HeightMap ground = load_height_map(ground_file);
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  std::size_t n = 0;
  for (int y = 0; y < ground.height; ++y) {
    for (int x = 0; x < ground.width; ++x) {
      if (!ground.has_data(x, y)) continue;
      center += ground.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) *
                                    ground.cell_size;
      ++n;
    }
  }
  if (n == 0) throw std::runtime_error("skyline: the ground layer is empty");
  center /= static_cast<double>(n);
  double radius = 0.0;
  for (int y = 0; y < ground.height; ++y) {
    for (int x = 0; x < ground.width; ++x) {
      if (!ground.has_data(x, y)) continue;
      const Eigen::Vector2d p = ground.origin + (Eigen::Vector2d(x, y) +
                                                 Eigen::Vector2d::Constant(0.5)) *
                                                    ground.cell_size;
      radius = std::max(radius, (p - center).norm());
    }
  }
  const SunScene scene = build_scene(dir_, ground_file, sun);
  const OccluderRays mapped(scene.stages.back(), sun.voxel_size);
  SiteSkyline out;
  std::vector<SkylineRay> unmapped;
  for (const SiteVisit& v : visits_) {
    ++out.visits;
    const auto file = package_dir(v) / package_file::kSkyline;
    if (!std::filesystem::is_regular_file(file)) continue;
    ++out.visits_with_rays;
    const Eigen::Matrix3d turn =
        Eigen::AngleAxisd(v.site_from_map.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for (SkylineRay r : load_skyline_rays(file)) {
      r.origin = turn * r.origin + v.site_from_map.translation;
      r.direction = turn * r.direction;
      ++out.rays;
      // The site's own model explains it if a ray a little under it is
      // blocked (the house, the canopy as mapped).
      const double h = r.direction.head<2>().norm();
      if (h < 1e-6) continue;
      const double e = (r.elevation_deg() - 1.5) * kPi / 180.0;
      const Eigen::Vector3d lower(r.direction.x() / h * std::cos(e),
                                  r.direction.y() / h * std::cos(e), std::sin(e));
      if (mapped.blocked(r.origin, lower)) continue;
      unmapped.push_back(r);
    }
  }
  out.unmapped = unmapped.size();
  out.skyline = make_skyline(unmapped, center, radius, config);
  std::size_t far = 0, placed = 0, single = 0;
  for (const auto& s : out.skyline.segments) {
    far += s.source == SkylineSegment::Source::Far;
    placed += s.source == SkylineSegment::Source::Placed;
    single += s.source == SkylineSegment::Source::Single;
  }
  const auto dir = dir_ / "layers" / "skyline";
  std::filesystem::create_directories(dir);
  save_skyline(out.skyline, dir / "skyline.csv");
  {
    std::ofstream info(dir / "layer.json");
    info.imbue(std::locale::classic());
    info.precision(10);
    info << "{\n  \"layer\": \"skyline\",\n  \"visits\": " << out.visits
         << ",\n  \"visits_with_skyline_rays\": " << out.visits_with_rays
         << ",\n  \"rays\": " << out.rays << ",\n  \"unmapped_rays\": " << out.unmapped
         << ",\n  \"center\": [" << center.x() << ", " << center.y()
         << "],\n  \"inner_radius_m\": " << radius << ",\n  \"directions\": "
         << out.skyline.segments.size() << ",\n  \"far\": " << far << ",\n  \"placed\": "
         << placed << ",\n  \"single\": " << single << ",\n  \"unknown\": "
         << out.skyline.segments.size() - out.skyline.known()
         << ",\n  \"assumes\": \"a direction no spot saw is open; one only one spot saw "
         << "is far\"\n}\n";
  }
  log << "skyline: " << out.rays << " rays from " << out.visits_with_rays << " of "
      << out.visits << " visits, " << out.unmapped << " past what's mapped; "
      << out.skyline.known() << " of " << out.skyline.segments.size() << " directions ("
      << far << " far, " << placed << " placed, " << single << " seen once) -> layers/skyline/ ("
      << seconds_since(start) << " s)" << std::endl;
  if (out.visits_with_rays < out.visits) {
    log << "skyline: " << out.visits - out.visits_with_rays
        << " visits have no skyline.csv (built before it, or without labels; vg replay "
           "rebuilds them)" << std::endl;
  }
  return out;
}

SiteSun Site::make_sun_layer(std::ostream& log, const SiteSunConfig& config) const {
  const auto start = std::chrono::steady_clock::now();
  const auto ground_file = dir_ / ground_layer_file::kDir / ground_layer_file::kHeights;
  // A site seeded from public data with no ground layer of its own yet: the
  // sun over the public layers (day zero, D2).
  if (!std::filesystem::is_regular_file(ground_file) && load_site_anchor(dir_) &&
      std::filesystem::is_directory(dir_ / site_file::kPublic)) {
    PublicSunConfig pc;
    pc.year = config.year;
    pc.time_step = config.time_step;
    pc.sky_azimuths = config.sky.azimuths;
    pc.sky_elevations = config.sky.elevations;
    const PublicSun ps = make_public_sun_layer(dir_, pc, log);
    SiteSun sun;
    sun.months = ps.months;
    sun.year = ps.year;
    sun.sky_view = ps.sky_view;
    sun.geo = geo_reference_of(*load_site_anchor(dir_));
    sun.open = ps.open;
    sun.with_surface = sun.with_structures = ps.terrain_and_buildings;
    sun.with_canopy = sun.with_skyline = ps.solid;
    sun.cells = ps.cells;
    return sun;
  }
  if (!std::filesystem::is_regular_file(ground_file)) {
    throw std::runtime_error("sun: " + dir_.string() + " has no ground layer yet (vg site ground)");
  }
  const auto geo = site_geo_reference(dir_, visits_);
  if (!geo) {
    throw std::runtime_error("sun: no walk of " + dir_.string() +
                             " has GPS, so the site can't be placed on the Earth");
  }
  const SunScene scene = build_scene(dir_, ground_file, config);
  const HeightMap& sample = scene.sample;
  const auto& stages = scene.stages;
  const double v = config.voxel_size;
  // Past the voxels, the skyline layer, if there is one.
  const std::optional<Skyline> skyline = load_site_skyline(dir_);
  BeyondOccluders beyond;
  if (skyline) {
    beyond = [&skyline](const Eigen::Vector3d& p, const Eigen::Vector3d& d) {
      return skyline->blocked(p, d);
    };
  }
  // Each month's middle day, through the occluders added one kind at a time
  // (the last, all of them, is the layer): the voxel stages, then the
  // skyline past them.
  SiteSun sun;
  sun.geo = *geo;
  sun.skyline = skyline.has_value();
  const std::size_t passes = stages.size() + (skyline ? 1 : 0);
  std::array<double, 5> year_means{};
  SunMapConfig sun_config;
  sun_config.time_step = config.time_step;
  sun_config.sample_height = 1.01 * v;
  for (std::size_t k = 0; k < passes; ++k) {
    const auto& voxels = stages[std::min(k, stages.size() - 1)];
    sun_config.beyond = k >= stages.size() ? beyond : BeyondOccluders{};
    HeightMap year = sample;
    for (float& h : year.heights) {
      if (!std::isnan(h)) h = 0.0f;
    }
    for (int month = 1; month <= 12; ++month) {
      sun_config.start_time = utc_midnight(config.year, month, 15);
      sun_config.end_time = sun_config.start_time + 86400.0;
      const SunMap map = compute_sun_map(sample, voxels, v, *geo, sun_config);
      const int days = days_in_month(config.year, month);
      for (std::size_t i = 0; i < year.heights.size(); ++i) {
        if (!std::isnan(year.heights[i])) {
          year.heights[i] += map.sun_hours.heights[i] * static_cast<float>(days);
        }
      }
      if (k + 1 == stages.size()) sun.month_without_skyline.push_back(mean_of(map.sun_hours));
      if (k + 1 == passes) {
        sun.months.push_back(map.sun_hours);
        sun.month_with_skyline.push_back(mean_of(map.sun_hours));
      }
    }
    year_means[k] = mean_of(year);
    if (k + 1 == passes) sun.year = year;
  }
  sun.open = year_means[0];
  sun.with_surface = year_means[1];
  sun.with_structures = year_means[2];
  sun.with_canopy = year_means[3];
  sun.with_skyline = skyline ? year_means[4] : year_means[3];
  SkyViewConfig sky = config.sky;
  sky.sample_height = 1.01 * v;
  sky.beyond = beyond;
  sun.sky_view = compute_sky_view(sample, stages.back(), v, sky);
  for (const float h : sun.year.heights) sun.cells += std::isnan(h) ? 0 : 1;

  const auto out = dir_ / "layers" / "sun";
  std::filesystem::create_directories(out);
  for (int month = 1; month <= 12; ++month) {
    std::ostringstream name;
    name << "hours_" << (month < 10 ? "0" : "") << month << ".asc";
    save_height_map(sun.months[static_cast<std::size_t>(month - 1)], out / name.str());
  }
  save_height_map(sun.year, out / "hours_year.asc");
  save_height_map(sun.sky_view, out / "sky_view.asc");
  {
    std::ofstream info(out / "layer.json");
    info.imbue(std::locale::classic());
    info.precision(10);
    info << "{\n  \"layer\": \"sun\",\n  \"year\": " << config.year
         << ",\n  \"days\": \"each month's 15th, its hours times the month's days for the year\""
         << ",\n  \"time_step_s\": " << config.time_step << ",\n  \"geo_reference\": {\"latitude\": "
         << geo->latitude << ", \"longitude\": " << geo->longitude
         << ", \"x_axis_bearing_deg\": " << std::fmod(450.0 - geo->heading * 180.0 / kPi, 360.0)
         << ", \"bearing_sigma_deg\": " << geo->heading_sigma * 180.0 / kPi << "},\n  \"cells\": "
         << sun.cells << ",\n  \"mean_year_hours\": {\"open\": " << sun.open
         << ", \"surface\": " << sun.with_surface << ", \"structures\": " << sun.with_structures
         << ", \"canopy\": " << sun.with_canopy << ", \"skyline\": " << sun.with_skyline
         << "},\n  \"skyline_layer\": " << (sun.skyline ? "true" : "false")
         << ",\n  \"occluder_voxels\": {\"surface\": "
         << scene.surface_voxels << ", \"structures\": " << scene.wall_voxels
         << ", \"canopy\": " << scene.canopy_voxels << "},\n  \"assumes\": \"clear sky; the "
         << "canopy as seen (full leaf); beyond what's mapped, the skyline layer where it has "
         << "one, else open\"\n}\n";
  }
  log << "sun: " << sun.cells << " cells; mean hours a year " << sun.with_skyline << " of "
      << sun.open << " open (the surface takes " << sun.open - sun.with_surface
      << ", structures " << sun.with_surface - sun.with_structures << ", the canopy "
      << sun.with_structures - sun.with_canopy;
  if (sun.skyline) log << ", the skyline " << sun.with_canopy - sun.with_skyline;
  log << "); sky view " << mean_of(sun.sky_view)
      << " -> layers/sun/ (" << seconds_since(start) << " s)" << std::endl;
  if (sun.skyline) {
    static const char* names[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                  "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    log << "sun: the skyline takes, on each month's 15th (mean hours):";
    for (std::size_t m = 0; m < 12 && m < sun.month_with_skyline.size(); ++m) {
      log << ' ' << names[m] << ' '
          << std::round(10.0 * (sun.month_without_skyline[m] - sun.month_with_skyline[m])) / 10.0;
    }
    log << std::endl;
  }
  return sun;
}

OccluderRays Site::occluders(const SiteSunConfig& config) const {
  const auto ground_file = dir_ / ground_layer_file::kDir / ground_layer_file::kHeights;
  if (!std::filesystem::is_regular_file(ground_file)) {
    throw std::runtime_error("occluders: " + dir_.string() + " has no ground layer yet");
  }
  SunScene scene = build_scene(dir_, ground_file, config);
  return OccluderRays(scene.stages.back(), config.voxel_size);
}

SunCheck Site::check_sun(std::ostream& log, const SiteSunConfig& config) const {
  const auto sun_dir = dir_ / "layers" / "sun";
  std::ifstream in(sun_dir / "checks.csv");
  if (!in) {
    throw std::runtime_error("sun check: " + (sun_dir / "checks.csv").string() +
                             " has no checks (the phone's Sun check records them)");
  }
  const auto ground_file = dir_ / ground_layer_file::kDir / ground_layer_file::kHeights;
  if (!std::filesystem::is_regular_file(ground_file)) {
    throw std::runtime_error("sun check: " + dir_.string() + " has no ground layer yet");
  }
  const auto geo = site_geo_reference(dir_, visits_);
  if (!geo) {
    throw std::runtime_error("sun check: no walk of " + dir_.string() + " has GPS");
  }
  const SunScene scene = build_scene(dir_, ground_file, config);
  std::vector<OccluderRays> rays;
  for (const auto& stage : scene.stages) rays.emplace_back(stage, config.voxel_size);
  const std::optional<Skyline> skyline = load_site_skyline(dir_);

  SunCheck check;
  std::ofstream out(sun_dir / "checks_result.csv");
  out.imbue(std::locale::classic());
  out.precision(10);
  out << "time_utc_s,tracking_frame,site_x,site_y,site_z,observed,sun_elevation_deg,"
         "open,surface,structures,canopy,skyline,note\n";
  std::string line;
  std::getline(in, line);  // Header.
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    // time_utc_s, tracking_frame, x, y, z, observed; the note is the rest.
    std::vector<std::string> f;
    std::size_t at = 0;
    for (int k = 0; k < 6; ++k) {
      const auto comma = line.find(',', at);
      f.push_back(line.substr(at, comma == std::string::npos ? std::string::npos : comma - at));
      at = comma == std::string::npos ? line.size() : comma + 1;
    }
    const std::string note = at < line.size() ? line.substr(at) : "";
    double t = 0.0, x = 0.0, y = 0.0, z = 0.0;
    try {
      t = std::stod(f[0]);
      x = std::stod(f[2]);
      y = std::stod(f[3]);
      z = std::stod(f[4]);
    } catch (const std::exception&) {
      continue;
    }
    ++check.checks;
    const bool observed_sun = f[5] == "sun";
    const auto placement = placement_of_tracking_frame(f[1]);
    if (!placement) continue;  // A session the site can't place.
    ++check.placed;
    const Eigen::Vector3d point = placement->apply(Eigen::Vector3d(x, y, z));
    const SunPosition position = sun_position(t, geo->latitude, geo->longitude);
    const Eigen::Vector3d toward = geo->world_from_enu(position.direction_enu).normalized();
    out << f[0] << ',' << f[1] << ',' << point.x() << ',' << point.y() << ',' << point.z() << ','
        << (observed_sun ? "sun" : "shade") << ',' << position.elevation_deg;
    bool predicted = false;
    for (std::size_t k = 0; k < rays.size() && k < 4; ++k) {
      predicted = position.elevation_deg > 0.0 && !rays[k].blocked(point, toward);
      out << ',' << (predicted ? "sun" : "shade");
      check.agree[k] += predicted == observed_sun ? 1 : 0;
    }
    // Then the skyline, past them all (without one, as the canopy's).
    predicted = predicted && !(skyline && skyline->blocked(point, toward));
    out << ',' << (predicted ? "sun" : "shade");
    check.agree[4] += predicted == observed_sun ? 1 : 0;
    out << ',' << note << '\n';
  }
  const char* names[] = {"open sky", "the surface", "the structures", "the canopy",
                         "the skyline"};
  log << "sun check: " << check.checks << " checks, " << check.placed << " placed in the site;";
  for (std::size_t k = 0; k < 5; ++k) {
    log << (k > 0 ? "," : "") << " with " << names[k] << ' ' << check.agree[k] << " agree";
  }
  log << " -> layers/sun/checks_result.csv" << std::endl;
  return check;
}

}  // namespace vg
