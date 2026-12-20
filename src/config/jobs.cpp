#include "vg_core/config/jobs.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <locale>
#include <sstream>
#include <iomanip>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <string>
#include <map>
#include <optional>
#include <utility>

#include "vg_core/config/mapping_config.hpp"
#include "vg_core/io/image_decode.hpp"
#include "vg_core/io/map_build.hpp"
#include "vg_core/io/public_views_io.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/public_colours.hpp"
#include "vg_core/public_paved.hpp"
#include "vg_core/public_world.hpp"
#include "vg_core/ept.hpp"
#include "vg_core/site.hpp"

namespace vg::config {

namespace {

// Whether the package has the ground stage outputs the site's layers need.
bool objects_table_current(const std::filesystem::path& dir) {
  std::ifstream in(dir / package_file::kObjectsTable);
  std::string header;
  std::getline(in, header);
  return header.find("axis_deg") != std::string::npos &&
         std::filesystem::is_regular_file(dir / package_file::kElements);
}

// Runs the stages a package needs for registration that it hasn't run yet,
// with the settings it was made with.
void prepare_for_site(const std::filesystem::path& dir, std::ostream& log) {
  std::vector<std::string> stages;
  for (const auto& [file, stage] :
       {std::pair{package_file::kSurface, "surface"}, std::pair{package_file::kGroundState, "ground"},
        std::pair{package_file::kTerrain, "terrain"}}) {
    if (!stages.empty() || !std::filesystem::is_regular_file(dir / file) ||
        (std::string(stage) == "ground" && !objects_table_current(dir))) {
      stages.push_back(stage);  // And everything after it.
    }
  }
  if (stages.empty()) {
    return;
  }
  MappingConfig config;
  ParamSet params = bind(config);
  if (std::filesystem::exists(dir / package_file::kConfig)) {
    params.load_yaml_file((dir / package_file::kConfig).string());
  }
  MapPackage package(dir, log);
  run_stages(package, config, stages);
  save_settings(params, dir / package_file::kConfig, kPackageHeader);
}

}  // namespace

bool replay(const std::filesystem::path& session, const std::filesystem::path& package_dir,
            const std::vector<std::string>& settings, std::ostream& log) {
  MappingConfig config;
  ParamSet params = bind(config);
  params.apply_args(settings);
  config.validate();

  const io::BuildOptions build = config.build_options();
  const io::BuildSummary summary = io::build_map_package(session, package_dir, build, log);
  // Record what was worked out, so config.yaml says what the map was made with.
  config.voxel_size = build.builder.tsdf.voxel_size;
  config.truncation = build.builder.tsdf.truncation_distance;
  config.build.min_weight = summary.min_weight;
  config.year = config.sun_options().year;

  MapPackage package(package_dir, log);
  const bool all_ran = run_stages(package, config, config.pipeline);
  save_settings(params, package.dir() / package_file::kConfig, kPackageHeader);
  log << "map package written to " << package_dir.string() << "\n";
  return all_ran;
}

bool rerun_stages(const std::filesystem::path& package_dir, std::vector<std::string> stages,
                  const std::vector<std::string>& settings, std::ostream& log) {
  MappingConfig config;
  ParamSet params = bind(config);
  const auto saved = package_dir / package_file::kConfig;
  if (std::filesystem::exists(saved)) {
    params.load_yaml_file(saved.string());
  } else {
    log << "note: " << saved.string()
        << " not found (an older package); starting from the defaults\n";
  }
  // map and build settings describe the saved 3D map; they can't change here.
  std::map<std::string, std::string> built;
  for (const std::string& path : params.paths()) {
    if (is_build_setting(path)) {
      built[path] = params.get(path);
    }
  }
  params.apply_args(settings);
  for (const auto& [path, value] : built) {
    if (params.get(path) != value) {
      throw ConfigError(path + " is a build setting: rebuild with vg replay to change it");
    }
  }
  if (std::find(stages.begin(), stages.end(), "all") != stages.end()) {
    stages = config.pipeline;
  }
  config.validate();
  check_stages(stages);
  const auto wants = [&](const std::string& stage) {
    return std::find(stages.begin(), stages.end(), stage) != stages.end();
  };

  MapPackage package(package_dir, log);
  config.year = config.sun_options().year;
  const bool all_ran = run_stages(package, config, stages);
  if (wants("ground") && !wants("sun") &&
      std::filesystem::exists(package.dir() / package_file::kSunHours)) {
    log << "note: the sun maps were made over the previous ground; run the sun stage to update "
           "them\n";
  }
  save_settings(params, package.dir() / package_file::kConfig, kPackageHeader);
  return all_ran;
}

bool add_to_site(const std::filesystem::path& site_dir,
                 const std::vector<std::filesystem::path>& packages, bool force,
                 const std::vector<std::string>& settings, std::ostream& log) {
  MappingConfig config;
  ParamSet params = bind(config);
  params.apply_args(settings);
  config.validate();

  Site site(site_dir);
  bool all_added = true;
  for (const auto& package : packages) {
    prepare_for_site(package, log);
    const RegistrationResult result = site.add(package, config.registration, log, force);
    all_added = all_added && (result.accepted || force);
  }
  site.make_maps(log, config.sky.config);
  // The layers, so current/ and the model show the site's ground.
  make_site_ground(site_dir, settings, log);
  return all_added;
}

std::string add_site_edit(const std::filesystem::path& site_dir, const std::string& kind,
                          const std::string& points, const std::string& note,
                          std::ostream& log) {
  GroundEdit e;
  e.note = note;
  if (kind == "ground") {
    e.kind = GroundEdit::Kind::Ground;
  } else if (kind == "not_ground") {
    e.kind = GroundEdit::Kind::NotGround;
  } else if (kind == "boundary") {
    e.kind = GroundEdit::Kind::Boundary;
  } else if (kind == "structure_height") {
    e.kind = GroundEdit::Kind::StructureHeight;
  } else if (kind == "not_structure") {
    e.kind = GroundEdit::Kind::NotStructure;
  } else {
    throw ConfigError("edit: kind must be ground, not_ground, boundary, structure_height or "
                      "not_structure, not '" + kind + "'");
  }
  std::istringstream vertices(points);
  for (std::string vertex; std::getline(vertices, vertex, ';');) {
    std::istringstream xy(vertex);
    xy.imbue(std::locale::classic());
    double x = 0.0;
    double y = 0.0;
    if (!(xy >> x >> y)) {
      throw ConfigError("edit: point '" + vertex + "' isn't `x y`");
    }
    e.polygon.emplace_back(x, y);
    if (e.kind == GroundEdit::Kind::StructureHeight) {
      double h = 0.0;
      if (!(xy >> h)) {
        throw ConfigError("edit: point '" + vertex + "' isn't `x y height`");
      }
      e.heights.push_back(h);
    }
  }
  return add_site_edit(site_dir, std::move(e), log);
}

std::string add_site_edit(const std::filesystem::path& site_dir, GroundEdit e,
                          std::ostream& log) {
  const bool line = edit_is_line(e.kind);
  const bool structure = e.kind == GroundEdit::Kind::StructureHeight ||
                         e.kind == GroundEdit::Kind::NotStructure;
  for (const Eigen::Vector2d& p : e.polygon) {
    if (!p.allFinite()) {
      throw ConfigError("edit: a point isn't a number");
    }
  }
  if (e.polygon.size() < (line ? 2u : 3u)) {
    throw ConfigError(line ? "edit: a line needs at least 2 points"
                           : "edit: an area needs at least 3 points");
  }
  if (e.kind == GroundEdit::Kind::StructureHeight) {
    if (e.heights.size() != e.polygon.size()) {
      throw ConfigError("edit: a structure height needs a height at every point");
    }
    for (const double h : e.heights) {
      if (!std::isfinite(h) || h <= 0.0 || h > 50.0) {
        throw ConfigError("edit: a structure's height must be over 0 and at most 50 m");
      }
    }
  } else {
    e.heights.clear();
  }
  if (e.note.find_first_of("\r\n") != std::string::npos) {
    throw ConfigError("edit: the note must be one line");
  }
  // The time now, UTC, ISO 8601.
  const std::time_t now = std::time(nullptr);
  std::tm utc{};
#ifdef _WIN32
  gmtime_s(&utc, &now);
#else
  gmtime_r(&now, &utc);
#endif
  std::ostringstream time;
  time << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
  e.time = time.str();

  // Ids run across the layers' edits.
  const auto ground_file = site_dir / ground_layer_file::kDir / ground_layer_file::kEdits;
  const auto boundary_file = site_dir / boundary_layer_file::kDir / boundary_layer_file::kEdits;
  const auto structure_file =
      site_dir / structure_layer_file::kDir / structure_layer_file::kEdits;
  std::vector<GroundEdit> ground = load_ground_edits(ground_file);
  std::vector<GroundEdit> boundary = load_ground_edits(boundary_file);
  std::vector<GroundEdit> structures = load_ground_edits(structure_file);
  // One more than the highest, so an id is never reused after a delete.
  long highest = 0;
  for (const auto* edits : {&ground, &boundary, &structures}) {
    for (const GroundEdit& existing : *edits) {
      if (existing.id.rfind("edit-", 0) == 0) {
        highest = std::max(highest, std::strtol(existing.id.c_str() + 5, nullptr, 10));
      }
    }
  }
  e.id = "edit-" + std::to_string(highest + 1);
  std::vector<GroundEdit>& into = structure ? structures : line ? boundary : ground;
  const auto& file = structure ? structure_file : line ? boundary_file : ground_file;
  into.push_back(e);
  std::filesystem::create_directories(file.parent_path());
  save_ground_edits(into, file);
  log << "edit: " << e.id << " (" << edit_kind_name(e.kind) << ", " << e.polygon.size()
      << " points) -> " << file.string() << std::endl;
  make_site_ground(site_dir, {}, log);
  return e.id;
}

void delete_site_edit(const std::filesystem::path& site_dir, const std::string& id,
                      std::ostream& log) {
  for (const auto& file : {site_dir / ground_layer_file::kDir / ground_layer_file::kEdits,
                           site_dir / boundary_layer_file::kDir / boundary_layer_file::kEdits,
                           site_dir / structure_layer_file::kDir / structure_layer_file::kEdits}) {
    std::vector<GroundEdit> edits = load_ground_edits(file);
    const auto it =
        std::find_if(edits.begin(), edits.end(), [&](const GroundEdit& e) { return e.id == id; });
    if (it == edits.end()) {
      continue;
    }
    edits.erase(it);
    save_ground_edits(edits, file);
    log << "edit: " << id << " deleted from " << file.string() << std::endl;
    make_site_ground(site_dir, {}, log);
    return;
  }
  throw ConfigError("delete-edit: no edit '" + id + "' in " + site_dir.string());
}

void make_site_ground(const std::filesystem::path& site_dir,
                      const std::vector<std::string>& settings, std::ostream& log) {
  MappingConfig config;
  ParamSet params = bind(config);
  params.apply_args(settings);
  config.validate();
  const Site site(site_dir);
  for (const SiteVisit& visit : site.visits()) {
    prepare_for_site(site.package_dir(visit), log);
  }
  site.make_ground_layer(log, config.ground_layer, config.boundary, config.guidance);
  site.make_feature_layer(log, config.features);
  site.make_structure_layer(log);
  // The skyline past what's mapped (from the walks' and stations' sky
  // edges), then the sun (a second or so): needs a walk with GPS.
  try {
    site.make_skyline_layer(log);
  } catch (const std::runtime_error& e) {
    log << "skyline: skipped: " << e.what() << std::endl;
  }
  try {
    site.make_sun_layer(log);
  } catch (const std::runtime_error& e) {
    log << "sun: skipped: " << e.what() << std::endl;
  }
}

void make_site_maps(const std::filesystem::path& site_dir,
                    const std::vector<std::string>& settings, std::ostream& log) {
  MappingConfig config;
  ParamSet params = bind(config);
  params.apply_args(settings);
  config.validate();
  Site(site_dir).make_maps(log, config.sky.config);
  make_site_ground(site_dir, settings, log);
}

void seed_site(const std::filesystem::path& site_dir, double latitude, double longitude,
               const std::filesystem::path& lidar, const std::filesystem::path& footprints,
               const std::vector<std::string>& flags, std::ostream& log) {
  PublicSeedInput input;
  input.latitude = latitude;
  input.longitude = longitude;
  input.lidar = lidar;
  input.footprints = footprints;
  PublicSeedConfig config;
  PublicSunConfig sun;
  std::filesystem::path world_lidar;
  if (!std::isfinite(latitude) || !std::isfinite(longitude) || std::abs(latitude) > 90.0 ||
      std::abs(longitude) > 180.0) {
    throw ConfigError("seed: the anchor's latitude and longitude are out of range");
  }
  if (lidar.empty()) throw ConfigError("seed: no lidar file");
  auto number = [](const std::string& flag, const std::string& value) {
    std::istringstream in(value);
    in.imbue(std::locale::classic());
    double v = 0.0;
    if (!(in >> v) || !std::isfinite(v) || v <= 0.0) {
      throw ConfigError("seed: " + flag + " needs a positive number, not '" + value + "'");
    }
    return v;
  };
  // "a,b;c,d;..." or "a,b,c,d": numbers, any sign.
  auto numbers = [](const std::string& flag, const std::string& value) {
    std::vector<double> out;
    std::string item;
    for (std::size_t k = 0; k <= value.size(); ++k) {
      if (k == value.size() || value[k] == ',' || value[k] == ';') {
        std::istringstream in(item);
        in.imbue(std::locale::classic());
        double v = 0.0;
        if (!(in >> v) || !std::isfinite(v) || !(in >> std::ws).eof()) {
          throw ConfigError("seed: " + flag + " needs numbers, not '" + value + "'");
        }
        out.push_back(v);
        item.clear();
      } else {
        item += value[k];
      }
    }
    return out;
  };
  for (std::size_t i = 0; i < flags.size(); i += 2) {
    const std::string& flag = flags[i];
    if (i + 1 >= flags.size()) throw ConfigError("seed: " + flag + " needs a value");
    const std::string& value = flags[i + 1];
    if (flag == "--lidar-name") {
      input.lidar_dataset.name = value;
    } else if (flag == "--lidar-captured") {
      input.lidar_dataset.captured = value;
    } else if (flag == "--footprints-name") {
      input.footprint_dataset.name = value;
    } else if (flag == "--footprints-captured") {
      input.footprint_dataset.captured = value;
    } else if (flag == "--boundary") {
      const std::vector<double> v = numbers(flag, value);
      if (v.size() < 6 || v.size() % 2 != 0) {
        throw ConfigError(
            "seed: --boundary needs 3 or more latitude,longitude pairs, "
            "separated by ';'");
      }
      input.boundary.clear();
      for (std::size_t k = 0; k < v.size(); k += 2) {
        if (std::abs(v[k]) > 90.0 || std::abs(v[k + 1]) > 180.0) {
          throw ConfigError("seed: --boundary has a latitude or longitude out of range");
        }
        input.boundary.emplace_back(v[k], v[k + 1]);
      }
    } else if (flag == "--imagery") {
      input.imagery = value;
    } else if (flag == "--imagery-bounds") {
      const std::vector<double> v = numbers(flag, value);
      if (v.size() != 4) {
        throw ConfigError("seed: --imagery-bounds needs south,west,north,east");
      }
      input.imagery_bounds = {v[0], v[1], v[2], v[3]};
    } else if (flag == "--imagery-name") {
      input.imagery_dataset.name = value;
    } else if (flag == "--imagery-captured") {
      input.imagery_dataset.captured = value;
    } else if (flag == "--infrared") {
      input.infrared = value;
    } else if (flag == "--infrared-name") {
      input.infrared_dataset.name = value;
    } else if (flag == "--infrared-captured") {
      input.infrared_dataset.captured = value;
    } else if (flag == "--soil") {
      input.soil = value;
    } else if (flag == "--zone") {
      input.zone = value;
    } else if (flag == "--frost") {
      input.frost = value;
    } else if (flag == "--world-lidar") {
      world_lidar = value;
    } else if (flag == "--vertical-datum") {
      input.vertical_datum = value;
    } else if (flag == "--half-size") {
      config.half_size = number(flag, value);
    } else if (flag == "--cell") {
      config.cell_size = number(flag, value);
    } else if (flag == "--min-tree-top") {
      config.min_tree_top = number(flag, value);
    } else if (flag == "--sample-radius") {
      sun.sample_radius = number(flag, value);
    } else if (flag == "--sample-height") {
      sun.sample_height = number(flag, value);
    } else {
      throw ConfigError("seed: unknown flag " + flag);
    }
  }
  if (!input.imagery.empty() && input.imagery_bounds == std::array<double, 4>{}) {
    throw ConfigError("seed: --imagery needs --imagery-bounds");
  }
  if (!input.infrared.empty() && input.imagery.empty()) {
    throw ConfigError("seed: --infrared needs --imagery (the same bounds)");
  }
  const PublicLayers layers = vg::seed_site(site_dir, input, config, log);
  if (!input.imagery.empty()) {
    // The lidar's views of the image's bounds, beside it: from the inputs the
    // seed kept (the lidar cropped to the square; past it, transparent).
    const auto dir = site_dir / site_file::kPublic;
    const auto kept = dir / public_file::kInput;
    io::write_public_views(kept / public_file::kInputLidar,
                           input.footprints.empty() ? std::filesystem::path()
                                                    : kept / public_file::kInputFootprints,
                           input.imagery_bounds, dir, log);
  }
  // The images the seed kept, decoded, over the image's extent in the site frame.
  const auto dir = site_dir / site_file::kPublic;
  const auto imagery = input.imagery.empty() ? std::nullopt : load_public_imagery(site_dir);
  auto decode_kept = [&](const char* name) -> std::optional<SiteImage> {
    if (!imagery) return std::nullopt;
    for (const char* ext : {".png", ".jpg"}) {
      const auto f = dir / public_file::kInput / (std::string(name) + ext);
      if (!std::filesystem::is_regular_file(f)) continue;
      auto rgb = io::decode_image_file(f);
      if (!rgb) return std::nullopt;
      SiteImage image;
      image.width = rgb->width;
      image.height = rgb->height;
      image.pixels = std::move(rgb->pixels);
      image.x0 = imagery->x0;
      image.y0 = imagery->y0;
      image.x1 = imagery->x1;
      image.y1 = imagery->y1;
      return image;
    }
    return std::nullopt;
  };
  double shift_east = 0.0, shift_north = 0.0;
  if (!input.infrared.empty()) {
    // Paved ground, from the infrared image the seed kept and the layers.
    const auto image = decode_kept(public_file::kInputInfrared);
    if (!image) {
      throw std::runtime_error("seed: couldn't decode the infrared image " +
                               input.infrared.filename().string());
    }
    const PublicPavedConfig paved_config;
    const PublicPaved paved = find_public_paved(layers, *image, paved_config);
    shift_east = paved.shift_east;
    shift_north = paved.shift_north;
    save_public_paved(dir, paved, paved_config);
    std::ostringstream line;
    line.imbue(std::locale::classic());
    line << std::fixed << std::setprecision(1) << "seed: paved ground " << paved.area << " m^2 in "
         << paved.patches << " patches; the image ";
    if (paved.shifted) {
      line << "moved " << std::abs(paved.shift_east) << " m "
           << (paved.shift_east >= 0.0 ? "east" : "west") << " and " << std::abs(paved.shift_north)
           << " m " << (paved.shift_north >= 0.0 ? "north" : "south") << " onto the footprints";
    } else {
      line << "not moved (too few roofs, or too little contrast, to place it)";
    }
    log << line.str() << std::endl;
  }
  if (imagery) {
    // The crowns' colours in the image, moved as the paved ground placed it
    // (not moved without the infrared). An image that won't decode only
    // costs the colours.
    if (const auto image = decode_kept(public_file::kInputImagery)) {
      const auto colours = public_tree_colours(layers, *image, shift_east, shift_north);
      save_public_tree_colours(dir, colours);
      std::size_t distinct = 0;
      for (const auto& c : colours) distinct += c.distinct ? 1 : 0;
      log << "seed: tree colours from the image, " << distinct << " of " << colours.size()
          << " crowns not green" << std::endl;
    } else {
      log << "seed: tree colours skipped: couldn't decode the image" << std::endl;
    }
  }
  make_public_sun_layer(site_dir, sun, log);

  // The world to show in 3D, from the layers as written (the trees with
  // their colours) and the ground past the site from the lidar's coarse
  // levels, if fetched. Without them the world stops at the site.
  const PublicLayers written = load_public_layers(site_dir);
  PublicWorldConfig world_config;
  PublicWorld world = build_public_world(written, load_site_boundary(site_dir), world_config);
  world.name = site_dir.filename().string();
  if (!input.imagery.empty()) {
    world.tree_colours = input.imagery_dataset.name;
    if (!input.imagery_dataset.captured.empty()) {
      world.tree_colours += " " + input.imagery_dataset.captured;
    }
  }
  if (!world_lidar.empty()) {
    try {
      const auto points = read_ept_points(world_lidar, written.anchor.latitude,
                                          written.anchor.longitude,
                                          world_config.far_half_size + world_config.far_cell);
      world.far = far_ground(points, written.anchor, world_config);
    } catch (const std::exception& e) {
      log << "seed: the world past the site skipped: " << e.what() << std::endl;
    }
  }
  save_public_world(dir, world);
  std::ostringstream line;
  line.imbue(std::locale::classic());
  line << "seed: world " << world.buildings.size() << " buildings, " << world.trees.size()
       << " trees";
  if (world.far.width > 0) {
    line << ", the ground " << std::fixed << std::setprecision(0) << world_config.far_half_size
         << " m round in " << world_config.far_cell << " m cells";
  } else {
    line << ", no ground past the site";
  }
  log << line.str() << std::endl;
}

}  // namespace vg::config
