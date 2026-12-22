// vg_site: line up walks of one place (map packages) in a shared site frame, and make its current maps.
//
//   vg_site add <site_dir> <package>... [--force] [--config FILE] [--set PATH=VALUE] [flags]
//   vg_site place <site_dir> <package> [--dry-run]
//   vg_site maps <site_dir>
//   vg_site ground <site_dir>
//   vg_site structures <site_dir>
//   vg_site skyline <site_dir>
//   vg_site sun <site_dir>
//   vg_site sun-check <site_dir>
//   vg_site edit <site_dir> ground|not_ground|boundary|not_structure "x y;x y;..." [note]
//   vg_site edit <site_dir> structure_height "x y h;x y h;..." [note]
//   vg_site list <site_dir>
//   vg_site seed <site_dir> --anchor LAT LON --lidar FILE|EPT_DIR [--footprints FILE] [seed flags]
//   vg_site views <out_dir> --bounds S,W,N,E --lidar FILE|EPT_DIR [--footprints FILE]
//
// views renders the lidar to draw a boundary over, beside an aerial image of
// the same bounds (vg_core/public_views.hpp): lidar_crowns.png and
// lidar_bare.png in out_dir.
//
// seed makes a day-zero site from public data before any walk
// (docs/design/day-zero.md, vg_core/public_data.hpp): the site's frame
// becomes east-north-up at the anchor (site.json), and layers/public/ gets the
// lidar's ground, the buildings (footprints with roofs fitted to the lidar)
// and the trees. The lidar is a folder with a fetched EPT dataset (ept.json
// and ept-data/*.laz, as USGS 3DEP publishes), a CSV (latitude, longitude, z,
// class, return, returns) or vg_core's binary lidar file; the footprints GeoJSON (USA
// Structures). Then the sun over it (layers/sun/). Seed flags: --lidar-name,
// --lidar-captured, --footprints-name, --footprints-captured, --vertical-datum, --half-size M,
// --cell M, --min-tree-top M, --sample-radius M, --sample-height M; and the
// user's boundary, drawn over an aerial image: --boundary "LAT,LON;LAT,LON;...",
// which becomes the site's boundary (the sun is then sampled inside it), and
// --imagery FILE --imagery-bounds S,W,N,E [--imagery-name NAME]
// [--imagery-captured WHEN], kept for the map and the crowns' colours
// (layers/public/tree_colours.csv); with --infrared FILE (the same
// bounds in near infrared, red and green) [--infrared-name NAME]
// [--infrared-captured WHEN], the paved ground (layers/public/paved.asc);
// [--world-lidar DIR] (a fetched EPT folder of the lidar's coarse levels) for
// the ground past the site in the 3D world (layers/public/world.json);
// [--soil FILE] (Soil Data Access's answers for the boundary), [--zone FILE]
// (the hardiness grid's tile) and [--frost FILE] (the climate normals' frost-date
// cell) for layers/public/soil.json, zone.json and frost.json.
//
// edit adds a correction (an area that is or isn't ground, a line the
// boundary runs along instead, a line along a wall with its height h over the
// ground at each point, or an area with no structure, in the site frame) and
// remakes the layers. Edits are kept in layers/ground/, layers/boundary/ and
// layers/structures/edits.csv and win over what walks measure; walks recorded
// later that disagree with a ground edit are reported.
//
// ground builds the site's ground layer (layers/ground/, see
// vg_core/ground_layer.hpp): every visit's ground combined, with the edits in
// layers/ground/edits.csv applied; and its feature elements
// (layers/features/, vg_core/features.hpp): posts, lines and blocks matched
// across visits. Settings: the ground_layer and features sections.
//
// structures makes the structures layer alone (layers/structures/, see
// vg_core/structures.hpp): facades and their heights; ground makes it too.
//
// place puts a walk's AR session in a site seeded from public data
// (vg_core/public_placement.hpp, day zero's D4): the walk's ground and walls
// fitted to the lidar's ground and the house's footprint, from its GPS. The
// walk has to have seen a corner of the house (the wall walk); opposite faces
// make it surer. The placement is kept for the session (relocalized.csv), so
// add then puts every walk of that session there. --dry-run only reports.
//
// add registers each package against the visits so far (the first one sets
// the site's frame) and remakes current/. A package missing its terrain maps
// gets them first (surface, ground and terrain stages, with its config.yaml).
// A walk that doesn't line up convincingly isn't added; --force adds it anyway.
// Settings are the site section of config/mapping.yaml, e.g.
//
//   vg_site add garden-site garden-2026-11-09 --set site.min_inliers=0.5

#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "vg_core/config/jobs.hpp"
#include "vg_core/config/mapping_config.hpp"
#include "vg_core/io/public_views_io.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/public_data.hpp"
#include "vg_core/public_placement.hpp"
#include "vg_core/site.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

int usage(const vg::config::ParamSet& params) {
  std::cerr
      << "usage: vg_site add <site_dir> <package>... [--force] [settings]\n"
         "       vg_site place <site_dir> <package> [--dry-run]\n"
         "       vg_site maps <site_dir>\n"
         "       vg_site ground <site_dir>\n"
         "       vg_site localizability <site_dir>\n"
         "       vg_site structures <site_dir>\n"
         "       vg_site skyline <site_dir>\n"
         "       vg_site sun <site_dir>\n"
         "       vg_site sun-check <site_dir>\n"
         "       vg_site edit <site_dir> ground|not_ground|boundary|not_structure "
         "\"x y;x y;...\" [note]\n"
         "       vg_site edit <site_dir> structure_height \"x y h;x y h;...\" [note]\n"
         "       vg_site delete-edit <site_dir> <edit_id>\n"
         "       vg_site list <site_dir>\n"
         "       vg_site seed <site_dir> --anchor LAT LON --lidar FILE|EPT_DIR [--footprints FILE]\n"
         "             [--lidar-name NAME] [--lidar-captured WHEN] [--footprints-name NAME]\n"
         "             [--footprints-captured WHEN]\n"
         "             [--vertical-datum NAME] [--half-size M] [--cell M] [--min-tree-top M]\n"
         "             [--sample-radius M] [--sample-height M]\n"
         "             [--boundary \"LAT,LON;LAT,LON;...\"]\n"
         "             [--imagery FILE --imagery-bounds S,W,N,E] [--imagery-name NAME]\n"
         "             [--imagery-captured WHEN]\n"
         "             [--infrared FILE] [--infrared-name NAME] [--infrared-captured WHEN]\n"
         "             [--world-lidar EPT_DIR] [--soil FILE] [--zone FILE] [--frost FILE]\n"
         "       vg_site views <out_dir> --bounds S,W,N,E --lidar FILE|EPT_DIR [--footprints FILE]\n"
      << params.flags_help();
  return 2;
}

// place: the package's AR session in the seeded site, from the public layers.
int place(const std::filesystem::path& site_dir, const std::vector<std::string>& args) {
  std::filesystem::path package;
  bool dry_run = false;
  for (std::size_t i = 2; i < args.size(); ++i) {
    if (args[i] == "--dry-run") {
      dry_run = true;
    } else if (args[i].rfind("--", 0) == 0 || !package.empty()) {
      throw std::invalid_argument("place: unexpected " + args[i]);
    } else {
      package = args[i];
    }
  }
  if (package.empty()) throw std::invalid_argument("place needs a package");
  const vg::PublicLayers layers = vg::load_public_layers(site_dir);
  vg::MapPackage map(package, std::cout);
  const std::string frame = map.metadata().tracking_frame;
  if (frame.empty()) {
    throw std::runtime_error("place: " + package.string() +
                             " has no tracking frame (recorded before capture format 0.2)");
  }
  const vg::PublicPlacementConfig config;
  const vg::PlacementEvidence evidence = vg::placement_evidence(map, layers.anchor, config);
  const vg::PublicPlacement placed =
      vg::place_on_public_layers(layers, evidence, config, std::cout);
  if (!placed.placed) {
    std::cerr << "vg_site: not placed: " << placed.problem << "\n";
    return 1;
  }
  const vg::MapTransform& t = placed.site_from_world;
  std::cout << "place: AR session " << frame << ": yaw " << t.yaw * 180.0 / kPi << " deg, at ("
            << t.translation.x() << ", " << t.translation.y() << ", " << t.translation.z()
            << ") m in the site" << (placed.opposite_faces ? "" : " (eave assumed)") << "\n";
  if (dry_run) {
    std::cout << "place: --dry-run: not kept\n";
    return 0;
  }
  vg::Site(site_dir).place_tracking_frame(frame, t);
  std::cout << "place: kept; vg_site add puts the session's walks there\n";
  return 0;
}

int seed(const std::filesystem::path& site_dir, const std::vector<std::string>& args) {
  double latitude = std::nan(""), longitude = std::nan("");
  std::filesystem::path lidar, footprints;
  std::vector<std::string> flags;
  for (std::size_t i = 2; i < args.size(); ++i) {
    const std::string& a = args[i];
    auto next = [&]() -> const std::string& {
      if (i + 1 >= args.size()) throw std::invalid_argument(a + " needs a value");
      return args[++i];
    };
    if (a == "--anchor") {
      latitude = std::stod(next());
      longitude = std::stod(next());
    } else if (a == "--lidar") {
      lidar = next();
    } else if (a == "--footprints") {
      footprints = next();
    } else {
      flags.push_back(a);
      flags.push_back(next());
    }
  }
  if (std::isnan(latitude) || lidar.empty()) {
    throw std::invalid_argument("seed needs --anchor LAT LON and --lidar FILE|EPT_DIR");
  }
  vg::config::seed_site(site_dir, latitude, longitude, lidar, footprints, flags, std::cout);
  return 0;
}

int views(const std::filesystem::path& out_dir, const std::vector<std::string>& args) {
  std::array<double, 4> bounds{};
  bool have_bounds = false;
  std::filesystem::path lidar, footprints;
  for (std::size_t i = 2; i < args.size(); ++i) {
    const std::string& a = args[i];
    if (i + 1 >= args.size()) throw std::invalid_argument(a + " needs a value");
    const std::string& v = args[++i];
    if (a == "--bounds") {
      std::stringstream in(v);
      std::string part;
      std::size_t n = 0;
      while (std::getline(in, part, ',')) {
        if (n == 4) throw std::invalid_argument("--bounds needs S,W,N,E");
        bounds[n++] = std::stod(part);
      }
      if (n != 4) throw std::invalid_argument("--bounds needs S,W,N,E");
      have_bounds = true;
    } else if (a == "--lidar") {
      lidar = v;
    } else if (a == "--footprints") {
      footprints = v;
    } else {
      throw std::invalid_argument("views: unknown flag " + a);
    }
  }
  if (!have_bounds || lidar.empty()) {
    throw std::invalid_argument("views needs --bounds S,W,N,E and --lidar FILE|EPT_DIR");
  }
  vg::io::write_public_views(lidar, footprints, bounds, out_dir, std::cout);
  return 0;
}

void list(const vg::Site& site) {
  if (const auto anchor = vg::load_site_anchor(site.dir())) {
    std::cout << "seeded from public data: frame east-north-up at " << std::setprecision(10)
              << anchor->latitude << ", " << anchor->longitude << std::setprecision(6) << "\n";
  }
  std::cout << site.visits().size() << " visits, oldest first:\n";
  int n = 0;
  for (const vg::SiteVisit& v : site.visits()) {
    const auto& t = v.site_from_map;
    std::cout << std::setw(3) << ++n << "  " << (v.recorded.empty() ? "(time unknown)" : v.recorded)
              << "  " << v.package.generic_string() << "\n     yaw " << std::fixed
              << std::setprecision(1) << t.yaw * 180.0 / kPi << " deg, shift ("
              << std::setprecision(2) << t.translation.x() << ", " << t.translation.y() << ", "
              << t.translation.z() << ") m";
    if (v.fit) {
      std::cout << "; within 30 cm " << std::setprecision(0) << 100.0 * v.fit->inliers_30cm
                << "% of " << 100.0 * v.fit->overlap << "% overlap";
    } else {
      std::cout << "; sets the site frame";
    }
    std::cout << std::defaultfloat << std::setprecision(6) << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  vg::config::MappingConfig config;
  vg::config::ParamSet params = vg::config::bind(config);
  std::vector<std::string> args(argv + 1, argv + argc);
  if (args.size() < 2 || args[0] == "--help" || args[0] == "-h") {
    return usage(params);
  }
  const std::string command = args[0];
  const std::filesystem::path site_dir = args[1];
  if (command == "delete-edit") {
    if (args.size() != 3) {
      return usage(params);
    }
    try {
      vg::config::delete_site_edit(site_dir, args[2], std::cout);
      return 0;
    } catch (const vg::config::ConfigError& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 2;
    } catch (const std::exception& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 1;
    }
  }
  if (command == "edit") {
    if (args.size() < 4) {
      return usage(params);
    }
    std::string note;
    for (std::size_t i = 4; i < args.size(); ++i) {
      note += (i > 4 ? " " : "") + args[i];
    }
    try {
      vg::config::add_site_edit(site_dir, args[2], args[3], note, std::cout);
      return 0;
    } catch (const vg::config::ConfigError& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 2;
    } catch (const std::exception& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 1;
    }
  }
  if (command == "views") {
    try {
      return views(site_dir, args);
    } catch (const std::invalid_argument& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return usage(params);
    } catch (const std::exception& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 1;
    }
  }
  if (command == "place") {
    try {
      return place(site_dir, args);
    } catch (const std::invalid_argument& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return usage(params);
    } catch (const std::exception& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 1;
    }
  }
  if (command == "seed") {
    try {
      return seed(site_dir, args);
    } catch (const std::invalid_argument& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return usage(params);
    } catch (const vg::config::ConfigError& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 2;
    } catch (const std::exception& e) {
      std::cerr << "vg_site: " << e.what() << "\n";
      return 1;
    }
  }
  std::vector<std::filesystem::path> packages;
  std::vector<std::string> settings;
  bool force = false;
  for (std::size_t i = 2; i < args.size(); ++i) {
    if (args[i] == "--force") {
      force = true;
    } else if (args[i].rfind("--", 0) == 0) {
      settings.assign(args.begin() + static_cast<std::ptrdiff_t>(i), args.end());
      break;
    } else {
      packages.emplace_back(args[i]);
    }
  }
  if ((command == "add") == packages.empty() ||
      (command != "add" && command != "maps" && command != "ground" && command != "list" &&
       command != "localizability" && command != "structures" && command != "skyline" &&
       command != "sun" && command != "sun-check")) {
    return usage(params);
  }
  try {
    bool all_added = true;
    if (command == "add") {
      all_added = vg::config::add_to_site(site_dir, packages, force, settings, std::cout);
    } else if (command == "maps") {
      vg::config::make_site_maps(site_dir, settings, std::cout);
    } else if (command == "ground") {
      vg::config::make_site_ground(site_dir, settings, std::cout);
    } else if (command == "structures") {
      vg::Site(site_dir).make_structure_layer(std::cout);
      return 0;
    } else if (command == "skyline") {
      // The skyline past what's mapped (layers/skyline/, stage 4.3).
      vg::Site(site_dir).make_skyline_layer(std::cout);
      return 0;
    } else if (command == "sun-check") {
      // The phone's sun checks against the sun layer's occluders (4.6).
      vg::Site(site_dir).check_sun(std::cout);
      return 0;
    } else if (command == "sun") {
      // Direct sun by month and the sky view (layers/sun/, stage 4.1).
      vg::Site(site_dir).make_sun_layer(std::cout);
      return 0;
    } else if (command == "localizability") {
      // Where a new walk's first metres can be placed (relocalization).
      vg::Site(site_dir).make_localizability_layer(std::cout);
      return 0;
    }
    list(vg::Site(site_dir));
    return all_added ? 0 : 1;
  } catch (const vg::config::ConfigError& e) {
    std::cerr << "vg_site: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "vg_site: " << e.what() << "\n";
    return 1;
  }
}
