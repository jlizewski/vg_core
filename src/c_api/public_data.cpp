// The C API's day zero: seeding a site from public data, and reading its
// public layers (vg::load_public_layers), flattened into C arrays the handle
// owns.

#include "vg_core/public_data.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "vg_core/config/jobs.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/io/public_views_io.hpp"
#include "vg_core/public_objects.hpp"
#include "vg_core/public_paved.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_public_layers {
  std::filesystem::path dir;
  vg::PublicLayers layers;
  std::vector<vg::PublicDataset> sets;
  std::vector<vg_public_dataset> datasets;
  std::vector<std::vector<double>> outlines;
  std::vector<vg_public_building> buildings;
  std::vector<vg_public_tree> trees;
  std::optional<vg::PublicImagery> imagery;
  std::string imagery_file;  // UTF-8.
  std::string crowns_file, bare_file;
};

vg_status vg_site_seed(const char* site_dir, double latitude, double longitude,
                       const char* lidar_path, const char* footprints_path,
                       const char* const* flags, size_t flag_count, vg_log_fn log,
                       void* user_data) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    const auto lidar = vg::c_api::path_of(lidar_path, "lidar_path");
    const std::filesystem::path footprints =
        footprints_path ? std::filesystem::u8path(footprints_path) : std::filesystem::path();
    const auto args = vg::c_api::strings(flags, flag_count, "flags");
    vg::c_api::Log out(log, user_data);
    vg::config::seed_site(site, latitude, longitude, lidar, footprints, args, out.stream());
  });
}

vg_status vg_site_remove_objects(const char* site_dir, const char* const* ids, size_t count,
                                 vg_log_fn log, void* user_data) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    const auto list = vg::c_api::strings(ids, count, "ids");
    vg::c_api::Log out(log, user_data);
    vg::set_removed_objects(site, list, out.stream());
  });
}

vg_status vg_public_views(const char* lidar_path, const char* footprints_path, double south,
                          double west, double north, double east, const char* out_dir,
                          vg_log_fn log, void* user_data) {
  return guard([&] {
    const auto lidar = vg::c_api::path_of(lidar_path, "lidar_path");
    const auto dir = vg::c_api::path_of(out_dir, "out_dir");
    const std::filesystem::path footprints =
        footprints_path ? std::filesystem::u8path(footprints_path) : std::filesystem::path();
    vg::c_api::Log out(log, user_data);
    vg::io::write_public_views(lidar, footprints, {south, west, north, east}, dir, out.stream());
  });
}

vg_status vg_public_layers_open(const char* site_dir, vg_public_layers** out) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    require(out, "out");
    auto h = std::make_unique<vg_public_layers>();
    h->dir = site;
    h->layers = vg::load_public_layers(site);
    h->sets = vg::load_public_datasets(site);
    h->imagery = vg::load_public_imagery(site);
    if (h->imagery) {
      h->imagery_file = h->imagery->file.u8string();
      if (!h->imagery->crowns.empty()) h->crowns_file = h->imagery->crowns.u8string();
      if (!h->imagery->bare.empty()) h->bare_file = h->imagery->bare.u8string();
    }
    for (const auto& d : h->sets) {
      h->datasets.push_back({d.role.c_str(), d.name.c_str(), d.captured.c_str(), d.licence.c_str(),
                             d.attribution.c_str(), d.file.c_str(), d.sha256.c_str()});
    }
    h->outlines.reserve(h->layers.buildings.size());
    for (const auto& b : h->layers.buildings) {
      std::vector<double>& xy = h->outlines.emplace_back();
      for (const auto& p : b.outline) {
        xy.push_back(p.x());
        xy.push_back(p.y());
      }
      vg_public_building c{};
      c.id = b.id.c_str();
      c.house = b.house ? 1 : 0;
      c.roof_source = static_cast<int32_t>(b.roof_source);
      c.roof_planes = static_cast<int32_t>(b.planes.size());
      c.area = b.area;
      c.eaves = b.eaves;
      c.ridge = b.ridge;
      c.outline = xy.data();
      c.outline_count = b.outline.size();
      h->buildings.push_back(c);
    }
    for (const auto& t : h->layers.trees) {
      h->trees.push_back({t.top.x(), t.top.y(), t.height, t.radius, t.base, t.through,
                          t.standalone ? 1 : 0, t.has_colour ? 1 : 0, t.colour.x(), t.colour.y(),
                          t.colour.z(), t.distinct_colour ? 1 : 0});
    }
    *out = h.release();
  });
}

void vg_public_layers_free(vg_public_layers* layers) { delete layers; }

vg_status vg_public_layers_get_info(const vg_public_layers* layers, vg_public_info* out) {
  return guard([&] {
    require(layers, "layers");
    require(out, "out");
    vg_public_info info{};
    info.latitude = layers->layers.anchor.latitude;
    info.longitude = layers->layers.anchor.longitude;
    info.ground_height = layers->layers.anchor.ground_height;
    info.cell_size = layers->layers.ground.cell_size;
    info.dataset_count = layers->datasets.size();
    info.building_count = layers->buildings.size();
    info.tree_count = layers->trees.size();
    info.has_house = layers->layers.house() != nullptr ? 1 : 0;
    *out = info;
  });
}

vg_status vg_public_layers_datasets(const vg_public_layers* layers,
                                    const vg_public_dataset** datasets, size_t* count) {
  return guard([&] {
    require(layers, "layers");
    require(datasets, "datasets");
    require(count, "count");
    *datasets = layers->datasets.data();
    *count = layers->datasets.size();
  });
}

vg_status vg_public_layers_buildings(const vg_public_layers* layers,
                                     const vg_public_building** buildings, size_t* count) {
  return guard([&] {
    require(layers, "layers");
    require(buildings, "buildings");
    require(count, "count");
    *buildings = layers->buildings.data();
    *count = layers->buildings.size();
  });
}

vg_status vg_public_layers_trees(const vg_public_layers* layers, const vg_public_tree** trees,
                                 size_t* count) {
  return guard([&] {
    require(layers, "layers");
    require(trees, "trees");
    require(count, "count");
    *trees = layers->trees.data();
    *count = layers->trees.size();
  });
}

vg_status vg_public_layers_grid(const vg_public_layers* layers, int32_t which, vg_grid** out) {
  return guard([&] {
    require(layers, "layers");
    require(out, "out");
    auto grid = std::make_unique<vg_grid>();
    switch (which) {
      case VG_PUBLIC_GRID_GROUND:
        grid->map = layers->layers.ground;
        break;
      case VG_PUBLIC_GRID_GROUND_SOURCE:
        grid->map = layers->layers.ground;
        for (std::size_t i = 0; i < grid->map.heights.size(); ++i) {
          const auto s = layers->layers.ground_source[i];
          grid->map.heights[i] = s == vg::Provenance::None ? std::nanf("") : static_cast<float>(s);
        }
        break;
      case VG_PUBLIC_GRID_CANOPY_TOP:
        grid->map = layers->layers.canopy_top;
        break;
      case VG_PUBLIC_GRID_CANOPY_BASE:
        grid->map = layers->layers.canopy_base;
        break;
      case VG_PUBLIC_GRID_CANOPY_THROUGH:
        grid->map = layers->layers.canopy_through;
        break;
      case VG_PUBLIC_GRID_PAVED: {
        const auto file = layers->dir / vg::site_file::kPublic / vg::public_file::kPaved;
        if (!std::filesystem::is_regular_file(file)) {
          throw std::runtime_error(
              "the site was seeded without an infrared image: no paved ground");
        }
        grid->map = vg::load_height_map(file);
        break;
      }
      default:
        throw std::invalid_argument("which: not a VG_PUBLIC_GRID_* value");
    }
    *out = grid.release();
  });
}

vg_status vg_public_layers_imagery(const vg_public_layers* layers, vg_public_imagery* out) {
  return guard([&] {
    require(layers, "layers");
    require(out, "out");
    vg_public_imagery c{};
    c.file = layers->imagery_file.c_str();
    c.lidar_crowns = layers->crowns_file.c_str();
    c.lidar_bare = layers->bare_file.c_str();
    if (const auto& im = layers->imagery) {
      c.south = im->south;
      c.west = im->west;
      c.north = im->north;
      c.east = im->east;
      c.x0 = im->x0;
      c.y0 = im->y0;
      c.x1 = im->x1;
      c.y1 = im->y1;
    }
    *out = c;
  });
}
