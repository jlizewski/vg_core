// The C API's relocalization: vg::Relocalizer behind a handle, fed from a
// live map builder; placing a tracking frame; the localizability layer.

#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "map_builder_handle.hpp"
#include "vg_core/geo_reference.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/public_data.hpp"
#include "vg_core/public_placement.hpp"
#include "vg_core/relocalizer.hpp"
#include "vg_core/site.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_relocalizer {
  vg_relocalizer(std::filesystem::path dir, std::ostream& log)
      : site(std::move(dir)), relocalizer(site, vg::RelocalizationConfig{}, log) {}
  vg::Site site;
  vg::Relocalizer relocalizer;
  std::optional<vg::HeadingPrior> heading;
  std::optional<vg::PositionHint> position;
  std::vector<vg::GpsFix> fixes;
};

namespace {

vg_site_placement to_c(const vg::MapTransform& t) {
  return {t.yaw, t.translation.x(), t.translation.y(), t.translation.z()};
}

}  // namespace

vg_status vg_relocalizer_open(const char* site_dir, vg_relocalizer** out) {
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    require(out, "out");
    if (vg::Site(dir).visits().empty()) {
      throw std::runtime_error("relocalizer: " + dir.string() + " has no walks to place against");
    }
    std::ostringstream log;
    *out = new vg_relocalizer(dir, log);
  });
}

void vg_relocalizer_free(vg_relocalizer* relocalizer) { delete relocalizer; }

vg_status vg_relocalizer_set_heading(vg_relocalizer* relocalizer, double yaw, double sigma) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    if (!(sigma > 0.0) || !std::isfinite(yaw)) {
      throw std::invalid_argument("heading: yaw must be finite and sigma positive");
    }
    relocalizer->heading = vg::HeadingPrior{yaw, sigma};
  });
}

vg_status vg_relocalizer_set_position(vg_relocalizer* relocalizer, double site_x, double site_y,
                                      double world_x, double world_y, double radius) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    if (!std::isfinite(site_x) || !std::isfinite(site_y) || !std::isfinite(world_x) ||
        !std::isfinite(world_y) || !std::isfinite(radius) || radius < 0.0) {
      throw std::invalid_argument("position: points must be finite and radius 0 or more");
    }
    if (radius == 0.0) {
      relocalizer->position.reset();
      return;
    }
    relocalizer->position =
        vg::PositionHint{{site_x, site_y}, {world_x, world_y}, radius};
  });
}

vg_status vg_relocalizer_site_position_of_gps(const vg_relocalizer* relocalizer, double latitude,
                                              double longitude, double* site_x, double* site_y) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    require(site_x, "site_x");
    require(site_y, "site_y");
    const auto p = relocalizer->relocalizer.site_position_of_gps(latitude, longitude);
    if (!p) {
      throw std::runtime_error("no walk of the site has GPS to place it by");
    }
    *site_x = p->x();
    *site_y = p->y();
  });
}

vg_status vg_relocalizer_add_gps(vg_relocalizer* relocalizer, const vg_gps_fix* fix) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    require(fix, "fix");
    vg::GpsFix gps;
    gps.timestamp = fix->timestamp_ns;
    gps.latitude = fix->latitude;
    gps.longitude = fix->longitude;
    gps.altitude = fix->altitude;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        gps.position_covariance(r, c) = fix->position_covariance[r * 3 + c];
      }
    }
    relocalizer->fixes.push_back(gps);
  });
}

vg_status vg_relocalizer_try(vg_relocalizer* relocalizer, const vg_map_builder* live,
                             vg_relocalization_state* out) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    require(live, "live");
    require(out, "out");
    // The live map as registration takes it, from its volume and path.
    std::vector<Eigen::Vector3d> path;
    path.reserve(live->path.size());
    double walked = 0.0;
    for (std::size_t i = 0; i < live->path.size(); ++i) {
      path.push_back(live->path[i].world_from_frame.translation());
      if (i > 0) {
        walked += (path[i] - path[i - 1]).head<2>().norm();
      }
    }
    const vg::RegistrationInput input =
        vg::live_registration_input(live->builder.volume(), path);
    const auto geo = vg::estimate_geo_reference(relocalizer->fixes, live->path);
    const vg::RelocalizationTry& t =
        relocalizer->relocalizer.attempt(input, geo, walked, relocalizer->heading,
                                         relocalizer->position);

    vg_relocalization_state state{};
    const auto& placement = relocalizer->relocalizer.placement();
    state.placed = placement ? 1 : 0;
    if (placement) {
      state.placement = to_c(*placement);
      state.placed_at_m = relocalizer->relocalizer.placed_at();
    }
    state.walked_m = walked;
    state.tries = static_cast<int32_t>(relocalizer->relocalizer.tries().size());
    state.has_candidate = t.result.judged ? 1 : 0;
    state.candidate = to_c(t.result.reference_from_map);
    state.overlap = t.result.overlap;
    state.inliers_30cm = t.result.inliers_30cm;
    state.rival_ratio = t.result.rival_ratio;
    state.outside_ratio = t.result.outside_ratio;
    state.hint_disagrees =
        relocalizer->position &&
                t.result.outside_ratio > relocalizer->relocalizer.config().max_outside_ratio
            ? 1
            : 0;
    *out = state;
  });
}

vg_status vg_relocalizer_reject(vg_relocalizer* relocalizer) {
  return guard([&] {
    require(relocalizer, "relocalizer");
    relocalizer->relocalizer.reject();
  });
}

vg_status vg_site_place_tracking_frame(const char* site_dir, const char* tracking_frame,
                                       const vg_site_placement* placement) {
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    require(tracking_frame, "tracking_frame");
    require(placement, "placement");
    vg::MapTransform t;
    t.yaw = placement->yaw;
    t.translation = Eigen::Vector3d(placement->x, placement->y, placement->z);
    vg::Site(dir).place_tracking_frame(tracking_frame, t);
  });
}

vg_status vg_site_place_public(const char* site_dir, const char* package_dir, int32_t keep,
                               vg_public_placement* out, vg_log_fn log, void* user_data) {
  // The faces outlive the call (until the next one on this thread).
  thread_local std::vector<vg_house_face> faces;
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    const auto package = vg::c_api::path_of(package_dir, "package_dir");
    require(out, "out");
    vg::c_api::Log stream(log, user_data);
    const vg::PublicLayers layers = vg::load_public_layers(dir);
    vg::MapPackage map(package, stream.stream());
    const std::string frame = map.metadata().tracking_frame;
    if (frame.empty()) {
      throw std::runtime_error("place: " + package.string() + " has no tracking frame");
    }
    const vg::PublicPlacementConfig config;
    const vg::PublicPlacement p = vg::place_on_public_layers(
        layers, vg::placement_evidence(map, layers.anchor, config), config, stream.stream());
    vg_public_placement r{};
    r.placed = p.placed ? 1 : 0;
    std::snprintf(r.problem, sizeof(r.problem), "%s", p.problem.c_str());
    r.placement.yaw = p.site_from_world.yaw;
    r.placement.x = p.site_from_world.translation.x();
    r.placement.y = p.site_from_world.translation.y();
    r.placement.z = p.site_from_world.translation.z();
    r.eave = p.eave;
    r.score = p.score;
    r.moved_deg = p.moved_deg;
    r.moved_m = p.moved_m;
    r.corner = p.corner ? 1 : 0;
    r.opposite_faces = p.opposite_faces ? 1 : 0;
    r.ground_points = static_cast<int32_t>(p.ground_points);
    r.wall_points = static_cast<int32_t>(p.wall_points);
    r.rival_score = p.rival_score;
    r.rival_deg = p.rival_deg;
    r.rival_m = p.rival_m;
    faces.clear();
    for (const vg::HouseFace& f : p.faces) {
      faces.push_back({f.from.x(), f.from.y(), f.to.x(), f.to.y(), static_cast<int32_t>(f.walls),
                       f.seen, f.inside});
    }
    r.faces = faces.data();
    r.face_count = faces.size();
    if (keep != 0 && p.placed) {
      vg::Site(dir).place_tracking_frame(frame, p.site_from_world);
    }
    *out = r;
  });
}

vg_status vg_site_tracking_frame_placement(const char* site_dir, const char* tracking_frame,
                                           vg_site_placement* out) {
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    require(tracking_frame, "tracking_frame");
    require(out, "out");
    const auto t = vg::Site(dir).placement_of_tracking_frame(tracking_frame);
    if (!t) {
      throw std::runtime_error(std::string("site: the tracking frame ") + tracking_frame +
                               " isn't placed in the site yet");
    }
    out->yaw = t->yaw;
    out->x = t->translation.x();
    out->y = t->translation.y();
    out->z = t->translation.z();
  });
}

vg_status vg_site_make_localizability(const char* site_dir, vg_log_fn log, void* user_data) {
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    vg::c_api::Log out(log, user_data);
    vg::Site(dir).make_localizability_layer(out.stream());
  });
}
