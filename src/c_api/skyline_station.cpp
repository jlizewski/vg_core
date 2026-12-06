// The C API's skyline station: vg::SkylineStation behind a handle.

#include <cmath>
#include <vector>

#include "common.hpp"
#include "vg_core/skyline.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_skyline_station {
  vg::SkylineStation station;
  std::vector<vg_skyline_spot> spots;
};

vg_status vg_skyline_station_new(vg_skyline_station** out) {
  return guard([&] {
    require(out, "out");
    *out = new vg_skyline_station();
  });
}

void vg_skyline_station_free(vg_skyline_station* station) { delete station; }

vg_status vg_skyline_station_add_depth(vg_skyline_station* station, const vg_depth_frame* frame,
                                       const vg_pose* world_from_camera) {
  return guard([&] {
    require(station, "station");
    require(frame, "frame");
    require(world_from_camera, "world_from_camera");
    station->station.add(vg::c_api::to_depth_frame(*frame),
                         vg::c_api::to_isometry(*world_from_camera));
  });
}

vg_status vg_skyline_station_spots(vg_skyline_station* station, const vg_skyline_spot** spots,
                                   size_t* count, vg_skyline_station_state* state) {
  return guard([&] {
    require(station, "station");
    require(spots, "spots");
    require(count, "count");
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    station->spots.clear();
    for (const vg::SkylineSpot& s : station->station.spots()) {
      vg_skyline_spot out{};
      out.position[0] = s.position.x();
      out.position[1] = s.position.y();
      out.position[2] = s.position.z();
      out.frames = static_cast<int32_t>(s.frames);
      out.seen = s.seen;
      out.horizon = std::isnan(s.horizon_deg) ? 0.0 : s.horizon_deg * kDeg;
      station->spots.push_back(out);
    }
    *spots = station->spots.data();
    *count = station->spots.size();
    if (state != nullptr) {
      const vg::SkylineStationConfig& config = station->station.config();
      state->current = station->station.current();
      state->spots_done = station->station.spots_done();
      state->spots_wanted = config.done_spots;
      state->done = station->station.done() ? 1 : 0;
      state->done_seen = config.done_seen;
      state->spot_spacing = config.spot_spacing;
      state->far_share = station->station.far_share();
    }
  });
}
