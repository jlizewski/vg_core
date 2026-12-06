// The C API's canopy station: vg::CanopyStation behind a handle.

#include <vector>

#include "common.hpp"
#include "vg_core/canopy_station.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_canopy_station {
  vg::CanopyStation station;
  std::vector<vg_canopy_spot> spots;
};

vg_status vg_canopy_station_new(vg_canopy_station** out) {
  return guard([&] {
    require(out, "out");
    *out = new vg_canopy_station();
  });
}

void vg_canopy_station_free(vg_canopy_station* station) { delete station; }

vg_status vg_canopy_station_add_depth(vg_canopy_station* station, const vg_depth_frame* frame,
                                      const vg_pose* world_from_camera) {
  return guard([&] {
    require(station, "station");
    require(frame, "frame");
    require(world_from_camera, "world_from_camera");
    station->station.add(vg::c_api::to_depth_frame(*frame),
                         vg::c_api::to_isometry(*world_from_camera));
  });
}

vg_status vg_canopy_station_spots(vg_canopy_station* station, const vg_canopy_spot** spots,
                                  size_t* count, vg_canopy_station_state* state) {
  return guard([&] {
    require(station, "station");
    require(spots, "spots");
    require(count, "count");
    station->spots.clear();
    for (const vg::CanopySpot& s : station->station.spots()) {
      vg_canopy_spot out{};
      out.position[0] = s.position.x();
      out.position[1] = s.position.y();
      out.position[2] = s.position.z();
      out.frames = static_cast<int32_t>(s.frames);
      out.seen = s.seen;
      out.cover = s.cover;
      station->spots.push_back(out);
    }
    *spots = station->spots.data();
    *count = station->spots.size();
    if (state != nullptr) {
      const vg::CanopyStationConfig& config = station->station.config();
      state->current = station->station.current();
      state->spots_done = station->station.spots_done();
      state->spots_wanted = config.done_spots;
      state->done = station->station.done() ? 1 : 0;
      state->min_elevation = config.min_elevation_deg * 3.14159265358979323846 / 180.0;
      state->done_seen = config.done_seen;
    }
  });
}
