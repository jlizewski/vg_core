// The C API's structures: vg::LiveRooflines behind a handle.

#include <vector>

#include "common.hpp"
#include "vg_core/structures.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_structures {
  explicit vg_structures(vg::LiveRooflines l) : live(std::move(l)) {}
  vg::LiveRooflines live;
  std::vector<vg_structure_stretch> stretches;
  std::vector<vg_structure_station> stations;
};

namespace {

int32_t source_of(vg::FacadeStretch::Source s) {
  switch (s) {
    case vg::FacadeStretch::Source::Traced:
      return VG_STRETCH_TRACED;
    case vg::FacadeStretch::Source::Depth:
      return VG_STRETCH_DEPTH;
    case vg::FacadeStretch::Source::Edited:
      return VG_STRETCH_EDITED;
    case vg::FacadeStretch::Source::Carved:
      return VG_STRETCH_CARVED;
    case vg::FacadeStretch::Source::Unknown:
      break;
  }
  return VG_STRETCH_UNKNOWN;
}

void copy(const Eigen::Vector3d& v, double out[3]) {
  out[0] = v.x();
  out[1] = v.y();
  out[2] = v.z();
}

}  // namespace

vg_status vg_structures_open(const char* site_dir, const char* tracking_frame,
                             vg_structures** out) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    require(tracking_frame, "tracking_frame");
    require(out, "out");
    auto* s = new vg_structures(vg::LiveRooflines::for_site(site, tracking_frame));
    for (const auto& w : s->live.stations()) {
      vg_structure_station st{};
      st.facade = static_cast<int32_t>(w.facade);
      copy(w.position, st.position);
      st.heading = w.heading;
      copy(w.target, st.target);
      st.distance = w.station.distance;
      st.look_up = w.station.look_up;
      st.expected = w.station.expected;
      st.s_from = w.station.s_from;
      st.s_to = w.station.s_to;
      st.reason = w.station.reason == "unknown" ? VG_STATION_UNKNOWN
                  : w.station.reason == "depth" ? VG_STATION_DEPTH
                                                : VG_STATION_DOUBTFUL;
      s->stations.push_back(st);
    }
    *out = s;
  });
}

void vg_structures_free(vg_structures* structures) { delete structures; }

vg_status vg_structures_add_depth(vg_structures* structures, const vg_depth_frame* frame,
                                  const vg_pose* world_from_camera) {
  return guard([&] {
    require(structures, "structures");
    require(frame, "frame");
    require(world_from_camera, "world_from_camera");
    structures->live.add_frame(vg::c_api::to_depth_frame(*frame),
                               vg::c_api::to_isometry(*world_from_camera));
  });
}

vg_status vg_structures_stretches(vg_structures* structures,
                                  const vg_structure_stretch** stretches, size_t* count) {
  return guard([&] {
    require(structures, "structures");
    require(stretches, "stretches");
    require(count, "count");
    structures->stretches.clear();
    for (const auto& s : structures->live.stretches()) {
      vg_structure_stretch out{};
      out.facade = static_cast<int32_t>(s.facade);
      copy(s.from, out.from);
      copy(s.to, out.to);
      out.height = s.height;
      out.source = source_of(s.source);
      out.live_hits = static_cast<int32_t>(s.live_hits);
      out.live_height = s.live_height;
      structures->stretches.push_back(out);
    }
    *stretches = structures->stretches.data();
    *count = structures->stretches.size();
  });
}

vg_status vg_structures_stations(const vg_structures* structures,
                                 const vg_structure_station** stations, size_t* count) {
  return guard([&] {
    require(structures, "structures");
    require(stations, "stations");
    require(count, "count");
    *stations = structures->stations.data();
    *count = structures->stations.size();
  });
}
