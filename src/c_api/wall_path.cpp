// The C API's wall walk path: vg::WallPath behind a handle, after
// vg::PoseJumpFilter.

#include "vg_core/wall_path.hpp"

#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "common.hpp"
#include "vg_core/pose_jumps.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_wall_path {
  vg_wall_path(const vg::WallPathConfig& config, bool undo) : path(config), undo_jumps(undo) {}
  vg::WallPath path;
  bool undo_jumps;
  vg::PoseJumpFilter jumps;
  // The tracker's current world from the jump-free one WallPath works in:
  // the inverse of the filter's correction.
  Eigen::Isometry3d tracker_from_path = Eigen::Isometry3d::Identity();
  std::array<std::vector<double>, 5> points;  // vg_wall_path_points' arrays, by which.
};

namespace {

void put(double out[3], const Eigen::Vector3d& p) {
  out[0] = p.x();
  out[1] = p.y();
  out[2] = p.z();
}

void fill_state(const vg_wall_path& path, vg_wall_path_state* out) {
  const vg::WallPathState& s = path.path.state();
  const Eigen::Isometry3d& t = path.tracker_from_path;
  vg_wall_path_state state{};
  state.time = s.time;
  put(state.position, t * s.position);
  state.wall = s.wall ? 1 : 0;
  if (s.wall) {
    put(state.target, t * s.target);
    put(state.wall_point, t * s.wall_point);
    state.wall_distance = s.wall_distance;
    state.facing_deg = s.facing_deg;
  }
  state.moving = std::isnan(s.travel_facing_deg) ? 0 : 1;
  state.travel_facing_deg = state.moving != 0 ? s.travel_facing_deg : 0.0;
  state.turn_rate_deg = s.turn_rate_deg;
  state.speed = s.speed;
  state.side = s.side;
  state.cue = static_cast<int32_t>(s.cue);
  state.walked = s.walked;
  state.loop_closed = s.loop_closed ? 1 : 0;
  state.loop_gap = s.loop_closed ? s.loop_gap : 0.0;
  state.jumps_undone = static_cast<int32_t>(path.jumps.jumps());
  state.restarts = s.jumps;
  state.restarted = s.jumped ? 1 : 0;
  state.wall_cells = s.wall_cells;
  state.path_points = s.path.size();
  *out = state;
}

}  // namespace

const char* vg_wall_cue_name(int32_t cue) {
  if (cue < VG_WALL_CUE_NONE || cue > VG_WALL_CUE_WALK_ALONG) return "?";
  return vg::wall_cue_name(static_cast<vg::WallCue>(cue));
}

vg_status vg_wall_path_config_defaults(vg_wall_path_config* config) {
  return guard([&] {
    require(config, "config");
    const vg::WallPathConfig d;
    vg_wall_path_config c{};
    c.standoff = d.standoff;
    c.distance_tolerance = d.distance_tolerance;
    c.lookahead = d.lookahead;
    c.target_ahead = d.target_ahead;
    c.target_height = d.target_height;
    c.max_turn_rate_deg = d.max_turn_rate_deg;
    c.max_facing_off_deg = d.max_facing_off_deg;
    c.min_top = d.min_top;
    c.min_loop = d.min_loop;
    c.close_radius = d.close_radius;
    c.undo_jumps = 1;
    *config = c;
  });
}

vg_status vg_wall_path_new(const vg_wall_path_config* config, vg_wall_path** out) {
  return guard([&] {
    require(out, "out");
    vg::WallPathConfig c;
    bool undo = true;
    if (config != nullptr) {
      if (!(config->standoff > 0.0) || !(config->lookahead > 0.0) ||
          !(config->distance_tolerance >= 0.0) || !(config->target_ahead >= 0.0) ||
          !(config->min_loop >= 0.0) || !(config->close_radius > 0.0)) {
        throw std::invalid_argument(
            "standoff, lookahead and close_radius must be positive; distance_tolerance, "
            "target_ahead and min_loop not negative");
      }
      c.standoff = config->standoff;
      c.distance_tolerance = config->distance_tolerance;
      c.lookahead = config->lookahead;
      c.target_ahead = config->target_ahead;
      c.target_height = config->target_height;
      c.max_turn_rate_deg = config->max_turn_rate_deg;
      c.max_facing_off_deg = config->max_facing_off_deg;
      c.min_top = config->min_top;
      c.min_loop = config->min_loop;
      c.close_radius = config->close_radius;
      undo = config->undo_jumps != 0;
    }
    *out = new vg_wall_path(c, undo);
  });
}

void vg_wall_path_free(vg_wall_path* path) { delete path; }

vg_status vg_wall_path_add_depth(vg_wall_path* path, const vg_depth_frame* frame,
                                 const vg_pose* world_from_camera, vg_wall_path_state* out) {
  return guard([&] {
    require(path, "path");
    require(frame, "frame");
    require(world_from_camera, "world_from_camera");
    vg::PoseStamped pose;
    pose.timestamp = frame->timestamp_ns;
    pose.world_from_frame = vg::c_api::to_isometry(*world_from_camera);
    if (path->undo_jumps) {
      pose = path->jumps.correct(pose);
      path->tracker_from_path = path->jumps.correction().inverse();
    }
    path->path.add_frame(vg::c_api::to_depth_frame(*frame), pose.world_from_frame);
    if (out != nullptr) fill_state(*path, out);
  });
}

vg_status vg_wall_path_get_state(const vg_wall_path* path, vg_wall_path_state* out) {
  return guard([&] {
    require(path, "path");
    require(out, "out");
    fill_state(*path, out);
  });
}

vg_status vg_wall_path_points(vg_wall_path* path, int32_t which, const double** xyz,
                              size_t* count) {
  return guard([&] {
    require(path, "path");
    require(xyz, "xyz");
    require(count, "count");
    if (which < VG_WALL_PATH_AHEAD || which > VG_WALL_PATH_PREVIOUS_WALLS) {
      throw std::invalid_argument("which must be a VG_WALL_PATH_* value");
    }
    std::vector<Eigen::Vector3d> walls;
    const std::vector<Eigen::Vector3d>* points = nullptr;
    switch (which) {
      case VG_WALL_PATH_AHEAD:
        points = &path->path.state().path;
        break;
      case VG_WALL_PATH_TRAIL:
        points = &path->path.trail();
        break;
      case VG_WALL_PATH_WALLS:
        walls = path->path.walls();
        points = &walls;
        break;
      case VG_WALL_PATH_PREVIOUS_TRAIL:
        points = &path->path.previous_trail();
        break;
      default:
        points = &path->path.previous_walls();
        break;
    }
    std::vector<double>& out = path->points[static_cast<std::size_t>(which)];
    out.clear();
    out.reserve(points->size() * 3);
    for (const Eigen::Vector3d& p : *points) {
      const Eigen::Vector3d q = path->tracker_from_path * p;
      out.push_back(q.x());
      out.push_back(q.y());
      out.push_back(q.z());
    }
    *xyz = out.data();
    *count = points->size();
  });
}
