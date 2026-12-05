#pragma once

// The C API's live map builder handle, shared by the files that use it
// (map_builder.cpp, relocalizer.cpp).

#include <vector>

#include "vg_core/map_builder.hpp"
#include "vg_core/pose_jumps.hpp"
#include "vg_core/sensor_data.hpp"
#include "vg_core_c/vg_core_c.h"

struct vg_map_builder {
  vg_map_builder(const vg::MapBuilderConfig& config, bool remove_jumps,
                 const vg::PoseJumpConfig& jump_config)
      : builder(config), remove_pose_jumps(remove_jumps), jumps(jump_config) {}

  vg::MapBuilder builder;
  bool remove_pose_jumps;
  vg::PoseJumpFilter jumps;
  // What update() and block_voxels() last handed out.
  std::vector<vg_height_cell> cells;
  std::vector<int32_t> blocks;
  std::vector<int32_t> voxels;
  // The walked path (body poses as fed, corrected), a pose every 10 cm or
  // so: for relocalization (the terrain, the GPS heading, meters walked).
  std::vector<vg::PoseStamped> path;
};
