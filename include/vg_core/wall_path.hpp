#pragma once

// Guiding a wall walk live: the next few metres of ground path along the wall
// beside the walker, a spot on the wall to keep the camera on, cues, and the
// trail walked so far with whether it has closed a loop round the house.
//
// Everything is in the AR session's own world (z up), from what its depth has
// seen of walls so far: no site, no placement. It's built for the corner walk
// that places a seeded site (public_placement.hpp), which needs the walls in
// depth from a few metres, seen square on, while the walker moves sideways
// along them: the motion ARCore tracks best (yard11's run, 2026-12-21: walks
// jumped 0-1 times, stations turning in place 5-9).
//
// The path is wall following. From the walker, each step goes along the
// nearest wall and is pulled toward the standoff distance from it. Round an
// outside corner the nearest wall point stays the corner, so the path arcs
// round it at the standoff; at an inside corner the nearest wall changes and
// the path turns with it. Where the wall seen so far ends, the path only
// arcs round if ground was seen past the end, where the house would be if
// the wall went on: a corner. Otherwise the wall is just unseen yet (out of
// the camera's view) and the path carries straight on. The house stays on the side the walker
// started with (fixed once they've walked a little along a wall).

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "vg_core/sensor_data.hpp"

namespace vg {

struct WallPathConfig {
  // Wall evidence: depth pixels labeled structure, this high over the ground.
  double cell = 0.2;  // The wall grid (m).
  double max_depth = 6.0;
  int stride = 4;  // Every stride-th depth pixel each way.
  std::uint8_t min_confidence = 0;
  double min_wall_height = 0.3;
  double max_wall_height = 3.0;
  int min_hits = 3;  // Depth hits before a cell is wall.
  // And seen this high: walls are tall; beds, bins, tables, air conditioners
  // and cars (all structure to the labeller) are not.
  double min_top = 1.9;
  // Or seen this high and running on out of the top of the view: from 1.5 m
  // away, aiming at the spot, the camera sees only about 1.8 m up a wall
  // (0: off).
  double min_cut_top = 1.5;
  // Ground under the walker when depth hasn't seen any there yet.
  double phone_height = 1.4;
  // Ground-labelled depth this far over the walker's feet is structure: the
  // labeller calls a house's concrete-block footing and window ledges ground,
  // and taking them as ground lifts the ground at the wall to sill height.
  double max_ground_rise = 0.6;
  // And so is ground-labelled depth on a steep surface: the cosine of its tilt
  // must be at least this (0.7: within about 45 degrees of level).
  double min_ground_level = 0.7;
  // A 1 m ground cell's level: this quantile of the ground heights in it.
  double ground_quantile = 0.2;
  // The path.
  double standoff = 2.0;   // How far from the wall to walk (m).
  double reach = 6.0;      // Walls farther than this aren't followed.
  double lookahead = 3.0;  // Path ahead (m).
  double step = 0.25;
  double gain = 0.6;          // Pull toward the standoff, per metre off.
  double smooth = 0.6;        // The nearest wall point: the mean of wall cells this near it.
  double target_ahead = 1.5;  // The camera's spot: the wall by the path this far ahead.
  // ... this high above the ground under the walker (better seen than the
  // ground by the wall, which picks up beds, steps and slope). From 2 m out
  // with the phone at 1.4 m, aiming here frames the ground at the wall's foot
  // and the wall up to about 2 m (min_top).
  double target_height = 1.0;
  // The spot follows its target with this time constant (s), so it glides
  // rather than hops from cell to cell; it jumps only when the target moves
  // further than target_snap (m), as round a corner.
  double target_smoothing = 0.5;
  double target_snap = 2.5;
  double side_after = 1.0;  // Metres walked along a wall before the side is fixed.
  // Cues.
  double max_turn_rate_deg = 30.0;   // Per second.
  double max_facing_off_deg = 35.0;  // The camera's heading off the wall and its spot.
  double distance_tolerance = 1.0;   // Of the standoff.
  double min_speed = 0.15;           // m/s.
  // The trail and its loop.
  double trail_step = 0.25;
  double min_loop = 15.0;     // Walked before the loop can close (m).
  double close_radius = 1.5;  // Back this near the start closes it.
  // A tracking jump: the camera moving further than jump_distance between
  // frames, faster than jump_speed. What was seen before is in the wrong place
  // now: the walls, the ground and the trail start over.
  double jump_distance = 0.3;  // m.
  double jump_speed = 3.0;     // m/s.
};

// What to tell the walker, most pressing first.
enum class WallCue : std::uint8_t {
  None = 0,
  NoWall,       // No wall within reach: turn toward the house.
  TooClose,     // Step out from the wall.
  TurnSlower,   // Turning faster than the tracker likes.
  FaceTheWall,  // Bring the camera back onto its spot.
  TooFar,       // Step in toward the wall.
  WalkAlong,    // A wall, but no direction yet: walk along it.
};

const char* wall_cue_name(WallCue cue);

struct WallPathState {
  double time = 0.0;                                   // Seconds since the first frame.
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // The walker, on the ground.
  bool wall = false;                                   // A wall within reach.
  std::vector<Eigen::Vector3d> path;                 // Ahead, on the ground (empty without a side).
  Eigen::Vector3d target = Eigen::Vector3d::Zero();  // On the wall, for the camera.
  Eigen::Vector3d wall_point = Eigen::Vector3d::Zero();  // Nearest, on the ground.
  double wall_distance = std::numeric_limits<double>::quiet_NaN();
  double facing_deg = std::numeric_limits<double>::quiet_NaN();  // Camera off the wall or its spot.
  double travel_facing_deg = std::numeric_limits<double>::quiet_NaN();  // Camera vs travel.
  double turn_rate_deg = 0.0;  // Camera's heading, per second.
  double speed = 0.0;          // m/s.
  int side = 0;                // +1: house on the left; -1: right; 0: not yet.
  WallCue cue = WallCue::NoWall;
  double walked = 0.0;       // Trail length (m), over all its pieces.
  int jumps = 0;             // Tracking jumps; each starts the walls and trail over.
  bool jumped = false;       // This frame.
  bool loop_closed = false;  // Of the trail since the last jump.
  double loop_gap = std::numeric_limits<double>::quiet_NaN();  // From the start, at closing (m).
  std::size_t wall_cells = 0;
};

class WallPath {
 public:
  explicit WallPath(const WallPathConfig& config = {});

  // A depth frame (with labels: unlabeled frames only move the walker) seen
  // from world_from_camera (optical frame: z forward, y down).
  const WallPathState& add_frame(const DepthFrame& frame,
                                 const Eigen::Isometry3d& world_from_camera);

  const WallPathState& state() const { return state_; }
  // Since the last jump.
  const std::vector<Eigen::Vector3d>& trail() const { return trail_; }
  // The wall cells, on the ground, for drawing.
  std::vector<Eigen::Vector3d> walls() const;
  // The walls and trail before the last tracking jump, where tracking had
  // put them (not where they are now): for showing the walker what was lost.
  const std::vector<Eigen::Vector3d>& previous_walls() const { return previous_walls_; }
  const std::vector<Eigen::Vector3d>& previous_trail() const { return previous_trail_; }

 private:
  struct Cell {
    int hits = 0;
    double sx = 0.0, sy = 0.0;
    double top = 0.0;      // Highest hit above the ground.
    double cut_top = 0.0;  // Highest hit at the top of the view.
    Eigen::Vector2d center() const { return {sx / hits, sy / hits}; }
  };
  // A 1 m cell's ground heights in 5 cm bins. Its level is a low quantile, not
  // the mean: a footing labelled ground shares the cells by the wall with the
  // real ground, and would lift it.
  struct GroundCell {
    int n = 0;
    std::map<int, int> bins;
    double level = 0.0;
    bool ready = false;  // level is set
    bool dirty = false;  // bins changed since
  };
  struct Sample {
    double time;
    Eigen::Vector2d xy;
    double yaw;
  };
  struct Nearest {
    bool found = false;
    Eigen::Vector2d point = Eigen::Vector2d::Zero();
    Eigen::Vector2d normal = Eigen::Vector2d::Zero();  // From the wall toward x.
    double distance = 0.0;
  };

  bool is_wall(const Cell& c) const {
    return c.hits >= config_.min_hits &&
           (c.top >= config_.min_top ||
            (config_.min_cut_top > 0.0 && c.cut_top >= config_.min_cut_top));
  }
  double ground_at(const Eigen::Vector2d& xy, double fallback) const;
  // Whether ground was seen past the end of the wall at wall_end, going along
  // heading, on the house's side of it (normal: from the wall, outward).
  bool open_past(const Eigen::Vector2d& wall_end, const Eigen::Vector2d& heading,
                 const Eigen::Vector2d& normal) const;
  // The way the wall seen near wall_end runs, pointing past that end (the
  // wall cells within 1.5 m, their main direction); nullopt with too few.
  std::optional<Eigen::Vector2d> past_end(const Eigen::Vector2d& wall_end) const;
  // The wall nearest x; with house a unit vector, only walls not behind x
  // looking that way.
  Nearest nearest(const Eigen::Vector2d& x, const Eigen::Vector2d& house) const;

  WallPathConfig config_;
  std::unordered_map<std::int64_t, Cell> cells_;
  std::unordered_set<std::int64_t> open_;  // Cells (cell size) where ground was seen.
  std::unordered_map<std::int64_t, GroundCell> ground_;
  std::vector<Eigen::Vector2d> wall_points_;  // Cache of cells with enough hits.
  std::deque<Sample> history_;
  std::vector<Eigen::Vector3d> trail_;
  double max_from_start_ = 0.0;
  double piece_walked_ = 0.0;  // Since the last jump.
  std::vector<Eigen::Vector3d> previous_walls_;
  std::vector<Eigen::Vector3d> previous_trail_;
  bool spot_valid_ = false;  // The smoothed spot.
  Eigen::Vector3d spot_ = Eigen::Vector3d::Zero();
  double spot_time_ = 0.0;
  double along_ = 0.0;  // Walked along a wall with the provisional side.
  int provisional_ = 0;
  std::int64_t first_time_ = 0;
  bool started_ = false;
  WallPathState state_;
};

}  // namespace vg
