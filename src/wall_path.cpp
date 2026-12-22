#include "vg_core/wall_path.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGroundBin = 0.05;  // Ground height bins (m).

std::int64_t key(int x, int y) {
  return (static_cast<std::int64_t>(x) << 32) ^
         static_cast<std::int64_t>(static_cast<std::uint32_t>(y));
}

Eigen::Vector2d left_of(const Eigen::Vector2d& v) { return {-v.y(), v.x()}; }
Eigen::Vector2d right_of(const Eigen::Vector2d& v) { return {v.y(), -v.x()}; }

double angle_deg(const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  const double na = a.norm(), nb = b.norm();
  if (na < 1e-9 || nb < 1e-9) return std::numeric_limits<double>::quiet_NaN();
  return std::acos(std::clamp(a.dot(b) / (na * nb), -1.0, 1.0)) * 180.0 / kPi;
}

}  // namespace

const char* wall_cue_name(WallCue cue) {
  switch (cue) {
    case WallCue::None:
      return "none";
    case WallCue::NoWall:
      return "no_wall";
    case WallCue::TooClose:
      return "too_close";
    case WallCue::TurnSlower:
      return "turn_slower";
    case WallCue::FaceTheWall:
      return "face_the_wall";
    case WallCue::TooFar:
      return "too_far";
    case WallCue::WalkAlong:
      return "walk_along";
  }
  return "?";
}

WallPath::WallPath(const WallPathConfig& config) : config_(config) {}

double WallPath::ground_at(const Eigen::Vector2d& xy, double fallback) const {
  const int x0 = static_cast<int>(std::floor(xy.x()));
  const int y0 = static_cast<int>(std::floor(xy.y()));
  // The nearest ring of 1 m cells with ground in it.
  for (int r = 0; r <= 2; ++r) {
    double sum = 0.0;
    int n = 0;
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (std::max(std::abs(dx), std::abs(dy)) != r) continue;
        const auto it = ground_.find(key(x0 + dx, y0 + dy));
        if (it != ground_.end() && it->second.ready) {
          sum += it->second.level;
          ++n;
        }
      }
    }
    if (n > 0) return sum / n;
  }
  return fallback;
}

bool WallPath::open_past(const Eigen::Vector2d& wall_end, const Eigen::Vector2d& heading,
                         const Eigen::Vector2d& normal) const {
  // Not only just past the end: from beside the wall, the house's own corner
  // hides the ground there.
  for (const double ahead : {0.5, 1.0, 1.5}) {
    for (const double in : {0.3, 0.6, 1.0, 1.5, 2.0}) {
      const Eigen::Vector2d p = wall_end + ahead * heading - in * normal;
      if (open_.count(key(static_cast<int>(std::floor(p.x() / config_.cell)),
                          static_cast<int>(std::floor(p.y() / config_.cell)))) > 0) {
        return true;
      }
    }
  }
  return false;
}

std::optional<Eigen::Vector2d> WallPath::past_end(const Eigen::Vector2d& wall_end) const {
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  int n = 0;
  for (const Eigen::Vector2d& c : wall_points_) {
    if ((c - wall_end).norm() <= 1.5) {
      sum += c;
      ++n;
    }
  }
  if (n < 3) return std::nullopt;
  const Eigen::Vector2d mean = sum / n;
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const Eigen::Vector2d& c : wall_points_) {
    if ((c - wall_end).norm() <= 1.5) cov += (c - mean) * (c - mean).transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
  Eigen::Vector2d dir = eig.eigenvectors().col(1);  // The larger eigenvalue's.
  if (dir.dot(wall_end - mean) < 0.0) dir = -dir;
  return dir.normalized();
}

WallPath::Nearest WallPath::nearest(const Eigen::Vector2d& x, const Eigen::Vector2d& house) const {
  Nearest out;
  const bool filter = house.norm() > 0.5;
  double best = std::numeric_limits<double>::infinity();
  const Eigen::Vector2d* closest = nullptr;
  for (const Eigen::Vector2d& c : wall_points_) {
    if (filter && (c - x).dot(house) < -0.3) continue;  // Behind the walker's back.
    const double d = (c - x).squaredNorm();
    if (d < best) {
      best = d;
      closest = &c;
    }
  }
  if (closest == nullptr) return out;
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  int n = 0;
  for (const Eigen::Vector2d& c : wall_points_) {
    if ((c - *closest).norm() <= config_.smooth && (!filter || (c - x).dot(house) >= -0.3)) {
      sum += c;
      ++n;
    }
  }
  out.found = true;
  out.point = sum / n;
  const Eigen::Vector2d away = x - out.point;
  out.distance = away.norm();
  out.normal = out.distance > 1e-6 ? Eigen::Vector2d(away / out.distance)
                                   : (filter ? Eigen::Vector2d(-house) : Eigen::Vector2d::UnitX());
  return out;
}

const WallPathState& WallPath::add_frame(const DepthFrame& frame,
                                         const Eigen::Isometry3d& world_from_camera) {
  if (!started_) {
    first_time_ = frame.timestamp;
    started_ = true;
  }
  WallPathState s;
  s.side = state_.side;
  s.loop_closed = state_.loop_closed;
  s.loop_gap = state_.loop_gap;
  s.jumps = state_.jumps;
  s.time = static_cast<double>(frame.timestamp - first_time_) * 1e-9;
  const Eigen::Vector3d eye = world_from_camera.translation();
  const Eigen::Vector2d xy = eye.head<2>();
  if (!history_.empty()) {
    const double step = (xy - history_.back().xy).norm();
    const double dt = std::max(s.time - history_.back().time, 1e-3);
    if (step > config_.jump_distance && step / dt > config_.jump_speed) {
      previous_walls_ = walls();
      spot_valid_ = false;
      previous_trail_ = std::move(trail_);
      cells_.clear();
      open_.clear();
      ground_.clear();
      wall_points_.clear();
      history_.clear();
      trail_.clear();
      max_from_start_ = 0.0;
      piece_walked_ = 0.0;
      along_ = 0.0;
      provisional_ = 0;
      s.side = 0;
      s.loop_closed = false;
      s.loop_gap = std::numeric_limits<double>::quiet_NaN();
      s.jumped = true;
      ++s.jumps;
    }
  }
  const Eigen::Vector3d forward3 = world_from_camera.linear() * Eigen::Vector3d::UnitZ();
  Eigen::Vector2d forward = forward3.head<2>();
  double yaw = history_.empty() ? 0.0 : history_.back().yaw;
  if (forward.norm() > 0.2) {
    forward.normalize();
    yaw = std::atan2(forward.y(), forward.x());
  } else {
    forward = Eigen::Vector2d(std::cos(yaw), std::sin(yaw));  // Looking straight down or up.
  }
  const double feet = eye.z() - config_.phone_height;
  const double walker_ground = ground_at(xy, feet);

  // Wall and ground evidence.
  const CameraIntrinsics& k = frame.intrinsics;
  if (!frame.labels.empty() && frame.labels.size() == frame.depth.size()) {
    bool changed = false;
    const auto point_at = [&](int u, int v) -> std::optional<Eigen::Vector3d> {
      if (u < 0 || v < 0 || u >= k.width || v >= k.height) return std::nullopt;
      const float d = frame.depth[frame.index(u, v)];
      if (!(d > 0.2f) || d > config_.max_depth) return std::nullopt;
      return world_from_camera * Eigen::Vector3d((u - k.cx) / k.fx * d, (v - k.cy) / k.fy * d, d);
    };
    // Whether the surface at a pixel lies near flat, from its neighbours' depth:
    // the labeller calls a footing ground too. Unknown (a depth edge) counts as
    // flat.
    const auto level_at = [&](int u, int v) {
      const int r = config_.stride / 2;
      const auto c = point_at(u, v);
      // The next pixels over and down, or at the image's edge back and up.
      const auto a = u + r < k.width ? point_at(u + r, v) : point_at(u - r, v);
      const auto b = v + r < k.height ? point_at(u, v + r) : point_at(u, v - r);
      if (!c || !a || !b) return true;
      const Eigen::Vector3d n = (*a - *c).cross(*b - *c);
      const double len = n.norm();
      return len <= 0.0 || std::abs(n.z()) / len >= config_.min_ground_level;
    };
    // World up, in the image: a pixel this near the edge that way is at the
    // top of the view.
    const Eigen::Vector3d up = world_from_camera.linear().transpose() * Eigen::Vector3d::UnitZ();
    const Eigen::Vector2d up_image = up.head<2>().norm() > 0.3
                                         ? Eigen::Vector2d(up.head<2>().normalized())
                                         : Eigen::Vector2d::Zero();
    const auto at_top = [&](int u, int v) {
      if (up_image.isZero()) return false;  // Looking straight down or up.
      const double m = 2.0 * config_.stride;
      const double uu = u + m * up_image.x();
      const double vv = v + m * up_image.y();
      return uu < 0.0 || vv < 0.0 || uu >= k.width || vv >= k.height;
    };
    for (int v = config_.stride / 2; v < k.height; v += config_.stride) {
      for (int u = config_.stride / 2; u < k.width; u += config_.stride) {
        const std::size_t i = frame.index(u, v);
        const float d = frame.depth[i];
        if (!(d > 0.2f) || d > config_.max_depth) continue;
        if (!frame.confidence.empty() && frame.confidence[i] < config_.min_confidence) continue;
        auto label = static_cast<SemanticClass>(frame.labels[i]);
        if (label != SemanticClass::Ground && label != SemanticClass::Structure) continue;
        const Eigen::Vector3d p =
            world_from_camera * Eigen::Vector3d((u - k.cx) / k.fx * d, (v - k.cy) / k.fy * d, d);
        if (label == SemanticClass::Ground &&
            (p.z() > feet + config_.max_ground_rise || !level_at(u, v))) {
          label = SemanticClass::Structure;
        }
        if (label == SemanticClass::Ground) {
          open_.insert(key(static_cast<int>(std::floor(p.x() / config_.cell)),
                           static_cast<int>(std::floor(p.y() / config_.cell))));
          GroundCell& g = ground_[key(static_cast<int>(std::floor(p.x())),
                                      static_cast<int>(std::floor(p.y())))];
          ++g.n;
          ++g.bins[static_cast<int>(std::floor(p.z() / kGroundBin))];
          g.dirty = true;
          continue;
        }
        const double h = p.z() - ground_at(p.head<2>(), walker_ground);
        if (h < config_.min_wall_height || h > config_.max_wall_height) continue;
        Cell& c = cells_[key(static_cast<int>(std::floor(p.x() / config_.cell)),
                             static_cast<int>(std::floor(p.y() / config_.cell)))];
        const bool was = is_wall(c);
        ++c.hits;
        c.sx += p.x();
        c.sy += p.y();
        c.top = std::max(c.top, h);
        if (h > c.cut_top && at_top(u, v)) c.cut_top = h;
        changed = changed || was != is_wall(c);
      }
    }
    for (auto& [kk, g] : ground_) {
      if (!g.dirty) continue;
      const int want = static_cast<int>(config_.ground_quantile * (g.n - 1));
      int seen = 0;
      for (const auto& [bin, count] : g.bins) {
        seen += count;
        if (seen > want) {
          g.level = (bin + 0.5) * kGroundBin;
          break;
        }
      }
      g.ready = true;
      g.dirty = false;
    }
    if (changed) {
      wall_points_.clear();
      for (const auto& [kk, c] : cells_) {
        if (is_wall(c)) wall_points_.push_back(c.center());
      }
      // A fixed order, so ties break the same way every run.
      std::sort(wall_points_.begin(), wall_points_.end(), [](const auto& a, const auto& b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
      });
    }
  }
  s.wall_cells = wall_points_.size();

  // Motion: speed and travel over the last second, the camera's turn rate
  // over the last half.
  history_.push_back({s.time, xy, yaw});
  while (history_.size() > 2 && s.time - history_.front().time > 2.0) history_.pop_front();
  const auto since = [&](double seconds) -> const Sample& {
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
      if (s.time - it->time >= seconds) return *it;
    }
    return history_.front();
  };
  Eigen::Vector2d travel = Eigen::Vector2d::Zero();
  {
    const Sample& a = since(1.0);
    const double dt = s.time - a.time;
    if (dt > 0.2) {
      s.speed = (xy - a.xy).norm() / dt;
      if (s.speed >= config_.min_speed) travel = (xy - a.xy).normalized();
    }
    const Sample& b = since(0.5);
    const double dtb = s.time - b.time;
    if (dtb > 0.1) {
      s.turn_rate_deg = std::abs(std::remainder(yaw - b.yaw, 2.0 * kPi)) / dtb * 180.0 / kPi;
    }
  }
  const bool moving = travel.norm() > 0.0;
  if (moving) s.travel_facing_deg = angle_deg(travel, forward);

  // The trail and its loop.
  s.position = Eigen::Vector3d(xy.x(), xy.y(), walker_ground);
  double moved = 0.0;
  if (trail_.empty()) {
    trail_.push_back(s.position);
  } else if ((xy - trail_.back().head<2>()).norm() >= config_.trail_step) {
    moved = (xy - trail_.back().head<2>()).norm();
    trail_.push_back(s.position);
  }
  s.walked = state_.walked + moved;
  piece_walked_ += moved;
  const double from_start = (xy - trail_.front().head<2>()).norm();
  max_from_start_ = std::max(max_from_start_, from_start);
  if (piece_walked_ >= config_.min_loop && max_from_start_ > 2.0 * config_.close_radius &&
      from_start < config_.close_radius) {
    s.loop_gap = s.loop_closed ? std::min(s.loop_gap, from_start) : from_start;
    s.loop_closed = true;
  }

  // The wall beside the walker, the side the house is on, the path ahead.
  // Which way the house is: toward the wall last seen beside the walker, so
  // stepping back the other way keeps it; else where the camera points.
  Eigen::Vector2d house = forward;
  if (state_.wall && (state_.wall_point.head<2>() - xy).norm() > 0.1) {
    house = (state_.wall_point.head<2>() - xy).normalized();
  }
  const Nearest wall = nearest(xy, house);
  s.wall = wall.found && wall.distance <= config_.reach;
  if (s.wall) {
    s.wall_point =
        Eigen::Vector3d(wall.point.x(), wall.point.y(), ground_at(wall.point, walker_ground));
    s.wall_distance = wall.distance;
    if (s.side == 0 && moving) {
      const int side = travel.dot(left_of(wall.normal)) >= 0.0 ? 1 : -1;
      if (side == provisional_) {
        along_ += moved;
      } else {
        provisional_ = side;
        along_ = 0.0;
      }
      if (along_ >= config_.side_after) s.side = side;
    }
    const int side = s.side != 0 ? s.side : (moving ? provisional_ : 0);
    // Where the path carries on along an unseen wall, and the wall from there.
    std::size_t carried_from = std::numeric_limits<std::size_t>::max();
    Eigen::Vector2d carry_offset = Eigen::Vector2d::Zero();
    if (side != 0) {
      Eigen::Vector2d x = xy;
      Eigen::Vector2d heading = moving ? travel : Eigen::Vector2d::Zero();
      s.path.push_back(s.position);
      const int steps = static_cast<int>(std::ceil(config_.lookahead / config_.step));
      std::optional<Eigen::Vector2d> carry;  // Along an unseen wall: its way.
      for (int i = 0; i < steps; ++i) {
        const Eigen::Vector2d toward = i == 0 || heading.norm() < 0.5
                                           ? Eigen::Vector2d(-wall.normal)
                                           : Eigen::Vector2d(left_of(heading.normalized()) * side);
        const Nearest n = nearest(x, toward);
        if (!n.found || n.distance > config_.reach) break;
        // Past the end of the wall seen so far, with no ground seen beyond
        // it: the wall's unseen, not ended. Carry on along it (the way it
        // runs, not the way the walker happens to be going).
        if (heading.norm() > 0.5 && (n.point - x).dot(heading) < -0.05 &&
            !open_past(n.point, heading, n.normal)) {
          if (!carry) {
            carry = past_end(n.point);
            if (!carry) carry = heading;
            heading = *carry;
            carried_from = s.path.size();
            carry_offset = (n.point - x) - (n.point - x).dot(heading) * heading;  // Across it only.
          }
          x += config_.step * heading;
          s.path.emplace_back(x.x(), x.y(), ground_at(x, walker_ground));
          continue;
        }
        const Eigen::Vector2d along = side > 0 ? left_of(n.normal) : right_of(n.normal);
        const double pull = std::clamp(config_.gain * (config_.standoff - n.distance), -1.5, 1.5);
        heading = (along + pull * n.normal).normalized();
        x += config_.step * heading;
        s.path.emplace_back(x.x(), x.y(), ground_at(x, walker_ground));
      }
    }
    // The camera's spot: the wall by the path a little ahead (or by the walker).
    const std::size_t ahead =
        std::min(s.path.size() > 0 ? s.path.size() - 1 : 0,
                 static_cast<std::size_t>(std::lround(config_.target_ahead / config_.step)));
    Eigen::Vector2d spot = wall.point;
    if (!s.path.empty()) {
      const Eigen::Vector2d from = s.path[ahead].head<2>();
      if (ahead >= carried_from) {
        // Ahead of the wall seen so far: where it runs on to, so the camera
        // leads the walker onto it rather than holding at its end.
        spot = from + carry_offset;
      } else {
        const Nearest n = nearest(from, Eigen::Vector2d::Zero());
        if (n.found) spot = n.point;
      }
    }
    const Eigen::Vector3d target(spot.x(), spot.y(), walker_ground + config_.target_height);
    if (!spot_valid_ || (target - spot_).norm() > config_.target_snap) {
      spot_ = target;
    } else {
      const double dt = std::max(0.0, s.time - spot_time_);
      const double a =
          config_.target_smoothing > 0.0 ? 1.0 - std::exp(-dt / config_.target_smoothing) : 1.0;
      spot_ += a * (target - spot_);
    }
    spot_valid_ = true;
    spot_time_ = s.time;
    s.target = spot_;
    // Facing the wall beside you is fine too: close to it, the spot ahead is
    // well off to the side.
    s.facing_deg =
        std::min(angle_deg(forward, s.target.head<2>() - xy), angle_deg(forward, wall.point - xy));
  }

  if (!s.wall) {
    s.cue = WallCue::NoWall;
  } else if (s.wall_distance < config_.standoff - config_.distance_tolerance) {
    s.cue = WallCue::TooClose;
  } else if (s.turn_rate_deg > config_.max_turn_rate_deg) {
    s.cue = WallCue::TurnSlower;
  } else if (s.facing_deg > config_.max_facing_off_deg) {
    s.cue = WallCue::FaceTheWall;
  } else if (s.wall_distance > config_.standoff + config_.distance_tolerance) {
    s.cue = WallCue::TooFar;
  } else if (s.side == 0) {
    s.cue = WallCue::WalkAlong;
  } else {
    s.cue = WallCue::None;
  }
  state_ = std::move(s);
  return state_;
}

std::vector<Eigen::Vector3d> WallPath::walls() const {
  std::vector<Eigen::Vector3d> out;
  out.reserve(wall_points_.size());
  const double fallback = state_.position.z();
  for (const Eigen::Vector2d& p : wall_points_)
    out.emplace_back(p.x(), p.y(), ground_at(p, fallback));
  return out;
}

}  // namespace vg
