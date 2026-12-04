// vg_mcap_tilt: per depth frame, how far the camera tilts down and what the frame sees, as CSV.
//
//   vg_mcap_tilt <session.mcap> [more.mcap ...] > tilt.csv
//
// For choosing how to hold the phone while mapping (a tilt gauge on the
// recorder). One row per depth frame taken while tracking was normal:
//
//   recording, t (s), tilt_deg (the camera's view below the horizon; 90 is
//   straight down), valid (share of pixels with a reading), in_range (share
//   in 0.3-3.5 m, what the map fuses), confidence (mean of those, 0-255),
//   confident (share of those at 128 or more), ground_cells (distinct 6-inch
//   cells the frame's in-range readings hit at least 0.8 m below the camera:
//   ground it maps), jump (1 if the pose jumped, over 2 m/s or 180 deg/s,
//   since the last frame).

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <unordered_set>
#include <variant>

#include "vg_core/io/session_reader.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kCell = 0.1524;
constexpr double kNear = 0.3;
constexpr double kFar = 3.5;
constexpr double kBelow = 0.8;

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: vg_mcap_tilt <session.mcap> [more.mcap ...] > tilt.csv\n";
    return 2;
  }
  std::cout << "recording,t,tilt_deg,valid,in_range,confidence,confident,ground_cells,jump\n"
            << std::fixed;
  try {
    for (int a = 1; a < argc; ++a) {
      const std::filesystem::path file = argv[a];
      vg::io::SessionReader reader(file);
      Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
      std::optional<vg::PoseStamped> pose;
      std::optional<vg::Timestamp> start;
      bool tracking = true;
      bool jumped = false;
      while (const auto m = reader.next()) {
        if (const auto* tf = std::get_if<vg::io::StaticTransforms>(&*m)) {
          for (const auto& t : tf->transforms) {
            if (t.parent_frame == "body" && t.child_frame.rfind("cam/", 0) == 0) {
              body_from_camera = t.parent_from_child;
            }
          }
        } else if (const auto* s = std::get_if<vg::io::TrackingStatus>(&*m)) {
          tracking = s->state == vg::io::TrackingState::Normal;
        } else if (const auto* p = std::get_if<vg::PoseStamped>(&*m)) {
          if (!start) {
            start = p->timestamp;
          }
          if (pose && p->timestamp > pose->timestamp) {
            const double dt = static_cast<double>(p->timestamp - pose->timestamp) * 1e-9;
            const double move =
                (p->world_from_frame.translation() - pose->world_from_frame.translation()).norm();
            const double turn = Eigen::AngleAxisd(pose->world_from_frame.linear().transpose() *
                                                  p->world_from_frame.linear())
                                    .angle();
            jumped = jumped || move / dt > 2.0 || turn / dt > kPi;
          }
          pose = *p;
        } else if (const auto* d = std::get_if<vg::io::DepthImage>(&*m)) {
          const vg::DepthFrame& f = d->frame;
          if (!pose || !start || !tracking ||
              std::abs(static_cast<double>(f.timestamp - pose->timestamp)) > 1e8) {
            continue;
          }
          const Eigen::Isometry3d camera = pose->world_from_frame * body_from_camera;
          const Eigen::Vector3d forward = camera.linear().col(2);
          const double tilt = std::asin(std::clamp(-forward.z(), -1.0, 1.0)) * 180.0 / kPi;
          const auto& k = f.intrinsics;
          const std::size_t n = f.depth.size();
          std::size_t valid = 0;
          std::size_t in_range = 0;
          std::size_t confident = 0;
          double confidence = 0.0;
          std::unordered_set<std::int64_t> ground;
          for (int v = 0; v < k.height; ++v) {
            for (int u = 0; u < k.width; ++u) {
              const std::size_t i = f.index(u, v);
              const float z = f.depth[i];
              if (!(z > 0.0f) || !std::isfinite(z)) {
                continue;
              }
              ++valid;
              if (z < kNear || z > kFar) {
                continue;
              }
              ++in_range;
              if (!f.confidence.empty()) {
                confidence += f.confidence[i];
                confident += f.confidence[i] >= 128 ? 1 : 0;
              }
              const Eigen::Vector3d point =
                  camera * Eigen::Vector3d((u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z);
              if (point.z() < camera.translation().z() - kBelow) {
                const auto x = static_cast<std::int64_t>(std::floor(point.x() / kCell));
                const auto y = static_cast<std::int64_t>(std::floor(point.y() / kCell));
                ground.insert(x * 1000003 + y);
              }
            }
          }
          const double share = n > 0 ? 1.0 / static_cast<double>(n) : 0.0;
          const double of_range = in_range > 0 ? 1.0 / static_cast<double>(in_range) : 0.0;
          std::cout << file.filename().string() << ',' << std::setprecision(3)
                    << static_cast<double>(f.timestamp - *start) * 1e-9 << ','
                    << std::setprecision(1) << tilt << ',' << std::setprecision(4)
                    << static_cast<double>(valid) * share << ','
                    << static_cast<double>(in_range) * share << ',' << std::setprecision(1)
                    << confidence * of_range << ',' << std::setprecision(4)
                    << static_cast<double>(confident) * of_range << ',' << ground.size() << ','
                    << (jumped ? 1 : 0) << '\n';
          jumped = false;
        }
      }
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_mcap_tilt: " << e.what() << "\n";
    return 1;
  }
}
