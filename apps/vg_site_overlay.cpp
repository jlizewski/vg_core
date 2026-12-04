// vg_site_overlay: draws a site's overlay (its boundary on the ground and its
// ground states) onto a recording's own camera images, as the phone draws it
// over the camera while walking (guided mapping 2.6). For checking on the PC
// that the overlay lands where it should.
//
//   vg_site_overlay <site_dir> <session.mcap> <out_dir> [--every SECONDS] [--max N]
//                   [--visit RECORDED]
//
// The recording must be one of the site's walks, or recorded in the same
// tracking session as one: that places the site in its world. With --visit
// (a visit's recorded time, YYYYMMDD-HHMMSS, as `vg site list` shows it),
// that visit's placement is used instead: for recordings with no tracking
// frame, and for checking a visit's placement by eye. Writes
// overlay_<t>.jpg every --every seconds (default 5) of tracked images, at most
// --max (default 12). Boundary white (assumed stretches magenta, edited blue);
// ground cells see-through: measured light cyan, filled purple, covered red,
// unknown (a hole to look at) yellow.

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "vg_core/io/image_decode.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/site.hpp"
#include "vg_core/site_overlay.hpp"

namespace {

using Rgb = std::array<std::uint8_t, 3>;

// The camera overlay's palette (the phone's too, CameraOverlay.kt), chosen to
// show against grass, leaves and soil rather than to match the map: measured
// ground a light cyan, the rest stronger.
Rgb state_color(vg::GroundState s) {
  switch (s) {
    case vg::GroundState::Measured:
      return {0x30, 0xC8, 0xF0};
    case vg::GroundState::Filled:
      return {0xB0, 0x70, 0xF0};
    case vg::GroundState::Covered:
      return {0xF0, 0x40, 0x40};
    default:
      return {0xFF, 0xE0, 0x20};
  }
}

double state_alpha(vg::GroundState s) { return s == vg::GroundState::Measured ? 0.25 : 0.5; }

Rgb edge_color(vg::BoundaryEdge e) {
  switch (e) {
    case vg::BoundaryEdge::Assumed:
      return {0xFF, 0x40, 0xFF};
    case vg::BoundaryEdge::Edited:
      return {0x28, 0x78, 0xE6};
    default:
      return {0xFF, 0xFF, 0xFF};
  }
}

struct Canvas {
  vg::io::RgbImage& image;

  void blend(int x, int y, const Rgb& c, double alpha) {
    if (x < 0 || y < 0 || x >= image.width || y >= image.height) {
      return;
    }
    auto* p = &image.pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) +
                             static_cast<std::size_t>(x)) *
                            3];
    for (int k = 0; k < 3; ++k) {
      p[k] = static_cast<std::uint8_t>(std::lround(p[k] * (1.0 - alpha) + c[k] * alpha));
    }
  }

  // A convex polygon, filled (scanlines).
  void fill(const std::vector<Eigen::Vector2d>& poly, const Rgb& c, double alpha) {
    double y0 = poly[0].y();
    double y1 = y0;
    for (const auto& p : poly) {
      y0 = std::min(y0, p.y());
      y1 = std::max(y1, p.y());
    }
    // Half-open (pixel centers in [y0, y1), [left, right)), so cells sharing
    // an edge don't both draw it.
    const int top = std::max(0, static_cast<int>(std::ceil(y0 - 0.5)));
    const int bottom = std::min(image.height, static_cast<int>(std::ceil(y1 - 0.5)));
    for (int y = top; y < bottom; ++y) {
      const double cy = y + 0.5;
      double left = 1e9;
      double right = -1e9;
      for (std::size_t i = 0; i < poly.size(); ++i) {
        const auto& a = poly[i];
        const auto& b = poly[(i + 1) % poly.size()];
        if ((a.y() <= cy && b.y() > cy) || (b.y() <= cy && a.y() > cy)) {
          const double x = a.x() + (cy - a.y()) / (b.y() - a.y()) * (b.x() - a.x());
          left = std::min(left, x);
          right = std::max(right, x);
        }
      }
      for (int x = std::max(0, static_cast<int>(std::ceil(left - 0.5)));
           x < std::min(image.width, static_cast<int>(std::ceil(right - 0.5))); ++x) {
        blend(x, y, c, alpha);
      }
    }
  }

  void line(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Rgb& c, int thickness) {
    const double length = (b - a).norm();
    const int steps = std::max(1, static_cast<int>(std::ceil(length)));
    if (steps > 20000) {
      return;  // Nearly behind the camera: projected far off the image.
    }
    for (int s = 0; s <= steps; ++s) {
      const Eigen::Vector2d p = a + (b - a) * (static_cast<double>(s) / steps);
      for (int dy = -thickness; dy <= thickness; ++dy) {
        for (int dx = -thickness; dx <= thickness; ++dx) {
          blend(static_cast<int>(std::lround(p.x())) + dx, static_cast<int>(std::lround(p.y())) + dy,
                c, 1.0);
        }
      }
    }
  }
};

double flag(int argc, char** argv, const std::string& name, double fallback) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (argv[i] == name) {
      return std::stod(argv[i + 1]);
    }
  }
  return fallback;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: vg_site_overlay <site_dir> <session.mcap> <out_dir> [--every SECONDS] "
                 "[--max N]\n";
    return 2;
  }
  try {
    const std::filesystem::path site = argv[1];
    const std::filesystem::path recording = argv[2];
    const std::filesystem::path out = argv[3];
    const double every = flag(argc, argv, "--every", 5.0);
    const int max_images = static_cast<int>(flag(argc, argv, "--max", 12));
    std::string visit;
    for (int i = 1; i + 1 < argc; ++i) {
      if (std::string(argv[i]) == "--visit") {
        visit = argv[i + 1];
      }
    }
    std::filesystem::create_directories(out);

    vg::io::SessionReader reader(recording);
    std::optional<vg::SiteOverlay> overlay;
    if (!visit.empty()) {
      // Recordings from before format 0.2 have no session info (and no
      // tracking frame): the visit's placement is known up front.
      const vg::Site s(site);
      const auto& visits = s.visits();
      const auto found = std::find_if(visits.begin(), visits.end(),
                                      [&](const vg::SiteVisit& v) { return v.recorded == visit; });
      if (found == visits.end()) {
        throw std::runtime_error("the site has no visit recorded " + visit);
      }
      overlay = vg::site_overlay(site, found->site_from_map);
      std::cout << "visit " << visit << ": boundary " << overlay->boundary.size() << " points, "
                << overlay->cells.size() << " cells\n";
    }
    Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
    std::optional<vg::CameraIntrinsics> intrinsics;
    std::optional<vg::PoseStamped> pose;
    bool tracking = true;
    double last = -1e18;
    std::optional<double> start;
    int written = 0;
    while (written < max_images) {
      const auto m = reader.next();
      if (!m) {
        break;
      }
      if (const auto* info = std::get_if<vg::io::SessionInfo>(&*m)) {
        if (visit.empty()) {
          overlay = vg::site_overlay(site, info->tracking_frame);
          std::cout << "tracking frame " << info->tracking_frame << ": boundary "
                    << overlay->boundary.size() << " points, " << overlay->cells.size()
                    << " cells\n";
        }
      } else if (const auto* tf = std::get_if<vg::io::StaticTransforms>(&*m)) {
        for (const auto& t : tf->transforms) {
          if (t.parent_frame == "body" && t.child_frame == "cam/rgb") {
            body_from_camera = t.parent_from_child;
          }
        }
      } else if (const auto* c = std::get_if<vg::io::CameraCalibration>(&*m)) {
        if (c->camera == "rgb") {
          intrinsics = c->intrinsics;
        }
      } else if (const auto* s = std::get_if<vg::io::TrackingStatus>(&*m)) {
        tracking = s->state == vg::io::TrackingState::Normal;
      } else if (const auto* p = std::get_if<vg::PoseStamped>(&*m)) {
        pose = *p;
      } else if (const auto* image = std::get_if<vg::io::CameraImage>(&*m)) {
        const double t = static_cast<double>(image->timestamp) * 1e-9;
        if (!start) {
          start = t;
        }
        if (!overlay || !intrinsics || !pose || !tracking || t - last < every ||
            std::abs(static_cast<double>(image->timestamp - pose->timestamp)) > 1e8) {
          continue;
        }
        auto rgb = vg::io::decode_image(*image);
        if (!rgb) {
          continue;
        }
        last = t;
        // The calibration is for this image's size; scale if it isn't.
        const double sx = static_cast<double>(rgb->width) / intrinsics->width;
        const double sy = static_cast<double>(rgb->height) / intrinsics->height;
        const Eigen::Isometry3d camera_from_world =
            (pose->world_from_frame * body_from_camera).inverse();
        const auto project = [&](const Eigen::Vector3d& world) -> std::optional<Eigen::Vector2d> {
          const Eigen::Vector3d p = camera_from_world * world;
          if (p.z() < 0.2) {
            return std::nullopt;
          }
          return Eigen::Vector2d((intrinsics->fx * p.x() / p.z() + intrinsics->cx) * sx,
                                 (intrinsics->fy * p.y() / p.z() + intrinsics->cy) * sy);
        };
        Canvas canvas{*rgb};
        // Cells within 12 m, on the ground.
        const Eigen::Vector3d eye = camera_from_world.inverse().translation();
        for (const auto& cell : overlay->cells) {
          if ((cell.center - eye).head<2>().norm() > 12.0) {
            continue;
          }
          std::vector<Eigen::Vector2d> corners;
          for (const auto& corner : cell.corners) {
            const auto q = project(corner);
            if (!q) {
              break;
            }
            corners.push_back(*q);
          }
          if (corners.size() == 4) {
            canvas.fill(corners, state_color(cell.state), state_alpha(cell.state));
          }
        }
        for (std::size_t i = 0; i + 1 < overlay->boundary.size(); ++i) {
          const auto a = project(overlay->boundary[i].position);
          const auto b = project(overlay->boundary[i + 1].position);
          if (a && b) {
            canvas.line(*a, *b, edge_color(overlay->boundary[i].edge), 2);
          }
        }
        char name[64];
        std::snprintf(name, sizeof name, "overlay_%05.1fs.jpg", t - *start);
        const auto file = out / name;
        if (stbi_write_jpg(file.string().c_str(), rgb->width, rgb->height, 3, rgb->pixels.data(),
                           85) == 0) {
          throw std::runtime_error("could not write " + file.string());
        }
        ++written;
      }
    }
    std::cout << "wrote " << written << " images to " << out.string() << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_site_overlay: " << e.what() << "\n";
    return 1;
  }
}
