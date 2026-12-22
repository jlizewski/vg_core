// vg_live_path: the wall walk's live path (vg_core/wall_path.hpp) run over a
// recording, as the phone would run it while walking: for checking on the PC
// where it would have guided the walker, against where they walked.
//
//   vg_live_path <session.mcap> <out_dir> [--every SECONDS] [--max N] [--standoff M]
//                [--keep-jumps] [--min-top M] [--min-cut-top M] [--target-height M]
//                [--ground-quantile Q] [--max-ground-rise M] [--min-ground-level C]
//
// The --min-top ... --min-ground-level flags override WallPathConfig's
// defaults, for trying them out on a recording.
//
// The poses go through PoseJumpFilter (pose_jumps.hpp) first, as they should
// on the phone: the walls and trail then carry on across the tracker's jumps
// (on the 12-17 yard10 wall walk, 13 of them, one of 11.5 m), where otherwise
// they'd smear or start over. --keep-jumps: the tracker's poses as they are.
//
// Writes:
//   path.csv          per depth frame: the walker, the wall, the cue, the loop
//   plan.png          from above: the walls seen (red), the trail (white,
//                     green once the loop closed), the path ahead every 2 s
//                     (cyan), the start (yellow); after tracking jumps,
//                     plan_1.png, plan_2.png, ... for each stretch between
//   path_<t>_<cue>.jpg  every --every seconds (default 3) of tracked images,
//                     at most --max (default 40): the path ahead on the ground
//                     (cyan ribbon), the camera's spot on the wall (yellow
//                     ring), the walls seen nearby (red), the trail (white);
//                     a bar along the top in the cue's colour (none green,
//                     face_the_wall orange, turn_slower magenta, too_close /
//                     too_far blue, walk_along white, no_wall red); turned
//                     upright, with the same from above in the bottom-left
//                     corner, 8 m across, the camera looking up (the walker
//                     green). Facing the wall, the path on the ground is
//                     mostly out of the camera's view: the inset shows it.
//   labels.csv        per depth frame, of the depth within 4 m: the shares
//                     labelled unlabeled / ground / structure / plant or tree /
//                     other; how high the structure reached over the walker's
//                     feet (eye - 1.4 m: highest, 90th percentile) and the
//                     ground (90th percentile); the eye's and the walker's
//                     ground height. For telling a labelling problem from a
//                     wall-finding one.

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
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "vg_core/io/image_decode.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/pose_jumps.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/wall_path.hpp"

namespace {

using Rgb = std::array<std::uint8_t, 3>;

Rgb cue_color(vg::WallCue cue) {
  switch (cue) {
    case vg::WallCue::None:
      return {0x30, 0xD0, 0x50};
    case vg::WallCue::FaceTheWall:
      return {0xFF, 0x90, 0x20};
    case vg::WallCue::TurnSlower:
      return {0xF0, 0x40, 0xF0};
    case vg::WallCue::TooClose:
    case vg::WallCue::TooFar:
      return {0x30, 0x80, 0xF0};
    case vg::WallCue::WalkAlong:
      return {0xFF, 0xFF, 0xFF};
    default:
      return {0xF0, 0x30, 0x30};
  }
}

struct Canvas {
  vg::io::RgbImage& image;

  void blend(int x, int y, const Rgb& c, double alpha) {
    if (x < 0 || y < 0 || x >= image.width || y >= image.height) return;
    auto* p = &image.pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) +
                             static_cast<std::size_t>(x)) *
                            3];
    for (int k = 0; k < 3; ++k) {
      p[k] = static_cast<std::uint8_t>(std::lround(p[k] * (1.0 - alpha) + c[k] * alpha));
    }
  }
  void dot(const Eigen::Vector2d& p, int r, const Rgb& c, double alpha = 1.0) {
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (dx * dx + dy * dy <= r * r) {
          blend(static_cast<int>(std::lround(p.x())) + dx,
                static_cast<int>(std::lround(p.y())) + dy, c, alpha);
        }
      }
    }
  }
  void ring(const Eigen::Vector2d& p, int r, int width, const Rgb& c) {
    for (int dy = -r - width; dy <= r + width; ++dy) {
      for (int dx = -r - width; dx <= r + width; ++dx) {
        const double d = std::sqrt(dx * dx + dy * dy);
        if (d >= r - width && d <= r + width) {
          blend(static_cast<int>(std::lround(p.x())) + dx,
                static_cast<int>(std::lround(p.y())) + dy, c, 1.0);
        }
      }
    }
  }
  void line(const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Rgb& c, int thickness,
            double alpha = 1.0) {
    const double length = (b - a).norm();
    const int steps = std::max(1, static_cast<int>(std::ceil(length)));
    if (steps > 20000) return;  // Nearly behind the camera: projected far off the image.
    for (int s = 0; s <= steps; ++s) {
      const Eigen::Vector2d p = a + (b - a) * (static_cast<double>(s) / steps);
      for (int dy = -thickness; dy <= thickness; ++dy) {
        for (int dx = -thickness; dx <= thickness; ++dx) {
          blend(static_cast<int>(std::lround(p.x())) + dx,
                static_cast<int>(std::lround(p.y())) + dy, c, alpha);
        }
      }
    }
  }
  void bar(const Rgb& c, int height) {
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < image.width; ++x) blend(x, y, c, 0.85);
    }
  }
};

// The image turned clockwise by quarter turns.
vg::io::RgbImage rotate(const vg::io::RgbImage& in, int quarter_turns) {
  if (quarter_turns % 4 == 0) return in;
  vg::io::RgbImage out;
  const bool swap = quarter_turns % 2 == 1;
  out.width = swap ? in.height : in.width;
  out.height = swap ? in.width : in.height;
  out.pixels.resize(in.pixels.size());
  for (int y = 0; y < in.height; ++y) {
    for (int x = 0; x < in.width; ++x) {
      int ox = x, oy = y;
      if (quarter_turns == 1) {
        ox = in.height - 1 - y;
        oy = x;
      } else if (quarter_turns == 2) {
        ox = in.width - 1 - x;
        oy = in.height - 1 - y;
      } else {
        ox = y;
        oy = in.width - 1 - x;
      }
      const auto* src = &in.pixels[(static_cast<std::size_t>(y) * in.width + x) * 3];
      auto* dst = &out.pixels[(static_cast<std::size_t>(oy) * out.width + ox) * 3];
      dst[0] = src[0];
      dst[1] = src[1];
      dst[2] = src[2];
    }
  }
  return out;
}

// A top-down inset in the bottom-left corner, 8 m across, turned so the
// camera looks up: the walls (red), the trail (white), the path ahead (cyan),
// the spot (yellow), the walker (green, with the camera's heading).
void draw_inset(Canvas& canvas, const vg::WallPath& path, const vg::WallPathState& s,
                const Eigen::Isometry3d& world_from_camera) {
  const int size = std::min(canvas.image.width, canvas.image.height) / 2;
  const int x0 = 8, y0 = canvas.image.height - size - 8;
  for (int y = y0; y < y0 + size; ++y) {
    for (int x = x0; x < x0 + size; ++x) canvas.blend(x, y, {0x10, 0x10, 0x10}, 0.7);
  }
  const Eigen::Vector2d eye = world_from_camera.translation().head<2>();
  Eigen::Vector2d forward = (world_from_camera.linear() * Eigen::Vector3d::UnitZ()).head<2>();
  forward =
      forward.norm() > 1e-6 ? Eigen::Vector2d(forward.normalized()) : Eigen::Vector2d::UnitY();
  const Eigen::Vector2d right(forward.y(), -forward.x());
  const double scale = size / 8.0;
  const Eigen::Vector2d centre(x0 + size / 2.0, y0 + size * 0.6);
  const auto px = [&](const Eigen::Vector3d& p) {
    const Eigen::Vector2d d = p.head<2>() - eye;
    return Eigen::Vector2d(centre.x() + d.dot(right) * scale, centre.y() - d.dot(forward) * scale);
  };
  const auto inside = [&](const Eigen::Vector2d& q) {
    return q.x() >= x0 && q.y() >= y0 && q.x() < x0 + size && q.y() < y0 + size;
  };
  for (const auto& w : path.walls()) {
    const auto q = px(w);
    if (inside(q)) canvas.dot(q, 1, {0xE0, 0x40, 0x40});
  }
  const auto segment = [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Rgb& c,
                           int t) {
    const auto qa = px(a), qb = px(b);
    if (inside(qa) && inside(qb)) canvas.line(qa, qb, c, t);
  };
  const auto& trail = path.trail();
  for (std::size_t i = 0; i + 1 < trail.size(); ++i)
    segment(trail[i], trail[i + 1], {0xFF, 0xFF, 0xFF}, 0);
  for (std::size_t i = 0; i + 1 < s.path.size(); ++i)
    segment(s.path[i], s.path[i + 1], {0x30, 0xD0, 0xF0}, 1);
  if (s.wall && inside(px(s.target))) canvas.ring(px(s.target), 5, 1, {0xFF, 0xE0, 0x20});
  canvas.line(centre, centre + Eigen::Vector2d(0, -size * 0.12), {0x40, 0xF0, 0x60}, 1);
  canvas.dot(centre, 4, {0x40, 0xF0, 0x60});
}

double flag(int argc, char** argv, const std::string& name, double fallback) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (argv[i] == name) return std::stod(argv[i + 1]);
  }
  return fallback;
}

// From above: walls, trail, paths ahead, start.
void write_plan(const std::vector<Eigen::Vector3d>& walls,
                const std::vector<Eigen::Vector3d>& trail, bool loop_closed,
                const std::vector<std::vector<Eigen::Vector3d>>& paths,
                const std::filesystem::path& file) {
  Eigen::Vector2d lo(1e9, 1e9), hi(-1e9, -1e9);
  for (const auto* set : {&walls, &trail}) {
    for (const auto& p : *set) {
      lo = lo.cwiseMin(p.head<2>());
      hi = hi.cwiseMax(p.head<2>());
    }
  }
  if (lo.x() > hi.x()) return;
  lo -= Eigen::Vector2d(2, 2);
  hi += Eigen::Vector2d(2, 2);
  const double scale = std::min(25.0, 2000.0 / std::max(hi.x() - lo.x(), hi.y() - lo.y()));
  vg::io::RgbImage image;
  image.width = static_cast<int>((hi.x() - lo.x()) * scale);
  image.height = static_cast<int>((hi.y() - lo.y()) * scale);
  image.pixels.assign(static_cast<std::size_t>(image.width) * image.height * 3, 0x20);
  Canvas canvas{image};
  const auto px = [&](const Eigen::Vector3d& p) {
    return Eigen::Vector2d((p.x() - lo.x()) * scale, (hi.y() - p.y()) * scale);  // North up.
  };
  // A metre grid.
  for (double x = std::ceil(lo.x()); x < hi.x(); x += 1.0) {
    canvas.line(px({x, lo.y(), 0}), px({x, hi.y(), 0}), {0x38, 0x38, 0x38}, 0);
  }
  for (double y = std::ceil(lo.y()); y < hi.y(); y += 1.0) {
    canvas.line(px({lo.x(), y, 0}), px({hi.x(), y, 0}), {0x38, 0x38, 0x38}, 0);
  }
  for (const auto& w : walls) canvas.dot(px(w), 2, {0xE0, 0x40, 0x40});
  for (const auto& p : paths) {
    for (std::size_t i = 0; i + 1 < p.size(); ++i) {
      canvas.line(px(p[i]), px(p[i + 1]), {0x30, 0xD0, 0xF0}, 1, 0.8);
    }
  }
  const Rgb trail_colour = loop_closed ? Rgb{0x40, 0xF0, 0x60} : Rgb{0xFF, 0xFF, 0xFF};
  for (std::size_t i = 0; i + 1 < trail.size(); ++i) {
    canvas.line(px(trail[i]), px(trail[i + 1]), trail_colour, 1);
  }
  if (!trail.empty()) canvas.dot(px(trail.front()), 6, {0xFF, 0xE0, 0x20});
  if (stbi_write_png(file.string().c_str(), image.width, image.height, 3, image.pixels.data(),
                     image.width * 3) == 0) {
    throw std::runtime_error("could not write " + file.string());
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: vg_live_path <session.mcap> <out_dir> [--every SECONDS] [--max N] "
                 "[--standoff M] [--keep-jumps]\n";
    return 2;
  }
  try {
    const std::filesystem::path recording = argv[1];
    const std::filesystem::path out = argv[2];
    const double every = flag(argc, argv, "--every", 3.0);
    const int max_images = static_cast<int>(flag(argc, argv, "--max", 40));
    vg::WallPathConfig config;
    config.standoff = flag(argc, argv, "--standoff", config.standoff);
    config.min_top = flag(argc, argv, "--min-top", config.min_top);
    config.min_cut_top = flag(argc, argv, "--min-cut-top", config.min_cut_top);
    config.ground_quantile = flag(argc, argv, "--ground-quantile", config.ground_quantile);
    config.max_ground_rise = flag(argc, argv, "--max-ground-rise", config.max_ground_rise);
    config.min_ground_level = flag(argc, argv, "--min-ground-level", config.min_ground_level);
    config.target_height = flag(argc, argv, "--target-height", config.target_height);
    std::filesystem::create_directories(out);

    bool undo_jumps = true;
    for (int i = 3; i < argc; ++i)
      undo_jumps = undo_jumps && std::string(argv[i]) != "--keep-jumps";
    vg::PoseJumpFilter jump_filter;
    vg::io::SessionReader reader(recording);
    vg::WallPath path(config);
    std::ofstream csv(out / "path.csv");
    // What the depth within 4 m was labelled, per frame: shares of the readings,
    // and how high the structure reached over the walker's feet (eye - 1.4 m).
    std::ofstream labels_csv(out / "labels.csv");
    labels_csv << "t,readings,unlabeled,ground,structure,plant_tree,other,structure_top,"
                  "structure_p90,ground_above_feet,eye_z,walker_ground\n";
    csv << "t,x,y,z,wall,wall_distance,facing_deg,travel_facing_deg,turn_rate_deg,speed,side,cue,"
           "walked,loop_closed,loop_gap,path_points,wall_cells,jumps,target_x,target_y,target_z\n";
    Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
    std::optional<vg::CameraIntrinsics> intrinsics;
    std::optional<vg::PoseStamped> pose;
    bool tracking = true;
    double last_image = -1e18;
    std::optional<double> start;
    int written = 0;
    std::size_t frames = 0;
    std::map<vg::WallCue, std::size_t> cues;
    std::vector<std::vector<Eigen::Vector3d>> plan_paths;
    double last_plan = -1e18;
    while (const auto m = reader.next()) {
      if (const auto* tf = std::get_if<vg::io::StaticTransforms>(&*m)) {
        for (const auto& t : tf->transforms) {
          if (t.parent_frame == "body" && t.child_frame == "cam/rgb")
            body_from_camera = t.parent_from_child;
        }
      } else if (const auto* cal = std::get_if<vg::io::CameraCalibration>(&*m)) {
        if (cal->camera == "rgb") intrinsics = cal->intrinsics;
      } else if (const auto* status = std::get_if<vg::io::TrackingStatus>(&*m)) {
        tracking = status->state == vg::io::TrackingState::Normal;
      } else if (const auto* p = std::get_if<vg::PoseStamped>(&*m)) {
        pose = undo_jumps ? jump_filter.correct(*p) : *p;
      } else if (const auto* d = std::get_if<vg::io::DepthImage>(&*m)) {
        if (!pose || !tracking || std::llabs(d->frame.timestamp - pose->timestamp) > 50'000'000) {
          continue;
        }
        const Eigen::Isometry3d world_from_camera = pose->world_from_frame * body_from_camera;
        const vg::WallPathState& s = path.add_frame(d->frame, world_from_camera);
        {
          const vg::DepthFrame& f = d->frame;
          const auto& k = f.intrinsics;
          const double feet = world_from_camera.translation().z() - 1.4;
          std::array<std::size_t, 5> n{};  // unlabeled, ground, structure, plant/tree, other
          std::vector<double> heights;
          std::vector<double> ground_heights;
          std::size_t readings = 0;
          for (int v = 2; v < k.height; v += 4) {
            for (int u = 2; u < k.width; u += 4) {
              const std::size_t i = f.index(u, v);
              const float z = f.depth[i];
              if (!(z > 0.2f) || z > 4.0f) continue;
              ++readings;
              const auto label = f.labels.size() == f.depth.size()
                                     ? static_cast<vg::SemanticClass>(f.labels[i])
                                     : vg::SemanticClass::Unknown;
              const Eigen::Vector3d point =
                  world_from_camera *
                  Eigen::Vector3d((u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z);
              switch (label) {
                case vg::SemanticClass::Unknown:
                  ++n[0];
                  break;
                case vg::SemanticClass::Ground:
                  ++n[1];
                  ground_heights.push_back(point.z() - feet);
                  break;
                case vg::SemanticClass::Structure:
                  ++n[2];
                  heights.push_back(point.z() - feet);
                  break;
                case vg::SemanticClass::Plant:
                case vg::SemanticClass::Tree:
                  ++n[3];
                  break;
                default:
                  ++n[4];
                  break;
              }
            }
          }
          const auto share = [&](std::size_t c) {
            return readings > 0 ? static_cast<double>(c) / readings : 0.0;
          };
          const auto pct = [](std::vector<double>& v, double q) {
            if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
            const auto at = v.begin() + static_cast<std::ptrdiff_t>(q * (v.size() - 1));
            std::nth_element(v.begin(), at, v.end());
            return *at;
          };
          labels_csv << s.time << ',' << readings << ',' << share(n[0]) << ',' << share(n[1]) << ','
                     << share(n[2]) << ',' << share(n[3]) << ',' << share(n[4]) << ','
                     << pct(heights, 1.0) << ',' << pct(heights, 0.9) << ','
                     << pct(ground_heights, 0.9) << ',' << world_from_camera.translation().z()
                     << ',' << s.position.z() << '\n';
        }
        ++frames;
        ++cues[s.cue];
        if (s.jumped) {
          write_plan(path.previous_walls(), path.previous_trail(), false, plan_paths,
                     out / ("plan_" + std::to_string(s.jumps) + ".png"));
          plan_paths.clear();
          std::cout << "tracking jump at " << s.time << " s: the walls and trail start over\n";
        }
        csv << s.time << ',' << s.position.x() << ',' << s.position.y() << ',' << s.position.z()
            << ',' << (s.wall ? 1 : 0) << ',' << s.wall_distance << ',' << s.facing_deg << ','
            << s.travel_facing_deg << ',' << s.turn_rate_deg << ',' << s.speed << ',' << s.side
            << ',' << vg::wall_cue_name(s.cue) << ',' << s.walked << ',' << (s.loop_closed ? 1 : 0)
            << ',' << s.loop_gap << ',' << s.path.size() << ',' << s.wall_cells << ',' << s.jumps
            << ',' << s.target.x() << ',' << s.target.y() << ',' << s.target.z() << '\n';
        if (s.time - last_plan >= 2.0 && s.path.size() > 1) {
          plan_paths.push_back(s.path);
          last_plan = s.time;
        }
      } else if (const auto* image = std::get_if<vg::io::CameraImage>(&*m)) {
        const double t = static_cast<double>(image->timestamp) * 1e-9;
        if (!start) start = t;
        if (written >= max_images || !intrinsics || !pose || !tracking || frames == 0 ||
            t - last_image < every ||
            std::llabs(image->timestamp - pose->timestamp) > 100'000'000) {
          continue;
        }
        auto rgb = vg::io::decode_image(*image);
        if (!rgb) continue;
        last_image = t;
        const vg::WallPathState& s = path.state();
        const double sx = static_cast<double>(rgb->width) / intrinsics->width;
        const double sy = static_cast<double>(rgb->height) / intrinsics->height;
        const Eigen::Isometry3d camera_from_world =
            (pose->world_from_frame * body_from_camera).inverse();
        const auto project = [&](const Eigen::Vector3d& world) -> std::optional<Eigen::Vector2d> {
          const Eigen::Vector3d p = camera_from_world * world;
          if (p.z() < 0.3) return std::nullopt;
          return Eigen::Vector2d((intrinsics->fx * p.x() / p.z() + intrinsics->cx) * sx,
                                 (intrinsics->fy * p.y() / p.z() + intrinsics->cy) * sy);
        };
        Canvas canvas{*rgb};
        const Eigen::Vector2d eye = camera_from_world.inverse().translation().head<2>();
        for (const auto& w : path.walls()) {
          if ((w.head<2>() - eye).norm() > 8.0) continue;
          if (const auto q = project(w + Eigen::Vector3d(0, 0, 0.5)))
            canvas.dot(*q, 2, {0xE0, 0x40, 0x40}, 0.7);
        }
        const auto& trail = path.trail();
        for (std::size_t i = trail.size() > 60 ? trail.size() - 60 : 0; i + 1 < trail.size(); ++i) {
          const auto a = project(trail[i]);
          const auto b = project(trail[i + 1]);
          if (a && b) canvas.line(*a, *b, {0xFF, 0xFF, 0xFF}, 1, 0.8);
        }
        // The path as a ribbon 0.5 m wide.
        for (std::size_t i = 0; i + 1 < s.path.size(); ++i) {
          const Eigen::Vector3d dir = (s.path[i + 1] - s.path[i]).normalized();
          const Eigen::Vector3d side = Eigen::Vector3d(-dir.y(), dir.x(), 0.0) * 0.25;
          const auto a = project(s.path[i] + side), b = project(s.path[i] - side);
          const auto c = project(s.path[i + 1] - side), e = project(s.path[i + 1] + side);
          if (a && b && c && e) {
            canvas.line(*a, *e, {0x30, 0xD0, 0xF0}, 2);
            canvas.line(*b, *c, {0x30, 0xD0, 0xF0}, 2);
            canvas.line(*a, *b, {0x30, 0xD0, 0xF0}, 1, 0.6);
          }
        }
        if (s.wall) {
          if (const auto q = project(s.target)) canvas.ring(*q, 18, 3, {0xFF, 0xE0, 0x20});
        }
        // Upright: gravity toward the bottom of the image.
        const Eigen::Vector3d down = camera_from_world.linear() * Eigen::Vector3d(0, 0, -1);
        int quarter_turns = 0;  // Clockwise.
        if (std::abs(down.x()) > std::abs(down.y())) {
          quarter_turns = down.x() > 0 ? 1 : 3;
        } else if (down.y() < 0) {
          quarter_turns = 2;
        }
        *rgb = rotate(*rgb, quarter_turns);
        Canvas upright{*rgb};
        draw_inset(upright, path, s, camera_from_world.inverse());
        upright.bar(cue_color(s.cue), 24);
        char name[96];
        std::snprintf(name, sizeof name, "path_%05.1fs_%s.jpg", t - *start,
                      vg::wall_cue_name(s.cue));
        const auto file = out / name;
        if (stbi_write_jpg(file.string().c_str(), rgb->width, rgb->height, 3, rgb->pixels.data(),
                           85) == 0) {
          throw std::runtime_error("could not write " + file.string());
        }
        ++written;
      }
    }
    write_plan(
        path.walls(), path.trail(), path.state().loop_closed, plan_paths,
        out / (path.state().jumps > 0 ? "plan_" + std::to_string(path.state().jumps + 1) + ".png"
                                      : std::string("plan.png")));
    const vg::WallPathState& s = path.state();
    std::cout << frames << " depth frames; walked " << s.walked << " m; " << s.jumps
              << " tracking jumps; " << path.walls().size() << " wall cells since the last; loop "
              << (s.loop_closed ? "closed, " + std::to_string(s.loop_gap) + " m from the start"
                                : std::string("not closed"))
              << "; house on the "
              << (s.side > 0   ? "left"
                  : s.side < 0 ? "right"
                               : "?")
              << "\n";
    for (const auto& [cue, n] : cues) {
      std::cout << "  " << vg::wall_cue_name(cue) << ": "
                << 100.0 * n / std::max<std::size_t>(frames, 1) << "%\n";
    }
    if (undo_jumps) std::cout << jump_filter.jumps() << " tracker jumps undone\n";
    std::cout << "wrote " << written << " images, path.csv and plan.png to " << out.string()
              << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "vg_live_path: " << e.what() << "\n";
    return 1;
  }
}
