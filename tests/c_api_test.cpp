#include "vg_core_c/vg_core_c.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include "test_scene.hpp"
#include "vg_core/io/image_encode.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/json.hpp"
#include "vg_core/landmarks.hpp"
#include "vg_core/version.hpp"

extern "C" int vg_c_header_check(void);

namespace {

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kSecond = 1'000 * kMs;

// A directory removed when the test ends.
class TempDir {
 public:
  explicit TempDir(const std::string& name)
      : path_(std::filesystem::temp_directory_path() /
              (name + "_" +
               std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))) {
    std::filesystem::create_directories(path_);
  }
  ~TempDir() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }
  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

std::string utf8(const std::filesystem::path& p) { return p.u8string(); }

vg_pose to_c(const Eigen::Isometry3d& t) {
  const Eigen::Quaterniond q(t.rotation());
  return vg_pose{{q.x(), q.y(), q.z(), q.w()},
                 {t.translation().x(), t.translation().y(), t.translation().z()}};
}

vg_intrinsics to_c(const vg::CameraIntrinsics& k) {
  return vg_intrinsics{k.width, k.height, k.fx, k.fy, k.cx, k.cy};
}

// A raised bed 0.6 m square and 0.3 m tall, centered at (0.5, 0).
vg::test::Scene bed() {
  vg::test::Scene scene;
  scene.box = vg::test::Box{{0.2, -0.3, 0.0}, {0.8, 0.3, 0.3}};
  return scene;
}

// Camera poses on a circle around the bed, looking at it, one a second (a
// slow walk, so the pose jump filter leaves it alone).
std::vector<Eigen::Isometry3d> walk(int n) {
  std::vector<Eigen::Isometry3d> poses;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * 3.14159265358979323846 * i / n;
    const Eigen::Vector3d eye(0.5 + 1.8 * std::cos(a), 1.8 * std::sin(a), 1.4);
    poses.push_back(
        vg::test::look_at(eye, Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::UnitZ()));
  }
  return poses;
}

vg_depth_frame depth_frame(std::int64_t t, const vg::DepthFrame& rendered) {
  vg_depth_frame frame{};
  frame.timestamp_ns = t;
  frame.intrinsics = to_c(rendered.intrinsics);
  frame.depth_m = rendered.depth.data();
  return frame;
}

// The value of grid at world point (x, y), NaN outside it.
float grid_at(const vg_grid* grid, double x, double y) {
  vg_grid_info info{};
  if (vg_grid_get_info(grid, &info) != VG_OK) {
    return NAN;
  }
  const int cx = static_cast<int>(std::floor((x - info.origin_x) / info.cell_size));
  const int cy = static_cast<int>(std::floor((y - info.origin_y) / info.cell_size));
  if (cx < 0 || cy < 0 || cx >= info.width || cy >= info.height) {
    return NAN;
  }
  return vg_grid_values(grid)[static_cast<std::size_t>(cy) * static_cast<std::size_t>(info.width) +
                              static_cast<std::size_t>(cx)];
}

// Records the walk around the bed: a pose and a depth frame each second;
// labeled, the bed as structure and the rest as ground.
void record_walk(const std::filesystem::path& file, int frames, bool labeled = false) {
  vg_session_info info{};
  info.producer = "vg_core tests";
  info.platform = "synthetic";
  info.session_type = VG_SESSION_GROUND_FILL;
  info.tracking_frame = "c-api-test-frame";
  vg_recorder* recorder = nullptr;
  ASSERT_EQ(vg_recorder_open(utf8(file).c_str(), &info, &recorder), VG_OK) << vg_last_error();
  const vg_intrinsics k = to_c(vg::test::test_intrinsics());
  ASSERT_EQ(vg_recorder_write_calibration(recorder, 0, "rgb", &k), VG_OK) << vg_last_error();
  const auto poses = walk(frames);
  for (int i = 0; i < frames; ++i) {
    const std::int64_t t = (i + 1) * kSecond;
    const vg_pose pose = to_c(poses[static_cast<std::size_t>(i)]);
    ASSERT_EQ(vg_recorder_write_pose(recorder, t, &pose), VG_OK) << vg_last_error();
    const vg::DepthFrame rendered =
        vg::test::render_depth(bed(), poses[static_cast<std::size_t>(i)]);
    vg_depth_frame frame = depth_frame(t, rendered);
    const std::vector<std::uint8_t> labels =
        labeled ? vg::test::render_labels(bed(), poses[static_cast<std::size_t>(i)],
                                          VG_CLASS_GROUND, VG_CLASS_STRUCTURE)
                : std::vector<std::uint8_t>();
    if (labeled) frame.labels = labels.data();
    ASSERT_EQ(vg_recorder_write_depth(recorder, "rgb", &frame), VG_OK) << vg_last_error();
  }
  ASSERT_EQ(vg_recorder_close(recorder), VG_OK) << vg_last_error();
  vg_recorder_free(recorder);
}

void collect(void* user_data, const char* line) {
  static_cast<std::vector<std::string>*>(user_data)->emplace_back(line);
}

bool any_line_has(const std::vector<std::string>& lines, const std::string& text) {
  for (const std::string& line : lines) {
    if (line.find(text) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(CApi, ReportsItsVersion) {
  EXPECT_EQ(vg_api_version(), VG_C_API_VERSION);
  EXPECT_EQ(std::string(vg_version_string()), std::string(vg::version_string()));
  EXPECT_EQ(vg_c_header_check(), 1);
}

TEST(CApi, ReportsErrorsWithAMessage) {
  vg_grid* grid = nullptr;
  EXPECT_EQ(vg_grid_load("no/such/grid.asc", &grid), VG_ERROR_FAILED);
  EXPECT_EQ(grid, nullptr);
  EXPECT_STRNE(vg_last_error(), "");

  EXPECT_EQ(vg_grid_load(nullptr, &grid), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_NE(std::string(vg_last_error()).find("path"), std::string::npos);

  // The next call that succeeds clears it.
  vg_map_builder_config config;
  EXPECT_EQ(vg_map_builder_config_defaults(&config), VG_OK);
  EXPECT_STREQ(vg_last_error(), "");

  // Freeing NULL is fine.
  vg_grid_free(nullptr);
  vg_recorder_free(nullptr);
  vg_map_builder_free(nullptr);
  vg_package_free(nullptr);
  vg_site_free(nullptr);
}

TEST(CApi, BadSettingsAreConfigErrors) {
  const char* settings[] = {"--set", "ground.no_such_setting=1"};
  EXPECT_EQ(vg_replay("unused.mcap", "unused", settings, 2, nullptr, nullptr, nullptr),
            VG_ERROR_CONFIG);
  EXPECT_NE(std::string(vg_last_error()).find("no_such_setting"), std::string::npos);
}

TEST(CApi, RecordsASessionTheReaderReadsBack) {
  TempDir dir("vg_c_api_recorder");
  const auto file = dir.path() / "walk.vgcap.mcap";
  vg_session_info info{};
  info.producer = "vg_core tests";
  info.platform = "synthetic";
  info.start_time_ns = 5 * kMs;
  info.utc_offset_ns = 1'700'000'000'000'000'000;
  info.session_type = VG_SESSION_BOUNDARY_WALK;
  info.tracking_frame = "3f1c9a52-7e0b-4d1a-9c55-0d2b6f8e4a10";
  vg_recorder* recorder = nullptr;
  ASSERT_EQ(vg_recorder_open(utf8(file).c_str(), &info, &recorder), VG_OK) << vg_last_error();

  const vg_intrinsics k = to_c(vg::test::test_intrinsics());
  EXPECT_EQ(vg_recorder_write_calibration(recorder, 6 * kMs, "rgb", &k), VG_OK);

  Eigen::Isometry3d body_from_camera(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  body_from_camera.translation() = Eigen::Vector3d(0.01, 0.02, 0.03);
  const vg_static_transform tf{"body", "cam/rgb", to_c(body_from_camera)};
  EXPECT_EQ(vg_recorder_write_static_transforms(recorder, 6 * kMs, &tf, 1), VG_OK);

  const Eigen::Isometry3d world_from_body = walk(8)[1];
  const vg_pose pose = to_c(world_from_body);
  EXPECT_EQ(vg_recorder_write_pose(recorder, 10 * kMs, &pose), VG_OK);

  // Depth in millimeters, as ARCore gives it, with confidence and labels.
  const vg::DepthFrame rendered = vg::test::render_depth(bed(), world_from_body);
  const std::size_t n = rendered.depth.size();
  std::vector<std::uint16_t> mm(n);
  for (std::size_t i = 0; i < n; ++i) {
    mm[i] = static_cast<std::uint16_t>(std::lround(rendered.depth[i] * 1000.0f));
  }
  const std::vector<std::uint8_t> confidence(n, 200);
  const std::vector<std::uint8_t> labels(n, VG_CLASS_GROUND);
  vg_depth_frame frame{};
  frame.timestamp_ns = 11 * kMs;
  frame.intrinsics = k;
  frame.depth_mm = mm.data();
  frame.confidence = confidence.data();
  frame.labels = labels.data();
  EXPECT_EQ(vg_recorder_write_depth(recorder, "rgb", &frame), VG_OK) << vg_last_error();
  frame.depth_m = rendered.depth.data();  // Both: refused.
  EXPECT_EQ(vg_recorder_write_depth(recorder, "rgb", &frame), VG_ERROR_INVALID_ARGUMENT);

  EXPECT_EQ(vg_recorder_write_tracking(recorder, 12 * kMs, VG_TRACKING_LIMITED, "fast motion"),
            VG_OK);
  EXPECT_EQ(vg_recorder_write_tracking(recorder, 12 * kMs, 9, nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  const vg_imu_sample imu{13 * kMs, {0.1, 0.2, 0.3}, {0.0, 0.0, 9.81}};
  EXPECT_EQ(vg_recorder_write_imu(recorder, &imu), VG_OK);
  vg_magnetometer_sample mag{13 * kMs, {21.5, -4.25, -40.0}, 3};
  EXPECT_EQ(vg_recorder_write_magnetometer(recorder, &mag), VG_OK) << vg_last_error();
  mag.accuracy = 4;
  EXPECT_EQ(vg_recorder_write_magnetometer(recorder, &mag), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_EQ(vg_recorder_write_magnetometer(recorder, nullptr), VG_ERROR_INVALID_ARGUMENT);
  vg_gps_fix fix{};
  fix.timestamp_ns = 14 * kMs;
  fix.latitude = 41.88;
  fix.longitude = -87.63;
  fix.altitude = 180.0;
  fix.position_covariance[0] = 4.0;
  fix.position_covariance[4] = 4.0;
  fix.position_covariance[8] = 9.0;
  EXPECT_EQ(vg_recorder_write_gps(recorder, &fix), VG_OK);

  EXPECT_EQ(vg_recorder_close(recorder), VG_OK);
  EXPECT_EQ(vg_recorder_write_pose(recorder, 15 * kMs, &pose), VG_ERROR_FAILED);
  vg_recorder_free(recorder);

  vg::io::SessionReader reader(file);
  int seen = 0;
  while (const auto message = reader.next()) {
    if (const auto* s = std::get_if<vg::io::SessionInfo>(&*message)) {
      EXPECT_EQ(s->producer, "vg_core tests");
      EXPECT_EQ(s->utc_offset_ns, info.utc_offset_ns);
      EXPECT_EQ(s->format_version, "0.2");
      EXPECT_EQ(s->session_type, "boundary_walk");
      EXPECT_EQ(s->tracking_frame, info.tracking_frame);
      seen |= 1;
    } else if (const auto* c = std::get_if<vg::io::CameraCalibration>(&*message)) {
      EXPECT_EQ(c->camera, "rgb");
      EXPECT_EQ(c->intrinsics.width, k.width);
      EXPECT_DOUBLE_EQ(c->intrinsics.fx, k.fx);
      seen |= 2;
    } else if (const auto* t = std::get_if<vg::io::StaticTransforms>(&*message)) {
      ASSERT_EQ(t->transforms.size(), 1u);
      EXPECT_EQ(t->transforms[0].child_frame, "cam/rgb");
      EXPECT_TRUE(t->transforms[0].parent_from_child.isApprox(body_from_camera, 1e-9));
      seen |= 4;
    } else if (const auto* p = std::get_if<vg::PoseStamped>(&*message)) {
      EXPECT_TRUE(p->world_from_frame.isApprox(world_from_body, 1e-9));
      seen |= 8;
    } else if (const auto* d = std::get_if<vg::io::DepthImage>(&*message)) {
      ASSERT_EQ(d->frame.depth.size(), n);
      for (std::size_t i = 0; i < n; ++i) {
        ASSERT_NEAR(d->frame.depth[i], rendered.depth[i], 1e-3) << i;
      }
      EXPECT_EQ(d->frame.confidence, confidence);
      EXPECT_EQ(d->frame.labels, labels);
      seen |= 16;
    } else if (const auto* status = std::get_if<vg::io::TrackingStatus>(&*message)) {
      EXPECT_EQ(status->state, vg::io::TrackingState::Limited);
      EXPECT_EQ(status->reason, "fast motion");
      seen |= 32;
    } else if (const auto* sample = std::get_if<vg::ImuSample>(&*message)) {
      EXPECT_DOUBLE_EQ(sample->angular_velocity.y(), 0.2);
      EXPECT_DOUBLE_EQ(sample->linear_acceleration.z(), 9.81);
      seen |= 64;
    } else if (const auto* g = std::get_if<vg::GpsFix>(&*message)) {
      EXPECT_DOUBLE_EQ(g->latitude, 41.88);
      EXPECT_DOUBLE_EQ(g->position_covariance(2, 2), 9.0);
      seen |= 128;
    } else if (const auto* m = std::get_if<vg::MagnetometerSample>(&*message)) {
      EXPECT_EQ(m->timestamp, 13 * kMs);
      EXPECT_DOUBLE_EQ(m->field.y(), -4.25);
      EXPECT_EQ(m->accuracy, 3);
      seen |= 256;
    }
  }
  EXPECT_EQ(seen, 511);

  // Its session info, read back without the frames.
  vg_session* session = nullptr;
  ASSERT_EQ(vg_session_open(utf8(file).c_str(), &session), VG_OK) << vg_last_error();
  vg_session_summary summary{};
  ASSERT_EQ(vg_session_get_summary(session, &summary), VG_OK);
  EXPECT_STREQ(summary.format_version, "0.2");
  EXPECT_STREQ(summary.info.producer, "vg_core tests");
  EXPECT_STREQ(summary.info.device_model, "");  // Not given: "", not NULL.
  EXPECT_STREQ(summary.info.session_type, VG_SESSION_BOUNDARY_WALK);
  EXPECT_STREQ(summary.info.tracking_frame, info.tracking_frame);
  EXPECT_EQ(summary.info.utc_offset_ns, info.utc_offset_ns);
  EXPECT_EQ(summary.indexed, 1);
  ASSERT_EQ(summary.has_time_range, 1);
  EXPECT_LE(summary.first_ns, 6 * kMs);
  EXPECT_EQ(summary.last_ns, 14 * kMs);
  vg_session_free(session);
}

TEST(CApi, RefusesToReadWhatIsntARecording) {
  TempDir dir("vg_c_api_not_a_session");
  const auto file = dir.path() / "notes.txt";
  std::ofstream(file) << "not a recording\n";
  vg_session* session = nullptr;
  EXPECT_EQ(vg_session_open(utf8(file).c_str(), &session), VG_ERROR_FAILED);
  EXPECT_EQ(session, nullptr);
  EXPECT_EQ(vg_session_open(utf8(dir.path() / "missing.mcap").c_str(), &session),
            VG_ERROR_FAILED);
  EXPECT_EQ(vg_session_open(nullptr, &session), VG_ERROR_INVALID_ARGUMENT);
  vg_session_free(nullptr);
}

// Every session type the header names opens a recording, and is read back.
TEST(CApi, RecordsEverySessionType) {
  TempDir dir("vg_c_api_session_types");
  for (const char* type :
       {VG_SESSION_BOUNDARY_WALK, VG_SESSION_GROUND_FILL, VG_SESSION_SKYLINE_STATION,
        VG_SESSION_STRUCTURE_STATION, VG_SESSION_CANOPY_STATION, VG_SESSION_RELOCALIZATION,
        VG_SESSION_LANDMARK, VG_SESSION_WALL_WALK}) {
    const auto file = dir.path() / (std::string(type) + ".vgcap.mcap");
    vg_session_info info{};
    info.producer = "vg_core tests";
    info.platform = "synthetic";
    info.session_type = type;
    info.tracking_frame = "frame-1";
    vg_recorder* recorder = nullptr;
    ASSERT_EQ(vg_recorder_open(utf8(file).c_str(), &info, &recorder), VG_OK)
        << type << ": " << vg_last_error();
    ASSERT_EQ(vg_recorder_close(recorder), VG_OK);
    vg_recorder_free(recorder);
    vg::io::SessionReader reader(file);
    bool found = false;
    while (const auto message = reader.next()) {
      if (const auto* s = std::get_if<vg::io::SessionInfo>(&*message)) {
        EXPECT_EQ(s->session_type, type);
        found = true;
      }
    }
    EXPECT_TRUE(found) << type;
  }
}

TEST(CApi, RecordsAFreeWalkAndRefusesUnknownSessionTypes) {
  TempDir dir("vg_c_api_session_type");
  const auto file = dir.path() / "walk.vgcap.mcap";
  vg_session_info info{};
  info.producer = "vg_core tests";
  info.platform = "synthetic";
  info.session_type = "boundary";  // Not a VG_SESSION_* value.
  vg_recorder* recorder = nullptr;
  EXPECT_EQ(vg_recorder_open(utf8(file).c_str(), &info, &recorder), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_NE(std::string(vg_last_error()).find("boundary"), std::string::npos);
  EXPECT_EQ(recorder, nullptr);

  info.session_type = nullptr;  // A free walk; no tracking frame.
  ASSERT_EQ(vg_recorder_open(utf8(file).c_str(), &info, &recorder), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_recorder_close(recorder), VG_OK);
  vg_recorder_free(recorder);
  vg::io::SessionReader reader(file);
  bool found = false;
  while (const auto message = reader.next()) {
    if (const auto* s = std::get_if<vg::io::SessionInfo>(&*message)) {
      EXPECT_EQ(s->session_type, "");
      EXPECT_EQ(s->tracking_frame, "");
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

TEST(CApi, BuildsALiveMap) {
  vg_map_builder_config config;
  ASSERT_EQ(vg_map_builder_config_defaults(&config), VG_OK);
  EXPECT_GT(config.voxel_size, 0.0);
  EXPECT_GT(config.height_cell_size, 0.0);
  vg_map_builder* builder = nullptr;
  ASSERT_EQ(vg_map_builder_new(&config, &builder), VG_OK) << vg_last_error();

  const int frames = 24;
  const auto poses = walk(frames);
  for (int i = 0; i < frames; ++i) {
    const std::int64_t t = (i + 1) * kSecond;
    const vg_pose pose = to_c(poses[static_cast<std::size_t>(i)]);
    ASSERT_EQ(vg_map_builder_add_pose(builder, t, &pose), VG_OK) << vg_last_error();
    const vg::DepthFrame rendered =
        vg::test::render_depth(bed(), poses[static_cast<std::size_t>(i)]);
    const vg_depth_frame frame = depth_frame(t, rendered);
    ASSERT_EQ(vg_map_builder_add_depth(builder, "rgb", &frame), VG_OK) << vg_last_error();
  }
  ASSERT_EQ(vg_map_builder_flush(builder), VG_OK);

  vg_map_update update{};
  ASSERT_EQ(vg_map_builder_update(builder, &update), VG_OK);
  EXPECT_GT(update.cell_count, 0u);
  ASSERT_GT(update.block_count, 0u);
  // The builder owns update's arrays only until the next update: copy.
  const std::vector<std::int32_t> blocks(update.blocks, update.blocks + 3 * update.block_count);

  // Each block's voxels lie inside it.
  std::size_t voxels_seen = 0;
  for (std::size_t b = 0; b < blocks.size(); b += 3) {
    const std::int32_t* voxels = nullptr;
    std::size_t count = 0;
    ASSERT_EQ(vg_map_builder_block_voxels(builder, &blocks[b], &voxels, &count), VG_OK);
    for (std::size_t v = 0; v < count; ++v) {
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const std::int32_t first = blocks[b + axis] * 8;  // TsdfVolume::kBlockSize
        EXPECT_GE(voxels[3 * v + axis], first);
        EXPECT_LT(voxels[3 * v + axis], first + 8);
      }
    }
    voxels_seen += count;
  }
  EXPECT_GT(voxels_seen, 0u);

  // Nothing new since: the next update reports nothing.
  vg_map_update again{};
  ASSERT_EQ(vg_map_builder_update(builder, &again), VG_OK);
  EXPECT_EQ(again.cell_count, 0u);
  EXPECT_EQ(again.block_count, 0u);

  vg_map_builder_stats stats{};
  ASSERT_EQ(vg_map_builder_get_stats(builder, &stats), VG_OK);
  EXPECT_EQ(stats.integrated, static_cast<std::uint64_t>(frames));
  EXPECT_GT(stats.height_cells, 0u);

  vg_grid* height = nullptr;
  ASSERT_EQ(vg_map_builder_height_map(builder, &height), VG_OK);
  vg_grid_info info{};
  ASSERT_EQ(vg_grid_get_info(height, &info), VG_OK);
  EXPECT_DOUBLE_EQ(info.cell_size, config.height_cell_size);
  EXPECT_NEAR(grid_at(height, 0.5, 0.0), 0.3, 0.08);  // The bed's top.
  EXPECT_NEAR(grid_at(height, 0.5, 1.2), 0.0, 0.08);  // The ground beside it.
  vg_grid_free(height);
  vg_map_builder_free(builder);
}

TEST(CApi, DefersFramesAndFusesThemLater) {
  vg_map_builder_config config;
  ASSERT_EQ(vg_map_builder_config_defaults(&config), VG_OK);
  config.keyframe_translation = 100.0;  // Only the first frame is a keyframe.
  config.keyframe_rotation = 100.0;
  vg_map_builder* builder = nullptr;
  ASSERT_EQ(vg_map_builder_new(&config, &builder), VG_OK) << vg_last_error();

  const int frames = 8;
  const auto poses = walk(frames);
  for (int i = 0; i < frames; ++i) {
    const std::int64_t t = (i + 1) * kSecond;
    const vg_pose pose = to_c(poses[static_cast<std::size_t>(i)]);
    ASSERT_EQ(vg_map_builder_add_pose(builder, t, &pose), VG_OK);
    const vg::DepthFrame rendered =
        vg::test::render_depth(bed(), poses[static_cast<std::size_t>(i)]);
    const vg_depth_frame frame = depth_frame(t, rendered);
    ASSERT_EQ(vg_map_builder_add_depth(builder, "rgb", &frame), VG_OK);
  }
  ASSERT_EQ(vg_map_builder_flush(builder), VG_OK);
  vg_map_builder_stats stats{};
  ASSERT_EQ(vg_map_builder_get_stats(builder, &stats), VG_OK);
  EXPECT_EQ(stats.integrated, 1u);
  EXPECT_EQ(stats.waiting, static_cast<std::uint64_t>(frames - 1));

  std::size_t remaining = 99;
  ASSERT_EQ(vg_map_builder_integrate_deferred(builder, 3, &remaining), VG_OK);
  EXPECT_EQ(remaining, static_cast<std::size_t>(frames - 4));
  ASSERT_EQ(vg_map_builder_integrate_deferred(builder, 100, &remaining), VG_OK);
  EXPECT_EQ(remaining, 0u);
  ASSERT_EQ(vg_map_builder_get_stats(builder, &stats), VG_OK);
  EXPECT_EQ(stats.integrated, static_cast<std::uint64_t>(frames));
  vg_map_builder_free(builder);
}

TEST(CApi, RunsThePipelineFromARecording) {
  TempDir dir("vg_c_api_pipeline");
  const auto session = dir.path() / "walk.vgcap.mcap";
  record_walk(session, 24);
  const std::string package = utf8(dir.path() / "walk");

  // Replay. The recording has no GPS, so the sun stage can't run: the job
  // completes without it.
  std::vector<std::string> lines;
  int32_t complete = -1;
  const char* replay_settings[] = {"--set", "pipeline=voxels,surface,ground,terrain,sun"};
  ASSERT_EQ(vg_replay(utf8(session).c_str(), package.c_str(), replay_settings, 2, collect, &lines,
                      &complete),
            VG_OK)
      << vg_last_error();
  EXPECT_EQ(complete, 0);
  EXPECT_TRUE(any_line_has(lines, "map package written to"));

  // The ground map: flat ground at 0, the bed patched over.
  vg_grid* ground = nullptr;
  ASSERT_EQ(vg_grid_load(utf8(dir.path() / "walk" / "ground.asc").c_str(), &ground), VG_OK)
      << vg_last_error();
  float lo = 0.0f;
  float hi = 0.0f;
  std::size_t cells = 0;
  ASSERT_EQ(vg_grid_range(ground, &lo, &hi, &cells), VG_OK);
  EXPECT_GT(cells, 0u);
  EXPECT_NEAR(lo, 0.0f, 0.1f);
  EXPECT_NEAR(hi, 0.0f, 0.1f);
  vg_grid_free(ground);

  // The 3D map.
  vg_package* map = nullptr;
  ASSERT_EQ(vg_package_open(package.c_str(), &map), VG_OK) << vg_last_error();
  const std::int32_t* voxels = nullptr;
  const std::uint8_t* classes = nullptr;
  std::size_t count = 0;
  double voxel_size = 0.0;
  ASSERT_EQ(vg_package_voxels(map, &voxels, &classes, &count, &voxel_size), VG_OK);
  EXPECT_GT(count, 0u);
  EXPECT_GT(voxel_size, 0.0);
  EXPECT_EQ(classes[0], VG_CLASS_UNKNOWN);  // The recording has no labels.
  vg_geo_reference geo{};
  int32_t has_geo = -1;
  ASSERT_EQ(vg_package_geo_reference(map, &geo, &has_geo), VG_OK);
  EXPECT_EQ(has_geo, 0);
  vg_package_free(map);

  // Re-run the sun stage with a location given.
  const char* stages[] = {"sun"};
  const char* sun_settings[] = {"--set", "sun.latitude=41.88", "--set", "sun.longitude=-87.63",
                                "--set", "sun.x_bearing_deg=0",  "--set", "sun.step_minutes=240"};
  ASSERT_EQ(vg_map_stages(package.c_str(), stages, 1, sun_settings, 8, nullptr, nullptr,
                          &complete),
            VG_OK)
      << vg_last_error();
  EXPECT_EQ(complete, 1);
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "walk" / "sun_hours.asc"));

  // Build settings can't change without a rebuild.
  const char* rebuild[] = {"--set", "build.voxel_size=0.05"};
  EXPECT_EQ(vg_map_stages(package.c_str(), stages, 1, rebuild, 2, nullptr, nullptr, nullptr),
            VG_ERROR_CONFIG);

  // A site of one walk.
  const std::string site_dir = utf8(dir.path() / "site");
  const char* packages[] = {package.c_str()};
  int32_t all_added = -1;
  ASSERT_EQ(vg_site_add(site_dir.c_str(), packages, 1, 0, nullptr, 0, nullptr, nullptr,
                        &all_added),
            VG_OK)
      << vg_last_error();
  EXPECT_EQ(all_added, 1);
  ASSERT_EQ(vg_site_make_maps(site_dir.c_str(), nullptr, 0, nullptr, nullptr), VG_OK);
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "site" / "current" / "ground.asc"));

  vg_site* site = nullptr;
  ASSERT_EQ(vg_site_open(site_dir.c_str(), &site), VG_OK) << vg_last_error();
  std::size_t visits = 0;
  ASSERT_EQ(vg_site_visit_count(site, &visits), VG_OK);
  ASSERT_EQ(visits, 1u);
  vg_site_visit visit{};
  ASSERT_EQ(vg_site_get_visit(site, 0, &visit), VG_OK);
  EXPECT_EQ(visit.has_fit, 0);  // The first visit sets the site's frame.
  EXPECT_TRUE(std::filesystem::equivalent(std::filesystem::u8path(visit.package_dir),
                                          std::filesystem::u8path(package)));
  EXPECT_EQ(vg_site_get_visit(site, 1, &visit), VG_ERROR_INVALID_ARGUMENT);
  vg_site_free(site);

  // Its layers, as made with the site's maps.
  vg_site_layers* layers = nullptr;
  ASSERT_EQ(vg_site_layers_open(site_dir.c_str(), &layers), VG_OK) << vg_last_error();
  vg_site_layers_info info{};
  ASSERT_EQ(vg_site_layers_get_info(layers, &info), VG_OK);
  EXPECT_EQ(info.has_ground, 1);
  EXPECT_EQ(info.has_guidance, 1);
  EXPECT_EQ(info.boundary_vertex_count, 0u);  // Not a boundary walk.
  EXPECT_EQ(info.edit_count, 0u);
  vg_grid* state = nullptr;
  ASSERT_EQ(vg_site_layers_ground_grid(layers, VG_GROUND_GRID_STATE, &state), VG_OK)
      << vg_last_error();
  vg_grid_info grid{};
  ASSERT_EQ(vg_grid_get_info(state, &grid), VG_OK);
  std::size_t measured = 0;
  const float* values = vg_grid_values(state);
  for (int32_t i = 0; i < grid.width * grid.height; ++i) {
    measured += values[i] == static_cast<float>(VG_GROUND_MEASURED) ? 1 : 0;
  }
  EXPECT_GT(measured, 0u);
  vg_grid_free(state);
  EXPECT_EQ(vg_site_layers_ground_grid(layers, 9, &state), VG_ERROR_INVALID_ARGUMENT);
  const vg_guidance_target* targets = nullptr;
  const vg_look_spot* spots = nullptr;
  std::size_t target_count = 0;
  std::size_t spot_count = 0;
  ASSERT_EQ(vg_site_layers_guidance(layers, &targets, &target_count, &spots, &spot_count), VG_OK);
  EXPECT_EQ(target_count, info.target_count);
  for (std::size_t t = 0; t < target_count; ++t) {
    EXPECT_EQ(targets[t].order, static_cast<int32_t>(t + 1));  // Visiting order.
    EXPECT_LE(targets[t].first_spot + targets[t].spot_count, spot_count);
  }
  vg_site_layers_free(layers);

  // An edit: something stands on part of the ground. It's made, then deleted.
  const double area[] = {-0.2, -0.2, 0.3, -0.2, 0.3, 0.3, -0.2, 0.3};
  char id[16] = "x";
  ASSERT_EQ(vg_site_add_edit(site_dir.c_str(), VG_EDIT_NOT_GROUND, area, 4, "a leaf pile", id,
                             sizeof id, nullptr, nullptr),
            VG_OK)
      << vg_last_error();
  EXPECT_STREQ(id, "edit-1");
  EXPECT_EQ(vg_site_add_edit(site_dir.c_str(), VG_EDIT_NOT_GROUND, area, 2, nullptr, nullptr, 0,
                             nullptr, nullptr),
            VG_ERROR_CONFIG);  // Too few points for an area.
  EXPECT_EQ(vg_site_add_edit(site_dir.c_str(), 7, area, 4, nullptr, nullptr, 0, nullptr, nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  ASSERT_EQ(vg_site_layers_open(site_dir.c_str(), &layers), VG_OK) << vg_last_error();
  const vg_site_edit* edits = nullptr;
  std::size_t edit_count = 0;
  ASSERT_EQ(vg_site_layers_edits(layers, &edits, &edit_count), VG_OK);
  ASSERT_EQ(edit_count, 1u);
  EXPECT_STREQ(edits[0].id, "edit-1");
  EXPECT_EQ(edits[0].kind, VG_EDIT_NOT_GROUND);
  EXPECT_STREQ(edits[0].note, "a leaf pile");
  ASSERT_EQ(edits[0].point_count, 4u);
  EXPECT_DOUBLE_EQ(edits[0].points[2], 0.3);
  EXPECT_EQ(edits[0].reviewed, 1);
  EXPECT_GT(edits[0].cells, 0u);
  vg_site_layers_free(layers);
  ASSERT_EQ(vg_site_delete_edit(site_dir.c_str(), "edit-1", nullptr, nullptr), VG_OK)
      << vg_last_error();
  EXPECT_EQ(vg_site_delete_edit(site_dir.c_str(), "edit-1", nullptr, nullptr), VG_ERROR_CONFIG);
  ASSERT_EQ(vg_site_layers_open(site_dir.c_str(), &layers), VG_OK);
  ASSERT_EQ(vg_site_layers_get_info(layers, &info), VG_OK);
  EXPECT_EQ(info.edit_count, 0u);
  vg_site_layers_free(layers);

  // The overlay over the camera, in the same tracking session: the ground's
  // cells (none outside) and the boundary, closed, in that session's world.
  vg_site_overlay* overlay = nullptr;
  EXPECT_EQ(vg_site_overlay_open(site_dir.c_str(), "another-session", &overlay), VG_ERROR_FAILED);
  ASSERT_EQ(vg_site_overlay_open(site_dir.c_str(), "c-api-test-frame", &overlay), VG_OK)
      << vg_last_error();
  const vg_overlay_cell* overlay_cells = nullptr;
  std::size_t overlay_cell_count = 0;
  double overlay_cell_size = 0.0;
  ASSERT_EQ(vg_site_overlay_cells(overlay, &overlay_cells, &overlay_cell_count, &overlay_cell_size,
                                  nullptr),
            VG_OK);
  EXPECT_GT(overlay_cell_count, 100u);
  EXPECT_GT(overlay_cell_size, 0.0);
  for (std::size_t i = 0; i < overlay_cell_count; ++i) {
    EXPECT_NE(overlay_cells[i].state, VG_GROUND_OUTSIDE);
    EXPECT_NEAR(std::hypot(overlay_cells[i].corners[0][0] - overlay_cells[i].corners[1][0],
                           overlay_cells[i].corners[0][1] - overlay_cells[i].corners[1][1]),
                overlay_cell_size, 1e-6);
  }
  const vg_overlay_point* overlay_points = nullptr;
  std::size_t overlay_point_count = 0;
  ASSERT_EQ(vg_site_overlay_boundary(overlay, &overlay_points, &overlay_point_count), VG_OK);
  // A line round the boundary's vertices if it has any (this site has no
  // boundary walk), closed.
  EXPECT_EQ(overlay_point_count == 0, info.boundary_vertex_count == 0);
  if (overlay_point_count > 0) {
    EXPECT_GT(overlay_point_count, info.boundary_vertex_count);
    EXPECT_DOUBLE_EQ(overlay_points[0].x, overlay_points[overlay_point_count - 1].x);
    EXPECT_DOUBLE_EQ(overlay_points[0].y, overlay_points[overlay_point_count - 1].y);
  }
  vg_site_overlay_free(overlay);

  // Live guidance for a walk still running in the site's tracking session.
  vg_live_guidance* live = nullptr;
  EXPECT_EQ(vg_live_guidance_open(site_dir.c_str(), "another-session", &live), VG_ERROR_FAILED);
  EXPECT_NE(std::string(vg_last_error()).find("tracking frame"), std::string::npos);
  ASSERT_EQ(vg_live_guidance_open(site_dir.c_str(), "c-api-test-frame", &live), VG_OK)
      << vg_last_error();
  const vg_live_target* live_targets = nullptr;
  std::size_t live_count = 0;
  ASSERT_EQ(vg_live_guidance_targets(live, &live_targets, &live_count), VG_OK);
  EXPECT_EQ(live_count, info.target_count);
  vg_live_guidance_state live_state{};
  ASSERT_EQ(vg_live_guidance_get_state(live, &live_state), VG_OK);
  EXPECT_EQ(live_state.has_position, 0);
  EXPECT_EQ(live_state.done, live_count == 0 ? 1 : 0);
  // Every hole cell's ground (about 0 m here) seen: the ground is done.
  std::vector<vg_height_cell> seen_ground;
  for (int y = -100; y < 100; ++y) {
    for (int x = -100; x < 100; ++x) {
      seen_ground.push_back({x, y, 0.0f});
    }
  }
  ASSERT_EQ(vg_live_guidance_update(live, seen_ground.data(), seen_ground.size(), 0.05), VG_OK)
      << vg_last_error();
  EXPECT_EQ(vg_live_guidance_update(live, seen_ground.data(), seen_ground.size(), 0.0),
            VG_ERROR_INVALID_ARGUMENT);
  const vg_pose camera = to_c(walk(8)[1]);
  ASSERT_EQ(vg_live_guidance_set_camera_pose(live, &camera), VG_OK);
  ASSERT_EQ(vg_live_guidance_get_state(live, &live_state), VG_OK);
  EXPECT_EQ(live_state.has_position, 1);
  EXPECT_EQ(live_state.done, 1);
  EXPECT_EQ(live_state.has_next, 0);
  EXPECT_DOUBLE_EQ(live_state.unseen_area, 0.0);
  const std::uint8_t* hole_cells = nullptr;
  vg_grid_info cells_info{};
  ASSERT_EQ(vg_live_guidance_cells(live, &hole_cells, &cells_info), VG_OK);
  const std::size_t n = static_cast<std::size_t>(cells_info.width) *
                        static_cast<std::size_t>(cells_info.height);
  EXPECT_GT(n, 0u);
  EXPECT_EQ(std::count(hole_cells, hole_cells + n, std::uint8_t{1}), 0);  // Nothing left unseen.
  vg_live_guidance_free(live);
}

TEST(CApi, SegmenterNeedsARuntimeAndAKnownModel) {
  vg_segmenter_options options{};
  options.model_path = "deeplabv3_mnv2_ade20k.tflite";
  options.model = "no_such_model";
  vg_segmenter* segmenter = nullptr;
  EXPECT_EQ(vg_segmenter_open(&options, &segmenter), VG_ERROR_CONFIG);
  EXPECT_NE(std::string(vg_last_error()).find("no_such_model"), std::string::npos);
  options.model = "deeplabv3_mnv2_ade20k";
#ifndef VG_CORE_TEST_LITERT
  // The desktop library has no runtime built in (LiteRT is Android's).
  EXPECT_EQ(vg_segmenter_open(&options, &segmenter), VG_ERROR_FAILED);
  EXPECT_NE(std::string(vg_last_error()).find("no segmentation runtime"), std::string::npos);
#endif
  EXPECT_EQ(segmenter, nullptr);
  EXPECT_EQ(vg_segmenter_open(nullptr, &segmenter), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_STREQ(vg_segmenter_backend(nullptr), "");
  vg_segmenter_free(nullptr);
}

TEST(CApi, UprightRotationFollowsTheWorldsUp) {
  auto pose = [](const Eigen::Matrix3d& camera_axes_in_world) {
    const Eigen::Quaterniond q(camera_axes_in_world);
    vg_pose p{};
    p.orientation[0] = q.x();
    p.orientation[1] = q.y();
    p.orientation[2] = q.z();
    p.orientation[3] = q.w();
    return p;
  };
  // Held in landscape, level: the image's down (camera y) is the world's down.
  Eigen::Matrix3d landscape;
  landscape.col(0) = Eigen::Vector3d(1, 0, 0);
  landscape.col(1) = Eigen::Vector3d(0, 0, -1);
  landscape.col(2) = Eigen::Vector3d(0, 1, 0);
  const vg_pose level = pose(landscape);
  EXPECT_EQ(vg_upright_rotation(&level), 0);
  // Held in portrait (ARCore's sensor image on its side): the image's right
  // (camera x) points down, so up is toward its left edge: turn 90 clockwise.
  Eigen::Matrix3d portrait;
  portrait.col(0) = Eigen::Vector3d(0, 0, -1);
  portrait.col(1) = Eigen::Vector3d(-1, 0, 0);
  portrait.col(2) = Eigen::Vector3d(0, 1, 0);
  const vg_pose upright = pose(portrait);
  EXPECT_EQ(vg_upright_rotation(&upright), 90);
  EXPECT_EQ(vg_upright_rotation(nullptr), 0);
}

// A long raised bed, 3 x 1.5 m and 0.6 m high: enough standing over the
// ground to register against (the small bed() is too little), and a camera
// walking round it 3 m away.
vg::test::Scene long_bed() {
  vg::test::Scene scene;
  scene.box = vg::test::Box{{-1.0, -0.75, 0.0}, {2.0, 0.75, 0.6}};
  return scene;
}

std::vector<Eigen::Isometry3d> walk_round_long_bed(int n) {
  std::vector<Eigen::Isometry3d> poses;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * 3.14159265358979323846 * i / n;
    const Eigen::Vector3d eye(0.5 + 3.0 * std::cos(a), 3.0 * std::sin(a), 1.6);
    poses.push_back(
        vg::test::look_at(eye, Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::UnitZ()));
  }
  return poses;
}

TEST(CApi, RelocalizesALiveWalkAndPlacesItsSession) {
  // A site of one walk round the long bed.
  TempDir dir("vg_c_api_reloc");
  const auto session = dir.path() / "walk.vgcap.mcap";
  const int frames = 36;
  const auto poses = walk_round_long_bed(frames);
  {
    vg_session_info info{};
    info.producer = "vg_core tests";
    info.platform = "synthetic";
    info.session_type = VG_SESSION_GROUND_FILL;
    info.tracking_frame = "first-session";
    vg_recorder* recorder = nullptr;
    ASSERT_EQ(vg_recorder_open(utf8(session).c_str(), &info, &recorder), VG_OK) << vg_last_error();
    const vg_intrinsics k = to_c(vg::test::test_intrinsics());
    ASSERT_EQ(vg_recorder_write_calibration(recorder, 0, "rgb", &k), VG_OK);
    for (int i = 0; i < frames; ++i) {
      const std::int64_t t = (i + 1) * kSecond;
      const vg_pose pose = to_c(poses[static_cast<std::size_t>(i)]);
      ASSERT_EQ(vg_recorder_write_pose(recorder, t, &pose), VG_OK);
      const vg::DepthFrame rendered =
          vg::test::render_depth(long_bed(), poses[static_cast<std::size_t>(i)]);
      const vg_depth_frame frame = depth_frame(t, rendered);
      ASSERT_EQ(vg_recorder_write_depth(recorder, "rgb", &frame), VG_OK);
    }
    ASSERT_EQ(vg_recorder_close(recorder), VG_OK) << vg_last_error();
    vg_recorder_free(recorder);
  }
  const std::string package = utf8(dir.path() / "walk");
  const char* replay_settings[] = {"--set", "pipeline=voxels,surface,ground,terrain"};
  ASSERT_EQ(vg_replay(utf8(session).c_str(), package.c_str(), replay_settings, 2, nullptr, nullptr,
                      nullptr),
            VG_OK)
      << vg_last_error();
  const std::string site = utf8(dir.path() / "site");
  const char* packages[] = {package.c_str()};
  ASSERT_EQ(vg_site_add(site.c_str(), packages, 1, 0, nullptr, 0, nullptr, nullptr, nullptr),
            VG_OK)
      << vg_last_error();
  ASSERT_EQ(vg_site_make_ground(site.c_str(), nullptr, 0, nullptr, nullptr), VG_OK)
      << vg_last_error();

  // The same walk in a new AR session, whose world sits turned 30 degrees and
  // shifted in the site: site_from_world.
  const double yaw = 30.0 * 3.14159265358979323846 / 180.0;
  Eigen::Isometry3d site_from_world = Eigen::Isometry3d::Identity();
  site_from_world.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  site_from_world.translation() = Eigen::Vector3d(2.0, -1.0, 0.0);
  vg_map_builder_config config;
  ASSERT_EQ(vg_map_builder_config_defaults(&config), VG_OK);
  vg_map_builder* builder = nullptr;
  ASSERT_EQ(vg_map_builder_new(&config, &builder), VG_OK) << vg_last_error();
  for (int i = 0; i < frames; ++i) {
    const std::int64_t t = (i + 1) * kSecond;
    const vg_pose pose = to_c(site_from_world.inverse() * poses[static_cast<std::size_t>(i)]);
    ASSERT_EQ(vg_map_builder_add_pose(builder, t, &pose), VG_OK);
    const vg::DepthFrame rendered =
        vg::test::render_depth(long_bed(), poses[static_cast<std::size_t>(i)]);
    const vg_depth_frame frame = depth_frame(t, rendered);
    ASSERT_EQ(vg_map_builder_add_depth(builder, "rgb", &frame), VG_OK);
  }
  ASSERT_EQ(vg_map_builder_flush(builder), VG_OK);

  vg_relocalizer* relocalizer = nullptr;
  EXPECT_EQ(vg_relocalizer_open(utf8(dir.path() / "empty").c_str(), &relocalizer),
            VG_ERROR_FAILED);
  ASSERT_EQ(vg_relocalizer_open(site.c_str(), &relocalizer), VG_OK) << vg_last_error();
  // The bed alone is symmetric (turned 180 degrees it fits as well): a
  // compass heading within 10 degrees settles it.
  ASSERT_EQ(vg_relocalizer_set_heading(relocalizer, yaw + 0.1, 10.0 * 3.14159265358979323846 / 180.0),
            VG_OK);
  EXPECT_EQ(vg_relocalizer_set_heading(relocalizer, 0.0, 0.0), VG_ERROR_INVALID_ARGUMENT);
  vg_relocalization_state state{};
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &state), VG_OK) << vg_last_error();
  EXPECT_EQ(state.placed, 0);  // One try isn't enough.
  EXPECT_EQ(state.tries, 1);
  EXPECT_GT(state.walked_m, 5.0);
  ASSERT_EQ(state.has_candidate, 1);
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &state), VG_OK) << vg_last_error();
  ASSERT_EQ(state.placed, 1) << "inliers " << state.inliers_30cm << ", rival " << state.rival_ratio
                             << ", overlap " << state.overlap << ", candidate " << state.candidate.yaw
                             << " " << state.candidate.x << " " << state.candidate.y;
  EXPECT_NEAR(state.placement.yaw, yaw, 3.0 * 3.14159265358979323846 / 180.0);
  EXPECT_NEAR(state.placement.x, 2.0, 0.15);
  EXPECT_NEAR(state.placement.y, -1.0, 0.15);

  // "Not right": dropped, and the same placement isn't made clear again.
  ASSERT_EQ(vg_relocalizer_reject(relocalizer), VG_OK);
  vg_relocalization_state after{};
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &after), VG_OK);
  EXPECT_EQ(after.placed, 0);
  EXPECT_EQ(after.has_candidate, 1);  // Still the best fit, just not clear.

  // The candidate over the camera, then the user accepts it: the session's
  // overlay and live guidance open, placed there.
  vg_site_overlay* overlay = nullptr;
  ASSERT_EQ(vg_site_overlay_open_placed(site.c_str(), &state.placement, &overlay), VG_OK)
      << vg_last_error();
  vg_site_overlay_free(overlay);
  EXPECT_EQ(vg_site_overlay_open(site.c_str(), "new-session", &overlay), VG_ERROR_FAILED);
  ASSERT_EQ(vg_site_place_tracking_frame(site.c_str(), "new-session", &state.placement), VG_OK)
      << vg_last_error();
  ASSERT_EQ(vg_site_overlay_open(site.c_str(), "new-session", &overlay), VG_OK) << vg_last_error();
  const vg_overlay_cell* cells = nullptr;
  std::size_t cell_count = 0;
  ASSERT_EQ(vg_site_overlay_cells(overlay, &cells, &cell_count, nullptr, nullptr), VG_OK);
  ASSERT_GT(cell_count, 0u);
  // A cell of the site lands, in the new session's world, where the
  // placement says: back in the site through site_from_world.
  const Eigen::Vector3d in_site =
      site_from_world * Eigen::Vector3d(cells[0].x, cells[0].y, cells[0].z);
  EXPECT_LT(std::abs(in_site.z()), 0.5);
  vg_site_overlay_free(overlay);
  vg_live_guidance* live = nullptr;
  ASSERT_EQ(vg_live_guidance_open(site.c_str(), "new-session", &live), VG_OK) << vg_last_error();
  vg_live_guidance_free(live);
  EXPECT_EQ(vg_site_place_tracking_frame(site.c_str(), "bad,frame", &state.placement),
            VG_ERROR_INVALID_ARGUMENT);

  vg_relocalizer_free(relocalizer);

  // A kick-starter: the user drags GPS's circle to where they began. The
  // site's walks have no GPS here, so there's no circle to start from.
  ASSERT_EQ(vg_relocalizer_open(site.c_str(), &relocalizer), VG_OK) << vg_last_error();
  double gps_x = 0.0;
  double gps_y = 0.0;
  EXPECT_EQ(vg_relocalizer_site_position_of_gps(relocalizer, 45.0, -75.0, &gps_x, &gps_y),
            VG_ERROR_FAILED);
  ASSERT_EQ(vg_relocalizer_set_heading(relocalizer, yaw + 0.1, 10.0 * 3.14159265358979323846 / 180.0),
            VG_OK);
  const Eigen::Vector3d began_site = poses.front().translation();
  const Eigen::Vector3d began_world = site_from_world.inverse() * began_site;
  EXPECT_EQ(vg_relocalizer_set_position(relocalizer, 0, 0, 0, 0, -1.0), VG_ERROR_INVALID_ARGUMENT);
  // Said 8 m from where they were, with a 3 m circle: the walk fits clearly
  // better outside it, so the try is refused, and says so.
  ASSERT_EQ(vg_relocalizer_set_position(relocalizer, began_site.x() + 8.0, began_site.y(),
                                        began_world.x(), began_world.y(), 3.0),
            VG_OK);
  vg_relocalization_state hinted{};
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &hinted), VG_OK) << vg_last_error();
  EXPECT_EQ(hinted.hint_disagrees, 1) << "outside " << hinted.outside_ratio;
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &hinted), VG_OK);
  EXPECT_EQ(hinted.placed, 0);
  // Moved to within a meter: placed as without it.
  ASSERT_EQ(vg_relocalizer_set_position(relocalizer, began_site.x() + 0.7, began_site.y() - 0.5,
                                        began_world.x(), began_world.y(), 3.0),
            VG_OK);
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &hinted), VG_OK);
  EXPECT_EQ(hinted.hint_disagrees, 0) << "outside " << hinted.outside_ratio;
  ASSERT_EQ(vg_relocalizer_try(relocalizer, builder, &hinted), VG_OK);
  ASSERT_EQ(hinted.placed, 1);
  EXPECT_NEAR(hinted.placement.x, 2.0, 0.15);
  EXPECT_NEAR(hinted.placement.y, -1.0, 0.15);
  vg_relocalizer_free(relocalizer);
  vg_map_builder_free(builder);
}

TEST(CApi, StructuresAreDrawnInTheSessionsWorldWithItsStations) {
  TempDir dir("vg_c_api_structures");
  const auto site = dir.path() / "site";
  const auto layer = site / "layers" / "structures";
  std::filesystem::create_directories(layer);
  std::ofstream(layer / "facades.csv")
      << "id,a_x,a_y,b_x,b_y,length_m,cells,height_m,traced_or_edited_m,depth_m,unknown_m\n"
         "f1,0,5,2,5,2,20,3,1,0,1\n";
  std::ofstream(layer / "stretches.csv")
      << "facade,s_from_m,s_to_m,source,height_m,q25_m,q75_m,hits,walks,depth_height_m,edit\n"
         "f1,0,1,traced,3,2.9,3.1,8,2,0,\n"
         "f1,1,2,unknown,0,0,0,0,0,0,\n";
  std::ofstream(layer / "stations.csv")
      << "station,x,y,heading_deg,distance_m,look_up_deg,expected_m,facade,s_from_m,s_to_m,"
         "reason\n"
         "s1,1.5,1,90,4,32,4,f1,1,2,unknown\n";

  vg_structures* structures = nullptr;
  // Not placed in the site yet: nothing to draw it in.
  EXPECT_EQ(vg_structures_open(utf8(site).c_str(), "run-1", &structures), VG_ERROR_FAILED);
  // Relocalization placed the session: the site is its world turned 90
  // degrees and shifted (2, 1).
  const vg_site_placement placement{3.14159265358979323846 / 2.0, 2.0, 1.0, 0.0};
  ASSERT_EQ(vg_site_place_tracking_frame(utf8(site).c_str(), "run-1", &placement), VG_OK)
      << vg_last_error();
  ASSERT_EQ(vg_structures_open(utf8(site).c_str(), "run-1", &structures), VG_OK) << vg_last_error();

  const vg_structure_stretch* stretches = nullptr;
  std::size_t count = 0;
  ASSERT_EQ(vg_structures_stretches(structures, &stretches, &count), VG_OK);
  ASSERT_EQ(count, 2u);
  EXPECT_EQ(stretches[0].source, VG_STRETCH_TRACED);
  EXPECT_DOUBLE_EQ(stretches[0].height, 3.0);
  EXPECT_EQ(stretches[1].source, VG_STRETCH_UNKNOWN);
  // The site's (0, 5) in the session's world: site = Rz(90) world + (2, 1),
  // so world = Rz(-90) (site - (2, 1)) = (4, 2).
  EXPECT_NEAR(stretches[0].from[0], 4.0, 1e-9);
  EXPECT_NEAR(stretches[0].from[1], 2.0, 1e-9);
  EXPECT_EQ(stretches[0].live_hits, 0);

  const vg_structure_station* stations = nullptr;
  ASSERT_EQ(vg_structures_stations(structures, &stations, &count), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_EQ(stations[0].reason, VG_STATION_UNKNOWN);
  EXPECT_EQ(stations[0].facade, 0);
  // Facing site north (90 degrees) is facing the world's x (0).
  EXPECT_NEAR(stations[0].heading, 0.0, 1e-9);
  EXPECT_NEAR(stations[0].position[0], 0.0, 1e-9);  // Site (1.5, 1) -> world (0, 0.5).
  EXPECT_NEAR(stations[0].position[1], 0.5, 1e-9);

  // A frame without labels traces nothing.
  std::vector<float> depth(4 * 3, 1.0f);
  vg_depth_frame frame{};
  frame.intrinsics = {4, 3, 3.0, 3.0, 2.0, 1.5};
  frame.depth_m = depth.data();
  vg_pose pose{};
  pose.orientation[3] = 1.0;
  ASSERT_EQ(vg_structures_add_depth(structures, &frame, &pose), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_structures_stretches(structures, &stretches, &count), VG_OK);
  EXPECT_EQ(stretches[0].live_hits, 0);
  vg_structures_free(structures);
}

TEST(CApi, CanopyStationFollowsTheSpotsLookingUp) {
  vg_canopy_station* station = nullptr;
  ASSERT_EQ(vg_canopy_station_new(&station), VG_OK) << vg_last_error();
  const vg_canopy_spot* spots = nullptr;
  std::size_t count = 9;
  vg_canopy_station_state state{};
  ASSERT_EQ(vg_canopy_station_spots(station, &spots, &count, &state), VG_OK);
  EXPECT_EQ(count, 0u);
  EXPECT_EQ(state.current, -1);
  EXPECT_EQ(state.done, 0);
  EXPECT_EQ(state.spots_wanted, 3);
  EXPECT_DOUBLE_EQ(state.done_seen, 0.6);
  // Looking straight up (optical z up) at sky, everywhere.
  std::vector<float> depth(8 * 6, 0.0f);
  std::vector<uint8_t> labels(8 * 6, VG_CLASS_SKY);
  vg_depth_frame frame{};
  frame.intrinsics = {8, 6, 3.0, 3.0, 4.0, 3.0};
  frame.depth_m = depth.data();
  frame.labels = labels.data();
  // Unturned, the optical z (forward) is the world's z: straight up.
  vg_pose pose{};
  pose.orientation[3] = 1.0;
  pose.position[0] = 2.0;
  pose.position[2] = 1.5;
  ASSERT_EQ(vg_canopy_station_add_depth(station, &frame, &pose), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_canopy_station_spots(station, &spots, &count, &state), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_EQ(state.current, 0);
  EXPECT_EQ(spots[0].frames, 1);
  EXPECT_DOUBLE_EQ(spots[0].position[0], 2.0);
  EXPECT_DOUBLE_EQ(spots[0].cover, 0.0);
  EXPECT_NEAR(state.min_elevation, 3.14159265358979323846 / 6.0, 1e-12);
  EXPECT_EQ(vg_canopy_station_add_depth(station, nullptr, &pose), VG_ERROR_INVALID_ARGUMENT);
  vg_canopy_station_free(station);
}

TEST(CApi, SkylineStationFollowsTheSpots) {
  vg_skyline_station* station = nullptr;
  ASSERT_EQ(vg_skyline_station_new(&station), VG_OK) << vg_last_error();
  const vg_skyline_spot* spots = nullptr;
  std::size_t count = 9;
  vg_skyline_station_state state{};
  ASSERT_EQ(vg_skyline_station_spots(station, &spots, &count, &state), VG_OK);
  EXPECT_EQ(count, 0u);
  EXPECT_EQ(state.current, -1);
  EXPECT_EQ(state.spots_wanted, 2);
  EXPECT_DOUBLE_EQ(state.done_seen, 0.75);
  EXPECT_DOUBLE_EQ(state.spot_spacing, 3.0);
  // Facing the world's x, level (optical z = x, y = -z): sky over the
  // image's middle row, tree under it.
  std::vector<float> depth(8 * 6, 0.0f);
  std::vector<uint8_t> labels(8 * 6, VG_CLASS_SKY);
  for (int v = 3; v < 6; ++v) {
    for (int u = 0; u < 8; ++u) labels[static_cast<std::size_t>(v * 8 + u)] = VG_CLASS_TREE;
  }
  vg_depth_frame frame{};
  frame.intrinsics = {8, 6, 3.0, 3.0, 4.0, 3.0};
  frame.depth_m = depth.data();
  frame.labels = labels.data();
  // world_from_camera: columns x = (0, -1, 0), y = (0, 0, -1), z = (1, 0, 0);
  // as a quaternion (x, y, z, w) = (-0.5, 0.5, -0.5, 0.5).
  vg_pose pose{};
  pose.orientation[0] = -0.5;
  pose.orientation[1] = 0.5;
  pose.orientation[2] = -0.5;
  pose.orientation[3] = 0.5;
  pose.position[2] = 1.5;
  ASSERT_EQ(vg_skyline_station_add_depth(station, &frame, &pose), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_skyline_station_spots(station, &spots, &count, &state), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_EQ(state.current, 0);
  EXPECT_EQ(spots[0].frames, 1);
  EXPECT_DOUBLE_EQ(spots[0].position[2], 1.5);
  EXPECT_EQ(vg_skyline_station_add_depth(station, nullptr, &pose), VG_ERROR_INVALID_ARGUMENT);
  vg_skyline_station_free(station);
}

TEST(CApi, GuidesAWallWalkAcrossATrackerJump) {
  vg_wall_path_config config{};
  ASSERT_EQ(vg_wall_path_config_defaults(&config), VG_OK);
  EXPECT_DOUBLE_EQ(config.standoff, 2.0);
  EXPECT_DOUBLE_EQ(config.min_top, 1.9);
  EXPECT_EQ(config.undo_jumps, 1);
  vg_wall_path* path = nullptr;
  ASSERT_EQ(vg_wall_path_new(&config, &path), VG_OK) << vg_last_error();
  vg_wall_path_state state{};
  ASSERT_EQ(vg_wall_path_get_state(path, &state), VG_OK);
  EXPECT_EQ(state.cue, VG_WALL_CUE_NO_WALL);

  // A house 10 x 8 m and 3 m tall. Along its south face, 2 m out, facing
  // it, at 1 m/s, 10 frames a second; from 3 s on, the tracker puts
  // everything 5 m east.
  vg::test::Scene house;
  house.box = vg::test::Box{{0.0, 0.0, 0.0}, {10.0, 8.0, 3.0}};
  const Eigen::Vector3d jump(5.0, 0.0, 0.0);
  for (int i = 0; i <= 50; ++i) {
    const double t = 0.1 * i;
    const Eigen::Vector3d eye(1.0 + t, -2.0, 1.4);
    const Eigen::Isometry3d truth =
        vg::test::look_at(eye, eye + Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ());
    const vg::DepthFrame depth = vg::test::render_depth(house, truth);
    const auto labels = vg::test::render_labels(house, truth, VG_CLASS_GROUND, VG_CLASS_STRUCTURE);
    vg_depth_frame frame = depth_frame(std::llround(t * 1e9), depth);
    frame.labels = labels.data();
    Eigen::Isometry3d reported = truth;
    if (i >= 30) reported.translation() += jump;
    const vg_pose pose = to_c(reported);
    ASSERT_EQ(vg_wall_path_add_depth(path, &frame, &pose, &state), VG_OK) << vg_last_error();
  }
  EXPECT_EQ(state.jumps_undone, 1);
  EXPECT_EQ(state.restarts, 0);
  ASSERT_EQ(state.wall, 1);
  EXPECT_NEAR(state.wall_distance, 2.0, 0.3);
  EXPECT_EQ(state.side, 1);
  EXPECT_EQ(state.moving, 1);
  EXPECT_STREQ(vg_wall_cue_name(state.cue), "none");
  EXPECT_NEAR(state.walked, 5.0, 0.3);
  EXPECT_EQ(state.loop_closed, 0);

  // Everything in the tracker's world as it is now: the walker where the
  // tracker says, the walls 5 m east of where they are.
  EXPECT_NEAR(state.position[0], 6.0 + 5.0, 0.05);
  EXPECT_NEAR(state.position[1], -2.0, 0.05);
  EXPECT_NEAR(state.target[1], 0.0, 0.3);
  EXPECT_NEAR(state.target[2], 1.0, 0.1);
  const double* xyz = nullptr;
  std::size_t count = 0;
  ASSERT_EQ(vg_wall_path_points(path, VG_WALL_PATH_WALLS, &xyz, &count), VG_OK);
  ASSERT_GT(count, 10u);
  EXPECT_EQ(count, state.wall_cells);
  for (std::size_t i = 0; i < count; ++i) {
    EXPECT_NEAR(xyz[3 * i + 1], 0.0, 0.3);
    EXPECT_GT(xyz[3 * i], 5.0 - 0.3);
  }
  ASSERT_EQ(vg_wall_path_points(path, VG_WALL_PATH_AHEAD, &xyz, &count), VG_OK);
  ASSERT_EQ(count, state.path_points);
  ASSERT_GT(count, 5u);
  EXPECT_NEAR(xyz[0], state.position[0], 1e-9);
  EXPECT_GT(xyz[3 * (count - 1)], state.position[0] + 2.0);  // Ahead, east.
  EXPECT_NEAR(xyz[3 * (count - 1) + 1], -2.0, 0.3);
  ASSERT_EQ(vg_wall_path_points(path, VG_WALL_PATH_TRAIL, &xyz, &count), VG_OK);
  ASSERT_GT(count, 10u);
  EXPECT_NEAR(xyz[0], 1.0 + 5.0, 0.05);  // The start, moved with the rest.
  ASSERT_EQ(vg_wall_path_points(path, VG_WALL_PATH_PREVIOUS_TRAIL, &xyz, &count), VG_OK);
  EXPECT_EQ(count, 0u);
  EXPECT_EQ(vg_wall_path_points(path, 5, &xyz, &count), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_EQ(vg_wall_path_add_depth(path, nullptr, nullptr, nullptr), VG_ERROR_INVALID_ARGUMENT);
  EXPECT_STREQ(vg_wall_cue_name(VG_WALL_CUE_TOO_CLOSE), "too_close");
  EXPECT_STREQ(vg_wall_cue_name(42), "?");
  vg_wall_path_free(path);

  config.standoff = 0.0;
  EXPECT_EQ(vg_wall_path_new(&config, &path), VG_ERROR_INVALID_ARGUMENT);
}

TEST(CApi, GardenPlacesAndTheirSummaries) {
  TempDir dir("vg_c_api_garden");
  // A sun layer over 0-4 m: 7 h a day all year (the year 365 times that).
  std::filesystem::create_directories(dir.path() / "layers" / "sun");
  const auto write_grid = [&](const std::string& name, double v) {
    std::ofstream out(dir.path() / "layers" / "sun" / name);
    out << "ncols 16\nnrows 16\nxllcorner 0\nyllcorner 0\ncellsize 0.25\nNODATA_value -9999\n";
    for (int y = 0; y < 16; ++y) {
      for (int x = 0; x < 16; ++x) out << v << (x < 15 ? " " : "\n");
    }
  };
  for (int m = 1; m <= 12; ++m) {
    write_grid(std::string("hours_") + (m < 10 ? "0" : "") + std::to_string(m) + ".asc", 7.0);
  }
  write_grid("hours_year.asc", 365.0 * 7.0);

  vg_garden* garden = nullptr;
  ASSERT_EQ(vg_garden_open(utf8(dir.path()).c_str(), &garden), VG_OK) << vg_last_error();
  const vg_garden_place* places = nullptr;
  std::size_t count = 9;
  ASSERT_EQ(vg_garden_places(garden, 0, &places, &count), VG_OK);
  EXPECT_EQ(count, 0u);

  const double bed[] = {1, 1, 3, 1, 3, 2, 1, 2};
  vg_garden_place p{};
  p.name = "Bed 1";
  p.kind = "raised_bed";
  p.outline = bed;
  p.outline_points = 4;
  char id[8] = {};
  ASSERT_EQ(vg_garden_add_place(garden, &p, id, sizeof(id)), VG_OK) << vg_last_error();
  EXPECT_STREQ(id, "p1");
  // A bad kind or outline: refused, nothing saved.
  p.kind = "pond";
  EXPECT_EQ(vg_garden_add_place(garden, &p, nullptr, 0), VG_ERROR_INVALID_ARGUMENT);
  p.kind = nullptr;  // The default kind.
  p.outline_points = 2;
  EXPECT_EQ(vg_garden_add_place(garden, &p, nullptr, 0), VG_ERROR_INVALID_ARGUMENT);

  vg_garden_change c{};
  c.group = "back";
  c.height_change = VG_GARDEN_HEIGHT_SET;
  c.height = 0.3;
  ASSERT_EQ(vg_garden_set_place(garden, "p1", &c), VG_OK) << vg_last_error();
  EXPECT_EQ(vg_garden_set_place(garden, "p7", &c), VG_ERROR_INVALID_ARGUMENT);

  ASSERT_EQ(vg_garden_places(garden, 0, &places, &count), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_STREQ(places[0].id, "p1");
  EXPECT_STREQ(places[0].name, "Bed 1");
  EXPECT_STREQ(places[0].kind, "raised_bed");
  EXPECT_STREQ(places[0].group, "back");
  EXPECT_EQ(places[0].has_height, 1);
  EXPECT_DOUBLE_EQ(places[0].height, 0.3);
  ASSERT_EQ(places[0].outline_points, 4u);
  EXPECT_STREQ(places[0].ended, "");

  vg_garden_summary s{};
  ASSERT_EQ(vg_garden_summarize(garden, "p1", &s), VG_OK) << vg_last_error();
  EXPECT_DOUBLE_EQ(s.area_m2, 2.0);
  EXPECT_EQ(s.status, VG_GARDEN_MAPPED);
  EXPECT_EQ(s.sun_class, VG_SUN_FULL);
  EXPECT_DOUBLE_EQ(s.sun_months[11].p50, 7.0);
  EXPECT_DOUBLE_EQ(s.sun_year.coverage, 1.0);
  EXPECT_EQ(s.sky_view.coverage, 0.0);  // No sky view grid.
  EXPECT_EQ(vg_garden_summarize(garden, "p7", &s), VG_ERROR_INVALID_ARGUMENT);

  ASSERT_EQ(vg_garden_end_place(garden, "p1"), VG_OK);
  ASSERT_EQ(vg_garden_places(garden, 0, &places, &count), VG_OK);
  EXPECT_EQ(count, 0u);
  vg_garden_free(garden);

  // Saved: a new handle reads it back, the ended one with include_ended.
  ASSERT_EQ(vg_garden_open(utf8(dir.path()).c_str(), &garden), VG_OK);
  ASSERT_EQ(vg_garden_places(garden, 1, &places, &count), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_STRNE(places[0].ended, "");
  vg_garden_free(garden);
}

TEST(CApi, ReadsWhereATrackingFrameSitsInTheSite) {
  TempDir dir("vg_c_api_placement");
  const std::string site = utf8(dir.path());
  vg_site_placement out{};
  EXPECT_EQ(vg_site_tracking_frame_placement(site.c_str(), "run-1", &out), VG_ERROR_FAILED);
  const vg_site_placement placed{0.5, 2.0, 1.0, -0.25};
  ASSERT_EQ(vg_site_place_tracking_frame(site.c_str(), "run-1", &placed), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_site_tracking_frame_placement(site.c_str(), "run-1", &out), VG_OK) << vg_last_error();
  EXPECT_NEAR(out.yaw, 0.5, 1e-9);
  EXPECT_NEAR(out.x, 2.0, 1e-9);
  EXPECT_NEAR(out.y, 1.0, 1e-9);
  EXPECT_NEAR(out.z, -0.25, 1e-9);
  EXPECT_EQ(vg_site_tracking_frame_placement(site.c_str(), "run-2", &out), VG_ERROR_FAILED);
}

TEST(CApi, ReadsPlantKnowledge) {
  TempDir dir("vg_c_api_knowledge");
  const auto path = dir.path() / "release.json";
  std::ofstream(path, std::ios::binary) << R"({
 "meta": {"dataset": "vg_data", "dataset_version": "2026.12.0", "schema_version": 1},
 "sources": [{"id": "isu-1", "kind": "extension", "title": "Partial shade",
              "publisher": "ISU Extension", "url": "https://example.org", "accessed": "2026-12-07"}],
 "taxa": [
  {"id": "lactuca-sativa", "scientific_name": "Lactuca sativa",
   "common_names": {"en-US": ["lettuce", "leaf lettuce"]}, "family": "Asteraceae",
   "taxonomy_checked": false,
   "season": {"value": "cool", "sources": ["isu-1"]},
   "frost": {"class": "hardy", "sources": ["isu-1"]},
   "light": {"min_hours": [3, 4], "basis": "crop", "sources": ["isu-1"], "note": "Leafy."},
   "days_to_harvest": {"days": 60, "from": "unspecified", "sources": ["isu-1"]}},
  {"id": "ocimum-basilicum", "scientific_name": "Ocimum basilicum",
   "common_names": {"en-US": ["basil"]}, "family": "Lamiaceae", "taxonomy_checked": false}
 ]})";
  vg_knowledge* k = nullptr;
  ASSERT_EQ(vg_knowledge_open(utf8(path).c_str(), &k), VG_OK) << vg_last_error();
  EXPECT_STREQ(vg_knowledge_version(k), "2026.12.0");
  const vg_taxon* taxa = nullptr;
  std::size_t count = 0;
  ASSERT_EQ(vg_knowledge_taxa(k, &taxa, &count), VG_OK);
  ASSERT_EQ(count, 2u);
  const vg_taxon& lettuce = taxa[0];
  EXPECT_STREQ(lettuce.id, "lactuca-sativa");
  EXPECT_STREQ(lettuce.common_name, "lettuce");
  EXPECT_STREQ(lettuce.common_names, "lettuce; leaf lettuce");
  EXPECT_EQ(lettuce.season, VG_SEASON_COOL);
  EXPECT_EQ(lettuce.frost, VG_FROST_HARDY);
  EXPECT_DOUBLE_EQ(lettuce.light_min_hours.low, 3.0);
  EXPECT_DOUBLE_EQ(lettuce.light_min_hours.high, 4.0);
  EXPECT_TRUE(std::isnan(lettuce.light_ideal_hours.low));
  EXPECT_EQ(lettuce.light_basis, VG_LIGHT_CROP);
  EXPECT_STREQ(lettuce.light_note, "Leafy.");
  EXPECT_DOUBLE_EQ(lettuce.days_to_harvest.low, 60.0);
  EXPECT_EQ(lettuce.days_from, VG_DAYS_UNSPECIFIED);
  EXPECT_TRUE(std::isnan(lettuce.spacing_in_row.low));
  EXPECT_STREQ(lettuce.sources, "isu-1");
  // Basil: no facts but its names, so nothing known.
  EXPECT_EQ(taxa[1].season, VG_SEASON_UNKNOWN);
  EXPECT_EQ(taxa[1].light_basis, VG_LIGHT_UNKNOWN);
  EXPECT_TRUE(std::isnan(taxa[1].light_min_hours.low));

  vg_knowledge_source s{};
  ASSERT_EQ(vg_knowledge_get_source(k, "isu-1", &s), VG_OK);
  EXPECT_STREQ(s.publisher, "ISU Extension");
  EXPECT_EQ(vg_knowledge_get_source(k, "nope", &s), VG_ERROR_INVALID_ARGUMENT);
  vg_knowledge_free(k);

  EXPECT_EQ(vg_knowledge_open(utf8(dir.path() / "missing.json").c_str(), &k), VG_ERROR_FAILED);
}

TEST(CApi, LandmarksOfASite) {
  TempDir dir("vg_c_api_landmarks");
  const auto site = dir.path() / "site";
  std::filesystem::create_directories(site);
  // No landmarks yet: an empty list, and no finder.
  vg_landmark_list* list = nullptr;
  const vg_landmark_info* items = nullptr;
  std::size_t count = 7;
  ASSERT_EQ(vg_site_landmarks(utf8(site).c_str(), &list, &items, &count), VG_OK) << vg_last_error();
  EXPECT_EQ(count, 0u);
  vg_landmark_list_free(list);
  vg_landmark_finder* finder = nullptr;
  EXPECT_EQ(vg_landmark_finder_open(utf8(site).c_str(), &finder), VG_ERROR_FAILED);

  // A landmark of an AR session the site doesn't place yet, then does.
  vg::Landmark l;
  l.id = "lm-1";
  l.name = "Shed door";
  l.tracking_frame = "frame-1";
  l.quality = 0.8;
  vg::LandmarkKeyframe k;
  k.id = "kf000";
  k.image_width = 640;
  k.image_height = 480;
  k.points = {{10.0f, 20.0f}};
  k.world = {{1.0f, 2.0f, 3.0f}};
  k.labels = {VG_CLASS_STRUCTURE};
  k.descriptors.assign(vg::kDescriptorSize, 0.125f);
  k.jpeg = {0xFF, 0xD8, 0xFF, 0xD9};
  l.keyframes = {k};
  std::filesystem::create_directories(site / "landmarks");
  vg::save_landmark(site / "landmarks", l);
  ASSERT_EQ(vg_site_landmarks(utf8(site).c_str(), &list, &items, &count), VG_OK);
  ASSERT_EQ(count, 1u);
  EXPECT_STREQ(items[0].id, "lm-1");
  EXPECT_STREQ(items[0].name, "Shed door");
  EXPECT_EQ(items[0].placed, 0);
  EXPECT_EQ(items[0].points, 1);
  EXPECT_NE(std::string(items[0].image_path).find("kf000.jpg"), std::string::npos);
  vg_landmark_list_free(list);
  EXPECT_EQ(vg_landmark_finder_open(utf8(site).c_str(), &finder), VG_ERROR_FAILED);

  const vg_site_placement p{0.5, 1.0, 2.0, 0.0};
  ASSERT_EQ(vg_site_place_tracking_frame(utf8(site).c_str(), "frame-1", &p), VG_OK);
  ASSERT_EQ(vg_site_landmarks(utf8(site).c_str(), &list, &items, &count), VG_OK);
  EXPECT_EQ(items[0].placed, 1);
  vg_landmark_list_free(list);
  ASSERT_EQ(vg_landmark_finder_open(utf8(site).c_str(), &finder), VG_OK) << vg_last_error();
  // Nothing clear to accept yet.
  EXPECT_EQ(vg_landmark_finder_accept(finder, utf8(site).c_str(), "frame-2", nullptr),
            VG_ERROR_FAILED);
  EXPECT_EQ(vg_landmark_finder_reject(finder), VG_OK);
  // GPS fixes are taken (the veto waits for a heading sure enough).
  vg_gps_fix gps{};
  gps.timestamp_ns = 1'000'000'000;
  gps.latitude = 40.5;
  gps.longitude = -79.8;
  EXPECT_EQ(vg_landmark_finder_add_gps(finder, &gps), VG_OK);
  EXPECT_EQ(vg_landmark_finder_add_gps(finder, nullptr), VG_ERROR_INVALID_ARGUMENT);
  vg_landmark_finder_free(finder);

  EXPECT_EQ(vg_site_remove_landmark(utf8(site).c_str(), "lm-1"), VG_OK);
  ASSERT_EQ(vg_site_landmarks(utf8(site).c_str(), &list, &items, &count), VG_OK);
  EXPECT_EQ(count, 0u);
  vg_landmark_list_free(list);

  // A model that isn't there.
  vg_landmark_extractor* extractor = nullptr;
  EXPECT_EQ(vg_landmark_extractor_open(utf8(dir.path() / "missing.onnx").c_str(), 0, &extractor),
            VG_ERROR_FAILED);
  vg_landmark_capture* capture = nullptr;
  ASSERT_EQ(vg_landmark_capture_new(&capture), VG_OK);
  EXPECT_EQ(vg_landmark_capture_add(capture, nullptr, nullptr, nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  vg_landmark_capture_free(capture);
}

TEST(CApi, PlacesAWalkOnASeededSitesPublicLayers) {
  TempDir dir("vg_c_api_place_public");
  // A seeded site: flat ground and a 10 x 8 m house.
  const double lat0 = 40.5, lon0 = -79.8;
  const double m_lat = 111053.0, m_lon = 84795.0;
  {
    std::ofstream lidar(dir.path() / "lidar.csv");
    lidar << "latitude,longitude,z,class,return,returns\n";
    lidar.precision(12);
    for (double y = -15; y < 15; y += 0.5) {
      for (double x = -15; x < 15; x += 0.5) {
        const bool roof = x > -5 && x < 5 && y > -12 && y < -4;
        lidar << lat0 + y / m_lat << ',' << lon0 + x / m_lon << ',' << (roof ? 305.0 : 300.0) << ','
              << (roof ? 1 : 2) << ",1,1\n";
      }
    }
    std::ofstream fp(dir.path() / "fp.geojson");
    fp.precision(12);
    fp << R"({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"BUILD_ID": 7}, "geometry": {"type": "Polygon", "coordinates": [[)";
    const double ring[][2] = {{-5, -12}, {5, -12}, {5, -4}, {-5, -4}, {-5, -12}};
    for (int i = 0; i < 5; ++i) {
      fp << (i ? "," : "") << "[" << lon0 + ring[i][0] / m_lon << "," << lat0 + ring[i][1] / m_lat
         << "]";
    }
    fp << "]]}}]}";
  }
  const std::string site = utf8(dir.path() / "site");
  const char* flags[] = {"--half-size", "15"};
  ASSERT_EQ(vg_site_seed(site.c_str(), lat0, lon0, utf8(dir.path() / "lidar.csv").c_str(),
                         utf8(dir.path() / "fp.geojson").c_str(), flags, 2, nullptr, nullptr),
            VG_OK)
      << vg_last_error();
  const char* voxels_only[] = {"--set", "pipeline=voxels"};
  for (const char* name : {"plain", "labeled"}) {
    const auto session = dir.path() / (std::string(name) + ".vgcap.mcap");
    record_walk(session, 24, std::string(name) == "labeled");
    ASSERT_EQ(vg_replay(utf8(session).c_str(), utf8(dir.path() / name).c_str(), voxels_only, 2,
                        nullptr, nullptr, nullptr),
              VG_OK)
        << vg_last_error();
  }
  const std::string plain = utf8(dir.path() / "plain");
  const std::string labeled = utf8(dir.path() / "labeled");

  vg_public_placement out{};
  EXPECT_EQ(vg_site_place_public(site.c_str(), labeled.c_str(), 0, nullptr, nullptr, nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  // Not a seeded site.
  EXPECT_EQ(vg_site_place_public(utf8(dir.path() / "nowhere").c_str(), labeled.c_str(), 0, &out,
                                 nullptr, nullptr),
            VG_ERROR_FAILED);
  // A map without labels has no walls or ground to fit.
  EXPECT_EQ(vg_site_place_public(site.c_str(), plain.c_str(), 0, &out, nullptr, nullptr),
            VG_ERROR_FAILED);
  EXPECT_NE(std::string(vg_last_error()).find("labels"), std::string::npos) << vg_last_error();
  // Labeled, but no GPS to start from: answered, not placed, nothing kept.
  ASSERT_EQ(vg_site_place_public(site.c_str(), labeled.c_str(), 1, &out, nullptr, nullptr), VG_OK)
      << vg_last_error();
  EXPECT_EQ(out.placed, 0);
  EXPECT_NE(std::string(out.problem).find("GPS"), std::string::npos) << out.problem;
  vg_site_placement kept{};
  EXPECT_EQ(vg_site_tracking_frame_placement(site.c_str(), "c-api-test-frame", &kept),
            VG_ERROR_FAILED);
}

TEST(CApi, SeedsASiteFromPublicDataAndReadsItBack) {
  TempDir dir("vg_c_api_seed");
  // Flat ground at 300 m, a flat-roofed 10 x 8 m building 5 m tall south of
  // the anchor, and a 9 m tree to the north-east.
  const double lat0 = 40.5, lon0 = -79.8;
  const double m_lat = 111053.0, m_lon = 84795.0;  // About, at 40.5 degrees.
  std::ofstream lidar(dir.path() / "lidar.csv");
  lidar << "latitude,longitude,z,class,return,returns\n";
  lidar.precision(12);
  auto put = [&](double x, double y, double z, int cls) {
    lidar << lat0 + y / m_lat << ',' << lon0 + x / m_lon << ',' << z << ',' << cls << ",1,1\n";
  };
  for (double y = -20; y < 20; y += 0.5) {
    for (double x = -20; x < 20; x += 0.5) {
      if (x > -5 && x < 5 && y > -12 && y < -4) {
        put(x + 0.25, y + 0.25, 305.0, 1);
      } else {
        put(x, y, 300.0, 2);
      }
    }
  }
  for (double r = 0.0; r <= 2.5; r += 0.5) {
    for (int k = 0; k < 12; ++k) {
      const double a = 2 * 3.14159265358979 * k / 12;
      put(10 + r * std::cos(a), 8 + r * std::sin(a), 309.0 - r, 1);
    }
  }
  lidar.close();
  {
    std::ofstream fp(dir.path() / "fp.geojson");
    fp.precision(12);
    fp << R"({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"BUILD_ID": 7}, "geometry": {"type": "Polygon", "coordinates": [[)";
    const double ring[][2] = {{-5, -12}, {5, -12}, {5, -4}, {-5, -4}, {-5, -12}};
    for (int i = 0; i < 5; ++i) {
      fp << (i ? "," : "") << "[" << lon0 + ring[i][0] / m_lon << "," << lat0 + ring[i][1] / m_lat
         << "]";
    }
    fp << "]]}}]}";
  }
  const auto site = dir.path() / "site";
  const char* flags[] = {"--lidar-captured", "2019", "--half-size", "20", "--sample-radius", "15"};
  ASSERT_EQ(vg_site_seed(utf8(site).c_str(), lat0, lon0, utf8(dir.path() / "lidar.csv").c_str(),
                         utf8(dir.path() / "fp.geojson").c_str(), flags, 6, nullptr, nullptr),
            VG_OK)
      << vg_last_error();
  const char* bad[] = {"--colour", "blue"};
  EXPECT_EQ(vg_site_seed(utf8(dir.path() / "other").c_str(), lat0, lon0,
                         utf8(dir.path() / "lidar.csv").c_str(), nullptr, bad, 2, nullptr, nullptr),
            VG_ERROR_CONFIG);

  vg_public_layers* layers = nullptr;
  ASSERT_EQ(vg_public_layers_open(utf8(site).c_str(), &layers), VG_OK) << vg_last_error();
  vg_public_info info{};
  ASSERT_EQ(vg_public_layers_get_info(layers, &info), VG_OK);
  EXPECT_DOUBLE_EQ(info.latitude, lat0);
  EXPECT_NEAR(info.ground_height, 300.0, 0.01);
  EXPECT_EQ(info.dataset_count, 2u);
  EXPECT_EQ(info.building_count, 1u);
  EXPECT_EQ(info.has_house, 1);

  const vg_public_dataset* sets = nullptr;
  size_t n = 0;
  ASSERT_EQ(vg_public_layers_datasets(layers, &sets, &n), VG_OK);
  ASSERT_EQ(n, 2u);
  EXPECT_STREQ(sets[0].role, "lidar");
  EXPECT_STREQ(sets[0].captured, "2019");
  EXPECT_STREQ(sets[1].licence, "CC BY 4.0");

  const vg_public_building* b = nullptr;
  ASSERT_EQ(vg_public_layers_buildings(layers, &b, &n), VG_OK);
  ASSERT_EQ(n, 1u);
  EXPECT_STREQ(b[0].id, "7");
  EXPECT_EQ(b[0].outline_count, 4u);
  EXPECT_NEAR(b[0].ridge, 5.0, 0.2);  // A flat roof: one plane.
  EXPECT_NEAR(b[0].area, 80.0, 1.5);

  const vg_public_tree* trees = nullptr;
  ASSERT_EQ(vg_public_layers_trees(layers, &trees, &n), VG_OK);
  ASSERT_GE(n, 1u);
  EXPECT_NEAR(trees[0].height, 9.0, 0.5);
  EXPECT_EQ(trees[0].has_colour, 0);  // Seeded without an image.

  vg_grid* grid = nullptr;
  ASSERT_EQ(vg_public_layers_grid(layers, VG_PUBLIC_GRID_GROUND_SOURCE, &grid), VG_OK);
  float lo = 0, hi = 0;
  size_t cells = 0;
  ASSERT_EQ(vg_grid_range(grid, &lo, &hi, &cells), VG_OK);
  EXPECT_EQ(lo, VG_PROVENANCE_PUBLIC);
  EXPECT_EQ(hi, VG_PROVENANCE_PUBLIC_INFERRED);  // Under the building: filled.
  vg_grid_free(grid);
  EXPECT_EQ(vg_public_layers_grid(layers, 99, &grid), VG_ERROR_INVALID_ARGUMENT);
  vg_public_imagery imagery{};
  ASSERT_EQ(vg_public_layers_imagery(layers, &imagery), VG_OK);
  EXPECT_STREQ(imagery.file, "");  // Seeded without one.
  EXPECT_STREQ(imagery.lidar_crowns, "");
  EXPECT_STREQ(imagery.lidar_bare, "");
  vg_public_layers_free(layers);

  // Taking objects out: the list kept, the sun made again; back in with none.
  const char* gone[] = {"tree/1"};
  ASSERT_EQ(vg_site_remove_objects(utf8(site).c_str(), gone, 1, nullptr, nullptr), VG_OK)
      << vg_last_error();
  auto read = [](const std::filesystem::path& f) {
    std::ifstream in(f);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
  };
  EXPECT_NE(read(site / "layers" / "objects" / "removed.json").find("\"tree/1\""),
            std::string::npos);
  const std::string sun_text = read(site / "layers" / "sun" / "layer.json");
  EXPECT_NE(sun_text.find("\"objects_removed\": 1"), std::string::npos);
  EXPECT_NE(sun_text.find("\"sample_radius_m\": 15"), std::string::npos);
  EXPECT_EQ(vg_site_remove_objects(utf8(site).c_str(), nullptr, 0, nullptr, nullptr), VG_OK)
      << vg_last_error();
  EXPECT_EQ(vg_site_remove_objects(utf8(dir.path() / "not_seeded").c_str(), nullptr, 0, nullptr,
                                   nullptr),
            VG_ERROR_FAILED);

  // With a boundary drawn over an image: the site's boundary, the image kept.
  std::ofstream(dir.path() / "naip.jpg", std::ios::binary) << "jpeg bytes";
  const std::string corners =
      std::to_string(lat0 - 10 / m_lat) + "," + std::to_string(lon0 - 10 / m_lon) + ";" +
      std::to_string(lat0 - 10 / m_lat) + "," + std::to_string(lon0 + 10 / m_lon) + ";" +
      std::to_string(lat0 + 10 / m_lat) + "," + std::to_string(lon0);
  const std::string bounds =
      std::to_string(lat0 - 15 / m_lat) + "," + std::to_string(lon0 - 15 / m_lon) + "," +
      std::to_string(lat0 + 15 / m_lat) + "," + std::to_string(lon0 + 15 / m_lon);
  const std::string image = utf8(dir.path() / "naip.jpg");
  const char* drawn[] = {"--half-size",        "20",          "--boundary",       corners.c_str(),
                         "--imagery",          image.c_str(), "--imagery-bounds", bounds.c_str(),
                         "--imagery-captured", "2022"};
  const auto drawn_site = dir.path() / "drawn";
  ASSERT_EQ(
      vg_site_seed(utf8(drawn_site).c_str(), lat0, lon0, utf8(dir.path() / "lidar.csv").c_str(),
                   nullptr, drawn, 10, nullptr, nullptr),
      VG_OK)
      << vg_last_error();
  ASSERT_EQ(vg_public_layers_open(utf8(drawn_site).c_str(), &layers), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_public_layers_imagery(layers, &imagery), VG_OK);
  EXPECT_NE(std::string(imagery.file).find("imagery.jpg"), std::string::npos);
  EXPECT_NEAR(imagery.x0, -15.0, 0.2);
  EXPECT_NEAR(imagery.y1, 15.0, 0.2);
  // The lidar's views of the image's bounds, beside it.
  EXPECT_TRUE(std::filesystem::is_regular_file(std::filesystem::u8path(imagery.lidar_crowns))) << imagery.lidar_crowns;
  EXPECT_TRUE(std::filesystem::is_regular_file(std::filesystem::u8path(imagery.lidar_bare))) << imagery.lidar_bare;
  ASSERT_EQ(vg_public_layers_datasets(layers, &sets, &n), VG_OK);
  ASSERT_EQ(n, 2u);
  EXPECT_STREQ(sets[1].role, "imagery");
  vg_public_layers_free(layers);
  vg_site_layers* site_layers = nullptr;
  ASSERT_EQ(vg_site_layers_open(utf8(drawn_site).c_str(), &site_layers), VG_OK) << vg_last_error();
  const vg_boundary_vertex* vertices = nullptr;
  ASSERT_EQ(vg_site_layers_boundary(site_layers, &vertices, &n), VG_OK);
  EXPECT_EQ(n, 3u);
  EXPECT_EQ(vertices[0].edge, VG_EDGE_EDITED);
  vg_site_layers_free(site_layers);
  // No infrared: no paved ground.
  ASSERT_EQ(vg_public_layers_open(utf8(drawn_site).c_str(), &layers), VG_OK) << vg_last_error();
  EXPECT_EQ(vg_public_layers_grid(layers, VG_PUBLIC_GRID_PAVED, &grid), VG_ERROR_FAILED);
  vg_public_layers_free(layers);

  // With the image's infrared: the paved ground. Over the image's 30 m: lawn,
  // the building's roof grey, and a 4 m driveway east of it.
  {
    std::vector<std::uint8_t> ir(120 * 120 * 3);
    for (int v = 0; v < 120; ++v) {
      for (int u = 0; u < 120; ++u) {
        const double x = -15 + (u + 0.5) * 0.25, y = 15 - (v + 0.5) * 0.25;
        std::uint8_t px[3] = {200, 60, 90};  // NIR, red, green: lawn.
        if (x > -5 && x < 5 && y > -12 && y < -4) {
          px[0] = px[1] = px[2] = 120;
        } else if (x > 7 && x < 11 && y > -14 && y < -2) {
          px[0] = 170;
          px[1] = px[2] = 165;
        }
        for (int k = 0; k < 3; ++k) ir[(static_cast<std::size_t>(v) * 120 + u) * 3 + k] = px[k];
      }
    }
    const auto png = vg::io::encode_png(ir.data(), 120, 120, 3);
    ASSERT_FALSE(png.empty());
    std::ofstream(dir.path() / "naip_ir.png", std::ios::binary)
        .write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    // The colour image: lawn, and the tree at (10, 8) pink, in bloom.
    std::vector<std::uint8_t> rgb(120 * 120 * 3);
    for (int v = 0; v < 120; ++v) {
      for (int u = 0; u < 120; ++u) {
        const double x = -15 + (u + 0.5) * 0.25, y = 15 - (v + 0.5) * 0.25;
        const bool pink = std::hypot(x - 10, y - 8) < 2.5;
        const std::uint8_t px[3] = {static_cast<std::uint8_t>(pink ? 192 : 90),
                                    static_cast<std::uint8_t>(pink ? 152 : 130),
                                    static_cast<std::uint8_t>(pink ? 159 : 60)};
        for (int k = 0; k < 3; ++k) rgb[(static_cast<std::size_t>(v) * 120 + u) * 3 + k] = px[k];
      }
    }
    const auto colour_png = vg::io::encode_png(rgb.data(), 120, 120, 3);
    ASSERT_FALSE(colour_png.empty());
    std::ofstream(dir.path() / "naip_rgb.png", std::ios::binary)
        .write(reinterpret_cast<const char*>(colour_png.data()),
               static_cast<std::streamsize>(colour_png.size()));
  }
  const std::string infrared = utf8(dir.path() / "naip_ir.png");
  const std::string colour_image = utf8(dir.path() / "naip_rgb.png");
  const char* with_ir[] = {"--half-size", "20",          "--imagery",          colour_image.c_str(),
                           "--imagery-bounds", bounds.c_str(), "--infrared", infrared.c_str(),
                           "--infrared-captured", "2022"};
  const auto paved_site = dir.path() / "paved";
  ASSERT_EQ(vg_site_seed(utf8(paved_site).c_str(), lat0, lon0,
                         utf8(dir.path() / "lidar.csv").c_str(),
                         utf8(dir.path() / "fp.geojson").c_str(), with_ir, 10, nullptr, nullptr),
            VG_OK)
      << vg_last_error();
  ASSERT_EQ(vg_public_layers_open(utf8(paved_site).c_str(), &layers), VG_OK) << vg_last_error();
  ASSERT_EQ(vg_public_layers_datasets(layers, &sets, &n), VG_OK);
  ASSERT_EQ(n, 4u);
  EXPECT_STREQ(sets[3].role, "infrared");
  EXPECT_STREQ(sets[3].captured, "2022");
  ASSERT_EQ(vg_public_layers_grid(layers, VG_PUBLIC_GRID_PAVED, &grid), VG_OK) << vg_last_error();
  vg_grid_info gi{};
  ASSERT_EQ(vg_grid_get_info(grid, &gi), VG_OK);
  EXPECT_DOUBLE_EQ(gi.cell_size, 0.5);
  auto paved_at = [&](double x, double y) {
    const int ix = static_cast<int>(std::floor((x - gi.origin_x) / gi.cell_size));
    const int iy = static_cast<int>(std::floor((y - gi.origin_y) / gi.cell_size));
    return vg_grid_values(grid)[static_cast<std::size_t>(iy) * gi.width + ix];
  };
  EXPECT_EQ(paved_at(9, -8), 1.0f);   // The driveway.
  EXPECT_EQ(paved_at(0, -8), 0.0f);   // The roof.
  EXPECT_EQ(paved_at(-10, 5), 0.0f);  // Lawn.
  EXPECT_TRUE(std::isnan(paved_at(-18, 18)));  // Off the image.
  vg_grid_free(grid);
  // The tree's colour in the image: pink, not one of the greens.
  ASSERT_EQ(vg_public_layers_trees(layers, &trees, &n), VG_OK);
  ASSERT_GE(n, 1u);
  EXPECT_EQ(trees[0].has_colour, 1);
  EXPECT_NEAR(trees[0].red, 192 / 255.0, 0.02);
  EXPECT_NEAR(trees[0].green, 152 / 255.0, 0.02);
  EXPECT_EQ(trees[0].distinct_colour, 1);
  // The world to show in 3D, the pink tree in its colour; no ground past the
  // site without --world-lidar.
  {
    std::ifstream in(paved_site / "layers" / "public" / "world.json");
    std::stringstream text;
    text << in.rdbuf();
    const auto world = vg::JsonValue::parse(text.str());
    EXPECT_EQ(world.find("world"), nullptr);
    ASSERT_NE(world.find("trees"), nullptr);
    EXPECT_NE(world.find("trees")->as_array()[0].find("colour"), nullptr);
    EXPECT_FALSE(world.find("buildings")->as_array().empty());
  }
  vg_public_layers_free(layers);
  EXPECT_TRUE(std::filesystem::is_regular_file(paved_site / "layers" / "public" / "paved.json"));
  const char* ir_alone[] = {"--infrared", infrared.c_str()};
  EXPECT_EQ(vg_site_seed(utf8(dir.path() / "refused").c_str(), lat0, lon0,
                         utf8(dir.path() / "lidar.csv").c_str(), nullptr, ir_alone, 2, nullptr,
                         nullptr),
            VG_ERROR_CONFIG);
  // The views on their own, before a seed, as the app draws over them.
  const auto views = dir.path() / "views";
  EXPECT_EQ(vg_public_views(utf8(dir.path() / "lidar.csv").c_str(), nullptr, lat0 - 1e-4,
                            lon0 - 1e-4, lat0 + 1e-4, lon0 + 1e-4, utf8(views).c_str(), nullptr,
                            nullptr),
            VG_OK)
      << vg_last_error();
  EXPECT_GT(std::filesystem::file_size(views / "lidar_crowns.png"), 100u);
  EXPECT_GT(std::filesystem::file_size(views / "lidar_bare.png"), 100u);
  EXPECT_EQ(vg_public_views(utf8(dir.path() / "lidar.csv").c_str(), nullptr, lat0 + 1e-4,
                            lon0 - 1e-4, lat0 - 1e-4, lon0 + 1e-4, utf8(views).c_str(), nullptr,
                            nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  EXPECT_EQ(vg_public_views(nullptr, nullptr, lat0 - 1e-4, lon0 - 1e-4, lat0 + 1e-4, lon0 + 1e-4,
                            utf8(views).c_str(), nullptr, nullptr),
            VG_ERROR_INVALID_ARGUMENT);
  EXPECT_EQ(vg_public_views(utf8(dir.path() / "missing.csv").c_str(), nullptr, lat0 - 1e-4,
                            lon0 - 1e-4, lat0 + 1e-4, lon0 + 1e-4, utf8(views).c_str(), nullptr,
                            nullptr),
            VG_ERROR_FAILED);

  const char* crossing[] = {"--boundary",
                            "40.5,-79.8;40.5001,-79.8;40.5,-79.7999;40.5001,-79.7999"};
  EXPECT_EQ(
      vg_site_seed(utf8(dir.path() / "bow").c_str(), lat0, lon0,
                   utf8(dir.path() / "lidar.csv").c_str(), nullptr, crossing, 2, nullptr, nullptr),
      VG_ERROR_FAILED);
  // The flags: latitude,longitude pairs; an image needs its bounds, and is a PNG or JPEG.
  const std::string lidar_csv = utf8(dir.path() / "lidar.csv");
  const std::string gif = utf8(dir.path() / "x.gif");
  const std::vector<std::vector<const char*>> refused = {
      {"--boundary", "40.5,-79.8;40.5"},
      {"--boundary", "north,south;1,2;3,4"},
      {"--imagery", image.c_str()},
      {"--imagery-bounds", "1,2,3"},
  };
  for (const auto& f : refused) {
    EXPECT_EQ(vg_site_seed(utf8(dir.path() / "refused").c_str(), lat0, lon0, lidar_csv.c_str(),
                           nullptr, f.data(), f.size(), nullptr, nullptr),
              VG_ERROR_CONFIG)
        << f[0] << " " << f[1];
  }
  const char* not_an_image[] = {"--imagery", gif.c_str(), "--imagery-bounds", bounds.c_str()};
  EXPECT_EQ(vg_site_seed(utf8(dir.path() / "refused").c_str(), lat0, lon0, lidar_csv.c_str(),
                         nullptr, not_an_image, 4, nullptr, nullptr),
            VG_ERROR_FAILED);

  // The sun landed where a walked site's does, with the leaf-off range beside it.
  for (const char* f : {"hours_06.asc", "hours_year.asc", "hours_year_leaf_off.asc", "sky_view.asc"}) {
    ASSERT_EQ(vg_grid_load(utf8(site / "layers" / "sun" / f).c_str(), &grid), VG_OK) << f;
    vg_grid_free(grid);
  }
  EXPECT_EQ(vg_public_layers_open(utf8(dir.path()).c_str(), &layers), VG_ERROR_FAILED);
}
