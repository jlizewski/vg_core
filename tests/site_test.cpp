#include "vg_core/site.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

#include "test_scene.hpp"
#include "vg_core/height_map_io.hpp"
#include "vg_core/map_package.hpp"
#include "vg_core/public_data.hpp"
#include "vg_core/semantics.hpp"
#include "vg_core/site_layers.hpp"

namespace {

namespace fs = std::filesystem;

// A site in a fresh temporary directory, and a small package (a raised bed)
// to add to it, twice over (as two walks).
class SiteTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // One directory per test: ctest runs them in parallel.
    root_ = fs::temp_directory_path() /
            ("vg_site_test_" +
             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(root_);
    vg::test::Scene scene;
    scene.box = vg::test::Box{{0.2, -0.3, 0.0}, {0.9, 0.5, 0.4}};
    vg::TsdfConfig config;
    config.max_depth = 2.5;
    config.voxel_size = 0.0762;
    config.truncation_distance = 3 * config.voxel_size;
    vg::TsdfVolume volume(config);
    for (const Eigen::Vector3d& eye :
         {Eigen::Vector3d(0.5, 0.1, 1.5), Eigen::Vector3d(-0.7, 0.5, 1.2),
          Eigen::Vector3d(1.7, -0.5, 1.2)}) {
      const auto pose = vg::test::look_at(eye, {0.5, 0.0, 0.0}, Eigen::Vector3d::UnitZ());
      volume.integrate(vg::test::render_depth(scene, pose), pose);
    }
    for (const char* name : {"recording-20261009-175006", "recording-20261016-115329"}) {
      vg::MapMetadata metadata;
      metadata.session = std::string(name) + ".vgcap.mcap";
      metadata.cell_size = 0.1524;
      const fs::path dir = root_ / "walks" / name;
      vg::create_map_package(dir, volume, metadata, vg::StageSettings(), log_);
      vg::MapPackage package(dir, log_);
      package.make_surface();
      package.make_ground();
      package.make_terrain();
    }
  }

  void TearDown() override { fs::remove_all(root_); }

  fs::path root_;
  std::ostringstream log_;
};

TEST(SiteRecordedTimeTest, FindsTheStampInARecordingsName) {
  EXPECT_EQ(vg::recorded_time("recording-20261016-115329.vgcap.mcap"), "20261016-115329");
  EXPECT_FALSE(vg::recorded_time("garden.mcap").has_value());
}

TEST_F(SiteTest, AddsVisitsOldestFirstAndMakesCurrentMaps) {
  const fs::path site_dir = root_ / "site";
  {
    vg::Site site(site_dir);
    // The later walk first: it sets the site frame.
    EXPECT_TRUE(site.add(root_ / "walks" / "recording-20261016-115329", {}, log_).accepted);
    // One small bed matches itself turned by 90 degrees too: forced in.
    site.add(root_ / "walks" / "recording-20261009-175006", {}, log_, true);
    EXPECT_THROW(site.add(root_ / "walks" / "recording-20261009-175006", {}, log_, true),
                 std::runtime_error);
    site.make_maps(log_);
  }
  EXPECT_GT(fs::file_size(site_dir / vg::site_file::kCurrent / vg::site_file::kModel), 1000u);
  vg::Site site(site_dir);  // Read back from site.csv.
  ASSERT_EQ(site.visits().size(), 2u);
  EXPECT_EQ(site.visits()[0].recorded, "20261009-175006");
  EXPECT_EQ(site.visits()[1].recorded, "20261016-115329");
  EXPECT_TRUE(site.visits()[0].fit.has_value());
  EXPECT_FALSE(site.visits()[1].fit.has_value());
  EXPECT_DOUBLE_EQ(site.visits()[1].site_from_map.yaw, 0.0);
  EXPECT_TRUE(fs::exists(site.package_dir(site.visits()[0]) / vg::package_file::kMap));

  for (const char* file : {"surface.asc", "ground.asc", "terrain.asc", "features.asc",
                           vg::site_file::kVisit, vg::site_file::kChanges}) {
    EXPECT_TRUE(fs::is_regular_file(site_dir / vg::site_file::kCurrent / file)) << file;
  }
  // Cells come from the latest visit that saw them: mostly the 16th's.
  const auto visit = vg::load_height_map(site_dir / vg::site_file::kCurrent / vg::site_file::kVisit);
  int latest = 0;
  int earlier = 0;
  for (const float v : visit.heights) {
    latest += v == 2.0f ? 1 : 0;
    earlier += v == 1.0f ? 1 : 0;
  }
  EXPECT_GT(latest, earlier);
}

std::string read_all(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

TEST_F(SiteTest, MakesTheGroundLayerFromEveryVisit) {
  const fs::path site_dir = root_ / "site";
  vg::Site site(site_dir);
  site.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  site.add(root_ / "walks" / "recording-20261016-115329", {}, log_, true);

  const vg::GroundLayer layer = site.make_ground_layer(log_);
  const fs::path dir = site_dir / vg::ground_layer_file::kDir;
  for (const char* name :
       {vg::ground_layer_file::kEvidence, vg::ground_layer_file::kHeights,
        vg::ground_layer_file::kState, vg::ground_layer_file::kProvenance,
        vg::ground_layer_file::kObservations, vg::ground_layer_file::kSource,
        vg::ground_layer_file::kSpread,
        vg::ground_layer_file::kInfo}) {
    EXPECT_TRUE(fs::is_regular_file(dir / name)) << name;
  }
  std::size_t measured = 0;
  for (const vg::GroundState s : layer.state) {
    measured += s == vg::GroundState::Measured ? 1 : 0;
  }
  EXPECT_GT(measured, 0u);
  EXPECT_NE(read_all(dir / vg::ground_layer_file::kEvidence).find("recording-20261016-115329"),
            std::string::npos);

  // The same inputs give the same files.
  const std::string heights = read_all(dir / vg::ground_layer_file::kHeights);
  const std::string state = read_all(dir / vg::ground_layer_file::kState);
  const std::string info = read_all(dir / vg::ground_layer_file::kInfo);
  site.make_ground_layer(log_);
  EXPECT_EQ(read_all(dir / vg::ground_layer_file::kHeights), heights);
  EXPECT_EQ(read_all(dir / vg::ground_layer_file::kState), state);
  EXPECT_EQ(read_all(dir / vg::ground_layer_file::kInfo), info);

  // An edit is picked up from edits.csv: the bed marked as standing on the
  // ground, which then runs on beneath it.
  vg::GroundEdit bed;
  bed.id = "bed";
  bed.time = "2026-11-16T12:00:00Z";
  bed.kind = vg::GroundEdit::Kind::NotGround;
  bed.polygon = {{0.2, -0.3}, {0.9, -0.3}, {0.9, 0.5}, {0.2, 0.5}};
  vg::save_ground_edits({bed}, dir / vg::ground_layer_file::kEdits);
  const vg::GroundLayer edited = site.make_ground_layer(log_);
  EXPECT_NE(read_all(dir / vg::ground_layer_file::kInfo).find("\"edits\": [\"bed\"]"),
            std::string::npos);
  std::size_t covered = 0;
  for (std::size_t i = 0; i < edited.state.size(); ++i) {
    if (edited.state[i] == vg::GroundState::Covered) {
      ++covered;
      EXPECT_EQ(edited.provenance[i], vg::Provenance::Edited);
      EXPECT_FALSE(std::isnan(edited.heights.heights[i]));
    }
  }
  EXPECT_GT(covered, 10u);  // 0.7 x 0.8 m at 0.15 m cells: about 20.
}

TEST_F(SiteTest, MakesTheFeatureLayerFromEveryVisit) {
  // Both walks saw the same bed: one block, seen twice, in the same place.
  // It's 0.4 m tall: the element band is lowered to it.
  for (const char* name : {"recording-20261009-175006", "recording-20261016-115329"}) {
    vg::MapPackage package(root_ / "walks" / name, log_);
    vg::GroundOptions options;
    options.config.element_band_low = 0.15;
    options.config.element_band_high = 0.35;
    package.make_ground(options);
  }
  const fs::path site_dir = root_ / "site";
  vg::Site site(site_dir);
  site.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  site.add(root_ / "walks" / "recording-20261016-115329", {}, log_, true);
  const vg::FeatureLayer layer = site.make_feature_layer(log_);
  // The bed's walls, as fused from a few views (one piece or a few): each
  // seen by both walks, in the same place, within the bed.
  ASSERT_FALSE(layer.elements.empty()) << log_.str();
  for (const vg::SiteFeature& e : layer.elements) {
    EXPECT_EQ(e.seen, 2) << e.id;
    EXPECT_FALSE(e.retired) << e.id;
    EXPECT_NEAR(e.spread, 0.0, 1e-9) << e.id;
    EXPECT_GT(e.feature.center.x(), 0.1);  // The scene's bed: 0.2-0.9 by -0.3-0.5 m.
    EXPECT_LT(e.feature.center.x(), 1.0);
    EXPECT_GT(e.feature.center.y(), -0.4);
    EXPECT_LT(e.feature.center.y(), 0.6);
    EXPECT_NEAR(e.feature.height, 0.4, 0.1);
  }
  EXPECT_EQ(layer.sightings.size(), 2 * layer.elements.size());
  const fs::path dir = site_dir / vg::feature_layer_file::kDir;
  EXPECT_NE(read_all(dir / vg::feature_layer_file::kElements).find(layer.elements[0].id + ","),
            std::string::npos);
  EXPECT_TRUE(fs::is_regular_file(dir / vg::feature_layer_file::kObservations));
}

TEST_F(SiteTest, PlacesAWalkFromTheSameTrackingSessionInItsFrame) {
  // Both walks recorded in one tracking session: the second is placed as the
  // first, with no search (searching, the bed matches itself turned too).
  for (const char* name : {"recording-20261009-175006", "recording-20261016-115329"}) {
    const fs::path manifest = root_ / "walks" / name / vg::package_file::kManifest;
    std::string text = read_all(manifest);
    const std::string empty = "\"tracking_frame\": \"\"";
    ASSERT_NE(text.find(empty), std::string::npos) << text;
    text.replace(text.find(empty), empty.size(), "\"tracking_frame\": \"run-1\"");
    std::ofstream(manifest, std::ios::binary) << text;
  }
  vg::Site site(root_ / "site");
  site.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  const vg::RegistrationResult second =
      site.add(root_ / "walks" / "recording-20261016-115329", {}, log_);
  ASSERT_TRUE(second.accepted) << log_.str();
  EXPECT_NE(log_.str().find("same tracking session"), std::string::npos) << log_.str();
  ASSERT_EQ(site.visits().size(), 2u);
  EXPECT_DOUBLE_EQ(site.visits()[1].site_from_map.yaw, 0.0);
  EXPECT_EQ(site.visits()[1].site_from_map.translation, Eigen::Vector3d::Zero());
  // (The test bed is too small to judge a fit: placed on the session alone.)

  // Switched off, it's searched for as before.
  vg::Site other(root_ / "other");
  other.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  vg::RegistrationConfig config;
  config.use_tracking_frame = false;
  std::ostringstream log;
  other.add(root_ / "walks" / "recording-20261016-115329", config, log, true);
  EXPECT_EQ(log.str().find("same tracking session"), std::string::npos);
}

TEST_F(SiteTest, AWalkOfARelocalizedSessionStartsWhereRelocalizationPlacedIt) {
  const fs::path manifest =
      root_ / "walks" / "recording-20261016-115329" / vg::package_file::kManifest;
  std::string text = read_all(manifest);
  const std::string empty = "\"tracking_frame\": \"\"";
  ASSERT_NE(text.find(empty), std::string::npos) << text;
  text.replace(text.find(empty), empty.size(), "\"tracking_frame\": \"run-2\"");
  std::ofstream(manifest, std::ios::binary) << text;
  vg::Site site(root_ / "site");
  site.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  vg::MapTransform placed;
  placed.translation = Eigen::Vector3d(0.05, -0.02, 0.0);
  site.place_tracking_frame("run-2", placed);
  const vg::RegistrationResult second =
      site.add(root_ / "walks" / "recording-20261016-115329", {}, log_);
  ASSERT_TRUE(second.accepted) << log_.str();
  EXPECT_NE(log_.str().find("refined from where relocalization placed it"), std::string::npos)
      << log_.str();
  // (The test bed is too small to judge a fit: placed where relocalization
  // said, unrefined.)
  ASSERT_EQ(site.visits().size(), 2u);
  EXPECT_LT((site.visits()[1].site_from_map.translation - placed.translation).norm(), 1e-9);
}

TEST_F(SiteTest, ASeededSitesFirstWalkGoesWhereItsSessionWasPlaced) {
  const fs::path walk = root_ / "walks" / "recording-20261016-115329";
  const fs::path manifest = walk / vg::package_file::kManifest;
  std::string text = read_all(manifest);
  const std::string empty = "\"tracking_frame\": \"\"";
  ASSERT_NE(text.find(empty), std::string::npos) << text;
  text.replace(text.find(empty), empty.size(), "\"tracking_frame\": \"run-1\"");
  std::ofstream(manifest, std::ios::binary) << text;
  const fs::path site_dir = root_ / "site";
  vg::SiteAnchor anchor;
  anchor.latitude = 40.0;
  anchor.longitude = -80.0;
  vg::save_site_anchor(site_dir, anchor);
  vg::Site site(site_dir);
  // Not placed yet: nothing to register against.
  try {
    site.add(walk, {}, log_);
    FAIL() << "added an unplaced walk to a seeded site";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("vg_site place"), std::string::npos) << e.what();
  }
  vg::MapTransform placed;
  placed.yaw = 0.4;
  placed.translation = Eigen::Vector3d(3.0, -2.0, 1.1);
  site.place_tracking_frame("run-1", placed);
  ASSERT_TRUE(site.add(walk, {}, log_).accepted) << log_.str();
  ASSERT_EQ(site.visits().size(), 1u);
  EXPECT_NEAR(site.visits()[0].site_from_map.yaw, 0.4, 1e-6);
  EXPECT_LT((site.visits()[0].site_from_map.translation - placed.translation).norm(), 1e-12);
  // Kept in site.csv.
  EXPECT_LT((vg::Site(site_dir).visits()[0].site_from_map.translation - placed.translation).norm(),
            1e-6);
}

TEST_F(SiteTest, MakesTheBoundaryFromABoundaryWalk) {
  // The first walk, marked a boundary walk, walked a 2 m square round the bed
  // (and 0.5 m past its start).
  const fs::path walk = root_ / "walks" / "recording-20261009-175006";
  {
    const fs::path manifest = walk / vg::package_file::kManifest;
    std::string text = read_all(manifest);
    const std::string empty = "\"session_type\": \"\"";
    ASSERT_NE(text.find(empty), std::string::npos);
    text.replace(text.find(empty), empty.size(), "\"session_type\": \"boundary_walk\"");
    std::ofstream(manifest, std::ios::binary) << text;
    std::ofstream path(walk / vg::package_file::kTrajectory);
    path << "t,x,y,z\n";
    const std::vector<Eigen::Vector2d> corners = {
        {-0.45, -0.9}, {1.55, -0.9}, {1.55, 1.1}, {-0.45, 1.1}, {-0.45, -0.9}, {0.05, -0.9}};
    double t = 0.0;
    for (std::size_t c = 1; c < corners.size(); ++c) {
      for (int s = 0; s < 20; ++s) {
        const Eigen::Vector2d p = corners[c - 1] + (corners[c] - corners[c - 1]) * (s / 20.0);
        path << (t += 0.1) << ',' << p.x() << ',' << p.y() << ",1.5\n";
      }
    }
  }
  vg::Site site(root_ / "site");
  site.add(walk, {}, log_);
  vg::BoundaryConfig config;
  config.min_away = 1.0;
  config.close_distance = 0.5;
  const vg::GroundLayer layer = site.make_ground_layer(log_, {}, config);
  ASSERT_FALSE(layer.boundary.empty()) << log_.str();
  const fs::path dir = root_ / "site" / vg::boundary_layer_file::kDir;
  EXPECT_TRUE(fs::is_regular_file(dir / vg::boundary_layer_file::kBoundary));
  EXPECT_NE(read_all(dir / vg::boundary_layer_file::kWalks).find("recording-20261009-175006,1,"),
            std::string::npos);
  EXPECT_NE(log_.str().find("(the site's boundary)"), std::string::npos) << log_.str();
  // Inside it the ground is as it was; beyond it, Outside.
  std::size_t inside = 0;
  for (std::size_t i = 0; i < layer.state.size(); ++i) {
    inside += layer.state[i] != vg::GroundState::Outside ? 1 : 0;
  }
  EXPECT_GT(inside, 0u);
  const double cell = layer.heights.cell_size;
  EXPECT_LT(static_cast<double>(inside) * cell * cell, 7.0);  // Within ~2.5 x 2.5 m.

  // Read back as the apps see it.
  const vg::SiteLayers read = vg::load_site_layers(root_ / "site");
  EXPECT_TRUE(read.has_ground);
  EXPECT_TRUE(read.has_guidance);
  ASSERT_EQ(read.boundary.size(), layer.boundary.size());
  for (std::size_t i = 0; i < read.boundary.size(); ++i) {
    EXPECT_NEAR((read.boundary[i].position - layer.boundary[i]).norm(), 0.0, 1e-6) << i;
  }
}

TEST(SiteLayersTest, ASiteWithNoLayersHasNone) {
  const vg::SiteLayers none = vg::load_site_layers(fs::temp_directory_path() / "vg_no_such_site");
  EXPECT_FALSE(none.has_ground);
  EXPECT_FALSE(none.has_guidance);
  EXPECT_TRUE(none.boundary.empty() && none.features.empty() && none.edits.empty());
  EXPECT_TRUE(none.guidance.targets.empty());
}

TEST_F(SiteTest, EditsSurviveAddingAWalkAndLaterWalksAreReviewed) {
  // A not-ground edit made between the two walks (2026-10-09 and -16).
  vg::Site site(root_ / "site");
  site.add(root_ / "walks" / "recording-20261009-175006", {}, log_);
  vg::GroundEdit shed;
  shed.id = "edit-1";
  shed.time = "2026-10-12T10:00:00Z";
  shed.kind = vg::GroundEdit::Kind::NotGround;
  shed.polygon = {{-0.5, -0.5}, {0.0, -0.5}, {0.0, 0.0}, {-0.5, 0.0}};
  const fs::path edits = root_ / "site" / vg::ground_layer_file::kDir / vg::ground_layer_file::kEdits;
  fs::create_directories(edits.parent_path());
  vg::save_ground_edits({shed}, edits);
  const vg::GroundLayer one = site.make_ground_layer(log_);
  ASSERT_EQ(one.reviews.size(), 1u);
  EXPECT_GT(one.reviews[0].cells, 0u);
  EXPECT_EQ(one.reviews[0].disagreeing, 0u);  // The walk is from before the edit.

  // A later walk measures ground there: the edit stands, flagged.
  site.add(root_ / "walks" / "recording-20261016-115329", {}, log_, true);
  const vg::GroundLayer two = site.make_ground_layer(log_);
  ASSERT_EQ(two.reviews.size(), 1u);
  EXPECT_GT(two.reviews[0].disagreeing, 0u);
  ASSERT_EQ(two.reviews[0].walks.size(), 1u);
  EXPECT_EQ(two.reviews[0].walks[0], "recording-20261016-115329");
  std::size_t edited = 0;
  for (std::size_t i = 0; i < two.state.size(); ++i) {
    if (two.provenance[i] == vg::Provenance::Edited) {
      ++edited;
      EXPECT_EQ(two.state[i], vg::GroundState::Covered);
    }
  }
  EXPECT_GT(edited, 0u);
  EXPECT_NE(log_.str().find("the edit stands"), std::string::npos);
  EXPECT_NE(read_all(root_ / "site" / vg::ground_layer_file::kDir / vg::ground_layer_file::kEditReviews)
                .find("edit-1,not_ground,"),
            std::string::npos);

  // Read back as the apps see it: the edit, its review, the features.
  const vg::FeatureLayer features = site.make_feature_layer(log_);
  const vg::SiteLayers read = vg::load_site_layers(root_ / "site");
  ASSERT_EQ(read.edits.size(), 1u);
  EXPECT_EQ(read.edits[0].id, "edit-1");
  EXPECT_EQ(read.edits[0].kind, vg::GroundEdit::Kind::NotGround);
  ASSERT_EQ(read.reviews.size(), 1u);
  EXPECT_EQ(read.reviews[0].cells, two.reviews[0].cells);
  EXPECT_EQ(read.reviews[0].disagreeing, two.reviews[0].disagreeing);
  EXPECT_EQ(read.reviews[0].walks, two.reviews[0].walks);
  ASSERT_EQ(read.features.size(), features.elements.size());
  for (std::size_t i = 0; i < read.features.size(); ++i) {
    const vg::SiteFeature& a = read.features[i];
    const vg::SiteFeature& b = features.elements[i];
    EXPECT_EQ(a.id, b.id);
    EXPECT_EQ(a.feature.kind, b.feature.kind);
    EXPECT_NEAR((a.feature.center - b.feature.center).norm(), 0.0, 1e-6);
    EXPECT_NEAR(a.feature.axis, b.feature.axis, 1e-6);
    EXPECT_EQ(a.seen, b.seen);
    EXPECT_EQ(a.retired, b.retired);
  }
  EXPECT_TRUE(read.has_guidance);
  for (const vg::GuidanceTarget& t : read.guidance.targets) {
    EXPECT_GT(t.area, 0.0);
    EXPECT_GT(t.order, 0);
  }
}

TEST(SiteModelTest, ColorsTheSurfaceAndHangsTheCanopyOverTheTerrain) {
  const fs::path root = fs::temp_directory_path() / "vg_site_model_test";
  fs::remove_all(root);
  fs::create_directories(root / vg::site_file::kCurrent);
  const auto grid = [](float value, double origin_x) {
    vg::HeightMap map;
    map.origin = {origin_x, 0.0};
    map.cell_size = 0.5;
    map.width = 2;
    map.height = 2;
    map.heights.assign(4, value);
    return map;
  };
  const fs::path current = root / vg::site_file::kCurrent;
  vg::save_height_map(grid(-1.5f, 0.0), current / vg::package_file::kSurface);
  vg::save_height_map(grid(-1.7f, 0.0), current / vg::package_file::kTerrain);
  vg::save_height_map(grid(static_cast<float>(vg::SemanticClass::Plant), 0.0),
                      current / vg::package_file::kSemantic);
  // The canopy's grid is shifted half a cell: still sampled at its centers.
  vg::save_height_map(grid(3.0f, 0.25), current / vg::package_file::kCanopy);
  vg::save_height_map(grid(30.0f, 0.25), current / vg::package_file::kCanopyTop);

  const std::vector<vg::MeshPart> parts = vg::Site(root).model();
  ASSERT_EQ(parts.size(), 2u);
  EXPECT_EQ(parts[0].name, "surface");
  EXPECT_EQ(parts[0].mesh.triangles(), 2u);
  const auto plant = vg::semantic_class_color(vg::SemanticClass::Plant);
  EXPECT_EQ(parts[0].mesh.colors[0][1], plant[1]);
  EXPECT_FLOAT_EQ(parts[0].mesh.positions[0].z(), -1.5f);

  // Underside 3 m over the terrain, where the terrain covers it (the shifted
  // canopy's second column is beyond it).
  EXPECT_EQ(parts[1].name, "canopy");
  EXPECT_LT(parts[1].opacity, 1.0f);
  ASSERT_EQ(parts[1].mesh.positions.size(), 2u);
  for (const Eigen::Vector3f& p : parts[1].mesh.positions) {
    EXPECT_FLOAT_EQ(p.z(), 1.3f);
  }
  fs::remove_all(root);
}

TEST(SiteModelTest, ShowsTheGroundLayerWhatStandsOnItAndTheBoundary) {
  const fs::path root = fs::temp_directory_path() / "vg_site_model_layer_test";
  fs::remove_all(root);
  const fs::path current = root / vg::site_file::kCurrent;
  const fs::path layer = root / vg::ground_layer_file::kDir;
  fs::create_directories(current);
  fs::create_directories(layer);
  fs::create_directories(root / vg::boundary_layer_file::kDir);
  // A 4 x 4 m site of 0.5 m cells: flat ground at 1 m, a 1 m box standing
  // in cells (2-3, 2-3), an unknown hole at (6, 6).
  const auto grid = [](float value) {
    vg::HeightMap m;
    m.cell_size = 0.5;
    m.width = m.height = 8;
    m.heights.assign(64, value);
    return m;
  };
  vg::HeightMap ground = grid(1.0f);
  vg::HeightMap state = grid(static_cast<float>(vg::GroundState::Measured));
  vg::HeightMap surface = grid(1.0f);
  vg::HeightMap semantic = grid(static_cast<float>(vg::SemanticClass::Ground));
  for (int y = 2; y <= 3; ++y) {
    for (int x = 2; x <= 3; ++x) {
      surface.heights[static_cast<std::size_t>(y * 8 + x)] = 2.0f;
      semantic.heights[static_cast<std::size_t>(y * 8 + x)] =
          static_cast<float>(vg::SemanticClass::Structure);
      state.heights[static_cast<std::size_t>(y * 8 + x)] = static_cast<float>(vg::GroundState::Covered);
    }
  }
  ground.heights[6 * 8 + 6] = std::numeric_limits<float>::quiet_NaN();
  state.heights[6 * 8 + 6] = static_cast<float>(vg::GroundState::Unknown);
  vg::save_height_map(ground, layer / vg::ground_layer_file::kHeights);
  vg::save_height_map(state, layer / vg::ground_layer_file::kState);
  vg::save_height_map(surface, current / vg::package_file::kSurface);
  vg::save_height_map(semantic, current / vg::package_file::kSemantic);
  {
    std::ofstream b(root / vg::boundary_layer_file::kDir / vg::boundary_layer_file::kBoundary);
    b << "x,y,edge,push_m\n0.1,0.1,structure,1\n3.9,0.1,structure,1\n3.9,3.9,assumed,1\n0.1,3.9,"
         "edited,0\n";
  }
  // A facade along y = 3 with a traced stretch 2.5 m tall, one from depth
  // (1 m) and one unknown (not drawn).
  fs::create_directories(root / vg::structure_layer_file::kDir);
  {
    std::ofstream f(root / vg::structure_layer_file::kDir / vg::structure_layer_file::kFacades);
    f << "id,a_x,a_y,b_x,b_y,length_m,cells,height_m,traced_or_edited_m,depth_m,unknown_m\n"
         "f1,0.5,3,2,3,1.5,10,2.5,0.5,0.5,0.5\n";
    std::ofstream s(root / vg::structure_layer_file::kDir / vg::structure_layer_file::kStretches);
    s << "facade,s_from_m,s_to_m,source,height_m,q25_m,q75_m,hits,walks,depth_height_m,edit\n"
         "f1,0,0.5,traced,2.5,2.4,2.6,9,2,1,\n"
         "f1,0.5,1,depth,1,0,0,0,0,1,\n"
         "f1,1,1.5,unknown,0,0,0,0,0,0,\n";
  }

  const std::vector<vg::MeshPart> parts = vg::Site(root).model();
  ASSERT_EQ(parts.size(), 5u);
  EXPECT_EQ(parts[4].name, "structures");
  // Two walls, standing on the ground (1 m): 2.5 m and 1 m tall.
  const vg::Mesh& w = parts[4].mesh;
  ASSERT_EQ(w.positions.size(), 8u);
  float tallest = 0.0f;
  for (const Eigen::Vector3f& p : w.positions) {
    EXPECT_NEAR(p.y(), 3.0f, 1e-4);
    EXPECT_GE(p.z(), 1.0f - 1e-4f);
    tallest = std::max(tallest, p.z());
  }
  EXPECT_NEAR(tallest, 3.5f, 1e-4);
  EXPECT_EQ(parts[0].name, "ground");
  EXPECT_EQ(parts[1].name, "objects");
  EXPECT_EQ(parts[2].name, "canopy");
  EXPECT_EQ(parts[3].name, "boundary");

  // The ground: every cell, flat at 1 m (the hole too, shown yellow).
  const vg::Mesh& g = parts[0].mesh;
  ASSERT_EQ(g.positions.size(), 64u);
  bool yellow = false;
  for (std::size_t i = 0; i < g.positions.size(); ++i) {
    EXPECT_NEAR(g.positions[i].z(), 1.0f, 1e-4);
    yellow = yellow || (g.colors[i][0] == 250 && g.colors[i][1] == 220);
  }
  EXPECT_TRUE(yellow);

  // What stands on it: the box's top at 2 m, with sides down to 1 m.
  const vg::Mesh& o = parts[1].mesh;
  EXPECT_FALSE(o.empty());
  std::size_t top = 0;
  for (const Eigen::Vector3f& p : o.positions) {
    top += p.z() > 1.5f ? 1 : 0;
    EXPECT_GT(p.x(), 0.5f);  // Nothing far from the box.
    EXPECT_LT(p.x(), 2.5f);
  }
  EXPECT_EQ(top, 4u);

  // The boundary: one kerb face per edge.
  EXPECT_EQ(parts[3].mesh.triangles(), 8u);
  fs::remove_all(root);
}

TEST(SiteGps, PlacesAGpsPositionThroughTheWalksGps) {
  // Two walks: one with a loose heading, one with a sure one, turned 90
  // degrees in the site. A point 10 m north of the sure walk's origin lands
  // through that walk: with heading -90 deg (enu = Rz(heading) world) its
  // world's +x points south, so north is world -x, then turned into the site.
  std::vector<vg::SiteVisit> visits(2);
  visits[1].site_from_map.yaw = 3.14159265358979323846 / 2.0;
  visits[1].site_from_map.translation = Eigen::Vector3d(5.0, 1.0, 0.0);
  std::vector<std::optional<vg::GeoReference>> geo(2);
  geo[0] = vg::GeoReference{};
  geo[0]->latitude = 45.0;
  geo[0]->heading_sigma = 1.0;
  geo[1] = vg::GeoReference{};
  geo[1]->latitude = 45.0;
  geo[1]->longitude = -75.0;
  geo[1]->heading = -3.14159265358979323846 / 2.0;
  geo[1]->heading_sigma = 0.05;
  const double north = 10.0 / 111'320.0;
  const auto p = vg::site_position_of_gps(visits, geo, 45.0 + north, -75.0);
  ASSERT_TRUE(p.has_value());
  // World (-10, 0), turned 90 degrees: (0, -10), shifted.
  EXPECT_NEAR(p->x(), 5.0, 0.01);
  EXPECT_NEAR(p->y(), -9.0, 0.01);
  EXPECT_FALSE(vg::site_position_of_gps(visits, {std::nullopt, std::nullopt}, 45.0, -75.0));
}

}  // namespace
