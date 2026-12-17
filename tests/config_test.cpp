#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "vg_core/boundary.hpp"
#include "vg_core/config/jobs.hpp"
#include "vg_core/config/mapping_config.hpp"
#include "vg_core/config/params.hpp"
#include "vg_core/ground_layer.hpp"
#include "vg_core/semantics.hpp"

namespace {

using vg::config::ConfigError;
using vg::config::ParamSet;

struct Settings {
  double slope = 1.0;
  float weight = 0.5f;
  int count = 2;
  bool carve = true;
  std::uint8_t confidence = 0;
  std::optional<double> voxel;
  std::vector<std::string> stages = {"a", "b"};
  double turn = 0.0;  // radians
};

ParamSet bind(Settings& s) {
  ParamSet p;
  p.add("stages", s.stages, "Stages to run.");
  p.section("ground", "The ground.");
  p.add("ground.max_slope", s.slope, "Steepest ground.", "--max-slope");
  p.add("ground.count", s.count, "A count.");
  p.section("fusion", "Fusion.");
  p.add("fusion.min_weight", s.weight, "Minimum weight.");
  p.add("fusion.carve", s.carve, "Carve.", "--carve");
  p.add("fusion.min_confidence", s.confidence, "Confidence.");
  p.add("fusion.voxel_size", s.voxel, "Voxel size, or auto.", "--voxel");
  p.add_degrees("fusion.turn", s.turn, "A turn, in degrees.");
  return p;
}

std::string error_of(const std::function<void()>& f) {
  try {
    f();
  } catch (const ConfigError& e) {
    return e.what();
  }
  return "";
}

TEST(Params, LoadsYamlSettings) {
  Settings s;
  ParamSet p = bind(s);
  p.load_yaml(
      "stages: [c, d, e]\n"
      "ground:\n"
      "  max_slope: 0.6\n"
      "fusion:\n"
      "  min_weight: 0.05\n"
      "  carve: no\n"
      "  min_confidence: 128\n"
      "  voxel_size: 0.1\n"
      "  turn: 90\n");
  EXPECT_EQ(s.stages, (std::vector<std::string>{"c", "d", "e"}));
  EXPECT_DOUBLE_EQ(s.slope, 0.6);
  EXPECT_FLOAT_EQ(s.weight, 0.05f);
  EXPECT_FALSE(s.carve);
  EXPECT_EQ(s.confidence, 128);
  ASSERT_TRUE(s.voxel);
  EXPECT_DOUBLE_EQ(*s.voxel, 0.1);
  EXPECT_NEAR(s.turn, 3.14159265358979323846 / 2.0, 1e-12);
  EXPECT_EQ(s.count, 2);  // Untouched.

  p.load_yaml("fusion:\n  voxel_size: auto\n");
  EXPECT_FALSE(s.voxel);
  p.load_yaml("");  // An empty file changes nothing.
  EXPECT_DOUBLE_EQ(s.slope, 0.6);
}

TEST(Params, RejectsUnknownKeysAndBadValues) {
  Settings s;
  ParamSet p = bind(s);
  const auto typo = error_of([&] { p.load_yaml("ground:\n  max_slop: 0.6\n", "my.yaml"); });
  EXPECT_NE(typo.find("my.yaml:2"), std::string::npos) << typo;
  EXPECT_NE(typo.find("did you mean ground.max_slope?"), std::string::npos) << typo;
  // The right key in the wrong section.
  const auto section = error_of([&] { p.load_yaml("fusion:\n  max_slope: 0.6\n"); });
  EXPECT_NE(section.find("did you mean ground.max_slope?"), std::string::npos) << section;
  EXPECT_NE(error_of([&] { p.load_yaml("grund:\n  max_slope: 0.6\n"); }).find("unknown section"),
            std::string::npos);
  EXPECT_NE(error_of([&] { p.load_yaml("ground:\n  max_slope: steep\n"); }).find("not a number"),
            std::string::npos);
  EXPECT_NE(error_of([&] { p.load_yaml("fusion:\n  min_confidence: 300\n"); }).find("range"),
            std::string::npos);
  EXPECT_NE(error_of([&] { p.load_yaml("ground:\n  max_slope: auto\n"); }).find("not a number"),
            std::string::npos);
  EXPECT_NE(error_of([&] { p.load_yaml("ground: [1, 2\n"); }), "");
  EXPECT_DOUBLE_EQ(s.slope, 1.0);
}

TEST(Params, CommandLineAppliesInOrder) {
  const auto dir = std::filesystem::temp_directory_path() / "vg_params_test";
  std::filesystem::create_directories(dir);
  const auto file = dir / "settings.yaml";
  std::ofstream(file) << "ground:\n  max_slope: 0.3\n  count: 7\n";

  Settings s;
  ParamSet p = bind(s);
  p.apply_args({"--max-slope", "0.9", "--config", file.string(), "--set", "ground.count=9",
                "--carve", "0", "--set", "stages=x,y"});
  EXPECT_DOUBLE_EQ(s.slope, 0.3);  // The file came after the flag.
  EXPECT_EQ(s.count, 9);
  EXPECT_FALSE(s.carve);
  EXPECT_EQ(s.stages, (std::vector<std::string>{"x", "y"}));

  EXPECT_NE(error_of([&] { p.apply_args({"--max-slop", "1"}); }).find("unknown option"),
            std::string::npos);
  EXPECT_NE(error_of([&] { p.apply_args({"--set", "ground.max_slope"}); }), "");
  EXPECT_NE(error_of([&] { p.apply_args({"--max-slope"}); }).find("needs a value"),
            std::string::npos);
  std::filesystem::remove_all(dir);
}

TEST(Params, WrittenYamlReadsBackTheSame) {
  Settings a;
  a.slope = 0.123456789;
  a.weight = 0.05f;
  a.voxel = 0.0762;
  a.stages = {"p", "q"};
  a.turn = 0.3;
  std::ostringstream yaml;
  bind(a).write_yaml(yaml, "A header.");
  EXPECT_EQ(yaml.str().rfind("# A header.\n", 0), 0u);
  EXPECT_NE(yaml.str().find("# Steepest ground.\n  max_slope: 0.123456789\n"), std::string::npos)
      << yaml.str();

  Settings b;
  b.voxel.reset();
  ParamSet p = bind(b);
  p.load_yaml(yaml.str());
  EXPECT_DOUBLE_EQ(b.slope, a.slope);
  EXPECT_FLOAT_EQ(b.weight, a.weight);
  EXPECT_EQ(b.voxel, a.voxel);
  EXPECT_EQ(b.stages, a.stages);
  EXPECT_NEAR(b.turn, a.turn, 1e-12);
}

TEST(MappingConfig, CheckedInDefaultsAreCurrent) {
  // config/mapping.yaml is what `vg config defaults` writes; regenerate it
  // after adding or changing a setting.
  vg::config::MappingConfig config;
  std::ostringstream expected;
  vg::config::bind(config).write_yaml(expected, vg::config::kDefaultsHeader);
  std::ifstream in(std::filesystem::path(VG_CORE_SOURCE_DIR) / "config" / "mapping.yaml",
                   std::ios::binary);
  ASSERT_TRUE(in) << "config/mapping.yaml is missing";
  std::string actual{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  actual.erase(std::remove(actual.begin(), actual.end(), '\r'), actual.end());
  EXPECT_EQ(actual, expected.str())
      << "config/mapping.yaml is stale: run `vg config defaults > config/mapping.yaml`";
}

TEST(MappingConfig, WorksOutAutomaticValues) {
  vg::config::MappingConfig config;
  auto build = config.build_options();
  EXPECT_DOUBLE_EQ(build.cell_size, 0.1524);
  EXPECT_DOUBLE_EQ(build.builder.tsdf.voxel_size, 0.0762);
  EXPECT_DOUBLE_EQ(build.builder.tsdf.truncation_distance, 3 * 0.0762);
  EXPECT_TRUE(std::isinf(build.to));
  EXPECT_FALSE(build.min_weight);

  ParamSet p = vg::config::bind(config);
  p.apply_args({"--resolution", "0.2", "--trunc", "0.5", "--to", "30", "--year", "2030"});
  build = config.build_options();
  EXPECT_DOUBLE_EQ(build.builder.tsdf.voxel_size, 0.1);
  EXPECT_DOUBLE_EQ(build.builder.tsdf.truncation_distance, 0.5);
  EXPECT_DOUBLE_EQ(build.to, 30.0);
  EXPECT_EQ(config.sun_options().year, 2030);
}

TEST(MappingConfig, StagesAndBuildSettingsAreKnown) {
  EXPECT_NO_THROW(vg::config::check_stages({"voxels", "ground", "layers"}));
  EXPECT_THROW(vg::config::check_stages({"grond"}), ConfigError);
  EXPECT_TRUE(vg::config::is_build_setting("build.depth.max_depth"));
  EXPECT_TRUE(vg::config::is_build_setting("map.resolution"));
  EXPECT_FALSE(vg::config::is_build_setting("voxels.min_weight"));
  EXPECT_FALSE(vg::config::is_build_setting("ground.max_slope"));
}

TEST(MappingConfig, SemanticClassesByName) {
  vg::config::MappingConfig config;
  EXPECT_NO_THROW(config.validate());
  EXPECT_EQ(config.build_options().builder.tsdf.drop_labels,
            vg::mask_of(vg::SemanticClass::Dynamic) | vg::mask_of(vg::SemanticClass::Sky));

  ParamSet p = vg::config::bind(config);
  p.apply_args({"--set", "build.semantics.drop_classes=[]"});
  EXPECT_EQ(config.build_options().builder.tsdf.drop_labels, 0u);
  p.apply_args({"--set", "build.semantics.drop_classes=peeple"});
  const auto error = error_of([&] { config.validate(); });
  EXPECT_NE(error.find("unknown semantic class peeple"), std::string::npos) << error;
}

TEST(Jobs, AddSiteEditWritesTheLayersEditsAndRemakesThem) {
  namespace fs = std::filesystem;
  const fs::path site = fs::temp_directory_path() / "vg_config_test_site_edit";
  fs::remove_all(site);
  fs::create_directories(site);
  std::ostringstream log;
  const auto ground = site / vg::ground_layer_file::kDir / vg::ground_layer_file::kEdits;
  const auto boundary = site / vg::boundary_layer_file::kDir / vg::boundary_layer_file::kEdits;

  // Areas go to the ground layer, lines to the boundary; ids run across both.
  EXPECT_EQ(vg::config::add_site_edit(site, "not_ground", "0 0;1 0;1 1", "leaf pile", log),
            "edit-1");
  EXPECT_EQ(vg::config::add_site_edit(site, "boundary", "0 0;2 0.5", "", log), "edit-2");
  EXPECT_EQ(vg::config::add_site_edit(site, "ground", "0 0;-1 0;-1 -1", "lawn, by the bed", log),
            "edit-3");
  const auto areas = vg::load_ground_edits(ground);
  ASSERT_EQ(areas.size(), 2u);
  EXPECT_EQ(areas[0].kind, vg::GroundEdit::Kind::NotGround);
  EXPECT_EQ(areas[0].note, "leaf pile");
  EXPECT_EQ(areas[1].kind, vg::GroundEdit::Kind::Ground);
  EXPECT_EQ(areas[1].note, "lawn, by the bed");
  EXPECT_EQ(areas[1].polygon.size(), 3u);
  const auto lines = vg::load_ground_edits(boundary);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].id, "edit-2");
  EXPECT_EQ(lines[0].kind, vg::GroundEdit::Kind::Boundary);
  EXPECT_DOUBLE_EQ(lines[0].polygon[1].y(), 0.5);
  EXPECT_EQ(areas[0].time.size(), 20u);  // 2026-11-18T12:00:00Z
  EXPECT_EQ(areas[0].time.back(), 'Z');

  // Nonsense is refused and nothing is written.
  for (const auto& [kind, points, note] :
       std::vector<std::tuple<std::string, std::string, std::string>>{
           {"fence", "0 0;1 0;1 1", ""},
           {"ground", "0 0;1 0", ""},
           {"boundary", "0 0", ""},
           {"ground", "0 0;1 x;1 1", ""},
           {"ground", "0 0;1 0;1 1", "two\nlines"}}) {
    EXPECT_THROW(vg::config::add_site_edit(site, kind, points, note, log), ConfigError) << kind;
  }
  EXPECT_EQ(vg::load_ground_edits(ground).size(), 2u);
  EXPECT_EQ(vg::load_ground_edits(boundary).size(), 1u);

  // Deleting takes the edit out of whichever layer has it; ids aren't reused.
  vg::config::delete_site_edit(site, "edit-2", log);
  EXPECT_TRUE(vg::load_ground_edits(boundary).empty());
  vg::config::delete_site_edit(site, "edit-1", log);
  ASSERT_EQ(vg::load_ground_edits(ground).size(), 1u);
  EXPECT_EQ(vg::load_ground_edits(ground)[0].id, "edit-3");
  EXPECT_THROW(vg::config::delete_site_edit(site, "edit-1", log), ConfigError);
  EXPECT_EQ(vg::config::add_site_edit(site, "ground", "0 0;1 0;1 1", "", log), "edit-4");
  fs::remove_all(site);
}

}  // namespace

TEST(Jobs, SeedSiteRefusesBadFlagsBeforeReadingAnything) {
  const auto site = std::filesystem::temp_directory_path() / "vg_config_seed_flags";
  const std::filesystem::path lidar = site / "missing.vgl";
  std::ostringstream log;
  using vg::config::ConfigError;
  using Flags = std::vector<std::string>;
  for (const Flags& flags :
       {Flags{"--colour", "blue"}, Flags{"--half-size"}, Flags{"--half-size", "-3"},
        Flags{"--cell", "abc"}, Flags{"--sample-height", "0"}}) {
    EXPECT_THROW(vg::config::seed_site(site, 40.5, -79.8, lidar, {}, flags, log), ConfigError)
        << flags[0];
  }
  EXPECT_THROW(vg::config::seed_site(site, 95.0, -79.8, lidar, {}, {}, log), ConfigError);
  EXPECT_THROW(vg::config::seed_site(site, 40.5, -79.8, {}, {}, {}, log), ConfigError);
  // Good flags get as far as the missing lidar file.
  EXPECT_THROW(vg::config::seed_site(site, 40.5, -79.8, lidar, {}, {"--sample-radius", "20"}, log),
               std::runtime_error);
  std::filesystem::remove_all(site);
}
