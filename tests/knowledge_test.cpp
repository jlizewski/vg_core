#include "vg_core/config/knowledge.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace fs = std::filesystem;

namespace {

// A small release, as vg_data's build writes it.
constexpr const char* kRelease = R"({
 "meta": {"dataset": "vg_data", "dataset_version": "2026.12.0", "schema_version": 1,
          "built": "2026-12-07", "license": "CC-BY-4.0", "counts": {"sources": 2, "taxa": 3}},
 "sources": [
  {"id": "csu-1", "kind": "extension", "title": "Vegetable Planting Guide",
   "publisher": "CSU Extension", "url": "https://example.org/csu", "accessed": "2026-12-07",
   "license_note": "Facts only."},
  {"id": "isu-1", "kind": "extension", "title": "Partial shade", "publisher": "ISU Extension",
   "url": "https://example.org/isu", "accessed": "2026-12-07", "license_note": "Facts only."}
 ],
 "taxa": [
  {"id": "solanum-lycopersicum", "scientific_name": "Solanum lycopersicum",
   "common_names": {"en-US": ["tomato"]}, "family": "Solanaceae", "taxonomy_checked": false,
   "season": {"value": "warm", "sources": ["csu-1"]},
   "frost": {"class": "very_tender", "sources": ["csu-1"]},
   "light": {"min_hours": 6, "basis": "general_rule", "sources": ["isu-1"], "note": "Most vegetables."},
   "days_to_harvest": {"days": 65, "from": "transplant", "sources": ["csu-1"]},
   "spacing_m": {"in_row": [0.457, 0.914], "between_rows": [0.914, 1.27], "sources": ["csu-1"]},
   "block_spacing_m": {"value": 0.61, "sources": ["csu-1"], "note": "Trellised."}},
  {"id": "lactuca-sativa", "scientific_name": "Lactuca sativa",
   "common_names": {"en-US": ["lettuce"]}, "family": "Asteraceae", "taxonomy_checked": false,
   "light": {"min_hours": [3, 4], "basis": "crop", "sources": ["isu-1"]}},
  {"id": "beta-vulgaris-chard", "scientific_name": "Beta vulgaris", "cultivar_group": "chard",
   "common_names": {"en-US": ["Swiss chard", "chard"]}, "family": "Amaranthaceae",
   "taxonomy_checked": false}
 ]
})";

class KnowledgeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() /
           ("vg_knowledge_" +
            std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }
  fs::path write(const std::string& text) {
    const auto p = dir_ / "release.json";
    std::ofstream(p, std::ios::binary) << text;
    return p;
  }
  fs::path dir_;
};

TEST_F(KnowledgeTest, ReadsARelease) {
  const auto d = vg::knowledge::Dataset::open(write(kRelease));
  EXPECT_EQ(d.version(), "2026.12.0");
  EXPECT_EQ(d.schema_version(), 1);
  ASSERT_EQ(d.taxa().size(), 3u);
  EXPECT_EQ(d.taxa().front().id, "beta-vulgaris-chard");  // By id.

  const auto* tomato = d.taxon("solanum-lycopersicum");
  ASSERT_NE(tomato, nullptr);
  EXPECT_EQ(tomato->common_names.front(), "tomato");
  EXPECT_EQ(tomato->season.value_or(""), "warm");
  EXPECT_EQ(tomato->frost_class.value_or(""), "very_tender");
  ASSERT_TRUE(tomato->light.has_value());
  EXPECT_DOUBLE_EQ(tomato->light->min_hours.low, 6.0);
  EXPECT_DOUBLE_EQ(tomato->light->min_hours.high, 6.0);
  EXPECT_FALSE(tomato->light->ideal_hours.known());
  EXPECT_EQ(tomato->light->basis, "general_rule");
  EXPECT_EQ(tomato->light->note, "Most vegetables.");
  EXPECT_EQ(tomato->days_to_harvest->from, "transplant");
  EXPECT_DOUBLE_EQ(tomato->spacing->in_row.high, 0.914);
  EXPECT_DOUBLE_EQ(tomato->block_spacing->low, 0.61);
  EXPECT_EQ(tomato->sources(), (std::vector<std::string>{"csu-1", "isu-1"}));

  const auto* lettuce = d.taxon("lactuca-sativa");
  ASSERT_NE(lettuce, nullptr);
  EXPECT_DOUBLE_EQ(lettuce->light->min_hours.low, 3.0);
  EXPECT_DOUBLE_EQ(lettuce->light->min_hours.high, 4.0);
  EXPECT_FALSE(lettuce->season.has_value());  // No source gives it: empty.
  EXPECT_FALSE(lettuce->days_to_harvest.has_value());

  EXPECT_EQ(d.taxon("nothing"), nullptr);
  ASSERT_NE(d.source("isu-1"), nullptr);
  EXPECT_EQ(d.source("isu-1")->publisher, "ISU Extension");

  // Names starting with it first, then containing it.
  const auto chard = d.find("CHARD");
  ASSERT_EQ(chard.size(), 1u);
  EXPECT_EQ(chard[0]->cultivar_group, "chard");
  const auto t = d.find("t");
  ASSERT_GE(t.size(), 2u);
  EXPECT_EQ(t[0]->id, "solanum-lycopersicum");  // "tomato" starts with it.
}

TEST_F(KnowledgeTest, RefusesWhatItCantRead) {
  EXPECT_THROW(vg::knowledge::Dataset::open(dir_ / "missing.json"), std::runtime_error);
  EXPECT_THROW(vg::knowledge::Dataset::open(write("{\"meta\": {\"dataset\": \"other\"}}")),
               std::runtime_error);
  std::string newer = kRelease;
  newer.replace(newer.find("\"schema_version\": 1"), 19, "\"schema_version\": 2");
  EXPECT_THROW(vg::knowledge::Dataset::open(write(newer)), std::runtime_error);
  EXPECT_THROW(vg::knowledge::Dataset::open(write("{ not json")), std::runtime_error);
}

TEST(Knowledge, ReadsVgDatasOwnReleaseWhenThere) {
  // The release vg_data builds, beside this repository (vg_ws/vg_data).
  const fs::path release = fs::path(VG_CORE_SOURCE_DIR) / ".." / "vg_data" / "dist" /
                           "vg_data-2026.12.0.json";
  if (!fs::is_regular_file(release)) GTEST_SKIP() << "no " << release.string();
  const auto d = vg::knowledge::Dataset::open(release);
  EXPECT_GE(d.taxa().size(), 30u);
  const auto* tomato = d.taxon("solanum-lycopersicum");
  ASSERT_NE(tomato, nullptr);
  EXPECT_TRUE(tomato->light.has_value());
  for (const auto& t : d.taxa()) {
    for (const auto& s : t.sources()) EXPECT_NE(d.source(s), nullptr) << t.id << " cites " << s;
  }
}

}  // namespace
