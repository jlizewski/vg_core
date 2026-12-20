#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "vg_core/json.hpp"
#include "vg_core/public_soil.hpp"
#include "vg_core/public_zone.hpp"

namespace fs = std::filesystem;

namespace {

fs::path temp_dir(const std::string& name) {
  const auto dir = fs::temp_directory_path() / ("vg_soil_zone_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

void write(const fs::path& path, const std::string& text) {
  std::ofstream(path, std::ios::binary) << text;
}

vg::JsonValue read_json(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream s;
  s << in.rdbuf();
  return vg::JsonValue::parse(s.str());
}

// Soil Data Access's answers as the app saves them (text values, nulls, the padded
// "No "): two map units, 3 parts of the boundary in the first and 1 in the second. The
// first has two major components (one with leaf litter on top) and a minor one.
const char* kSoil = R"({
  "units": [["mukey", "area"], ["1", "2"], ["2", "1"], ["1", "1"]],
  "mapunits": [["mukey", "musym", "muname", "mukind", "areaname", "saverest"],
    ["2", "UB", "Urban land", "Consociation", "Test County", "9/8/2026 6:28:55 PM"],
    ["1", "GQF", "Gilpin-Upshur complex, very steep", "Complex", "Test County", "9/8/2026 6:28:55 PM"]],
  "ratings": [["mukey", "drclassdcd", "hydgrpdcd", "wtdepannmin", "brockdepmin", "flodfreqdcd",
               "aws025wta", "aws0150wta"],
    ["1", "Well drained", "C", null, "76", "None", "3.7", "13.41"]],
  "components": [["mukey", "cokey", "compname", "comppct_r", "majcompflag", "compkind",
                  "drainagecl", "hydgrp", "taxclname", "slope_r"],
    ["1", "11", "Upshur", "35", "Yes", "Series", "Well drained", "C", "Fine, mixed", "40"],
    ["1", "12", "Gilpin", "45", "Yes", "Series", "Well drained", "C", "Fine-loamy", "40"],
    ["1", "13", "Weikert", "4", "No ", "Series", "Well drained", "D", null, "40"]],
  "horizons": [["cokey", "hzname", "hzdept_r", "hzdepb_r", "texdesc", "sandtotal_r",
                "silttotal_r", "claytotal_r", "om_r", "ph1to1h2o_r", "awc_r", "ksat_r",
                "fraggt10_r", "frag3to10_r"],
    ["12", "Bt", "15", "60", "Channery silt loam", "23", "51", "26", "0.5", "5", "0.14", "9.2", null, "19"],
    ["12", "Oi", "0", "3", "Slightly decomposed plant material", null, null, null, "69", "4.3", "0.01", "92", null, null],
    ["12", "A", "3", "15", "Channery silt loam", "26", "53", "21", "2.3", "5.8", "0.14", "9.2", "0", "23"],
    ["11", "A", "0", "15", "Silty clay loam", "6", "59.8", "34.2", "1.7", "4.8", "0.22", "2.82", "0", "0"],
    ["11", "Bt2", "23", "64", "Silty clay", "1.6", "42", "56.4", "0.2", "4.7", "0.11", "0.92", "0", "0"],
    ["11", "Bt3", "64", "89", "Silty clay", "1.8", "57", "70", "0.2", "4.1", "0.15", "0.92", "0", "0"],
    ["13", "A", "0", "18", "Channery silt loam", "26", "59", "15", "2.5", "7.5", "0.17", "9", "0", "18"]]
})";

}  // namespace

TEST(HardinessZone, NamesTheZoneAsUsdaDoes) {
  auto zone = [](double f) { return vg::hardiness_zone(f).zone; };
  EXPECT_EQ(zone(-2.13), "6b");
  EXPECT_EQ(zone(-5.0), "6b");
  EXPECT_EQ(zone(-5.01), "6a");
  EXPECT_EQ(zone(0.0), "7a");
  EXPECT_EQ(zone(-60.0), "1a");
  EXPECT_EQ(zone(-55.0), "1b");
  EXPECT_EQ(zone(-80.0), "1a");  // Held to the map's ends.
  EXPECT_EQ(zone(69.9), "13b");
  EXPECT_EQ(zone(90.0), "13b");
  const auto z = vg::hardiness_zone(-2.13);
  EXPECT_DOUBLE_EQ(z.low_f, -5.0);
  EXPECT_DOUBLE_EQ(z.high_f, 0.0);
  EXPECT_DOUBLE_EQ(z.extreme_low_f, -2.13);
}

TEST(HardinessZone, ReadsATileAndLooksUpAPoint) {
  const auto dir = temp_dir("tile");
  // 3 x 3 cells of 0.5 degrees from (-80, 40); the middle cell has no value (water).
  write(dir / "tile.json",
        R"({"x0": -80, "y0": 40, "cell": 0.5, "width": 3, "height": 3,
            "values": [-10, -9, -8, -7, null, -5, -4, -3, -2]})");
  const auto grid = vg::load_hardiness_grid(dir / "tile.json");
  EXPECT_EQ(grid.width, 3);
  EXPECT_DOUBLE_EQ(*vg::hardiness_low_at(grid, 40.1, -79.9), -10.0);  // South-west cell.
  EXPECT_DOUBLE_EQ(*vg::hardiness_low_at(grid, 41.4, -78.6), -2.0);   // North-east cell.
  // No value at the point: the nearest cell with one (the south one, of four as near).
  EXPECT_TRUE(vg::hardiness_low_at(grid, 40.75, -79.25).has_value());
  EXPECT_FALSE(vg::hardiness_low_at(grid, 39.9, -79.9).has_value());  // Off the tile.

  write(dir / "bad.json", R"({"x0": -80, "y0": 40, "cell": 0.5, "width": 3, "height": 3,
                              "values": [1, 2]})");
  EXPECT_THROW(vg::load_hardiness_grid(dir / "bad.json"), std::runtime_error);

  vg::save_hardiness_zone(dir, vg::hardiness_zone(-2.13), vg::usda_hardiness_dataset());
  const auto doc = read_json(dir / vg::public_file::kZone);
  EXPECT_EQ(doc.string_or("zone", ""), "6b");
  EXPECT_DOUBLE_EQ(doc.number_or("extreme_low_f", 0.0), -2.13);
  EXPECT_EQ(doc.find("range_f")->as_array()[0].as_number(), -5.0);
  EXPECT_NE(doc.string_or("attribution", "").find("Oregon State University"), std::string::npos);
}

TEST(PublicSoil, ReadsTheSurveysAnswersAndSummarizesTheMainUnit) {
  const auto dir = temp_dir("soil");
  write(dir / "soil_sda.json", kSoil);
  const auto soil = vg::read_soil_survey(dir / "soil_sda.json");
  ASSERT_EQ(soil.units.size(), 2u);
  // Largest share first: 3 of the 4 parts of the boundary.
  const auto& u = soil.units[0];
  EXPECT_EQ(u.symbol, "GQF");
  EXPECT_DOUBLE_EQ(u.share, 0.75);
  EXPECT_DOUBLE_EQ(soil.units[1].share, 0.25);
  EXPECT_EQ(u.drainage, "Well drained");
  EXPECT_DOUBLE_EQ(u.bedrock_cm, 76.0);
  EXPECT_TRUE(std::isnan(u.water_table_cm));
  EXPECT_DOUBLE_EQ(u.water_25cm, 3.7);
  // Components largest first, their layers top down; "No " is not major.
  ASSERT_EQ(u.components.size(), 3u);
  EXPECT_EQ(u.components[0].name, "Gilpin");
  EXPECT_FALSE(u.components[2].major);
  ASSERT_EQ(u.components[0].layers.size(), 3u);
  EXPECT_EQ(u.components[0].layers[0].name, "Oi");
  EXPECT_TRUE(u.components[0].layers[0].organic());
  EXPECT_DOUBLE_EQ(u.components[0].layers[1].rock, 23.0);  // 0 over 10 in, 23 from 3 to 10.
  // Urban land has no ratings or components: nothing, not an error.
  EXPECT_TRUE(soil.units[1].components.empty());
  EXPECT_TRUE(soil.units[1].drainage.empty());

  ASSERT_TRUE(soil.summary.has_value());
  const auto& s = *soil.summary;
  EXPECT_EQ(s.unit, "Gilpin-Upshur complex, very steep");
  // The major components' first mineral layers (Gilpin's A, not its leaf litter; Upshur's
  // A); the minor one's pH 7.5 is left out.
  EXPECT_DOUBLE_EQ(s.topsoil_ph_low, 4.8);
  EXPECT_DOUBLE_EQ(s.topsoil_ph_high, 5.8);
  EXPECT_EQ(s.textures, (std::vector<std::string>{"Channery silt loam", "Silty clay loam"}));
  EXPECT_DOUBLE_EQ(s.organic_matter, 2.3);  // Gilpin's, the largest.
  EXPECT_DOUBLE_EQ(s.topsoil_cm, 12.0);
  // To 50 cm: Upshur's Bt3 (from 64 cm) is past it.
  EXPECT_DOUBLE_EQ(s.ph_low, 4.7);
  EXPECT_DOUBLE_EQ(s.ph_high, 5.8);
  EXPECT_DOUBLE_EQ(s.clay_max, 56.4);

  vg::save_public_soil(dir, soil, vg::usda_ssurgo_dataset());
  const auto doc = read_json(dir / vg::public_file::kSoil);
  const auto* summary = doc.find("summary");
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(summary->string_or("unit", ""), "Gilpin-Upshur complex, very steep");
  EXPECT_DOUBLE_EQ(summary->find("topsoil_ph")->as_array()[1].as_number(), 5.8);
  const auto& units = doc.find("units")->as_array();
  ASSERT_EQ(units.size(), 2u);
  EXPECT_TRUE(units[0].find("water_table_cm")->is_null());
  EXPECT_EQ(units[0].find("components")->as_array()[0].find("layers")->as_array().size(), 3u);
  EXPECT_NE(doc.string_or("attribution", "").find("SSURGO"), std::string::npos);
}

TEST(PublicSoil, AnEmptyAnswerIsNoSoilAndAWrongFileThrows) {
  const auto dir = temp_dir("empty");
  write(dir / "none.json", R"({"units": [], "mapunits": [], "ratings": null})");
  const auto soil = vg::read_soil_survey(dir / "none.json");
  EXPECT_TRUE(soil.units.empty());
  EXPECT_FALSE(soil.summary.has_value());
  write(dir / "wrong.json", R"({"type": "FeatureCollection"})");
  EXPECT_THROW(vg::read_soil_survey(dir / "wrong.json"), std::runtime_error);
  write(dir / "broken.json", "{");
  EXPECT_THROW(vg::read_soil_survey(dir / "broken.json"), std::runtime_error);
}
