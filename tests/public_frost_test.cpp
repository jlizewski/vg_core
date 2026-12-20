#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "vg_core/json.hpp"
#include "vg_core/public_frost.hpp"

namespace fs = std::filesystem;

namespace {

fs::path temp_dir(const std::string& name) {
  const auto dir = fs::temp_directory_path() / ("vg_frost_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

vg::JsonValue read_json(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream s;
  s << in.rdbuf();
  return vg::JsonValue::parse(s.str());
}

// Nine days round a median: 10% a week from it, as NCEI's run (last: later first).
std::string days(int median, int step) {
  std::string out = "[";
  for (int k = 0; k < 9; ++k) {
    out += (k ? "," : "") + std::to_string(median + step * (4 - k));
  }
  return out + "]";
}

// A station with 32 F dates; the 36 F ones only if `cold`.
std::string station(const std::string& id, double lat, double lon, int last, int first,
                    bool cold = true) {
  std::ostringstream s;
  s << R"({"id": ")" << id << R"(", "name": ")" << id << R"(, PA US", "lat": )" << lat
    << R"(, "lon": )" << lon << R"(, "elev_m": 250.5,
    "occurs": {"36": 100.0, "32": 100.0, "28": 99.0, "24": 90.0},
    "last": {"36": )" << (cold ? days(last + 10, 4) : "[null,null,null,null,null,null,null,null,null]")
    << R"(, "32": )" << days(last, 4) << R"(},
    "first": {"32": )" << days(first, -4) << R"(},
    "season": {"32": )" << days(first - last, -6) << "}}";
  return s.str();
}

fs::path cell(const fs::path& dir, const std::string& stations) {
  const auto path = dir / "frost.json";
  std::ofstream(path, std::ios::binary) << R"({"i": 40, "j": -80, "stations": [)" << stations << "]}";
  return path;
}

}  // namespace

TEST(PublicFrost, TakesTheMedianOfTheStationsNear) {
  const auto dir = temp_dir("median");
  // Three stations within 40 km of (40.5, -79.8); one 2 degrees off. Only one of the three
  // has 36 F dates, so the site has none: most stations don't.
  const auto path = cell(dir, station("A", 40.51, -79.81, 106, 305) + "," +
                                  station("B", 40.60, -79.80, 95, 314, false) + "," +
                                  station("C", 40.45, -79.70, 122, 293, false) + "," +
                                  station("FAR", 42.5, -79.8, 140, 280));
  const auto stations = vg::load_frost_cell(path);
  ASSERT_EQ(stations.size(), 4u);
  EXPECT_EQ(stations[0].name, "A, PA US");
  ASSERT_TRUE(stations[0].elevation_m.has_value());
  EXPECT_DOUBLE_EQ(*stations[0].elevation_m, 250.5);
  EXPECT_EQ(stations[0].last.at("32")[0], 106 + 16);  // 10%: the late one.
  EXPECT_FALSE(stations[0].first.at("28")[4].has_value());  // Not in the cell.

  const auto frost = vg::site_frost(stations, 40.5, -79.8);
  ASSERT_TRUE(frost.has_value());
  ASSERT_EQ(frost->stations.size(), 3u);
  EXPECT_EQ(frost->stations[0].station.id, "A");  // Nearest first.
  EXPECT_LT(frost->stations[0].distance_km, 2.0);
  EXPECT_DOUBLE_EQ(frost->within_km, 40.0);
  EXPECT_EQ(frost->last.at("32")[4], 106);  // The median of 95, 106, 122.
  EXPECT_EQ(frost->first.at("32")[4], 305);
  EXPECT_EQ(frost->last.at("32")[0], 106 + 16);
  EXPECT_FALSE(frost->last.at("36")[4].has_value());
  ASSERT_TRUE(frost->occurs.at("28").has_value());
  EXPECT_DOUBLE_EQ(*frost->occurs.at("28"), 99.0);
}

TEST(PublicFrost, FallsBackToTheNearestWithin100KmThenNone) {
  const auto dir = temp_dir("far");
  const auto stations = vg::load_frost_cell(
      cell(dir, station("X", 41.0, -79.8, 110, 300) + "," + station("Y", 41.2, -79.8, 120, 290)));
  // About 56 and 78 km away: the nearest alone.
  const auto frost = vg::site_frost(stations, 40.5, -79.8);
  ASSERT_TRUE(frost.has_value());
  ASSERT_EQ(frost->stations.size(), 1u);
  EXPECT_EQ(frost->stations[0].station.id, "X");
  EXPECT_DOUBLE_EQ(frost->within_km, 100.0);
  EXPECT_EQ(frost->last.at("32")[4], 110);
  // Past 100 km: nothing.
  EXPECT_FALSE(vg::site_frost(stations, 39.0, -79.8).has_value());
  EXPECT_FALSE(vg::site_frost({}, 40.5, -79.8).has_value());
}

TEST(PublicFrost, KeepsTheFiveNearest) {
  const auto dir = temp_dir("five");
  std::string list;
  for (int i = 0; i < 7; ++i) {
    list += (i ? "," : "") + station("S" + std::to_string(i), 40.5 + 0.01 * (i + 1), -79.8, 100 + i, 300);
  }
  const auto frost = vg::site_frost(vg::load_frost_cell(cell(dir, list)), 40.5, -79.8);
  ASSERT_TRUE(frost.has_value());
  ASSERT_EQ(frost->stations.size(), 5u);
  EXPECT_EQ(frost->stations[4].station.id, "S4");
  EXPECT_EQ(frost->last.at("32")[4], 102);
}

TEST(PublicFrost, SavesTheDatesAndTheStations) {
  const auto dir = temp_dir("save");
  const auto frost = vg::site_frost(
      vg::load_frost_cell(cell(dir, station("A", 40.51, -79.81, 106, 305) + "," +
                                        station("B", 40.60, -79.80, 95, 314, false))),
      40.5, -79.8);
  ASSERT_TRUE(frost.has_value());
  vg::save_site_frost(dir, *frost, vg::noaa_normals_dataset());
  const auto doc = read_json(dir / vg::public_file::kFrost);
  const auto& used = doc.find("stations")->as_array();
  ASSERT_EQ(used.size(), 2u);
  EXPECT_EQ(used[0].string_or("id", ""), "A");
  EXPECT_DOUBLE_EQ(used[0].number_or("last_32_50", 0), 106);
  EXPECT_DOUBLE_EQ(used[1].number_or("first_32_50", 0), 314);
  EXPECT_DOUBLE_EQ(doc.number_or("within_km", 0), 40);
  const auto& last32 = doc.find("last")->find("32")->as_array();
  ASSERT_EQ(last32.size(), 9u);
  EXPECT_DOUBLE_EQ(last32[4].as_number(), 101);  // (95 + 106) / 2, rounded.
  EXPECT_TRUE(doc.find("last")->find("36")->as_array()[4].is_null());  // Only 1 of the 2.
  EXPECT_EQ(doc.find("thresholds_f")->as_array().size(), 4u);
  EXPECT_DOUBLE_EQ(doc.find("occurs")->number_or("32", 0), 100);
  EXPECT_NE(doc.string_or("attribution", "").find("NOAA NCEI"), std::string::npos);
}

TEST(PublicFrost, RejectsWhatIsntACell) {
  const auto dir = temp_dir("bad");
  std::ofstream(dir / "x.json") << R"({"values": []})";
  EXPECT_THROW(vg::load_frost_cell(dir / "x.json"), std::runtime_error);
  EXPECT_THROW(vg::load_frost_cell(dir / "missing.json"), std::runtime_error);
}
