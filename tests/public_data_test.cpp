#include "vg_core/public_data.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

#include "vg_core/height_map_io.hpp"
#include "vg_core/json.hpp"
#include "vg_core/public_soil.hpp"
#include "vg_core/public_frost.hpp"
#include "vg_core/public_objects.hpp"
#include "vg_core/public_world.hpp"
#include "vg_core/public_zone.hpp"
#include "vg_core/site.hpp"
#include "vg_core/site_layers.hpp"

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLat0 = 40.5;
constexpr double kLon0 = -79.8;

// Meters per degree at the anchor, from enu_offset itself.
Eigen::Vector2d meters_per_degree() {
  const auto e = vg::enu_offset(kLat0 + 1e-3, kLon0 + 1e-3, 0.0, kLat0, kLon0, 0.0);
  return {e.x() / 1e-3, e.y() / 1e-3};
}

vg::LidarPoint at(double x, double y, double z, int cls) {
  const auto m = meters_per_degree();
  vg::LidarPoint p;
  p.longitude = kLon0 + x / m.x();
  p.latitude = kLat0 + y / m.y();
  p.z = static_cast<float>(z);
  p.classification = static_cast<std::uint8_t>(cls);
  return p;
}

// Ground at 300 m rising 2 cm a meter east; a gable-roofed house 10 x 8 m
// centered 8 m south of the anchor (eaves 3 m, roofs 20 degrees facing north
// and south); a 10 m tree 3 m across its crown, north-east of the anchor.
struct Scene {
  std::vector<vg::LidarPoint> lidar;
  std::vector<vg::Footprint> footprints;
};

double ground_z(double x) { return 300.0 + 0.02 * x; }

Scene scene() {
  Scene s;
  const double slope = std::tan(20.0 * kPi / 180.0);
  for (double y = -30; y < 30; y += 0.5) {
    for (double x = -30; x < 30; x += 0.5) {
      const bool under_house = x > -5 && x < 5 && y > -12 && y < -4;
      if (under_house) {
        // The roof: 3 m at the eaves (y -12 and -4), rising to the ridge at -8.
        const double z = ground_z(0.0) + 3.0 + (4.0 - std::abs(y + 8.0)) * slope;  // Level.
        s.lidar.push_back(at(x + 0.25, y + 0.25, z, 1));
        continue;
      }
      s.lidar.push_back(at(x, y, ground_z(x), 2));
    }
  }
  // The tree: a cone, 10 m at (12, 10), crown 3 m in radius from 3 m up.
  for (double r = 0.0; r <= 3.0; r += 0.4) {
    for (int k = 0; k < std::max(1, static_cast<int>(r * 8)); ++k) {
      const double a = 2 * kPi * k / std::max(1, static_cast<int>(r * 8));
      const double x = 12 + r * std::cos(a), y = 10 + r * std::sin(a);
      const double top = 10.0 - 2.0 * r;
      s.lidar.push_back(at(x, y, ground_z(x) + top, 1));
      s.lidar.push_back(at(x + 0.1, y, ground_z(x) + 3.0 + 0.5 * (top - 3.0), 1));
    }
  }
  vg::Footprint f;
  f.id = "42";
  f.height = 5.0;
  const auto m = meters_per_degree();
  for (const auto& c : {Eigen::Vector2d(-5, -12), Eigen::Vector2d(5, -12), Eigen::Vector2d(5, -4),
                        Eigen::Vector2d(-5, -4)}) {
    f.ring.emplace_back(kLon0 + c.x() / m.x(), kLat0 + c.y() / m.y());
  }
  s.footprints.push_back(f);
  return s;
}

fs::path temp_dir(const std::string& name) {
  const auto dir = fs::temp_directory_path() / ("vg_public_data_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

}  // namespace

TEST(Json, ParsesADocument) {
  const auto v =
      vg::JsonValue::parse(R"({"a": [1, -2.5e1, true, null], "b": {"c": "x\"yé"}, "d": false})");
  ASSERT_TRUE(v.is_object());
  const auto& a = v.find("a")->as_array();
  ASSERT_EQ(a.size(), 4u);
  EXPECT_DOUBLE_EQ(a[0].as_number(), 1.0);
  EXPECT_DOUBLE_EQ(a[1].as_number(), -25.0);
  EXPECT_TRUE(a[2].as_bool());
  EXPECT_TRUE(a[3].is_null());
  EXPECT_EQ(v.find("b")->string_or("c", ""), "x\"y\xc3\xa9");
  EXPECT_EQ(v.find("missing"), nullptr);
  EXPECT_DOUBLE_EQ(v.number_or("d", 7.0), 7.0);  // Not a number: the fallback.
  EXPECT_THROW(vg::JsonValue::parse("{\"a\": }"), std::runtime_error);
  EXPECT_THROW(vg::JsonValue::parse("[1, 2] 3"), std::runtime_error);
  EXPECT_EQ(vg::json_quote("a\"b\n"), "\"a\\\"b\\n\"");
}

TEST(PublicData, Sha256MatchesTheStandardVectors) {
  EXPECT_EQ(vg::sha256_hex_of(""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(vg::sha256_hex_of("abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(vg::sha256_hex_of("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

TEST(PublicData, LidarFilesRoundTrip) {
  const auto dir = temp_dir("lidar");
  std::vector<vg::LidarPoint> pts = {at(1, 2, 300.5, 2), at(-3, 4, 310.25, 1)};
  pts[1].return_number = 1;
  pts[1].returns = 2;
  vg::save_lidar_points(dir / "a.vgl", pts);
  const auto back = vg::load_lidar_points(dir / "a.vgl");
  ASSERT_EQ(back.size(), 2u);
  EXPECT_DOUBLE_EQ(back[1].latitude, pts[1].latitude);
  EXPECT_FLOAT_EQ(back[1].z, 310.25f);
  EXPECT_EQ(back[1].returns, 2);

  std::ofstream(dir / "b.csv") << "z,latitude,longitude,class,return,returns\n"
                               << "301.5,40.5,-79.8,2,1,1\r\n"
                               << "305,40.50001,-79.80001,1,2,2\n";
  const auto csv = vg::load_lidar_points(dir / "b.csv");
  ASSERT_EQ(csv.size(), 2u);
  EXPECT_DOUBLE_EQ(csv[1].latitude, 40.50001);
  EXPECT_EQ(csv[1].classification, 1);
  EXPECT_EQ(csv[1].return_number, 2);
  std::ofstream(dir / "c.csv") << "x,y,z\n1,2,3\n";
  EXPECT_THROW(vg::load_lidar_points(dir / "c.csv"), std::runtime_error);
}

TEST(PublicData, ReadsGeoJsonFootprints) {
  const auto dir = temp_dir("geojson");
  std::ofstream(dir / "f.geojson") << R"({"type": "FeatureCollection", "features": [
  {"type": "Feature", "properties": {"BUILD_ID": 7553505, "HEIGHT": 6.03},
   "geometry": {"type": "Polygon", "coordinates": [[[-79.8, 40.5], [-79.79, 40.5], [-79.79, 40.51], [-79.8, 40.5]]]}},
  {"type": "Feature", "properties": {"id": "w1"},
   "geometry": {"type": "MultiPolygon", "coordinates": [[[[0, 0], [1, 0], [1, 1]]], [[[2, 2], [3, 2], [3, 3]]]]}},
  {"type": "Feature", "properties": {}, "geometry": {"type": "Point", "coordinates": [0, 0]}}]})";
  const auto fps = vg::load_footprints_geojson(dir / "f.geojson");
  ASSERT_EQ(fps.size(), 3u);
  EXPECT_EQ(fps[0].id, "7553505");
  EXPECT_DOUBLE_EQ(fps[0].height, 6.03);
  EXPECT_EQ(fps[0].ring.size(), 3u);  // The closing point dropped.
  EXPECT_EQ(fps[1].id, "w1-1");
  EXPECT_EQ(fps[2].id, "w1-2");
  EXPECT_TRUE(std::isnan(fps[1].height));
}

TEST(PublicData, BuildsTheGroundTheHouseAndTheTree) {
  const Scene s = scene();
  vg::SiteAnchor anchor;
  anchor.latitude = kLat0;
  anchor.longitude = kLon0;
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  const auto layers = vg::build_public_layers(s.lidar, s.footprints, anchor, config, log);

  // z 0 is the ground under the anchor; it rises 2 cm a meter east.
  EXPECT_NEAR(layers.anchor.ground_height, 300.0, 0.05);
  EXPECT_NEAR(layers.ground_at(10.0, 0.0), 0.2, 0.05);
  EXPECT_NEAR(layers.ground_at(0.0, -8.0), 0.0, 0.1);  // Under the house: filled.

  ASSERT_EQ(layers.buildings.size(), 1u);
  const auto& b = layers.buildings[0];
  EXPECT_TRUE(b.house);
  EXPECT_EQ(b.id, "42");
  EXPECT_NEAR(b.area, 80.0, 1.0);
  ASSERT_EQ(b.planes.size(), 2u);
  for (const auto& p : b.planes) {
    EXPECT_NEAR(p.slope_deg(), 20.0, 1.0);
    const double f = p.facing_deg();
    EXPECT_TRUE(std::abs(f - 180.0) < 3.0 || f < 3.0 || f > 357.0) << f;
  }
  EXPECT_EQ(b.roof_source, vg::Provenance::Public);
  EXPECT_NEAR(b.eaves, 3.0, 0.3);
  EXPECT_NEAR(b.ridge, 3.0 + 4.0 * std::tan(20.0 * kPi / 180.0), 0.2);

  ASSERT_FALSE(layers.trees.empty());
  const vg::PublicTree* tree = nullptr;
  for (const auto& t : layers.trees) {
    if ((t.top - Eigen::Vector2d(12, 10)).norm() < 1.5) tree = &t;
  }
  ASSERT_NE(tree, nullptr);
  EXPECT_NEAR(tree->height, 10.0 + 0.02 * 12 - 0.24, 0.6);
  EXPECT_TRUE(tree->standalone);
  EXPECT_GT(tree->radius, 2.0);
  EXPECT_LT(tree->radius, 4.5);
  // The roof isn't canopy.
  const long c = static_cast<long>(std::floor((0.0 + 25.0) / 1.0)) +
                 static_cast<long>(std::floor((-8.0 + 25.0) / 1.0)) * layers.canopy_top.width;
  EXPECT_TRUE(std::isnan(layers.canopy_top.heights[static_cast<std::size_t>(c)]));
}

TEST(PublicData, AFootprintWithoutRoofReturnsGetsItsOwnHeight) {
  Scene s = scene();
  // Move the footprint 20 m west, onto bare ground.
  for (auto& p : s.footprints[0].ring) p.x() -= 20.0 / meters_per_degree().x();
  vg::SiteAnchor anchor;
  anchor.latitude = kLat0;
  anchor.longitude = kLon0;
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  const auto layers = vg::build_public_layers(s.lidar, s.footprints, anchor, config, log);
  ASSERT_EQ(layers.buildings.size(), 1u);
  EXPECT_TRUE(layers.buildings[0].planes.empty());
  EXPECT_EQ(layers.buildings[0].roof_source, vg::Provenance::PublicInferred);
  EXPECT_DOUBLE_EQ(layers.buildings[0].flat_height, 5.0);
}

TEST(PublicData, SeedsASiteThatIsPlacedByItsAnchor) {
  const auto dir = temp_dir("seed");
  const Scene s = scene();
  vg::save_lidar_points(dir / "lidar.vgl", s.lidar);
  {
    const auto m = meters_per_degree();
    (void)m;
    std::ofstream f(dir / "fp.geojson");
    f << std::setprecision(12)
      << R"({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"BUILD_ID": 42}, "geometry": {"type": "Polygon", "coordinates": [[)";
    const auto& ring = s.footprints[0].ring;
    for (std::size_t i = 0; i <= ring.size(); ++i) {
      const auto& p = ring[i % ring.size()];
      f << (i ? "," : "") << "[" << p.x() << "," << p.y() << "]";
    }
    f << "]]}}]}";
  }
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir / "lidar.vgl";
  input.footprints = dir / "fp.geojson";
  input.lidar_dataset.captured = "2019";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  const auto site = dir / "site";
  std::ostringstream log;
  vg::seed_site(site, input, config, log);

  for (const char* f :
       {vg::public_file::kSources, vg::public_file::kGround, vg::public_file::kGroundSource,
        vg::public_file::kCanopyTop, vg::public_file::kCanopyBase, vg::public_file::kCanopyThrough,
        vg::public_file::kBuildings, vg::public_file::kRoofPlanes, vg::public_file::kTrees,
        vg::public_file::kModel, vg::public_file::kLayer}) {
    EXPECT_TRUE(fs::is_regular_file(site / vg::site_file::kPublic / f)) << f;
  }
  const auto anchor = vg::load_site_anchor(site);
  ASSERT_TRUE(anchor.has_value());
  EXPECT_DOUBLE_EQ(anchor->latitude, kLat0);
  EXPECT_NEAR(anchor->ground_height, 300.0, 0.05);
  EXPECT_EQ(anchor->vertical_datum, "NAVD88");

  const auto sources = vg::JsonValue::parse([&] {
    std::ifstream in(site / vg::site_file::kPublic / vg::public_file::kSources);
    std::stringstream t;
    t << in.rdbuf();
    return t.str();
  }());
  const auto& sets = sources.find("datasets")->as_array();
  ASSERT_EQ(sets.size(), 2u);
  EXPECT_EQ(sets[0].string_or("role", ""), "lidar");
  EXPECT_EQ(sets[0].string_or("captured", ""), "2019");
  // The inputs are kept: the lidar cropped to the square, the footprints copied.
  const auto inputs = site / vg::site_file::kPublic / vg::public_file::kInput;
  EXPECT_EQ(sets[0].string_or("file", ""), "input/lidar.vgl");
  EXPECT_EQ(sets[0].string_or("sha256", ""), vg::sha256_hex(inputs / "lidar.vgl"));
  EXPECT_EQ(sets[1].string_or("sha256", ""), vg::sha256_hex(dir / "fp.geojson"));
  EXPECT_EQ(vg::sha256_hex(inputs / "footprints.geojson"), vg::sha256_hex(dir / "fp.geojson"));
  const auto kept = vg::load_lidar_points(inputs / "lidar.vgl");
  EXPECT_GT(kept.size(), 0u);
  EXPECT_LE(kept.size(), s.lidar.size());
  EXPECT_EQ(sets[1].string_or("licence", ""), "CC BY 4.0");

  // The site is placed on the Earth by its anchor, exactly, with no walk.
  const auto geo = vg::site_geo_reference(site, {});
  ASSERT_TRUE(geo.has_value());
  EXPECT_DOUBLE_EQ(geo->latitude, kLat0);
  EXPECT_DOUBLE_EQ(geo->heading, 0.0);
  EXPECT_DOUBLE_EQ(geo->heading_sigma, 0.0);

  // A site with walks can't be seeded: its frame is the first walk's.
  const auto walked = dir / "walked";
  fs::create_directories(walked);
  std::ofstream(walked / "site.csv") << "package,recorded\nwalk,20261216-120000\n";
  EXPECT_THROW(vg::seed_site(walked, input, config, log), std::runtime_error);
}

// The scene, seeded into a site (its sun made too).
// A site seeded from the scene (its lidar, or this).
fs::path seeded(const std::string& name, const std::vector<vg::LidarPoint>* lidar = nullptr) {
  const auto dir = temp_dir(name);
  const Scene s = scene();
  vg::save_lidar_points(dir / "lidar.vgl", lidar ? *lidar : s.lidar);
  {
    std::ofstream f(dir / "fp.geojson");
    f << std::setprecision(12)
      << R"({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"BUILD_ID": 42}, "geometry": {"type": "Polygon", "coordinates": [[)";
    const auto& ring = s.footprints[0].ring;
    for (std::size_t i = 0; i <= ring.size(); ++i) {
      const auto& p = ring[i % ring.size()];
      f << (i ? "," : "") << "[" << p.x() << "," << p.y() << "]";
    }
    f << "]]}}]}";
  }
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir / "lidar.vgl";
  input.footprints = dir / "fp.geojson";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  vg::seed_site(dir / "site", input, config, log);
  return dir / "site";
}

// A flat roof with something steep over one corner (a tree, a wall): its
// returns make a plane of their own. That plane must hold only where its
// returns are: run across the roof it would cut the whole roof down to the
// floor (experiment 20, New Mexico).
TEST(PublicData, AStrayPlaneOverAFlatRoofHoldsOnlyWhereItsReturnsAre) {
  Scene s = scene();
  const double steep = std::tan(50.0 * kPi / 180.0);
  std::vector<vg::LidarPoint> lidar;
  for (const auto& p : s.lidar) {
    if (p.classification != 1 || p.latitude > kLat0) {
      lidar.push_back(p);  // The ground and the tree.
    }
  }
  for (double y = -12; y < -4; y += 0.25) {
    for (double x = -5; x < 5; x += 0.25) {
      const double cx = x + 0.125, cy = y + 0.125;
      // The corner x > 3, y < -10: the steep thing, rising east from 4 m.
      const double z = cx > 3.0 && cy < -10.0 ? ground_z(0.0) + 4.0 + (cx - 3.0) * steep
                                               : ground_z(0.0) + 3.5;
      lidar.push_back(at(cx, cy, z, 1));
    }
  }
  vg::SiteAnchor anchor;
  anchor.latitude = kLat0;
  anchor.longitude = kLon0;
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  const auto layers = vg::build_public_layers(lidar, s.footprints, anchor, config, log);
  ASSERT_EQ(layers.buildings.size(), 1u);
  const auto& b = layers.buildings[0];
  ASSERT_EQ(b.planes.size(), 2u);
  ASSERT_FALSE(b.owners.empty());
  // Across the roof: flat, 3.5 m up.
  for (const auto& [x, y] : {std::pair{-4.0, -11.0}, {-4.0, -5.0}, {0.0, -8.0}, {4.0, -5.0},
                             {1.0, -11.0}}) {
    EXPECT_NEAR(layers.roof_z(b, x, y) - layers.ground_at(x, y), 3.5, 0.1) << x << ", " << y;
  }
  EXPECT_NEAR(b.eaves, 3.5, 0.1);
  // Seeded and read back: the same.
  const auto back = vg::load_public_layers(seeded("stray_plane", &lidar));
  ASSERT_EQ(back.buildings.size(), 1u);
  EXPECT_EQ(back.buildings[0].owners.plane, b.owners.plane);
  EXPECT_NEAR(back.roof_z(back.buildings[0], -4.0, -11.0), layers.roof_z(b, -4.0, -11.0), 0.02);
  // Without the owners: the old rule, the lowest plane everywhere.
  vg::PublicBuilding old = b;
  old.owners = {};
  EXPECT_LT(layers.roof_z(old, -4.0, -11.0) - layers.ground_at(-4.0, -11.0), 1.5);
}

TEST(PublicSun, ReadsBackTheLayersItWrote) {
  const auto site = seeded("read_back");
  const auto layers = vg::load_public_layers(site);
  EXPECT_NEAR(layers.anchor.ground_height, 300.0, 0.05);
  ASSERT_EQ(layers.buildings.size(), 1u);
  const auto& house = layers.buildings[0];
  EXPECT_TRUE(house.house);
  EXPECT_EQ(house.id, "42");
  EXPECT_EQ(house.outline.size(), 4u);
  EXPECT_EQ(house.planes.size(), 2u);
  EXPECT_NEAR(house.ridge, 3.0 + 4.0 * std::tan(20.0 * kPi / 180.0), 0.2);
  ASSERT_GE(layers.trees.size(), 1u);
  EXPECT_NEAR(layers.trees[0].height, 10.0, 0.5);
  EXPECT_EQ(layers.ground_source.size(), layers.ground.heights.size());
  EXPECT_NEAR(layers.ground_at(10.0, 10.0), 0.2, 0.05);  // 2 cm a meter east.
  // The roof, from its planes: the ridge over the house's middle.
  EXPECT_NEAR(layers.roof_z(house, 0.0, -8.0), house.ridge, 0.3);

  const auto sets = vg::load_public_datasets(site);
  ASSERT_EQ(sets.size(), 2u);
  EXPECT_EQ(sets[0].role, "lidar");
  EXPECT_EQ(sets[1].role, "footprints");
  EXPECT_TRUE(vg::load_public_datasets(site.parent_path()).empty());
  EXPECT_THROW(vg::load_public_layers(site.parent_path()), std::runtime_error);
}

TEST(PublicSun, TheHouseShadesAndTheTreeLetsLightThroughLeafOff) {
  const auto site = seeded("scene");
  const auto layers = vg::load_public_layers(site);
  const vg::PublicScene scene(layers);
  EXPECT_TRUE(scene.in_building(0.0, -8.0));
  EXPECT_FALSE(scene.in_building(0.0, 0.0));

  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const auto open = scene.light({-20.0, 20.0, 0.1}, up);
  EXPECT_DOUBLE_EQ(open[0], 1.0);
  EXPECT_DOUBLE_EQ(open[1], 1.0);
  EXPECT_DOUBLE_EQ(open[2], 1.0);
  // Low winter sun from the south, from 2 m north of the house: blocked.
  const double e = 26.0 * kPi / 180.0;
  const Eigen::Vector3d south(0.0, -std::cos(e), std::sin(e));
  const auto shaded = scene.light({0.0, -2.0, 0.1}, south);
  EXPECT_DOUBLE_EQ(shaded[0], 0.0);
  EXPECT_DOUBLE_EQ(shaded[2], 0.0);
  // Under the tree: open but for the crown, which leaf-off lets some through.
  const auto tree = scene.light({12.0, 10.0, 0.1}, up);
  EXPECT_DOUBLE_EQ(tree[0], 1.0);
  EXPECT_DOUBLE_EQ(tree[1], 0.0);
  EXPECT_GT(tree[2], 0.0);
  EXPECT_LT(tree[2], 1.0);
  // Below the horizon: no light.
  EXPECT_DOUBLE_EQ(scene.light({-20.0, 20.0, 0.1}, -up)[0], 0.0);
}

TEST(PublicSun, MakesTheSunLayerWithItsLeafOffRange) {
  const auto site = seeded("sun");
  vg::PublicSunConfig config;
  config.sample_radius = 20.0;
  std::ostringstream log;
  const auto sun = vg::make_public_sun_layer(site, config, log);
  EXPECT_GT(sun.cells, 0u);
  EXPECT_GE(sun.open, sun.terrain_and_buildings);
  EXPECT_GE(sun.terrain_and_buildings, sun.leaf_off);
  EXPECT_GE(sun.leaf_off, sun.solid);
  EXPECT_GT(sun.terrain_and_buildings, sun.solid);  // The tree shades.

  const auto dir = site / "layers" / "sun";
  for (const char* f : {"hours_01.asc", "hours_12.asc", "hours_year.asc", "hours_06_leaf_off.asc",
                        "hours_year_leaf_off.asc", "sky_view.asc", "layer.json"}) {
    EXPECT_TRUE(fs::is_regular_file(dir / f)) << f;
  }
  // December: north of the house is in its shade; the open south isn't.
  const auto dec = vg::load_height_map(dir / "hours_12.asc");
  const auto hours = [&](double x, double y) {
    const int c = static_cast<int>(std::floor((x - dec.origin.x()) / dec.cell_size));
    const int r = static_cast<int>(std::floor((y - dec.origin.y()) / dec.cell_size));
    return static_cast<double>(dec.at(c, r));
  };
  EXPECT_LT(hours(0.0, -2.0), 1.0);
  EXPECT_GT(hours(-10.0, -17.0), 6.0);
  const auto year = vg::load_height_map(dir / "hours_year.asc");
  const auto year_off = vg::load_height_map(dir / "hours_year_leaf_off.asc");
  for (std::size_t i = 0; i < year.heights.size(); ++i) {
    if (!std::isnan(year.heights[i])) EXPECT_GE(year_off.heights[i] + 1e-3, year.heights[i]);
  }
}

// (latitude, longitude) of a site-frame point, as the app sends a drawn boundary.
Eigen::Vector2d lat_lon(double x, double y) {
  const auto m = meters_per_degree();
  return {kLat0 + y / m.y(), kLon0 + x / m.x()};
}

TEST(PublicData, SeedsWithTheBoundaryDrawnAndTheImageUnderIt) {
  const auto dir = temp_dir("seed_boundary");
  const Scene s = scene();
  vg::save_lidar_points(dir / "lidar.vgl", s.lidar);
  std::ofstream(dir / "naip.PNG", std::ios::binary) << "not really a png";
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir / "lidar.vgl";
  // A 30 m square drawn clockwise, closed: kept counter-clockwise, unclosed.
  for (const auto& c :
       {Eigen::Vector2d(-15, -15), Eigen::Vector2d(-15, 15), Eigen::Vector2d(15, 15),
        Eigen::Vector2d(15, -15), Eigen::Vector2d(-15, -15)}) {
    input.boundary.push_back(lat_lon(c.x(), c.y()));
  }
  input.imagery = dir / "naip.PNG";
  const auto sw = lat_lon(-25, -25), ne = lat_lon(25, 25);
  input.imagery_bounds = {sw.x(), sw.y(), ne.x(), ne.y()};
  input.imagery_dataset.captured = "2022-05-09";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  const auto site = dir / "site";
  std::ostringstream log;
  vg::seed_site(site, input, config, log);

  // The site's boundary is the one drawn, every vertex the user's.
  const vg::SiteLayers layers = vg::load_site_layers(site);
  ASSERT_EQ(layers.boundary.size(), 4u);
  double area = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    const auto& a = layers.boundary[i].position;
    const auto& b = layers.boundary[(i + 1) % 4].position;
    area += 0.5 * (a.x() * b.y() - b.x() * a.y());
    EXPECT_EQ(layers.boundary[i].edge, vg::BoundaryEdge::Edited);
    EXPECT_NEAR(std::abs(a.x()), 15.0, 1e-3);
  }
  EXPECT_NEAR(area, 900.0, 0.1);  // Counter-clockwise.
  const auto inputs = site / vg::site_file::kPublic / vg::public_file::kInput;
  EXPECT_TRUE(fs::is_regular_file(inputs / "boundary.csv"));

  // The image, kept, and where it lies.
  const auto im = vg::load_public_imagery(site);
  ASSERT_TRUE(im.has_value());
  EXPECT_EQ(im->file, site / vg::site_file::kPublic / "input" / "imagery.png");
  EXPECT_NEAR(im->x0, -25.0, 0.01);
  EXPECT_NEAR(im->x1, 25.0, 0.01);
  EXPECT_NEAR(im->y0, -25.0, 0.01);
  EXPECT_NEAR(im->y1, 25.0, 0.01);
  EXPECT_NEAR(im->north, ne.x(), 1e-9);
  const auto sets = vg::load_public_datasets(site);
  ASSERT_EQ(sets.size(), 2u);  // No footprints given.
  EXPECT_EQ(sets[1].role, "imagery");
  EXPECT_EQ(sets[1].licence, "public domain");
  EXPECT_EQ(sets[1].captured, "2022-05-09");
  EXPECT_EQ(sets[1].file, "input/imagery.png");
  EXPECT_EQ(sets[1].sha256, vg::sha256_hex(dir / "naip.PNG"));

  // The sun is sampled inside the boundary, not round the anchor.
  vg::PublicSunConfig sun_config;
  sun_config.sample_radius = 5.0;
  sun_config.time_step = 7200.0;
  sun_config.sky_azimuths = 4;
  sun_config.sky_elevations = 2;
  const auto sun = vg::make_public_sun_layer(site, sun_config, log);
  EXPECT_GT(sun.cells, 800u);  // About 30 x 30, the edge's cells too.
  EXPECT_LT(sun.cells, 1100u);
  const auto year = vg::load_height_map(site / "layers" / "sun" / "hours_year.asc");
  const auto at = [&](double x, double y) {
    const int c = static_cast<int>(std::floor((x - year.origin.x()) / year.cell_size));
    const int r = static_cast<int>(std::floor((y - year.origin.y()) / year.cell_size));
    return year.at(c, r);
  };
  EXPECT_FALSE(std::isnan(at(12.0, 12.0)));
  EXPECT_TRUE(std::isnan(at(20.0, 20.0)));

  // Seeding again without them takes them away: the site had no walks.
  input.boundary.clear();
  input.imagery.clear();
  vg::seed_site(site, input, config, log);
  EXPECT_TRUE(vg::load_site_layers(site).boundary.empty());
  EXPECT_FALSE(vg::load_public_imagery(site).has_value());
  EXPECT_FALSE(fs::exists(inputs / "boundary.csv"));
  EXPECT_FALSE(fs::exists(inputs / "imagery.png"));
}

TEST(PublicData, RefusesABoundaryItCantUse) {
  const auto dir = temp_dir("seed_bad_boundary");
  vg::save_lidar_points(dir / "lidar.vgl", scene().lidar);
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir / "lidar.vgl";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  std::ostringstream log;
  auto refused = [&](std::vector<Eigen::Vector2d> corners, const std::string& why) {
    input.boundary.clear();
    for (const auto& c : corners) input.boundary.push_back(lat_lon(c.x(), c.y()));
    try {
      vg::seed_site(dir / "site", input, config, log);
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find(why), std::string::npos) << e.what();
      EXPECT_FALSE(fs::exists(dir / "site" / "site.json"));  // Refused before anything's written.
      return;
    }
    ADD_FAILURE() << "accepted a boundary: " << why;
  };
  refused({{0, 0}, {10, 0}}, "3 corners");
  refused({{0, 0}, {10, 0}, {0, 10}, {10, 10}}, "crosses itself");  // A bow tie.
  refused({{0, 0}, {30, 0}, {30, 10}, {0, 10}}, "past the seeded square");
  refused({{0, 0}, {10, 0}, {20, 0}}, "under 1 m^2");
}

TEST(PublicData, SeedsTheSoilTheHardinessZoneAndTheFrostDatesAndSkipsWhatWontRead) {
  const auto dir = temp_dir("soil_zone");
  const Scene s = scene();
  vg::save_lidar_points(dir / "lidar.vgl", s.lidar);
  {
    std::ofstream(dir / "soil.json")
        << R"({"units": [["mukey", "area"], ["1", "1"]],
              "mapunits": [["mukey", "musym", "muname", "mukind", "areaname", "saverest"],
                           ["1", "GQF", "Gilpin-Upshur complex", "Complex", "Test", "9/8/2026 6:28:55 PM"]],
              "ratings": [["mukey", "drclassdcd"], ["1", "Well drained"]],
              "components": [["mukey", "cokey", "compname", "comppct_r", "majcompflag"],
                             ["1", "11", "Gilpin", "45", "Yes"]],
              "horizons": [["cokey", "hzname", "hzdept_r", "hzdepb_r", "ph1to1h2o_r"],
                           ["11", "A", "0", "15", "5.8"]]})";
    // The tile round the anchor (40.5, -79.8): -2.13 F everywhere.
    std::ofstream zone(dir / "zone.json");
    zone << R"({"x0": -80, "y0": 40, "cell": 0.5, "width": 2, "height": 2,
                "values": [-2.13, -2.13, -2.13, -2.13]})";
    // A frost-date cell with a station 1 km from the anchor.
    std::ofstream(dir / "frost.json")
        << R"({"i": 40, "j": -80, "stations": [{"id": "USC1", "name": "NEAR, PA US",
              "lat": 40.509, "lon": -79.8, "elev_m": 230,
              "occurs": {"32": 100}, "last": {"32": [120,116,113,110,106,104,101,98,92]},
              "first": {"32": [291,296,300,303,305,308,311,314,319]}}]})";
  }
  vg::PublicSeedInput input;
  input.latitude = kLat0;
  input.longitude = kLon0;
  input.lidar = dir / "lidar.vgl";
  input.soil = dir / "soil.json";
  input.zone = dir / "zone.json";
  input.frost = dir / "frost.json";
  vg::PublicSeedConfig config;
  config.half_size = 25.0;
  const auto site = dir / "site";
  std::ostringstream log;
  vg::seed_site(site, input, config, log);

  const auto pub = site / vg::site_file::kPublic;
  auto read = [](const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream t;
    t << in.rdbuf();
    return vg::JsonValue::parse(t.str());
  };
  EXPECT_EQ(read(pub / vg::public_file::kZone).string_or("zone", ""), "6b");
  const auto soil = read(pub / vg::public_file::kSoil);
  EXPECT_EQ(soil.find("summary")->string_or("unit", ""), "Gilpin-Upshur complex");
  EXPECT_TRUE(fs::is_regular_file(pub / vg::public_file::kInput / vg::public_file::kInputSoil));
  EXPECT_TRUE(fs::is_regular_file(pub / vg::public_file::kInput / vg::public_file::kInputZone));
  const auto sources = read(pub / vg::public_file::kSources);
  const auto& sets = sources.find("datasets")->as_array();
  ASSERT_EQ(sets.size(), 4u);  // The lidar, the soil, the zone, the frost dates.
  EXPECT_EQ(sets[1].string_or("role", ""), "soil");
  EXPECT_EQ(sets[1].string_or("captured", ""), "9/8/2026");  // The survey's save date.
  EXPECT_EQ(sets[1].string_or("file", ""), "input/soil_sda.json");
  EXPECT_EQ(sets[2].string_or("role", ""), "zone");
  EXPECT_EQ(sets[2].string_or("sha256", ""), vg::sha256_hex(dir / "zone.json"));
  EXPECT_NE(log.str().find("hardiness zone 6b"), std::string::npos) << log.str();
  EXPECT_EQ(sets[3].string_or("role", ""), "frost");
  EXPECT_EQ(sets[3].string_or("file", ""), "input/frost.json");
  const auto frost = read(pub / vg::public_file::kFrost);
  EXPECT_DOUBLE_EQ(frost.find("last")->find("32")->as_array()[4].as_number(), 106);
  EXPECT_EQ(frost.find("stations")->as_array()[0].string_or("name", ""), "NEAR, PA US");
  EXPECT_NE(log.str().find("frost dates from 1 station"), std::string::npos) << log.str();

  // Seeded again with a soil answer that won't read, a tile that misses the site and a
  // cell with no station near: all are skipped, and the last seed's files go.
  std::ofstream(dir / "soil.json") << "{";
  std::ofstream(dir / "zone.json")
      << R"({"x0": 0, "y0": 0, "cell": 1, "width": 1, "height": 1, "values": [5]})";
  std::ofstream(dir / "frost.json") << R"({"stations": [{"id": "FAR", "lat": 45, "lon": -79.8}]})";
  std::ostringstream again;
  vg::seed_site(site, input, config, again);
  EXPECT_FALSE(fs::exists(pub / vg::public_file::kSoil));
  EXPECT_FALSE(fs::exists(pub / vg::public_file::kZone));
  EXPECT_FALSE(fs::exists(pub / vg::public_file::kInput / vg::public_file::kInputSoil));
  EXPECT_EQ(read(pub / vg::public_file::kSources).find("datasets")->as_array().size(), 1u);
  EXPECT_NE(again.str().find("the soil skipped"), std::string::npos) << again.str();
  EXPECT_NE(again.str().find("no value at the site"), std::string::npos) << again.str();
  EXPECT_FALSE(fs::exists(pub / vg::public_file::kFrost));
  EXPECT_FALSE(fs::exists(pub / vg::public_file::kInput / vg::public_file::kInputFrost));
  EXPECT_NE(again.str().find("no station within 100 km"), std::string::npos) << again.str();
}

// ---- Objects: walls, fences and shrubs from dense lidar; taking objects out

namespace {

// Dense ground (16 returns a m^2) over a 40 m square, a solid wall 14 m
// along x at y 5 (1.8 m), a chain-link fence 12 m along y at x -10 (its
// returns a pulse's first of several, all heights), and a shrub 1.2 m in
// radius at (8, -8).
std::vector<vg::LowReturn> low_scene() {
  std::vector<vg::LowReturn> r;
  for (double y = -19.875; y < 20; y += 0.25) {
    for (double x = -19.875; x < 20; x += 0.25) r.push_back({{x, y}, 0.0, true, false});
  }
  for (double x = -8; x <= 6; x += 0.1) {
    r.push_back({{x, 4.95}, 1.8, false, false});
    r.push_back({{x, 5.05}, 1.75, false, false});
  }
  int k = 0;
  for (double y = -12; y <= 0; y += 0.15, ++k) {
    r.push_back({{-10.0, y}, 0.4 + 0.1 * (k % 12), false, true});
  }
  for (double y = -1.2; y <= 1.2; y += 0.2) {
    for (double x = -1.2; x <= 1.2; x += 0.2) {
      const double d = std::hypot(x, y);
      if (d <= 1.2) r.push_back({{8.0 + x, -8.0 + y}, 0.5 + 0.8 * (1.0 - d / 1.2), false, false});
    }
  }
  return r;
}

}  // namespace

TEST(PublicObjects, FindsAWallAFenceAndAShrub) {
  const vg::PublicSeedConfig config;
  const auto found = vg::find_low_objects(low_scene(), 20.0, vg::HeightMap{}, {}, config);
  ASSERT_EQ(found.walls.size(), 2u);
  const vg::PublicWall* wall = nullptr;
  const vg::PublicWall* fence = nullptr;
  for (const auto& w : found.walls) (w.fence ? fence : wall) = &w;
  ASSERT_TRUE(wall && fence);
  EXPECT_NEAR(wall->length(), 14.0, 1.0);
  EXPECT_NEAR(wall->height, 1.8, 0.05);
  EXPECT_NEAR(0.5 * (wall->a.y() + wall->b.y()), 5.0, 0.3);
  EXPECT_LT(wall->first_share, 0.1);
  EXPECT_NEAR(fence->length(), 12.0, 1.0);
  EXPECT_NEAR(0.5 * (fence->a.x() + fence->b.x()), -10.0, 0.3);
  EXPECT_GT(fence->first_share, 0.9);
  ASSERT_EQ(found.shrubs.size(), 1u);
  const auto& shrub = found.shrubs[0];
  EXPECT_NEAR(shrub.center.x(), 8.0, 0.3);
  EXPECT_NEAR(shrub.center.y(), -8.0, 0.3);
  EXPECT_NEAR(shrub.area, kPi * 1.2 * 1.2, 2.0);
  EXPECT_GT(shrub.height, 1.0);
  EXPECT_LT(shrub.height, 1.35);
}

// Walls and fences run with the lots: with every building turned 30 degrees,
// lines along x and y aren't walls (they'd be clutter in line by chance);
// the shrub still is.
TEST(PublicObjects, KeepsOnlyLinesRunningWithTheLots) {
  const vg::PublicSeedConfig config;
  std::vector<Eigen::Vector2d> turned;
  const double a = 30.0 * kPi / 180.0;
  for (const auto& c : {Eigen::Vector2d(-4, -3), Eigen::Vector2d(4, -3), Eigen::Vector2d(4, 3),
                        Eigen::Vector2d(-4, 3)}) {
    turned.emplace_back(14.0 + c.x() * std::cos(a) - c.y() * std::sin(a),
                        14.0 + c.x() * std::sin(a) + c.y() * std::cos(a));
  }
  const auto found = vg::find_low_objects(low_scene(), 20.0, vg::HeightMap{}, {turned}, config);
  EXPECT_TRUE(found.walls.empty());
  EXPECT_EQ(found.shrubs.size(), 1u);
}

TEST(PublicObjects, SparseLidarHasNoWallsButEveryCrownKnowsItsTree) {
  const auto site = seeded("objects_sparse");
  const auto layers = vg::load_public_layers(site);
  EXPECT_TRUE(layers.walls.empty());
  EXPECT_TRUE(layers.shrubs.empty());
  const auto pub = site / vg::site_file::kPublic;
  for (const char* f : {vg::public_file::kWalls, vg::public_file::kShrubs, vg::public_file::kCrowns}) {
    EXPECT_TRUE(fs::is_regular_file(pub / f)) << f;
  }
  ASSERT_EQ(layers.crowns.width, layers.canopy_top.width);
  const auto& c = layers.crowns;
  const int cx = static_cast<int>(std::floor((12.0 - c.origin.x()) / c.cell_size));
  const int cy = static_cast<int>(std::floor((10.0 - c.origin.y()) / c.cell_size));
  EXPECT_EQ(c.at(cx, cy), 1.0f);
  EXPECT_TRUE(std::isnan(c.at(0, 0)));
}

TEST(PublicObjects, RemovedObjectsRoundTrip) {
  const auto dir = temp_dir("objects_removed");
  EXPECT_TRUE(vg::load_removed_objects(dir).empty());
  vg::save_removed_objects(dir, {"tree/2", "wall/1", "tree/2", "building/42"});
  const auto ids = vg::load_removed_objects(dir);
  EXPECT_EQ(ids, (std::vector<std::string>{"building/42", "tree/2", "wall/1"}));
  vg::save_removed_objects(dir, {});
  EXPECT_TRUE(vg::load_removed_objects(dir).empty());
}

// Dense lidar: the scene with the ground four times as dense and a wall
// along y at x -15, west of the anchor. The wall is found, every object is
// in the world with its id, and taking objects out takes their shade along.
TEST(PublicObjects, TakingObjectsOutTakesTheirShadeAlong) {
  Scene s = scene();
  std::vector<vg::LidarPoint> lidar = s.lidar;
  for (double y = -30; y < 30; y += 0.5) {
    for (double x = -30; x < 30; x += 0.5) {
      if (x > -5.5 && x < 5.5 && y > -12.5 && y < -3.5) continue;
      for (const auto& d : {Eigen::Vector2d(0.25, 0), Eigen::Vector2d(0, 0.25),
                            Eigen::Vector2d(0.25, 0.25)}) {
        lidar.push_back(at(x + d.x(), y + d.y(), ground_z(x + d.x()), 2));
      }
    }
  }
  for (double y = -5; y <= 10; y += 0.1) {
    lidar.push_back(at(-15.0, y, ground_z(-15.0) + 1.8, 1));
    lidar.push_back(at(-14.9, y, ground_z(-14.9) + 1.75, 1));
  }
  const auto site = seeded("objects_dense", &lidar);
  auto layers = vg::load_public_layers(site);
  ASSERT_EQ(layers.walls.size(), 1u);
  EXPECT_FALSE(layers.walls[0].fence);
  EXPECT_NEAR(layers.walls[0].length(), 15.0, 1.0);
  ASSERT_EQ(layers.trees.size(), 1u);

  vg::save_public_world(site.parent_path(), vg::build_public_world(layers, {}));
  std::ifstream in(site.parent_path() / vg::public_file::kWorld);
  std::stringstream text;
  text << in.rdbuf();
  const auto world = vg::JsonValue::parse(text.str());
  EXPECT_EQ(world.find("buildings")->as_array()[0].string_or("object", ""), "building/42");
  EXPECT_EQ(world.find("trees")->as_array()[0].string_or("object", ""), "tree/1");
  ASSERT_EQ(world.find("walls")->as_array().size(), 1u);
  EXPECT_EQ(world.find("walls")->as_array()[0].string_or("object", ""), "wall/1");
  EXPECT_EQ(world.find("walls")->as_array()[0].string_or("kind", ""), "wall");

  // Low sun from the west, 1 m east of the wall: in its shade. Straight up
  // under the tree: the crown. In the house: a building.
  const double e = 20.0 * kPi / 180.0;
  const Eigen::Vector3d west(-std::cos(e), 0.0, std::sin(e));
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  {
    const vg::PublicScene scene(layers);
    EXPECT_DOUBLE_EQ(scene.light({-14.0, 2.0, 0.1}, west)[0], 0.0);
    EXPECT_DOUBLE_EQ(scene.light({12.0, 10.0, 0.1}, up)[1], 0.0);
    EXPECT_TRUE(scene.in_building(0.0, -8.0));
  }
  EXPECT_EQ(vg::remove_objects(layers, {"wall/1", "tree/1", "building/42", "shrub/9"}), 3u);
  EXPECT_TRUE(layers.walls.empty());
  EXPECT_TRUE(layers.trees.empty());
  EXPECT_TRUE(layers.buildings.empty());
  {
    const vg::PublicScene scene(layers);
    EXPECT_DOUBLE_EQ(scene.light({-14.0, 2.0, 0.1}, west)[0], 1.0);
    EXPECT_DOUBLE_EQ(scene.light({12.0, 10.0, 0.1}, up)[1], 1.0);
    EXPECT_FALSE(scene.in_building(0.0, -8.0));
  }

  // Through the site: the list saved, the sun made again without them.
  std::ostringstream log;
  vg::make_public_sun_layer(site, vg::PublicSunConfig{}, log);
  const auto before = vg::load_height_map(site / "layers" / "sun" / "hours_year.asc");
  vg::set_removed_objects(site, {"tree/1"}, log);
  EXPECT_EQ(vg::load_removed_objects(site), std::vector<std::string>{"tree/1"});
  const auto after = vg::load_height_map(site / "layers" / "sun" / "hours_year.asc");
  ASSERT_EQ(before.heights.size(), after.heights.size());
  double gained = 0.0;
  for (std::size_t i = 0; i < before.heights.size(); ++i) {
    if (std::isnan(before.heights[i]) || std::isnan(after.heights[i])) continue;
    EXPECT_GE(after.heights[i] + 1e-3, before.heights[i]);
    gained += after.heights[i] - before.heights[i];
  }
  EXPECT_GT(gained, 100.0);
  std::ifstream info(site / "layers" / "sun" / "layer.json");
  std::stringstream info_text;
  info_text << info.rdbuf();
  EXPECT_EQ(vg::JsonValue::parse(info_text.str()).number_or("objects_removed", -1.0), 1.0);
  EXPECT_THROW(vg::set_removed_objects(site.parent_path(), {}, log), std::runtime_error);
}

// A site seeded before the crowns grid: a tree taken out takes the canopy
// within its radius along.
TEST(PublicObjects, ATreeTakenOutOfAnOlderSiteTakesItsCanopyAlong) {
  const auto site = seeded("objects_old");
  fs::remove(site / vg::site_file::kPublic / vg::public_file::kCrowns);
  auto layers = vg::load_public_layers(site);
  ASSERT_EQ(layers.crowns.width, 0);
  ASSERT_EQ(layers.trees.size(), 1u);
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  EXPECT_DOUBLE_EQ(vg::PublicScene(layers).light({12.0, 10.0, 0.1}, up)[1], 0.0);
  EXPECT_EQ(vg::remove_objects(layers, {"tree/1"}), 1u);
  EXPECT_DOUBLE_EQ(vg::PublicScene(layers).light({12.0, 10.0, 0.1}, up)[1], 1.0);
}
