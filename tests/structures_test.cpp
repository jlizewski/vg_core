#include "vg_core/structures.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>

#include "vg_core/semantics.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

// A semantic map of 20 x 20 m in 0.15 m cells, ground everywhere, with
// structure cells where wall(x, y) says.
template <typename Wall>
vg::HeightMap semantic_map(Wall wall) {
  vg::HeightMap m;
  m.cell_size = 0.15;
  m.width = m.height = 134;
  m.origin = Eigen::Vector2d(-10.0, -10.0);
  m.heights.assign(static_cast<std::size_t>(m.width * m.height),
                   static_cast<float>(vg::SemanticClass::Ground));
  for (int y = 0; y < m.height; ++y) {
    for (int x = 0; x < m.width; ++x) {
      const Eigen::Vector2d p = m.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * m.cell_size;
      if (wall(p.x(), p.y())) {
        m.heights[static_cast<std::size_t>(y * m.width + x)] =
            static_cast<float>(vg::SemanticClass::Structure);
      }
    }
  }
  return m;
}

vg::HeightMap flat(double z, float value = 0.0f) {
  vg::HeightMap m;
  m.cell_size = 0.15;
  m.width = m.height = 134;
  m.origin = Eigen::Vector2d(-10.0, -10.0);
  m.heights.assign(static_cast<std::size_t>(m.width * m.height),
                   value == 0.0f ? static_cast<float>(z) : value);
  return m;
}

// An L-shaped wall: along y = 5 from x = -6 to 4, and along x = 4 from y = 5
// down to -3.
bool l_wall(double x, double y) {
  return (std::abs(y - 5.0) < 0.1 && x > -6.0 && x < 4.0) ||
         (std::abs(x - 4.0) < 0.1 && y > -3.0 && y < 5.0);
}

TEST(StructuresTest, FindsAnLShapedWallAsTwoFacades) {
  const auto facades = vg::find_facades(semantic_map(l_wall));
  ASSERT_EQ(facades.size(), 2u);
  EXPECT_EQ(facades[0].id, "f1");
  EXPECT_NEAR(facades[0].length(), 10.0, 0.4);  // The longer one first.
  EXPECT_NEAR(facades[1].length(), 7.7, 0.4);  // The corner went to the first.
  // The first along y = 5, the second along x = 4.
  EXPECT_NEAR(facades[0].a.y(), 5.0, 0.15);
  EXPECT_NEAR(facades[0].b.y(), 5.0, 0.15);
  EXPECT_NEAR(facades[1].a.x(), 4.0, 0.15);
  EXPECT_NEAR(facades[1].b.x(), 4.0, 0.15);

  // Scattered structure cells (a mislabeled chair) aren't a facade.
  const auto specks = vg::find_facades(semantic_map([](double x, double y) {
    return std::hypot(x - 1.0, y + 1.0) < 0.25 || std::hypot(x + 3.0, y - 2.0) < 0.25;
  }));
  EXPECT_TRUE(specks.empty());
}

// Rays from a camera at (x, y, 1.5) to the top of a wall along y = 5 that's
// height(x) tall over ground at z = 0.2.
std::vector<vg::RooflineRay> rays_to_top(double cx, double cy, double (*height)(double)) {
  std::vector<vg::RooflineRay> rays;
  for (double x = -5.5; x <= 3.5; x += 0.1) {
    vg::RooflineRay r;
    r.origin = Eigen::Vector3d(cx, cy, 1.5);
    r.direction = (Eigen::Vector3d(x, 5.0, 0.2 + height(x)) - r.origin).normalized();
    rays.push_back(r);
  }
  return rays;
}

double house(double x) { return x < 0.0 ? 4.0 : 2.5; }  // Eaves, then a lower part.

TEST(StructuresTest, HeightsComeFromRaysOverTheGroundAndFromDepthWhereNoneReach) {
  const auto semantic = semantic_map(l_wall);
  const auto ground = flat(0.2);
  // Depth saw the side wall (x = 4) 1.8 m tall: within its reach.
  auto features = flat(0.0);
  for (int y = 0; y < features.height; ++y) {
    for (int x = 0; x < features.width; ++x) {
      const Eigen::Vector2d p = features.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * features.cell_size;
      if (std::abs(p.x() - 4.0) < 0.1 && p.y() > -3.0 && p.y() < 5.0) {
        features.heights[static_cast<std::size_t>(y * features.width + x)] = 1.8f;
      }
    }
  }
  std::vector<vg::WalkRooflines> walks(2);
  walks[0].walk = "a";
  walks[0].rays = rays_to_top(-1.0, -1.0, house);
  walks[1].walk = "b";
  walks[1].rays = rays_to_top(1.0, 0.0, house);
  vg::StructureConfig config;
  config.min_hits = 3;
  const auto layer = vg::estimate_structures(semantic, ground, features, walks, config);
  ASSERT_EQ(layer.facades.size(), 2u);
  // The front facade (f1, along y = 5): traced, 4 m on its left, 2.5 m on
  // its right, seen by both walks.
  const vg::Facade& front = layer.facades[0];
  const Eigen::Vector2d u = (front.b - front.a).normalized();
  int traced = 0;
  for (const auto& st : layer.stretches[0]) {
    if (st.source != vg::FacadeStretch::Source::Traced) continue;
    ++traced;
    const double x = (front.a + u * 0.5 * (st.s_from + st.s_to)).x();
    if (std::abs(x) < 0.6) continue;  // The step between the two.
    EXPECT_NEAR(st.height, house(x), 0.1) << "at x = " << x;
    EXPECT_EQ(st.walks, 2u);
  }
  EXPECT_GE(traced, 12);
  // The side facade (f2, x = 4): no ray reaches it; depth's height.
  for (const auto& st : layer.stretches[1]) {
    if (st.s_from < 0.5 || st.s_to > layer.facades[1].length() - 0.5) continue;
    EXPECT_EQ(st.source, vg::FacadeStretch::Source::Depth);
    EXPECT_NEAR(st.height, 1.8, 1e-6);
  }
}

TEST(StructuresTest, RaysAreWhereStructureMeetsTheSky) {
  // A 40 x 30 frame looking level along +x (optical z): sky over rows 0-9,
  // a fringe of tree in row 10 on the left half, structure below; on the
  // right half sky meets ground (no roofline).
  vg::DepthFrame f;
  f.intrinsics = {40, 30, 30.0, 30.0, 20.0, 15.0};
  f.depth.assign(40 * 30, 0.0f);
  f.labels.assign(40 * 30, static_cast<std::uint8_t>(vg::SemanticClass::Ground));
  for (int v = 0; v < 30; ++v) {
    for (int u = 0; u < 40; ++u) {
      auto& l = f.labels[f.index(u, v)];
      if (v < 10) {
        l = static_cast<std::uint8_t>(vg::SemanticClass::Sky);
      } else if (u < 20) {
        l = static_cast<std::uint8_t>(v == 10 ? vg::SemanticClass::Tree : vg::SemanticClass::Structure);
      }
    }
  }
  // Camera optical frame: z forward, x right, y down; world: x forward, z up.
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();
  world_from_camera.linear() << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  world_from_camera.translation() = Eigen::Vector3d(0, 0, 1.5);
  vg::RooflineConfig config;
  config.column_stride = 1;
  const auto rays = vg::roofline_rays(f, world_from_camera, config);
  EXPECT_EQ(rays.size(), 20u);  // The left half's columns only.
  for (std::size_t u = 0; u < rays.size(); ++u) {
    const auto& r = rays[u];
    EXPECT_NEAR(r.direction.norm(), 1.0, 1e-9);
    // Row 10 is 5 rows above the center (the sky's edge): looking up by
    // atan(5 / the column's distance from the optical center in pixels).
    const double across = static_cast<double>(u) + 0.5 - 20.0;
    EXPECT_NEAR(std::atan2(r.direction.z(), r.direction.head<2>().norm()),
                std::atan(5.0 / std::hypot(30.0, across)), 1e-6);
    EXPECT_GT(r.direction.x(), 0.0);
  }
  config.gap = 0;  // The tree's fringe: nothing, with no gap allowed.
  EXPECT_TRUE(vg::roofline_rays(f, world_from_camera, config).empty());

  // Saved and read back.
  const auto file = std::filesystem::temp_directory_path() / "vg_rooflines_test.csv";
  vg::save_roofline_rays(rays, file);
  const auto back = vg::load_roofline_rays(file);
  ASSERT_EQ(back.size(), rays.size());
  EXPECT_LT((back[3].direction - rays[3].direction).norm(), 1e-5);
  std::filesystem::remove(file);

  // Moved by a placement: turned with it.
  vg::MapTransform t;
  t.yaw = kPi / 2.0;
  t.translation = Eigen::Vector3d(1.0, 2.0, 0.5);
  const auto moved = vg::to_site(rays[0], t);
  EXPECT_NEAR(moved.origin.x(), 1.0, 1e-9);
  EXPECT_NEAR(moved.origin.z(), 2.0, 1e-9);
  EXPECT_NEAR(moved.direction.y(), rays[0].direction.x(), 1e-9);
}

TEST(StructuresTest, EditsSetAHeightAlongAFacadeOrTakeOneOut) {
  const auto semantic = semantic_map(l_wall);
  const auto ground = flat(0.2);
  const auto features = flat(0.0);
  // The front wall (y = 5) is 3 m at x = -6 rising to 5 m at x = 4 (a
  // gable seen from the side), by hand; the side wall (x = 4) isn't a
  // structure at all (a hedge).
  vg::GroundEdit height;
  height.id = "edit-1";
  height.kind = vg::GroundEdit::Kind::StructureHeight;
  height.polygon = {{-6.0, 5.1}, {4.0, 5.1}};
  height.heights = {3.0, 5.0};
  vg::GroundEdit hedge;
  hedge.id = "edit-2";
  hedge.kind = vg::GroundEdit::Kind::NotStructure;
  hedge.polygon = {{3.0, -4.0}, {5.0, -4.0}, {5.0, 4.6}, {3.0, 4.6}};
  const auto layer = vg::estimate_structures(semantic, ground, features, {}, {}, {height, hedge});
  ASSERT_EQ(layer.facades.size(), 1u);
  ASSERT_EQ(layer.removed.size(), 1u);
  const vg::Facade& front = layer.facades[0];
  const Eigen::Vector2d u = (front.b - front.a).normalized();
  for (const auto& st : layer.stretches[0]) {
    EXPECT_EQ(st.source, vg::FacadeStretch::Source::Edited);
    EXPECT_EQ(st.edit, "edit-1");
    const double x = (front.a + u * 0.5 * (st.s_from + st.s_to)).x();
    EXPECT_NEAR(st.height, 3.0 + 0.2 * (x + 6.0), 0.05) << "at x = " << x;
  }

  // Kept in edits.csv with their heights.
  const auto file = std::filesystem::temp_directory_path() / "vg_structure_edits_test.csv";
  vg::save_ground_edits({height, hedge}, file);
  const auto back = vg::load_ground_edits(file);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_EQ(back[0].kind, vg::GroundEdit::Kind::StructureHeight);
  ASSERT_EQ(back[0].heights.size(), 2u);
  EXPECT_DOUBLE_EQ(back[0].heights[1], 5.0);
  EXPECT_EQ(back[1].kind, vg::GroundEdit::Kind::NotStructure);
  EXPECT_TRUE(back[1].heights.empty());
  std::filesystem::remove(file);
}

TEST(StructuresTest, StationsStandBackFromWhatsUnknownOnTheSitesGround) {
  // The L-shaped wall with no rays and no depth: all unknown. The site's
  // ground is south of the front wall (y < 5) and west of the side wall
  // (x < 4); beyond them is outside.
  const auto layer =
      vg::estimate_structures(semantic_map(l_wall), flat(0.2), flat(0.0), {}, {}, {});
  ASSERT_EQ(layer.facades.size(), 2u);
  vg::HeightMap state = flat(0.0);
  for (int y = 0; y < state.height; ++y) {
    for (int x = 0; x < state.width; ++x) {
      const Eigen::Vector2d p =
          state.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * state.cell_size;
      state.heights[static_cast<std::size_t>(y * state.width + x)] = static_cast<float>(
          p.y() < 4.8 && p.x() < 3.8 ? vg::GroundState::Measured : vg::GroundState::Outside);
    }
  }
  const auto stations = vg::plan_stations(layer, state);
  // The front wall (10 m) in runs of at most 6 m: two; the side (7.7 m): two.
  ASSERT_EQ(stations.size(), 4u);
  for (const auto& s : stations) {
    EXPECT_EQ(s.reason, "unknown");
    EXPECT_LT(s.position.y(), 4.8);  // On the site's side, on its ground.
    EXPECT_LT(s.position.x(), 3.8);
    EXPECT_NEAR(s.distance, 4.0, 1.5);  // As far back as it's assumed tall.
    EXPECT_NEAR(s.look_up, std::atan2(4.0 - 1.5, s.distance), 1e-9);
    if (s.facade == "f1") {
      EXPECT_NEAR(s.heading, kPi / 2.0, 0.3);  // Looking north at the front wall.
    } else {
      EXPECT_NEAR(s.heading, 0.0, 0.3);  // Looking east at the side wall.
    }
  }
  EXPECT_EQ(stations[0].id, "s1");

  // Traced by two walks, tightly: nothing to do there.
  std::vector<vg::WalkRooflines> walks(2);
  walks[0].walk = "a";
  walks[0].rays = rays_to_top(-1.0, -1.0, house);
  walks[1].walk = "b";
  walks[1].rays = rays_to_top(1.0, 0.0, house);
  vg::StructureConfig config;
  config.min_hits = 3;
  const auto traced = vg::estimate_structures(semantic_map(l_wall), flat(0.2), flat(0.0), walks,
                                              config, {});
  for (const auto& s : vg::plan_stations(traced, state)) {
    EXPECT_NE(s.facade, "f1") << "a station for the traced front wall, " << s.s_from << "-"
                              << s.s_to << " m: " << s.reason;
  }
}

TEST(StructuresTest, LiveRooflinesTraceAFacadeInTheSessionsWorld) {
  // The L-shaped wall, all unknown, its site 90 degrees turned from the
  // session's world and shifted.
  auto layer = vg::estimate_structures(semantic_map(l_wall), flat(0.2), flat(0.0), {}, {}, {});
  vg::MapTransform site_from_world;
  site_from_world.yaw = kPi / 2.0;
  site_from_world.translation = Eigen::Vector3d(1.0, 2.0, 0.0);
  vg::LiveRooflines live(layer, {}, flat(0.2), site_from_world);
  // A stretch's base, back in the site, is on its facade, on the ground.
  const auto& before = live.stretches();
  ASSERT_FALSE(before.empty());
  const Eigen::Vector3d base = site_from_world.apply(before[0].from);
  EXPECT_NEAR(base.z(), 0.2, 1e-6);
  EXPECT_EQ(before[0].live_hits, 0u);

  // A camera at the site's (0, 0), 1.5 m up, looking north (site +y) at
  // the front wall 5 m away: sky over rows 0-9, structure below. The ray at
  // the image's middle rises atan(5 / 30): it meets the wall's plane
  // 5 tan(that) above the camera.
  vg::DepthFrame f;
  f.intrinsics = {40, 30, 30.0, 30.0, 20.0, 15.0};
  f.depth.assign(40 * 30, 0.0f);
  f.labels.assign(40 * 30, static_cast<std::uint8_t>(vg::SemanticClass::Structure));
  for (int v = 0; v < 10; ++v) {
    for (int u = 0; u < 40; ++u) f.labels[f.index(u, v)] = static_cast<std::uint8_t>(vg::SemanticClass::Sky);
  }
  // Optical frame (z forward, x right, y down) to the site: forward +y,
  // right +x, down -z.
  Eigen::Isometry3d site_from_camera = Eigen::Isometry3d::Identity();
  site_from_camera.linear() << 1, 0, 0, 0, 0, 1, 0, -1, 0;
  site_from_camera.translation() = Eigen::Vector3d(0.0, 0.0, 1.5);
  Eigen::Isometry3d world_from_site = Eigen::Isometry3d::Identity();
  const vg::MapTransform w = site_from_world.inverse();
  world_from_site.linear() = Eigen::AngleAxisd(w.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  world_from_site.translation() = w.translation;
  live.add_frame(f, world_from_site * site_from_camera);
  EXPECT_GT(live.rays(), 10u);
  const double expected = 1.5 + 5.0 * (5.0 / 30.0) - 0.2;
  bool near_middle = false;
  for (const auto& st : live.stretches()) {
    if (st.live_hits == 0) continue;
    // Off the middle the rays rise less (farther columns), and meet the wall
    // farther: within a few cm of the middle's.
    EXPECT_NEAR(st.live_height, expected, 0.1);
    const Eigen::Vector3d a = site_from_world.apply(st.from);
    near_middle = near_middle || std::abs(a.x()) < 0.6;
  }
  EXPECT_TRUE(near_middle);
}

}  // namespace

namespace {

// A house wall along y = 5 from x = -8 to 0, 4.2 m tall; a deck's edge
// along y = 5 from x = 2 to 7: posts every 1.5 m from the ground, then
// floor and railing from 1.7 to 3.0 m. As one walk's occupied voxel centres.
std::vector<Eigen::Vector3d> house_and_deck() {
  std::vector<Eigen::Vector3d> v;
  for (double x = -8.0; x <= 0.0; x += 0.05) {
    for (double z = 0.0; z <= 4.2; z += 0.05) v.emplace_back(x, 5.05, z);
  }
  for (double x = 2.0; x <= 7.0; x += 0.05) {
    const bool post = std::fmod(x - 2.0 + 1e-6, 1.5) < 0.1;
    for (double z = 0.0; z <= 3.0; z += 0.05) {
      if (z >= 1.7 || post) v.emplace_back(x, 5.05, z);
    }
  }
  return v;
}

// Roofline rays from cameras walking along y = 2 (1.5 m up), each to the
// house wall's top edge at (x, 5, 4.2) for x along the wall.
vg::WalkRooflines rays_to_the_eave() {
  vg::WalkRooflines w;
  w.walk = "wall_walk";
  for (double cx = -9.0; cx <= 1.0; cx += 0.5) {
    for (double tx = cx - 2.0; tx <= cx + 2.0; tx += 0.25) {
      if (tx < -8.0 || tx > 0.0) continue;
      vg::RooflineRay r;
      r.origin = Eigen::Vector3d(cx, 2.0, 1.5);
      r.direction = (Eigen::Vector3d(tx, 5.0, 4.2) - r.origin).normalized();
      w.rays.push_back(r);
    }
  }
  return w;
}

}  // namespace

// Structures part 2 (S1): walls from the 3D map, a deck told from a wall.
TEST(StructuresTest, WallsFromTheMapsColumnsTellADeckFromAWall) {
  const vg::HeightMap ground = flat(0.0);
  const vg::WallColumns columns = vg::wall_columns({house_and_deck()}, ground);
  const std::vector<vg::Facade> walls = vg::find_walls(columns, {});
  ASSERT_EQ(walls.size(), 2u);
  // Longest first: the house's wall, then the deck's edge, both along y = 5.
  EXPECT_NEAR(walls[0].length(), 8.0, 0.4);
  EXPECT_NEAR(walls[0].a.y(), 5.05, 0.15);
  EXPECT_NEAR(walls[0].b.y(), 5.05, 0.15);
  EXPECT_EQ(walls[0].kind, vg::Facade::Kind::Wall);
  EXPECT_NEAR(walls[1].length(), 5.0, 0.4);
  EXPECT_EQ(walls[1].kind, vg::Facade::Kind::Raised);
  EXPECT_LT(walls[1].fill_low, walls[1].fill_mid);
  EXPECT_STREQ(vg::facade_kind_name(walls[1].kind), "raised");
  // Plant cells aren't walls.
  const vg::HeightMap plants = flat(0.0, static_cast<float>(vg::SemanticClass::Plant));
  EXPECT_TRUE(vg::find_walls(columns, plants).empty());
}

// Structures part 2 (S2): the eave from depth's top where it reaches, the
// stretch carved where rays passed over the wall from its front.
TEST(StructuresTest, AWallsEaveFromDepthsTopWithRaysOverIt) {
  const vg::HeightMap ground = flat(0.0);
  const vg::WallColumns columns = vg::wall_columns({house_and_deck()}, ground);
  std::vector<vg::Facade> walls = vg::find_walls(columns, {});
  ASSERT_FALSE(walls.empty());
  walls.resize(1);  // The house.
  const vg::StructureLayer layer =
      vg::estimate_structures(walls, ground, {}, {rays_to_the_eave()}, {}, {}, &columns);
  ASSERT_EQ(layer.facades.size(), 1u);
  std::size_t carved = 0;
  for (const vg::FacadeStretch& st : layer.stretches[0]) {
    if (st.source != vg::FacadeStretch::Source::Carved) continue;
    ++carved;
    EXPECT_NEAR(st.height, 4.2, 0.15) << st.s_from;
    EXPECT_GE(st.rays, 10u);
  }
  EXPECT_GE(carved, 8u);
  // Without the columns, the carved eave alone (over the wall's line).
  const vg::StructureLayer carved_only =
      vg::estimate_structures(walls, ground, {}, {rays_to_the_eave()});
  for (const vg::FacadeStretch& st : carved_only.stretches[0]) {
    if (st.source == vg::FacadeStretch::Source::Carved) {
      EXPECT_NEAR(st.height, 4.2, 0.35) << st.s_from;
    }
  }
}

// The site's ground south of y = 4.8 and west of x = 3.8 (the L wall's
// inside), outside beyond.
vg::HeightMap inside_the_l() {
  vg::HeightMap state = flat(0.0);
  for (int y = 0; y < state.height; ++y) {
    for (int x = 0; x < state.width; ++x) {
      const Eigen::Vector2d p =
          state.origin + (Eigen::Vector2d(x, y) + Eigen::Vector2d::Constant(0.5)) * state.cell_size;
      state.heights[static_cast<std::size_t>(y * state.width + x)] = static_cast<float>(
          p.y() < 4.8 && p.x() < 3.8 ? vg::GroundState::Measured : vg::GroundState::Outside);
    }
  }
  return state;
}

// Structures part 2 (S3): the wall walk, 3 m out along what still needs seeing.
TEST(StructuresTest, AWallWalkRunsAlongTheWallsOnTheSitesSide) {
  const auto layer =
      vg::estimate_structures(semantic_map(l_wall), flat(0.2), flat(0.0), {}, {}, {});
  ASSERT_EQ(layer.facades.size(), 2u);
  const auto legs = vg::plan_wall_walk(layer, inside_the_l(), flat(0.2));
  ASSERT_EQ(legs.size(), 2u);  // The corner's ends are too far apart to join.
  EXPECT_EQ(legs[0].facade, "f1");  // The longer first.
  EXPECT_GT(legs[0].length(), 9.0);
  EXPECT_GT(legs[1].length(), 6.0);
  for (const auto& leg : legs) {
    for (const auto& p : leg.points) {
      EXPECT_LT(p.y(), 4.8);  // On the site's side, on its ground.
      EXPECT_LT(p.x(), 3.8);
      EXPECT_NEAR(p.z(), 0.2, 1e-6);
      if (leg.facade == "f1") {
        EXPECT_NEAR(p.y(), 2.0, 0.15);
      } else {
        EXPECT_NEAR(p.x(), 1.0, 0.15);
      }
    }
  }

  // Saved and read back by the site's loader.
  const auto dir = std::filesystem::temp_directory_path() / "vg_wall_walk_test";
  std::filesystem::create_directories(dir / vg::structure_layer_file::kDir);
  {
    std::ofstream out(dir / vg::structure_layer_file::kDir / vg::structure_layer_file::kWallWalk);
    out << "leg,facade,x,y,z\n1,f1,0,2,0.2\n1,f1,1,2,0.2\n2,f2,1,1,0.2\n2,f2,1,0,0.2\n";
  }
  const auto back = vg::load_wall_walk(dir);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_EQ(back[1].facade, "f2");
  EXPECT_NEAR(back[0].length(), 1.0, 1e-9);
  std::filesystem::remove_all(dir);
  EXPECT_TRUE(vg::load_wall_walk(dir).empty());
}

// With no walls from the 3D maps: the boundary's structure edges along the
// facades, 3 m inside, turning the inside corner 3 m from both walls.
TEST(StructuresTest, AWallWalkFollowsTheBoundaryWithNoWallsFromTheMaps) {
  const auto layer =
      vg::estimate_structures(semantic_map(l_wall), flat(0.2), flat(0.0), {}, {}, {});
  // Counter-clockwise round (-8, -5) .. (3.7, 4.7), every 0.5 m; the top and
  // right edges (along the walls) are structure, the rest ground's end.
  std::vector<vg::BoundaryVertex> boundary;
  auto edge = [&](Eigen::Vector2d a, Eigen::Vector2d b, vg::BoundaryEdge kind) {
    const int steps = static_cast<int>(std::round((b - a).norm() / 0.5));
    for (int i = 0; i < steps; ++i) {
      vg::BoundaryVertex v;
      v.position = a + (b - a) * (static_cast<double>(i) / steps);
      v.edge = kind;
      boundary.push_back(v);
    }
  };
  edge({-8.0, -5.0}, {3.7, -5.0}, vg::BoundaryEdge::GroundEnd);
  edge({3.7, -5.0}, {3.7, 4.7}, vg::BoundaryEdge::Structure);
  edge({3.7, 4.7}, {-8.0, 4.7}, vg::BoundaryEdge::Structure);
  edge({-8.0, 4.7}, {-8.0, -5.0}, vg::BoundaryEdge::GroundEnd);
  const auto legs = vg::plan_boundary_walk(boundary, layer, inside_the_l(), flat(0.2));
  ASSERT_EQ(legs.size(), 1u);  // Round the corner in one.
  EXPECT_EQ(legs[0].facade, "boundary+boundary");
  EXPECT_GT(legs[0].length(), 10.0);
  for (const auto& p : legs[0].points) {
    // 3 m inside the nearer of the two walls' edges.
    const double from_walls = std::min(4.7 - p.y(), 3.7 - p.x());
    EXPECT_GT(from_walls, 2.3) << p.transpose();
    EXPECT_LT(from_walls, 3.3) << p.transpose();
  }
  // Clockwise, the same path.
  std::reverse(boundary.begin(), boundary.end());
  const auto cw = vg::plan_boundary_walk(boundary, layer, inside_the_l(), flat(0.2));
  ASSERT_EQ(cw.size(), 1u);
  EXPECT_NEAR(cw[0].length(), legs[0].length(), 0.5);
  // No facades near it: nothing.
  EXPECT_TRUE(vg::plan_boundary_walk(boundary, {}, inside_the_l(), flat(0.2)).empty());
}
