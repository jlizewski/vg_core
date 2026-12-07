#include "vg_core/garden.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

#include "vg_core/height_map_io.hpp"

namespace fs = std::filesystem;
using vg::garden::Polygon;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// A grid of n x n cells of `cell` m from the origin, each valued f(x, y)
// (cell indices).
template <typename F>
vg::HeightMap grid(int n, double cell, F f) {
  vg::HeightMap g;
  g.origin = {0.0, 0.0};
  g.cell_size = cell;
  g.width = g.height = n;
  g.heights.resize(static_cast<std::size_t>(n * n));
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) g.heights[static_cast<std::size_t>(y * n + x)] = static_cast<float>(f(x, y));
  }
  return g;
}

Polygon box(double x0, double y0, double x1, double y1) {
  return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
}

class GardenTest : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() /
            ("vg_garden_test_" +
             std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(root_);
    fs::create_directories(root_);
  }
  void TearDown() override { fs::remove_all(root_); }
  fs::path root_;
};

TEST(GardenPolygon, AreaInsideAndText) {
  const Polygon square = box(0, 0, 2, 1);
  EXPECT_DOUBLE_EQ(vg::garden::area(square), 2.0);
  EXPECT_TRUE(vg::garden::contains(square, {1.0, 0.5}));
  EXPECT_FALSE(vg::garden::contains(square, {2.5, 0.5}));
  EXPECT_EQ(vg::garden::format_polygon(square), "0 0;2 0;2 1;0 1");
  EXPECT_EQ(vg::garden::parse_polygon("0 0; 2 0;2 1;0 1;"), square);
  EXPECT_THROW(vg::garden::parse_polygon("0 0;2;2 1"), std::invalid_argument);
}

TEST(GardenSummary, CellsCountByTheirShareInside) {
  // 0.5 m cells valued by their column: 0, 1, 2, ...
  const auto g = grid(10, 0.5, [](int x, int) { return x; });
  // Columns 2 and 3 fully (1.0-2.0 m), rows 0-3.
  auto s = vg::garden::summarize(g, box(1.0, 0.0, 2.0, 2.0));
  EXPECT_DOUBLE_EQ(s.area_m2, 2.0);
  EXPECT_DOUBLE_EQ(s.coverage, 1.0);
  EXPECT_DOUBLE_EQ(s.mean, 2.5);
  EXPECT_DOUBLE_EQ(s.min, 2.0);
  EXPECT_DOUBLE_EQ(s.max, 3.0);
  // Half of column 2 and all of column 3: column 3 counts twice as much.
  s = vg::garden::summarize(g, box(1.25, 0.0, 2.0, 2.0));
  EXPECT_NEAR(s.mean, (2.0 * 0.5 + 3.0 * 1.0) / 1.5, 1e-9);
  EXPECT_DOUBLE_EQ(s.p90, 3.0);
  // Half of it without data: half covered.
  const auto holes = grid(10, 0.5, [](int x, int) { return x < 3 ? kNaN : 1.0; });
  s = vg::garden::summarize(holes, box(1.0, 0.0, 2.0, 2.0));
  EXPECT_NEAR(s.coverage, 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(s.mean, 1.0);
  // Off the grid: nothing.
  EXPECT_FALSE(vg::garden::summarize(g, box(20, 20, 21, 21)).has_data());
}

TEST_F(GardenTest, ThePlacesAreTheirEditLogReplayed) {
  {
    auto garden = vg::garden::Garden::open(root_);
    EXPECT_TRUE(garden.places().empty());
    vg::garden::Place bed;
    bed.name = "Bed 1, by the \"old\" fence";
    bed.kind = "raised_bed";
    bed.outline = {{0, 0}, {0, 1}, {2, 1}, {2, 0}};  // Clockwise: turned round.
    EXPECT_EQ(garden.add_place(bed, "2026-12-06T10:00:00Z"), "p1");
    vg::garden::Place pot;
    pot.name = "Pot";
    pot.kind = "container";
    pot.outline = box(3, 3, 3.3, 3.3);
    EXPECT_EQ(garden.add_place(pot), "p2");
    vg::garden::PlaceChange change;
    change.height = 0.35;
    change.group = "back";
    garden.set_place("p1", change);
    garden.end_place("p2", "2026-12-07T09:00:00Z");
    // Bad changes throw and write nothing.
    pot.kind = "pond";
    EXPECT_THROW(garden.add_place(pot), std::invalid_argument);
    pot.kind = "container";
    pot.outline = {{0, 0}, {1, 1}};
    EXPECT_THROW(garden.add_place(pot), std::invalid_argument);
    EXPECT_THROW(garden.set_place("p9", change), std::invalid_argument);
    EXPECT_THROW(garden.set_place("p2", change), std::invalid_argument);  // Ended.
  }
  // A line torn by a kill, at the end: skipped.
  std::ofstream(root_ / "garden" / "edits.csv", std::ios::app) << "5,2026-12-08T00:00:00Z,set_pla";
  const auto garden = vg::garden::Garden::open(root_);
  ASSERT_EQ(garden.places().size(), 2u);
  const auto* bed = garden.find("p1");
  ASSERT_NE(bed, nullptr);
  EXPECT_EQ(bed->name, "Bed 1, by the \"old\" fence");
  EXPECT_EQ(bed->kind, "raised_bed");
  EXPECT_EQ(bed->group, "back");
  ASSERT_TRUE(bed->height.has_value());
  EXPECT_DOUBLE_EQ(*bed->height, 0.35);
  EXPECT_GT(vg::garden::area(bed->outline), 0.0);  // Counter-clockwise.
  EXPECT_EQ(bed->created, "2026-12-06T10:00:00Z");
  EXPECT_TRUE(bed->active());
  EXPECT_EQ(garden.find("p2")->ended, "2026-12-07T09:00:00Z");
  ASSERT_EQ(garden.active().size(), 1u);
  // Ids are never reused: the next is p3, and clearing works.
  auto again = vg::garden::Garden::open(root_);
  vg::garden::Place third;
  third.name = "Border";
  third.outline = box(0, 5, 4, 5.5);
  EXPECT_EQ(again.add_place(third), "p3");
  vg::garden::PlaceChange clear;
  clear.height = std::optional<double>();
  clear.group = "";
  again.set_place("p1", clear);
  const auto reread = vg::garden::Garden::open(root_);
  EXPECT_FALSE(reread.find("p1")->height.has_value());
  EXPECT_TRUE(reread.find("p1")->group.empty());
  EXPECT_EQ(reread.places().size(), 3u);
}

TEST_F(GardenTest, APlacesSummaryOverTheSitesLayers) {
  // 0.25 m cells, 40 x 40 (10 m). Sun: 8 h a day on the left half, 2 on the
  // right; the year 365 times that. Ground measured everywhere, rising 0.1 m
  // per metre toward +x; the surface over it 0.4 m higher inside the raised
  // bed.
  const double cell = 0.25;
  const int n = 40;
  fs::create_directories(root_ / "layers" / "sun");
  fs::create_directories(root_ / "layers" / "ground");
  fs::create_directories(root_ / "current");
  const auto sunny = [&](int x) { return x < n / 2 ? 8.0 : 2.0; };
  for (int m = 1; m <= 12; ++m) {
    std::ostringstream name;
    name << "hours_" << (m < 10 ? "0" : "") << m << ".asc";
    vg::save_height_map(grid(n, cell, [&](int x, int) { return sunny(x); }),
                        root_ / "layers" / "sun" / name.str());
  }
  vg::save_height_map(grid(n, cell, [&](int x, int) { return 365.0 * sunny(x); }),
                      root_ / "layers" / "sun" / "hours_year.asc");
  vg::save_height_map(grid(n, cell, [](int, int) { return 0.7; }),
                      root_ / "layers" / "sun" / "sky_view.asc");
  std::ofstream(root_ / "layers" / "sun" / "layer.json")
      << "{\n  \"assumes\": \"clear sky\"\n}\n";
  vg::save_height_map(grid(n, cell, [](int, int) { return 1.0; }),
                      root_ / "layers" / "ground" / "state.asc");
  const auto ground_z = [&](int x) { return 0.1 * (x + 0.5) * cell; };
  vg::save_height_map(grid(n, cell, [&](int x, int) { return ground_z(x); }),
                      root_ / "layers" / "ground" / "ground.asc");
  const Polygon raised = box(1.0, 1.0, 3.0, 2.0);
  vg::save_height_map(grid(n, cell,
                           [&](int x, int y) {
                             const Eigen::Vector2d c((x + 0.5) * cell, (y + 0.5) * cell);
                             return ground_z(x) + (vg::garden::contains(raised, c) ? 0.4 : 0.0);
                           }),
                      root_ / "current" / "surface.asc");

  vg::garden::Place bed;
  bed.id = "p1";
  bed.name = "Raised bed";
  bed.outline = raised;
  const auto s = vg::garden::summarize_place(root_, bed);
  EXPECT_DOUBLE_EQ(s.area_m2, 2.0);
  EXPECT_EQ(s.sun_class, "full_sun");
  EXPECT_EQ(s.status, "mapped");
  EXPECT_DOUBLE_EQ(s.sun_months[5].p50, 8.0);
  EXPECT_DOUBLE_EQ(s.sun_year.p50, 365.0 * 8.0);
  EXPECT_NEAR(s.sky_view.mean, 0.7, 1e-6);
  EXPECT_EQ(s.sun_assumes, "clear sky");
  EXPECT_NEAR(s.ground[1], 1.0, 1e-9);  // All measured.
  ASSERT_TRUE(s.raised_m.has_value());
  EXPECT_NEAR(*s.raised_m, 0.4, 0.08);
  EXPECT_NEAR(s.slope_deg, std::atan(0.1) * 180.0 / 3.14159265358979323846, 0.1);
  EXPECT_NEAR(std::abs(s.downhill_deg), 180.0, 0.5);  // Down toward -x.

  // Across the sunny and the shady halves: the spread shows it.
  vg::garden::Place across;
  across.id = "p2";
  across.outline = box(3.0, 5.0, 7.0, 6.0);
  const auto a = vg::garden::summarize_place(root_, across);
  EXPECT_DOUBLE_EQ(a.sun_year.p10, 365.0 * 2.0);
  EXPECT_DOUBLE_EQ(a.sun_year.p90, 365.0 * 8.0);
  EXPECT_FALSE(a.raised_m.has_value() && std::abs(*a.raised_m) > 0.05);
  // Half off the layers: partly mapped; off them: unmapped, no class.
  vg::garden::Place edge;
  edge.outline = box(8.0, 8.0, 12.0, 9.0);
  const auto e = vg::garden::summarize_place(root_, edge);
  EXPECT_EQ(e.status, "partly_mapped");
  EXPECT_NEAR(e.ground[0], 0.5, 1e-9);
  vg::garden::Place away;
  away.outline = box(20, 20, 21, 21);
  const auto o = vg::garden::summarize_place(root_, away);
  EXPECT_EQ(o.status, "unmapped");
  EXPECT_TRUE(o.sun_class.empty());

  // Every active place's summary, to garden/summaries.json.
  auto garden = vg::garden::Garden::open(root_);
  bed.id.clear();
  garden.add_place(bed);
  const auto all = vg::garden::write_summaries(garden);
  ASSERT_EQ(all.size(), 1u);
  std::ifstream json(root_ / "garden" / "summaries.json");
  std::stringstream text;
  text << json.rdbuf();
  EXPECT_NE(text.str().find("\"sun_class\": \"full_sun\""), std::string::npos) << text.str();
  const auto at = text.str().find("\"raised_m\": ");
  ASSERT_NE(at, std::string::npos) << text.str();
  EXPECT_NEAR(std::stod(text.str().substr(at + 12)), 0.4, 0.01);
}

}  // namespace
