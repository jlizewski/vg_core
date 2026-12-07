#pragma once

// The garden model (milestone M2, docs/design/garden-model.md): the
// gardener's places (beds, containers, borders) in the site frame, stored
// with the site as an edit log, and summarized over the site's layers.
//
//   site/garden/edits.csv      every change, in order (the store)
//   site/garden/summaries.json each active place's summary, as last made
//
// The log is the store: each change is one line appended (add_place,
// set_place, end_place); the garden is the log replayed. A line torn by a
// kill is skipped on reading; every earlier change stands. Nothing is
// overwritten, so history comes free.

#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/height_map.hpp"

namespace vg::garden {

// A polygon in the site frame (m), counter-clockwise.
using Polygon = std::vector<Eigen::Vector2d>;

// Its area (m^2, positive for counter-clockwise), and whether p is inside.
double area(const Polygon& polygon);
bool contains(const Polygon& polygon, const Eigen::Vector2d& p);

// "x y;x y;..." both ways (as the site's edits). parse_polygon throws
// std::invalid_argument on a bad one.
std::string format_polygon(const Polygon& polygon);
Polygon parse_polygon(const std::string& text);

// What a place is. Unknown names are an error.
inline constexpr std::array<const char*, 8> kPlaceKinds = {
    "in_ground_bed", "raised_bed", "container", "grow_bag",
    "lawn",          "border",     "tree_area", "other"};
bool is_place_kind(const std::string& kind);

struct Place {
  std::string id;  // "p1", "p2", ...: stable, never reused.
  std::string name;
  std::string kind = "in_ground_bed";
  std::string group;  // "front", "back": for the app to filter by; may be empty.
  Polygon outline;
  // A raised bed's or a container's rim over the ground (m), as the user
  // gave or confirmed it.
  std::optional<double> height;
  std::string note;
  std::string created;  // UTC, "YYYY-MM-DDTHH:MM:SSZ".
  std::string ended;    // Empty while the place exists.

  bool active() const { return ended.empty(); }
};

// A change to a place: the fields given are set, the rest kept. height set
// to an empty optional clears it.
struct PlaceChange {
  std::optional<std::string> name, kind, group, note;
  std::optional<Polygon> outline;
  std::optional<std::optional<double>> height;
};

class Garden {
 public:
  // The garden of the site in site_dir (empty if it has none yet). Throws
  // std::runtime_error if its log can't be read.
  static Garden open(const std::filesystem::path& site_dir);

  // Every place the log has made, in the order added, ended ones too.
  const std::vector<Place>& places() const { return places_; }
  std::vector<Place> active() const;
  const Place* find(const std::string& id) const;

  // Each appends to the log and applies. time: UTC, empty for now. Throw
  // std::invalid_argument for a bad change (an unknown place or kind, an
  // outline under 3 points or with no area) and std::runtime_error if the
  // log can't be written.
  std::string add_place(Place place, const std::string& time = "");
  void set_place(const std::string& id, const PlaceChange& change, const std::string& time = "");
  void end_place(const std::string& id, const std::string& time = "");

  const std::filesystem::path& site_dir() const { return site_dir_; }

 private:
  explicit Garden(std::filesystem::path site_dir) : site_dir_(std::move(site_dir)) {}
  void append(const std::vector<std::string>& fields);
  void apply(const std::vector<std::string>& fields, bool strict);

  std::filesystem::path site_dir_;
  std::vector<Place> places_;
  int next_ = 1;
  long sequence_ = 0;
};

// A grid reduced over a polygon in the same frame: cells count by the share
// of their area inside it.
struct Summary {
  double mean = 0.0, min = 0.0, max = 0.0;
  double p10 = 0.0, p50 = 0.0, p90 = 0.0;  // Spread across the place.
  double coverage = 0.0;  // Share of the polygon's area with data, 0..1.
  double area_m2 = 0.0;   // The polygon's.
  // The 1-based visits (current/visit.asc) of the newest and oldest data in
  // it; 0 without a visit grid or data.
  int newest_visit = 0, oldest_visit = 0;
  bool has_data() const { return coverage > 0.0; }
};
Summary summarize(const HeightMap& grid, const Polygon& outline,
                  const HeightMap* visit = nullptr);

// A place's summary over the site's layers as they are (decision 7 of the
// design: under half the place mapped by the sun layer, no hours are shown;
// under 80%, they're marked partly mapped).
struct PlaceSummary {
  std::string place;
  double area_m2 = 0.0;
  // Hours of direct sun on each month's 15th, over the year, and the sky
  // view; empty (no data) without a sun layer.
  std::array<Summary, 12> sun_months{};
  Summary sun_year, sky_view;
  // "full_sun" (6 h a day or more over the year, by the median), "part_sun"
  // (3 to 6), "shade"; empty without the sun.
  std::string sun_class;
  // "mapped", "partly_mapped" or "unmapped": how far to trust the hours.
  std::string status = "unmapped";
  // Shares of the place's area by the ground layer's state: outside or
  // unmapped, measured, filled, covered, unknown.
  std::array<double, 5> ground{};
  // The surface inside (its lower quarter: the soil, past plants) over the
  // surface just outside (0.3-0.8 m out): a raised bed's rim, roughly; empty
  // without enough of either.
  std::optional<double> raised_m;
  // The ground's slope (degrees) and which way it runs down: counter-
  // clockwise from the site's x, and from true north where the site is
  // placed on the Earth (NaN where not).
  double slope_deg = 0.0, downhill_deg = 0.0, downhill_compass_deg = 0.0;
  // When the freshest and stalest data under it was recorded (the visits'
  // times); empty where not known.
  std::string newest, oldest;
  // What the sun layer assumes (its layer.json).
  std::string sun_assumes;
};
PlaceSummary summarize_place(const std::filesystem::path& site_dir, const Place& place);

// Every active place's summary, written to site/garden/summaries.json.
std::vector<PlaceSummary> write_summaries(const Garden& garden);

}  // namespace vg::garden
