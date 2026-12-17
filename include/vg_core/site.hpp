#pragma once

// A site: one place (a yard) mapped over many visits. Each visit is a map
// package (a walk), registered into the site's frame (see registration.hpp),
// so walks on different days line up.
//
//   site.csv            the visits, oldest first: package, when it was
//                       recorded, the transform into the site frame, and how
//                       well it fit
//   current/            the site's maps in the site frame, each cell from the
//                       latest visit that saw it:
//     surface.asc, ground.asc, terrain.asc, features.asc, semantic.asc
//     visit.asc         which visit (1 = the first) each cell came from
//     changes.asc       surface height change at each cell since the visit
//                       before the latest one that saw it (growth, m)
//     canopy.asc, canopy_top.asc, canopy.ply
//                       the canopy from every visit's sky evidence together
//     ground.asc, ground_state.asc
//                       with a ground layer, its ground and state per cell
//     model.glb         the site in 3D (Site::model), for viewing
//   layers/             the site's layers (docs/design/guided-mapping.md):
//     ground/           the ground, combined from every visit, with the
//                       user's edits (ground_layer.hpp)
//     features/         posts, lines and blocks, matched across visits
//                       (features.hpp)
//     boundary/         the site's edge, from its boundary walks (boundary.hpp)
//     guidance/         where to go and look to finish the ground (guidance.hpp)
//
// The first visit defines the site frame, unless the site was seeded from
// public data (public_data.hpp): then it's east-north-up at the anchor in
// site.json. Each later one is registered
// against all the visits before it, combined. Packages stay where they are;
// site.csv refers to them (relative to the site when it can).

#include <array>
#include <filesystem>
#include <functional>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "vg_core/boundary.hpp"
#include "vg_core/features.hpp"
#include "vg_core/geo_reference.hpp"
#include "vg_core/ground_layer.hpp"
#include "vg_core/guidance.hpp"
#include "vg_core/localizability.hpp"
#include "vg_core/public_data.hpp"
#include "vg_core/registration.hpp"
#include "vg_core/sky.hpp"
#include "vg_core/skyline.hpp"
#include "vg_core/structures.hpp"
#include "vg_core/sun_map.hpp"
#include "vg_core/surface_mesh.hpp"

namespace vg {

class MapPackage;

namespace site_file {
inline constexpr const char* kVisits = "site.csv";
inline constexpr const char* kCurrent = "current";
inline constexpr const char* kVisit = "visit.asc";
inline constexpr const char* kChanges = "changes.asc";
inline constexpr const char* kModel = "model.glb";
inline constexpr const char* kGroundState = "ground_state.asc";
}  // namespace site_file

// The site's walks combined as one map to register against: every visit's
// occupied voxels, features and terrain in the site frame, and each visit's
// place on the Earth (from its GPS) for priors.
struct SiteReference {
  RegistrationInput input;
  std::vector<std::optional<GeoReference>> visit_geo;  // Per visit, in order.
};

struct SiteVisit {
  // The package directory, as given (absolute, or relative to the site).
  std::filesystem::path package;
  // When it was recorded, YYYYMMDD-HHMMSS, from the recording's name when it
  // has one; empty if not known.
  std::string recorded;
  MapTransform site_from_map;
  // The fit when it was added (empty for the first visit).
  std::optional<RegistrationResult> fit;
};

// Where the site frame sits on the Earth: a site seeded from public data by
// its anchor (site.json, public_data.hpp), exactly; else through the visit
// with the surest GPS heading (its manifest's geo_reference), moved by its
// placement. Empty without either.
std::optional<GeoReference> site_geo_reference(const std::filesystem::path& site_dir,
                                               const std::vector<SiteVisit>& visits);

struct SiteSunConfig {
  int year = 2026;
  // Steps of each month's middle day (s).
  double time_step = 1800.0;
  // The occluders' voxel edge (m): the site's cells.
  double voxel_size = 0.1524;
  // A canopy cell's top is at most this far over its bottom (m): the visual
  // hull's top is only an upper bound (no ray reaches over a canopy).
  double canopy_depth = 4.0;
  // Surface over the ground by less than this (m) is where the sun is
  // sampled (a bed's top); taller, the ground under it (in its shade).
  double sample_on_top_below = 0.6;
  SkyViewConfig sky;
};

struct SiteSun {
  std::vector<HeightMap> months;  // 12: hours of direct sun on each month's middle day.
  HeightMap year;                 // Hours over the year (the months times their days).
  HeightMap sky_view;
  GeoReference geo;
  // Mean hours over the year per cell, with the occluders added one by one:
  // none (open sky), the surface, then the structures, then the canopy, then
  // the skyline (the same as with the canopy without a skyline layer).
  double open = 0.0, with_surface = 0.0, with_structures = 0.0, with_canopy = 0.0,
         with_skyline = 0.0;
  // Per month, the mean hours on its middle day before and after the
  // skyline: what it takes.
  std::vector<double> month_without_skyline, month_with_skyline;
  bool skyline = false;  // The site had a skyline layer.
  std::size_t cells = 0;
};

// The skyline layer's tally (Site::make_skyline_layer()).
struct SiteSkyline {
  Skyline skyline;
  std::size_t visits = 0, visits_with_rays = 0;
  std::size_t rays = 0, unmapped = 0;
};

// The sun check's tally (Site::check_sun()): checks, those placed in the
// site, and how many the prediction agrees with, with the occluders added one
// kind at a time: open sky, the surface, the structures, the canopy, the
// skyline.
struct SunCheck {
  std::size_t checks = 0;
  std::size_t placed = 0;
  std::array<std::size_t, 5> agree{};
};

// Where a GPS position (degrees) is in the site, through the visit with the
// best GPS heading (visit_geo: one per visit, as SiteReference keeps them):
// as sure as phone GPS, a few meters. Empty without a visit with GPS.
std::optional<Eigen::Vector2d> site_position_of_gps(
    const std::vector<SiteVisit>& visits,
    const std::vector<std::optional<GeoReference>>& visit_geo, double latitude,
    double longitude);

class Site {
 public:
  // Opens the site in dir (created if needed, with no visits).
  explicit Site(std::filesystem::path dir);

  const std::filesystem::path& dir() const { return dir_; }
  // Oldest first (by recorded time, then the order added).
  const std::vector<SiteVisit>& visits() const { return visits_; }

  // Registers the package (which needs its voxels, features.asc and
  // terrain.asc) against the visits so far and adds it. The first visit is
  // added as is. A fit that fails its checks isn't added, unless force; the
  // result says why. Saves site.csv.
  RegistrationResult add(const std::filesystem::path& package, const RegistrationConfig& config,
                         std::ostream& log, bool force = false);

  // Registers the package (as add) against every visit, without adding it:
  // where a walk sits in the site, e.g. to check one before adding it, or to
  // view it over the site's maps. Throws std::runtime_error if the site has no
  // visits.
  RegistrationResult locate(const std::filesystem::path& package, const RegistrationConfig& config,
                            std::ostream& log) const;

  // Writes current/: the latest visit's view of each cell, the changes, and
  // the canopy from all visits' sky evidence.
  void make_maps(std::ostream& log, const CanopyConfig& canopy = {}) const;

  // Builds the ground layer (ground_layer.hpp) from every visit's ground stage
  // outputs and the edits in layers/ground/edits.csv, and writes it there;
  // and, with boundary walks among the visits, the site's boundary
  // (boundary.hpp, layers/boundary/), outside which the ground is Outside.
  // Throws std::runtime_error if a visit's ground outputs are missing.
  // Then plans ground-fill guidance for it (guidance.hpp, layers/guidance/).
  GroundLayer make_ground_layer(std::ostream& log, const GroundLayerConfig& config = {},
                                const BoundaryConfig& boundary = {},
                                const GuidanceConfig& guidance = {}) const;

  // Builds the feature elements (features.hpp) from every visit's objects,
  // matched across visits, and writes them to layers/features/.
  FeatureLayer make_feature_layer(std::ostream& log, const FeatureConfig& config = {}) const;
  // The structures layer (structures.hpp): facades from current/semantic.asc,
  // their heights from every visit's rooflines.csv (moved into the site
  // frame), else from current/features.asc, over layers/ground/ground.asc;
  // written to layers/structures/ (facades.csv, stretches.csv, layer.json).
  // Needs make_maps() and make_ground_layer() first.
  StructureLayer make_structure_layer(std::ostream& log,
                                      const StructureConfig& config = {}) const;
  // The site's sun layer (stage 4.1, docs/design/sun.md): direct sun by month
  // over the ground layer's cells, shaded by the site's surface (what depth
  // mapped), its structures' walls and its canopy; the sky view; written to
  // layers/sun/. Needs make_maps(), make_ground_layer() (and for walls,
  // make_structure_layer()) first, and a walk with GPS to place the site on
  // the Earth. Throws std::runtime_error without them.
  // With a skyline layer (make_skyline_layer()), it shades too, past them.
  // A site seeded from public data with no ground layer yet gets the sun
  // over its public layers instead (make_public_sun_layer()).
  SiteSun make_sun_layer(std::ostream& log, const SiteSunConfig& config = {}) const;
  // The skyline layer (stage 4.3, skyline.hpp): every visit's skyline.csv
  // (its labeled frames' sky edges; stations' above all) moved into the site
  // frame; the edges the site's own model doesn't explain (cast a little
  // under them through occluders(), nothing's hit) make a ring around the
  // ground layer, written to layers/skyline/ (skyline.csv, layer.json).
  // Needs the ground layer; throws std::runtime_error without it.
  SiteSkyline make_skyline_layer(std::ostream& log, const SiteSunConfig& sun = {},
                                 const SkylineLayerConfig& config = {}) const;
  // The sun check (stage 4.6): each check in layers/sun/checks.csv (the
  // phone's: when, the AR session's tracking frame, where the phone was in
  // its world, and whether the user saw the sun on it) placed in the site
  // and its ray to the sun at that moment cast through the occluders added
  // one kind at a time (as make_sun_layer()'s); per check in
  // checks_result.csv, and how many each agrees with.
  SunCheck check_sun(std::ostream& log, const SiteSunConfig& config = {}) const;

  // Everything the sun layer has shading the site (the surface, the
  // structures' walls, the canopy), to cast rays through: what's mapped.
  // Throws std::runtime_error without a ground layer.
  OccluderRays occluders(const SiteSunConfig& config = {}) const;

  // The site in 3D. With a ground layer (make_ground_layer): its clean
  // ground ("ground": colored by the class seen from above where measured, a
  // lighter tint where filled, dark where covered, yellow over unknown holes,
  // their heights filled in for showing), what stands on it ("objects": the
  // surface where it's over the ground, with sides down to it), the canopy's
  // underside over the terrain, see-through ("canopy"), and the boundary as a
  // low white kerb ("boundary"). Without one, from current/ (make_maps): the
  // surface colored by class ("surface") and the canopy. Parts whose maps are
  // missing are empty; the first is the ground (or surface).
  std::vector<MeshPart> model() const;

  // Writes model() to current/model.glb.
  void write_model(std::ostream& log) const;

  // The package directory of a visit, resolved against the site.
  std::filesystem::path package_dir(const SiteVisit& visit) const;

  // Where the tracking frame (a recording's session info tracking_frame)
  // sits in the site: the placement of the latest visit recorded in it, so a
  // walk still running in that tracking session is in the site frame too
  // (D17); else where relocalization placed it (place_tracking_frame()).
  // nullopt if neither (or frame is empty).
  std::optional<MapTransform> placement_of_tracking_frame(const std::string& frame) const;

  // Relocalization placed the tracking frame (site from its world), before
  // any walk recorded in it is added: kept in relocalized.csv (one placement
  // per frame, the latest), so live guidance, the overlay and adding its
  // walks place it there (a walk is checked against it, as against a visit
  // of the same session).
  void place_tracking_frame(const std::string& frame, const MapTransform& site_from_world) const;
  std::optional<MapTransform> relocalized_placement(const std::string& frame) const;

  // Every visit so far, combined, as registration takes it (what a new walk
  // is lined up against). Loads each visit's package.
  SiteReference reference(std::ostream& log) const;
  // The same of only the visits include() keeps (visit index); visit_geo
  // keeps one entry per visit, empty for those left out.
  SiteReference reference(std::ostream& log,
                          const std::function<bool(std::size_t)>& include) const;
  // One visit's map as registration takes it, in the site frame.
  RegistrationInput visit_input(std::size_t visit, std::ostream& log) const;

  // What GPS says about where a map placed on the Earth by geo sits in the
  // site, through the visit with the best GPS heading: its yaw plus the turn
  // between their headings, and the map's origin placed by their positions.
  // Empty without GPS on both sides, or with config.use_gps off.
  // The localizability layer (localizability.hpp) from the site's walks:
  // each walk's patches against a site of the other days' walks (each visit's
  // day from its recorded time; one without is a day of its own), scores
  // averaged per cell: layers/localizability/localizability.asc (0-1, on a
  // grid of config.spacing) and patches.csv (each patch: center, the walk
  // it's from, tried, right, rival_ratio, inliers_30cm, score). Needs walks
  // from two days or more. Returns it.
  LocalizabilityMap make_localizability_layer(std::ostream& log,
                                              const LocalizabilityConfig& config = {}) const;

  RegistrationPrior gps_prior(const SiteReference& reference,
                              const std::optional<GeoReference>& geo,
                              const RegistrationConfig& config) const;

 private:
  void save() const;
  // The site's boundary from its boundary walks, applied to ground (cells
  // outside it Outside) and written to layers/boundary/.
  void make_boundary(GroundLayer& ground, const BoundaryConfig& config, std::ostream& log,
                     double max_fill_area = 1.0) const;
  // Registers the package against every visit, or, given a known alignment,
  // checks how well it fits there (evaluate_alignment()).
  RegistrationResult fit(const std::filesystem::path& package, MapPackage& map,
                         const RegistrationInput& input, const RegistrationConfig& config,
                         std::ostream& log,
                         const std::optional<MapTransform>& known = std::nullopt,
                         bool refine = false) const;

  std::filesystem::path dir_;
  std::vector<SiteVisit> visits_;
};

// The YYYYMMDD-HHMMSS stamp in a recording's name, if it has one.
std::optional<std::string> recorded_time(const std::string& session);

}  // namespace vg
