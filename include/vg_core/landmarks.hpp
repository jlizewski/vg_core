#pragma once

// Landmarks (docs/design/landmarks.md): something fixed, a house corner, a
// shed door, captured as camera keyframes whose features have 3D points
// behind them, so a later run can find where it is by pointing the phone at
// it.
//
//   1. A FeatureExtractor finds XFeat keypoints and descriptors in a camera
//      image (the model through an InferenceBackend, as segmentation runs).
//   2. make_view() lifts them to the world with the depth image taken with it,
//      and its labels: a LandmarkView.
//   3. LandmarkCapture keeps keyframes of a capture (or a structure station),
//      says how far along it is, and makes the Landmark.
//   4. locate() places a view of another run against a landmark: features
//      matched to its keyframes' 3D points, the run's world to the
//      landmark's found by RANSAC over yaw and translation (both worlds have
//      z up), refined on the reprojection error.
//   5. LandmarkFinder places a run in the site from the landmarks it has,
//      once several views agree.
//
// A landmark lives in the world frame of the AR session that captured it
// (its tracking_frame) and is placed in the site wherever that session is
// (Site::placement_of_tracking_frame()), as walks are.

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/geo_reference.hpp"
#include "vg_core/registration.hpp"
#include "vg_core/segmentation.hpp"
#include "vg_core/sensor_data.hpp"

namespace vg {

inline constexpr int kDescriptorSize = 64;

// Keypoints and descriptors in one image, in its pixels.
struct ImageFeatures {
  int width = 0;
  int height = 0;
  std::vector<Eigen::Vector2f> points;
  std::vector<float> scores;
  std::vector<float> descriptors;  // kDescriptorSize per point, unit length.

  std::size_t size() const { return points.size(); }
  const float* descriptor(std::size_t i) const { return descriptors.data() + i * kDescriptorSize; }
};

struct FeatureOptions {
  int max_keypoints = 1024;
  float threshold = 0.05f;  // On the keypoint heatmap (XFeat's default).
};

// XFeat (verlab/accelerated_features, Apache-2.0) as exported by
// tools/export_xfeat.py: one RGB image in, one output of 130 channels at an
// eighth of its size (64 descriptor, 65 keypoint probabilities, 1
// reliability).
class FeatureExtractor {
 public:
  // Throws std::invalid_argument if the backend isn't that model.
  explicit FeatureExtractor(std::unique_ptr<InferenceBackend> backend,
                            FeatureOptions options = {});

  // The image turned upright by rotation_cw (0, 90, 180, 270) and fitted into
  // the model's input; the keypoints come back in the image's own pixels.
  ImageFeatures extract(const ImageView& image, int rotation_cw);

  const InferenceBackend& backend() const { return *backend_; }
  double last_inference_ms() const { return inference_ms_; }

 private:
  std::unique_ptr<InferenceBackend> backend_;
  FeatureOptions options_;
  InferenceBackend::Tensor in_;
  InferenceBackend::Tensor out_;
  std::vector<float> input_;
  std::vector<float> output_;
  std::vector<float> heat_;  // The full-size keypoint heatmap.
  double inference_ms_ = 0.0;
};

// One camera frame for landmarks: its features, each with its point in the
// world (NaN where the depth has none) and the label there.
struct LandmarkView {
  Timestamp time = 0;
  ImageFeatures features;
  std::vector<Eigen::Vector3f> world;
  std::vector<std::uint8_t> labels;
  CameraIntrinsics intrinsics;  // Of the image the features are in.
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();

  bool has_point(std::size_t i) const { return std::isfinite(world[i].x()); }
  // Points with depth, and those on structures.
  std::size_t points() const;
  std::size_t structure_points() const;
};

struct LiftOptions {
  double min_depth = 0.3;
  double max_depth = 8.0;
  // Depth that jumps by more than this share around a point is an edge:
  // between two surfaces, no point.
  double edge_jump = 0.08;
  std::uint8_t min_confidence = 0;
  // A depth image of another aspect than the camera image covers its middle
  // (as ARCore's 16:9 depth does a 4:3 CPU image), rather than the depth's
  // recorded intrinsics (the camera's, stretched to it).
  bool depth_center_crop = false;
  // Points on near-horizontal surfaces (the surface's normal, from the depth
  // around the point, within about 37 degrees of up at 0.8: |normal . up|
  // above this) get none. Off (1) by default: on the relocalization truth
  // set it lost a fifth of the right fixes (steps, deck edges and paving
  // seen at an angle place views well), and LocateOptions::
  // min_height_spread catches what it was for (experiment 5, 2026-12-15).
  double max_surface_up = 1.0;
};

// The view of a frame: its features lifted with depth (depth.labels where
// labeled; unknown otherwise). intrinsics are the camera image's, for any
// size: they're scaled to the features' image.
LandmarkView make_view(ImageFeatures features, const CameraIntrinsics& intrinsics,
                       const DepthFrame* depth, const Eigen::Isometry3d& world_from_camera,
                       Timestamp time, const LiftOptions& options = {});

struct LandmarkKeyframe {
  std::string id;
  // The run it came from (its recording's YYYYMMDD-HHMMSS, or empty).
  std::string visit;
  Timestamp time = 0;
  Eigen::Isometry3d world_from_camera = Eigen::Isometry3d::Identity();
  CameraIntrinsics intrinsics;
  int image_width = 0, image_height = 0;
  // Only features with a point.
  std::vector<Eigen::Vector2f> points;
  std::vector<Eigen::Vector3f> world;
  std::vector<std::uint8_t> labels;
  std::vector<float> descriptors;
  std::vector<std::uint8_t> jpeg;  // The camera image, when kept.

  const float* descriptor(std::size_t i) const { return descriptors.data() + i * kDescriptorSize; }
};

namespace landmark_kind {
inline constexpr const char* kPrimary = "primary";
inline constexpr const char* kStation = "station";
}  // namespace landmark_kind

struct Landmark {
  std::string id;
  std::string kind = landmark_kind::kPrimary;
  std::string name;
  // The AR session whose world the keyframes are in.
  std::string tracking_frame;
  std::string created;  // ISO 8601 UTC.
  std::string source;   // The recording it was made from, if any.
  double quality = 0.0;
  std::vector<LandmarkKeyframe> keyframes;

  std::size_t points() const;
};

// Keeps the view's features with points (on structures only, unless
// all_classes) as a keyframe.
LandmarkKeyframe make_keyframe(const LandmarkView& view, std::string id, bool all_classes = false);

struct LocateOptions {
  // Matches: mutual nearest descriptors at least this alike (XFeat's 0.82).
  float min_cosine = 0.82f;
  // Match against the keyframes with the most matches, this many.
  int keyframes = 3;
  bool all_classes = false;  // Landmark points of any class, not structures only.
  // A match fits when it reprojects within this share of the image's width.
  double inlier_share = 0.012;
  int iterations = 400;
  // A fix needs this many fitting matches, spread over this many of the
  // image's 4 x 4 cells, and this share of the matches fitting. From the
  // 12-04 to 12-07 recordings (landmarks.md): bunched fixes, and those under
  // 30, were where the wrong ones (90 and 180 degrees off, on walls alike)
  // came from.
  int min_inliers = 30;
  int min_cells = 4;
  double min_inlier_ratio = 0.2;
  // The fitting matches' points must spread this much in height (m, 10th to
  // 90th percentile): matches all on one flat surface (paving, decking seen
  // from above) fix the heading by its pattern alone, which may repeat
  // turned 90 or 180 degrees. yard7's patio matched yard10's 180 degrees off
  // with 71-86 fitting matches spread 4-6 cm; on the relocalization truth
  // set 3% of fixes spread under 0.2 m and leaving them out changed no
  // trial's placement (experiment 5, 2026-12-15).
  double min_height_spread = 0.2;
  std::uint32_t seed = 1;
};

// Where a view of another run puts a landmark: the transform from the
// landmark's world to the view's.
struct LandmarkFix {
  bool ok = false;
  MapTransform view_from_landmark;
  int matches = 0;
  int inliers = 0;
  int cells = 0;
  double rms_px = 0.0;
  double height_spread = 0.0;  // Of the fitting matches' points (m).
  int keyframe = -1;  // The keyframe with the most matches.
  // Fitting matches of the last view (locate_pooled; locate: all of them).
  int last_view_inliers = 0;
  std::string why;    // Why not ok.
};

LandmarkFix locate(const Landmark& landmark, const LandmarkView& view,
                   const LocateOptions& options = {});

// A view's matches against a landmark: locate()'s first half (mutual nearest
// descriptors with the best `keyframes` keyframes, each view feature keeping
// its most alike match), kept to locate several views together.
struct LandmarkMatches {
  struct Match {
    std::size_t feature;    // Of the view.
    Eigen::Vector3d point;  // In the landmark's world.
    float similarity;
  };
  std::vector<Match> matches;  // By feature.
  int keyframe = -1;           // The keyframe with the most matches.
  std::string why;             // Why there are none to use, if so.
};
LandmarkMatches match_landmark(const Landmark& landmark, const LandmarkView& view,
                               const LocateOptions& options = {});

// Views of one AR session (each view's world_from_camera in its one world)
// located together against a landmark: their matches pooled into one 4-DoF
// fit, so views with too few matches each can make a fix together (a walk
// that sees a few structure points at a time). The fix places the landmark's
// world in the views'; its keyframe is the last view's; cells counts the
// image's 4 x 4 cells with fitting matches in any of the views. One view
// gives locate()'s fix.
LandmarkFix locate_pooled(const std::vector<const LandmarkView*>& views,
                          const std::vector<const LandmarkMatches*>& matches,
                          const LocateOptions& options = {});

// Live progress of a capture.
struct CaptureProgress {
  double progress = 0.0;  // 0-1: done at 1.
  bool done = false;
  int keyframes = 0;
  int points = 0;           // Structure points over the keyframes.
  double span_deg = 0.0;    // Across the angles the landmark was seen from.
  int view_points = 0;      // Structure points in the last view.
  double view_structure = 0.0;  // Share of its points with depth on structures.
  std::string hint;         // What to do, when it isn't going well.
};

struct CaptureOptions {
  // A new keyframe once moved this far or turned this much from each kept.
  double keyframe_m = 0.25;
  double keyframe_deg = 8.0;
  int keyframe_min_points = 40;  // Structure points a keyframe needs.
  int max_keyframes = 12;
  // Done with at least this many keyframes, points and span.
  int min_keyframes = 4;
  int target_points = 800;
  double target_span_deg = 15.0;
  bool all_classes = false;
};

// The landmark's self-check: later keyframes placed against earlier ones, as
// a return visit would place a view (same session: the truth is identity).
//
// It's ok when two thirds of the keyframes are placed and the typical
// (median) error is small: one stray keyframe (a glance away, the edge of
// the sweep) doesn't fail a good capture (yard6, 2026-12-10: 11 of 12 placed,
// one 0.97 m off, every view of the capture placed right on replay).
struct LandmarkCheck {
  int tries = 0;
  int placed = 0;
  double median_m = 0.0;  // Of the placed, at the camera.
  double median_deg = 0.0;
  double worst_m = 0.0;
  double worst_deg = 0.0;
  bool ok = false;
  std::string why;
};

class LandmarkCapture {
 public:
  explicit LandmarkCapture(CaptureOptions options = {});

  // A view of the landmark (jpeg: its camera image, kept with a keyframe if
  // it becomes one).
  CaptureProgress add(const LandmarkView& view, std::vector<std::uint8_t> jpeg = {},
                      const std::string& visit = {});
  const CaptureProgress& progress() const { return progress_; }

  // The landmark so far (kind, id and the rest for the caller to fill).
  Landmark landmark() const;

 private:
  CaptureOptions options_;
  std::vector<LandmarkKeyframe> keyframes_;
  CaptureProgress progress_;
};

LandmarkCheck check_landmark(const Landmark& landmark, const LocateOptions& options = {});

// A landmark's quality, 0-1, from its points, keyframes and self-check.
double landmark_quality(const Landmark& landmark, const LandmarkCheck& check,
                        const CaptureOptions& options = {});

// Adds a return view's keyframe to a landmark as a new look, moved into its
// world by the accepted fix; keeps at most max_keyframes, dropping the
// keyframe nearest another (in place and look) first.
void add_look(Landmark& landmark, const LandmarkView& view, const LandmarkFix& fix,
              const std::string& visit, std::vector<std::uint8_t> jpeg = {},
              int max_keyframes = 16);

// Places a run in the site from landmarks, once views agree.
struct FinderOptions {
  LocateOptions locate;
  // Clear once this many fixes agree: within this distance at the camera and
  // this turn.
  int agree = 3;
  double agree_m = 0.3;
  double agree_deg = 2.0;
  // Which fixes count toward agreement. With window_s > 0: every fix of the
  // last window_s seconds (by the views' times), in a row or not: the AR
  // session ties fixes far apart in time together, so a walk that sees the
  // site's structures only now and then is placed too (yard7's ground fill
  // in yard10, 2026-12-14). With window_s 0, the default: fixes in a row, of
  // the last `window` tries. On the truth set, "2 within 60 s" placed 5 more
  // of 39 trials but mostly near misses, and no window beat the default.
  double window_s = 0.0;
  int window = 5;
  // The heading veto (set_heading): a fix turned more than this from the
  // heading, or than heading_sigmas of its 1-sigma if that's more, is
  // dropped, never counted. It can't make a placement clear, only refuse
  // one far off it: walls, paving and siding alike round a house place
  // views 90 or 180 degrees off.
  double veto_deg = 30.0;
  double heading_sigmas = 3.0;
  // Once clear: when this many fixes of the window agree with each other
  // and none with the placement, they replace it (the AR session drifted,
  // or the first placement was wrong). 0: never, the default: on the truth
  // set it cut the time placed wrongly but sometimes swapped a good
  // placement for a worse one, and a rigid truth can't tell drift followed
  // from a mistake (experiment 5).
  int replace_after = 0;
  // Each view's matches are fitted together with those of the views of the
  // pool_s seconds before it (the AR session puts them in one world;
  // locate_pooled): a view that sees a few of a landmark's features places
  // with its neighbours' help. Earlier views join only with matches to the
  // same landmark; at most pool_views of them, the newest. 0: each view
  // alone. On the truth set 6 s placed 31 of 36 trials (alone: 23), right
  // sooner (median 14 s, alone 35 s), with one near miss wrong as alone
  // (experiment 6); 3 s placed as many but 4 wrongly.
  double pool_s = 6.0;
  int pool_views = 30;
  // A pooled fix counts only if this many of its fitting matches are the
  // try's own view's. 0, the default: a view of lawn after one of the wall
  // fixes again on the wall view's matches (half the truth set's pooled
  // fixes have none of their own), but each such fix is refitted with the
  // views since and must still pass, so agreeing ones say the walk since
  // hasn't contradicted it. Counted, the truth set's numbers above; asked
  // for 5-15 own, 26 placed, 17 right, 2 wrong, 32 s: hardly better than
  // alone (the finder PR, 2026-12-16).
  int pool_own_inliers = 0;
};

class LandmarkFinder {
 public:
  struct Placed {
    Landmark landmark;
    MapTransform site_from_landmark;
  };
  struct State {
    bool clear = false;
    MapTransform site_from_world;  // The run's world in the site (when clear, or the last fix).
    bool has_fix = false;
    int tries = 0;
    int agreeing = 0;
    std::string landmark;  // Of the last fix.
    LandmarkFix last;
    int vetoed = 0;         // Fixes dropped by the heading veto, so far.
    bool last_vetoed = false;
    int replaced = 0;       // Times a clear placement was replaced.
    bool moved = false;     // This try replaced it.
    int pooled_views = 0;   // Views in the last try's fit (1: alone).
  };

  explicit LandmarkFinder(std::vector<Placed> landmarks, FinderOptions options = {});

  const State& add(const LandmarkView& view);
  const State& state() const { return state_; }
  // The site-from-world yaw the run's world should have, and its 1-sigma
  // (radians): from GPS (heading_from_gps) or a compass. Empty: no veto.
  void set_heading(const std::optional<HeadingPrior>& heading) { heading_ = heading; }
  const std::optional<HeadingPrior>& heading() const { return heading_; }
  void reset();
  const std::vector<Placed>& landmarks() const { return landmarks_; }
  const FinderOptions& options() const { return options_; }

 private:
  struct Recent {
    int try_index = 0;
    Timestamp time = 0;
    MapTransform site_from_world;
  };
  struct Pooled {
    LandmarkView view;
    // Per landmark, once tried.
    std::vector<std::optional<LandmarkMatches>> matches;
  };
  bool agree(const MapTransform& a, const MapTransform& b, const Eigen::Vector3d& at) const;
  LandmarkFix try_landmark(std::size_t landmark);
  std::vector<Placed> landmarks_;
  FinderOptions options_;
  State state_;
  std::vector<Recent> recent_;
  std::deque<Pooled> pool_;  // The current view last.
  std::optional<HeadingPrior> heading_;
  std::size_t next_ = 0;  // Which landmark to try first.
};

// The site-from-world yaw of a run's world from GPS: its heading on the Earth
// (estimate_geo_reference over its fixes so far) against the site's
// (site_geo_reference), with both uncertainties. Empty when either has none.
std::optional<HeadingPrior> heading_from_gps(const GeoReference& run, const GeoReference& site);

// How far apart two placements of a world put a point (m) and how far they
// turn (degrees).
double placement_distance(const MapTransform& a, const MapTransform& b, const Eigen::Vector3d& at);
double placement_turn_deg(const MapTransform& a, const MapTransform& b);

// Storage: a site's landmarks/ (landmarks.csv; per landmark a folder of
// keyframes.csv, <keyframe>.feat and <keyframe>.jpg).
void save_landmark(const std::filesystem::path& landmarks_dir, const Landmark& landmark);
std::vector<Landmark> load_landmarks(const std::filesystem::path& landmarks_dir);
void remove_landmark(const std::filesystem::path& landmarks_dir, const std::string& id);

}  // namespace vg
