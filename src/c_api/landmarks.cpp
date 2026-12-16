// The C API's landmarks: the feature model, a capture's meter, making a
// landmark from a recording, the site's landmarks, and finding the site from
// them (include/vg_core/landmarks.hpp).

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "vg_core/io/image_encode.hpp"
#include "vg_core/io/landmark_recording.hpp"
#include "vg_core/landmarks.hpp"
#include "vg_core/site.hpp"
#ifdef VG_CORE_C_ONNX
#include "vg_core/onnx_backend.hpp"
#endif

using vg::c_api::guard;
using vg::c_api::require;

struct vg_landmark_extractor {
  std::unique_ptr<vg::FeatureExtractor> extractor;
  std::string backend;
};

struct vg_landmark_capture {
  vg::LandmarkCapture capture;
};

struct vg_landmark_list {
  std::vector<vg::Landmark> landmarks;
  std::vector<std::string> images;
  std::vector<vg_landmark_info> items;
};

struct vg_landmark_finder {
  std::unique_ptr<vg::LandmarkFinder> finder;
  // The fix that made the placement clear, and its view: added to the
  // landmark as a look when the user accepts.
  std::optional<vg::LandmarkView> clear_view;
  vg::LandmarkFix clear_fix;
  std::string clear_landmark;
  std::vector<std::uint8_t> clear_jpeg;  // Its camera image.
  // The run's GPS heading so far, for the finder's veto: its fixes and
  // camera track, against the site's heading on the Earth.
  std::optional<vg::GeoReference> site_geo;
  std::vector<vg::GpsFix> gps;
  std::vector<vg::PoseStamped> track;
  bool gps_changed = false;
};

namespace {

constexpr const char* kLandmarksDir = "landmarks";

template <std::size_t N>
void copy_text(char (&out)[N], const std::string& text) {
  const std::size_t n = std::min(text.size(), N - 1);
  std::memcpy(out, text.data(), n);
  out[n] = '\0';
}

std::unique_ptr<vg::FeatureExtractor> open_extractor(const std::filesystem::path& model,
                                                     int threads) {
#ifdef VG_CORE_C_ONNX
  try {
    return std::make_unique<vg::FeatureExtractor>(vg::make_onnx_backend(model, threads));
  } catch (const std::invalid_argument& e) {
    throw std::runtime_error(model.string() + ": " + e.what());
  }
#else
  (void)model;
  (void)threads;
  throw std::runtime_error("this vg_core library has no ONNX Runtime built in");
#endif
}

vg::LandmarkView view_of(vg_landmark_extractor& extractor, const vg_landmark_frame& frame) {
  require(frame.nv21, "frame.nv21");
  require(frame.depth, "frame.depth");
  if (frame.width <= 0 || frame.height <= 0) {
    throw std::invalid_argument("frame size must be positive");
  }
  const Eigen::Isometry3d world_from_camera = vg::c_api::to_isometry(frame.world_from_camera);
  vg::ImageView image{frame.nv21, frame.width, frame.height, vg::ImageView::Format::Nv21, 0};
  auto features = extractor.extractor->extract(image, vg::upright_rotation(world_from_camera));
  const vg::DepthFrame depth = vg::c_api::to_depth_frame(*frame.depth);
  return vg::make_view(std::move(features), vg::c_api::to_intrinsics(frame.intrinsics), &depth,
                       world_from_camera, frame.timestamp_ns);
}

vg_site_placement placement_of(const vg::MapTransform& t) {
  return {t.yaw, t.translation.x(), t.translation.y(), t.translation.z()};
}

}  // namespace

vg_status vg_landmark_extractor_open(const char* model_path, int32_t threads,
                                     vg_landmark_extractor** out) {
  return guard([&] {
    require(out, "out");
    const auto path = vg::c_api::path_of(model_path, "model_path");
    auto e = std::make_unique<vg_landmark_extractor>();
    e->extractor = open_extractor(path, threads);
    e->backend = e->extractor->backend().name();
    *out = e.release();
  });
}

void vg_landmark_extractor_free(vg_landmark_extractor* extractor) { delete extractor; }

const char* vg_landmark_extractor_backend(const vg_landmark_extractor* extractor) {
  return extractor != nullptr ? extractor->backend.c_str() : "";
}

vg_status vg_landmark_capture_new(vg_landmark_capture** out) {
  return guard([&] {
    require(out, "out");
    *out = new vg_landmark_capture();
  });
}

void vg_landmark_capture_free(vg_landmark_capture* capture) { delete capture; }

vg_status vg_landmark_capture_add(vg_landmark_capture* capture, vg_landmark_extractor* extractor,
                                  const vg_landmark_frame* frame, vg_landmark_capture_state* out) {
  return guard([&] {
    require(capture, "capture");
    require(extractor, "extractor");
    require(frame, "frame");
    const auto view = view_of(*extractor, *frame);
    const auto p = capture->capture.add(view);
    if (out != nullptr) {
      *out = {};
      out->progress = p.progress;
      out->done = p.done ? 1 : 0;
      out->keyframes = p.keyframes;
      out->points = p.points;
      out->span_deg = p.span_deg;
      out->view_points = p.view_points;
      out->view_structure = p.view_structure;
      out->extract_ms = extractor->extractor->last_inference_ms();
      copy_text(out->hint, p.hint);
    }
  });
}

vg_status vg_site_add_landmark(const char* site_dir, const char* recording_path,
                               const char* model_path, const char* kind, const char* name,
                               vg_landmark_made* out) {
  return guard([&] {
    require(out, "out");
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    const auto recording = vg::c_api::path_of(recording_path, "recording_path");
    const auto model = vg::c_api::path_of(model_path, "model_path");
    const std::string k = kind != nullptr && *kind != '\0' ? kind : vg::landmark_kind::kPrimary;
    if (k != vg::landmark_kind::kPrimary && k != vg::landmark_kind::kStation) {
      throw std::invalid_argument("kind must be primary or station");
    }
    auto extractor = open_extractor(model, 0);
    const auto landmarks_dir = dir / kLandmarksDir;
    const auto existing = vg::load_landmarks(landmarks_dir);
    // An id from the recording's time, unique in the site.
    std::string base = "lm-" + vg::io::recorded_time(recording);
    if (base == "lm-") {
      base = "lm";
    }
    std::string id = base;
    for (int n = 2; std::any_of(existing.begin(), existing.end(),
                                [&](const vg::Landmark& l) { return l.id == id; });
         ++n) {
      id = base + "-" + std::to_string(n);
    }
    vg::io::ViewSampling sampling;
    vg::CaptureOptions capture;
    if (k == vg::landmark_kind::kStation) {
      // A station pans along a wall for a minute or two: a view a second
      // (keyframes come every 8 degrees turned anyway), more keyframes.
      sampling.every = 1.0;
      capture.max_keyframes = 16;
    }
    auto made = vg::io::landmark_from_recording(recording, *extractor, id, k, sampling, capture);
    made.landmark.name = vg::c_api::text(name);
    *out = {};
    copy_text(out->id, id);
    out->keyframes = static_cast<int32_t>(made.landmark.keyframes.size());
    out->points = static_cast<int32_t>(made.landmark.points());
    out->quality = made.landmark.quality;
    out->check_ok = made.check.ok ? 1 : 0;
    out->check_placed = made.check.placed;
    out->check_tries = made.check.tries;
    if (made.landmark.keyframes.size() < 2 || made.landmark.points() < 100) {
      copy_text(out->why, made.progress.hint.empty()
                              ? std::string("too few points on structures were seen")
                              : made.progress.hint);
      return;
    }
    copy_text(out->why, made.check.why);
    std::filesystem::create_directories(landmarks_dir);
    vg::save_landmark(landmarks_dir, made.landmark);
    out->kept = 1;
  });
}

vg_status vg_site_landmarks(const char* site_dir, vg_landmark_list** list,
                            const vg_landmark_info** items, size_t* count) {
  return guard([&] {
    require(list, "list");
    require(items, "items");
    require(count, "count");
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    auto l = std::make_unique<vg_landmark_list>();
    l->landmarks = vg::load_landmarks(dir / kLandmarksDir);
    const vg::Site site(dir);
    l->images.reserve(l->landmarks.size());
    for (const auto& m : l->landmarks) {
      std::string image;
      for (const auto& k : m.keyframes) {
        const auto path = dir / kLandmarksDir / m.id / (k.id + ".jpg");
        if (std::filesystem::exists(path)) {
          image = path.u8string();
          break;
        }
      }
      l->images.push_back(image);
    }
    for (std::size_t i = 0; i < l->landmarks.size(); ++i) {
      const auto& m = l->landmarks[i];
      vg_landmark_info info{};
      info.id = m.id.c_str();
      info.kind = m.kind.c_str();
      info.name = m.name.c_str();
      info.tracking_frame = m.tracking_frame.c_str();
      info.created = m.created.c_str();
      info.image_path = l->images[i].c_str();
      info.quality = m.quality;
      info.keyframes = static_cast<int32_t>(m.keyframes.size());
      info.points = static_cast<int32_t>(m.points());
      info.placed = !m.tracking_frame.empty() &&
                    site.placement_of_tracking_frame(m.tracking_frame).has_value();
      l->items.push_back(info);
    }
    *items = l->items.data();
    *count = l->items.size();
    *list = l.release();
  });
}

void vg_landmark_list_free(vg_landmark_list* list) { delete list; }

vg_status vg_site_remove_landmark(const char* site_dir, const char* id) {
  return guard([&] {
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    require(id, "id");
    vg::remove_landmark(dir / kLandmarksDir, id);
  });
}

vg_status vg_landmark_finder_open(const char* site_dir, vg_landmark_finder** out) {
  return guard([&] {
    require(out, "out");
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    const vg::Site site(dir);
    std::vector<vg::LandmarkFinder::Placed> placed;
    for (auto& l : vg::load_landmarks(dir / kLandmarksDir)) {
      if (l.tracking_frame.empty()) {
        continue;
      }
      if (const auto p = site.placement_of_tracking_frame(l.tracking_frame)) {
        placed.push_back({std::move(l), *p});
      }
    }
    if (placed.empty()) {
      throw std::runtime_error("the site has no placed landmarks");
    }
    // The best landmarks first.
    std::sort(placed.begin(), placed.end(), [](const auto& a, const auto& b) {
      return a.landmark.quality > b.landmark.quality;
    });
    auto f = std::make_unique<vg_landmark_finder>();
    f->finder = std::make_unique<vg::LandmarkFinder>(std::move(placed));
    f->site_geo = vg::site_geo_reference(dir, site.visits());
    *out = f.release();
  });
}

void vg_landmark_finder_free(vg_landmark_finder* finder) { delete finder; }

vg_status vg_landmark_finder_add(vg_landmark_finder* finder, vg_landmark_extractor* extractor,
                                 const vg_landmark_frame* frame, vg_landmark_finder_state* out) {
  return guard([&] {
    require(finder, "finder");
    require(extractor, "extractor");
    require(frame, "frame");
    auto view = view_of(*extractor, *frame);
    finder->track.push_back({view.time, view.world_from_camera});
    if (finder->gps_changed && finder->site_geo) {
      // The heading as known now: unsure (no veto) over the first meters.
      finder->gps_changed = false;
      const auto run = vg::estimate_geo_reference(finder->gps, finder->track);
      finder->finder->set_heading(run ? vg::heading_from_gps(*run, *finder->site_geo)
                                      : std::nullopt);
    }
    const bool was_clear = finder->finder->state().clear;
    const auto start = std::chrono::steady_clock::now();
    const auto& s = finder->finder->add(view);
    const double locate_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (s.clear && !was_clear) {
      finder->clear_view = std::move(view);
      finder->clear_fix = s.last;
      finder->clear_landmark = s.landmark;
      finder->clear_jpeg = vg::io::encode_jpeg(
          {frame->nv21, frame->width, frame->height, vg::ImageView::Format::Nv21, 0});
    }
    if (out != nullptr) {
      *out = {};
      out->clear = s.clear ? 1 : 0;
      out->has_fix = s.has_fix ? 1 : 0;
      if (s.has_fix) {
        out->placement = placement_of(s.site_from_world);
      }
      out->tries = s.tries;
      out->agreeing = s.agreeing;
      out->landmarks = static_cast<int32_t>(finder->finder->landmarks().size());
      out->fixed = s.last.ok ? 1 : 0;
      out->matches = s.last.matches;
      out->inliers = s.last.inliers;
      out->extract_ms = extractor->extractor->last_inference_ms();
      out->locate_ms = locate_ms;
      copy_text(out->landmark, s.landmark);
      copy_text(out->why, s.last.ok ? std::string() : s.last.why);
      out->pooled_views = s.pooled_views;
      out->own_inliers = s.last.last_view_inliers;
    }
  });
}

vg_status vg_landmark_finder_add_gps(vg_landmark_finder* finder, const vg_gps_fix* fix) {
  return guard([&] {
    require(finder, "finder");
    require(fix, "fix");
    vg::GpsFix gps;
    gps.timestamp = fix->timestamp_ns;
    gps.latitude = fix->latitude;
    gps.longitude = fix->longitude;
    gps.altitude = fix->altitude;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        gps.position_covariance(r, c) = fix->position_covariance[r * 3 + c];
      }
    }
    finder->gps.push_back(gps);
    finder->gps_changed = true;
  });
}

vg_status vg_landmark_finder_reject(vg_landmark_finder* finder) {
  return guard([&] {
    require(finder, "finder");
    finder->finder->reset();
    finder->clear_view.reset();
  });
}

vg_status vg_landmark_finder_accept(vg_landmark_finder* finder, const char* site_dir,
                                    const char* tracking_frame, const char* visit) {
  return guard([&] {
    require(finder, "finder");
    require(tracking_frame, "tracking_frame");
    const auto dir = vg::c_api::path_of(site_dir, "site_dir");
    const auto& s = finder->finder->state();
    if (!s.clear || !finder->clear_view) {
      throw std::runtime_error("no clear placement to accept");
    }
    vg::Site(dir).place_tracking_frame(tracking_frame, s.site_from_world);
    // This visit's look of the landmark, kept with it.
    for (const auto& placed : finder->finder->landmarks()) {
      if (placed.landmark.id != finder->clear_landmark) {
        continue;
      }
      vg::Landmark updated = placed.landmark;
      vg::add_look(updated, *finder->clear_view, finder->clear_fix, vg::c_api::text(visit),
                   finder->clear_jpeg);
      vg::save_landmark(dir / kLandmarksDir, updated);
      break;
    }
  });
}
