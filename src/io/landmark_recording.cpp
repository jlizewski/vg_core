#include "vg_core/io/landmark_recording.hpp"

#include <chrono>
#include <cmath>
#include <ctime>
#include <deque>
#include <optional>
#include <regex>

#include "vg_core/io/image_decode.hpp"
#include "vg_core/io/session_reader.hpp"

namespace vg::io {
namespace {

std::string now_iso() {
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &t);
#else
  gmtime_r(&t, &tm);
#endif
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", &tm);
  return text;
}

}  // namespace

std::string recorded_time(const std::filesystem::path& recording) {
  static const std::regex time(R"((\d{8}-\d{6}))");
  std::smatch m;
  const std::string name = recording.filename().string();
  return std::regex_search(name, m, time) ? m[1].str() : std::string();
}

SessionInfo read_session_info(const std::filesystem::path& recording) {
  SessionReader reader(recording);
  for (int i = 0; i < 50; ++i) {
    const auto m = reader.next();
    if (!m) {
      break;
    }
    if (const auto* info = std::get_if<SessionInfo>(&*m)) {
      return *info;
    }
  }
  return {};
}

SessionInfo for_each_landmark_view(const std::filesystem::path& recording,
                                   FeatureExtractor& extractor, const ViewSampling& sampling,
                                   const std::function<bool(RecordingView&&)>& on_view) {
  SessionReader reader(recording);
  SessionInfo info;
  Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
  std::optional<CameraIntrinsics> intrinsics;
  std::deque<PoseStamped> poses;
  std::deque<CameraImage> images;
  bool tracking = true;
  std::optional<Timestamp> start;
  double last = -std::numeric_limits<double>::infinity();
  while (const auto m = reader.next()) {
    if (const auto* i = std::get_if<SessionInfo>(&*m)) {
      info = *i;
    } else if (const auto* tf = std::get_if<StaticTransforms>(&*m)) {
      for (const auto& t : tf->transforms) {
        if (t.parent_frame == "body" && t.child_frame == "cam/rgb") {
          body_from_camera = t.parent_from_child;
        }
      }
    } else if (const auto* c = std::get_if<CameraCalibration>(&*m)) {
      if (c->camera == "rgb") {
        intrinsics = c->intrinsics;
      }
    } else if (const auto* s = std::get_if<TrackingStatus>(&*m)) {
      tracking = s->state == TrackingState::Normal;
    } else if (const auto* p = std::get_if<PoseStamped>(&*m)) {
      poses.push_back(*p);
      if (poses.size() > 30) {
        poses.pop_front();
      }
    } else if (const auto* image = std::get_if<CameraImage>(&*m)) {
      if (!start) {
        start = image->timestamp;
      }
      images.push_back(*image);
      if (images.size() > 8) {
        images.pop_front();
      }
    } else if (const auto* d = std::get_if<DepthImage>(&*m)) {
      if (!start || !intrinsics || !tracking || images.empty() || poses.empty() ||
          (sampling.labeled_only && d->frame.labels.empty())) {
        continue;
      }
      const Timestamp t = d->frame.timestamp;
      const double seconds = static_cast<double>(t - *start) * 1e-9;
      if (seconds < sampling.from) {
        continue;
      }
      if (seconds > sampling.to) {
        break;
      }
      if (seconds - last < sampling.every) {
        continue;
      }
      const auto nearest_image = std::min_element(
          images.begin(), images.end(), [&](const CameraImage& a, const CameraImage& b) {
            return std::llabs(a.timestamp - t) < std::llabs(b.timestamp - t);
          });
      if (std::llabs(nearest_image->timestamp - t) > 50'000'000) {
        continue;
      }
      const Timestamp ti = nearest_image->timestamp;
      const auto nearest_pose = std::min_element(
          poses.begin(), poses.end(), [&](const PoseStamped& a, const PoseStamped& b) {
            return std::llabs(a.timestamp - ti) < std::llabs(b.timestamp - ti);
          });
      if (std::llabs(nearest_pose->timestamp - ti) > 40'000'000) {
        continue;
      }
      const auto rgb = decode_image(*nearest_image);
      if (!rgb) {
        continue;
      }
      last = seconds;
      const Eigen::Isometry3d world_from_camera = nearest_pose->world_from_frame * body_from_camera;
      auto features = extractor.extract(rgb->view(), upright_rotation(world_from_camera));
      RecordingView v;
      v.view = make_view(std::move(features), *intrinsics, &d->frame, world_from_camera, ti,
                         sampling.lift);
      v.seconds = seconds;
      if (sampling.keep_jpeg && nearest_image->format == "jpeg") {
        v.jpeg = nearest_image->data;
      }
      if (!on_view(std::move(v))) {
        break;
      }
    }
  }
  return info;
}

RecordingLandmark landmark_from_recording(const std::filesystem::path& recording,
                                          FeatureExtractor& extractor, const std::string& id,
                                          const std::string& kind, const ViewSampling& sampling,
                                          const CaptureOptions& capture,
                                          const LocateOptions& locate) {
  RecordingLandmark out;
  LandmarkCapture c(capture);
  const std::string visit = recorded_time(recording);
  const auto info = for_each_landmark_view(recording, extractor, sampling, [&](RecordingView&& v) {
    ++out.views;
    c.add(v.view, std::move(v.jpeg), visit);
    return true;
  });
  out.progress = c.progress();
  out.landmark = c.landmark();
  out.landmark.id = id;
  out.landmark.kind = kind;
  out.landmark.tracking_frame = info.tracking_frame;
  out.landmark.source = recording.filename().string();
  out.landmark.created = now_iso();
  out.check = check_landmark(out.landmark, locate);
  out.landmark.quality = landmark_quality(out.landmark, out.check, capture);
  return out;
}

}  // namespace vg::io
