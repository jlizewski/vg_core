#pragma once

// Landmarks from recordings (landmarks.hpp): the views of a recording, each
// depth image with the camera image nearest it in time and its pose, and a
// landmark made from them (a capture, or a structure station's).

#include <filesystem>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "vg_core/io/session.hpp"
#include "vg_core/landmarks.hpp"

namespace vg::io {

struct ViewSampling {
  // Seconds from the recording's first camera image.
  double from = 0.0;
  double to = std::numeric_limits<double>::infinity();
  // At most one view per this many seconds (0: every depth image with an image).
  double every = 0.0;
  LiftOptions lift;
  bool keep_jpeg = true;
  // Only depth images with labels (a recording labeled on the PC with
  // vg_segment --every N labels only some).
  bool labeled_only = false;
};

struct RecordingView {
  LandmarkView view;
  std::vector<std::uint8_t> jpeg;  // The camera image, when kept.
  double seconds = 0.0;            // From the first camera image.
};

// Calls on_view for each view of the recording (while tracking is normal);
// on_view returns false to stop. Returns the recording's session info
// (empty for recordings from before format 0.2).
SessionInfo for_each_landmark_view(const std::filesystem::path& recording,
                                   FeatureExtractor& extractor, const ViewSampling& sampling,
                                   const std::function<bool(RecordingView&&)>& on_view);

// The recording's session info (its first message; empty before format 0.2).
SessionInfo read_session_info(const std::filesystem::path& recording);

// YYYYMMDD-HHMMSS from a recording's file name, or empty.
std::string recorded_time(const std::filesystem::path& recording);

struct RecordingLandmark {
  Landmark landmark;
  LandmarkCheck check;
  CaptureProgress progress;
  std::size_t views = 0;
};

// A landmark made from a recording's views (kind, id and name given; its
// tracking frame and source from the recording), checked and scored.
RecordingLandmark landmark_from_recording(const std::filesystem::path& recording,
                                          FeatureExtractor& extractor, const std::string& id,
                                          const std::string& kind, const ViewSampling& sampling = {},
                                          const CaptureOptions& capture = {},
                                          const LocateOptions& locate = {});

}  // namespace vg::io
