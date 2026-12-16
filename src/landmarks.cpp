#include "vg_core/landmarks.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <numeric>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "vg_core/semantics.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kOutputChannels = 130;  // 64 descriptor, 65 keypoint, 1 reliability.
constexpr auto kStructure = static_cast<std::uint8_t>(SemanticClass::Structure);

// Where (a, b), across and down the upright image, is in the camera image
// (both 0-1): the upright image is the camera's turned clockwise by rotation
// (as segmentation.cpp).
Eigen::Vector2f camera_of_upright(int rotation, float a, float b) {
  switch (rotation) {
    case 90: return {b, 1.0f - a};
    case 180: return {1.0f - a, 1.0f - b};
    case 270: return {1.0f - b, a};
    default: return {a, b};
  }
}

float gray_at(const ImageView& image, float x, float y) {
  const auto at = [&](int px, int py) -> float {
    px = std::clamp(px, 0, image.width - 1);
    py = std::clamp(py, 0, image.height - 1);
    if (image.format == ImageView::Format::Nv21) {
      const int stride = image.row_stride > 0 ? image.row_stride : image.width;
      return image.data[static_cast<std::size_t>(py) * static_cast<std::size_t>(stride) +
                        static_cast<std::size_t>(px)];
    }
    const int stride = image.row_stride > 0 ? image.row_stride : 3 * image.width;
    const std::uint8_t* p = image.data + static_cast<std::size_t>(py) * static_cast<std::size_t>(stride) +
                            3 * static_cast<std::size_t>(px);
    return (static_cast<float>(p[0]) + static_cast<float>(p[1]) + static_cast<float>(p[2])) / 3.0f;
  };
  // Bilinear between pixel centers.
  const float fx = x - 0.5f, fy = y - 0.5f;
  const int x0 = static_cast<int>(std::floor(fx)), y0 = static_cast<int>(std::floor(fy));
  const float ax = fx - static_cast<float>(x0), ay = fy - static_cast<float>(y0);
  return (1 - ay) * ((1 - ax) * at(x0, y0) + ax * at(x0 + 1, y0)) +
         ay * ((1 - ax) * at(x0, y0 + 1) + ax * at(x0 + 1, y0 + 1));
}

Eigen::Isometry3d isometry(const MapTransform& t) {
  Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
  m.linear() = Eigen::AngleAxisd(t.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  m.translation() = t.translation;
  return m;
}

double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a < -kPi) a += 2 * kPi;
  return a;
}

CameraIntrinsics scaled(const CameraIntrinsics& k, int width, int height) {
  if (k.width <= 0 || k.height <= 0 || (k.width == width && k.height == height)) {
    return k;
  }
  const double sx = static_cast<double>(width) / k.width;
  const double sy = static_cast<double>(height) / k.height;
  CameraIntrinsics s = k;
  s.width = width;
  s.height = height;
  s.fx = k.fx * sx;
  s.fy = k.fy * sy;
  s.cx = (k.cx + 0.5) * sx - 0.5;
  s.cy = (k.cy + 0.5) * sy - 0.5;
  return s;
}

}  // namespace

// ---------------------------------------------------------------------------
// Features

FeatureExtractor::FeatureExtractor(std::unique_ptr<InferenceBackend> backend,
                                   FeatureOptions options)
    : backend_(std::move(backend)), options_(options) {
  if (!backend_) {
    throw std::invalid_argument("FeatureExtractor: no backend");
  }
  in_ = backend_->input();
  out_ = backend_->output();
  if (in_.channels != 3 || !backend_->float_input()) {
    throw std::invalid_argument("FeatureExtractor: the model takes one float RGB image");
  }
  if (out_.channels != kOutputChannels || out_.width * 8 != in_.width ||
      out_.height * 8 != in_.height) {
    throw std::invalid_argument(
        "FeatureExtractor: not an XFeat export (130 channels at an eighth of the input), got " +
        std::to_string(out_.channels) + " x " + std::to_string(out_.height) + " x " +
        std::to_string(out_.width));
  }
  input_.resize(static_cast<std::size_t>(in_.width) * static_cast<std::size_t>(in_.height) * 3);
  output_.resize(static_cast<std::size_t>(out_.width) * static_cast<std::size_t>(out_.height) *
                 kOutputChannels);
  heat_.resize(static_cast<std::size_t>(in_.width) * static_cast<std::size_t>(in_.height));
}

ImageFeatures FeatureExtractor::extract(const ImageView& image, int rotation) {
  ImageFeatures result;
  result.width = image.width;
  result.height = image.height;
  if (image.data == nullptr || image.width <= 0 || image.height <= 0) {
    return result;
  }
  const bool turned = rotation == 90 || rotation == 270;
  const auto uw = static_cast<float>(turned ? image.height : image.width);
  const auto uh = static_cast<float>(turned ? image.width : image.height);
  const auto W = static_cast<float>(in_.width), H = static_cast<float>(in_.height);
  const float s = std::min(W / uw, H / uh);
  const float ox = (W - uw * s) / 2.0f, oy = (H - uh * s) / 2.0f;
  const auto plane = static_cast<std::size_t>(in_.width) * static_cast<std::size_t>(in_.height);

  for (int my = 0; my < in_.height; ++my) {
    for (int mx = 0; mx < in_.width; ++mx) {
      const float ux = (static_cast<float>(mx) + 0.5f - ox) / s;
      const float uy = (static_cast<float>(my) + 0.5f - oy) / s;
      float v = 0.5f;
      if (ux >= 0 && uy >= 0 && ux < uw && uy < uh) {
        const Eigen::Vector2f c = camera_of_upright(rotation, ux / uw, uy / uh);
        v = gray_at(image, c.x() * static_cast<float>(image.width),
                    c.y() * static_cast<float>(image.height)) / 255.0f;
      }
      const std::size_t i = static_cast<std::size_t>(my) * static_cast<std::size_t>(in_.width) +
                            static_cast<std::size_t>(mx);
      for (std::size_t c = 0; c < 3; ++c) {
        input_[in_.channels_first ? c * plane + i : 3 * i + c] = v;
      }
    }
  }
  const auto start = std::chrono::steady_clock::now();
  backend_->run(input_.data(), output_.data());
  inference_ms_ =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

  const int w8 = out_.width, h8 = out_.height;
  const auto cells = static_cast<std::size_t>(w8) * static_cast<std::size_t>(h8);
  const auto out = [&](int c, int y, int x) {
    const std::size_t cell = static_cast<std::size_t>(y) * static_cast<std::size_t>(w8) +
                             static_cast<std::size_t>(x);
    return out_.channels_first ? output_[static_cast<std::size_t>(c) * cells + cell]
                               : output_[cell * kOutputChannels + static_cast<std::size_t>(c)];
  };
  // The keypoint probabilities, cell by cell, as the full-size heatmap.
  for (int cy = 0; cy < h8; ++cy) {
    for (int cx = 0; cx < w8; ++cx) {
      for (int k = 0; k < 64; ++k) {
        const int y = cy * 8 + k / 8, x = cx * 8 + k % 8;
        heat_[static_cast<std::size_t>(y) * static_cast<std::size_t>(in_.width) +
              static_cast<std::size_t>(x)] = out(64 + k, cy, cx);
      }
    }
  }
  // Sampling the coarse maps at a full-size pixel, as XFeat does (grid_sample
  // with positions normalized by W - 1).
  const auto coarse = [&](float px, float py, int c) {
    const float gx = std::clamp(px * static_cast<float>(w8) / (W - 1) - 0.5f, 0.0f,
                                static_cast<float>(w8 - 1));
    const float gy = std::clamp(py * static_cast<float>(h8) / (H - 1) - 0.5f, 0.0f,
                                static_cast<float>(h8 - 1));
    const int x0 = static_cast<int>(gx), y0 = static_cast<int>(gy);
    const int x1 = std::min(x0 + 1, w8 - 1), y1 = std::min(y0 + 1, h8 - 1);
    const float ax = gx - static_cast<float>(x0), ay = gy - static_cast<float>(y0);
    return (1 - ay) * ((1 - ax) * out(c, y0, x0) + ax * out(c, y0, x1)) +
           ay * ((1 - ax) * out(c, y1, x0) + ax * out(c, y1, x1));
  };

  struct Candidate {
    int x, y;
    float score;
  };
  std::vector<Candidate> candidates;
  // Inside the image proper, away from the padding.
  const int x_min = static_cast<int>(std::ceil(ox)) + 2, x_max = static_cast<int>(W - ox) - 3;
  const int y_min = static_cast<int>(std::ceil(oy)) + 2, y_max = static_cast<int>(H - oy) - 3;
  for (int y = std::max(0, y_min); y <= std::min(in_.height - 1, y_max); ++y) {
    for (int x = std::max(0, x_min); x <= std::min(in_.width - 1, x_max); ++x) {
      const float v = heat_[static_cast<std::size_t>(y) * static_cast<std::size_t>(in_.width) +
                            static_cast<std::size_t>(x)];
      if (v <= options_.threshold) {
        continue;
      }
      bool peak = true;
      for (int dy = -2; dy <= 2 && peak; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          const int nx = x + dx, ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= in_.width || ny >= in_.height) {
            continue;
          }
          if (heat_[static_cast<std::size_t>(ny) * static_cast<std::size_t>(in_.width) +
                    static_cast<std::size_t>(nx)] > v) {
            peak = false;
            break;
          }
        }
      }
      if (peak) {
        candidates.push_back(
            {x, y, v * coarse(static_cast<float>(x), static_cast<float>(y), 129)});
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.score > b.score; });
  if (static_cast<int>(candidates.size()) > options_.max_keypoints) {
    candidates.resize(static_cast<std::size_t>(options_.max_keypoints));
  }
  result.points.reserve(candidates.size());
  result.scores.reserve(candidates.size());
  result.descriptors.reserve(candidates.size() * kDescriptorSize);
  for (const auto& c : candidates) {
    if (c.score <= 0) {
      continue;
    }
    const float ux = (static_cast<float>(c.x) + 0.5f - ox) / s;
    const float uy = (static_cast<float>(c.y) + 0.5f - oy) / s;
    const Eigen::Vector2f cam = camera_of_upright(rotation, ux / uw, uy / uh);
    // Pixel indices (OpenCV's: centers at whole numbers).
    result.points.emplace_back(cam.x() * static_cast<float>(image.width) - 0.5f,
                               cam.y() * static_cast<float>(image.height) - 0.5f);
    result.scores.push_back(c.score);
    float norm = 0.0f;
    const std::size_t first = result.descriptors.size();
    for (int k = 0; k < kDescriptorSize; ++k) {
      const float d = coarse(static_cast<float>(c.x), static_cast<float>(c.y), k);
      result.descriptors.push_back(d);
      norm += d * d;
    }
    norm = std::sqrt(std::max(norm, 1e-12f));
    for (int k = 0; k < kDescriptorSize; ++k) {
      result.descriptors[first + static_cast<std::size_t>(k)] /= norm;
    }
  }
  return result;
}

// ---------------------------------------------------------------------------
// Views and keyframes

std::size_t LandmarkView::points() const {
  std::size_t n = 0;
  for (std::size_t i = 0; i < world.size(); ++i) {
    n += has_point(i) ? 1 : 0;
  }
  return n;
}

std::size_t LandmarkView::structure_points() const {
  std::size_t n = 0;
  for (std::size_t i = 0; i < world.size(); ++i) {
    n += has_point(i) && labels[i] == kStructure ? 1 : 0;
  }
  return n;
}

std::size_t Landmark::points() const {
  std::size_t n = 0;
  for (const auto& k : keyframes) {
    n += k.points.size();
  }
  return n;
}

LandmarkView make_view(ImageFeatures features, const CameraIntrinsics& intrinsics,
                       const DepthFrame* depth, const Eigen::Isometry3d& world_from_camera,
                       Timestamp time, const LiftOptions& options) {
  LandmarkView view;
  view.time = time;
  view.world_from_camera = world_from_camera;
  view.intrinsics = scaled(intrinsics, features.width, features.height);
  const std::size_t n = features.size();
  view.world.assign(n, Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN()));
  view.labels.assign(n, 0);
  view.features = std::move(features);
  if (depth == nullptr || depth->depth.empty() || view.intrinsics.fx <= 0) {
    return view;
  }
  CameraIntrinsics dk = depth->intrinsics;
  const auto& k = view.intrinsics;
  if (options.depth_center_crop && dk.width > 0 && dk.height > 0) {
    // The depth's pixels are square on the camera's: the same scale both
    // ways, the depth's frame centered on the image.
    const double s = std::min(static_cast<double>(dk.width) / k.width,
                              static_cast<double>(dk.height) / k.height);
    const double ox = (k.width - dk.width / s) / 2.0, oy = (k.height - dk.height / s) / 2.0;
    dk.fx = k.fx * s;
    dk.fy = k.fy * s;
    dk.cx = (k.cx + 0.5 - ox) * s - 0.5;
    dk.cy = (k.cy + 0.5 - oy) * s - 0.5;
  }
  const auto depth_at = [&](int u, int v) -> float {
    if (u < 0 || v < 0 || u >= dk.width || v >= dk.height) {
      return 0.0f;
    }
    const float z = depth->depth[depth->index(u, v)];
    return std::isfinite(z) ? z : 0.0f;
  };
  for (std::size_t i = 0; i < n; ++i) {
    const auto& p = view.features.points[i];
    const double rx = (p.x() - k.cx) / k.fx, ry = (p.y() - k.cy) / k.fy;
    const int u = static_cast<int>(std::lround(dk.fx * rx + dk.cx));
    const int v = static_cast<int>(std::lround(dk.fy * ry + dk.cy));
    const float z = depth_at(u, v);
    if (z < options.min_depth || z > options.max_depth) {
      continue;
    }
    if (!depth->confidence.empty() && depth->confidence[depth->index(u, v)] < options.min_confidence) {
      continue;
    }
    float lo = z, hi = z;
    bool whole = true;
    for (int dy = -1; dy <= 1 && whole; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const float zn = depth_at(u + dx, v + dy);
        if (zn <= 0.0f) {
          whole = false;
          break;
        }
        lo = std::min(lo, zn);
        hi = std::max(hi, zn);
      }
    }
    if (!whole || hi - lo > options.edge_jump * z) {
      continue;
    }
    if (options.max_surface_up < 1.0) {
      // The surface's normal from the depth two pixels either side (in the
      // world: z up); unknown at an edge of the depth, where the point stays.
      const auto lift = [&](int du, int dv) -> std::optional<Eigen::Vector3d> {
        const float zn = depth_at(u + du, v + dv);
        if (zn <= 0.0f) {
          return std::nullopt;
        }
        return Eigen::Vector3d((u + du - dk.cx) / dk.fx * zn, (v + dv - dk.cy) / dk.fy * zn, zn);
      };
      const auto l = lift(-2, 0), r = lift(2, 0), t = lift(0, -2), b = lift(0, 2);
      if (l && r && t && b) {
        const Eigen::Vector3d normal = (*r - *l).cross(*b - *t);
        if (normal.norm() > 0.0 &&
            std::abs((world_from_camera.linear() * normal).normalized().z()) > options.max_surface_up) {
          continue;
        }
      }
    }
    const Eigen::Vector3d camera(rx * z, ry * z, z);
    view.world[i] = (world_from_camera * camera).cast<float>();
    view.labels[i] = depth->labels.empty() ? 0 : depth->labels[depth->index(u, v)];
  }
  return view;
}

LandmarkKeyframe make_keyframe(const LandmarkView& view, std::string id, bool all_classes) {
  LandmarkKeyframe k;
  k.id = std::move(id);
  k.time = view.time;
  k.world_from_camera = view.world_from_camera;
  k.intrinsics = view.intrinsics;
  k.image_width = view.features.width;
  k.image_height = view.features.height;
  for (std::size_t i = 0; i < view.features.size(); ++i) {
    if (!view.has_point(i) || (!all_classes && view.labels[i] != kStructure)) {
      continue;
    }
    k.points.push_back(view.features.points[i]);
    k.world.push_back(view.world[i]);
    k.labels.push_back(view.labels[i]);
    k.descriptors.insert(k.descriptors.end(), view.features.descriptor(i),
                         view.features.descriptor(i) + kDescriptorSize);
  }
  return k;
}

// ---------------------------------------------------------------------------
// Locating a view against a landmark

namespace {

using DescriptorMatrix = Eigen::Matrix<float, Eigen::Dynamic, kDescriptorSize, Eigen::RowMajor>;

// A match of the pooled views: which view, its feature, the landmark's point.
struct Match {
  std::size_t view;
  std::size_t feature;
  Eigen::Vector3d point;  // In the landmark's world.
};

// Mutual nearest neighbours between the view's descriptors and a keyframe's.
std::vector<std::pair<std::size_t, std::size_t>> mutual_matches(
    const Eigen::Map<const DescriptorMatrix>& a, const Eigen::Map<const DescriptorMatrix>& b,
    float min_cosine, std::vector<float>& similarity) {
  std::vector<std::pair<std::size_t, std::size_t>> matches;
  similarity.clear();
  if (a.rows() == 0 || b.rows() == 0) {
    return matches;
  }
  const Eigen::MatrixXf s = a * b.transpose();
  std::vector<Eigen::Index> best_b(static_cast<std::size_t>(s.rows()));
  for (Eigen::Index i = 0; i < s.rows(); ++i) {
    s.row(i).maxCoeff(&best_b[static_cast<std::size_t>(i)]);
  }
  for (Eigen::Index j = 0; j < s.cols(); ++j) {
    Eigen::Index i = 0;
    const float v = s.col(j).maxCoeff(&i);
    if (best_b[static_cast<std::size_t>(i)] == j && v >= min_cosine) {
      matches.emplace_back(static_cast<std::size_t>(i), static_cast<std::size_t>(j));
      similarity.push_back(v);
    }
  }
  return matches;
}

struct Projector {
  Eigen::Isometry3d camera_from_world;
  CameraIntrinsics k;
  // The pixel a world point lands on, or nullopt behind the camera.
  std::optional<Eigen::Vector2d> operator()(const Eigen::Vector3d& world) const {
    const Eigen::Vector3d p = camera_from_world * world;
    if (p.z() < 0.1) {
      return std::nullopt;
    }
    return Eigen::Vector2d(k.fx * p.x() / p.z() + k.cx, k.fy * p.y() / p.z() + k.cy);
  }
};

// The pooled views, as the fit sees them.
struct Pool {
  std::vector<const LandmarkView*> views;
  std::vector<Projector> project;  // Per view.
  std::vector<double> threshold;   // Per view: a fitting match's error, px.

  // A match's reprojection error under t, minus its view's threshold (<= 0:
  // it fits), and the error itself.
  std::optional<Eigen::Vector2d> residual(const MapTransform& t, const Match& m) const {
    const auto px = project[m.view](t.apply(m.point));
    if (!px) {
      return std::nullopt;
    }
    return *px - views[m.view]->features.points[m.feature].cast<double>();
  }
  double error(const MapTransform& t, const Match& m) const {
    const auto r = residual(t, m);
    return r ? r->norm() : std::numeric_limits<double>::infinity();
  }
};

// Least squares over yaw and translation on the reprojection error of the
// matches within threshold, a few Gauss-Newton steps (numeric Jacobian).
MapTransform refine(const Pool& pool, MapTransform t, const std::vector<Match>& matches) {
  for (int iteration = 0; iteration < 8; ++iteration) {
    Eigen::Matrix4d jtj = Eigen::Matrix4d::Zero();
    Eigen::Vector4d jtr = Eigen::Vector4d::Zero();
    int used = 0;
    for (const auto& m : matches) {
      const auto r = pool.residual(t, m);
      if (!r || r->norm() > pool.threshold[m.view]) {
        continue;
      }
      Eigen::Matrix<double, 2, 4> j;
      bool good = true;
      for (int p = 0; p < 4; ++p) {
        MapTransform d = t;
        const double h = 1e-4;
        if (p == 0) {
          d.yaw += h;
        } else {
          d.translation[p - 1] += h;
        }
        const auto rd = pool.residual(d, m);
        if (!rd) {
          good = false;
          break;
        }
        j.col(p) = (*rd - *r) / h;
      }
      if (!good) {
        continue;
      }
      jtj += j.transpose() * j;
      jtr += j.transpose() * *r;
      ++used;
    }
    if (used < 4) {
      break;
    }
    const Eigen::Vector4d step = (jtj + 1e-6 * Eigen::Matrix4d::Identity()).ldlt().solve(-jtr);
    t.yaw += step[0];
    t.translation += step.tail<3>();
    if (step.norm() < 1e-6) {
      break;
    }
  }
  return t;
}

}  // namespace

LandmarkMatches match_landmark(const Landmark& landmark, const LandmarkView& view,
                               const LocateOptions& options) {
  LandmarkMatches out;
  const auto& f = view.features;
  if (f.size() == 0 || landmark.keyframes.empty()) {
    out.why = f.size() == 0 ? "no features in the view" : "the landmark has no keyframes";
    return out;
  }
  const Eigen::Map<const DescriptorMatrix> a(f.descriptors.data(),
                                             static_cast<Eigen::Index>(f.size()), kDescriptorSize);
  // Matches per keyframe, then the best few keyframes' together (each view
  // feature keeping its most alike match).
  struct PerKeyframe {
    std::size_t keyframe;
    std::vector<LandmarkMatches::Match> matches;
  };
  std::vector<PerKeyframe> per;
  std::vector<float> sim;
  for (std::size_t k = 0; k < landmark.keyframes.size(); ++k) {
    const auto& kf = landmark.keyframes[k];
    // The keyframe's points to match: structures only, unless all classes.
    std::vector<std::size_t> use;
    for (std::size_t i = 0; i < kf.points.size(); ++i) {
      if (options.all_classes || kf.labels[i] == kStructure) {
        use.push_back(i);
      }
    }
    if (use.empty()) {
      continue;
    }
    std::vector<float> desc;
    desc.reserve(use.size() * kDescriptorSize);
    for (const auto i : use) {
      desc.insert(desc.end(), kf.descriptor(i), kf.descriptor(i) + kDescriptorSize);
    }
    const Eigen::Map<const DescriptorMatrix> b(desc.data(), static_cast<Eigen::Index>(use.size()),
                                               kDescriptorSize);
    PerKeyframe p{k, {}};
    const auto mm = mutual_matches(a, b, options.min_cosine, sim);
    for (std::size_t m = 0; m < mm.size(); ++m) {
      p.matches.push_back({mm[m].first, kf.world[use[mm[m].second]].cast<double>(), sim[m]});
    }
    per.push_back(std::move(p));
  }
  std::sort(per.begin(), per.end(), [](const PerKeyframe& x, const PerKeyframe& y) {
    return x.matches.size() > y.matches.size();
  });
  if (per.empty()) {
    out.why = "the landmark has no points to match";
    return out;
  }
  out.keyframe = static_cast<int>(per.front().keyframe);
  std::unordered_map<std::size_t, LandmarkMatches::Match> best;
  for (std::size_t p = 0; p < per.size() && static_cast<int>(p) < options.keyframes; ++p) {
    for (const auto& m : per[p].matches) {
      const auto it = best.find(m.feature);
      if (it == best.end() || it->second.similarity < m.similarity) {
        best[m.feature] = m;
      }
    }
  }
  out.matches.reserve(best.size());
  for (auto& [_, m] : best) {
    out.matches.push_back(m);
  }
  std::sort(out.matches.begin(), out.matches.end(),
            [](const LandmarkMatches::Match& x, const LandmarkMatches::Match& y) { return x.feature < y.feature; });
  return out;
}

LandmarkFix locate(const Landmark& landmark, const LandmarkView& view,
                   const LocateOptions& options) {
  const auto matches = match_landmark(landmark, view, options);
  return locate_pooled({&view}, {&matches}, options);
}

LandmarkFix locate_pooled(const std::vector<const LandmarkView*>& views,
                          const std::vector<const LandmarkMatches*>& view_matches,
                          const LocateOptions& options) {
  if (views.size() != view_matches.size()) {
    throw std::invalid_argument("locate_pooled: a LandmarkMatches per view");
  }
  LandmarkFix fix;
  if (views.empty()) {
    fix.why = "no views";
    return fix;
  }
  fix.keyframe = view_matches.back()->keyframe;
  Pool pool;
  std::vector<Match> matches;
  for (std::size_t v = 0; v < views.size(); ++v) {
    const auto& view = *views[v];
    pool.views.push_back(&view);
    pool.project.push_back({view.world_from_camera.inverse(), view.intrinsics});
    pool.threshold.push_back(options.inlier_share * static_cast<double>(view.features.width));
    for (const auto& m : view_matches[v]->matches) {
      matches.push_back({v, m.feature, m.point});
    }
  }
  if (matches.empty() && views.size() == 1 && !view_matches.front()->why.empty()) {
    fix.why = view_matches.front()->why;
    return fix;
  }
  fix.matches = static_cast<int>(matches.size());
  if (fix.matches < options.min_inliers) {
    fix.why = "few matches (" + std::to_string(fix.matches) + ")";
    return fix;
  }
  // Matches whose view feature has a point make hypotheses: two give yaw and
  // translation (z up in both worlds; the views share theirs).
  const auto point_of = [&](const Match& m) { return views[m.view]->world[m.feature].cast<double>(); };
  std::vector<std::size_t> sampled;
  for (std::size_t i = 0; i < matches.size(); ++i) {
    if (views[matches[i].view]->has_point(matches[i].feature)) {
      sampled.push_back(i);
    }
  }
  if (sampled.size() < 2) {
    fix.why = "no depth at the matches";
    return fix;
  }
  const auto count = [&](const MapTransform& t, double& error) {
    int n = 0;
    error = 0.0;
    for (const auto& m : matches) {
      const double e = pool.error(t, m);
      if (e <= pool.threshold[m.view]) {
        ++n;
        error += e * e;
      }
    }
    return n;
  };
  std::mt19937 rng(options.seed);
  std::uniform_int_distribution<std::size_t> pick(0, sampled.size() - 1);
  MapTransform best_t;
  int best_n = -1;
  double best_error = 0.0;
  for (int it = 0; it < options.iterations; ++it) {
    const std::size_t i = sampled[pick(rng)], j = sampled[pick(rng)];
    if (i == j) {
      continue;
    }
    const Eigen::Vector3d qi = point_of(matches[i]);
    const Eigen::Vector3d qj = point_of(matches[j]);
    const Eigen::Vector3d li = matches[i].point, lj = matches[j].point;
    const Eigen::Vector2d dq = (qj - qi).head<2>(), dl = (lj - li).head<2>();
    if (dl.norm() < 0.2 || std::abs(dq.norm() - dl.norm()) > 0.15 * dl.norm() + 0.05 ||
        std::abs((qj.z() - qi.z()) - (lj.z() - li.z())) > 0.25) {
      continue;
    }
    MapTransform t;
    t.yaw = wrap(std::atan2(dq.y(), dq.x()) - std::atan2(dl.y(), dl.x()));
    const Eigen::Matrix3d r = Eigen::AngleAxisd(t.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    t.translation = 0.5 * ((qi - r * li) + (qj - r * lj));
    double error = 0.0;
    const int n = count(t, error);
    if (n > best_n || (n == best_n && error < best_error)) {
      best_n = n;
      best_t = t;
      best_error = error;
    }
  }
  if (best_n < 2) {
    fix.why = "no consistent pair of matches";
    return fix;
  }
  MapTransform t = refine(pool, best_t, matches);
  t = refine(pool, t, matches);
  // The fitting matches, their spread over the image, and their error.
  std::array<int, 16> grid{};
  double sum = 0.0;
  int n = 0;
  std::vector<double> heights;
  for (const auto& m : matches) {
    const double e = pool.error(t, m);
    if (e <= pool.threshold[m.view]) {
      ++n;
      fix.last_view_inliers += m.view + 1 == views.size() ? 1 : 0;
      sum += e * e;
      heights.push_back(m.point.z());
      const auto& f = views[m.view]->features;
      const auto& p = f.points[m.feature];
      const int gx = std::clamp(static_cast<int>(4.0f * p.x() / static_cast<float>(f.width)), 0, 3);
      const int gy = std::clamp(static_cast<int>(4.0f * p.y() / static_cast<float>(f.height)), 0, 3);
      ++grid[static_cast<std::size_t>(gy * 4 + gx)];
    }
  }
  fix.view_from_landmark = t;
  t.yaw = wrap(t.yaw);
  fix.view_from_landmark.yaw = t.yaw;
  fix.inliers = n;
  fix.cells = static_cast<int>(std::count_if(grid.begin(), grid.end(), [](int c) { return c > 0; }));
  fix.rms_px = n > 0 ? std::sqrt(sum / n) : 0.0;
  if (heights.size() >= 2) {
    // From the 10th to the 90th percentile.
    std::sort(heights.begin(), heights.end());
    const auto at = [&](double q) {
      return heights[static_cast<std::size_t>(q * static_cast<double>(heights.size() - 1))];
    };
    fix.height_spread = at(0.9) - at(0.1);
  }
  const double ratio = static_cast<double>(n) / static_cast<double>(matches.size());
  if (n < options.min_inliers) {
    fix.why = "few fitting matches (" + std::to_string(n) + " of " + std::to_string(fix.matches) + ")";
  } else if (fix.cells < options.min_cells) {
    fix.why = "fitting matches bunched in " + std::to_string(fix.cells) + " cells";
  } else if (ratio < options.min_inlier_ratio) {
    fix.why = "too few of the matches fit (" + std::to_string(static_cast<int>(100 * ratio)) + "%)";
  } else if (fix.height_spread < options.min_height_spread) {
    fix.why = "fitting matches all on one flat surface";
  } else {
    fix.ok = true;
  }
  return fix;
}

double placement_distance(const MapTransform& a, const MapTransform& b, const Eigen::Vector3d& at) {
  return (a.apply(at) - b.apply(at)).norm();
}

double placement_turn_deg(const MapTransform& a, const MapTransform& b) {
  return std::abs(wrap(a.yaw - b.yaw)) * 180.0 / kPi;
}

// ---------------------------------------------------------------------------
// Capture

LandmarkCapture::LandmarkCapture(CaptureOptions options) : options_(options) {}

namespace {

double turn_deg(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle() * 180.0 / kPi;
}

// The keyframes' cameras as seen from the landmark's middle: the widest
// angle between any two, across (horizontally).
double span_deg(const std::vector<LandmarkKeyframe>& keyframes) {
  Eigen::Vector3d middle = Eigen::Vector3d::Zero();
  std::size_t n = 0;
  for (const auto& k : keyframes) {
    for (const auto& p : k.world) {
      middle += p.cast<double>();
      ++n;
    }
  }
  if (n == 0 || keyframes.size() < 2) {
    return 0.0;
  }
  middle /= static_cast<double>(n);
  double widest = 0.0;
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    const Eigen::Vector2d a = (keyframes[i].world_from_camera.translation() - middle).head<2>();
    for (std::size_t j = i + 1; j < keyframes.size(); ++j) {
      const Eigen::Vector2d b = (keyframes[j].world_from_camera.translation() - middle).head<2>();
      if (a.norm() < 1e-3 || b.norm() < 1e-3) {
        continue;
      }
      const double c = std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0);
      widest = std::max(widest, std::acos(c) * 180.0 / kPi);
    }
  }
  return widest;
}

}  // namespace

CaptureProgress LandmarkCapture::add(const LandmarkView& view, std::vector<std::uint8_t> jpeg,
                                     const std::string& visit) {
  auto& p = progress_;
  const std::size_t with_depth = view.points();
  const std::size_t usable = options_.all_classes ? with_depth : view.structure_points();
  p.view_points = static_cast<int>(usable);
  p.view_structure = with_depth > 0 ? static_cast<double>(view.structure_points()) /
                                          static_cast<double>(with_depth)
                                    : 0.0;
  bool added = false;
  if (p.view_points >= options_.keyframe_min_points &&
      static_cast<int>(keyframes_.size()) < options_.max_keyframes) {
    bool apart = true;
    for (const auto& k : keyframes_) {
      const double moved = (k.world_from_camera.translation() - view.world_from_camera.translation()).norm();
      if (moved < options_.keyframe_m && turn_deg(k.world_from_camera, view.world_from_camera) < options_.keyframe_deg) {
        apart = false;
        break;
      }
    }
    if (apart) {
      char id[16];
      std::snprintf(id, sizeof(id), "kf%03d", static_cast<int>(keyframes_.size()));
      auto k = make_keyframe(view, id, options_.all_classes);
      k.visit = visit;
      k.jpeg = std::move(jpeg);
      keyframes_.push_back(std::move(k));
      added = true;
    }
  }
  p.keyframes = static_cast<int>(keyframes_.size());
  p.points = 0;
  for (const auto& k : keyframes_) {
    p.points += static_cast<int>(k.points.size());
  }
  p.span_deg = span_deg(keyframes_);
  const double kf = std::min(1.0, static_cast<double>(p.keyframes) / options_.min_keyframes);
  const double pts = std::min(1.0, static_cast<double>(p.points) / options_.target_points);
  const double span = std::min(1.0, p.span_deg / options_.target_span_deg);
  p.progress = 0.2 * kf + 0.4 * pts + 0.4 * span;
  p.done = kf >= 1.0 && pts >= 1.0 && span >= 1.0;
  if (p.done) {
    p.hint.clear();
  } else if (with_depth < static_cast<std::size_t>(options_.keyframe_min_points)) {
    p.hint = "Move closer: 1 to 5 m from it, with good light";
  } else if (p.view_points < options_.keyframe_min_points) {
    p.hint = "Mostly plants or lawn: aim at the house, a wall or a fence";
  } else if (!added && span < 1.0) {
    p.hint = "Step slowly sideways, keeping it in view";
  } else {
    p.hint.clear();
  }
  return p;
}

Landmark LandmarkCapture::landmark() const {
  Landmark l;
  l.keyframes = keyframes_;
  return l;
}

LandmarkCheck check_landmark(const Landmark& landmark, const LocateOptions& options) {
  LandmarkCheck check;
  std::vector<double> errors_m, errors_deg;
  for (std::size_t k = 0; k < landmark.keyframes.size(); ++k) {
    const auto& q = landmark.keyframes[k];
    Landmark rest = landmark;
    rest.keyframes.clear();
    for (std::size_t j = 0; j < landmark.keyframes.size(); ++j) {
      const auto dt = std::abs(static_cast<double>(landmark.keyframes[j].time - q.time)) * 1e-9;
      if (j != k && dt >= 1.0) {
        rest.keyframes.push_back(landmark.keyframes[j]);
      }
    }
    if (rest.keyframes.empty()) {
      continue;
    }
    LandmarkView view;
    view.time = q.time;
    view.features.width = q.image_width;
    view.features.height = q.image_height;
    view.features.points = q.points;
    view.features.scores.assign(q.points.size(), 1.0f);
    view.features.descriptors = q.descriptors;
    view.world = q.world;
    view.labels = q.labels;
    view.intrinsics = q.intrinsics;
    view.world_from_camera = q.world_from_camera;
    const auto fix = locate(rest, view, options);
    ++check.tries;
    if (fix.ok) {
      ++check.placed;
      const Eigen::Vector3d at = q.world_from_camera.translation();
      errors_m.push_back(placement_distance(fix.view_from_landmark, MapTransform{}, at));
      errors_deg.push_back(placement_turn_deg(fix.view_from_landmark, MapTransform{}));
      check.worst_m = std::max(check.worst_m, errors_m.back());
      check.worst_deg = std::max(check.worst_deg, errors_deg.back());
    }
  }
  const auto median = [](std::vector<double> v) {
    if (v.empty()) {
      return 0.0;
    }
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
  };
  check.median_m = median(errors_m);
  check.median_deg = median(errors_deg);
  if (check.tries == 0) {
    check.why = "too few keyframes a second apart to check";
  } else if (3 * check.placed < 2 * check.tries) {
    check.why = "its views don't recognize each other (" + std::to_string(check.placed) + " of " +
                std::to_string(check.tries) + ")";
  } else if (check.median_m > 0.15 || check.median_deg > 2.0) {
    check.why = "its views place each other inconsistently";
  } else {
    check.ok = true;
  }
  return check;
}

double landmark_quality(const Landmark& landmark, const LandmarkCheck& check,
                        const CaptureOptions& options) {
  const double pts = std::min(1.0, static_cast<double>(landmark.points()) / options.target_points);
  const double kf = std::min(1.0, static_cast<double>(landmark.keyframes.size()) / options.min_keyframes);
  const double placed = check.tries > 0 ? static_cast<double>(check.placed) / check.tries : 0.0;
  return 0.4 * pts + 0.2 * kf + 0.4 * (check.ok ? placed : 0.0);
}

void add_look(Landmark& landmark, const LandmarkView& view, const LandmarkFix& fix,
              const std::string& visit, std::vector<std::uint8_t> jpeg, int max_keyframes) {
  const Eigen::Isometry3d landmark_from_view = isometry(fix.view_from_landmark.inverse());
  char id[16];
  int next = 0;
  for (const auto& k : landmark.keyframes) {
    if (k.id.size() > 2) {
      next = std::max(next, std::atoi(k.id.c_str() + 2) + 1);
    }
  }
  std::snprintf(id, sizeof(id), "kf%03d", next);
  auto k = make_keyframe(view, id);
  if (k.points.empty()) {
    return;
  }
  k.visit = visit;
  k.jpeg = std::move(jpeg);
  k.world_from_camera = landmark_from_view * k.world_from_camera;
  for (auto& p : k.world) {
    p = (landmark_from_view * p.cast<double>()).cast<float>();
  }
  landmark.keyframes.push_back(std::move(k));
  // Over the limit: drop the keyframe (not the newest) nearest another of
  // the same visit, so the looks of other days stay.
  while (static_cast<int>(landmark.keyframes.size()) > max_keyframes) {
    std::size_t drop = 0;
    double nearest = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < landmark.keyframes.size(); ++i) {
      for (std::size_t j = 0; j < landmark.keyframes.size(); ++j) {
        if (i == j || landmark.keyframes[i].visit != landmark.keyframes[j].visit) {
          continue;
        }
        const double d = (landmark.keyframes[i].world_from_camera.translation() -
                          landmark.keyframes[j].world_from_camera.translation()).norm() +
                         turn_deg(landmark.keyframes[i].world_from_camera,
                                  landmark.keyframes[j].world_from_camera) / 30.0;
        if (d < nearest) {
          nearest = d;
          drop = i;
        }
      }
    }
    landmark.keyframes.erase(landmark.keyframes.begin() + static_cast<std::ptrdiff_t>(drop));
  }
}

// ---------------------------------------------------------------------------
// Finding the site

LandmarkFinder::LandmarkFinder(std::vector<Placed> landmarks, FinderOptions options)
    : landmarks_(std::move(landmarks)), options_(options) {}

void LandmarkFinder::reset() {
  state_ = State{};
  recent_.clear();
  pool_.clear();
}

LandmarkFix LandmarkFinder::try_landmark(std::size_t landmark) {
  const auto& l = landmarks_[landmark].landmark;
  std::vector<const LandmarkView*> views;
  std::vector<const LandmarkMatches*> matches;
  for (std::size_t i = 0; i < pool_.size(); ++i) {
    auto& m = pool_[i].matches[landmark];
    if (!m) {
      m = match_landmark(l, pool_[i].view, options_.locate);
    }
    // The current view, and the earlier ones with matches.
    if (i + 1 == pool_.size() || !m->matches.empty()) {
      views.push_back(&pool_[i].view);
      matches.push_back(&*m);
    }
  }
  state_.pooled_views = static_cast<int>(views.size());
  auto fix = locate_pooled(views, matches, options_.locate);
  if (fix.ok && views.size() > 1 && fix.last_view_inliers < options_.pool_own_inliers) {
    fix.ok = false;
    fix.why = "the view's own fitting matches are few (" + std::to_string(fix.last_view_inliers) + ")";
  }
  return fix;
}

bool LandmarkFinder::agree(const MapTransform& a, const MapTransform& b,
                           const Eigen::Vector3d& at) const {
  return placement_distance(a, b, at) <= options_.agree_m &&
         placement_turn_deg(a, b) <= options_.agree_deg;
}

const LandmarkFinder::State& LandmarkFinder::add(const LandmarkView& view) {
  ++state_.tries;
  state_.last_vetoed = false;
  state_.moved = false;
  state_.pooled_views = 0;
  if (landmarks_.empty()) {
    return state_;
  }
  // The pool: this view and those of the pool_s seconds before it.
  const auto pool_ns = static_cast<Timestamp>(std::max(options_.pool_s, 0.0) * 1e9);
  if (options_.pool_s <= 0.0) {
    pool_.clear();
  }
  while (!pool_.empty() && (pool_.front().view.time < view.time - pool_ns ||
                            static_cast<int>(pool_.size()) > std::max(options_.pool_views, 0))) {
    pool_.pop_front();
  }
  pool_.push_back({view, std::vector<std::optional<LandmarkMatches>>(landmarks_.size())});
  std::optional<LandmarkFix> found;
  std::size_t which = 0;
  LandmarkFix best_failed;
  for (std::size_t n = 0; n < landmarks_.size(); ++n) {
    const std::size_t i = (next_ + n) % landmarks_.size();
    auto fix = try_landmark(i);
    if (fix.ok) {
      found = fix;
      which = i;
      break;
    }
    if (fix.inliers >= best_failed.inliers) {
      best_failed = fix;
    }
  }
  if (!found) {
    state_.last = best_failed;
    return state_;
  }
  next_ = which;
  const MapTransform site_from_world =
      landmarks_[which].site_from_landmark.after(found->view_from_landmark.inverse());
  if (heading_) {
    // The veto: far off the heading, by more than its own uncertainty.
    const double off = std::abs(std::remainder(site_from_world.yaw - heading_->yaw, 2.0 * kPi));
    const double limit = std::max(options_.veto_deg * kPi / 180.0,
                                  options_.heading_sigmas * heading_->sigma);
    if (off > limit) {
      ++state_.vetoed;
      state_.last_vetoed = true;
      state_.last = *found;
      state_.last.ok = false;
      std::ostringstream why;
      why << "vetoed: " << std::lround(off * 180.0 / kPi) << " deg off the heading";
      state_.last.why = why.str();
      return state_;
    }
  }
  state_.last = *found;
  state_.landmark = landmarks_[which].landmark.id;
  recent_.push_back({state_.tries, view.time, site_from_world});
  const bool by_time = options_.window_s > 0.0;
  const auto window_ns = static_cast<Timestamp>(options_.window_s * 1e9);
  recent_.erase(std::remove_if(recent_.begin(), recent_.end(),
                               [&](const Recent& r) {
                                 return by_time ? view.time - r.time > window_ns
                                                : r.try_index <= state_.tries - options_.window;
                               }),
                recent_.end());
  const Eigen::Vector3d at = view.world_from_camera.translation();
  int agreeing = 0;
  for (auto it = recent_.rbegin(); it != recent_.rend(); ++it) {
    if (agree(it->site_from_world, site_from_world, at)) {
      ++agreeing;
    } else if (!by_time) {
      break;  // In a row.
    }
  }
  state_.agreeing = agreeing;
  if (!state_.clear) {
    state_.site_from_world = site_from_world;
    state_.has_fix = true;
    state_.clear = agreeing >= options_.agree;
  } else if (options_.replace_after > 0 && agreeing >= options_.replace_after &&
             std::none_of(recent_.begin(), recent_.end(), [&](const Recent& r) {
               return agree(r.site_from_world, state_.site_from_world, at);
             })) {
    // The window's fixes agree with each other and none with the placement.
    state_.site_from_world = site_from_world;
    ++state_.replaced;
    state_.moved = true;
  }
  return state_;
}

std::optional<HeadingPrior> heading_from_gps(const GeoReference& run, const GeoReference& site) {
  if (!std::isfinite(run.heading_sigma) || !std::isfinite(site.heading_sigma)) {
    return std::nullopt;
  }
  // enu = Rz(heading) * frame, for both: site = Rz(run - site) * world.
  return HeadingPrior{std::remainder(run.heading - site.heading, 2.0 * kPi),
                      std::hypot(run.heading_sigma, site.heading_sigma)};
}

// ---------------------------------------------------------------------------
// Storage

namespace {

constexpr const char* kLandmarksCsv = "landmarks.csv";
constexpr const char* kKeyframesCsv = "keyframes.csv";
constexpr std::uint32_t kFeatVersion = 1;

std::string clean(std::string s) {
  for (auto& c : s) {
    if (c == ',' || c == '\n' || c == '\r') {
      c = ' ';
    }
  }
  return s;
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> out;
  std::string cell;
  std::istringstream in(line);
  while (std::getline(in, cell, ',')) {
    out.push_back(cell);
  }
  if (!line.empty() && line.back() == ',') {
    out.emplace_back();
  }
  return out;
}

void write_file(const std::filesystem::path& path, const std::string& text) {
  const auto tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary);
    if (!out) {
      throw std::runtime_error("can't write " + tmp);
    }
    out << text;
  }
  std::filesystem::rename(tmp, path);
}

template <typename T>
void put(std::string& out, const T& v) {
  out.append(reinterpret_cast<const char*>(&v), sizeof(T));
}

template <typename T>
T get(const std::string& in, std::size_t& at) {
  if (at + sizeof(T) > in.size()) {
    throw std::runtime_error("landmark features: truncated");
  }
  T v;
  std::memcpy(&v, in.data() + at, sizeof(T));
  at += sizeof(T);
  return v;
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("can't read " + path.string());
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

struct Row {
  std::string id, kind, name, frame, created, source;
  double quality = 0.0;
  std::size_t keyframes = 0;
};

std::vector<Row> read_rows(const std::filesystem::path& csv) {
  std::vector<Row> rows;
  std::ifstream in(csv);
  std::string line;
  bool header = true;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (header) {
      header = false;
      continue;
    }
    const auto c = split(line);
    if (c.size() < 8 || c[0].empty()) {
      continue;
    }
    Row r{c[0], c[1], c[2], c[3], c[4], c[5], std::atof(c[6].c_str()),
          static_cast<std::size_t>(std::atoll(c[7].c_str()))};
    rows.push_back(r);
  }
  return rows;
}

void write_rows(const std::filesystem::path& csv, const std::vector<Row>& rows) {
  std::ostringstream out;
  out << "id,kind,name,tracking_frame,created,source,quality,keyframes\n";
  for (const auto& r : rows) {
    out << clean(r.id) << ',' << clean(r.kind) << ',' << clean(r.name) << ',' << clean(r.frame)
        << ',' << clean(r.created) << ',' << clean(r.source) << ',' << r.quality << ','
        << r.keyframes << '\n';
  }
  write_file(csv, out.str());
}

}  // namespace

void save_landmark(const std::filesystem::path& dir, const Landmark& landmark) {
  if (landmark.id.empty() || landmark.id.find_first_of("/\\.,") != std::string::npos) {
    throw std::invalid_argument("landmark id '" + landmark.id + "' isn't a plain name");
  }
  const auto folder = dir / landmark.id;
  std::filesystem::create_directories(folder);
  std::ostringstream csv;
  csv.precision(9);
  csv << "id,visit,time,qw,qx,qy,qz,tx,ty,tz,image_width,image_height,width,height,fx,fy,cx,cy,points\n";
  for (const auto& k : landmark.keyframes) {
    const Eigen::Quaterniond q(k.world_from_camera.linear());
    const Eigen::Vector3d t = k.world_from_camera.translation();
    csv << clean(k.id) << ',' << clean(k.visit) << ',' << k.time << ',' << q.w() << ',' << q.x()
        << ',' << q.y() << ',' << q.z() << ',' << t.x() << ',' << t.y() << ',' << t.z() << ','
        << k.image_width << ',' << k.image_height << ',' << k.intrinsics.width << ','
        << k.intrinsics.height << ',' << k.intrinsics.fx << ',' << k.intrinsics.fy << ','
        << k.intrinsics.cx << ',' << k.intrinsics.cy << ',' << k.points.size() << '\n';
    std::string feat = "VGLF";
    put(feat, kFeatVersion);
    put(feat, static_cast<std::uint32_t>(k.points.size()));
    for (std::size_t i = 0; i < k.points.size(); ++i) {
      put(feat, k.points[i].x());
      put(feat, k.points[i].y());
      put(feat, k.world[i].x());
      put(feat, k.world[i].y());
      put(feat, k.world[i].z());
      put(feat, k.labels[i]);
      for (int d = 0; d < kDescriptorSize; ++d) {
        const float v = k.descriptor(i)[d];
        put(feat, static_cast<std::int8_t>(std::clamp(std::lround(v * 127.0f), -127L, 127L)));
      }
    }
    write_file(folder / (k.id + ".feat"), feat);
    if (!k.jpeg.empty()) {
      write_file(folder / (k.id + ".jpg"), std::string(k.jpeg.begin(), k.jpeg.end()));
    }
  }
  write_file(folder / kKeyframesCsv, csv.str());
  // Keyframes dropped since the last save.
  for (const auto& entry : std::filesystem::directory_iterator(folder)) {
    const auto stem = entry.path().stem().string();
    const auto ext = entry.path().extension().string();
    if ((ext == ".feat" || ext == ".jpg") &&
        std::none_of(landmark.keyframes.begin(), landmark.keyframes.end(),
                     [&](const LandmarkKeyframe& k) { return k.id == stem; })) {
      std::filesystem::remove(entry.path());
    }
  }
  auto rows = read_rows(dir / kLandmarksCsv);
  Row row{landmark.id,     landmark.kind,    landmark.name,
          landmark.tracking_frame, landmark.created, landmark.source,
          landmark.quality, landmark.keyframes.size()};
  const auto it = std::find_if(rows.begin(), rows.end(), [&](const Row& r) { return r.id == landmark.id; });
  if (it == rows.end()) {
    rows.push_back(row);
  } else {
    *it = row;
  }
  write_rows(dir / kLandmarksCsv, rows);
}

std::vector<Landmark> load_landmarks(const std::filesystem::path& dir) {
  std::vector<Landmark> out;
  if (!std::filesystem::exists(dir / kLandmarksCsv)) {
    return out;
  }
  for (const auto& row : read_rows(dir / kLandmarksCsv)) {
    Landmark l;
    l.id = row.id;
    l.kind = row.kind;
    l.name = row.name;
    l.tracking_frame = row.frame;
    l.created = row.created;
    l.source = row.source;
    l.quality = row.quality;
    const auto folder = dir / row.id;
    std::ifstream in(folder / kKeyframesCsv);
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (header) {
        header = false;
        continue;
      }
      const auto c = split(line);
      if (c.size() < 19) {
        continue;
      }
      LandmarkKeyframe k;
      k.id = c[0];
      k.visit = c[1];
      k.time = std::atoll(c[2].c_str());
      const Eigen::Quaterniond q(std::atof(c[3].c_str()), std::atof(c[4].c_str()),
                                 std::atof(c[5].c_str()), std::atof(c[6].c_str()));
      k.world_from_camera = Eigen::Isometry3d::Identity();
      k.world_from_camera.linear() = q.normalized().toRotationMatrix();
      k.world_from_camera.translation() =
          Eigen::Vector3d(std::atof(c[7].c_str()), std::atof(c[8].c_str()), std::atof(c[9].c_str()));
      k.image_width = std::atoi(c[10].c_str());
      k.image_height = std::atoi(c[11].c_str());
      k.intrinsics.width = std::atoi(c[12].c_str());
      k.intrinsics.height = std::atoi(c[13].c_str());
      k.intrinsics.fx = std::atof(c[14].c_str());
      k.intrinsics.fy = std::atof(c[15].c_str());
      k.intrinsics.cx = std::atof(c[16].c_str());
      k.intrinsics.cy = std::atof(c[17].c_str());
      const std::string feat = read_file(folder / (k.id + ".feat"));
      std::size_t at = 4;
      if (feat.compare(0, 4, "VGLF") != 0 || get<std::uint32_t>(feat, at) != kFeatVersion) {
        throw std::runtime_error("landmark features " + (folder / (k.id + ".feat")).string() +
                                 ": not version 1");
      }
      const auto n = get<std::uint32_t>(feat, at);
      for (std::uint32_t i = 0; i < n; ++i) {
        const float x = get<float>(feat, at), y = get<float>(feat, at);
        const float wx = get<float>(feat, at), wy = get<float>(feat, at), wz = get<float>(feat, at);
        k.points.emplace_back(x, y);
        k.world.emplace_back(wx, wy, wz);
        k.labels.push_back(get<std::uint8_t>(feat, at));
        float norm = 0.0f;
        const std::size_t first = k.descriptors.size();
        for (int d = 0; d < kDescriptorSize; ++d) {
          const float v = static_cast<float>(get<std::int8_t>(feat, at)) / 127.0f;
          k.descriptors.push_back(v);
          norm += v * v;
        }
        norm = std::sqrt(std::max(norm, 1e-12f));
        for (int d = 0; d < kDescriptorSize; ++d) {
          k.descriptors[first + static_cast<std::size_t>(d)] /= norm;
        }
      }
      const auto jpg = folder / (k.id + ".jpg");
      if (std::filesystem::exists(jpg)) {
        const auto bytes = read_file(jpg);
        k.jpeg.assign(bytes.begin(), bytes.end());
      }
      l.keyframes.push_back(std::move(k));
    }
    out.push_back(std::move(l));
  }
  return out;
}

void remove_landmark(const std::filesystem::path& dir, const std::string& id) {
  auto rows = read_rows(dir / kLandmarksCsv);
  rows.erase(std::remove_if(rows.begin(), rows.end(), [&](const Row& r) { return r.id == id; }),
             rows.end());
  write_rows(dir / kLandmarksCsv, rows);
  std::filesystem::remove_all(dir / id);
}

}  // namespace vg
