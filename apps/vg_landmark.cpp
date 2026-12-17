// vg landmark: landmarks from recordings, and how well other recordings find
// them (docs/design/landmarks.md).
//
//   vg landmark make RECORDING LANDMARKS_DIR --model XFEAT.onnx [--id ID]
//       [--kind primary|station] [--from S] [--to S] [--every S] [--all-classes]
//     A landmark from the recording's views (a capture, or a stretch of a
//     walk or station), checked, saved in LANDMARKS_DIR (a site's landmarks/).
//
//   vg landmark locate LANDMARKS_DIR RECORDING --model XFEAT.onnx [--site SITE]
//       [--every S] [--from S] [--to S] [--landmark ID] [--csv OUT]
//       [--min-inliers N] [--min-cells N] [--min-ratio R] [--cosine C]
//       [--keyframes N] [--share S] [--all-classes] [--agree N]
//       [--window-s S] [--replace-after N] [--veto-deg D] [--no-gps]
//       [--pool-s S] [--pool-own N] [--tracking-frame F] [--finder-only]
//     Places each view of the recording against each landmark (by default
//     each view with the views of the --pool-s seconds before it, 6, their
//     matches in one fit, at least --pool-own of them its own, 0: the
//     finder's pooling; --pool-s 0: each view alone). With --site,
//     each fix is judged against where the site places both recordings
//     (their tracking frames): right within 0.5 m and 3 degrees at the
//     camera, wrong beyond 1 m or 5. Also runs the finder (fixes agreeing
//     over --agree views) and says when it was clear, and whether right;
//     with --site, the finder vetoes fixes far off the recording's GPS
//     heading so far (heading_from_gps), unless --no-gps. The CSV has every
//     fix's raw transform and the camera's place, to place landmarks the
//     site doesn't (recordings from before tracking frames).
//     --tracking-frame: the recording's, for one that has none.
//     --finder-only: only the finder runs (no per-landmark fixes or CSV
//     rows): much faster.
//
//   Both: --labeled-only (only depth images with labels: a recording labeled
//   with vg_segment --every N), --skip-horizontal (no points on flat
//   surfaces: LiftOptions::max_surface_up 0.8).

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "vg_core/io/landmark_recording.hpp"
#include "vg_core/io/session_reader.hpp"
#include "vg_core/landmarks.hpp"
#include "vg_core/onnx_backend.hpp"
#include "vg_core/site.hpp"

namespace {

std::optional<std::string> option(int argc, char** argv, const std::string& name) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (argv[i] == name) {
      return std::string(argv[i + 1]);
    }
  }
  return std::nullopt;
}

double number(int argc, char** argv, const std::string& name, double fallback) {
  const auto v = option(argc, argv, name);
  return v ? std::atof(v->c_str()) : fallback;
}

bool has(int argc, char** argv, const std::string& name) {
  for (int i = 1; i < argc; ++i) {
    if (argv[i] == name) {
      return true;
    }
  }
  return false;
}

// The positional arguments after the subcommand.
std::vector<std::string> positional(int argc, char** argv) {
  std::vector<std::string> out;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a.rfind("--", 0) == 0) {
      if (a != "--all-classes" && a != "--depth-crop" && a != "--skip-horizontal" &&
          a != "--labeled-only" && a != "--no-gps" &&
          a != "--finder-only") {
        ++i;  // Its value.
      }
      continue;
    }
    out.push_back(a);
  }
  return out;
}

vg::FeatureExtractor extractor(int argc, char** argv) {
  const auto model = option(argc, argv, "--model");
  if (!model) {
    throw std::runtime_error("--model XFEAT.onnx is needed");
  }
  vg::FeatureOptions f;
  f.max_keypoints = static_cast<int>(number(argc, argv, "--keypoints", 1024));
  return vg::FeatureExtractor(vg::make_onnx_backend(*model, 0), f);
}

vg::io::ViewSampling sampling(int argc, char** argv, double every) {
  vg::io::ViewSampling s;
  s.from = number(argc, argv, "--from", 0.0);
  s.to = number(argc, argv, "--to", std::numeric_limits<double>::infinity());
  s.every = number(argc, argv, "--every", every);
  s.lift.depth_center_crop = has(argc, argv, "--depth-crop");
  if (has(argc, argv, "--skip-horizontal")) {
    s.lift.max_surface_up = 0.8;
  }
  s.labeled_only = has(argc, argv, "--labeled-only");
  return s;
}

vg::LocateOptions locate_options(int argc, char** argv) {
  vg::LocateOptions o;
  o.min_inliers = static_cast<int>(number(argc, argv, "--min-inliers", o.min_inliers));
  o.min_cells = static_cast<int>(number(argc, argv, "--min-cells", o.min_cells));
  o.min_inlier_ratio = number(argc, argv, "--min-ratio", o.min_inlier_ratio);
  o.min_cosine = static_cast<float>(number(argc, argv, "--cosine", o.min_cosine));
  o.keyframes = static_cast<int>(number(argc, argv, "--keyframes", o.keyframes));
  o.inlier_share = number(argc, argv, "--share", o.inlier_share);
  o.all_classes = has(argc, argv, "--all-classes");
  o.min_height_spread = number(argc, argv, "--min-height-spread", o.min_height_spread);
  return o;
}

int make(int argc, char** argv) {
  const auto args = positional(argc, argv);
  if (args.size() != 2) {
    throw std::runtime_error("usage: vg landmark make RECORDING LANDMARKS_DIR --model XFEAT.onnx");
  }
  auto fx = extractor(argc, argv);
  vg::CaptureOptions capture;
  capture.all_classes = has(argc, argv, "--all-classes");
  capture.max_keyframes = static_cast<int>(number(argc, argv, "--max-keyframes", capture.max_keyframes));
  const std::string id =
      option(argc, argv, "--id").value_or("lm-" + vg::io::recorded_time(args[0]));
  const auto made = vg::io::landmark_from_recording(
      args[0], fx, id, option(argc, argv, "--kind").value_or(vg::landmark_kind::kPrimary),
      sampling(argc, argv, 0.0), capture, locate_options(argc, argv));
  const auto& l = made.landmark;
  std::cout << "landmark " << l.id << " (" << l.kind << ") from " << made.views << " views, "
            << fx.backend().name() << " " << std::fixed << std::setprecision(1)
            << fx.last_inference_ms() << " ms a view\n"
            << "  keyframes " << l.keyframes.size() << ", points " << l.points() << ", span "
            << made.progress.span_deg << " deg, done " << (made.progress.done ? "yes" : "no")
            << "\n  self-check: " << made.check.placed << " of " << made.check.tries
            << " placed, median " << std::setprecision(2) << made.check.median_m << " m "
            << made.check.median_deg << " deg, worst " << made.check.worst_m << " m "
            << made.check.worst_deg << " deg: " << (made.check.ok ? "ok" : made.check.why)
            << "\n  quality " << l.quality << ", tracking frame " << l.tracking_frame << "\n";
  if (l.keyframes.empty()) {
    std::cout << "  nothing to save\n";
    return 1;
  }
  std::filesystem::create_directories(args[1]);
  vg::save_landmark(args[1], l);
  std::cout << "  saved in " << args[1] << "\n";
  return 0;
}

int locate(int argc, char** argv) {
  const auto args = positional(argc, argv);
  if (args.size() != 2) {
    throw std::runtime_error("usage: vg landmark locate LANDMARKS_DIR RECORDING --model XFEAT.onnx");
  }
  auto fx = extractor(argc, argv);
  auto landmarks = vg::load_landmarks(args[0]);
  if (const auto only = option(argc, argv, "--landmark")) {
    landmarks.erase(std::remove_if(landmarks.begin(), landmarks.end(),
                                   [&](const vg::Landmark& l) { return l.id != *only; }),
                    landmarks.end());
  }
  if (landmarks.empty()) {
    throw std::runtime_error("no landmarks in " + args[0]);
  }
  const auto options = locate_options(argc, argv);
  std::optional<vg::Site> site;
  if (const auto s = option(argc, argv, "--site")) {
    site.emplace(*s);
  }
  // Each landmark's place in the site, by its tracking frame.
  std::vector<vg::LandmarkFinder::Placed> placed;
  std::map<std::string, std::optional<vg::MapTransform>> site_from_landmark;
  for (const auto& l : landmarks) {
    std::optional<vg::MapTransform> p;
    if (site) {
      p = site->placement_of_tracking_frame(l.tracking_frame);
    }
    site_from_landmark[l.id] = p;
    std::cout << "landmark " << l.id << ": " << l.keyframes.size() << " keyframes, "
              << l.points() << " points, " << (p ? "placed in the site" : "not placed") << "\n";
    if (p) {
      placed.push_back({l, *p});
    }
  }
  vg::FinderOptions finder_options;
  finder_options.locate = options;
  finder_options.agree = static_cast<int>(number(argc, argv, "--agree", finder_options.agree));
  finder_options.window_s = number(argc, argv, "--window-s", finder_options.window_s);
  finder_options.replace_after =
      static_cast<int>(number(argc, argv, "--replace-after", finder_options.replace_after));
  finder_options.veto_deg = number(argc, argv, "--veto-deg", finder_options.veto_deg);
  finder_options.pool_s = number(argc, argv, "--pool-s", finder_options.pool_s);
  finder_options.pool_own_inliers =
      static_cast<int>(number(argc, argv, "--pool-own", finder_options.pool_own_inliers));
  vg::LandmarkFinder finder(placed, finder_options);

  // The recording's GPS and poses, for its heading as known at each view
  // (estimate_geo_reference over the fixes so far), as the phone would.
  std::vector<vg::GpsFix> gps;
  std::vector<vg::PoseStamped> track;
  {
    vg::io::SessionReader reader(args[1]);
    while (const auto m = reader.next()) {
      if (const auto* g = std::get_if<vg::GpsFix>(&*m)) {
        gps.push_back(*g);
      } else if (const auto* p = std::get_if<vg::PoseStamped>(&*m)) {
        track.push_back(*p);
      }
    }
  }
  std::optional<vg::GeoReference> site_geo;
  if (site && !has(argc, argv, "--no-gps")) {
    site_geo = vg::site_geo_reference(site->dir(), site->visits());
  }
  std::size_t gps_used = 0;
  std::optional<vg::GeoReference> run_geo;

  std::ofstream csv;
  if (const auto out = option(argc, argv, "--csv")) {
    csv.open(*out);
    csv << "seconds,landmark,ok,matches,inliers,cells,rms_px,error_m,error_deg,in_view,site_yaw_deg,site_x,site_y,site_z,"
           "fix_yaw_deg,fix_x,fix_y,fix_z,camera_x,camera_y,camera_z,run_heading_deg,run_heading_sigma_deg,"
           "finder_clear,finder_vetoed,height_spread,pooled_views,own_inliers,why\n";
  }
  struct Tally {
    int views = 0, ok = 0, right = 0, near = 0, wrong = 0, judged = 0, facing = 0, ok_facing = 0;
  };
  std::map<std::string, Tally> tally;
  std::optional<vg::MapTransform> site_from_view;
  auto info = vg::io::read_session_info(args[1]);
  if (const auto frame = option(argc, argv, "--tracking-frame")) {
    info.tracking_frame = *frame;  // Recordings from before tracking frames.
  }
  if (site) {
    site_from_view = site->placement_of_tracking_frame(info.tracking_frame);
    std::cout << "recording " << args[1] << ": tracking frame " << info.tracking_frame << ", "
              << (site_from_view ? "placed in the site (the truth)" : "not placed: no truth") << "\n";
  }
  std::optional<double> clear_at;
  std::string clear_verdict;
  double ms = 0.0;
  int views = 0;
  // --pool-s: the views of the last S seconds, with their matches against
  // each landmark.
  const double pool_s = finder_options.pool_s;
  const bool finder_only = has(argc, argv, "--finder-only");
  struct Pooled {
    double seconds;
    vg::LandmarkView view;
    std::vector<vg::LandmarkMatches> matches;  // Per landmark.
  };
  std::deque<Pooled> pool;
  vg::io::ViewSampling s = sampling(argc, argv, 1.0);
  s.keep_jpeg = false;
  vg::io::for_each_landmark_view(args[1], fx, s, [&](vg::io::RecordingView&& rv) {
    ++views;
    ms += fx.last_inference_ms();
    const auto& v = rv.view;
    {
      std::size_t n = 0;
      while (n < gps.size() && gps[n].timestamp <= v.time) {
        ++n;
      }
      if (n != gps_used) {
        gps_used = n;
        std::vector<vg::GpsFix> so_far(gps.begin(), gps.begin() + static_cast<std::ptrdiff_t>(n));
        std::vector<vg::PoseStamped> poses;
        for (const auto& p : track) {
          if (p.timestamp <= v.time) {
            poses.push_back(p);
          }
        }
        run_geo = vg::estimate_geo_reference(so_far, poses);
        if (run_geo && site_geo) {
          finder.set_heading(vg::heading_from_gps(*run_geo, *site_geo));
        }
      }
    }
    const Eigen::Vector3d at = v.world_from_camera.translation();
    if (finder_only) {
      // Only the finder: no per-landmark fixes.
    } else if (pool_s > 0.0) {
      while (!pool.empty() && pool.front().seconds < rv.seconds - pool_s) {
        pool.pop_front();
      }
      Pooled p{rv.seconds, v, {}};
      for (const auto& l : landmarks) {
        p.matches.push_back(vg::match_landmark(l, v, options));
      }
      pool.push_back(std::move(p));
    }
    for (std::size_t li = 0; li < (finder_only ? 0 : landmarks.size()); ++li) {
      const auto& l = landmarks[li];
      vg::LandmarkFix fix;
      int pooled = 1;
      if (pool_s > 0.0) {
        // The current view, and the earlier ones with matches.
        std::vector<const vg::LandmarkView*> pv;
        std::vector<const vg::LandmarkMatches*> pm;
        for (std::size_t i = 0; i < pool.size(); ++i) {
          if (i + 1 == pool.size() || !pool[i].matches[li].matches.empty()) {
            pv.push_back(&pool[i].view);
            pm.push_back(&pool[i].matches[li]);
          }
        }
        pooled = static_cast<int>(pv.size());
        fix = vg::locate_pooled(pv, pm, options);
        // As the finder: the view's own matches must fit too.
        if (fix.ok && pooled > 1 && fix.last_view_inliers < finder_options.pool_own_inliers) {
          fix.ok = false;
          fix.why = "the view's own fitting matches are few (" +
                    std::to_string(fix.last_view_inliers) + ")";
        }
      } else {
        fix = vg::locate(l, v, options);
      }
      auto& t = tally[l.id];
      ++t.views;
      double err_m = NAN, err_deg = NAN;
      const auto& sl = site_from_landmark[l.id];
      // Facing: by the truth, enough of the landmark's points fall in the
      // view's image, seen from within 60 degrees of a keyframe's direction.
      int in_view = 0;
      if (site_from_view && sl) {
        const vg::MapTransform view_from_landmark = site_from_view->inverse().after(*sl);
        const Eigen::Isometry3d camera_from_world = v.world_from_camera.inverse();
        const Eigen::Vector3d look = v.world_from_camera.linear().col(2);
        for (const auto& k : l.keyframes) {
          const Eigen::Vector3d klook = k.world_from_camera.linear().col(2);
          const Eigen::Vector3d klook_view(
              std::cos(view_from_landmark.yaw) * klook.x() - std::sin(view_from_landmark.yaw) * klook.y(),
              std::sin(view_from_landmark.yaw) * klook.x() + std::cos(view_from_landmark.yaw) * klook.y(),
              klook.z());
          if (klook_view.dot(look) < 0.5) {
            continue;
          }
          for (std::size_t i = 0; i < k.world.size(); i += 4) {
            const Eigen::Vector3d p = camera_from_world * view_from_landmark.apply(k.world[i].cast<double>());
            if (p.z() < 0.5 || p.z() > 10.0) {
              continue;
            }
            const double u = v.intrinsics.fx * p.x() / p.z() + v.intrinsics.cx;
            const double w = v.intrinsics.fy * p.y() / p.z() + v.intrinsics.cy;
            in_view += u >= 0 && w >= 0 && u < v.features.width && w < v.features.height ? 1 : 0;
          }
        }
      }
      const bool facing = in_view >= 30;
      t.facing += facing ? 1 : 0;
      if (fix.ok) {
        ++t.ok;
        t.ok_facing += facing ? 1 : 0;
        if (site_from_view && sl) {
          const vg::MapTransform predicted = sl->after(fix.view_from_landmark.inverse());
          err_m = vg::placement_distance(predicted, *site_from_view, at);
          err_deg = vg::placement_turn_deg(predicted, *site_from_view);
          ++t.judged;
          if (err_m <= 0.5 && err_deg <= 3.0) {
            ++t.right;
          } else if (err_m > 1.0 || err_deg > 5.0) {
            ++t.wrong;
          } else {
            ++t.near;
          }
        }
      }
      if (csv) {
        // Where the fix puts the recording's world in the site (when the
        // landmark is placed): to place a recording the site doesn't.
        vg::MapTransform at_site;
        const bool placed_by_fix = fix.ok && sl.has_value();
        if (placed_by_fix) {
          at_site = sl->after(fix.view_from_landmark.inverse());
        }
        csv << std::fixed << std::setprecision(2) << rv.seconds << ',' << l.id << ','
            << (fix.ok ? 1 : 0) << ',' << fix.matches << ',' << fix.inliers << ',' << fix.cells
            << ',' << fix.rms_px << ',' << err_m << ',' << err_deg << ',' << in_view << ','
            << std::setprecision(4)
            << (placed_by_fix ? at_site.yaw * 180.0 / 3.14159265358979323846 : NAN) << ','
            << (placed_by_fix ? at_site.translation.x() : NAN) << ','
            << (placed_by_fix ? at_site.translation.y() : NAN) << ','
            << (placed_by_fix ? at_site.translation.z() : NAN) << ',';
        if (fix.ok) {
          csv << fix.view_from_landmark.yaw * 180.0 / 3.14159265358979323846 << ','
              << fix.view_from_landmark.translation.x() << ',' << fix.view_from_landmark.translation.y()
              << ',' << fix.view_from_landmark.translation.z() << ',';
        } else {
          csv << "nan,nan,nan,nan,";
        }
        csv << at.x() << ',' << at.y() << ',' << at.z() << ','
            << (run_geo ? run_geo->heading * 180.0 / 3.14159265358979323846 : NAN) << ','
            << (run_geo ? run_geo->heading_sigma * 180.0 / 3.14159265358979323846 : NAN) << ','
            << (finder.state().clear ? 1 : 0) << ',' << finder.state().vetoed << ','
            << fix.height_spread << ',' << pooled << ',' << fix.last_view_inliers << ',' << fix.why << '\n';
      }
    }
    if (!placed.empty()) {
      const int replaced_before = finder.state().replaced;
      const auto& state = finder.add(v);
      if (state.replaced != replaced_before) {
        std::cout << "finder: replaced the placement at " << std::fixed << std::setprecision(1)
                  << rv.seconds << " s\n";
      }
      if (state.clear && !clear_at) {
        clear_at = rv.seconds;
        if (site_from_view) {
          const double e = vg::placement_distance(state.site_from_world, *site_from_view, at);
          const double d = vg::placement_turn_deg(state.site_from_world, *site_from_view);
          std::ostringstream text;
          text << std::fixed << std::setprecision(2) << e << " m, " << d << " deg from the truth: "
               << (e <= 0.5 && d <= 3.0 ? "right" : (e > 1.0 || d > 5.0) ? "WRONG" : "near");
          clear_verdict = text.str();
        }
      }
    }
    return true;
  });
  std::cout << views << " views, " << std::fixed << std::setprecision(1)
            << (views > 0 ? ms / views : 0.0) << " ms a view (" << fx.backend().name() << ")\n";
  for (const auto& [id, t] : tally) {
    std::cout << "  " << id << ": " << t.ok << " of " << t.views << " views placed ("
              << t.ok_facing << " of the " << t.facing << " facing it)";
    if (t.judged > 0) {
      std::cout << "; judged " << t.judged << ": right " << t.right << ", near " << t.near
                << ", wrong " << t.wrong;
    }
    std::cout << "\n";
  }
  if (!placed.empty()) {
    if (clear_at) {
      std::cout << "finder: clear at " << std::setprecision(1) << *clear_at << " s"
                << (clear_verdict.empty() ? "" : ", " + clear_verdict) << "\n";
    } else {
      std::cout << "finder: never clear\n";
    }
    std::cout << "finder: " << finder.state().vetoed << " fixes vetoed by the GPS heading, "
              << finder.state().replaced << " placements replaced\n";
  }
  return 0;
}

// Debugging: consecutive views matched, each match's point in the earlier
// view projected into the later by the recorded poses: how far from its
// keypoint (px). Small when features, depth and poses agree.
int consistency(int argc, char** argv) {
  const auto args = positional(argc, argv);
  auto fx = extractor(argc, argv);
  vg::io::ViewSampling s = sampling(argc, argv, 0.5);
  s.keep_jpeg = false;
  std::optional<vg::LandmarkView> previous;
  vg::io::for_each_landmark_view(args[0], fx, s, [&](vg::io::RecordingView&& rv) {
    auto& b = rv.view;
    if (previous) {
      const auto& a = *previous;
      std::vector<double> errors, all;
      const Eigen::Isometry3d camera_from_world = b.world_from_camera.inverse();
      int matches = 0;
      for (std::size_t i = 0; i < a.features.size(); ++i) {
        if (!a.has_point(i)) continue;
        // Its nearest descriptor in b.
        float best = -2; std::size_t bj = 0;
        for (std::size_t j = 0; j < b.features.size(); ++j) {
          float d = 0;
          for (int k = 0; k < vg::kDescriptorSize; ++k) d += a.features.descriptor(i)[k] * b.features.descriptor(j)[k];
          if (d > best) { best = d; bj = j; }
        }
        if (best < 0.82f) continue;
        ++matches;
        const Eigen::Vector3d p = camera_from_world * a.world[i].cast<double>();
        if (p.z() < 0.1) continue;
        const Eigen::Vector2d px(b.intrinsics.fx * p.x() / p.z() + b.intrinsics.cx,
                                 b.intrinsics.fy * p.y() / p.z() + b.intrinsics.cy);
        errors.push_back((px - b.features.points[bj].cast<double>()).norm());
      }
      std::sort(errors.begin(), errors.end());
      const auto q = [&](double f) { return errors.empty() ? NAN : errors[static_cast<std::size_t>(f * (errors.size() - 1))]; };
      std::cout << std::fixed << std::setprecision(1) << rv.seconds << " s: " << b.features.size()
                << " kp, " << b.points() << " with depth (" << b.structure_points() << " structure), "
                << matches << " matches; error px p25 " << q(0.25) << " median " << q(0.5) << " p75 " << q(0.75)
                << "  (image " << b.features.width << "x" << b.features.height << ", fx " << b.intrinsics.fx << ")\n";
    }
    previous = std::move(rv.view);
    return true;
  });
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "make") {
      return make(argc, argv);
    }
    if (command == "consistency") {
      return consistency(argc, argv);
    }
    if (command == "locate") {
      return locate(argc, argv);
    }
    std::cerr << "usage: vg landmark make|locate ... (see apps/vg_landmark.cpp)\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "vg landmark: " << e.what() << "\n";
    return 1;
  }
}
