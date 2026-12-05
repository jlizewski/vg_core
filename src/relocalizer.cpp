#include "vg_core/relocalizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "vg_core/height_map.hpp"
#include "vg_core/voxel_cleanup.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a < -kPi) a += 2 * kPi;
  return a;
}

}  // namespace

bool placements_agree(const MapTransform& a, const MapTransform& b, double distance,
                      double yaw_deg) {
  return (a.translation.head<2>() - b.translation.head<2>()).norm() <= distance &&
         std::abs(wrap(a.yaw - b.yaw)) <= yaw_deg * kPi / 180.0;
}

Relocalizer::Relocalizer(const Site& site, RelocalizationConfig config, std::ostream& log)
    : site_(site), config_(std::move(config)), reference_(site.reference(log)) {}

const RelocalizationTry& Relocalizer::attempt(const RegistrationInput& live,
                                              const std::optional<GeoReference>& geo,
                                              double walked,
                                              const std::optional<HeadingPrior>& compass,
                                              const std::optional<PositionHint>& position) {
  RelocalizationTry t;
  t.walked = walked;
  RegistrationPrior prior = site_.gps_prior(reference_, geo, config_.registration);
  if (compass) {
    prior.yaw = compass->yaw;
    prior.yaw_sigma = compass->sigma;
  }
  if (position) {
    prior.walker = position->site;
    prior.walker_in_map = position->world;
    prior.walker_radius = position->radius;
  }
  t.result = register_map(reference_.input, live, config_.registration, prior);
  tries_.push_back(t);
  if (placement_) {
    tries_.back().clear = true;
    return tries_.back();
  }
  const auto clear = clear_placement(tries_, config_);
  const bool was_rejected =
      clear && std::any_of(rejected_.begin(), rejected_.end(), [&](const MapTransform& r) {
        return placements_agree(*clear, r, config_.agree_distance, config_.agree_yaw_deg);
      });
  if (clear && !was_rejected) {
    placement_ = clear;
    placed_at_ = walked;
    tries_.back().clear = true;
  }
  return tries_.back();
}

std::optional<Eigen::Vector2d> Relocalizer::site_position_of_gps(double latitude,
                                                                double longitude) const {
  return vg::site_position_of_gps(site_.visits(), reference_.visit_geo, latitude, longitude);
}

void Relocalizer::reject() {
  if (placement_) {
    rejected_.push_back(*placement_);
    placement_.reset();
    placed_at_ = 0.0;
  }
}

std::optional<MapTransform> clear_placement(const std::vector<RelocalizationTry>& tries,
                                            const RelocalizationConfig& config) {
  const std::size_t need = config.agree_tries < 1 ? 1 : static_cast<std::size_t>(config.agree_tries);
  if (tries.size() < need) {
    return std::nullopt;
  }
  const MapTransform& latest = tries.back().result.reference_from_map;
  for (std::size_t k = 0; k < need; ++k) {
    const RegistrationResult& r = tries[tries.size() - 1 - k].result;
    // No rival at all (rival_ratio 0) is no ambiguity.
    const bool beats_rivals = r.rival_ratio == 0.0 || r.rival_ratio >= config.min_rival_ratio;
    if (!r.judged || r.overlap < config.min_overlap || r.inliers_30cm < config.min_inliers ||
        !beats_rivals || r.outside_ratio > config.max_outside_ratio ||
        !placements_agree(r.reference_from_map, latest, config.agree_distance, config.agree_yaw_deg)) {
      return std::nullopt;
    }
  }
  return latest;
}

RegistrationInput live_registration_input(const TsdfVolume& volume,
                                          const std::vector<Eigen::Vector3d>& path,
                                          const LiveInputConfig& config) {
  RegistrationInput input;
  const double voxel = volume.config().voxel_size;
  // Occupied voxels, specks left out (as MapPackage::occupied()).
  auto all = volume.occupied_voxels();
  std::sort(all.begin(), all.end(), [](const Eigen::Vector3i& a, const Eigen::Vector3i& b) {
    return std::lexicographical_compare(a.data(), a.data() + 3, b.data(), b.data() + 3);
  });
  const auto min_voxels =
      static_cast<std::size_t>(std::ceil(config.min_blob_volume / (voxel * voxel * voxel) - 1e-9));
  const auto occupied = remove_small_components(all, min_voxels).voxels;
  input.points.reserve(occupied.size());
  for (const auto& v : occupied) {
    input.points.push_back((v.cast<double>().array() + 0.5) * voxel);
  }
  if (occupied.empty()) {
    return input;
  }
  // The surface, the ground and the terrain (the surface, ground and terrain
  // stages).
  const HeightMap surface = make_height_map(volume.extract_surface_points(), config.cell_size);
  GroundConfig ground_config = config.ground;
  ground_config.cell_size = config.cell_size;
  std::vector<SemanticClass> labels;
  if (ground_config.use_labels && volume.has_labels()) {
    labels.reserve(occupied.size());
    for (const auto& v : occupied) {
      labels.push_back(volume.label_of(v, config.min_label_votes).value_or(SemanticClass::Unknown));
    }
  }
  std::vector<float> weights;
  weights.reserve(occupied.size());
  for (const auto& v : occupied) {
    weights.push_back(volume.weight_at(v));
  }
  const GroundSegmentation split = segment_ground(occupied, voxel, ground_config, labels, weights);
  const Terrain terrain = fit_terrain(split.ground.heights, split.ground.filled,
                                      config.terrain.use_path ? path : std::vector<Eigen::Vector3d>{},
                                      config.terrain);
  input.terrain = terrain.heights;
  // Features: the surface over the terrain.
  input.features = surface;
  const HeightMap& t = terrain.heights;
  for (int y = 0; y < input.features.height; ++y) {
    for (int x = 0; x < input.features.width; ++x) {
      float& value = input.features.heights[static_cast<std::size_t>(y) *
                                                static_cast<std::size_t>(input.features.width) +
                                            static_cast<std::size_t>(x)];
      const Eigen::Vector2d center =
          input.features.origin + Eigen::Vector2d(x + 0.5, y + 0.5) * input.features.cell_size;
      const Eigen::Vector2d f = (center - t.origin) / t.cell_size;
      const int tx = static_cast<int>(std::floor(f.x()));
      const int ty = static_cast<int>(std::floor(f.y()));
      if (std::isnan(value) || tx < 0 || ty < 0 || tx >= t.width || ty >= t.height ||
          !t.has_data(tx, ty)) {
        value = std::numeric_limits<float>::quiet_NaN();
        continue;
      }
      value -= static_cast<float>(terrain.model.at(center));
    }
  }
  return input;
}

}  // namespace vg
