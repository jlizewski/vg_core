#include "vg_core/relocalizer.hpp"

#include <cmath>
#include <utility>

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
                                              const std::optional<HeadingPrior>& compass) {
  RelocalizationTry t;
  t.walked = walked;
  RegistrationPrior prior = site_.gps_prior(reference_, geo, config_.registration);
  if (compass) {
    prior.yaw = compass->yaw;
    prior.yaw_sigma = compass->sigma;
  }
  t.result = register_map(reference_.input, live, config_.registration, prior);
  tries_.push_back(t);
  if (placement_) {
    tries_.back().clear = true;
    return tries_.back();
  }
  if (const auto clear = clear_placement(tries_, config_)) {
    placement_ = clear;
    placed_at_ = walked;
    tries_.back().clear = true;
  }
  return tries_.back();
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
        !beats_rivals ||
        !placements_agree(r.reference_from_map, latest, config.agree_distance, config.agree_yaw_deg)) {
      return std::nullopt;
    }
  }
  return latest;
}

}  // namespace vg
