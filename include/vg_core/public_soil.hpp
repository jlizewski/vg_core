#pragma once

// A seeded site's soil (day zero, D3): what USDA's soil survey (SSURGO) maps under the
// site's boundary. The survey maps soils at about 1:12,000 to 1:24,000, in map units of an
// acre or more, so a yard is usually one map unit: the soil the land was mapped as, which a
// built lot may have had graded or filled since (experiment 19).
//
// The app asks USDA NRCS Soil Data Access for the boundary's map units and their
// components, horizons and ratings, and passes the answers to the seed (--soil;
// docs/formats.md, "Soil survey answers"). The seed keeps them as
// layers/public/input/soil_sda.json and writes layers/public/soil.json (save_public_soil).
// vg_core never fetches.

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "vg_core/public_data.hpp"

namespace vg {

namespace public_file {
inline constexpr const char* kSoil = "soil.json";
inline constexpr const char* kInputSoil = "soil_sda.json";
}  // namespace public_file

// A soil horizon (layer) of a component, top down. NaN where the survey has no value.
struct SoilLayer {
  std::string name;  // e.g. "A", "Bt1", "Oi".
  double top_cm = 0.0, bottom_cm = 0.0;
  std::string texture;  // e.g. "Channery silt loam"; "" if none.
  double sand = 0.0, silt = 0.0, clay = 0.0;  // % of the fine earth.
  double organic_matter = 0.0;                // %.
  double ph = 0.0;                            // In water, 1:1.
  double water_capacity = 0.0;                // Available water, cm per cm.
  double ksat = 0.0;                          // Saturated conductivity, µm/s.
  double rock = 0.0;                          // Rock fragments over 3 inches, % by volume.
  // Organic litter (an O horizon), not mineral soil.
  bool organic() const;
};

// One soil of a map unit (a series, or a miscellaneous area such as "Urban land").
struct SoilComponent {
  std::string name;  // e.g. "Gilpin".
  std::string kind;  // e.g. "Series", "Miscellaneous area".
  double percent = 0.0;  // Of the map unit (representative).
  bool major = false;
  std::string drainage;          // e.g. "Well drained".
  std::string hydrologic_group;  // A to D: how fast water soaks in.
  double slope = 0.0;            // %, representative.
  std::string taxonomy;          // e.g. "Fine-loamy, mixed, ... Typic Hapludalfs".
  std::vector<SoilLayer> layers;
};

struct SoilUnit {
  std::string key;     // mukey.
  std::string symbol;  // e.g. "GQF".
  std::string name;    // e.g. "Gilpin-Upshur complex, very steep".
  std::string kind;    // e.g. "Complex", "Consociation".
  double share = 0.0;  // Of the boundary's area, 0-1.
  std::string survey;  // The survey area, e.g. "Allegheny County, Pennsylvania".
  std::string saved;   // When the survey's data was last saved, as SSURGO gives it.
  // The map unit's ratings (muaggatt), NaN or "" where none.
  std::string drainage;
  std::string hydrologic_group;
  double bedrock_cm = 0.0;     // Least depth to bedrock.
  double water_table_cm = 0.0; // Least annual depth to the water table.
  std::string flooding;        // e.g. "None", "Occasional".
  double water_25cm = 0.0;     // Water the top 25 cm hold for plants, cm.
  double water_150cm = 0.0;    // The same to 150 cm.
  std::vector<SoilComponent> components;  // Largest first.
};

// What a gardener most wants from the map unit covering most of the site: across its
// major components, the topsoil's (the first mineral layer's) pH and textures, the pH and
// the most clay in the top 50 cm.
struct SoilSummary {
  std::string unit;  // The map unit's name.
  double share = 0.0;
  double topsoil_ph_low = 0.0, topsoil_ph_high = 0.0;
  double ph_low = 0.0, ph_high = 0.0;  // To 50 cm.
  double clay_max = 0.0;               // % to 50 cm.
  double organic_matter = 0.0;         // The topsoil's, % (the largest component's).
  double topsoil_cm = 0.0;             // The largest component's first mineral layer's depth.
  std::vector<std::string> textures;   // The major components' topsoil textures.
};

struct SiteSoil {
  std::vector<SoilUnit> units;  // Largest share first.
  std::optional<SoilSummary> summary;  // None without units.
};

// Reads the soil survey's answers (docs/formats.md, "Soil survey answers"). Throws
// std::runtime_error if the file isn't them.
SiteSoil read_soil_survey(const std::filesystem::path& path);

// Writes dir/soil.json (docs/formats.md, "soil.json"); source is usda_ssurgo_dataset()
// (public_data.hpp), as the seed was given it.
void save_public_soil(const std::filesystem::path& dir, const SiteSoil& soil,
                      const PublicDataset& source);

}  // namespace vg
