#pragma once

// Plant knowledge: a vg_data release (docs/design/plant-data.md), read.
//
// vg_data is a separate repository of what plants need, every fact cited; a
// release is one JSON file (meta, sources, taxa). This reads it into typed
// records for the garden (a planting's light check) and the apps (choosing
// a plant). It lives with the settings code because both read their files
// with yaml-cpp, which reads JSON too.

#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace vg::knowledge {

// The vg_data schema version this reader knows.
inline constexpr int kSchemaVersion = 1;

// A value, or a range where sources or plants vary (low == high for one
// value); NaN when not known.
struct Range {
  double low = std::numeric_limits<double>::quiet_NaN();
  double high = std::numeric_limits<double>::quiet_NaN();
  bool known() const { return low == low; }  // Not NaN.
};

// What every fact carries: the sources it cites, and a note.
struct Cited {
  std::vector<std::string> sources;
  std::string note;
};

struct Light : Cited {
  Range min_hours;    // Direct sun a day it needs.
  Range ideal_hours;
  std::string basis;  // "crop", "group" or "general_rule".
};

struct DaysToHarvest : Cited {
  Range days;
  std::string from;  // "transplant", "seed" or "unspecified".
};

struct Spacing : Cited {
  Range in_row, between_rows;  // m.
};

struct Taxon {
  std::string id;
  std::string scientific_name;
  std::string cultivar_group;  // Empty for a species.
  std::vector<std::string> common_names;  // en-US, the first the usual one.
  std::string family;
  bool taxonomy_checked = false;
  // Each fact is empty where no source gives it.
  std::optional<std::string> season;       // "cool" or "warm".
  std::optional<Cited> season_cited;
  std::optional<std::string> frost_class;  // "hardy", "semi_hardy", "tender", "very_tender".
  std::optional<Cited> frost_cited;
  std::optional<Light> light;
  std::optional<DaysToHarvest> days_to_harvest;
  std::optional<Spacing> spacing;
  std::optional<Range> block_spacing;  // m, equal-distance in a bed.
  std::optional<Cited> block_spacing_cited;

  // Every source any of its facts cites, once each, in order.
  std::vector<std::string> sources() const;
};

struct Source {
  std::string id, kind, title, publisher, url, accessed;
};

class Dataset {
 public:
  // Reads a release. Throws std::runtime_error if it can't be read, isn't a
  // vg_data release, or has a schema version this reader doesn't know.
  static Dataset open(const std::filesystem::path& json);

  const std::string& version() const { return version_; }
  int schema_version() const { return schema_version_; }
  const std::vector<Taxon>& taxa() const { return taxa_; }  // By id.
  const Taxon* taxon(const std::string& id) const;
  const Source* source(const std::string& id) const;
  // Taxa whose common or scientific name contains text (any case), the
  // ones it starts first.
  std::vector<const Taxon*> find(const std::string& text) const;

 private:
  std::string version_;
  int schema_version_ = 0;
  std::vector<Taxon> taxa_;
  std::vector<Source> sources_;
};

}  // namespace vg::knowledge
