#include "vg_core/config/knowledge.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace vg::knowledge {
namespace {

std::string text_of(const YAML::Node& n) {
  return n && n.IsScalar() ? n.as<std::string>() : std::string();
}

Range range_of(const YAML::Node& n) {
  Range r;
  if (!n) return r;
  if (n.IsScalar()) {
    r.low = r.high = n.as<double>();
  } else if (n.IsSequence() && n.size() == 2) {
    r.low = n[0].as<double>();
    r.high = n[1].as<double>();
  } else {
    throw std::runtime_error("knowledge: a range is a number or [low, high]");
  }
  return r;
}

Cited cited_of(const YAML::Node& n) {
  Cited c;
  if (n["sources"]) {
    for (const auto& s : n["sources"]) c.sources.push_back(s.as<std::string>());
  }
  c.note = text_of(n["note"]);
  return c;
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

Taxon taxon_of(const YAML::Node& n) {
  Taxon t;
  t.id = text_of(n["id"]);
  if (t.id.empty()) throw std::runtime_error("knowledge: a taxon without an id");
  t.scientific_name = text_of(n["scientific_name"]);
  t.cultivar_group = text_of(n["cultivar_group"]);
  if (const auto names = n["common_names"]["en-US"]) {
    for (const auto& name : names) t.common_names.push_back(name.as<std::string>());
  }
  t.family = text_of(n["family"]);
  t.taxonomy_checked = n["taxonomy_checked"] && n["taxonomy_checked"].as<bool>();
  if (const auto s = n["season"]) {
    t.season = text_of(s["value"]);
    t.season_cited = cited_of(s);
  }
  if (const auto f = n["frost"]) {
    t.frost_class = text_of(f["class"]);
    t.frost_cited = cited_of(f);
  }
  if (const auto l = n["light"]) {
    Light light;
    static_cast<Cited&>(light) = cited_of(l);
    light.min_hours = range_of(l["min_hours"]);
    light.ideal_hours = range_of(l["ideal_hours"]);
    light.basis = text_of(l["basis"]);
    t.light = light;
  }
  if (const auto d = n["days_to_harvest"]) {
    DaysToHarvest days;
    static_cast<Cited&>(days) = cited_of(d);
    days.days = range_of(d["days"]);
    days.from = text_of(d["from"]);
    t.days_to_harvest = days;
  }
  if (const auto s = n["spacing_m"]) {
    Spacing spacing;
    static_cast<Cited&>(spacing) = cited_of(s);
    spacing.in_row = range_of(s["in_row"]);
    spacing.between_rows = range_of(s["between_rows"]);
    t.spacing = spacing;
  }
  if (const auto b = n["block_spacing_m"]) {
    t.block_spacing = range_of(b["value"]);
    t.block_spacing_cited = cited_of(b);
  }
  return t;
}

}  // namespace

std::vector<std::string> Taxon::sources() const {
  std::vector<std::string> out;
  const auto add = [&](const std::vector<std::string>& s) {
    for (const auto& id : s) {
      if (std::find(out.begin(), out.end(), id) == out.end()) out.push_back(id);
    }
  };
  if (season_cited) add(season_cited->sources);
  if (frost_cited) add(frost_cited->sources);
  if (light) add(light->sources);
  if (days_to_harvest) add(days_to_harvest->sources);
  if (spacing) add(spacing->sources);
  if (block_spacing_cited) add(block_spacing_cited->sources);
  return out;
}

Dataset Dataset::open(const std::filesystem::path& json) {
  std::ifstream in(json, std::ios::binary);
  if (!in) throw std::runtime_error("knowledge: cannot open " + json.string());
  std::stringstream text;
  text << in.rdbuf();
  YAML::Node root;
  try {
    root = YAML::Load(text.str());
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("knowledge: " + json.string() + " doesn't parse: " + e.what());
  }
  const auto meta = root["meta"];
  if (!meta || text_of(meta["dataset"]) != "vg_data") {
    throw std::runtime_error("knowledge: " + json.string() + " isn't a vg_data release");
  }
  Dataset d;
  d.version_ = text_of(meta["dataset_version"]);
  d.schema_version_ = meta["schema_version"] ? meta["schema_version"].as<int>() : 0;
  if (d.schema_version_ != kSchemaVersion) {
    throw std::runtime_error("knowledge: " + json.string() + " has schema version " +
                             std::to_string(d.schema_version_) + "; this reader knows " +
                             std::to_string(kSchemaVersion));
  }
  try {
    for (const auto& s : root["sources"]) {
      d.sources_.push_back({text_of(s["id"]), text_of(s["kind"]), text_of(s["title"]),
                            text_of(s["publisher"]), text_of(s["url"]), text_of(s["accessed"])});
    }
    for (const auto& t : root["taxa"]) d.taxa_.push_back(taxon_of(t));
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("knowledge: a bad record in " + json.string() + ": " + e.what());
  }
  std::sort(d.taxa_.begin(), d.taxa_.end(),
            [](const Taxon& a, const Taxon& b) { return a.id < b.id; });
  return d;
}

const Taxon* Dataset::taxon(const std::string& id) const {
  const auto it = std::lower_bound(taxa_.begin(), taxa_.end(), id,
                                   [](const Taxon& t, const std::string& k) { return t.id < k; });
  return it != taxa_.end() && it->id == id ? &*it : nullptr;
}

const Source* Dataset::source(const std::string& id) const {
  for (const auto& s : sources_) {
    if (s.id == id) return &s;
  }
  return nullptr;
}

std::vector<const Taxon*> Dataset::find(const std::string& text) const {
  const std::string q = lower(text);
  std::vector<std::pair<int, const Taxon*>> hits;
  for (const auto& t : taxa_) {
    int best = -1;  // 0: a name starts with it; 1: contains it.
    std::vector<std::string> names = t.common_names;
    names.push_back(t.scientific_name);
    for (const auto& name : names) {
      const auto at = lower(name).find(q);
      if (at == std::string::npos) continue;
      const int rank = at == 0 ? 0 : 1;
      best = best < 0 ? rank : std::min(best, rank);
    }
    if (best >= 0) hits.emplace_back(best, &t);
  }
  std::stable_sort(hits.begin(), hits.end(),
                   [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<const Taxon*> out;
  for (const auto& [rank, t] : hits) out.push_back(t);
  return out;
}

}  // namespace vg::knowledge
