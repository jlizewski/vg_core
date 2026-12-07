// The C API's plant knowledge: vg::knowledge::Dataset behind a handle.

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "vg_core/config/knowledge.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_knowledge {
  explicit vg_knowledge(vg::knowledge::Dataset d) : dataset(std::move(d)) {}
  vg::knowledge::Dataset dataset;
  // The strings the taxa point at, kept with them.
  std::vector<std::string> common_names, sources;
  std::vector<vg_taxon> taxa;
};

namespace {

vg_range range_of(const vg::knowledge::Range& r) { return {r.low, r.high}; }

vg_range unknown() { return range_of(vg::knowledge::Range{}); }

std::string joined(const std::vector<std::string>& v) {
  std::string out;
  for (const auto& s : v) out += (out.empty() ? "" : "; ") + s;
  return out;
}

int32_t season_of(const std::optional<std::string>& s) {
  if (s == "cool") return VG_SEASON_COOL;
  if (s == "warm") return VG_SEASON_WARM;
  return VG_SEASON_UNKNOWN;
}

int32_t frost_of(const std::optional<std::string>& f) {
  if (f == "hardy") return VG_FROST_HARDY;
  if (f == "semi_hardy") return VG_FROST_SEMI_HARDY;
  if (f == "tender") return VG_FROST_TENDER;
  if (f == "very_tender") return VG_FROST_VERY_TENDER;
  return VG_FROST_UNKNOWN;
}

}  // namespace

vg_status vg_knowledge_open(const char* release_json, vg_knowledge** out) {
  return guard([&] {
    const auto path = vg::c_api::path_of(release_json, "release_json");
    require(out, "out");
    auto* k = new vg_knowledge(vg::knowledge::Dataset::open(path));
    const auto& taxa = k->dataset.taxa();
    k->common_names.reserve(taxa.size());
    k->sources.reserve(taxa.size());
    for (const auto& t : taxa) {
      k->common_names.push_back(joined(t.common_names));
      k->sources.push_back(joined(t.sources()));
    }
    for (std::size_t i = 0; i < taxa.size(); ++i) {
      const auto& t = taxa[i];
      vg_taxon c{};
      c.id = t.id.c_str();
      c.scientific_name = t.scientific_name.c_str();
      c.cultivar_group = t.cultivar_group.c_str();
      c.family = t.family.c_str();
      c.common_name = t.common_names.empty() ? "" : t.common_names.front().c_str();
      c.common_names = k->common_names[i].c_str();
      c.taxonomy_checked = t.taxonomy_checked ? 1 : 0;
      c.season = season_of(t.season);
      c.frost = frost_of(t.frost_class);
      c.light_min_hours = t.light ? range_of(t.light->min_hours) : unknown();
      c.light_ideal_hours = t.light ? range_of(t.light->ideal_hours) : unknown();
      c.light_basis = !t.light                             ? VG_LIGHT_UNKNOWN
                      : t.light->basis == "crop"           ? VG_LIGHT_CROP
                      : t.light->basis == "group"          ? VG_LIGHT_GROUP
                      : t.light->basis == "general_rule"   ? VG_LIGHT_GENERAL_RULE
                                                           : VG_LIGHT_UNKNOWN;
      c.light_note = t.light ? t.light->note.c_str() : "";
      c.days_to_harvest = t.days_to_harvest ? range_of(t.days_to_harvest->days) : unknown();
      c.days_from = !t.days_to_harvest                        ? VG_DAYS_UNSPECIFIED
                    : t.days_to_harvest->from == "transplant" ? VG_DAYS_FROM_TRANSPLANT
                    : t.days_to_harvest->from == "seed"       ? VG_DAYS_FROM_SEED
                                                              : VG_DAYS_UNSPECIFIED;
      c.spacing_in_row = t.spacing ? range_of(t.spacing->in_row) : unknown();
      c.spacing_between_rows = t.spacing ? range_of(t.spacing->between_rows) : unknown();
      c.block_spacing = t.block_spacing ? range_of(*t.block_spacing) : unknown();
      c.sources = k->sources[i].c_str();
      k->taxa.push_back(c);
    }
    *out = k;
  });
}

void vg_knowledge_free(vg_knowledge* knowledge) { delete knowledge; }

const char* vg_knowledge_version(const vg_knowledge* knowledge) {
  return knowledge != nullptr ? knowledge->dataset.version().c_str() : "";
}

vg_status vg_knowledge_taxa(const vg_knowledge* knowledge, const vg_taxon** taxa, size_t* count) {
  return guard([&] {
    require(knowledge, "knowledge");
    require(taxa, "taxa");
    require(count, "count");
    *taxa = knowledge->taxa.data();
    *count = knowledge->taxa.size();
  });
}

vg_status vg_knowledge_get_source(const vg_knowledge* knowledge, const char* id,
                                  vg_knowledge_source* out) {
  return guard([&] {
    require(knowledge, "knowledge");
    require(id, "id");
    require(out, "out");
    const auto* s = knowledge->dataset.source(id);
    if (s == nullptr) throw std::invalid_argument(std::string("knowledge: no source ") + id);
    out->id = s->id.c_str();
    out->kind = s->kind.c_str();
    out->title = s->title.c_str();
    out->publisher = s->publisher.c_str();
    out->url = s->url.c_str();
    out->accessed = s->accessed.c_str();
  });
}
