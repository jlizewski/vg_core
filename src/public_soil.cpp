#include "vg_core/public_soil.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>

#include "vg_core/json.hpp"

namespace vg {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

std::string read_text(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("soil: can't read " + path.string());
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

// One Soil Data Access table ("JSON+COLUMNNAME": the column names, then the rows) as rows
// by column name. Values are text as SDA sends them; null as "".
using Row = std::map<std::string, std::string>;

std::vector<Row> table(const JsonValue& doc, const std::string& name) {
  std::vector<Row> rows;
  const JsonValue* t = doc.find(name);
  if (t == nullptr || t->is_null()) return rows;
  if (!t->is_array()) throw std::runtime_error("soil: \"" + name + "\" isn't a table");
  const auto& all = t->as_array();
  if (all.empty()) return rows;
  std::vector<std::string> columns;
  for (const JsonValue& c : all[0].as_array()) columns.push_back(c.as_string());
  for (std::size_t r = 1; r < all.size(); ++r) {
    const auto& cells = all[r].as_array();
    Row row;
    for (std::size_t c = 0; c < columns.size() && c < cells.size(); ++c) {
      const JsonValue& v = cells[c];
      if (v.is_string()) {
        row[columns[c]] = v.as_string();
      } else if (v.is_number()) {
        std::ostringstream s;
        s.imbue(std::locale::classic());
        s << std::setprecision(17) << v.as_number();
        row[columns[c]] = s.str();
      }
    }
    rows.push_back(std::move(row));
  }
  return rows;
}

std::string text(const Row& row, const std::string& column) {
  const auto it = row.find(column);
  if (it == row.end()) return "";
  // SDA pads some flags ("No ").
  std::string s = it->second;
  while (!s.empty() && s.back() == ' ') s.pop_back();
  return s;
}

double number(const Row& row, const std::string& column) {
  const std::string s = text(row, column);
  if (s.empty()) return kNaN;
  std::istringstream in(s);
  in.imbue(std::locale::classic());
  double v = kNaN;
  in >> v;
  return in.fail() ? kNaN : v;
}

std::string num(double v, int precision) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::fixed << std::setprecision(precision) << v;
  return s.str();
}

std::string str_or_null(const std::string& s) { return s.empty() ? "null" : json_quote(s); }

// The first mineral layer, or nullptr.
const SoilLayer* topsoil(const SoilComponent& c) {
  for (const auto& l : c.layers) {
    if (!l.organic()) return &l;
  }
  return nullptr;
}

}  // namespace

bool SoilLayer::organic() const {
  return (!name.empty() && name[0] == 'O') ||
         (std::isfinite(organic_matter) && organic_matter >= 20.0);
}

SiteSoil read_soil_survey(const std::filesystem::path& path) {
  const JsonValue doc = JsonValue::parse(read_text(path));
  if (!doc.is_object() || doc.find("mapunits") == nullptr) {
    throw std::runtime_error("soil: " + path.filename().string() +
                             " isn't the soil survey's answers (no \"mapunits\")");
  }
  SiteSoil soil;
  // The boundary's area in each map unit (any unit; only the shares are used).
  std::map<std::string, double> area;
  double total = 0.0;
  for (const Row& r : table(doc, "units")) {
    const double a = number(r, "area");
    if (!std::isfinite(a)) continue;
    area[text(r, "mukey")] += a;
    total += a;
  }
  std::map<std::string, Row> ratings;
  for (const Row& r : table(doc, "ratings")) ratings[text(r, "mukey")] = r;
  std::map<std::string, std::vector<SoilLayer>> layers;
  for (const Row& r : table(doc, "horizons")) {
    SoilLayer l;
    l.name = text(r, "hzname");
    l.top_cm = number(r, "hzdept_r");
    l.bottom_cm = number(r, "hzdepb_r");
    l.texture = text(r, "texdesc");
    l.sand = number(r, "sandtotal_r");
    l.silt = number(r, "silttotal_r");
    l.clay = number(r, "claytotal_r");
    l.organic_matter = number(r, "om_r");
    l.ph = number(r, "ph1to1h2o_r");
    l.water_capacity = number(r, "awc_r");
    l.ksat = number(r, "ksat_r");
    l.rock = number(r, "fraggt10_r");
    const double small = number(r, "frag3to10_r");
    if (std::isfinite(small)) l.rock = (std::isfinite(l.rock) ? l.rock : 0.0) + small;
    layers[text(r, "cokey")].push_back(std::move(l));
  }
  for (auto& [key, ls] : layers) {
    std::stable_sort(ls.begin(), ls.end(),
                     [](const SoilLayer& a, const SoilLayer& b) { return a.top_cm < b.top_cm; });
  }
  std::map<std::string, std::vector<SoilComponent>> components;
  for (const Row& r : table(doc, "components")) {
    SoilComponent c;
    c.name = text(r, "compname");
    c.kind = text(r, "compkind");
    c.percent = number(r, "comppct_r");
    c.major = text(r, "majcompflag") == "Yes";
    c.drainage = text(r, "drainagecl");
    c.hydrologic_group = text(r, "hydgrp");
    c.slope = number(r, "slope_r");
    c.taxonomy = text(r, "taxclname");
    c.layers = layers[text(r, "cokey")];
    components[text(r, "mukey")].push_back(std::move(c));
  }
  for (const Row& r : table(doc, "mapunits")) {
    SoilUnit u;
    u.key = text(r, "mukey");
    u.symbol = text(r, "musym");
    u.name = text(r, "muname");
    u.kind = text(r, "mukind");
    u.survey = text(r, "areaname");
    u.saved = text(r, "saverest");
    u.share = total > 0.0 ? area[u.key] / total : kNaN;
    const Row& g = ratings[u.key];
    u.drainage = text(g, "drclassdcd");
    u.hydrologic_group = text(g, "hydgrpdcd");
    u.bedrock_cm = number(g, "brockdepmin");
    u.water_table_cm = number(g, "wtdepannmin");
    u.flooding = text(g, "flodfreqdcd");
    u.water_25cm = number(g, "aws025wta");
    u.water_150cm = number(g, "aws0150wta");
    u.components = components[u.key];
    std::stable_sort(u.components.begin(), u.components.end(),
                     [](const SoilComponent& a, const SoilComponent& b) {
                       return a.percent > b.percent;
                     });
    soil.units.push_back(std::move(u));
  }
  // Largest share first (a unit with no share last).
  std::stable_sort(soil.units.begin(), soil.units.end(), [](const SoilUnit& a, const SoilUnit& b) {
    const double sa = std::isfinite(a.share) ? a.share : -1.0;
    const double sb = std::isfinite(b.share) ? b.share : -1.0;
    return sa > sb;
  });
  if (soil.units.empty()) return soil;

  const SoilUnit& u = soil.units.front();
  SoilSummary s;
  s.unit = u.name;
  s.share = u.share;
  double top_lo = kNaN, top_hi = kNaN, lo = kNaN, hi = kNaN, clay = kNaN;
  auto widen = [](double& low, double& high, double v) {
    if (!std::isfinite(v)) return;
    low = std::isfinite(low) ? std::min(low, v) : v;
    high = std::isfinite(high) ? std::max(high, v) : v;
  };
  bool first = true;
  for (const SoilComponent& c : u.components) {
    if (!c.major) continue;
    if (const SoilLayer* t = topsoil(c)) {
      widen(top_lo, top_hi, t->ph);
      if (!t->texture.empty() &&
          std::find(s.textures.begin(), s.textures.end(), t->texture) == s.textures.end()) {
        s.textures.push_back(t->texture);
      }
      if (first) {
        s.organic_matter = t->organic_matter;
        s.topsoil_cm = t->bottom_cm - t->top_cm;
      }
    } else if (first) {
      s.organic_matter = kNaN;
      s.topsoil_cm = kNaN;
    }
    first = false;
    for (const SoilLayer& l : c.layers) {
      if (l.organic() || !(l.top_cm < 50.0)) continue;
      widen(lo, hi, l.ph);
      if (std::isfinite(l.clay)) clay = std::isfinite(clay) ? std::max(clay, l.clay) : l.clay;
    }
  }
  if (first) {  // No major component.
    s.organic_matter = kNaN;
    s.topsoil_cm = kNaN;
  }
  s.topsoil_ph_low = top_lo;
  s.topsoil_ph_high = top_hi;
  s.ph_low = lo;
  s.ph_high = hi;
  s.clay_max = clay;
  soil.summary = s;
  return soil;
}

PublicDataset usda_ssurgo_dataset() {
  PublicDataset d;
  d.role = "soil";
  d.name = "USDA NRCS Soil Survey Geographic Database (SSURGO)";
  d.licence = "public domain";
  d.attribution = "Soil: USDA Natural Resources Conservation Service, Soil Survey Geographic "
                  "Database (SSURGO)";
  return d;
}

void save_public_soil(const std::filesystem::path& dir, const SiteSoil& soil,
                      const PublicDataset& source) {
  std::ofstream out(dir / public_file::kSoil, std::ios::binary);
  out << "{\n  \"source\": " << json_quote(source.name)
      << ",\n  \"attribution\": " << json_quote(source.attribution) << ",\n  \"summary\": ";
  if (soil.summary) {
    const SoilSummary& s = *soil.summary;
    out << "{\"unit\": " << json_quote(s.unit) << ", \"share\": " << num(s.share, 3)
        << ",\n    \"topsoil_ph\": [" << num(s.topsoil_ph_low, 1) << ", "
        << num(s.topsoil_ph_high, 1) << "], \"ph_to_50cm\": [" << num(s.ph_low, 1) << ", "
        << num(s.ph_high, 1) << "], \"clay_max_to_50cm\": " << num(s.clay_max, 1)
        << ",\n    \"topsoil_organic_matter\": " << num(s.organic_matter, 1)
        << ", \"topsoil_cm\": " << num(s.topsoil_cm, 0) << ", \"textures\": [";
    for (std::size_t i = 0; i < s.textures.size(); ++i) {
      out << (i ? ", " : "") << json_quote(s.textures[i]);
    }
    out << "]}";
  } else {
    out << "null";
  }
  out << ",\n  \"units\": [";
  for (std::size_t i = 0; i < soil.units.size(); ++i) {
    const SoilUnit& u = soil.units[i];
    out << (i ? "," : "") << "\n    {\"key\": " << json_quote(u.key)
        << ", \"symbol\": " << json_quote(u.symbol) << ", \"name\": " << json_quote(u.name)
        << ", \"kind\": " << str_or_null(u.kind) << ", \"share\": " << num(u.share, 3)
        << ",\n     \"survey\": " << str_or_null(u.survey) << ", \"saved\": " << str_or_null(u.saved)
        << ",\n     \"drainage\": " << str_or_null(u.drainage)
        << ", \"hydrologic_group\": " << str_or_null(u.hydrologic_group)
        << ", \"bedrock_cm\": " << num(u.bedrock_cm, 0)
        << ", \"water_table_cm\": " << num(u.water_table_cm, 0)
        << ", \"flooding\": " << str_or_null(u.flooding)
        << ", \"water_25cm\": " << num(u.water_25cm, 2)
        << ", \"water_150cm\": " << num(u.water_150cm, 2) << ",\n     \"components\": [";
    for (std::size_t k = 0; k < u.components.size(); ++k) {
      const SoilComponent& c = u.components[k];
      out << (k ? "," : "") << "\n      {\"name\": " << json_quote(c.name)
          << ", \"kind\": " << str_or_null(c.kind) << ", \"percent\": " << num(c.percent, 0)
          << ", \"major\": " << (c.major ? "true" : "false")
          << ", \"drainage\": " << str_or_null(c.drainage)
          << ", \"hydrologic_group\": " << str_or_null(c.hydrologic_group)
          << ", \"slope\": " << num(c.slope, 0) << ",\n       \"taxonomy\": "
          << str_or_null(c.taxonomy) << ", \"layers\": [";
      for (std::size_t h = 0; h < c.layers.size(); ++h) {
        const SoilLayer& l = c.layers[h];
        out << (h ? "," : "") << "\n        {\"name\": " << json_quote(l.name)
            << ", \"top_cm\": " << num(l.top_cm, 0) << ", \"bottom_cm\": " << num(l.bottom_cm, 0)
            << ", \"texture\": " << str_or_null(l.texture) << ", \"sand\": " << num(l.sand, 1)
            << ", \"silt\": " << num(l.silt, 1) << ", \"clay\": " << num(l.clay, 1)
            << ", \"organic_matter\": " << num(l.organic_matter, 2) << ", \"ph\": " << num(l.ph, 1)
            << ", \"water_capacity\": " << num(l.water_capacity, 2)
            << ", \"ksat\": " << num(l.ksat, 2) << ", \"rock\": " << num(l.rock, 0) << "}";
      }
      out << "]}";
    }
    out << "]}";
  }
  out << "\n  ]\n}\n";
}

}  // namespace vg
