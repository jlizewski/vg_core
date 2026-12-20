#include "vg_core/public_frost.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

#include "vg_core/json.hpp"

namespace vg {

namespace {

constexpr double kNearKm = 40.0;
constexpr double kFarKm = 100.0;
constexpr std::size_t kMostStations = 5;

std::string read_text(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("frost: can't read " + path.string());
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string num(double v, int precision) {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::fixed << std::setprecision(precision) << v;
  return s.str();
}

std::optional<double> optional_number(const JsonValue* v) {
  if (v == nullptr || !v->is_number()) return std::nullopt;
  return v->as_number();
}

FrostDays read_days(const JsonValue* group, const std::string& threshold) {
  FrostDays days{};
  const JsonValue* list = group != nullptr && group->is_object() ? group->find(threshold) : nullptr;
  if (list == nullptr || !list->is_array()) return days;
  const auto& a = list->as_array();
  for (std::size_t k = 0; k < days.size() && k < a.size(); ++k) {
    if (a[k].is_number()) days[k] = static_cast<int>(std::lround(a[k].as_number()));
  }
  return days;
}

double distance_km(double lat0, double lon0, double lat1, double lon1) {
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  const double dlat = (lat1 - lat0) * kRad;
  const double dlon = (lon1 - lon0) * kRad;
  const double h = std::sin(dlat / 2) * std::sin(dlat / 2) +
                   std::cos(lat0 * kRad) * std::cos(lat1 * kRad) * std::sin(dlon / 2) *
                       std::sin(dlon / 2);
  return 2.0 * 6371.0 * std::asin(std::min(1.0, std::sqrt(h)));
}

// The median of the values present, if most of the n are.
std::optional<double> median(std::vector<double> values, std::size_t n) {
  if (values.empty() || values.size() * 2 < n + 1) return std::nullopt;
  std::sort(values.begin(), values.end());
  const std::size_t m = values.size() / 2;
  return values.size() % 2 == 1 ? values[m] : (values[m - 1] + values[m]) / 2.0;
}

FrostDays median_days(const std::vector<SiteFrost::Used>& used,
                      const std::map<std::string, FrostDays> FrostStation::*group,
                      const std::string& threshold) {
  FrostDays out{};
  for (std::size_t k = 0; k < out.size(); ++k) {
    std::vector<double> v;
    for (const auto& u : used) {
      const auto& g = u.station.*group;
      const auto it = g.find(threshold);
      if (it != g.end() && it->second[k]) v.push_back(*it->second[k]);
    }
    if (const auto m = median(std::move(v), used.size())) {
      out[k] = static_cast<int>(std::lround(*m));
    }
  }
  return out;
}

void write_days(std::ostream& out, const FrostDays& days) {
  out << "[";
  for (std::size_t k = 0; k < days.size(); ++k) {
    out << (k ? ", " : "") << (days[k] ? std::to_string(*days[k]) : std::string("null"));
  }
  out << "]";
}

void write_group(std::ostream& out, const char* name,
                 const std::map<std::string, FrostDays>& group) {
  out << "  " << json_quote(name) << ": {";
  bool first = true;
  for (const char* t : kFrostThresholds) {
    const auto it = group.find(t);
    if (it == group.end()) continue;
    out << (first ? "\n" : ",\n") << "    " << json_quote(t) << ": ";
    write_days(out, it->second);
    first = false;
  }
  out << "\n  },\n";
}

std::string optional_day(const std::map<std::string, FrostDays>& group, const char* threshold,
                         std::size_t k) {
  const auto it = group.find(threshold);
  if (it == group.end() || !it->second[k]) return "null";
  return std::to_string(*it->second[k]);
}

}  // namespace

std::vector<FrostStation> load_frost_cell(const std::filesystem::path& path) {
  const JsonValue doc = JsonValue::parse(read_text(path));
  const JsonValue* list = doc.is_object() ? doc.find("stations") : nullptr;
  if (list == nullptr || !list->is_array()) {
    throw std::runtime_error("frost: " + path.filename().string() +
                             " isn't a frost-date cell (no stations)");
  }
  std::vector<FrostStation> stations;
  for (const JsonValue& s : list->as_array()) {
    if (!s.is_object()) continue;
    const auto lat = optional_number(s.find("lat"));
    const auto lon = optional_number(s.find("lon"));
    if (!lat || !lon) continue;
    FrostStation st;
    st.id = s.string_or("id", "");
    st.name = s.string_or("name", "");
    st.latitude = *lat;
    st.longitude = *lon;
    st.elevation_m = optional_number(s.find("elev_m"));
    const JsonValue* occurs = s.find("occurs");
    for (const char* t : kFrostThresholds) {
      st.occurs[t] = occurs != nullptr && occurs->is_object() ? optional_number(occurs->find(t))
                                                               : std::nullopt;
      st.last[t] = read_days(s.find("last"), t);
      st.first[t] = read_days(s.find("first"), t);
      st.season[t] = read_days(s.find("season"), t);
    }
    stations.push_back(std::move(st));
  }
  return stations;
}

std::optional<SiteFrost> site_frost(const std::vector<FrostStation>& stations, double latitude,
                                    double longitude) {
  std::vector<SiteFrost::Used> by_distance;
  for (const auto& s : stations) {
    by_distance.push_back({s, distance_km(latitude, longitude, s.latitude, s.longitude)});
  }
  std::sort(by_distance.begin(), by_distance.end(),
            [](const auto& a, const auto& b) { return a.distance_km < b.distance_km; });
  SiteFrost f;
  for (const auto& u : by_distance) {
    if (u.distance_km > kNearKm || f.stations.size() == kMostStations) break;
    f.stations.push_back(u);
  }
  f.within_km = kNearKm;
  if (f.stations.empty()) {
    if (by_distance.empty() || by_distance.front().distance_km > kFarKm) return std::nullopt;
    f.stations.push_back(by_distance.front());
    f.within_km = kFarKm;
  }
  for (const char* t : kFrostThresholds) {
    std::vector<double> occurs;
    for (const auto& u : f.stations) {
      const auto it = u.station.occurs.find(t);
      if (it != u.station.occurs.end() && it->second) occurs.push_back(*it->second);
    }
    f.occurs[t] = median(std::move(occurs), f.stations.size());
    f.last[t] = median_days(f.stations, &FrostStation::last, t);
    f.first[t] = median_days(f.stations, &FrostStation::first, t);
    f.season[t] = median_days(f.stations, &FrostStation::season, t);
  }
  return f;
}

PublicDataset noaa_normals_dataset() {
  PublicDataset d;
  d.role = "frost";
  d.name = "NOAA NCEI U.S. Climate Normals 1991-2020 (annual/seasonal, by station)";
  d.captured = "1991-2020";
  d.licence = "U.S. Government work; no restrictions";
  d.attribution = "Frost dates: NOAA NCEI U.S. Climate Normals 1991-2020";
  return d;
}

void save_site_frost(const std::filesystem::path& dir, const SiteFrost& frost,
                     const PublicDataset& source) {
  std::ofstream out(dir / public_file::kFrost, std::ios::binary);
  // The 32 °F medians (k = 4: 50%) of each station, to show how much they differ.
  constexpr std::size_t kMedian = 4;
  out << "{\n  \"stations\": [\n";
  for (std::size_t i = 0; i < frost.stations.size(); ++i) {
    const auto& u = frost.stations[i];
    out << "    {\"id\": " << json_quote(u.station.id) << ", \"name\": " << json_quote(u.station.name)
        << ", \"distance_km\": " << num(u.distance_km, 1) << ", \"elevation_m\": "
        << (u.station.elevation_m ? num(*u.station.elevation_m, 1) : std::string("null"))
        << ", \"last_32_50\": " << optional_day(u.station.last, "32", kMedian)
        << ", \"first_32_50\": " << optional_day(u.station.first, "32", kMedian) << "}"
        << (i + 1 < frost.stations.size() ? "," : "") << "\n";
  }
  out << "  ],\n  \"within_km\": " << num(frost.within_km, 0) << ",\n  \"thresholds_f\": [";
  for (std::size_t i = 0; i < kFrostThresholds.size(); ++i) {
    out << (i ? ", " : "") << kFrostThresholds[i];
  }
  out << "],\n  \"percents\": [";
  for (std::size_t i = 0; i < kFrostPercents.size(); ++i) {
    out << (i ? ", " : "") << kFrostPercents[i];
  }
  out << "],\n  \"occurs\": {";
  for (std::size_t i = 0; i < kFrostThresholds.size(); ++i) {
    const auto it = frost.occurs.find(kFrostThresholds[i]);
    out << (i ? ", " : "") << json_quote(kFrostThresholds[i]) << ": "
        << (it != frost.occurs.end() && it->second ? num(*it->second, 1) : std::string("null"));
  }
  out << "},\n";
  write_group(out, "last", frost.last);
  write_group(out, "first", frost.first);
  write_group(out, "season", frost.season);
  out << "  \"source\": " << json_quote(source.name) << ", \"years\": "
      << json_quote(source.captured) << ",\n  \"attribution\": " << json_quote(source.attribution)
      << "\n}\n";
}

}  // namespace vg
