#include "vg_core/ept.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <lazperf/readers.hpp>
#include <sstream>
#include <stdexcept>

#include "vg_core/geo_reference.hpp"
#include "vg_core/json.hpp"

namespace vg {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEarthRadius = 6378137.0;  // EPSG:3857's sphere.
constexpr std::uint8_t kLowNoise = 7;
constexpr std::uint8_t kHighNoise = 18;

std::string read_all(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("ept: cannot open " + path.string());
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

// A JSON value given as a string or a number ("3857" or 3857), as text.
std::string text_of(const JsonValue* v) {
  if (!v) return "";
  if (v->is_string()) return v->as_string();
  if (v->is_number()) {
    std::ostringstream s;
    s << static_cast<long long>(v->as_number());
    return s.str();
  }
  return "";
}

std::int32_t int32_at(const char* p) {
  std::int32_t v;
  std::memcpy(&v, p, 4);
  return v;
}

}  // namespace

void mercator_to_wgs84(double x, double y, double& latitude, double& longitude) {
  longitude = x / kEarthRadius * 180.0 / kPi;
  latitude = (2.0 * std::atan(std::exp(y / kEarthRadius)) - kPi / 2.0) * 180.0 / kPi;
}

void wgs84_to_mercator(double latitude, double longitude, double& x, double& y) {
  x = kEarthRadius * longitude * kPi / 180.0;
  y = kEarthRadius * std::log(std::tan(kPi / 4.0 + latitude * kPi / 360.0));
}

EptInfo read_ept_info(const std::filesystem::path& dir) {
  const JsonValue doc = JsonValue::parse(read_all(dir / "ept.json"));
  EptInfo info;
  info.data_type = doc.string_or("dataType", "");
  info.span = static_cast<int>(doc.number_or("span", 0));
  info.points = static_cast<unsigned long long>(doc.number_or("points", 0));
  if (const JsonValue* b = doc.find("bounds"); b && b->is_array() && b->as_array().size() == 6) {
    for (std::size_t i = 0; i < 6; ++i) info.bounds[i] = b->as_array()[i].as_number();
  }
  if (const JsonValue* srs = doc.find("srs"); srs && srs->is_object()) {
    info.horizontal_srs = text_of(srs->find("horizontal"));
    info.vertical_srs = text_of(srs->find("vertical"));
  }
  if (info.data_type != "laszip") {
    throw std::runtime_error("ept: " + dir.string() + " stores \"" + info.data_type +
                             "\", not laszip");
  }
  if (info.horizontal_srs != "3857") {
    throw std::runtime_error("ept: " + dir.string() + " is in EPSG:" + info.horizontal_srs +
                             "; only 3857 (web Mercator) is read");
  }
  return info;
}

std::vector<LidarPoint> read_ept_points(const std::filesystem::path& dir, double latitude,
                                        double longitude, double half_size) {
  read_ept_info(dir);
  // A Mercator box a little larger than the site's square (Mercator meters
  // are 1 / cos(latitude) ground meters), then each return checked exactly.
  double cx = 0.0, cy = 0.0;
  wgs84_to_mercator(latitude, longitude, cx, cy);
  const double reach = half_size / std::cos(latitude * kPi / 180.0) * 1.02 + 1.0;

  std::vector<std::filesystem::path> nodes;
  const auto data = dir / "ept-data";
  if (std::filesystem::is_directory(data)) {
    for (const auto& entry : std::filesystem::directory_iterator(data)) {
      if (entry.is_regular_file() && entry.path().extension() == ".laz") {
        nodes.push_back(entry.path());
      }
    }
  }
  if (nodes.empty()) throw std::runtime_error("ept: no nodes in " + data.string());
  std::sort(nodes.begin(), nodes.end());

  std::vector<LidarPoint> points;
  std::vector<char> record;
  for (const auto& node : nodes) {
    std::string bytes = read_all(node);
    try {
      lazperf::reader::mem_file file(bytes.data(), bytes.size());
      const auto& h = file.header();
      const int format = h.point_format_id;
      const bool extended = format >= 6;
      if (format > 10) throw std::runtime_error("point format " + std::to_string(format));
      record.assign(std::max<std::size_t>(h.point_record_length, 32), 0);
      const std::uint64_t count = file.pointCount();
      for (std::uint64_t i = 0; i < count; ++i) {
        file.readPoint(record.data());
        const char* r = record.data();
        const double x = int32_at(r) * h.scale.x + h.offset.x;
        const double y = int32_at(r + 4) * h.scale.y + h.offset.y;
        if (std::abs(x - cx) > reach || std::abs(y - cy) > reach) continue;
        const auto b14 = static_cast<std::uint8_t>(r[14]);
        const auto b15 = static_cast<std::uint8_t>(r[15]);
        LidarPoint p;
        if (extended) {
          p.return_number = b14 & 0x0F;
          p.returns = (b14 >> 4) & 0x0F;
          if (b15 & 0x04) continue;  // Withheld.
          p.classification = static_cast<std::uint8_t>(r[16]);
        } else {
          p.return_number = b14 & 0x07;
          p.returns = (b14 >> 3) & 0x07;
          if (b15 & 0x80) continue;  // Withheld.
          p.classification = b15 & 0x1F;
        }
        if (p.classification == kLowNoise || p.classification == kHighNoise) continue;
        mercator_to_wgs84(x, y, p.latitude, p.longitude);
        const Eigen::Vector3d e =
            enu_offset(p.latitude, p.longitude, 0.0, latitude, longitude, 0.0);
        if (std::abs(e.x()) > half_size || std::abs(e.y()) > half_size) continue;
        p.z = static_cast<float>(int32_at(r + 8) * h.scale.z + h.offset.z);
        points.push_back(p);
      }
    } catch (const std::exception& e) {
      throw std::runtime_error("ept: " + node.string() + ": " + e.what());
    }
  }
  return points;
}

}  // namespace vg
