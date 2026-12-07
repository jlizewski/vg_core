// The C API's garden: vg::garden::Garden behind a handle.

#include <cmath>
#include <cstring>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "vg_core/garden.hpp"

using vg::c_api::guard;
using vg::c_api::require;

struct vg_garden {
  explicit vg_garden(vg::garden::Garden g) : garden(std::move(g)) {}
  vg::garden::Garden garden;
  // What vg_garden_places hands out, kept until the next call.
  std::vector<vg::garden::Place> places;
  std::vector<std::vector<double>> outlines;
  std::vector<vg_garden_place> out;
};

namespace {

vg::garden::Polygon polygon_of(const double* xy, std::size_t points) {
  if (points > 0) require(xy, "outline");
  vg::garden::Polygon p;
  for (std::size_t i = 0; i < points; ++i) p.emplace_back(xy[2 * i], xy[2 * i + 1]);
  return p;
}

void copy(const std::string& s, char* to, std::size_t size) {
  if (size == 0) return;
  const std::size_t n = std::min(s.size(), size - 1);
  std::memcpy(to, s.data(), n);
  to[n] = '\0';
}

vg_garden_stats stats_of(const vg::garden::Summary& s) {
  vg_garden_stats out{};
  if (!s.has_data()) return out;
  out.mean = s.mean;
  out.min = s.min;
  out.max = s.max;
  out.p10 = s.p10;
  out.p50 = s.p50;
  out.p90 = s.p90;
  out.coverage = s.coverage;
  return out;
}

}  // namespace

vg_status vg_garden_open(const char* site_dir, vg_garden** out) {
  return guard([&] {
    const auto site = vg::c_api::path_of(site_dir, "site_dir");
    require(out, "out");
    *out = new vg_garden(vg::garden::Garden::open(site));
  });
}

void vg_garden_free(vg_garden* garden) { delete garden; }

vg_status vg_garden_places(vg_garden* garden, int32_t include_ended,
                           const vg_garden_place** places, size_t* count) {
  return guard([&] {
    require(garden, "garden");
    require(places, "places");
    require(count, "count");
    garden->places.clear();
    for (const auto& p : garden->garden.places()) {
      if (include_ended != 0 || p.active()) garden->places.push_back(p);
    }
    garden->outlines.assign(garden->places.size(), {});
    garden->out.assign(garden->places.size(), vg_garden_place{});
    for (std::size_t i = 0; i < garden->places.size(); ++i) {
      const auto& p = garden->places[i];
      auto& xy = garden->outlines[i];
      for (const auto& v : p.outline) {
        xy.push_back(v.x());
        xy.push_back(v.y());
      }
      vg_garden_place& o = garden->out[i];
      o.id = p.id.c_str();
      o.name = p.name.c_str();
      o.kind = p.kind.c_str();
      o.group = p.group.c_str();
      o.outline = xy.data();
      o.outline_points = p.outline.size();
      o.has_height = p.height ? 1 : 0;
      o.height = p.height.value_or(0.0);
      o.note = p.note.c_str();
      o.created = p.created.c_str();
      o.ended = p.ended.c_str();
    }
    *places = garden->out.data();
    *count = garden->out.size();
  });
}

vg_status vg_garden_add_place(vg_garden* garden, const vg_garden_place* place, char* id,
                              size_t id_size) {
  return guard([&] {
    require(garden, "garden");
    require(place, "place");
    vg::garden::Place p;
    p.name = vg::c_api::text(place->name);
    p.kind = place->kind != nullptr && *place->kind != '\0' ? place->kind : "in_ground_bed";
    p.group = vg::c_api::text(place->group);
    p.outline = polygon_of(place->outline, place->outline_points);
    if (place->has_height != 0) p.height = place->height;
    p.note = vg::c_api::text(place->note);
    const std::string made = garden->garden.add_place(p);
    if (id != nullptr) copy(made, id, id_size);
  });
}

vg_status vg_garden_set_place(vg_garden* garden, const char* id, const vg_garden_change* change) {
  return guard([&] {
    require(garden, "garden");
    require(id, "id");
    require(change, "change");
    vg::garden::PlaceChange c;
    if (change->name != nullptr) c.name = std::string(change->name);
    if (change->kind != nullptr) c.kind = std::string(change->kind);
    if (change->group != nullptr) c.group = std::string(change->group);
    if (change->note != nullptr) c.note = std::string(change->note);
    if (change->outline_points > 0) {
      c.outline = polygon_of(change->outline, change->outline_points);
    }
    switch (change->height_change) {
      case VG_GARDEN_HEIGHT_KEEP:
        break;
      case VG_GARDEN_HEIGHT_SET:
        c.height = std::optional<double>(change->height);
        break;
      case VG_GARDEN_HEIGHT_CLEAR:
        c.height = std::optional<double>();
        break;
      default:
        throw std::invalid_argument("height_change: not a VG_GARDEN_HEIGHT_* value");
    }
    garden->garden.set_place(id, c);
  });
}

vg_status vg_garden_end_place(vg_garden* garden, const char* id) {
  return guard([&] {
    require(garden, "garden");
    require(id, "id");
    garden->garden.end_place(id);
  });
}

vg_status vg_garden_summarize(vg_garden* garden, const char* id, vg_garden_summary* out) {
  return guard([&] {
    require(garden, "garden");
    require(id, "id");
    require(out, "out");
    const vg::garden::Place* p = garden->garden.find(id);
    if (p == nullptr) throw std::invalid_argument(std::string("garden: no place ") + id);
    const vg::garden::PlaceSummary s = vg::garden::summarize_place(garden->garden.site_dir(), *p);
    vg_garden_summary r{};
    r.area_m2 = s.area_m2;
    r.status = s.status == "mapped"          ? VG_GARDEN_MAPPED
               : s.status == "partly_mapped" ? VG_GARDEN_PARTLY_MAPPED
                                             : VG_GARDEN_UNMAPPED;
    r.sun_class = s.sun_class == "full_sun"   ? VG_SUN_FULL
                  : s.sun_class == "part_sun" ? VG_SUN_PART
                  : s.sun_class == "shade"    ? VG_SUN_SHADE
                                              : VG_SUN_UNKNOWN;
    for (std::size_t m = 0; m < 12; ++m) r.sun_months[m] = stats_of(s.sun_months[m]);
    r.sun_year = stats_of(s.sun_year);
    r.sky_view = stats_of(s.sky_view);
    for (std::size_t k = 0; k < 5; ++k) r.ground[k] = s.ground[k];
    r.has_raised = s.raised_m ? 1 : 0;
    r.raised_m = s.raised_m.value_or(0.0);
    r.slope_deg = s.slope_deg;
    r.downhill_compass_deg = s.downhill_compass_deg;
    copy(s.newest, r.newest, sizeof(r.newest));
    copy(s.oldest, r.oldest, sizeof(r.oldest));
    copy(s.sun_assumes, r.sun_assumes, sizeof(r.sun_assumes));
    *out = r;
  });
}
