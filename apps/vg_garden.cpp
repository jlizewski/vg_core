// vg_garden: the garden's places (beds, containers, borders) and their summaries over the site's layers.
//
//   vg_garden place add <site_dir> "x y;x y;..." --name NAME [--kind KIND] [--group G]
//                                                [--height M] [--note TEXT]
//   vg_garden place set <site_dir> <id> [--outline "x y;..."] [--name ...] [--kind ...]
//                                       [--group G|none] [--height M|none] [--note T|none]
//   vg_garden place end <site_dir> <id>
//   vg_garden list <site_dir> [--all]
//   vg_garden summary <site_dir> [<id>]
//
// Places are polygons in the site frame (m), stored in the site's
// garden/edits.csv (vg_core/garden.hpp, docs/design/garden-model.md).
// Kinds: in_ground_bed, raised_bed, container, grow_bag, lawn, border,
// tree_area, other. summary prints a place's sun by month (its spread across
// the place), its class, the sky view, how well the ground under it is
// mapped, a raised bed's rim, the slope and the data's age; for every active
// place it also writes garden/summaries.json.

#include <cmath>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "vg_core/garden.hpp"

namespace {

int usage() {
  std::cerr << "usage: vg_garden place add <site_dir> \"x y;x y;...\" --name NAME [--kind KIND]\n"
               "                 [--group G] [--height M] [--note TEXT]\n"
               "       vg_garden place set <site_dir> <id> [--outline \"x y;...\"] [--name N]\n"
               "                 [--kind K] [--group G|none] [--height M|none] [--note T|none]\n"
               "       vg_garden place end <site_dir> <id>\n"
               "       vg_garden list <site_dir> [--all]\n"
               "       vg_garden summary <site_dir> [<id>]\n";
  return 2;
}

// --flag value pairs after the positional arguments.
std::map<std::string, std::string> options(const std::vector<std::string>& args, std::size_t from) {
  std::map<std::string, std::string> out;
  for (std::size_t i = from; i < args.size(); ++i) {
    if (args[i].rfind("--", 0) != 0) throw std::invalid_argument("unexpected " + args[i]);
    if (args[i] == "--all") {
      out["all"] = "1";
      continue;
    }
    if (i + 1 >= args.size()) throw std::invalid_argument(args[i] + " needs a value");
    out[args[i].substr(2)] = args[i + 1];
    ++i;
  }
  return out;
}

void print_place(const vg::garden::Place& p) {
  std::cout << p.id << "  " << p.name << " (" << p.kind << (p.group.empty() ? "" : ", " + p.group)
            << "), " << std::fixed << std::setprecision(2) << std::abs(vg::garden::area(p.outline))
            << " m^2";
  if (p.height) std::cout << ", " << *p.height << " m high";
  if (!p.active()) std::cout << ", ended " << p.ended;
  if (!p.note.empty()) std::cout << "; " << p.note;
  std::cout << std::defaultfloat << "\n";
}

void print_summary(const vg::garden::Place& p, const vg::garden::PlaceSummary& s) {
  static const char* months[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                 "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  std::cout << p.id << "  " << p.name << ": " << std::fixed << std::setprecision(1) << s.area_m2
            << " m^2\n";
  if (s.sun_year.has_data()) {
    std::cout << "  sun: " << s.sun_year.p50 / 365.0 << " h a day over the year ("
              << s.sun_year.p10 / 365.0 << "-" << s.sun_year.p90 / 365.0
              << " across it), " << s.sun_class << "; " << s.status << " ("
              << std::setprecision(0) << 100.0 * s.sun_year.coverage << "% of it)\n  by month:";
    std::cout << std::setprecision(1);
    for (std::size_t m = 0; m < 12; ++m) {
      std::cout << ' ' << months[m] << ' ' << s.sun_months[m].p50;
    }
    std::cout << " (h on the 15th, median)\n";
    if (s.sky_view.has_data()) {
      std::cout << "  sky view " << std::setprecision(0) << 100.0 * s.sky_view.p50 << "%\n";
    }
    if (!s.sun_assumes.empty()) std::cout << "  assumes: " << s.sun_assumes << "\n";
  } else {
    std::cout << "  sun: no sun layer over it (vg site sun)\n";
  }
  std::cout << std::setprecision(0) << "  ground: measured " << 100.0 * s.ground[1]
            << "%, filled " << 100.0 * s.ground[2] << "%, covered " << 100.0 * s.ground[3]
            << "%, unknown " << 100.0 * s.ground[4] << "%, unmapped " << 100.0 * s.ground[0]
            << "%\n";
  std::cout << std::setprecision(2);
  if (s.raised_m) std::cout << "  raised " << *s.raised_m << " m over the ground around it\n";
  std::cout << std::setprecision(1) << "  slope " << s.slope_deg << " deg";
  if (std::isfinite(s.downhill_compass_deg)) {
    std::cout << ", down toward " << std::setprecision(0) << s.downhill_compass_deg
              << " deg (from north)";
  }
  std::cout << "\n";
  if (!s.newest.empty()) {
    std::cout << "  mapped " << (s.oldest == s.newest ? s.newest : s.oldest + " to " + s.newest)
              << "\n";
  }
  std::cout << std::defaultfloat;
}

}  // namespace

int main(int argc, char** argv) {
  const std::vector<std::string> args(argv + 1, argv + argc);
  try {
    if (args.size() >= 4 && args[0] == "place" && args[1] == "add") {
      auto garden = vg::garden::Garden::open(args[2]);
      const auto opt = options(args, 4);
      vg::garden::Place p;
      p.outline = vg::garden::parse_polygon(args[3]);
      p.name = opt.count("name") ? opt.at("name") : "";
      if (p.name.empty()) throw std::invalid_argument("a place needs --name");
      if (opt.count("kind")) p.kind = opt.at("kind");
      if (opt.count("group")) p.group = opt.at("group");
      if (opt.count("height")) p.height = std::stod(opt.at("height"));
      if (opt.count("note")) p.note = opt.at("note");
      const std::string id = garden.add_place(p);
      print_place(*garden.find(id));
      return 0;
    }
    if (args.size() >= 4 && args[0] == "place" && args[1] == "set") {
      auto garden = vg::garden::Garden::open(args[2]);
      const auto opt = options(args, 4);
      vg::garden::PlaceChange c;
      if (opt.count("outline")) c.outline = vg::garden::parse_polygon(opt.at("outline"));
      if (opt.count("name")) c.name = opt.at("name");
      if (opt.count("kind")) c.kind = opt.at("kind");
      if (opt.count("group")) c.group = opt.at("group") == "none" ? "" : opt.at("group");
      if (opt.count("note")) c.note = opt.at("note") == "none" ? "" : opt.at("note");
      if (opt.count("height")) {
        c.height = opt.at("height") == "none" ? std::optional<double>()
                                              : std::optional<double>(std::stod(opt.at("height")));
      }
      garden.set_place(args[3], c);
      print_place(*garden.find(args[3]));
      return 0;
    }
    if (args.size() == 4 && args[0] == "place" && args[1] == "end") {
      auto garden = vg::garden::Garden::open(args[2]);
      garden.end_place(args[3]);
      print_place(*garden.find(args[3]));
      return 0;
    }
    if (args.size() >= 2 && args[0] == "list") {
      const auto garden = vg::garden::Garden::open(args[1]);
      const bool all = options(args, 2).count("all") > 0;
      std::size_t n = 0;
      for (const auto& p : garden.places()) {
        if (!all && !p.active()) continue;
        print_place(p);
        ++n;
      }
      if (n == 0) std::cout << "no places yet: vg garden place add\n";
      return 0;
    }
    if ((args.size() == 2 || args.size() == 3) && args[0] == "summary") {
      const auto garden = vg::garden::Garden::open(args[1]);
      const auto summaries = vg::garden::write_summaries(garden);
      for (const auto& s : summaries) {
        if (args.size() == 3 && s.place != args[2]) continue;
        print_summary(*garden.find(s.place), s);
      }
      if (args.size() == 3 && garden.find(args[2]) == nullptr) {
        std::cerr << "vg_garden: no place " << args[2] << "\n";
        return 2;
      }
      std::cout << summaries.size() << " places -> garden/summaries.json\n";
      return 0;
    }
    return usage();
  } catch (const std::invalid_argument& e) {
    std::cerr << "vg_garden: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "vg_garden: " << e.what() << "\n";
    return 1;
  }
}
