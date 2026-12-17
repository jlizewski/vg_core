#pragma once

// Reading the public lidar as the app fetches it: an Entwine Point Tile
// (EPT) dataset, such as USGS 3DEP's on AWS. The app downloads ept.json and
// the LAZ nodes of its octree that cover a site (ept-data/*.laz); vg_core
// reads them from that folder (docs/design/day-zero.md, D3).

#include <filesystem>
#include <string>
#include <vector>

#include "vg_core/public_data.hpp"

namespace vg {

// What a fetched EPT dataset's ept.json says (the parts vg_core uses).
struct EptInfo {
  std::string data_type;                  // "laszip": the only one read.
  std::string horizontal_srs;             // "3857": the only one read (web Mercator).
  std::string vertical_srs;               // As given; may be empty.
  double bounds[6] = {0, 0, 0, 0, 0, 0};  // xmin, ymin, zmin, xmax, ymax, zmax.
  int span = 0;
  unsigned long long points = 0;
};

// Reads dir/ept.json. Throws std::runtime_error if it's missing or isn't
// an EPT vg_core can read.
EptInfo read_ept_info(const std::filesystem::path& dir);

// The lidar returns within half_size meters east-west and north-south of
// (latitude, longitude), from every node in dir/ept-data/*.laz (nodes the
// app fetched; the rest of each node is cropped away). Noise (classes 7 and
// 18) and returns flagged withheld are dropped. Heights are as the dataset
// gives them. Throws std::runtime_error if the dataset can't be read.
std::vector<LidarPoint> read_ept_points(const std::filesystem::path& dir, double latitude,
                                        double longitude, double half_size);

// Web Mercator (EPSG:3857) to WGS84 degrees, and back.
void mercator_to_wgs84(double x, double y, double& latitude, double& longitude);
void wgs84_to_mercator(double latitude, double longitude, double& x, double& y);

}  // namespace vg
