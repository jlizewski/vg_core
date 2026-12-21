# File formats

Every file vg_core reads or writes, apart from recordings, which have their
own spec in [capture-format.md](capture-format.md).

Coordinates in all of these are the map's (or site's) local frame in meters,
z up. `manifest.json`'s `geo_reference` places a package on the Earth.

## Map package

One walk's directory. Written by `vg replay` (the build) and `vg map` (the
stages). Code: [map_package.hpp](../include/vg_core/map_package.hpp).

| File | Format | Units | Written by | Contents |
| --- | --- | --- | --- | --- |
| `map.vgm` | binary | – | build | The 3D map: TSDF volume and metadata |
| `trajectory.csv` | CSV | s, m | build | Camera path: `t, x, y, z` |
| `sky.vgs` | binary | – | build (labeled) | Sky evidence per coarse cell |
| `voxels.ply` | PLY | m | voxels | Occupied voxels as cubes |
| `labels.ply` | PLY | m | voxels (labeled) | Same, colored by class |
| `surface.asc` | ASCII grid | m | surface | Highest surface per cell |
| `ground.asc` | ASCII grid | m | ground | Bare ground per cell, patched |
| `ground_patched.asc` | ASCII grid | 0/1 | ground | 1 where patched rather than seen |
| `ground_state.asc` | ASCII grid | state | ground | What's known of the ground: 1 measured, 2 under an object (patched), 3 small hole (patched), 4 hole too large to patch; no data where not seen |
| `ground_weight.asc` | ASCII grid | weight | ground | Fused weight of the measured ground: how much it was seen |
| `ground_object.asc` | ASCII grid | id | ground | The `objects.csv` id of the largest object over the cell |
| `objects.ply` | PLY | m | ground | Everything on or over the ground |
| `objects.csv` | CSV | m, m² | ground | Each object: `id, voxels, grounded, class, class_share, bottom_above_ground_m, top_above_ground_m`, bounds `min_x … max_z`, `footprint_m2` |
| `terrain.asc` | ASCII grid | m | terrain | Smooth contour of the land |
| `features.asc` | ASCII grid | m | terrain | Surface above the terrain |
| `canopy.asc` | ASCII grid | m | sky | Lowest canopy over the terrain |
| `canopy_top.asc` | ASCII grid | m | sky | Highest canopy (upper bound) |
| `canopy.ply` | PLY | m | sky | Canopy cells as cubes |
| `sun_hours.asc` | ASCII grid | h | sun | Hours of direct sun over the period |
| `sun_energy.asc` | ASCII grid | kWh/m² | sun | Clear-sky direct energy |
| `semantic.asc` | ASCII grid | class | semantic | Class seen from above |
| `layers.asc` | ASCII grid | m | layers | Gap to a second surface (diagnostic) |
| `config.yaml` | YAML | – | build, stages | The settings the package was made with |
| `manifest.json` | JSON | – | build, stages | What's here and how it was made |
| `*.png` | PNG | – | `vg preview` | Previews of the grids |

### ASCII grids (`.asc`)

ESRI ASCII grids: plain text, a six-line header (`ncols`, `nrows`,
`xllcorner`, `yllcorner`, `cellsize`, `NODATA_value`), then one value per
cell, **top row first**. In memory (`HeightMap`) rows run bottom up (row =
y), so the reader and writer flip them. QGIS and GDAL open them directly;
`vg heatmap` and `vg preview` render them as PNG. Code:
[height_map_io.hpp](../include/vg_core/height_map_io.hpp).

Plain text is bulky but readable anywhere and easy to check by eye. If size
becomes a problem on the phone, a binary grid with the same header is the
natural replacement.

### `map.vgm`

Binary, little-endian. Magic `VGMAP\0\0\0` and a format version (3 added
label votes; older versions still load), then the `TsdfConfig`,
the `MapMetadata` (session name, cell size, geo-reference, frames
integrated), then every allocated block (index, then 512 tsdf/weight pairs)
in sorted block order, so the same map always gives the same bytes. Label
votes follow when the map has them. Code:
[volume_io.hpp](../include/vg_core/volume_io.hpp).

### `sky.vgs`

Binary: magic, cell size, frame count, cell count, then per cell its index
(three `int32`) and its `clear` and `blocked` counts (`uint32`). Code:
[sky.hpp](../include/vg_core/sky.hpp).

### `manifest.json`

```json
{
  "format": "vg-map-package",
  "format_version": 1,
  "vg_core_version": "…",
  "session": "garden-20261109-101500.vgcap.mcap",
  "voxel_size_m": 0.0762,
  "cell_size_m": 0.1524,
  "frames_integrated": 4210,
  "coordinates": "local map frame in meters, z up; geo_reference places it",
  "geo_reference": {"latitude": …, "longitude": …, "altitude_m": …,
                    "x_axis_bearing_deg": …, "bearing_sigma_deg": …},
  "stages": {"build": {…settings…}, "ground": {…}, …},
  "files": [{"name": "ground.asc", "units": "m", "description": "…"}, …]
}
```

`stages` records the settings each stage last ran with and what it found
(e.g. the terrain's solved phone height), so every map can be traced to how
it was made. `geo_reference` is `null` without GPS.

## Site

A directory of many walks. Code: [site.hpp](../include/vg_core/site.hpp).
See [pipeline/sites.md](pipeline/sites.md).

### `site.csv`

A header row, then one row per visit, oldest first:

| Column | Meaning |
| --- | --- |
| package | Package directory, relative to the site when inside it |
| recorded | `YYYYMMDD-HHMMSS` from the recording's name, or empty |
| yaw_deg, x, y, z | Transform into the site frame (yaw in degrees, shifts in m) |
| used_gps, peak, rival_ratio, overlap, inliers_10cm, inliers_30cm, median_distance | The fit when added; empty for the first visit |

### `current/`

The same grids as a package, in the site frame, plus `visit.asc` (visit
number per cell, 1 = first) and `changes.asc` (surface change in m). With a
ground layer, `ground.asc` is the layer's and `ground_state.asc` its state
per cell (as `layers/ground/state.asc`). `model.glb` is the site in 3D
(`Site::model()`): parts `ground`, `objects`, `canopy`, `boundary` with a
ground layer, else `surface`, `canopy`.

### `layers/ground/`

The ground layer ([ground_layer.hpp](../include/vg_core/ground_layer.hpp)),
written by `vg site ground`. Grids are on one site grid at the first walk's
cell size.

| File | Format | Contents |
| --- | --- | --- |
| `ground.asc` | ASCII grid, m | Ground height; no data where outside or unknown |
| `state.asc` | ASCII grid | 1 measured, 2 filled, 3 covered, 4 unknown; no data outside |
| `provenance.asc` | ASCII grid | 1 measured, 2 inferred, 3 edited, 4 confirmed; no data where none |
| `observations.asc` | ASCII grid | How many walks measured the cell |
| `source.asc` | ASCII grid | The `evidence.csv` id counting most toward the height |
| `spread.asc` | ASCII grid, m | How far the farthest walk is from the height: where walks disagree |
| `evidence.csv` | CSV | The walks used: `id, package, recorded, yaw_deg, x, y, z`, and how each walk's ground was aligned: `align_cells` (shared with the walks before it), `align_offset_m` at `align_center_x/y`, `align_slope_x/y` (rise per m), `align_before_m` and `align_after_m` (median distance to the walks before it) |
| `edits.csv` | CSV | The user's edits: `id, time, kind, polygon, note`; kind `ground` or `not_ground`, polygon `x y;x y;...` in the site frame (m), time ISO 8601 UTC, the note is the rest of the line. Read, never rewritten (`vg site edit` appends) |
| `edit_reviews.csv` | CSV | Per edit: `id, kind, cells, disagreeing_cells, walks` (`;`-separated): walks recorded after the edit that disagree with it |
| `layer.json` | JSON | How it was made: combine rule, alignment and classification settings, cell size, walks, edits applied, cells per state |

### `layers/boundary/`

The site's boundary ([boundary.hpp](../include/vg_core/boundary.hpp)),
written by `vg site ground` when the site has boundary walks.

| File | Format | Contents |
| --- | --- | --- |
| `boundary.csv` | CSV | The site's boundary, counter-clockwise: `x, y` (site frame, m), `edge` (`structure`, `ground_end`, `assumed` or `edited`), `push_m` (how far out from the walk) |
| `walk-<walk>.csv` | CSV | Each boundary walk's own outline, the same way |
| `edits.csv` | CSV | The user's boundary lines, in `layers/ground/edits.csv`'s format with kind `boundary` (2 or more points) |
| `walks.csv` | CSV | Each boundary walk: `closed`, `loop_m`, `gap_m` and `overlap_offset_m` (drift round the loop), `drift_per_100m`, `vertices`, `area_m2`, `perimeter_m`, vertices by edge, whether it's the `site`'s, and its agreement with the site's (`median_apart_m`, `p90_apart_m`, `overlap`) |

### `layers/features/`

Feature elements ([features.hpp](../include/vg_core/features.hpp)), written by
`vg site ground`.

| File | Format | Contents |
| --- | --- | --- |
| `elements.csv` | CSV | Every element: `id` (e.g. `post-3`), `kind` (`post`, `line`, `block`), `class`, footprint box `center_x, center_y, length_m, width_m, axis_deg`, `height_m` over the ground, `seen` and `missed` (walks), `first_seen`, `last_seen`, `status` (`current` or `retired`), `spread_m` (farthest sighting) |
| `observations.csv` | CSV | Every sighting: `walk, element, kind, class`, and the box and height as that walk saw it |

### `layers/guidance/`

Ground-fill guidance ([guidance.hpp](../include/vg_core/guidance.hpp)), written
by `vg site ground`.

| File | Format | Contents |
| --- | --- | --- |
| `targets.csv` | CSV | One line per spot to look from: `target` (rank, 1 = largest), `order` (when to visit), `area_m2`, `cells`, `center_x`, `center_y`, `seen` (share in view from all its spots), `spot` (1, 2, ...), `spot_x`, `spot_y`, `heading_deg` (which way to face), `distance_m`, `sees`; a hole with no spot has the spot fields empty |
| `guidance.json` | JSON | `done`, `targets`, `spots`, `unknown_m2` |

### `garden/`

The garden's places ([garden.hpp](../include/vg_core/garden.hpp),
[pipeline/garden.md](pipeline/garden.md)), written by `vg garden` (and, from
1b, the phone).

| File | Format | Contents |
| --- | --- | --- |
| `edits.csv` | CSV (quoted where needed) | The log, one change a line: `seq`, `time_utc`, `edit` (`add_place`, `set_place`, `end_place`), `place` (`p1`, ...), `name`, `kind`, `group`, `height_m`, `outline` (`x y;x y;...`, site frame, m), `note`. In `set_place` an empty field is unchanged, `none` clears a group, height or note |
| `summaries.json` | JSON | `places`: per active place `id`, `name`, `kind`, `area_m2`, `status`, `sun_class`, `sun_year_hours`, `sun_month_hours` (12), `sky_view` (each `mean`, `min`, `max`, `p10`, `p50`, `p90`, `coverage`, or null), `ground` (shares), `raised_m`, `slope_deg`, `downhill_compass_deg`, `newest`, `oldest`, `sun_assumes` |

### `site.json` and `layers/public/`

A site seeded from public data ([public_data.hpp](../include/vg_core/public_data.hpp),
`vg site seed`, [design/day-zero.md](design/day-zero.md)). `site.json` is the
anchor its frame is east-north-up at: `{"frame": ..., "anchor":
{"latitude", "longitude", "ground_height_m", "vertical_datum"}}`, z 0 at
`ground_height_m` in the lidar's vertical datum. Grids are in the site frame
on one grid (1 m cells by default) over the seeded square.

| File | Format | Contents |
| --- | --- | --- |
| `sources.json` | JSON | `datasets`: each `id`, `role` (`lidar`, `footprints`, `imagery`, `infrared`, `soil`, `zone`, `frost`), `name`, `captured`, `licence`, `attribution` (the line to show), `file`, `sha256` |
| `ground.asc` | ASCII grid, m | The lidar's ground (mean of its ground returns per cell, holes filled), site z |
| `ground_source.asc` | ASCII grid | Where each cell came from, in the codes every layer shares (`Provenance`): 5 public (ground returns in the cell), 6 public inferred (filled from around) |
| `canopy_top.asc`, `canopy_base.asc` | ASCII grid, m | Trees' height over the ground (the highest return, gaps closed), and where crowns start (10th percentile of the returns within a cell); no data off the canopy |
| `canopy_through.asc` | ASCII grid, 0-1 | The share of the lidar's returns around a canopy cell that reached the ground (leaf-off lidar: an upper bound for summer) |
| `buildings.csv` | CSV | Per footprint: `id`, `house` (1 for the building at or nearest the anchor), `area_m2`, `roof_points`, `planes`, `roof_source` (5 planes fitted to the lidar, 6 a flat roof from few returns or the footprint's height), `flat_height_m`, `eaves_m` and `ridge_m` over the ground, `ground_z`, `outline` (`x y;x y;...`, counter-clockwise) |
| `roof_planes.csv` | CSV | Per roof plane: `building`, `plane`, `points`, `slope_deg`, `facing_deg` (compass), `rms_m`, `center_x/y/z`, `normal_x/y/z`. The roof at a spot is the lowest of its building's planes that hold there (`roof_owners.csv`) |
| `roof_owners.csv` | CSV | Where each roof plane's returns are, per building with planes: `building`, `x0`, `y0` (the grid's lower-left corner), `cell` (m), `width`, `height`, `reach` (cells), `planes` (a character per cell, row-major from the bottom row: the plane, numbered as in `roof_planes.csv`, with most returns in the cell, `1`-`9` then `a`-`w`; `.` none). A plane holds at a spot if it has a cell within `reach` cells (3 x 3 at 1); where none has, every plane holds. Sites seeded before it have no file: every plane holds everywhere (`vg_core/public_data.hpp`, `RoofOwners`; experiment 20) |
| `trees.csv` | CSV | Per crown: `tree`, the top's `x`, `y`, `height_m`, `radius_m` (of a circle its area), `area_m2`, `base_m`, `through`, `standalone` (1: a tree on its own, 0: part of a canopy, or cut by the square's edge) |
| `crowns.asc` | ASCII grid | Which tree each canopy cell's crown is: its row in `trees.csv` (from 1); 0 in a crown too small to be a tree; no data off the canopy. Sites seeded before it have none |
| `walls.csv` | CSV | Walls and fences found in the lidar's returns 0.3-2.5 m over the ground, with lidar of at least 8 returns a m^2 (else just the header; `vg_core/public_objects.hpp`, experiment 22): `wall` (from 1), `kind` (`wall` solid, `fence` see-through: at least 35% of its returns a pulse's first of several), its ends `x0`, `y0`, `x1`, `y1`, `length_m`, `height_m` (its returns' 95th percentile over the ground), `first_share`, `returns` |
| `shrubs.csv` | CSV | Shrubs, the same way: `shrub` (from 1), the center's `x`, `y`, `radius_m` (of a circle its area), `area_m2`, `height_m` |
| `model.glb` | glTF binary | Parts `ground` and `buildings` (walls from the outlines, roofs from the planes) |
| `layer.json` | JSON | The vg_core version, the anchor, the settings and the counts |
| `input/lidar.vgl` | Binary lidar (below) | The lidar returns the seed used: within the seeded square (and a meter), noise and withheld returns dropped |
| `input/footprints.geojson` | GeoJSON | The footprints the seed was given, as given |
| `input/boundary.csv` | CSV | With a drawn boundary: `latitude,longitude` per corner, as drawn |
| `input/imagery.png`, `.jpg` | Image | With an aerial image: as given, north up in Web Mercator |
| `imagery.json` | JSON | With an aerial image: `file`, its `south`, `west`, `north`, `east` (degrees) and `x0`, `y0`, `x1`, `y1` (its left, bottom, right and top in the site frame, m) |
| `lidar_crowns.png`, `lidar_bare.png` | PNG | With an aerial image: the lidar's views of its bounds, with the tree crowns and without (RGBA, north up in Web Mercator, transparent where there's no lidar; `vg_core/public_views.hpp`) |
| `input/infrared.png`, `.jpg` | Image | With the image's infrared too: as given, the same bounds, NAIP's near infrared, red and green as the image's red, green and blue |
| `paved.asc` | ASCII grid | With the infrared: paved ground (driveways, streets, patios, paths) 1, not 0, no data off the image; 0.5 m cells over the seeded square (`vg_core/public_paved.hpp`) |
| `tree_colours.csv` | CSV | With an aerial image that decodes: per crown, `tree` (its row in `trees.csv`, from 1), `red`, `green`, `blue` (the median of the image within 0.7 of its radius, sRGB 0-1, the image moved as `paved.json` says; empty with fewer than 5 samples), `samples`, `distinct` (1: not one of the greens or greys, as a red maple or a tree in bloom on the image's day) (`vg_core/public_colours.hpp`) |
| `world.json` | JSON | The site as a world to show in 3D (`vg_core/public_world.hpp`): `name`, `frame`, `anchor`; `site` and, with `--world-lidar`, `world` (height grids: `x0`, `y0` the lower-left corner, `cell`, `width`, `height`, `heights` row-major from the bottom row, site z in m, null unknown; `world` is the ground 600 m each way in 5 m cells); `buildings` (`id`, `object` its object id, `house`, `base` where the walls start, `wall` the walls' tops `[x, y, z]` counter-clockwise, `roofs` one flat polygon per roof plane); `trees` (`object`, `x`, `y`, `z` the ground under the top, `height`, `radius`, `base` where the crown starts, `colour` sRGB 0-1 only for a crown that isn't green); `walls` (`object`, `kind` `wall` or `fence`, `a` and `b` its ends on the ground `[x, y, z]`, `height` over it); `shrubs` (`object`, `x`, `y`, `z` the ground at its center, `radius`, `height`); every object, the removed too (below); `tree_colours` (the image they're from); `boundary` (`[x, y]` counter-clockwise) |
| `input/soil_sda.json` | JSON | With `--soil`: the soil survey's answers as given (below) |
| `soil.json` | JSON | With `--soil`: the soil under the boundary (`vg_core/public_soil.hpp`): `source`, `attribution`; `summary` for the map unit covering the most (`unit`, `share` 0-1, `topsoil_ph` and `ph_to_50cm` `[low, high]`, `clay_max_to_50cm` %, `topsoil_organic_matter` %, `topsoil_cm`, `textures`; across its major components, the topsoil their first mineral layer; null with no map unit); `units`, largest share first (`key`, `symbol`, `name`, `kind`, `share`, `survey`, `saved`, `drainage`, `hydrologic_group`, `bedrock_cm`, `water_table_cm` (least depths), `flooding`, `water_25cm`, `water_150cm` (water held for plants, cm), `components` largest first: `name`, `kind`, `percent`, `major`, `drainage`, `hydrologic_group`, `slope` %, `taxonomy`, `layers` top down: `name`, `top_cm`, `bottom_cm`, `texture`, `sand`, `silt`, `clay` %, `organic_matter` %, `ph`, `water_capacity` cm/cm, `ksat` µm/s, `rock` % over 3 in); null where the survey has no value |
| `input/zone.json` | JSON | With `--zone`: the hardiness grid's tile as given (below) |
| `input/frost.json` | JSON | With `--frost`: the frost-date cell as given (below) |
| `frost.json` | JSON | With `--frost`: the frost dates at the anchor (`vg_core/public_frost.hpp`): `stations` used, nearest first (`id`, `name`, `distance_km`, `elevation_m`, `last_32_50` and `first_32_50` their own 32 °F medians), `within_km` (40, or 100 when none is nearer and the nearest alone is used), `thresholds_f` (36, 32, 28, 24), `percents` (10 ... 90), `occurs` (per threshold, % of years reaching it), `last`, `first`, `season` (per threshold, nine values: the median across the stations, null where most have none; days as in the cell), `source`, `years`, `attribution` |
| `zone.json` | JSON | With `--zone`: the hardiness zone at the anchor (`vg_core/public_zone.hpp`): `zone` (e.g. `"6b"`), `extreme_low_f` (the mean annual extreme minimum, °F, 1991-2020), `range_f` (the zone's `[low, high)`), `source`, `years`, `attribution` |
| `paved.json` | JSON | How `paved.asc` was made: `settings`, `image_shift` (`shifted`, `east_m`, `north_m`: how far the image was moved onto the footprints; `contrast`), `counts` (`area_m2`, `patches`) |

`sources.json`'s `file` and `sha256` name these kept inputs. A drawn
boundary also becomes the site's boundary, `layers/boundary/boundary.csv`
(every vertex `edited`).

**Soil survey answers** (`--soil`): one JSON object of USDA NRCS Soil Data
Access tables, each as its `JSON+COLUMNNAME` format gives a table (an array
of rows, the column names first, values as text or null): `units` (`mukey`,
`area`: the boundary's area in each map-unit polygon it overlaps, any unit),
`mapunits` (`mukey`, `musym`, `muname`, `mukind`, `areaname`, `saverest`),
`ratings` (muaggatt: `mukey`, `drclassdcd`, `hydgrpdcd`, `wtdepannmin`,
`brockdepmin`, `flodfreqdcd`, `aws025wta`, `aws0150wta`), `components`
(`mukey`, `cokey`, `compname`, `comppct_r`, `majcompflag`, `compkind`,
`drainagecl`, `hydgrp`, `taxclname`, `slope_r`) and `horizons` (chorizon with
its representative texture: `cokey`, `hzname`, `hzdept_r`, `hzdepb_r`,
`texdesc`, `sandtotal_r`, `silttotal_r`, `claytotal_r`, `om_r`,
`ph1to1h2o_r`, `awc_r`, `ksat_r`, `fraggt10_r`, `frag3to10_r`). Missing
columns read as no value.

**Hardiness zone tile** (`--zone`): a 1-degree tile of the 2023 USDA Plant
Hardiness Zone Map's grid (PRISM, Oregon State University), as vg hosts it
(`zones/<release>/cells/{floor(lat)}/{floor(lon)}.json.gz`, unzipped; one
grid cell more all round): `x0`, `y0` (the west and south edges, degrees),
`cell` (degrees), `width`, `height`, `values` (row-major from the south row,
west to east; the mean annual extreme minimum, °F; null for none).

**Frost-date cell** (`--frost`): the freeze normals of NOAA NCEI's U.S.
Climate Normals 1991-2020 for the weather stations within a degree of a
1-degree cell, as vg hosts them (`frost/<release>/cells/{floor(lat)}/{floor(lon)}.json.gz`,
unzipped; `reports/scripts/frost_tiles.py`): `i`, `j`, `stations`, each
`id`, `name`, `lat`, `lon`, `elev_m`, and per threshold (`"36"`, `"32"`,
`"28"`, `"24"` °F) `occurs` (% of years reaching it), `last`, `first` and
`season` (nine values each, for 10, 20 ... 90%). `last[t][k]`: a k% chance
of a freeze at or below t on or after that day; `first[t][k]`: a k% chance
of one on or before it; `season`: days between them. Days are of a non-leap
year, 1 = January 1; a spring date before the new year is 0 or less, a fall
date after it more than 365; null where NCEI gives none (frost in any month,
or none at all).

A seeded site's `layers/sun/` has the files a walked site's has
(`hours_MM.asc`, `hours_year.asc`, `sky_view.asc`, `layer.json`), with the
crowns solid, and beside them `hours_MM_leaf_off.asc` and
`hours_year_leaf_off.asc`, letting light through the crowns as the leaf-off
lidar did. Walls are solid, fences let about 70% of the light through, and
shrubs are as crowns. Its `layer.json` has `"source": "public"`,
`sample_radius_m`, `sample_height_m`, `objects_removed` (left out, below),
and `mean_year_hours` with `open`, `terrain_and_buildings`, `canopy` and
`canopy_leaf_off`.

**Removed objects** (`layers/objects/removed.json`): the objects the user
took out of a seeded site, gone or mapped wrong (`vg_core/public_objects.hpp`,
`vg_site_remove_objects`): `{"format": "vg-removed-objects/1", "removed":
[ids]}`, sorted. Ids: `building/<id>` (`buildings.csv`'s `id`), `tree/<n>`,
`wall/<n>` (a wall or a fence) and `shrub/<n>` (rows of `trees.csv`,
`walls.csv` and `shrubs.csv`, from 1), as `world.json`'s `object`. The sun
leaves them out; the app's world doesn't draw them. Outside
`layers/public/`, so seeding again keeps it; ids that no longer name
anything are skipped.

## Lidar points

What `vg site seed` reads for the lidar: a folder with a fetched **EPT**
dataset ([Entwine Point Tiles](https://entwine.io/en/latest/entwine-point-tile.html),
as USGS 3DEP publishes on AWS): its `ept.json` (`dataType` `laszip`,
horizontal SRS EPSG:3857) and `ept-data/<depth>-<x>-<y>-<z>.laz`, the
octree nodes covering the site, in any LAS point format (3DEP's are 6). It
reads every node there, keeps the returns within the seeded square, and
drops noise (classes 7 and 18) and withheld returns. Or a CSV with a header and
columns `latitude`, `longitude` (WGS84 degrees), `z` (m, the source's
vertical datum), `class` (ASPRS: 2 ground), and optionally `return` and
`returns` (in any order); or a binary file: the 8 bytes `VGLIDAR1`, a
little-endian uint64 count, then per return 24 bytes: float64 latitude,
float64 longitude, float32 z, uint8 class, uint8 return number, uint8
number of returns, one zero byte.

## Planned

- **vg_data** release file (one JSON file, proposed): [design/plant-data.md](design/plant-data.md#build-and-release).
