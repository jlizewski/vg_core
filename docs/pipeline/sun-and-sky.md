# Sun and sky

How vg_core works out where the map is on the Earth, where the sun is, how
much sun each spot gets, and what's overhead beyond the phone's depth range.

Code: [geo_reference.hpp](../../include/vg_core/geo_reference.hpp),
[solar.hpp](../../include/vg_core/solar.hpp),
[sun_map.hpp](../../include/vg_core/sun_map.hpp),
[sky.hpp](../../include/vg_core/sky.hpp). Settings: the `sun` and `sky`
sections of [config/mapping.yaml](../../config/mapping.yaml).

## Geo-reference

A walk's world frame is gravity aligned, but its origin and heading are
wherever the tracker happened to start. Sun calculations need to know which
way is north and where on the Earth the map is.

`estimate_geo_reference()` works it out from the GPS fixes and the poses
recorded together:

1. **Position**: the weighted mean of the fixes (each weighted by its
   reported accuracy) is the reference point.
2. **Pairing**: each fix is paired with the phone's position in the world
   frame at the same moment, interpolated between poses.
3. **Heading**: a weighted 2D Procrustes fit finds the rotation and shift that
   best line up the GPS track with the pose track.
4. **Uncertainty**: `heading_sigma` comes from how far the walk spread
   compared with the GPS error, inflated if the fixes scatter more than they
   claim.

Phone GPS is off by meters, so the heading is only good when the walk is long
compared with that error. A few meters of walking can leave it tens of
degrees off. `heading_sigma` reports this, and it is infinite when the
heading couldn't be observed at all. The manifest stores it as
`bearing_sigma_deg`.

When GPS is missing or the heading is poor, the sun stage takes the location
and the bearing of the map's +x axis by hand (`--lat`, `--lon`,
`--x-bearing`). Sites don't yet compute sun maps; when they do, the site's
heading can come from every walk's GPS together, which will be far better
than any one walk's (see the [roadmap](../roadmap.md)).

## Sun position

`sun_position()` uses the NOAA solar position algorithm (from Meeus,
*Astronomical Algorithms*): azimuth and elevation for a UTC time and a
latitude and longitude, accurate to about 0.01° for 1800–2100, with
atmospheric refraction near the horizon.

`clear_sky_direct_irradiance()` gives the direct sunlight on a surface facing
the sun, after the atmosphere: the Meinel model with the Kasten–Young air
mass. It's a clear-sky model: no clouds, haze or weather.

## Sun map

`compute_sun_map()`, the `sun` stage. Writes `sun_hours.asc` and
`sun_energy.asc` over the cells of `ground.asc`.

For each time step over the period (a year, hourly, by default), at the
step's midpoint:

1. Compute the sun's direction for the map's location.
2. Skip the step if the sun is below `min_elevation_deg`.
3. From each ground cell, at `sample_height` above the ground (one voxel, at
   least 4 cm, so the ray clears the ground's own bumps), cast a ray toward
   the sun through the occupied voxels.
4. If the ray escapes the map, the cell is in sun for that step: add the
   step's hours, and the step's energy, which is the direct irradiance times
   the cosine of the angle between the sun and the ground's slope at that
   cell (the slope from neighboring heights).

Everything mapped casts shadows: plants, beds, fences, the house, and the
slope of the ground itself.

For speed, the voxels are stored as vertical runs per column, and columns are
grouped into tiles that remember their tallest run, so a ray climbing above a
tile skips it whole. Rays walk the columns they cross in 2D. Rows of cells
are split across threads. A year at hourly steps over a 10 × 10 m map at
5 cm cells takes about 15 s on 4 cores.

Outputs:

- `sun_hours`: hours of direct sun per cell.
- `irradiation` (`sun_energy.asc`): clear-sky direct energy in kWh/m².
- `daylight_hours`: hours the sun was up, the most any cell could get. Sun
  hours over daylight hours is the share of possible sun.

### Assumptions, and what they mean for accuracy

| Assumption | Effect | Plan |
| --- | --- | --- |
| Clear sky | Overstates real sun, more in cloudy climates | Combine with cloud climatology or forecasts ([roadmap](../roadmap.md)) |
| Space beyond the map is open | A tall tree or building just outside the walk doesn't shade | The canopy from sky evidence fills part of this gap (below) |
| Direct light only | Diffuse skylight, which plants also use, is ignored | Add sky-view fraction from the same rays |
| One total for the period | A bed's sun in June differs from December | Monthly and growing-season sums ([roadmap](../roadmap.md)) |
| Geometry as of the walk | Deciduous trees shade in summer, not winter | Seasonal canopy from walks in different months, via sites |

The garden model will report these with each value (see
[design/garden-model.md](../design/garden-model.md#accuracy)).

## The site's sun layer

`vg site sun` (and `vg site ground`) writes `layers/sun/`: `hours_MM.asc`
(hours of direct sun on each month's 15th), `hours_year.asc` (the months
times their days), `sky_view.asc` (the share of a uniform sky's light a
horizontal surface gets: rays over the hemisphere, cosine-weighted) and
`layer.json` (the geo-reference, the mean hours a year with the occluders
added one by one: open, the surface, the structures, the canopy, the
skyline). The
occluders are the site's surface over its ground layer (not the bare ground
itself), its structures' walls and its canopy (capped 4 m over its bottom),
as voxels at the site's cells; the sun is sampled on low objects' tops (a
bed's), else on the ground. The site is placed on the Earth by the walk
with the surest GPS heading. Clear sky; beyond what's mapped, the skyline
layer where it has one (below), else open. See
[design/sun.md](../design/sun.md).

### Over a seeded site (day zero)

A site seeded from public data (`vg site seed`, [sites.md](sites.md#seeding-from-public-data-day-zero))
has no ground layer; its sun is made from the public layers right after the
seed, and again by `vg site sun` ([public_data.hpp](../../include/vg_core/public_data.hpp),
`make_public_sun_layer`). The site is placed on the Earth by its anchor,
exactly. Each ray steps 0.25 m through the lidar's ground (bilinear), the
buildings' roofs (from their planes, 0.25 m cells, walls straight down from
the outlines) and the canopy, between its base and its top, up to the
highest point in the seeded square; past the square, open. The sun is
sampled on ground cells inside the site's boundary (a seed's drawn
boundary) and the cells its edge runs through, or without one within
`--sample-radius` (30 m) of the anchor, not in a building, `--sample-height` (0.1 m) over the ground.

The lidar is leaf-off, so the canopy gives a range rather than one number:

- `hours_MM.asc`, `hours_year.asc`: crowns solid, the summer's low end.
- `hours_MM_leaf_off.asc`, `hours_year_leaf_off.asc`: crowns letting light
  through as the lidar did, Beer-Lambert through each cell's crown, with
  `k = -ln(through) / (top - base)` (through clamped to 0.02-1, the depth
  at least 1 m; with no base, 0.4 of the top; with no through, 0.3). Winter,
  and an upper bound for summer.
- `sky_view.asc`: crowns solid.

`layer.json` has `"source": "public"`, the sample radius and the mean hours
a year: open, with the ground and buildings, with the crowns solid and
leaf-off. On yard10 (2026-12-17) the sun took 0.3 s on the PC for 2,526
cells: 4,504 h a year open, 3,353 with the ground and buildings, 921 with
crowns solid, 1,944 leaf-off. Against the walks and the station
(experiment 12, vg_ws/reports): at the station's camera height, crowns solid
came within about 0.5 h a day of experiment 8's lidar skyline every month;
on cells clear of the lidar canopy, December's walks matched leaf-off
(1.02 h against 0.84 walked) and June's walks fell between (8.80 h walked,
6.01 solid, 8.56 leaf-off). Two thirds of the walked cells lie under
the lidar's canopy, which the walks don't see overhead: there the walked map
gave 10.4 h in June against 1.4-5.8.

### The sun check

`vg site sun-check` reads `layers/sun/checks.csv` (`time_utc_s,
tracking_frame,x,y,z,observed,note`: the phone's Sun check, the position in
its AR session's world, observed `sun` or `shade`), places each check by its
session's placement in the site, and casts its ray to the sun at that time
through the sun layer's occluders added one kind at a time. Writes
`checks_result.csv` (per check, the prediction with each) and logs how many
each agrees with.

## Sky and canopy

Phone depth reaches about 3.5 m, but a tree canopy or a roofline 6–15 m up
still shades the garden. Semantic labels see it even where depth can't.

### Sky evidence (during the build)

For a labeled depth frame, every few pixels (`pixel_stride`, 3):

- A pixel labeled **sky** is a ray open all the way up. Every coarse cell
  (`cell_size`, 0.5 m) it crosses, out to `range` (40 m), gets a **clear**
  count.
- A pixel looking up (at least 3° above level) that **isn't** sky and has no
  depth reading within 3.5 m is blocked somewhere beyond depth's reach. The
  cells it crosses past that distance get a **blocked** count.

Counts are kept per frame, so a cell knows how many frames saw sky through it
and how many saw it blocked. Saved as `sky.vgs`.

### Canopy (the sky stage)

`make_canopy()`: a cell is **occupied** if at least `min_blocked` (20)
frames saw it blocked and at most `max_clear` (1) saw sky through it
(labels are sometimes wrong). Occupied cells lower than 2 m over the terrain
are dropped, since depth maps what's that low. Together the occupied cells
are a visual hull of the canopy: everything consistent with what was seen.

Outputs: `canopy.asc` (the lowest occupied cell over the terrain per column,
which is what was measured from below), `canopy_top.asc` (the highest, only
an upper bound since no ray reaches above the canopy), and `canopy.ply`.

One walk sees little sky: even on a "look up" walk, 13% of frames were above
level. A site combines every walk's evidence in its own frame
(`current/canopy.*`), which is where the canopy becomes useful. On seven
walks of one yard, the canopy from six predicted which of the seventh's
upward pixels were sky better than a horizon profile: sky IoU from 30% to 53%
under the canopy, and 62% to 74% near the house.

### The skyline

Phone frames see where the sky stops against what stands in front of it:
`skyline_rays()` (`vg_core/skyline.hpp`) follows, along each image line
running up the world, the sky from the frame's top down to where it stops:
a ray at the skyline's elevation in that direction (sky not reaching the
frame's top is a gap in a canopy or a mislabel; sky running off its bottom
says only that the skyline is lower). Every walk built from a labeled
recording keeps them, as `skyline.csv` in its package. A frame's edge under
a tree is often a gap in the canopy, so the skyline at a spot is the lowest
edge seen there in each direction.

Walks rarely look at the horizon (stage 4.2: `vg skyline` measured it on
the yard), so a **skyline station** (a step on the phone, 4.4) asks for it:
at two or three spots 3 m or more apart, the phone a little over level, a
full circle at each. `SkylineStation` (C API `vg_skyline_station_*`)
follows it live: the spots, at each the share of the circle's 72
directions (5 degrees each) seen and its median lowest edge, and the share
of directions two spots saw where they agree within 2 degrees (something
far; where they differ, it's near). Done with two spots that have each
seen three quarters of the circle.

### The skyline layer

`vg site skyline` (and `vg site ground`, before the sun) writes
`layers/skyline/`: every visit's `skyline.csv` moved into the site frame,
the edges the site's own model already explains dropped (cast 1.5 degrees
under the edge through the sun layer's occluders, something's hit: the
house, the canopy as mapped), and the rest made into a ring around the
ground layer's middle (`make_skyline()`). Per 5 degree direction from the
center, a segment at a distance and up to a height (`skyline.csv`):

- each spot (origins within 1.5 m) has, in each direction it saw with 3
  edges or more, its lowest edge;
- for each distance tried (2 to 80 m past the ground's farthest cell, and
  2 km), each spot's edge meets the ring somewhere, implying a height
  there; per ring direction, the median height, and the mean misfit
  between the spots' edges and it;
- **far** (2 km) where it fits; **placed** at a nearer distance where that
  fits the spots 1 degree better (a neighbour's house rises higher over
  one end of the yard than the other); **single** (taken as far) where only
  one spot saw it; **unknown** (open) where none did.

`layer.json` counts the rays, the visits with them (walks built before
`skyline.csv` existed have none: `vg replay` rebuilds them) and the
directions of each kind. The sun layer then blocks a ray that passes under
a segment, after the surface, the walls and the canopy, and logs what the
skyline takes on each month's 15th; the sun check gets a skyline column.

### The canopy station

Walks mostly look down, so the canopy is the least seen of what shades a
site. At a **canopy station** (a step on the phone, stage 4.4) the user
stands under a tree, looks up and turns a full circle, then does the same
from two more spots around it, a metre and a half or more apart. Its frames
add sky evidence like any walk's; looking up from several spots is what
carves the hull: one spot's blocked rays say only that something is up
there along them. On the phone, `CanopyStation` (`vg_core/canopy_station.hpp`,
C API `vg_canopy_station_*`) follows it live: the spots stood at, and at
each how much of the sky overhead (the dome over 30°, in 48 bins of equal
area) was seen and how much of that is canopy. It's done with three spots
that have each seen 60% of the dome.

In a test (a 6 x 6 m canopy 6-8 m up), three spots' sweeps find the canopy
over the tree's middle where walks looking down find none, but the hull is
loose: 61% of its cells are over the tree, the rest along the blocked rays
past it. More spots, and walks' frames looking sideways, carve the rest.
