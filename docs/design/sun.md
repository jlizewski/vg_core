# Stage 4: sun over the whole site

Status: **Accepted** (2026-12-06: the six decisions as recommended); 4.1 built. Follows
[guided-mapping.md](guided-mapping.md) (steps 3 and 5, "Skyline" and
"Canopy", and rollout stage 4) and finishes stage 3's last step (3.6,
structures in the sun map, [structures.md](structures.md)).

## Summary

The garden model's first questions are about sun: "does this bed get
enough sun for tomatoes", "which end of the lawn suits this plant"
([garden-model.md](garden-model.md)). Answering them needs **one sun map for
the site**, **by month**, with **everything that shades it**: what depth maps
(beds, fences, plants), the structures (3.2), the tree canopy above depth's
reach, and what stands beyond the boundary (the neighbours' houses and
trees, the skyline). Today there's a sun map per walk only, shaded by that
walk's own voxels, with everything beyond it open.

The plan: first a site sun map from what sites already have (4.1). Then the
skyline: measured first from the walks the site already has, as 3.1 did
for rooflines (4.2), then as a layer (4.3), then with a station step on
the phone (4.4). Then the canopy by season (4.5), and a check against what
the user sees (4.6).

## What exists, and what the yard's data says (2026-12-06)

- **Sun maps per walk** (`sun_hours.asc`, `sun_energy.asc`: the sun stage,
  [pipeline/sun-and-sky.md](../pipeline/sun-and-sky.md#sun-map)): a year,
  hourly, rays from each ground cell toward the sun through the walk's
  voxels; space beyond the walk is open. Fast: a 10 x 10 m map at 5 cm in
  about 15 s on 4 cores. Not per site, not by month, no canopy, no
  structures, no skyline.
- **The canopy** (`current/canopy.*` per site: the visual hull of the sky
  evidence, cells seen blocked by 20 frames or more and clear by at most
  one). It depends on the walks having looked up: `yard-guided` (11-18,
  five walks, the camera down as the tilt gauge asks) has **no canopy
  cells**; the 11-09 `yard` (with a walk looking up) has 1545 (0.5 m cells),
  some up to an implausible 36 m (the top is only an upper bound: no ray
  reaches over a canopy); the 12-05 `yard` 831, 2-5.8 m. Earlier, on seven
  walks, it predicted the seventh's sky better than a horizon profile (sky
  IoU 30% to 53% under the canopy). It isn't an occluder in any sun map yet.
- **Structures** (3.2): facades with heights; on the yard, the fences
  (1.0-1.6 m, which depth maps too). The house's wall isn't a facade yet.
- **The skyline**: nothing. No step, no layer. guided-mapping.md planned it
  as stations where the user pans a full circle.
- **Geo-reference**: each walk's GPS places it on the Earth (for the sun's
  position); a site has its walks' GPS (the relocalizer reads it), so a site
  can be placed, to a few metres, which is plenty for the sun.

## What shades a cell, and how each is modelled

| Occluder | Reach | Model | From |
| --- | --- | --- | --- |
| The ground's own slope, beds, low plants, fences | within depth (3.5 m of a walk) | the site's surface heights (current/surface.asc) as columns | every walk |
| Walls and fences over depth's reach | in or at the boundary | facades extruded to their stretches' heights (3.2) | rooflines, edits |
| Tree canopy | over the site, beyond depth's reach | canopy cells, bottom to a capped top | sky evidence |
| Neighbours' houses and trees | beyond the boundary | the **skyline**: horizon elevation by azimuth | sky edges in frames; stations |

The skyline is per position for things near, the same everywhere for
things far: a neighbour's house 15 m past the fence rises 20° over one end
of the yard and 12° over the other. So it's kept as horizon points in 3D
(the sky's edge seen along many rays, crossed where they meet, as 3.1
crossed rooflines with walls) where they can be placed, and as a far
horizon (elevation by azimuth, one for the site) where they can't.

## The sun map

`vg site sun` (and in the site's layers): over the site's ground cells, a
ray from each cell toward the sun at each hour of each month's middle day
(12 days x 24 hours, a few seconds), through, in order: the surface
columns, the structures' walls, the canopy cells, then, past the mapped
area, the skyline (the sun is blocked if its elevation at that azimuth is
under the horizon's). Outputs, in `layers/sun/`:

- `hours_MM.asc`: hours of direct sun on the month's middle day, per cell;
- `hours_year.asc`: the year's total (from the twelve);
- `sky_view.asc`: the share of the sky seen from each cell (diffuse light,
  which plants use too: the same rays, cast over the hemisphere);
- `layer.json`: the geo-reference used, what shaded (per occluder, the
  share of blocked rays it took), and what's unknown (cells under canopy
  never looked at from below; azimuths of the skyline never seen).

Every value says what it assumes (clear sky; the canopy as seen, in its
season; what's unknown counted as open): the garden model reports that with
each answer ([garden-model.md](garden-model.md#accuracy)).

## 4.1: the site's sun layer (2026-12-06)

`Site::make_sun_layer()`, `vg site sun` (and `vg site ground`, so the
phone's steps make it too): the occluders as voxels at the site's cells
(0.15 m): what stands on the ground (the site's surface over its ground
layer; the bare ground itself left out, as its rounding to voxels stopped
low sun grazing across a flat yard), the structures' walls (3.2, known
stretches), and the canopy (bottom to at most 4 m over it); the sun sampled
on a low object's top (a bed), else on the ground. Each month's 15th in
half-hour steps, through the existing sun map's ray caster, and the sky
view over the hemisphere. The site is placed on the Earth through the walk
with the surest GPS heading. About a second per site.

On three sites of the yard:

| Site | Cells | Mean hours a year (open sky) | The surface takes | Structures | The canopy | Left | Median cell | June 15 / Dec 15 (mean) | Sky view (median) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `yard-guided` (11-18, rebuilt) | 15466 | 4085 | 842 | 114 | 0 (none seen) | 3129 | 3664 h | 11.6 / 5.2 h | 0.96 |
| `yard` (12-05) | 16703 | 4066 | 1017 | 0 | 907 | 2142 | 2410 h | 8.5 / 3.2 h | 0.69 |
| `yard` (11-09) | 17459 | 4032 | 1164 | 0 | 1311 | 1556 | 1594 h | 6.0 / 2.0 h | 0.38 |

The same yard gives very different answers, and the difference is the
canopy: what's under the trees was seen from below by the 11-09 walks
(one looked up), barely by the 12-05 ones, not at all by the 11-18 ones
(the camera down, as the tilt gauge asks). What depth maps (fences, beds,
plants) takes a fifth to a quarter of the open sky's hours on every site:
an enclosed yard loses the low sun. So the canopy is both what shades most
and what's least known; the canopy station (4.4) and the check against the
sun (4.6) matter more than the skyline for this yard.

## 4.6: the sun check (2026-12-06, built ahead of 4.2-4.5)

4.1 showed the canopy decides most and is known least, so the check comes
first. On the phone (vg_flutter), with the run placed in the site, **Sun
check** asks "is the sun shining on the phone right now?" and records, in
`layers/sun/checks.csv`, when (UTC), the AR session's tracking frame, where
the phone was in its world, and the answer. `vg site sun-check` places each
check in the site (by its session's placement), casts its ray to the sun at
that moment through the occluders added one kind at a time (exactly the sun
layer's), and says how many checks each agrees with (`checks_result.csv`
per check). Which of open sky, the surface, the structures and the canopy
agrees best says which to trust, and which site's canopy is right. The
point is the phone itself (unambiguous: is the sun on it?), not the ground
under it (the user's own shadow is there).

## 4.4, first half: the canopy station (2026-12-06)

Ahead of the skyline (4.2), since the canopy decides most here (4.1). In
December the trees are out of leaf, so this is the winter canopy, the one
December's sun checks (4.6) test; the summer canopy is 4.5's. On the phone,
**Canopy station**: under a tree, look up and turn a full circle, then again
from two more spots around it (1.5 m or more apart); the panel says how
much of the sky overhead each spot has seen and how much of it is canopy.
Core: `CanopyStation` follows it live (C API 6); the station's recording,
added to the site, adds its sky evidence to the site's canopy as any walk
does. A loose hull from three spots (61% of its cells over the tree in a
test): what the yard's stations and checks show decides whether the canopy
needs more (depth beyond 3.5 m on the canopy's underside, more spots).

## 4.2: the skyline from the existing walks (2026-12-06)

`vg skyline <site> <out> --recordings DIR`: each walk replayed; in every
labeled frame (one each 0.25 s), along every 4th image line running up the
world, the sky from the frame's upper edge down to where it stops: a ray at
the skyline's elevation in that direction from there. Each ray is tested
against what the sun layer already has (`Site::occluders()`): cast 1.5°
under the edge, is it blocked? If not, what's under the edge is missing from
the site's model. Then coverage, agreement, placement and what the unmapped
edges would take of the sun, at the site's middle (`rays.csv`, `spots.csv`,
`horizon.csv`, `placed.csv`, `months.csv`). On the yard's three sites
(`yard-guided`: five 11-18 walks; `yard`: three 11-09 walks; the 12-05
`yard`: two relocalization walks with labels):

- **Coverage depends on how the phone was held.** The 11-18 walks looked
  down, as the tilt gauge asks: 29 usable edges in five walks (232 more were
  mislabels over 3° under level, a bright path or wall labeled sky), a
  horizon in 1 of 72 directions. The 11-09 walks, held higher, saw all 72;
  the 12-05 walks 56 (50 with a horizon).
- **A frame's edge often isn't the skyline.** Under a tree, the sky touching
  the frame's top is a gap in the canopy (78° up), where another frame from
  the same spot sees the horizon at 3°. The skyline at a spot is the lowest
  edge seen there: per 1.5 m spot and 5° direction, the 12-05 walks' lowest
  unmapped edges are low (4.3° median, 0.9-11.6° 10-90%); the 11-09 walks',
  which looked up into the trees, 17° (4-53°): mostly canopy the site's
  model misses.
- **Agreement can't be measured from walks.** Two walks almost never looked
  the same way from the same spot (2 spot-directions on 11-09, none on
  12-05). Rays in the same direction from spots within 1 m: 3.9-4.1° apart
  on 12-05 (median, between walks and within one), but 10-22° at the 90th
  percentile.
- **Crossing rays doesn't place the skyline.** Edges crossed by three rays
  or more from spots 2 m apart, at consistent heights: 90% of them; with the
  elevations shuffled, as many (5292 against 5103 on 11-09, 856 against 797
  on 12-05). A tree's silhouette isn't a point seen from two places, and
  there are too many rays for a crossing to mean anything.
- **What it would take.** At the site's middle, under the 12-05 walks'
  horizon: 0.3-1.3 hours a day (1.3 in December, 1.0 in January); 4-7 more
  hours a day fall in directions no walk saw a horizon in.

So the walks won't give the skyline: they look down, and where they look
up they see the canopy. It takes a **skyline station** (4.4's second half):
at two or three spots several metres apart, the phone held a little over
level, turned a full circle, so every direction's lowest edge is seen from
each spot; spots far apart that agree on a direction see something far
(the far horizon); where they differ, the parallax says how near. 4.3 then
uses those horizons, by direction and by the nearest station, beyond what's
mapped.

## 4.4, second half: the skyline station (2026-12-06)

4.2 showed the walks can't give the skyline, so a station asks for it. On
the phone, **Skyline station**: stand in the open, the phone a little over
level (the panel says to tilt up or down), turn a full circle; then again
at another open spot 3 m or more away. The panel says how much of the
circle each spot has seen, how high the skyline is there, and, once two
spots have, how much of it they agree on (far: the same from both). Core:
`skyline_rays()` (shared by the map build, which now keeps `skyline.csv` in
every labeled walk's package, by `vg skyline`, and by the station),
`SkylineStation` (C API 7). The skyline layer (4.3) then reads the
stations' `skyline.csv`: per direction the lowest edge at each station,
far where the stations agree, placed by their parallax where they don't.

## 4.3: the skyline layer (2026-12-06)

`Site::make_skyline_layer()`, `vg site skyline` (and `vg site ground`): the
visits' skyline rays past what the site has mapped, as a ring of segments
by direction: far where the spots agree, placed nearer where a distance
explains them better (by a degree), taken as far where one spot saw it,
open where none did (pipeline/sun-and-sky.md, "The skyline layer"). The
sun layer shades past its voxels by it (`SunMapConfig::beyond`), its
`layer.json` gains the skyline's hours, and the sun check a column.

In a test, a neighbour's house 20 m off is placed at 20-30 m and the far
horizon left far; a 20 degree horizon all round takes December's sun far
more than June's. On a copy of the 12-05 site, its two labeled walks
rebuilt for their `skyline.csv` (3224 rays, 2500 past what's mapped): 50
of 72 directions (31 far, 8 placed 19-97 m off, 11 seen once), taking 106
of the 2142 hours a year the site had: 0.1-0.2 hours a day in winter,
0.5-0.6 in summer, when the sun rises and sets far to the north, low over
the neighbours. Those walks weren't stations; the yard's skyline stations
will fill the 22 directions left and check the rest.

## Rollout

| # | Task | Done when |
| --- | --- | --- |
| 4.1 | **A site sun map from what the site has**: the surface, the structures' walls, the canopy (capped), by month; `vg site sun`, on the dashboard's map (a month slider) | The yard's sun map by month, and how much each occluder takes, on the dashboard |
| 4.2 | **The skyline from existing walks**, offline: the sky's lowest edge per image column, as rays; placed where rays from different spots cross, else a far horizon by azimuth | Coverage (how much of the circle the walks saw) and agreement (between walks and days) measured on the yard |
| 4.3 | **The skyline layer** in the sun map, with what's unknown | The yard's sun map with the skyline; the change it makes, by month |
| 4.4 | **Phone**: the skyline station (pan a full circle, as 3.4's station step), and a canopy station (look up under a tree); the skyline over the camera | In the yard, a skyline from two stations, confirmed over the camera |
| 4.5 | **The canopy by season**: walks in leaf and out of leaf kept apart; the sun map's months use the season's | The yard in winter and in summer |
| 4.6 | **A check against the sun**: at a few times, the user marks spots in sun or shade (or a photo of the shadows); against the map's prediction for that hour | Agreement measured on the yard |

4.1 needs no phone and no new walks: it can start now.

## Decisions for Jacob

1. **By month, the middle day of each** (recommended): what planting needs
   (garden-model.md); twelve days of hourly rays are cheap. *Or*: every day
   (smoother, 30x the work), or the year and growing season only.
2. **The canopy in its season, full leaf until a walk says otherwise**
   (recommended): the canopy as seen is shade in every month until walks
   out of leaf exist (4.5). *Or*: a leaf schedule by latitude for trees
   labeled deciduous (a guess the segmentation can't back yet).
3. **The skyline from the walks first, stations after** (recommended): 4.2
   measures what walks already give, as 3.1 did; stations (4.4) where they
   fall short. *Or*: stations only.
4. **Clear sky, with diffuse light as a share of the sky seen**
   (recommended): clouds (climatology, forecasts) are the roadmap's,
   later. *Or*: clear sky only.
5. **What's unknown counts as open, and says so** (recommended): a cell
   under canopy no one looked at, or an azimuth of skyline never seen, is
   open sky in the hours, flagged in `layer.json` and on the map. *Or*:
   counted as shaded (pessimistic).
6. **The check (4.6) by the user marking sun and shade at a few times**
   (recommended): cheap, needs no new sensors. *Or*: from the walks'
   images (sunlit against shaded ground), harder and later.

## Open questions

- How well does the sky's edge in 160 x 90 labels place a neighbour's
  roofline 15-30 m away (a pixel is about 0.4°: 10-20 cm at that range)?
  4.2 answers this.
- Is the canopy's top worth capping (at the bottom plus a crown's typical
  depth, 4 m?), or does an unbounded top shade too much at low sun?
- How far past the boundary do near things end and the far horizon begin
  (20 m? 30 m?)?
- Do the walks' GPS place a site well enough for the sun's azimuth (a
  heading 5° off moves a winter shadow's edge by 0.4 m per metre of
  height)? The walks' GPS headings are good to a few degrees on long walks.
