# Stage 4: sun over the whole site

Status: **Draft** (2026-12-06), for Jacob's decisions. Follows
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
