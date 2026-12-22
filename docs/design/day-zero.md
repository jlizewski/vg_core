# Day zero: a site from public data, and where every value comes from

Status: Accepted (vg_core #74) · D1 and D2 built, D3 in progress · Updated: 2026-12-18

## Summary

A new user should see their yard (house, ground, trees, sun) within a
minute of opening the app, before walking anywhere. Public data can build
that **day-zero site**: the USGS 3DEP lidar and a building footprint from
FEMA's USA Structures, placed by the phone's GPS. Both are US government
data: no share-alike, attribution only. It only has to be good enough. The user then improves it
by drawing, editing and mapping.

That means public data, walks and the user's edits all feed the same layers.
This design settles three things before any code: **where the site's frame
comes from** when there's no walk yet, **what each value records about its
source**, and **which source wins** when they disagree. Then it covers what
gets built and in what order.

## Goals

- A site made from public data alone: the ground, the house (walls and
  roof), the trees as a canopy surface, the surroundings that shade the
  yard, and a sun map over it all. Made on the phone from files the app
  fetched.
- Every value says where it came from (public dataset, walk, the user's
  edit, or inferred), how old it is, and how far to trust it. The app can
  always show what's assumed and what's measured.
- Walks and edits improve the day-zero site without fighting it: they
  override where they know better, and leave it alone where they don't.
- Nothing the user draws on day zero moves when their first walk arrives.

## Non-goals

- **Fetching.** The app downloads the data; vg_core reads files
  ([architecture](../architecture.md#the-rule)).
- **Parcels.** On the back burner: the user draws the boundary.
- **Tying an AR session to the day-zero site** (placing a live run in it at
  the public data's accuracy, with a manual nudge). That's a separate
  experiment (3) and a later phase here.
- **Sites without lidar.** A fallback comes after site 2 (Open questions).

## Background

Experiments on yard10 (reports in vg_ws/reports, 2026-12-11 to 12-16):

| What | Result |
| --- | --- |
| Lidar ground vs our ground | About 5 cm median (p90 14-17 cm) once one height offset is removed; fetched in about a minute (experiment 1) |
| Walk placed against lidar ground + footprint | About 1 m and 1-3°. Needs walls in view; the walks so far saw one face of the house (experiment 7) |
| Skyline from lidar vs our station | Median 2.6° in the southern arc. Trees nearby are too low in the station's view (experiment 8) |
| House from footprint + lidar roof | Gable roof at 18.4° and 18.8°, ridge 6.23 m (lidar 6.16), eaves 4.8 m. Our wall sits 1-1.5 m inside Microsoft's footprint (experiment 9) |
| Footprint sources | FEMA/ORNL USA Structures matched the lidar's roofs better than Microsoft's (overlap 0.81 vs 0.75, centroids 0.36 vs 0.73 m off) and our wall better (0.48 vs 0.86 m inside). One small query per site. The lidar's own outlines matched our wall to 3 cm and caught a low structure both footprints miss, but are ragged (experiment 11) |
| Trees from lidar | The woods to the north mapped well: 24-26 m tops, about 5 m crown base. Single trees can't be told apart in a continuous canopy. Leaf-off, 38% of returns reach the ground. Our walks only see the lowest 2 m of trees (experiment 10) |

What exists in vg_core:

- **Sites** ([pipeline/sites.md](../pipeline/sites.md)). The first walk
  defines the frame (D9).
- **Layers** with evidence, an estimator and edits
  ([guided-mapping.md](guided-mapping.md#layers)).
- The ground layer's **`provenance.asc`**: 1 measured, 2 inferred,
  3 edited, 4 confirmed.
- **Edits win** (D16). Walks after an edit that disagree with it are counted
  in `edit_reviews.csv`.
- The **sun layer** ([sun.md](sun.md)): shades by the surface, walls,
  canopy and skyline.

## Design

### 1. The site frame: east-north-up at an anchor

Today the first walk defines the site frame (D9). A day-zero site has no
walk, so:

- **A day-zero site's frame is ENU at an anchor:** x east, y north, z up, in
  metres. The anchor is the point the user confirms ("this is my yard": the
  GPS fix, or a pin they moved). z is the lidar's height above the geoid
  minus the ground height at the anchor, so the anchor is at z 0.
- **The anchor is stored** (`site.json`: latitude, longitude, the geoid
  height of z 0, the lidar's horizontal and vertical datums). The site's
  geo-reference is then exact, with no GPS estimate needed. This also
  settles "a site-wide geo-reference" from sites.md's list of what's
  missing.
- **The first walk is placed into it** by registration against the public
  layers: lidar ground and footprint walls, GPS as the start
  (experiment 7). Later walks register against the walks, as today. The
  frame never moves, so D9's purpose holds: positions stay put.
- A site started with a walk and no public data works as today.

D9 becomes: *the site frame is fixed when the site is created: ENU at an
anchor for a site seeded from public data, else the first walk's frame.*

### 2. Two bases, and how they're tied

Public data and walks are each precise among themselves, but they're only
known relative to each other to about 1 m and 1-3°:

- the lidar against the footprint: a few decimetres;
- walk against walk: centimetres;
- the walks against the public data: about 1 m (experiment 7).

So the site keeps one transform, **public → walks**: where the public
layers sit relative to the walks.

- **Before the first walk** it's the identity: everything is in the
  public data's placement.
- **When the first walk arrives**, the walk is placed by the GPS-started
  registration, and the transform stays the identity.
- **When a later walk sees more of the house** and a better fit is found,
  the transform changes: **the public layers move onto the walks**. Walks
  never move to fit the public data. Their placements stay as they are, so
  positions measured in the yard keep their centimetre agreement.

Each edit and place records its **basis**: whether it was drawn on the
public layers (on day zero, or on a part of the map only public data
covers) or on walked layers.

- An edit or place drawn on public layers moves with them when the
  transform changes. For example, a bed drawn against the house footprint
  stays against the house.
- One drawn on walked layers stays where it is.
- Places in the yard (AR, by corners) are always walked.

The transform is stored in `layers/public/placement.json`, with its fit and
its history. Every change is logged, so it can be undone.

### 3. What each value records

Every cell and element gets a **source** from one list, shared by all
layers. It extends the ground layer's `provenance.asc`, whose codes 1-4 keep
their meaning, so existing sites read the same.

| Code | Source | Example |
| --- | --- | --- |
| 1 | measured | A walk saw it (with which walks and when, as today) |
| 2 | inferred | Filled from the measured values around it, or covered |
| 3 | edited | The user drew or set it |
| 4 | confirmed | Shown to the user over the camera and accepted |
| 5 | public | From a public dataset |
| 6 | public, inferred | Built from public data by a model, not read from it. For example, a wall dropped from the footprint, or a roof plane through a sparse patch |

With each source go:

- **Which data:** the walk, edit or public dataset id. Public datasets are
  listed once per site in `layers/public/sources.json`: name and version,
  date of the data (lidar flown 2019, leaf-off), fetch date, area,
  licence and attribution text, and the file's content hash.
- **Its uncertainty,** as each layer reports it today. For public data, the
  dataset's own stated accuracy plus the placement's: for 3DEP QL2,
  vertical about 10 cm and horizontal about 1 m; for USA Structures'
  footprints, about 0.5 m (experiment 11: our wall is 0.48 m inside it).
- **Its age:** when the data was captured, not when it was fetched. For
  trees, the season: lidar leaf-off, a canopy station in leaf.

The app shows this as three tiers. Users don't need six codes:

- **Measured:** measured or confirmed.
- **Estimated:** public data or inferred.
- **Yours:** edited.

### 4. Which source wins

The general rule, highest first:

1. **edited**
2. **confirmed**
3. **measured**
4. **public**
5. **public, inferred**
6. **inferred**

Exceptions, where a source is known to see poorly:

| Layer | Public gives | Walks give | Rule |
| --- | --- | --- | --- |
| **Ground** | Lidar ground (1 m cells, re-gridded to the site's) | Measured cells | Measured wins where walks measured. In holes and outside walks' reach, lidar ground beats filled: it's measured, just older and coarser. Walks' ground is aligned vertically to the lidar (offset + tilt, like walks to each other), blended over a few cells at the seam |
| **Structures** | The house from the USA Structures footprint + roof planes; every building nearby as a block (footprint and lidar height). Flat lidar roof points outside every footprint become a building of their own (public, inferred): sheds, garages, additions. A **deck** (flat, 0.5-3 m up, joined to a house) is kept as a platform: a surface places can sit on at its height, with the ground under it covered | Walls from vertical surfaces, traced rooflines | A wall walks measured replaces the footprint edge it matches, so the house is rebuilt with that edge moved. Heights: lidar's eaves and ridge stand unless a station traced them or the user set them. Walks rarely see a roof |
| **Canopy** | Canopy surface: top, crown base, and the share of light through (leaf-off) | Sky evidence from below: the underside where seen | Lidar's top stands. Walks set the underside and add canopy the lidar lacks (new or under 2 m). A walk can't **remove** canopy by not seeing it, only by seeing sky through it (a canopy station). Then it's flagged, not dropped: the tree may have been cut since 2019 |
| **Skyline / surroundings** | Lidar buildings and canopy beyond the boundary, used directly as occluders out to about 100 m | Skyline stations | Within 100 m, the lidar shades as 3D. A station's skyline wins only beyond 100 m, or where the user marks the lidar out of date. Stations see trees too low (experiment 8: 50° against 50-75°) |
| **Boundary** | None (parcels deferred) | Boundary walk | The user's drawn boundary (an edit) wins. A later boundary walk inside it is shown for the user to accept, not applied |
| **Features** | Standalone trees as point elements (top, crown radius) | Posts, lines, blocks | Separate elements. A walk's trunk that matches a public tree updates its position |

Where walks and public data **disagree** (measured ground off by over
30 cm, a wall over 1 m from the footprint, sky seen through lidar canopy), a
`public_reviews.csv` per layer lists it, like `edit_reviews.csv`. Something
there may have changed since the data was flown. The app can ask: "the
lidar shows a tree here; is it gone?"

### 5. Storage

```
garden-site/
  site.json        the anchor, if seeded from public data (frame, datums)
  layers/public/
    sources.json   each dataset: name, version, date, area, licence, attribution, hash
    placement.json public -> walks transform, its fit, history
    input/         the fetched files, cropped to the site's area (kept: rebuilds and re-fits read them)
    ground.asc     lidar ground (site frame, z as above)
    canopy_top.asc, canopy_base.asc, canopy_through.asc  1 m
    buildings.csv  every building: id, outline, its source (USA Structures, or lidar), eaves, ridge, roof planes, source codes
    house.glb      the house model (also part of current/model.glb)
    trees.csv      standalone crowns: x, y, top, radius, base, through
    layer.json     how it was made: settings, vg_core version
```

The other layers read `layers/public/` as evidence, like a walk, with their
`source.asc` or `source` column pointing into `sources.json`.

**Input format.** The lidar crop is stored as a flat binary or LAZ in the
site frame: x, y, z, class, return number, number of returns. The
footprints as GeoJSON. vg_core reads only these: the app does the
downloading and cropping, or hands over EPT tiles as fetched (open
question 3).

### 6. What gets built (vg_core)

Ported from the experiments' Python:

| Piece | From | Notes |
| --- | --- | --- |
| Lidar reader and crop to ENU | exp 7 | EPSG:3857 / UTM to ENU at the anchor; datums noted |
| Ground grid | exp 7 | Ground class mean per cell, holes filled |
| House | exp 9 | Footprint walls + RANSAC roof planes; roof = lowest plane per spot; flat roof fallback (footprint height) under 30 roof points |
| Other buildings | exp 9, simplified | Footprint block, height = p95 of the lidar inside |
| Footprint check and fill-in | exp 11 | Lidar roof points (flat, over 2 m) outside every footprint grouped into extra buildings; a footprint with few roof points inside flagged (gone, or under trees) |
| Canopy | exp 10 | Highest non-building return over 2 m, closed; base p10; through share |
| Standalone trees | exp 10 | Watershed crowns, kept only if isolated (crown under about 6 m radius and mostly bordered by open ground); tops from about 2.5 m, since small yard trees (yard10's dogwood and Japanese maple) are the ones that shade a garden |
| Sun | sun.md | Already shades by surface, walls, canopy; gains the lidar occluders beyond the boundary, and a canopy-through share per season (a range until leaf-on is measured) |
| First-walk placement | exp 7 | Ground + footprint registration, gated walls, GPS start; refused below a fit threshold (the walk is then placed by GPS alone, flagged) |

Command: `vg site seed SITE --anchor LAT LON --lidar FILE --footprints
FILE`. C API: a `vg_site_seed` job, and `vg_site_layers_*` gains the
public layer and the source codes.

Measured on the Pixel 10a before shipping: yard10's area (110 m square,
about 60k points) should take a second or two. The skyline and sun over
the site is the slowest part today.

## Accuracy

- **Every number from public data says so**, with the data's date: "sun
  5.2 h in June (estimated from 2019 lidar, leaf-off; not yet mapped)".
- **The sun map gives a range where trees matter:** canopy solid against
  leaf-off light-through, until a summer canopy station measures it.
- **Placement uncertainty** (public against walks, about 1 m and 1-3°) is
  reported with the public layers. It shrinks as walks see more house
  faces, and the app can say so: "walk along the south wall to line up
  your house".
- **Coverage and data age** go into a place's summary (garden-model.md):
  the share of the place measured, estimated, or neither.

## Alternatives considered

- **Re-anchor everything to the first walk's frame** (D9 as it is). The
  day-zero site would be built in a temporary frame, then moved by the
  first walk's placement. Rejected: every day-zero edit and place moves
  with an error of about 1 m. And a site with no walk yet still needs a
  frame, so this just adds a step.
- **Move walks onto the public data** when the fit improves. Rejected:
  walks agree with each other to centimetres, and with the public data only
  to about 1 m. The less precise side should move.
- **Keep public data in a separate overlay, not in the layers.** Simpler,
  but then the sun map, places and guidance would all need two code paths,
  and the user couldn't edit public values (a tree that's gone).
- **Single trees everywhere.** Splitting a continuous canopy is
  unreliable (experiment 10), and shade only needs the surface.

## Rollout

| Phase | What | Done when |
| --- | --- | --- |
| **D1** | Source codes and `sources.json`; ENU-anchored site frame (`site.json`); `vg site seed` builds ground, buildings, house and canopy from files | yard10 seeded from its geodata matches experiments 9 and 10 |
| **D2** | Sun map over a seeded site (lidar occluders, canopy range); C API for the seed job and the public layer; dashboard shows sources | yard10's day-zero sun map, compared with its walks' sun map and the skyline station |
| **D3** | The app: fetch (lidar and footprints for the area), seed, show the map with the user drawing the boundary; attribution | A new site on the phone shows its house, trees and sun from GPS alone |
| **D4** | First walk placed against the public layers; the public → walks transform; merge rules (section 4); `public_reviews.csv` | yard10's three walks land within experiment 7's numbers; the ground and house merge without seams |
| **D5** | After site 2: fixes, and fallbacks (no lidar, no footprint, old lidar) | Both sites seed and merge |

D1 and D2 don't depend on site 2 and can start now. D3 needs open questions
3 and 4 answered.

### D1, built (2026-12-16)

`vg site seed` ([public_data.hpp](../../include/vg_core/public_data.hpp),
[pipeline/sites.md](../pipeline/sites.md#seeding-from-public-data-day-zero)):
`site.json`, `layers/public/` as in section 5 but for `placement.json`
(D4) and `input/` (the app's, D3), and the source codes 5 and 6 added to
`Provenance`. On yard10 it reproduced experiments 9 and 10 (the same roof
planes; ridge 6.18 m against 6.23; crowns near the yard the same), in 0.6 s
on the PC. Differences from section 6: lidar-only buildings (the deck) and
the footprint check aren't built yet; a seeded site refuses walks until D4.

### D4, the first walk placed (2026-12-21)

`vg site place` ([pipeline/sites.md](../pipeline/sites.md#placing-walks-in-a-seeded-site),
[public_placement.hpp](../../include/vg_core/public_placement.hpp)) places a
walk's AR session against the lidar's ground and the house's footprint.
`vg site add` then accepts the session's walks into the seeded site. This
replaces "a seeded site refuses walks until D4".

The method is experiment 7's, tested on yard11's first run (experiment 23).
With a corner it places to about 0.5 m and 1-3 degrees. Opposite faces
separate the eave from the position. Still to do:
- the public -> walks merge rules and `public_reviews.csv`;
- a session with no corner (a walk overlapping a placed session's map);
- `placement.json` in `layers/public/`.

### Guiding the corner walk (2026-12-22)

The placement needs a wall walk that sees the house's walls in depth: from a
few metres, square on, walking sideways along them. That's also the motion
ARCore tracks best (yard11: the walks jumped 0-1 times, the stations 5-9).
[wall_path.hpp](../../include/vg_core/wall_path.hpp) guides it live, in the
AR session's own world, from the walls its depth has seen so far:
- the next 3 m of ground path, 2 m from the wall, round corners;
- a spot on the wall for the camera, 1.5 m ahead, leading on past the end
  of the wall seen so far (where it would otherwise hold, and the camera aimed
  at it would see nothing new);
- one cue at a time;
- the trail, and whether it has closed a loop round the house.

`vg live path` replays it over a recording, drawing the path, spot and cues
on the camera images (experiment 24, vg_ws/reports). The phone should give
it poses through `PoseJumpFilter` (pose_jumps.hpp). The C API
(`vg_wall_path_*`, version 26) does that itself, and gives the points back in
the tracker's current world. The Record tool's wall-walk step shows them
over the camera, with a top-down inset.

The first guided walks (yard11, 12-22) lost the wall for minutes at a time,
from three things the replays showed:
- the labeller calls a concrete-block footing (and window ledges) ground;
  taken as ground, it lifted the ground at the wall by up to 0.5 m and cut
  the wall's height under the 1.9 m it takes to be wall. Ground-labelled
  depth more than 0.6 m over the walker's feet, or on a surface steeper than
  45 degrees, is now structure, and a ground cell's level is its heights'
  20th percentile, not their mean;
- from 1.5 m, aimed at the spot, the camera sees only about 1.8 m up the
  wall; structure running out of the top of the view counts from 1.5 m;
- the spot held at the end of the wall seen so far, and stepping back to
  look again lost the wall altogether (its side was judged from the way the
  walker was going). The house is now toward the wall last seen beside the
  walker.

### D2, built (2026-12-17)

The sun over a seeded site ([pipeline/sun-and-sky.md](../pipeline/sun-and-sky.md#over-a-seeded-site-day-zero)):
rays through the lidar's ground, the buildings' roofs and the canopy, with
the canopy as a range (crowns solid; leaf-off, as much light through as the
lidar saw). The seed makes it; `vg site sun` remakes it. The C API
(version 16) runs the seed (`vg_site_seed`) and reads the public layers
(`vg_public_layers_*`: anchor, sources, buildings, trees, grids); the
dashboard shows the sources with their attribution, the buildings and the
trees.

Against yard10's walks and station (experiment 12, vg_ws/reports):

| Check | Day zero | Walks or station |
| --- | --- | --- |
| Station, 1.4 m up, a day by month | Crowns solid within about 0.5 h of experiment 8's lidar skyline (June 6.0 h against 6.5; December 5.0 against 5.0) | Station 8.3 h in June, 3.5 in December: in December's leaf-off it sees through the trees |
| Cells clear of the lidar canopy, June | 6.0 h solid, 8.6 leaf-off | 8.8 h walked |
| The same, December | 0.47 h solid, 1.02 leaf-off | 0.84 h walked |
| Cells under the lidar canopy (two thirds of the walked), June | 1.4 h solid, 5.8 leaf-off | 10.4 h walked: the walks don't see the canopy overhead |

So the rays agree with an independent horizon, leaf-off matches what the
walks measured in December, and the public canopy is what the walks lack.
Open question 1 (leaf-on light through) is what the range waits on.

### D3, the plan (2026-12-17)

Two PRs: vg_core reads what the app fetches, then the app.

**vg_core (built on `dayzero/d3-ept`).** `vg site seed --lidar` takes a
folder with a fetched EPT dataset: `ept.json` and the `ept-data/*.laz`
nodes covering the site, decompressed with laz-perf 3.4.0 (Apache 2.0,
compiled into vg_core), cropped to the square, noise and withheld returns
dropped ([ept.hpp](../../include/vg_core/ept.hpp)). The seed keeps its
inputs in `layers/public/input/` (the lidar crop as `lidar.vgl`, the
footprints), so the app deletes what it fetched. `--footprints-name`
names the footprint release in `sources.json`. On yard10, 3DEP's 28 nodes
seeded exactly what the experiments' crop did (the same ground, buildings
and trees), in 1.3 s with the sun.

**Hosting (ours).** Static files behind CloudFront, no server
(experiment 13 in vg_ws/reports):

- `footprints/latest.json` → `footprints/<release>/manifest.json` and
  tiles `tiles/{floor(lat*100)}/{floor(lon*100)}.geojson.gz` (0.01°;
  outline, `BUILD_ID`, `HEIGHT`, `IMAGE_DATE`; a building in every tile its
  box touches; 404 for none). Release 2026-12-17 has Pennsylvania; the rest
  of the US follows.
- `lidar/latest.json` → an index of 3DEP's EPT projects per 1° cell (name,
  EPT URL, year, bounds, simplified boundary), from USGS's project list:
  the app needn't fetch that list's 8.8 MB.

**The app.**

1. **Where.** A GPS fix (a one-shot location from the capture plugin);
   the anchor is where the user stands, near the house.
2. **Lidar.** The index cell's projects whose boundary holds the anchor,
   newest first; walk the EPT hierarchy for the nodes covering the square
   (about 3 pages), fetch them into a temporary folder. A project with no
   nodes there: try the next.
3. **Footprints.** `latest.json`, the manifest, the tiles under the square
   (usually one, about 12 kB); repeats dropped by `BUILD_ID`; one GeoJSON.
4. **Seed** (`vg_site_seed`, C API 16) with the project's name and year and
   the footprint release, then delete the fetched files.
5. **Show** the house, trees and sun map; the sources' attribution on the
   map (from `vg_public_layers_datasets`); the boundary drawn by the user.

Done when a new site on the phone shows its house, trees and sun from GPS
alone (yard10, from the yard).

The app part is vg_flutter #34 and #35: it seeded yard10 on the phone
(2026-12-18).

### D3, the boundary over an aerial image (2026-12-18)

On the phone the seeded square, centred where the user stood, didn't match
the yard. Jacob's call: show an aerial image first, draw the yard's
boundary on it, then fetch and seed around that boundary.

- **Imagery.** USGS's National Map: "Map services and data downloaded from
  The National Map are free and in the public domain. There are no
  restrictions", with a credit line asked for. Its basemap tiles stop at
  zoom 16 (2.4 m a pixel); the NAIP image service
  (`imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer`,
  `exportImage`) cuts any box at 0.3 m a pixel from 0.6 m NAIP, in Web
  Mercator. One image a site: yard10's is NAIP 2022-05-09, 200 m square,
  about 200 kB as PNG. Its placement is NAIP's, a metre or two (roofs lean
  too): on yard10 it sits about 1.5-2 m west and north of the footprints and
  the lidar (experiment 15).
- **vg_core (this part).** `vg_site_seed` takes `--boundary
  "LAT,LON;..."`: checked (3 corners or more, no crossing, at least 1 m², inside
  the seeded square), it becomes the site's boundary
  (`layers/boundary/boundary.csv`, every vertex `edited`), kept as drawn in
  `input/boundary.csv`, and the sun is sampled inside it instead of within
  30 m of the anchor. `--imagery FILE --imagery-bounds S,W,N,E` (with
  `--imagery-name`, `--imagery-captured`) keeps the image
  (`input/imagery.png|jpg`, `imagery.json` with its site-frame extent, a
  `sources.json` dataset with role `imagery`); `vg_public_layers_imagery`
  reads it (C API 17).
- **The app (next).** The GPS fix; the image and the lidar around it; the
  user draws the yard, switching between the views below; the anchor is the
  boundary's middle and the square its reach plus a margin for what shades
  it (30 m, at least the 55 m default); then the seed, from what's fetched
  (more only if the drawing reaches past it), with the boundary and the
  image.

### D3, the views to draw over (2026-12-18)

The aerial image is leaf-on, and the crowns hide much of a yard and the
landmarks its boundary follows. Jacob's call: let the user switch between
the image and the lidar, with and without the crowns (experiment 16).

- **The views.** `render_public_views` (`vg_core/public_views.hpp`) grids the
  lidar at 0.5 m and hillshades it (light from the northwest, heights
  doubled), tinted: the ground pale, buildings terracotta, what's low grey,
  crowns green by height. `lidar_crowns.png` is the top surface;
  `lidar_bare.png` keeps the ground, the buildings and what's under 2.5 m
  over the ground (hedges, fences, sheds; a low return needs 3 low
  neighbours, so a lone branch doesn't count). Both are RGBA, north up in Web
  Mercator over the image's bounds, so the app swaps one for another;
  transparent over 3 m from any return.
- **Buildings.** Lidar classed building (6) or vegetation (3-5) is taken as
  classed. yard10's collection has only ground (2) and unclassified (1), so
  the returns within 1 m of a footprint are the building's; a shed that's
  missing from the footprints and is over 2.5 m goes with the crowns.
- **Where.** `vg_public_views` (C API 18) renders them from the fetched lidar
  and footprints before the seed, for drawing; a seed with an image keeps
  them beside it in `layers/public/` (from the lidar it kept, so transparent
  past the seeded square), read with `vg_public_layers_imagery`. The PNGs are
  written by vg_core_io (`vg_core/io/public_views_io.hpp`); vg_core has no
  image library. yard10: 668 x 665 px over 200 m from 157,000 returns, under
  1 s.
- **Later.** Line the image up with the footprints (shift it by how its
  roofs sit against them) so a boundary drawn on it lands where it should;
  D4 decides how a drawn boundary and a boundary walk merge.

### D3, paved ground (2026-12-18)

Jacob's call: mark driveways and streets from public data, as ground no one
plants (experiment 18).

- **What tells.** NAIP's near-infrared band: its vegetation index
  NDVI = (NIR - red) / (NIR + red) is 0.25 or more on yard10's lawns and trees
  (0.43 for lawn in shade) and 0.00-0.07 on asphalt, concrete and pavers.
  Colour alone (bright and not green) found the same drives but loses lawn in
  shade; the lidar's intensity doesn't part pavement from lawn here; OSM has
  no driveways round yard10.
- **The rule** (`find_public_paved`, `vg_core/public_paved.hpp`), on 0.5 m
  cells: NDVI under 0.12, red and green bright enough to be seen (0.25),
  over 1 m from a footprint (roofs read low too), no lidar canopy over it,
  and in a patch of 4 m^2 or more after closing one-cell gaps and dropping
  specks. Trees in bloom read low as well: yard10's dogwood, pink in the
  May image, is kept out only by the lidar's canopy.
- **Placing the image.** It's moved onto the footprints first: searched
  6 m each way in 0.5 m steps for where its roofs contrast most with the
  ground 0.5-2.5 m round them. yard10: 4 m east and 1 m south, against
  1.5-2 m by eye (experiment 15); building by building the best shifts
  scatter (roofs lean, footprints are approximate). The shift is kept in
  `paved.json`; a boundary drawn on the image doesn't move with it yet.
- **Where.** `vg_site_seed`'s `--infrared FILE` (with `--infrared-name`,
  `--infrared-captured`): the same bounds as `--imagery`, which it needs,
  as USGS's image service exports with `bandIds=3,0,1` and no rendering.
  Kept as `input/infrared.png|jpg` (role `infrared` in `sources.json`);
  `config::seed_site` decodes it (vg_core_io) and writes `paved.asc` and
  `paved.json`; read with `VG_PUBLIC_GRID_PAVED` (C API 19). yard10:
  1,389 m^2 in 22 patches over the 110 m square.
- **What it gets wrong.** Pavement under leaves is missed (the image sees
  the leaves). Anything bare and bright is taken for paved: a trampoline,
  a bare path, pale gravel. Dark soil and mulch mostly stay out, but a
  pale bed could be marked. The user fixes these in the app.

### D3, tree colours (2026-12-18)

Jacob's ask: yard10's dogwood and Japanese maple, south of the house, are
pink and red; show them so (experiment 17, part 4).

- **The rule** (`public_tree_colours`, `vg_core/public_colours.hpp`): the
  median of the aerial image within 0.7 of each crown's radius, on a 0.3 m
  grid, with the image moved as the paved ground placed it (not moved
  without the infrared). A crown stands out (`distinct`) unless it's nearly
  grey (HLS saturation under 0.18) or its hue is 40-170 degrees (greens and
  olives); 5 samples at least, else no colour.
- **Where.** `config::seed_site` writes `tree_colours.csv` whenever the
  `--imagery` it kept decodes (an image that won't only skips the colours);
  `load_public_layers` puts them on `PublicTree`, and the C API on
  `vg_public_tree` (C API 20). yard10: 2 of 46 crowns, the maple at
  (2.5, -18.5) (0.40, 0.23, 0.29) and the dogwood at (-7.5, -13.5)
  (0.75, 0.60, 0.62).
- **What it means.** One day's colour: the image's date (May 2022 for
  yard10) goes with it. A tree in bloom that day reads as its blossom; one
  leafing out later reads as whatever was under it. The app should tint only
  the distinct crowns and say when the image was taken.

### D3, the site as a 3D world (2026-12-18)

Jacob's call, after the paved ground worked on his phone: the app is
reframed round the 3D world of experiment 17 (prototypes/world_spike); the
walk-mapping screens go, and the 2D map's layers (sun, sky view, paved,
boundary) are shown over the yard from a top-down camera.

- **What vg_core gives** (`build_public_world`, `vg_core/public_world.hpp`):
  the world experiment 17's script made, built from the seeded layers so
  the app doesn't need Python or its own geometry. The site's ground; each
  building as clean minimal geometry (the outline simplified to 0.4 m,
  walls to the roof, one flat polygon per roof plane where it's the
  lowest, so gables come out right); each tree's foot, height, radius and
  where the crown starts (35% of the height without one), and its colour
  only if it isn't green; the boundary.
- **Past the site** (`far_ground`): the ground 600 m each way in 5 m cells,
  from the lidar's coarse levels (`--world-lidar DIR`, a fetched EPT folder;
  the depth-10 nodes round yard10 are 98 files, 35 MB). Ground returns are
  averaged per cell and gaps filled from their neighbours; the view keeps
  it featureless and fogged.
- **Where.** `config::seed_site` writes `layers/public/world.json` last,
  from the layers as written (the trees with their colours). C API 21.
  yard10: identical to experiment 17's world for the site, buildings (11,
  21 roof faces), trees (46, two coloured) and boundary; the ground past it
  within 1 cm (median), 2.75 m at worst on the 600 m edge, where the two
  projections put returns in neighbouring cells.

### D3, the soil and the hardiness zone (2026-12-19)

Two facts about the site as a whole, for an info panel beside the world.

- **Hardiness zone.** The 2023 USDA Plant Hardiness Zone Map's grid (PRISM,
  Oregon State University, for USDA-ARS): the mean annual extreme minimum
  (°F, 1991-2020) per 30-arc-second cell. vg hosts it unaltered as 1-degree
  tiles on its CloudFront (`zones/<release>/cells/{lat}/{lon}.json.gz`, 971
  tiles, 36 MB; `reports/scripts/zone_tiles.py`); the app fetches the one
  round the site, the seed (`--zone`) reads the value at the anchor and names
  the zone as USDA does (1a from -60 °F, 5 °F a half zone). yard10: -2.13 °F,
  6b. The grid's terms ask for both logos on a map made from it; the app shows
  the zone as text, with the attribution.
- **Soil.** USDA's soil survey (SSURGO), through NRCS Soil Data Access (SQL
  over HTTPS, no key): the map units under the drawn boundary, their share of
  it, their components and horizons, and the units' ratings (drainage,
  depth to bedrock and the water table, flooding, water held for plants). The
  app sends the queries and passes the answers to the seed (`--soil`), which
  keeps them and writes `soil.json` with a summary of the map unit covering
  most of the site: the topsoil's pH and texture, the pH and most clay in the
  top 50 cm (experiment 19). The survey maps soils in units of an acre or
  more, so this is the land's native soil, not a map of the yard; a built
  lot is often graded or filled (yard10's unit is "very steep", the yard 6%).
- **Where.** `config::seed_site` via `PublicSeedInput::soil` and `zone`
  (`vg_core/public_soil.hpp`, `public_zone.hpp`); both in `sources.json`
  (roles "soil" and "zone"). Either is skipped, with a line in the log, if
  it can't be read: the seed doesn't fail for them. C API 22.

### The frost dates (2026-12-20)

The first part of the garden calendar: when the last spring frost and the
first fall frost come.

- **Source.** NOAA NCEI's U.S. Climate Normals 1991-2020 (annual/seasonal, by
  station): for 7,305 stations, the last spring and first fall freeze dates
  at 36, 32, 28 and 24 °F, each at 10 to 90%, the growing season between
  them, and the chance of reaching each at all. A U.S. Government work, no
  restrictions. vg hosts it as 1-degree cells on its CloudFront
  (`frost/<release>/cells/{lat}/{lon}.json.gz`, each with the stations
  within a degree, 1,630 cells, 9.8 MB; `reports/scripts/frost_tiles.py`).
- **Which stations.** Stations a few kilometres apart differ by weeks: round
  yard10 the five within 18 km put the median last 32 °F frost from April 5
  (a river lock) to May 2 (a valley town). So the site takes the median of
  the five nearest within 40 km (or the nearest within 100 km if none is
  nearer), and `frost.json` keeps each station's own dates to show the
  spread. No correction for height or slope yet: a hilltop yard is often
  milder than a valley floor, a hollow colder.
- **Where.** `config::seed_site` via `PublicSeedInput::frost`
  (`vg_core/public_frost.hpp`); role "frost" in `sources.json`; skipped, with
  a line in the log, if the cell can't be read or no station is near. C API
  23.

## Decisions (accepted with #74)

1. **The site frame for a seeded site is ENU at an anchor** (amends D9).
   Recommended.
2. **When public data and walks disagree on placement, public data moves.**
   Edits and places drawn on public layers move with it. Recommended.
3. **Source order: edited > confirmed > measured > public > public inferred
   > inferred**, with the exceptions in section 4 (lidar canopy tops stand;
   lidar beats a filled hole; lidar occluders within 100 m beat a
   station's skyline). Recommended.
4. **The app shows three tiers** (measured, estimated, yours), not the six
   codes. Recommended.

## Open questions

1. **Leaf-on light through.** Leaf-off is 38% at yard10. Leaf-on needs a
   summer canopy station; until then the sun map shows a range.
2. **No lidar, or old lidar.** 3DEP covers most of the US, but its age and
   density vary. The fallback could be the footprint's height and a flat
   ground, with no trees until mapped. Decide after site 2.
3. **Fetch.** Answered (2026-12-17), see D3: the lidar from 3DEP's EPT on
   AWS (28 LAZ nodes, 8.9 MB for yard10), read by vg_core; the footprints
   from our own tiles of FEMA's state downloads. The USA Structures service
   the experiments queried is Esri's Living Atlas copy, whose terms are
   unclear for an app without an ArcGIS account (experiment 13).
4. **Licences.** Answered (2026-12-17): 3DEP is public domain. FEMA's
   USA Structures downloads say use and access constraints: none; the
   Living Atlas item says CC BY 4.0, and data.gov a US government work. We
   take CC BY 4.0, the stricter: attribute FEMA and ORNL and say what we
   changed. Microsoft's footprints (ODbL) are not used. **Outside the US**
   neither exists: a later question.
5. **How far out the public data goes.** 110 m square was enough for
   yard10's shade (the tall trees are 10-30 m off). Taller surroundings or
   hills could need more: perhaps a coarse terrain horizon from the 3DEP
   10 m DEM beyond the lidar crop.
