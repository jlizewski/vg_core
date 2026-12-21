# Stage 3: structures

Status: **Accepted** (2026-12-05: the six decisions as recommended); 3.1-3.4 built. **Part 2, the rework after yard7: Accepted** (2026-12-11, the five decisions as recommended; S1 and S2 built, below). Follows
[guided-mapping.md](guided-mapping.md) (step 4, "Structures", and rollout
stage 3), with what the yard's data says about it.

## Summary

Structures are what stands in or at the edge of the site and is too tall
for the phone's depth to map: the house, a garage, a shed, a tall fence or
wall. They matter for the sun (they cast most of the shade near them), for
what's buildable, and as relocalization landmarks that don't change with
the seasons. Depth sees their base to about 3.5 m up; their tops are beyond
it, but their outline against the sky is easy to see and segment.

The plan in guided-mapping.md was: a footprint from the ground layer's
covered regions, stations chosen from it, the user tracing the roofline from
each, and the footprint extruded to the traced height. The yard's data
says that's half the picture: **its structures stand at the boundary, not
inside it**. So this plan adds a second kind, the **facade** (a wall's line,
with the height of what stands on it along its length), and makes it the
first one built, since it's what the yard has.

## What the yard's data says (2026-12-05)

- **No free-standing structure inside the boundary.** The ground layer's
  covered regions are all small: the largest is 1.6 m² (2.1 × 1.8 m, a bed
  or a pile) in `yard-guided`, 0.3 m² in the 12-05 `yard`. 126 and 52 of
  them: beds, chairs, compost, not structures to extrude.
- **The structures are at the edge.** 79 of the 189 points of
  `yard-guided`'s boundary are on a *structure* edge (a covered cell: a
  wall, a fence, a hedge); the rest is where the seen ground ends.
  About 19 m² of the site's cells are labeled structure (829 cells), in a
  line along the edge: the house wall and the fences.
- **Their tops are in view, against the sky.** Every walk has sky in most
  frames (`sky_frames`: 977-1423 of 1016-1524 depth frames per walk), and
  the segmentation's structure class is moderately consistent between
  frames (`label_consistency_structure` 0.37-0.61). Structure against sky is
  the reliable boundary (semantics.md); structure against tree isn't.
- **What's beyond the boundary** (neighbors' houses and trees) belongs to
  the skyline (stage 4), not to structures: it's never walked near.

## Two kinds of structure

| Kind | What it is | Where it comes from | In the yard |
| --- | --- | --- | --- |
| **Facade** | a wall's base line in the site frame, and the height of what stands on it along its length (a roofline profile: eaves, gables, a fence's top) | the base: the semantic map's structure cells (3.1: the boundary's structure stretches are mostly fences); the height: traced from stations | the house wall, the fences |
| **Footprint** | a closed polygon, extruded to a height with a roof profile | a big covered region of the ground layer, refined by the vertical surfaces at its edge; the height: traced from stations on one or two sides | none (a shed or garage elsewhere) |

A facade is what's seen of a structure from the site: one face. For the
sun, that face's height along its line is what decides the shade cast into
the yard; how deep the building runs behind it matters only for low sun
from behind it, when the yard is in its shade anyway. A facade can later
become a footprint's side if the rest is seen (or entered).

Open structures (a deck, a pergola, a carport, a trellis) fit neither:
entered by the user (a shape from a short list, sized on the overlay), as
guided-mapping.md says, later.

## How the height is measured

At a station, the user points the camera at the structure and pans along
its top. In each frame:

1. The segmentation's **structure/sky boundary** (the topmost structure
   pixel under sky, per image column) gives rays from the camera.
2. Each ray meets the **facade's vertical plane** (its base line, from the
   site's map, extruded upward): that's a point of the roofline in the site
   frame. The base line is within depth's reach (the wall's bottom metre or
   two is in the 3D map), so the distance to it is measured, not guessed.
3. Points from many frames are combined per metre along the base line
   (robust: median), each with its uncertainty, into the height profile.

The error: an elevation error δ at a horizontal distance d gives d·δ in
height (1° at 6 m: 10 cm), and an error ε in the base line's distance gives
ε·tan(elevation) (20 cm at 45°: 20 cm). Standing back about as far as the
structure is tall (45°) balances them; that's where stations go. The
estimate per metre reports its spread, and the number of frames and
stations it came from.

**Tracing** is the user panning along the top while the app draws the
roofline it's found so far over the camera (green where it's sure, a gap
where it isn't), until the line is complete. Nothing to tap: the
segmentation does the picking; the user only aims. A fallback for when the
segmentation fails (structure against a tree): the user drags the line on
the frame.

Everything a walk already records can be used too: walks see the house's
top in many frames (they're looking down at the ground, but not always), so
a profile can be made from the walks alone, offline. That's the first thing
to try (3.1): it needs no new recordings, and it says how good the
segmentation's boundary is before a station is designed around it.

## 3.1: rooflines from the existing walks (2026-12-05)

`vg roofline <site> <out> --recordings DIR`: each walk replayed; per frame
and image column, where structure meets the sky's lowest edge (structure
within 3 pixels under it: a fringe of tree or unknown pixels often lies
between), a ray into the site; where it meets a wall's base (the first
structure cell of the site's semantic map along it), the roofline's height
there above the ground layer. On `yard-guided` (five walks, 11-18) and the
12-05 `yard` (three relocalization walks with labels; the 12-04 walks had
none):

- **The walks rarely look at a structure's top.** Labels are 160 x 90 (the
  depth image's). Sky is in 10-20% of the 11-18 walks' frames (42% of a
  12-05 walk's): the camera looks down, as the tilt gauge asks. Per walk,
  128-289 image columns have structure under the sky's edge (781 and 639 on
  the 12-05 walks), against 26-94 with tree (2231 and 823 on 12-05: trees
  make most of the yard's skyline).
- **The heights are right where they can be checked.** Most hits on the
  11-18 walks are fence tops (0.6-1.4 m), which depth maps too: against the
  site's feature heights at the same place, the rooflines are unbiased
  (median -0.01 m) and off by 0.31 m (median; 0.21 m within 5 m of the
  camera, 0.70 m at the 90th percentile; 402 hits). Walks agree with each
  other to 0.1-0.3 m where several saw the same 2 m of fence.
- **The house's top was seen by one walk only**: 3.2-4.7 m, 7-14 m away
  (a 12-05 walk that looked up more), so nothing to check it against yet;
  there the rooflines are a metre above depth's features, as they should
  be (depth only reaches the wall's lower part). Jacob's hand-measured
  eaves are the check.
- **The boundary's structure stretches are the wrong base.** They're mostly
  fences: rays to the house's roofline cross the boundary elsewhere (with
  the whole boundary as the base, 799 of a walk's 938 rays met it; with its
  structure stretches, 38). The semantic map's structure cells work: the
  base is where the ray first meets one.

So: the method works (unbiased, 0.2-0.3 m near), but tall structures need
stations (3.3-3.4) to be seen at all, and a facade's base comes from the
semantic map's structure cells (and the 3D map's vertical surfaces), not
from the boundary.

## 3.2: the structures layer (first part, 2026-12-05)

Built: roofline rays as evidence (`rooflines.csv`, written with each walk
built from a labeled recording), facades from the semantic map's structure
cells (straight runs, longest first), heights per 0.5 m stretch (traced,
else depth, else unknown), `vg site structures` (and `vg site ground`), and
the facades on the dashboard's map colored by height. On `yard-guided`
(its five walks rebuilt for their rays, 1028 of them): 21 facades, 16 of
them on the boundary's structure edges (the fences, 1.0-1.6 m tall); of
their 0.5 m stretches, 23 traced, 104 from depth, 33 unknown. Where both
exist, the traced heights sit 0.29 m below depth's (median; 0.32 m apart,
most of it one fence), about the spread 3.1 found.

**The second part (2026-12-05)**: the facades stand in the site's 3D model
(`current/model.glb`, a `structures` part: each stretch a wall of its
height on the ground, warm grey where traced or edited, lighter where from
depth; unknown stretches aren't drawn), and two edits, kept in
`layers/structures/edits.csv` with the others' ids: **structure_height**, a
line along a wall with a height at each point (`x y h`; the stretches of
facades running within 30 degrees of it, whose middles are within 0.75 m,
take its height there, interpolated: a gable can be drawn as a line rising
along the wall), and **not_structure**, an area (stretches in it are left
out, and a facade with none left goes: a hedge, a mislabeled bed). Edits
win over the walks. `vg site edit`, and the dashboard's edit menu (with a
height box). Not yet on the phone (the C API's edit kinds are the ground's
and the boundary's). Noticed: a fence two cells thick can be found as two
facades side by side (f1 and f3 on `yard-guided`); an edit along it sets
both, but merging them is a follow-up.

## 3.3: stations (2026-12-05)

`plan_stations()`, run with the layer (`layers/structures/stations.csv`; on
the dashboard's map, orange: the spot, a dashed line to the stretch it
looks at, an arrow the way to face, and how far up to look). A station is
planned for each run (up to 6 m, at least 1 m) of a facade's stretches that
are **unknown**, from **depth** at 2 m or more (depth may have stopped
short of the top), or **doubtful** (traced by one walk only, or spread
over 0.5 m between quartiles). It stands about as far back as the stretch
is expected to be tall (its height, or 4 m when unknown; 3 to 8 m), on the
facade's side with the site's measured or filled ground, shifted up to a
metre along the facade or nearer or farther if that spot isn't walkable;
runs no spot fits get none. Ordered unknown first, then depth, then
doubtful, longer runs first; at most 20.

On the copy of `yard-guided`: five stations, all for short facades of
unknown height at or past the boundary's corners (1.5-2.8 m long), 4 m
back, looking up 32°. Its walks never mapped the house's wall as a facade
(the house's top was seen by one 12-05 walk only, 3.1), so the house gets
stations once a walk has gone along its wall.

## 3.4: on the phone (core, 2026-12-05)

`LiveRooflines` traces the facades live, in the world frame of the AR
session being recorded (placed as live guidance is: by a walk of that
session in the site, or by relocalization): each frame's roofline rays,
crossed with the layer's facades as they come; per stretch, the heights so
far. It's feedback for drawing the roofline over the camera; the evidence
that counts is the station's recording, added to the site as a walk. The C
API (version 5) has it as `vg_structures_*`: the stretches with their
base lines in the session's world, the layer's height and source and the
live trace, and the stations (where to stand, which way to face, how far up
to look), for the app's station step.

## The structures layer

As every layer (guided-mapping.md, *Layers*):

| Part | Structures |
| --- | --- |
| **Shape** | elements: facades (base polyline, height per 0.5 m along it, roof profile) and footprints (polygon, height, roof profile); each with an id the user can name |
| **Evidence** | per session: the roofline points it traced (per frame, with the station), and the base it used; never replaced |
| **Estimator** | robust height per segment over all evidence; base lines from the boundary's structure stretches and the features' wall lines, merged; footprints from covered regions over a size (10 m²?) |
| **Uncertainty** | per segment: the spread and how many frames and stations; a segment never traced is *unknown* (a guidance target) |
| **Guidance** | stations: where to stand to see an unknown segment's top with sky behind it, about as far back as it's tall, and which way to look |

Files: `layers/structures/` (structures.csv: elements; profile.csv: heights
per segment; evidence/: traces per session), on the dashboard's map
(facades as lines colored by height, unknown segments dashed) and in the 3D
model (extruded, with the profile). Edits: set or adjust a segment's
height, split or join facades, mark one not a structure (a hedge: that's a
plant, stage 4's canopy).

## Rollout

| # | Task | Done when |
| --- | --- | --- |
| 3.1 | **Rooflines from existing walks**, offline: the structure/sky boundary per frame, onto the boundary's structure stretches' planes; a height profile per facade from each walk | Profiles from different walks and days agree (to 30 cm?), and agree with a few heights Jacob measures (the eaves, a fence) |
| 3.2 | **The structures layer** in core: facades from the boundary and features, the estimator, evidence, edits; `vg site structures`; on the dashboard's map and in the 3D model | The yard's facades with heights from its walks, on the dashboard; edits work |
| 3.3 | **Stations**: guidance for unknown or doubtful segments (where to stand, which way to look) | Stations for the yard's facades on the dashboard's map, each seeing its segment |
| 3.4 | **Phone**: the structure station step (a session type that already exists), live tracing over the camera, the extruded facade confirmed on the overlay | In the yard, the house's facade traced from two stations, confirmed over the camera |
| 3.5 | **Footprints**: free-standing structures from big covered regions, stations around them, extrusion | On a site with a shed or garage (not the yard): its footprint and height |
| 3.6 | **Into the sun map**: structures cast shade (with the skyline, stage 4) | The sun map shows the house's shade moving across the yard |

3.1 needs no phone and no new walks: it can start now.

## Decisions for Jacob

1. **Facades first** (recommended): the yard has no free-standing
   structure, and its edge has the house and fences. Footprints (3.5) wait
   for a site with a shed or garage. *Or*: footprints first, as planned,
   with a test site elsewhere.
2. **What counts**: the house, a garage or shed, walls and fences over
   about 1.2 m (lower ones the 3D map already has whole). Hedges are
   plants (the canopy's job), even when they bound the site. Neighbors'
   buildings beyond the boundary go to the skyline (stage 4), not here.
3. **Tracing by segmentation** (recommended): the user aims and pans; the
   structure/sky boundary picks the line; dragging the line by hand only
   as the fallback. *Or*: always by hand (slower, needs no model).
4. **The accuracy target**: heights within 30 cm at the eaves (a 30 cm
   error moves a shadow's edge about 30 cm at 45° sun): good enough for
   planting, not for building. A few heights measured by hand (a tape to
   a fence top, the eaves from a ladder or the house's plans) are the check.
5. **Roof shape**: the profile along the facade (eaves, gables, steps) only;
   the roof's slope away from the facade isn't measured (it shades the
   yard only when the sun is behind the house). *Or*: a pitch per roof,
   from a station at the side (harder, later).
6. **Order against stage 4**: structures (3.1-3.4), then the skyline and
   the sun map together (3.6 with stage 4) (recommended): the sun map needs
   both, and the skyline reuses the station step 3.4 builds.

## Part 2: the rework after yard7 (Accepted, 2026-12-11)

### What yard7 showed

yard7 (2026-12-11) was the first site mapped with a structure station in
the yard: a landmark, the boundary, a ground fill and a skyline station in
one AR session; then, in a second, a relocalization walk and a structure
station. Jacob: "very confusing: trying to follow text prompts to a
physical location", and the run looked messy.

- **The wall lines come in pieces.** Facades are straight runs of the
  semantic map's structure cells: 36 of them, 5 under 2 m long, some
  doubled (a fence two cells thick), cut into 321 half-metre stretches: 75
  traced, 151 from depth, 95 unknown. That's the mess more than anything:
  every later step (heights, stations) works per fragment.
- **20 stations**, each a spot to walk to, told in text. Finding a spot
  from "4 m back, facing south-west" is hard; the minimap was not up.
- **The station was placed wrong**, by a bug, now fixed (vg_core #64): the
  landmark placement Jacob confirmed was overruled when the step was added
  by a search 14 degrees and 2.4 m off, and the station followed it. Placed
  right, the impossible 10.1 m wall goes (the tallest is then 8.4 m), but
  the facades are as fragmented (38).
- **Standing and looking up is the weakest moment for tracking** (the
  camera sees sky and a plain wall). On yard7 the landmark's fixes held
  steady over the station's 2.5 minutes, so it coped; walking with the
  camera on the wall and the ground is still the safer way to record.

So: get the walls right first, from what depth sees well, then the tops;
and show the user where to go on the map and over the camera, never in
words alone.

### The proposal

Jacob's idea (2026-12-11): scan what depth can reach (within 5-6 m),
for a strong base, then carve the top from the skyline. Made into one step:

1. **A wall walk.** The user walks along a structure 2-4 m out, the phone
   level or a little above (the tilt gauge's band for this step: 0-20
   degrees up), so each frame has the wall from the ground to about 3.5 m
   in depth's reach and its top against the sky above. Guidance:
   - the path to walk (a line along the wall, 3 m out) on the **minimap**,
     with where the user is, and as a **ribbon on the ground over the
     camera** (the boundary's overlay drawing, 2.6);
   - the panel shows how much of the wall's length has been seen in depth
     and how much of its top against the sky, as two bars;
   - walking keeps tracking healthy (moving, with texture in view), unlike
     standing still pointing up.
2. **Walls from vertical surfaces, not labels.** Per walk, from its 3D
   map: columns of occupied voxels rising 1.5 m or more from the ground
   (depth sees that much of a wall within 5-6 m) are wall cells; straight
   lines fitted to them (RANSAC), merged across walks (collinear within
   0.3 m and 10 degrees; gaps under 1 m bridged), meeting at corners. The
   semantic label only confirms: a hedge is vertical too, but plant. Where
   walls close (or close against the site's edge), a **footprint**. The
   feature layer's *line* elements (fences, walls: built in stage 2) are
   the starting point.
3. **Heights by carving.** Every ray from the camera that reaches the sky
   says the space along it is empty; rays that end at the structure's top
   say where the solid begins. Per facade, a grid in its vertical plane
   (0.25 m along, 0.25 m up): cells any sky ray crosses are empty; the top
   at each column is the highest cell no sky ray crossed, with its
   uncertainty from how many rays and how wide a spread of angles bound it.
   Over a closed footprint, the same in 3D gives the roof's shape (gables,
   set-back roofs): the visual hull, as the canopy is carved now
   (`sky.hpp`'s `SkyEvidence`). A walk along the wall gives rays from many
   positions, which is what carving needs (one spot gives one ray per
   direction).
4. **Stations fill gaps** only: where the walk couldn't see the top against
   the sky (a tree behind it) or couldn't walk along (a fenced side). A
   station is a **target on the minimap** and a **marker standing on the
   ground over the camera** (a post where to stand, an arrow which way to
   face), with the distance to it in the panel; never just text. (Jacob's
   idea, 2026-12-11; it suits every station: skyline and canopy too.)

What stays: the facades as the layer's shape, heights per stretch, edits
(`structure_height`, `not_structure`), live tracing over the camera (now
during the walk), the 3D model, the sun map's use of it.

### S1, first look (2026-12-11)

A prototype on the sites we have (yard, yard2, yard6, yard7), from the
walks' 3D maps (`voxels.ply`, each placed in the site), not the 2D height
maps (which keep a cell's top, and stop where the ground map does: the
walls stand just past it, so the grid is widened 3 m, the ground there the
nearest known):

- **A wall cell**: 1.2 m or more of the column between 0.5 and 4 m over the
  ground occupied, not labeled plant or tree.
- **Walls appear only where a step looked at them.** yard6's east side
  (where its structure station and landmark capture looked) has long clean
  walls; the sides only walked past, looking down as the tilt gauge asks,
  have none: 49-255 wall cells on yard, yard2 and yard7 against 488 on
  yard6. The walks we have can't map walls; the wall walk is what's needed.
- **Free-fitted lines cut across the bands** (a wall seen from two walks,
  slightly apart, is a band 0.5-1 m wide): diagonals.
- **Square corners fix that**: the site's dominant wall direction (the one
  whose projection makes the wall cells' histogram peakiest), walls only
  along it and at right angles, each the centre of a histogram peak, split
  at gaps over 1 m. On yard6: 9 walls, the two longest 6.3 and 5.0 m,
  meeting square, along the bands; against 60 facades from the label cells
  (the layer's limit), the longest 14.3 m across the patio's pavers.
- Walls that aren't square to the house (a fence at an angle) would need a
  second direction, or free fitting once the bands are thin: open.

### S1 and S2 built, on three free walks along the house (2026-12-11)

Jacob recorded three free walks along yard7's house (13.6, 21.9 and 3.3 m,
one AR session, placed in yard7 by its landmark), and measured by tape
(`vg_sites/archive/free-walks-12-11/tape.md`): eaves 4.27 m, ridge 5.49 m, the
deck's floor 1.7-1.8 m and its railing about 3.05 m, a chain-link fence
1.22 m. What that showed, and what's built:

- **Walls from the 3D map** (`wall_columns()`, `find_walls()`): the
  walks' occupied voxels, per map cell, as which 0.1 m bins from 0.5 to 6 m
  over the ground hold something (the grid widened 3 m past the ground
  layer, where the walls stand); wall cells 1.2 m full and not plant;
  walls square to the site's dominant direction, each a histogram peak's
  band, cut at gaps and where the kind changes. On the walks: the house's
  walls and the deck's edges, 5 facades; on yard7 as a whole 4 (38 from
  the label cells before), yard6 4 (60).
- **Wall or raised**: a deck is open under its floor (posts), then full to
  its railing: its column fills less under 1.5 m than 1.5-2.5 m, and little
  over 3.2 m. Right on a synthetic deck; on the yard's, the shares sit near
  the threshold (one of its edges raised, the other not): to tune when it
  matters (the sun treats both as walls for now).
- **The eave from depth.** The free walks' depth reached the eaves from
  2-3 m away: the highest voxels near the house's wall 4.0-4.7 m, the
  deck's 3.2 m. Depth's top (90th percentile of the highest occupied bins
  within 0.6 m of the line) is now a stretch's height where it reaches:
  the house's walls 3.9-4.7 m and 4.06-4.2 m (tape 4.27 m), the deck
  2.9-3.7 m (railing about 3.05 m). It also wins over a traced height,
  which crossing rays with the wall's plane reads high under a roof (6-7 m
  there).
- **Carving** (`CarveConfig`): rays from a facade's front that pass over it
  carve a grid from 1 m in front to 8 m behind; a stretch with at least 10
  such rays is *carved*: its eave the carved top at the wall's line where
  depth didn't reach (it reads an overhang high: 4.6-5.0 m on the house),
  and a roof (`roof_m`, `roof_back_m`) kept in `stretches.csv`. Two things
  the first try taught: rays must come from the facade's own front and
  pass over its length (the walks went round both sides of the deck), and
  **from the front alone a roof's ridge can't be placed**: every ray rises
  as it passes over the roof, so the carved top keeps rising behind the
  wall and its highest point is wherever the grid ends. Where rays from
  several distances crossed, the carved top 2-5 m back read 5.3-5.6 m (tape
  5.49 m), but nothing yet picks that out of the rest: the roof is an upper
  bound for now, not used for the sun. Rays from the side, or from much
  farther away, would pin it (open).
- **Stations**: a stretch depth measured with rays over it (the sky seen
  above: its top) needs none; yard7 goes from 20 to 0, the walks' site
  has 2.
- `vg_site structures` uses the walls from the 3D map, falling back to the
  label cells on a site where no walk looked at a wall
  (`StructureConfig::walls`). C API 12: `VG_STRETCH_CARVED`.

### S3: the wall walk (2026-12-11)

`plan_wall_walk()`, run with the layer (`layers/structures/wall_walk.csv`:
`leg, facade, x, y, z` per point, in walking order). A facade gets a leg
when any of its stretches would need a station or hasn't had rays over it
(`min_rays`), and it's at least 2 m long. The leg runs along it 3 m out,
1 m past each end, on the side with more of the site's measured or filled
ground; it keeps the longest walkable run (gaps up to 1 m crossed) of at
least 1.5 m. Legs are walked longest first, each next leg the one with an
end nearest where the last ended (walked backwards if that's nearer); a
leg starting within 1.5 m of the last one's end is one walk on from it
(`f1+f2`).

On a site where no walk looked at a wall (the facades from label cells),
`plan_boundary_walk()` instead: the boundary's structure vertices within
2 m of a facade, 3 m inside the boundary, turning inside corners 3 m from
both walls. On the 12-07 yard that's 23 m in 4 legs where the label
facades would have given 75 m of zigzag; on the free walks' site, 2 legs
along the house and the deck (10 m).

On the phone, the `wall_walk` session type (C API 13): the path on the
minimap and as a ribbon on the ground over the camera, live tracing as at
a station, and two bars: how much of the path has been walked and how much
of the walls' tops traced. The guided run offers the wall walk where it
offered a station; stations come after, for what it left.

### S4: stations as targets (2026-12-11)

The minimap is up during every guided step once the run is placed on the
site (decision 4), not only during a ground fill. A station step shows its
station on the minimap (a highlighted spot, a line from the user to it, an
arrow the way to face) and over the camera as a post standing on the
ground where to stand with an arrow on the ground the way to face; the
panel keeps the distance.

### Rollout

| # | Task | Done when |
| --- | --- | --- |
| S1 | **Walls from vertical surfaces**, offline: from the walks' 3D maps, lines merged into facades, footprints where they close; on the dashboard | On yard7, yard and yard2: a handful of facades per site (the house's walls, the fences), not dozens; checked against the satellite view and Jacob's notes |
| S2 | **Heights by carving**, offline: per facade, its vertical-plane grid carved by every walk's sky and roofline rays | The eaves within 30 cm of Jacob's tape (decision 4 of part 1), from the walks we have plus one recorded wall walk |
| S3 | **The wall walk** on the phone: the step, the minimap with the path, the ribbon on the ground, the coverage bars, live tracing | In the yard: the house's walls and tops from one walk round them, without a station |
| S4 | **Stations as targets**: on the minimap and as a marker over the camera (every station kind) | Jacob walks to a station without reading where it is |
| S5 | **Footprints** for free-standing structures, carved in 3D | On a site with a shed or garage |

S1 and S2 can start on the recordings we have; one wall walk recorded by
hand (below) makes S2's measure much stronger.

### Decisions

Taken by Jacob on 2026-12-11, as recommended:

1. **The wall walk is the main structure step; stations only fill gaps**
   (recommended). *Or*: keep stations as the main step and only fix their
   guidance (S4).
2. **A session type of its own**, `wall_walk` (recommended): it's guided
   and processed differently from a station. *Or*: reuse
   `structure_station`.
3. **Heights per facade first** (the vertical-plane grid; what the sun
   needs for shade cast into the yard), **the roof in 3D later** with
   footprints (S5) (recommended).
4. **The minimap up during every guided step**, not only ground fills, with
   the step's targets on it (recommended).
5. **Data for S1-S2** (Jacob): in yard7 (or any site), record a free walk
   along the house's walls, 2-4 m out, the phone level or a little up,
   all the way round what can be walked; and measure by tape two or three
   eave heights and a fence, noting where (the field session's step,
   still to do).

## Open questions

- How often does the segmentation find the structure/sky boundary on the
  yard's walks, and how far off is it at the eaves (the model was trained
  on street scenes)? 3.1 answers this.
- Does a fence's top count as a roofline (it's often against plants or
  another fence, not sky)? Its height may come from depth instead (most
  fences are within 3.5 m of a walk's camera).
- Where a facade meets a tree (structure against tree), is the trace
  usable, or always dragged by hand?
- Is a facade's base always a boundary stretch? A wall inside the site
  (a retaining wall, a garage's side) comes from the features' wall lines
  instead; are those good enough?
- (Part 2) Does depth's vertical-surface signal survive brick, siding and
  glass alike? Windows return little depth; a wall's line may need the
  lower course (brick, foundation) only.
- (Part 2) How tall does a wall need to be seen before it's a wall and not
  a bed's side or a bin? 1.5 m is a guess; S1 measures it.
