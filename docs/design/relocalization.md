# Relocalization: placing a new run in the site (guided mapping stage 5)

Status: Accepted (decisions 2026-12-04) · Updated: 2026-12-04

## Summary

Today a run can only be placed in the site once its first step has been
recorded and added (D17): until then the phone doesn't know where the site
is, so there is no overlay, no live guidance, and every run starts with a
stretch of boundary walk just so it can be placed. Stage 5 lets a run find
the site **while it walks**: the phone matches its live map against the
site's ground and feature elements every couple of seconds, guides the user
toward parts of the site that match well, and once a placement is clear,
shows it over the camera for the user to confirm. From then on the run is
placed as if a step had been added: the overlay, live guidance and adding
steps all work from the start.

This is D17's second half ("relocalize by a guided walk, confirmed by
overlay"), and the first stage that needs no new layer: it uses the ground
layer, the feature elements, the live map, the overlay (2.6) and the
registration the site already has.

## What it unlocks

- **The overlay and live guidance from a run's start**, not after the first
  step is added (10-20 s after a boundary stretch).
- **No boundary stretch at the start of every run**: a run can start with a
  ground fill, or (later) a station.
- **Return visits**: a run weeks later, in another season, updates the
  layers, and the site can say what changed.
- **Stations** (stages 3 and 4: skyline, structures, canopy) need the phone
  to know where it stands before recording, to guide the user to a station.

## What we know

From the 2026-11-16 experiment
([guided-mapping.md](guided-mapping.md#relocalization-what-we-measured)):
pieces of one walk registered against a site of another, same day.

- **Map matching works where something stands**: an accepted fit was right
  every time without GPS (median 0.1-0.2 m, under 1°), but flat lawn has
  nothing to match, and short pieces were mostly refused as ambiguous
  (20 s: 1 of 14 accepted; 60 s / ~40 m: 7 of 12).
- **Where matters more than how long**: some stretches registered at every
  length, others at none. Hence guiding the walk to good places (a
  *localizability map*).
- **GPS must not decide**: with GPS, a third of the pieces were placed 4-12 m
  off with high confidence (the right heading in the wrong place, along
  repeating structure). It can order candidates.
- **Within a run, the session is better than a search** (D17, built): a fill
  searched for was once accepted 2.6 m off.

What has changed since, and helps:

- **Feature elements** (posts, lines, blocks, matched across walks) and a
  ground layer combined over every walk: a cleaner reference than one walk's
  features.
- **The compass**: recordings carry the magnetometer since 2026-11-20 (format
  0.2). A heading prior is worth much more than a position prior: the
  measured failures were ambiguities 44-158° apart.
- **The live map on the phone** (`vg_map_builder_*`, as live guidance uses)
  and the overlay (2.6), drawn from any placement.
- **Data**: the same yard recorded on several days, each recording its own
  AR session: 2026-11-09 (8 walks), 2026-11-18 (5), 2026-11-20/21 (a dozen,
  some short tests and some at night) and 2026-12-04 (2), plus recordings
  from early October still to check. Enough to measure relocalization across
  days (and a month of autumn) offline, with no new walks.

## Design

### Matching a growing live map

While a run's first step is recorded (whatever it is), a **relocalizer**
takes the live map as it grows and, every couple of seconds on a background
thread:

1. Makes the map's features (what stands over its terrain) and terrain, as
   `register_map` uses, from the live height map.
2. Registers them against the site's reference (its combined features and
   terrain, as `vg site add` uses), with the **compass** narrowing the
   heading search when the site and the run both have a magnetometer
   heading, and GPS ordering near-ties, as today.
3. Keeps **candidates**: the best few placements and how well each fits.

A placement is **clear** when it passes the site's refusal checks (rival
ratio, overlap, inliers: [pipeline/sites.md](../pipeline/sites.md#refusing-doubtful-fits)) **and** stays the best as the
map grows: the same placement, within 0.5 m and 3°, winning on consecutive
tries over at least a few meters walked. Short maps are mostly ambiguous;
waiting for agreement is cheaper than a wrong placement, which would
mislead every later step.

### Guiding the walk: the localizability map

Per cell of the site: how likely a short walk through it is to place the
run, computed by the site from its own walks (cut into pieces, each
registered against the rest, as the 11-16 experiment did by hand) and kept
as a layer (`layers/localizability/`). The phone's first instruction in a
new session is "walk toward the shed / along the fence", to the nearest
well-matching area, with the map showing it, until a placement is clear.

### Confirming on the overlay

The best candidate is drawn over the camera, with 2.6's code: if the
boundary lies on the fence and the ground's cells on the lawn, it's right.
The user accepts it or asks for the next candidate (matching usually narrows
to two or three). Whether a strong placement needs confirming at all is a
decision below.

### Once placed

The run's AR session gets a placement in the site (its tracking frame to the
site frame), kept with the site as a **provisional** visit: live guidance,
the overlay and the next step's adding use it exactly as they use a step
already added (D17, built). When the step is added, it's checked against the
placement (`evaluate_alignment()`, as for walks of one session) and the
provisional placement is replaced by the walk's own.

If no placement is clear after a set distance (about 60 m walked), the run
falls back to today's way: it's placed once its first step is added, and the
app says so.

### Not in this stage

- **Visual place recognition** (matching camera images against keyframes
  saved with the site's walks): a candidate if geometry alone isn't enough on
  open lawn. Kept as a research track, measured with the same harness.
- Non-rigid correction of drift within a run.
- Relocalizing into a different site (picking the site from GPS is enough).

## Measuring it first: the harness

Before any phone work, a harness answers "would this have placed that
walk, how soon, and was it right?" on recordings we have:

- **Truth**: one site of every walk of the yard, from all days, placed by
  `vg site add` and checked (fit statistics, and `vg site overlay` images on
  each walk). Walks it refuses are left out of the truth set.
- **Trials**: for each day, a site of the other days' walks; each walk of
  the left-out day is replayed as the phone would, and the relocalizer is
  run on its live map every 2 s. Also from several starting points along
  each walk, as if the user had started there.
- **Report**: per trial, the time and distance walked until the first clear
  placement, whether it was right (within 1 m and 3° of the truth: the
  truth itself is uncertain by up to about 0.6 m, see below), and
  the candidates along the way; overall, the share placed within 30 m and
  60 m, and the wrong placements (the number that must be zero). Per
  starting area: the localizability map's check.
- `vg reloc eval SITE RECORDING... ` on the PC, like `vg live guidance`.

### The truth set (5.1, built 2026-12-04)

Every usable walk of the yard was replayed: 24, from 2026-10-09 to
2026-12-04 (the 2026-11-20/21 recordings turned out to be of another place,
and are left out). The yard's 17 were added to one site twice, with GPS
hints and without. Seven agreed to within 7 cm and 0.5° (the **anchors**:
the two long 11-09 walks, 10-09, the first 11-18 run and the 12-04 run).
Each other walk was then added to the anchors alone, with and without GPS,
so the order walks were added in couldn't decide its placement.

| Walks | Truth | Uncertainty |
| --- | --- | --- |
| The 7 anchors | as placed (no GPS) | 0.01-0.07 m, ≤0.5° |
| 10-10, 10-16 | placed without GPS, the same against both references | 0.57 m (10-10), 0.08 m |
| 11-18, second run (2 walks), and its third fill | placed without GPS | 0.06-0.17 m, ≤1.1° |
| 11-09-120459 (a short walk) | placed only with GPS, the same against both references | 0.12 m |
| 4 short 11-09 walks | **left out**: with GPS they moved 0.5-3 m with the reference; without, refused | |

So 14 walks over six days, in `vg_sites/archive/reloc/` (`truth.csv`, and a README
on how it was built). On the way, GPS did what the 11-16 experiment saw: it
placed 10-10 and 10-16 2.7-3.8 m off, with worse fits than the GPS-free
placements, and passing the checks; and walks only GPS could place moved by
metres with the reference. GPS stays out of deciding.

`vg site overlay --visit <walk>` draws a site on a walk's camera images at
that walk's placement (for recordings with no tracking frame, and for
checking a placement by eye).

### The relocalizer and the harness (5.2, built 2026-12-04)

`Relocalizer` (`include/vg_core/relocalizer.hpp`) registers the live map
against the site's reference (`Site::reference()`) each try, with GPS (or a
compass heading) as a prior, and keeps the tries. `vg reloc eval` replays
each truth walk as a walk starting there, from its start and a third and
two thirds in, the site being the other days' walks at their true
placements: every 5 m walked (to 80 m) the walk so far is replayed (depth
from the start point on, GPS from those fixes only) and tried. `vg reloc
report` judges each try **where the walker stood** (the walk's position
then, placed by the try and by the truth): right within 1 m and 3°, gross
(the wrong place) beyond 3 m or 10°, near between. (At the walk's world
origin, where it began, a turn error grows with the distance from it.)
With `--full` the trials go on to 80 m, so other clear rules can be replayed
over the same tries (`vg reloc report --rules`).

14 walks x 3 starts = 39 trials; what was learned:

- **A prior mustn't vouch for a fit.** Registration weighs each fit by its
  agreement with the prior when judging it against its rivals; for a short
  walk that let GPS make wrong places look clear: 86 of 301 accepted tries
  were gross (the wrong place, mostly the right heading), and a simulated
  compass (true heading plus 10° error) did the same (51 of 163). With the
  rival ratio by the geometry alone (`rivals_weighed_by_prior: false`; the
  prior still narrows the search and breaks ties), 3 of 94 and 5 of 95.
- **Agreement over tries beats a single try's checks.** Of the tries refused
  (almost all as ambiguous), 100 had the right best fit. Requiring the best
  fit to stay the same over two tries, each fitting well (70% within 30 cm)
  and beating its rivals by 1.1x, is the relocalizer's rule now.
- **Heading isn't the bottleneck; position is.** The simulated compass added
  nothing over no prior (9 vs 10 trials placed right within 60 m): the
  remaining ambiguity is the right heading in the wrong place, along
  repeating structure. The real compass waits until it's needed.

| Run (39 trials) | Best fit ever right within 60 m | Placed right within 60 m, none wrongly (best rule) |
| --- | --- | --- |
| No GPS | 22 | 10 (26%) |
| GPS, rivals by geometry | 26 | **17 (44%)**, 3 near |
| Compass (simulated), rivals by geometry | 20 | 9 |

**The 80% target isn't met**: 44% with GPS (a rule picked from 36 on these
same trials, so optimistic), and the data caps it near 67%: in a third of
the trials the best fit was never right within 60 m. Those are mostly late
starts and the 11-18 walks, whose part of the yard no other day covered, so
the reference had nothing there to match: a real site that had mapped it
would do better, and this measure is pessimistic there.

Where to go next (Jacob's call):

1. **Guide the walk (5.3, the localizability map)**: "where matters more
   than how long" again: trials starting in some areas placed within 15-30
   m, others never. Steering the first metres toward well-matching areas
   raises what the geometry can do.
2. **Visual place recognition** (decision 4: only if geometry isn't
   enough). This says it isn't, alone; images could settle the
   right-heading-wrong-place ambiguity map matching can't.
3. **A better matcher**: the feature elements (posts, lines, blocks) and
   the classes, not only features' outlines.
4. **Revisit the target**, e.g. as "placed right before the first step is
   added in most runs", once guidance is in.

### The localizability map (5.3, built 2026-12-05)

`vg site localizability SITE` writes `layers/localizability/`
(`localizability.asc`, 0-1 on a 2 m grid, and `patches.csv`). Each walk's
own map is cut into discs (6 m radius, every 2 m: what a walk's first 20-30
m sees), and each disc is registered against a site of the **other days'**
walks, as the relocalizer registers a live map; a place's score is the mean
over the walks that saw it (0 where placed wrong, rising to 1 as the right
fit beats its rivals by 1.5x). About 4 minutes for the yard on 24 cores.
The dashboard shows it as a site layer ("localizability"), its colors from 0
to the site's best place, and makes it with its Localizability button.

Checked against 5.2's trials (each left-out day's site gets its own map,
from the other days only, so a trial's own walks never inform it), by the
mean score along each trial's first 30 m:

| Version | Patches placed right | Trials placed right within 60 m: top / middle / bottom third by score | AUC |
| --- | --- | --- | --- |
| Self (discs of the site's combined map, matched back against it) | 91% | 5 / 6 / 6 of 13 | 0.51 (chance) |
| **Per walk, against other days** | 11% | **9 / 3 / 5** of 13 | **0.72** |

The self version had no drift or change in it, so nearly everywhere scored
well; patches of one walk against other days carry what a real walk meets
(the tracker's drift, another season, a partial view), and rank places the
way the trials went. Starting where the map is high, 9 of 13 trials placed
right within 60 m (69%), against 17 of 39 (44%) from anywhere: guiding the
first metres there is worth building. Caveats: 39 trials, one yard; the
thirds are by the score along each trial's actual path, so this measures
"walking where it's high", not yet guidance that gets someone there.

### The C API (5.4, built 2026-12-05)

What the phone needs, in the C API (version 3):

- `vg_relocalizer_open(site)` loads the site's walks as the reference;
  `vg_relocalizer_try(relocalizer, live_map_builder, &state)`, every few
  meters walked off the UI thread, makes registration's input from the live
  map in memory (`live_registration_input()`: the package stages' surface,
  ground, terrain and features, from the volume and the path walked so far)
  and tries it; the state says whether the placement is clear, the last
  try's candidate, and how well it fits. `vg_relocalizer_add_gps()` and
  `vg_relocalizer_set_heading()` (the compass) give priors that narrow the
  search but can't make a fit clear.
- `vg_site_overlay_open_placed(site, candidate)`: the site over the camera
  placed by the candidate, for the user to confirm.
- `vg_site_place_tracking_frame(site, frame, placement)`: the user accepted
  it; kept in the site's `relocalized.csv`. `placement_of_tracking_frame()`
  falls back to it, so live guidance and the overlay open by the session's
  frame, and adding a step of that session checks it against the placement
  as against a visit of the same session (D17).
- `vg_site_make_localizability(site)`: the layer, for the app to show where
  to start walking (the run can't be pointed anywhere before it's placed).

A C API test walks a new session round a bed turned 30° and shifted 2.2 m
in the site: placed within 3° and 15 cm on the second try, then the
session's overlay and live guidance open there.

The in-memory input agreed with the package stages' from 30 m on (the same
placements and fits on one trial) and did worse at 15-20 m. Most of that
gap was a bug in windowed builds, found this way: a map of part of a walk
(build.from/to) still wrote the whole walk's path, which the terrain stage
fits to, so 5.2's windows knew where the walk went next. Fixed (only the
window's path is written); 5.2's numbers were a little optimistic at short
distances. Re-measured with the live input (`vg reloc eval --input live`,
GPS, the relocalizer's rule), as the phone will compute it: **12 of 39
trials placed right within 60 m (31%)**, 7 near, none gross (was 17, 44%,
with the whole path); the best fit was ever right within 60 m in 26 trials,
as before, and no other rule did much better (13). So the honest figure
for map matching from anywhere on this yard is about a third; starting
where the localizability map is high is what 5.3 showed helps.

### A better matcher (2026-12-05)

Map matching's failure is the right heading in the wrong place, along
repeating structure. Two ideas, each behind a registration setting, measured
on 5.2's 39 trials with the live input (`vg reloc eval --cache` keeps each
try's live map, so a matcher change is measured in minutes from the cache;
`python -m vg_tools.reloc_experiment NAME [flags]` runs and scores one):

- **Free-space consistency** (`free_space_weight`): where both maps saw
  the ground they should agree on whether something stands there. A fit's
  support is the points it lines up times the share of those cells the two
  agree on, to that power: a wrong place lines up the fence but puts beds
  where the walk saw lawn.
- **Heights in the coarse search**: drawing what stands by its height, so a
  hedge and a bed don't look alike.

| Matcher | Right within 60 m (relocalizer's rule) | Gross | Best zero-gross rule |
| --- | --- | --- | --- |
| As before | 12 | 0 | 13 |
| **Free space, weight 1** | **14** | **0** | 14 |
| Free space, weight 2 | 16 | 2 | 15 |
| Free space, weight 4 | 15 | 3 | 11 |
| Heights in the coarse search | 14 | 2 | 13 |
| Free space 2 and heights | 16 | 6 | 11 |

The relocalizer now uses free space at weight 1: 14 of 39 trials placed
right within 60 m (36%, from 31%), none wrongly. A modest gain, picked from
six on the same trials, so at the edge of noise; but it never placed wrongly,
costs little, and works on the right failure. Stronger weights placed more
but let wrong ones through; it raises single tries' confidence (more pass
the site's per-try checks, wrong ones too), which the agreement over tries
catches. Heights in the coarse search didn't help, and were taken out. The
upper bound (the best fit ever right within 60 m: 25-26 of 39) didn't move:
these sort the candidates better, they don't find new ones.

### On the phone (5.5, built 2026-12-05; not yet tried in the yard)

- A guided run on a site with walks, not yet placed in it (no step of the
  run added, nothing accepted), asks for relocalization when it starts a
  step: the plugin's `SiteRelocalizer` builds its own live map (keyframes,
  as live guidance's) from what's recorded, with the GPS fixes, and tries
  it every 5 m walked on a thread of its own. (A try takes seconds and the
  live map can't take frames meanwhile: depth frames that come in then are
  dropped. The phone test will show whether that matters.)
- While searching, a panel says so ("Finding where you are in the site, 23 m
  walked: walk past beds, fences and posts"). Once a placement is clear, the
  site is drawn over the camera by it (`vg_site_overlay_open_placed`) and the
  panel asks whether it lines up: **It lines up** keeps it for the AR
  session (`vg_site_place_tracking_frame`) and the site's overlay stays up
  (live guidance from the run's next step); **Not right** drops it
  (`vg_relocalizer_reject`) and the tries go on.
- Relocalization ends with the step; a placement not accepted by then goes,
  and the step, once added, places the run as before (the fallback).
- The site page's **Find where to start** makes the localizability layer
  (minutes: in the background), and **Where to start** highlights it on the
  map: green, the stronger the better a place to begin a run.

### The first yard test (2026-12-05)

Three relocalization runs in the yard (the yard of 12-04's two walks):

| Run | Walked | Placed | Against an independent search of the whole walk |
| --- | --- | --- | --- |
| 1 | 97 m, 166 s (most of the boundary) | yes, accepted | the same: 0.5°, 4 cm apart |
| 2 | 1 m (a false start in run 1's AR session, placed by it) | by the session | — |
| 3 | 47 m, 75 s | yes, accepted | 7° and 0.3-1.7 m apart; the search's fit a little better (67% within 30 cm against 63%) |

So both placements were the right place; the third a near miss, kept by
the site when its step was added (it passed the fit check there). The
logs of the searches were lost: a layout error on the recorder filled the
rotating logs every few seconds (fixed, vg_flutter #9). "Find where to
start" failed on the phone, for a reason the same flood hid; it works on a
copy of the site on the PC (62 s).

Follow-ups: a step of a relocalized session could be refined from the
accepted placement (a fine fit started there) rather than only checked,
so a near miss like run 3 is corrected once the step is added.

### Kick-starters (Jacob's idea, 2026-12-05; the map screen built, not yet tried)

Help for the search's start, as switchable modules, each giving a hint of
where the walker is, never the answer:

- **GPS and the user**: the site's map shows a circle where GPS puts the
  walker; the user presses and drags it to where they are (and, maybe,
  which way they face). That's a position, and its radius, in the site.
- **Later, structures** (stage 3): permanent landmarks (footprints, walls,
  rooflines) to recall the position from, once the structure layer exists.

It fits the relocalizer as is: hints are priors, like GPS and the compass
now; they narrow the search (here: only placements that put the walker
within the radius of where they said) and order near ties, but can't make
a placement clear, so a wrong tap can't force a wrong placement. They
attack the failure that's left: the right heading in the wrong place, with
rivals 2.5-12 m away, which a few metres' circle rules out. Before building
the screen, it can be measured offline: a simulated tap (the truth plus a
few metres' error) on the cached trials, as the compass was.

**Measured (2026-12-05)**: `RegistrationPrior::walker` (a point of the map
within a radius of a site position: where the user says they began) keeps
the coarse search and the fine fit to that circle; `vg reloc eval
--tap-sim M` taps the truth plus M m of error per axis, `--tap-wrong M`
exactly M m off, `--tap-radius R` the circle:

| Tap | Circle | Right within 60 m | Gross | Best fit ever right |
| --- | --- | --- | --- | --- |
| none | | 14 | 0 | 25 |
| 1 m off | 5 m | **18** | 0 | **30** |
| 3 m off | 5 m | 15 | 2 | 27 |
| 3 m off | 8 m | 16 | 0 | 27 |
| 5 m off | 8 m | 16 | 0 | 24 |
| wrong, 7 m off | 5 m | 0 | 8 | 3 |
| wrong, 10 m off | 5 m | 0 | 10 | 2 |

An honest tap helps (18 of 39 with a good one, 46%, from 36%), and finds
candidates the open search missed (the bound rises to 30); the circle has to
be generous for the tap's error (8 m was safe for 3-5 m taps; a 5 m circle
with 3 m taps let 2 wrong through). But a wrong tap, with the true place
outside the circle, **forces wrong placements** (8-10 of 39): confined to
the circle, the geometry finds the best wrong answer there and it passes.
So as built the hint can decide, which it mustn't. Before the phone uses
it: search inside the circle and outside too, and refuse when the best fit
outside is clearly better than the best inside (the geometry disagrees with
the tap); near ties (where the gain is) stay the tap's to break.

**The safeguard (2026-12-05)**: with a walker hint the coarse search reads
peaks inside the circle and, apart, outside it (as many candidates again);
both go through the fine fit. The placement is still chosen inside; the
best fit outside checks it: `outside_ratio` is its support over the chosen
fit's, and a try with more than `max_outside_ratio` is refused ("disagrees
with the hint"). Replayed per threshold from the runs' tries (rule 2 /
0.7 / 1.1; right within 60 m, gross):

| Tap | Circle | Unchecked | <= 1.3 | <= 1.1 | <= 1.0 | **<= 0.9** | <= 0.8 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 m off | 5 m | 18, 0 | 18, 0 | 18, 0 | 18, 0 | **18, 0** | 17, 0 |
| 3 m off | 8 m | 17, 0 | 17, 0 | 17, 0 | 17, 0 | **17, 0** | 17, 0 |
| 5 m off | 8 m | 16, 0 | 16, 0 | 16, 0 | 16, 0 | **16, 0** | 15, 0 |
| wrong, 7 m | 5 m | 0, 8 | 0, 6 | 0, 4 | 0, 2 | **0, 1** | 0, 0 |
| wrong, 10 m | 5 m | 0, 9 | 0, 3 | 0, 1 | 0, 1 | **0, 1** | 0, 1 |
| wrong, 12 m | 8 m | 0, 9 | 0, 4 | 0, 2 | 0, 1 | **0, 0** | 0, 0 |

0.9 is the default (the inside fit must be clearly the better): honest taps
lose nothing, and a wrong tap's forced placements fall from 8-9 to 0-1. The
two left are walks whose true place the open search doesn't find either
(their best fit outside drifts below the inside one as the walk grows):
geometry that can't find the right place can't contradict a wrong tap. So
a tap is safe to offer when it is honest to within the circle, and nearly
so otherwise; the screen should make the circle generous (8 m) and say
when a try was refused for disagreeing with it.

**The map screen (2026-12-05)**: C API version 4 adds
`vg_relocalizer_set_position` (a site point and the walk's world point it
is, a radius; 0 removes it), `vg_relocalizer_site_position_of_gps` (where a
GPS position is in the site, through the site walk with the surest GPS
heading: the circle's middle), and `outside_ratio` / `hint_disagrees` in the
state. On the phone (vg_flutter), while searching, the relocalization panel
offers "Mark where I am": the site's map with GPS's circle (blue, updated
every few seconds) and the user's mark (green, 8 m circle), moved by a tap
or a press and drag; "I'm here" ties the mark to the camera's position at
that moment. A try refused for disagreeing says so on the panel ("the site
doesn't match around where you marked"), with "Move my mark" and, on the
map, "Clear my mark". The hint is one kick-starter; structures (later) would
set the same prior.

### Return visits: refining a relocalized walk (5.6, 2026-12-05)

A placement made clear from a walk's first tens of meters is a little off:
a short live map pins the heading loosely, and the error grows across the
yard. Before, the first step of a relocalized run was only *checked* at
that placement and added there. Now (`RegistrationConfig::
refine_relocalized`, on) it's *refined*: the fine fit from the placement
with the whole step (`refine_alignment()`), no search. The run's later
steps share the tracking session, so they're placed as that first step,
refined, and so are the overlay and live guidance once it's in. A
refinement that moves the walk more than 1.5 m on average or turns it more
than 5 degrees disagrees with relocalization, and the walk is searched for
as any other. (Since 2026-12-11, the search can't overrule the user: a
placement the user confirmed over the camera is kept unless the search's
agrees with it within those same 1.5 m and 5 degrees. In yard7 a confirmed
landmark placement, which every landmark fix since agrees with, was
replaced by a search's 14 degrees and 2.4 m off, at a rival ratio of 1.58,
and the structure station recorded after it in that session followed.)

Measured with `vg reloc eval --refine` (each try that counts towards a
clear placement, refined with the whole walk against the site of the other
days, judged over all the walk's points against the truth):

| Tries placed | n | Mean error over the walk, before | After | Moved | Became right |
| --- | --- | --- | --- | --- | --- |
| right | 157 | 0.42 m (max 1.01) | **0.29 m** (max 0.66) | 0.19 m (max 0.46) | stayed right: 157 |
| near | 63 | 1.09 m (max 3.49) | **0.89 m** (max 3.48) | 0.27 m (max 0.59) | 29 |
| gross | 38 | 6.84 m | 6.76 m | 0.18 m (max 0.72) | 0 |

(Medians, with the largest in brackets.) Refining helps every right or near
placement but four, which it makes at most 9 cm worse (one walk, already
within 25 cm); 29 of 63 near ones become right. It doesn't rescue a wrong
place, and it doesn't catch one either: the fine fit stays within a meter
of where it starts, under the 1.5 m guard, and a wrong place passes the
check (34 of 38 would). Keeping wrong placements out stays the clear rule's
job, and the user's on the overlay. Part of what's left (0.29 m) is the
truth set's own error: the walks drift about 0.6 m around a loop.

### Next: landmarks (2026-12-07)

After the first yard runs ("clunky and slow"; placed after 47-97 m, and
`yard` harder than `yard2`), Jacob proposed a landmark captured before
every site's first walk, recalled by picture. Map matching stays as the
fallback. Design: [landmarks.md](landmarks.md); this takes up decision 4
(visual recognition when geometry isn't enough).

## Rollout

| # | Task | Done when |
| --- | --- | --- |
| 5.1 | **Truth set**: one site of the yard from every day's walks, checked | Each day's walks placed and checked, or left out with a reason: **done** (14 walks, six days) |
| 5.2 | **Relocalizer and harness** on the PC: registering a growing live map against a site, candidates and the clear rule, the compass prior; `vg reloc eval` | The report on every left-out day: placed within 60 m in most trials, never wrongly: **built; 44% within 60 m, none wrongly; 31% re-measured as the phone computes it (5.4)** |
| 5.3 | **Localizability map**: a site layer from its own walks, on the dashboard's map | It predicts where trials start well (5.2's report per area): **done: it does (AUC 0.72)**; on the dashboard's map (its Localizability button makes it) |
| 5.4 | **C API**: `vg_relocalizer_*` (feed the live map, candidates, accept) and a provisional placement for a tracking session, which live guidance, the overlay and adding a step honor | A C API test places a recorded walk and opens the overlay with it: **done** |
| 5.5 | **Phone**: a new run finds the site while its first step is walked: guidance to a good area, the candidate over the camera, accept / next, the fallback | In the yard, a run's overlay appears before its first step is added: **built**; ⏳ the yard |
| 5.6 | **Return visit**: a run on another day, start to end, with the layers updated | D17 decided for relocalization: **built: a relocalized run's first step is refined from the placement (0.42 -> 0.29 m over the walk)**; ⏳ a return visit in the yard |

5.1-5.3 need no phone and no new walks: they can start now.

## Decisions

Taken by Jacob on 2026-12-04, as recommended:

1. **When it runs: automatically**, in the background of whatever step a
   run starts with, with the guidance toward good areas shown only while the
   run isn't placed yet. No separate "find the site" step.
2. **Confirming: always on the overlay at first.** Accepting strong
   placements on their own comes later, once the harness and a few real runs
   show how often strong placements are wrong.
3. **The compass: a narrowing prior**, ±30° around the magnetometer's
   heading, never a decider (as GPS). Compasses are off near metal.
4. **Visual place recognition: only if needed**, if the harness shows
   geometry isn't enough.
5. **Target for 5.2: placed within 60 m walked in 80% of trials, never
   wrongly.**
6. **Test walks: Jacob records return visits for 5.5 and 5.6** (short runs
   started from different places, on a few days); 5.1-5.3 use the walks we
   have.

## Open questions

- How far does a live map drift over the first 40-60 m, and does matching a
  drifting map need the recent part weighted more?
- How much does the yard change across seasons (leaves, plants grown or cut,
  furniture moved), and do feature elements that were retired need leaving
  out of the reference?
- Can the relocalizer run on the phone fast enough every 2 s, with the live
  map and labeling running too? (`register_map` on a full walk takes about
  1 s on the PC.)
- Should the localizability map also shape where boundary walks go, so new
  sites are easy to return to?
