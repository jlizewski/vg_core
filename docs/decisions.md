# Decisions

Choices that shape the project, with the reason for each. New entries go at
the end with the next number. An entry is never deleted; if a decision
changes, it's marked **Replaced by Dn** and the new one explains why.

Status: **Decided** (in force), **Proposed** (recommended, awaiting
agreement), **Open** (still being discussed).

---

## D1. vg_core is computation; apps own I/O

**Decided** · 2026-11-14

vg_core holds computation, data models and file formats. Apps own sensors,
networking, the user interface, scheduling and device control.
Forecasts come in as data; warnings go out as typed events; vg_core never
calls a web service or opens a valve.

*Why:* the same inputs give the same results on the phone, the robot and VG
Home, and vg_core can be tested fully offline. See
[architecture](architecture.md#the-rule).

## D2. The phone app stands alone; VG Home owns the data when present

**Decided** · 2026-11-14

The phone app does everything on its own: mapping, sites, the garden model,
advice. When VG Home is on the network, it holds the master copy of maps and
the garden; phones and robots send it recordings and edits.

*Why:* most users start with just a phone, and a garden app that fails
without a server would be a poor one. A single master keeps sync simple.
See [design/garden-model.md](design/garden-model.md#sync).

## D3. Precise results, simplified only for display

**Decided** · 2026-11-14

Hobby gardeners are the first audience, but vg_core never computes something
loosely for them. Results carry their uncertainty, coverage, age and
assumptions. The app may show less; vg_core never drops it.

*Why:* advice is only trustworthy when it's right, and knowing how sure a
result is matters as much as the result. A sun map from 40% of a bed is
reported as such. Folklore is labeled as folklore.

## D4. Organic-only remedies, US first

**Decided** · 2026-11-14

Remedies are limited to those allowed in organic growing under the USDA
National Organic Program, with cultural and mechanical methods first. US
rules and regions first; other countries later.

*Why:* the user's choice for the product. It also limits the risk of
recommending products that harm people, pollinators or soil. See
[design/plant-data.md](design/plant-data.md#relations-problems-remedies-regions).

## D5. Plant knowledge in a separate repository

**Decided** · 2026-11-14

Species, companion relations, pests, diseases and remedies live in a separate
data repository, **vg_data** (public), released as a versioned file: SQLite
as decided 2026-11-14; one JSON file proposed instead on 2026-12-07
(plant-data.md, decision 2), which vg_core reads with yaml-cpp.

*Why:* different contributors, a faster release pace, a separate license,
and every app shares it. See [design/plant-data.md](design/plant-data.md).

## D6. Beds drawn by the user first, recommendations from goals later

**Decided** · 2026-11-14

Places (beds, containers, plots) are drawn by the user at first. Later, a
recommendation system will suggest layouts and plantings from goals the user
sets for the garden.

*Why:* drawing is reliable and quick to build; automatic detection would be
wrong often enough to frustrate. Goals give recommendations something to aim
at.

## D7. One capture format for every source

**Decided** · before 2026-11 (recorded here 2026-11-14)

Every source (Android, iOS, stereo rigs, robots) writes the same MCAP +
protobuf format, using Foxglove schemas where they fit. vg_core's mapping
code takes plain structs and never sees the format.

*Why:* the core needs no platform code, recordings open in Foxglove, and
every source can be replayed on a PC. See [capture-format.md](capture-format.md).

## D8. Derived maps come from the saved 3D map, never the recording

**Decided** · before 2026-11 (recorded here 2026-11-14)

The build turns a recording into `map.vgm` once. Every other stage reads only
the package's files, so it can be re-run in seconds with new settings or new
code.

*Why:* recordings are large and slow to replay; tuning a stage shouldn't
need one. See [pipeline/README.md](pipeline/README.md#stages).

## D9. The site frame is the first walk's frame

**Decided** · before 2026-11 (recorded here 2026-11-14) · **Amended** 2026-12-16 by D19

A site's frame is fixed when the site is created: east-north-up at an anchor
for a site seeded from public data (D19), else its first walk's world frame. Later walks are registered
into it from the maps themselves; GPS narrows the search but never overrules
geometry. Doubtful fits are refused.

*Why:* positions in the site frame stay put forever, so the garden model can
store them. GPS is meters off; map registration is about half a meter.
See [pipeline/sites.md](pipeline/sites.md).

## D10. Garden data in the site frame, as an edit log

**Proposed** · 2026-11-14 · Revised 2026-12-06 (garden-model.md, decision 2)

Places, plantings and observations are positioned in the site frame (meters)
and stored in the site directory as an ordered edit log (`garden/edits.csv`),
replayed in memory, as the site's own edits are. The 2026-11-14 proposal
kept entities in `garden/garden.sqlite` beside the log; SQLite isn't a
dependency anywhere yet, so it comes in only as a cache built from the log,
if observations ever make replay slow.

*Why:* see [design/garden-model.md](design/garden-model.md#storage).

## D11. A C API for the app bindings

**Decided** · 2026-11-14 · Built: [c-api.md](c-api.md)

A small, stable `extern "C"` API (`vg_core_c`) over the C++ classes, used by
Dart, Swift, Kotlin and other FFI callers; pybind11 for Python (VG Home).
Pipeline jobs run through the same functions as the command-line apps
(`config/jobs.hpp`), so an app and the command line give the same result.

*Why:* one binding layer instead of one per platform. See
[architecture](architecture.md#bindings).

## D12. Phone apps in Flutter, with native capture

**Decided** · 2026-11-14

The phone apps move from the native Android app (vg_android) to one Flutter
app, **vg_flutter** (a private repository). Capture stays native: a Kotlin
plugin on ARCore and a Swift plugin on ARKit, each writing recordings through
vg_core. The UI is Dart and reaches vg_core through the C API (D11) with
`dart:ffi`.

*Why:* iOS recordings can be tested alongside Android while features are
developed, and the planning UI (priority 2 on) is written once. Building for
iOS needs macOS with Xcode (a Mac, or a macOS CI runner), and measured depth
on iOS needs a LiDAR iPhone (Pro models).

## D13. A desktop dev interface before the phone UI

**Decided** (where it's built: **Open**) · 2026-11-14

Before building phone screens, work out on a computer how data is presented,
how maps look and how a user interacts with them, on real sites and walks.
Settled designs then go into the phone app.

*Why:* trying presentation and interaction where iteration is fast reduces
churn in the app's features and code.

Where to build it is open:

- **Flutter desktop (Windows) in vg_flutter**, calling vg_core through the C
  API. The prototyped screens become the app's screens, and the C API and FFI
  are exercised from day one. (Recommended.)
- **Extending the Python dashboard** (`vg dashboard`). Fastest to change and
  already shows sites and maps, but everything settled there is rebuilt in
  Flutter.

## D14. A site is mapped as layers, in a guided sequence

**Decided for the boundary and the ground** · 2026-12-04 (proposed 2026-11-16) · Built: [pipeline/sites.md](pipeline/sites.md#the-ground-layer), [design/phone-app.md](design/phone-app.md) · **Proposed** for skyline, structures and canopy, until their stages are built

A site is a set of layers (boundary, ground, features, structures, skyline,
canopy), each with its own shape, kept evidence, estimator, uncertainty and
guidance. They're built in order (a boundary walk and the ground first, then
skyline, structures and canopy from stations where the user stands still),
computed as the user maps, and confirmed against the camera view.

*Why:* one generic reconstruction from free walks is noisy where it matters
and blind past depth's reach; a shape suited to each thing needs little
evidence, and guidance from what's unknown makes results consistent. See
[design/guided-mapping.md](design/guided-mapping.md).

*Built for the ground steps* (stages 1 and 2): the boundary and the ground
are layers with their own evidence, states and guidance, and the phone runs
the sequence: a boundary walk, then ground fills guided live to the holes
left, each step added to the site on the phone and shown on its map and over
the camera. On 2026-12-04 a yard's ground was mapped in one run this way (a
106 m boundary walk closing within 32 cm, then one guided fill to done).

## D15. The ground is the site's anchor, combined over every walk

**Decided** · 2026-11-18 (proposed 2026-11-16) · Replaces "latest walk wins" for the ground · Built: [pipeline/sites.md](pipeline/sites.md#the-ground-layer)

The ground is a layer of its own: a smooth surface with a state per cell
(measured, filled, covered, unknown, outside), combined robustly over all
walks rather than taken from the latest, after each walk's ground is aligned
vertically (an offset and a tilt) to the walk that set the site frame. Other layers are placed on it, and
relocalization matches against it and the feature elements.

*Why:* the ground barely changes, so one bad walk shouldn't make a dip that
comes and goes; it's what the garden is planned on. Measured: walks placed by
registration (a turn and a shift, D9) still sat 13-19 cm apart in height and
up to 2 degrees tilted, from tracking drift; aligned, 6-9 cm. Built, adding
a walk changed 2 to 6 times fewer cells (by more than 20 cm) than latest-wins.
See [design/guided-mapping.md](design/guided-mapping.md#layers).

## D16. User edits win over measurements

**Decided** · 2026-11-18 (proposed 2026-11-16) · Built: [pipeline/sites.md](pipeline/sites.md#edits)

An edit is kept as its own dated evidence with the highest priority. New
measurements that disagree don't override it; they're flagged for the user.

*Why:* the user knows their yard; the cleanest fix for a wrong shape is often
the user's, and it must survive the next walk. Built for the ground (areas
that are or aren't ground) and the boundary (lines where it runs); later
walks that disagree are counted per edit. See
[design/guided-mapping.md](design/guided-mapping.md#edits).

## D17. One tracking session per mapping run; relocalize by a guided walk, confirmed by overlay

**Decided within a run** · 2026-12-04 (proposed 2026-11-16) · Built: [pipeline/sites.md](pipeline/sites.md#walks-from-one-tracking-session), [design/phone-app.md](design/phone-app.md#the-run) · **Proposed** for relocalizing a later run (stage 5)

A mapping run's steps share one ARCore session, so they share a frame with
nothing to relocalize. A later run relocalizes with a short guided walk through
a part of the site known to register well, and the user confirms the placement
on an overlay. GPS (and the compass) order candidates but never decide.

*Why:* measured: short captures register right without GPS when accepted but
are mostly refused as ambiguous, and with GPS a third were placed 4–12 m off
with high confidence. Within a run, a walk searched for was once accepted
2.6 m off where its tracking session put it; placed by the session it fit
far better (see [pipeline/sites.md](pipeline/sites.md#walks-from-one-tracking-session)). See
[design/guided-mapping.md](design/guided-mapping.md#relocalization-what-we-measured).

*Built within a run:* the phone keeps one AR session for a run's steps and
records its id (`tracking_frame`) with each; a step is placed where the
run's earlier steps put that session unless a search finds a clearly better
fit, and live guidance and the overlay over the camera are placed the same
way. A new AR session (the app was paused) ends the run, and the next run
starts with a stretch of boundary until relocalization is built.

## D18. The phone app is organized around the site's map

**Decided** · 2026-11-21

vg_flutter is one app whose centerpiece is the site's map: home lists the
sites, a site opens on its map, mapping happens in guided runs of steps, and
later features (planning, sun, the garden model) are views and tools on the
same map rather than separate sub-apps. vg_android is retired.

*Why:* every feature imagined for the "constellation" of sub-apps refers to
the map; one map, one place to see what's known and what's left. See
[design/phone-app.md](design/phone-app.md).

## D19. A site can start from public data; every value records its source

**Decided** · 2026-12-16 ([design/day-zero.md](design/day-zero.md), merged as
vg_core #74) · Built in part: D1 ([pipeline/sites.md](pipeline/sites.md#seeding-from-public-data-day-zero))

1. A site seeded from public data (the USGS 3DEP lidar, FEMA/ORNL's USA
   Structures) has an east-north-up frame at an anchor the user confirms
   (amends D9).
2. Public data and walks are tied by one transform; when they disagree on
   where things are, the public layers move onto the walks, never the
   reverse. Edits and places drawn on public layers move with them.
3. Every value carries a source from one list: measured, inferred, edited,
   confirmed, public, public inferred. They win in the order edited,
   confirmed, measured, public, public inferred, inferred, with the per-layer
   exceptions in the design (lidar canopy tops stand; lidar ground beats a
   filled hole; lidar occluders within 100 m beat a station's skyline).
4. The app shows three tiers: measured, estimated, yours.
5. Footprints come from USA Structures (a US government work), not
   Microsoft's (ODbL, share-alike).

*Why:* a new user should see their yard in a minute, before walking; good
enough is enough, and walks and edits improve it. Walks agree with each
other to centimetres but with public data only to about 1 m, so the less
precise side moves. See vg_ws/reports, experiments 7-11.
