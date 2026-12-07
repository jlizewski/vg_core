# Garden model

Status: Accepted · Updated: 2026-12-07 (2026-12-06: the seven decisions as
recommended; 1a built)

## Summary

vg_core knows the yard as layers: the ground and its states, the boundary,
the walls, the canopy, the skyline, and the sun by month. A gardener thinks
in beds, containers and plants. The garden model adds those things
(**places**, **plantings** and **observations**) in the site frame, answers
questions about them from the layers ("this bed gets 5.2 h of direct sun a
day in June, 4.1 to 6.0 across it, from 92% of its area mapped"), and
stores them with the site so the phone, the PC tools and later VG Home
share them. It's the start of milestone M2 (planning and tracking) and the
base for everything after it.

## Goals

- Represent the gardener's places, plantings and observations, tied to the
  site's layers by position.
- Summarize any layer over a place, with spread, coverage and age reported,
  not hidden.
- Work fully on the phone, offline. Sync with VG Home later, which owns the
  data when present.
- Keep a history: what was planted where in past seasons (crop rotation,
  yields, "what went wrong last year").
- Be the input to recommendations later: suitability, companions, water,
  warnings.

## Non-goals

- **Plant knowledge.** What a tomato needs lives in vg_data
  ([plant-data.md](plant-data.md)); the garden model only refers to it.
- **Weather fetching, notifications, device control.** App concerns (see
  [architecture](../architecture.md#the-rule)).
- **Detecting beds automatically.** Drawn by the user first. Proposing them
  from the ground layer's objects is a later step that produces suggestions
  for the user to accept.

## What exists now (2026-12-06)

Since the proposal, the maps side has caught up with what it asked for:

- **The site and its layers** ([pipeline/sites.md](../pipeline/sites.md)):
  walks registered in one site frame, defined by the first and never moved;
  `current/` (each cell from the latest walk that saw it, `visit.asc` saying
  which); the ground layer with each cell's state (measured, filled,
  covered, unknown), the boundary, feature elements (posts, lines, blocks),
  the structures (walls and fences with heights), the canopy, the skyline.
- **Sun by month over the site** (stage 4, [sun.md](sun.md)): the proposal's
  two pipeline prerequisites, both done. `layers/sun/`: hours of direct sun
  on each month's 15th, the year, the sky view, shaded by the surface, the
  walls, the canopy and the skyline; the site placed on the Earth from its
  walks' GPS. The sun check (4.6) measures it against what the user saw.
- **Edits** stored with the site: append-only CSV files (`edits.csv` per
  layer) with ids shared across layers, written by the phone and the PC
  alike, applied when the layers are made.
- **The phone** ([phone-app.md](phone-app.md)): sites, guided runs, the
  site's map (pinch, pan, tap to draw an edit's corners), the sun on it (a
  month slider, the sky view, a spot's sun by month on tap), the site over
  the camera in AR, the camera's position in the site (the sun check uses
  it), and export of a site as a zip.
- **Not yet:** vg_data has no plant records (plant-data.md is a design);
  SQLite isn't a dependency anywhere.

So phase 1 can start on today's layers, and phase 3 (plantings and light
suitability) waits on vg_data's first plant records.

## Design

### Entities

```mermaid
erDiagram
  GARDEN ||--o{ PLACE : has
  PLACE ||--o{ PLANTING : holds
  PLACE ||--o{ OBSERVATION : about
  PLANTING ||--o{ OBSERVATION : about
  GARDEN ||--o{ DEVICE : has
  DEVICE ||--o{ OBSERVATION : records
  GARDEN ||--o{ GOAL : has
  PLANTING }o--|| TAXON : "is a (vg_data)"
```

**Garden**: one per site (decision 6).

| Field | Type | Notes |
| --- | --- | --- |
| id | UUID | |
| name | text | "Back yard"; the site's name by default |
| time_zone | IANA name | "America/New_York". Planting dates and "tonight" depend on it. |
| region | derived | Hardiness zone, frost dates: looked up in vg_data from the site's geo-reference, cached with the dataset version (phase 3) |

**Place**: an area the gardener grows in or cares about.

| Field | Type | Notes |
| --- | --- | --- |
| id | short id | As the site's edits' (e.g. `p7`); stable, never reused |
| name | text | "Bed 3", "South fence border" |
| kind | enum | `in_ground_bed`, `raised_bed`, `container`, `grow_bag`, `lawn`, `border`, `tree_area`, `other` |
| outline | polygon | Site frame, metres, counter-clockwise. A container may be a circle (center + radius). |
| height | m, optional | Rim above the ground for raised beds and containers: measured from the layers and confirmed by the user (decision 3). |
| volume | L, optional | Containers and grow bags. |
| soil | struct, optional | Texture, drainage, organic matter. Unknown is a valid value, not a default. (Phase 3.) |
| irrigation | struct, optional | `none`, `drip`, `sprinkler`, `hand`; later, VG Home's zone. (Phase 3.) |
| active | dates | When it existed. A bed removed in 2027 is kept, ended, for history. |
| note | text | |

The place kind matters for water: a grow bag drains and dries far faster
than in-ground soil, and a raised bed sits between them. That's why water
estimates will belong to places, not cells.

**Planting** (phase 3): one kind of plant in a place, from plan to removal.

| Field | Type | Notes |
| --- | --- | --- |
| id | short id | |
| place | Place id | |
| taxon | vg_data id + dataset version | `solanum-lycopersicum/cherokee-purple` |
| where | point, line or polygon, optional | A single plant, a row, a patch (decision 5). Defaults to the whole place. |
| count | int, optional | |
| method | enum | `seed`, `transplant`, `perennial`, `volunteer` |
| status | enum | `planned` → `planted` → `growing` → `harvested` / `removed` / `failed` |
| dates | local dates | planned, sown, transplanted, first harvest, ended, in the garden's time zone |

`planned` plantings are how planning works: the gardener (and later the
recommender) lays out next season, and suitability is checked before
anything goes in the ground.

**Observation** (phase 4): something recorded at a time: a note, a photo, a
measurement, a health check, a harvest, a pest sighting, care (watered,
fed, pruned). Subject (a place, a planting or a point), UTC time, kind,
source (user, phone model, sensor) with its version, a value per kind, and
media by content hash. Only ever added: corrections are new observations
that supersede old ones. **The sun checks (4.6) are observations already**
in all but name; phase 4 moves them in.

**Device** and **Goal**: reserved for VG Home and the recommender; their
fields come with their own designs.

### Positions

Everything is positioned in the **site frame**, in metres, not in latitude
and longitude: the site frame is centimetre-accurate between walks where GPS
is off by metres (a bed drawn in GPS coordinates would land on the lawn),
and the layers are in it, so summaries need no conversion. Latitude and
longitude come from the site's geo-reference for GeoJSON export, the sun and
the weather. The first walk defines the site frame and later walks never
move it, so stored positions stay valid; a site ever re-anchored applies
one recorded transform to every stored position.

### Drawing a place (decision 1)

Two ways, sharing one outline:

- **On the site's map** (2D): tap the corners, as the site's edits are drawn
  today; drag a corner to adjust; a circle for a pot (tap its center, drag
  its radius). The map shows the ground's states or the sun under it, so a
  bed can be placed where the sun is.
- **In the yard** (AR): in a run placed in the site, stand at each corner
  and tap **Corner**: the phone's position, dropped to the ground under it,
  as the sun check takes it. Precise to the tracking's few centimetres, and
  it's how a bed that exists gets its real outline.

Either way the outline is shown over the camera with the site's overlay, to
confirm.

### Place summaries

The core query: a layer, reduced over a place.

```cpp
namespace vg::garden {

struct Summary {
  double mean = NAN, min = NAN, max = NAN;
  double p10 = NAN, p50 = NAN, p90 = NAN;  // Spread across the place.
  double coverage = 0.0;      // Share of the place's area with data, 0..1.
  double area_m2 = 0.0;
  std::string newest_visit;   // When the freshest data in it was recorded.
  std::string oldest_visit;   // ... and the stalest.
};

// Reduces a site grid over a polygon in the same frame. Cells count by the
// share of their area inside it (a 30 cm pot covers about four 6-inch cells).
Summary summarize(const HeightMap& grid, const Polygon& outline,
                  const HeightMap* visit = nullptr);

}  // namespace vg::garden
```

A **place's summary** (phase 1) is a set of them, over the layers that
exist:

| What | Layer | Notes |
| --- | --- | --- |
| Sun on each month's 15th, and a day over the year | `layers/sun/hours_MM.asc`, `hours_year.asc` | Spread across the place; its class (full sun 6 h+, part sun 3-6, shade under 3) by the median |
| Sky view | `layers/sun/sky_view.asc` | |
| How well the ground's mapped | the ground layer's states | Shares measured, filled, covered, unknown: the coverage behind every other number |
| Height above the ground | `current/surface.asc` over the ground layer | Inside the outline against just outside it: a raised bed's rim (decision 3) |
| Slope | the ground layer | Mean and direction |
| Age | `current/visit.asc` | The newest and oldest walk behind it |

Planning questions become summaries joined with vg_data (phase 3):

| Question | Layers | Knowledge |
| --- | --- | --- |
| Does this bed get enough sun for tomatoes? | sun by month over the growing season | The taxon's light needs |
| Which end of the lawn suits this plant? | sun, compared across the place | The taxon's light needs |
| Will this grow bag be waterlogged after Thursday? | rain exposure (later) + forecast | Place kind, volume, soil |
| How much did the beans grow since last week? | `changes.asc` over the planting | |

### Accuracy

From [decisions.md](../decisions.md#d3-precise-results-simplified-only-for-display):
compute precisely, carry uncertainty, simplify only at display. Every
derived value carries:

- **spread**: p10-p90 across the place, not just the mean. A bed shaded at
  one end is two different beds for a tomato.
- **coverage**: how much of the place the layers actually saw. Below a
  threshold (decision 7) the app says "map this bed to get its sun hours"
  instead of a number.
- **age**: which walks the data came from. A canopy mapped in December says
  nothing about June leaves (until 4.5).
- **assumptions**: the sun layer's (clear sky; the canopy as seen; past
  what's mapped, the skyline layer where it has one, else open), and how
  the site's sun checks agreed with it, when there are any.
- **provenance**: the vg_core version and settings (and later the vg_data
  version) that produced it.

The app decides how much of this to show. vg_core never drops it.

### Storage

Decision 2. The garden lives inside its site directory, so a site's export
carries it:

```
garden-site/
  site.csv
  current/
  layers/
  garden/
    edits.csv     the edit log: every change, in order
    media/        photos by content hash (phase 4)
```

**The edit log is the store.** Every change is an edit (`add_place`,
`set_outline`, `set_place`, `end_place`, `add_planting`, ...) appended as
one line; the garden is the log replayed in order, in memory. This is the
proposal's sync design made the storage too, and it's how the site's own
edits already work:

- appends are atomic enough on a phone: a line torn by a kill is dropped on
  reading, and every earlier edit stands;
- no dependency (the proposal's SQLite isn't in vg_core or the app), Python
  and a text editor read it, and diffs between exports are readable;
- history and undo come free: nothing is overwritten;
- a garden's places number in the dozens and its plantings in the hundreds a
  year, so replaying it is instant. Observations with photos may number in
  the thousands over years: if replay or queries get slow then, SQLite
  comes in as a cache built from the log, not as the store.

Geometry is text (`x y;x y;...`, metres, as the site's edits). Units SI;
dates in the garden's time zone as `YYYY-MM-DD`, instants as UTC.

### Sync

Unchanged from the proposal: **the server orders the log.** Without VG Home
the phone is the only writer and the log is its history. With VG Home, the
home's log is the master: a phone sends its edits, VG Home applies them in
the order received and numbers them, and sends back what the phone hasn't
seen; the phone replays its own unconfirmed edits on top. Conflicts (two
people moving the same bed within minutes) resolve field by field, the
later edit by VG Home's order winning, the overwritten value kept in the
log; observations never conflict. Simpler than CRDTs, and it fits "VG Home
owns the data when present"
([decisions.md](../decisions.md#d2-the-phone-app-stands-alone-vg-home-owns-the-data-when-present)).

Until then, a garden moves between the phone and the PC with the site
(export, `vg dashboard`), as the site's edits do.

### API

```cpp
namespace vg::garden {

class Garden {
 public:
  // Opens site_dir/garden/ (empty if there's none yet).
  static Garden open(const std::filesystem::path& site_dir);

  std::vector<Place> places(const Date& on) const;  // Active on a date.

  // Every change is an Edit; apply() validates, appends and applies it.
  EditResult apply(const Edit& edit);

  // A place's summary over the site's layers as they are now.
  PlaceSummary summarize(const std::string& place) const;
};

}  // namespace vg::garden
```

In vg_core itself (no SQLite, so no separate target needed), with `vg
garden place add|set|end|list` and `vg garden summary` on the command line
and `vg_garden_*` in the C API for the phone (decision 4).

## 1a: places and summaries in core (2026-12-07)

`vg_core/garden.hpp`, `vg garden`, the dashboard's places
([pipeline/garden.md](../pipeline/garden.md)). On a copy of the 12-05 yard,
three 2 m^2 beds drawn on the PC where the sun map is sunny, shady and in
between: 9.1 h a day over the year (5.9-10.1 across it, full sun), 0.0
(shade) and 4.6 (3.3-5.6, part sun: 1 h on December 15, 10 h on June 15),
all 99-100% mapped, as the sun map shows them; a pot off the sun layer
says so. Raised: -0.01 to -0.17 m on flat beds, so the app offers a height
only past 0.1 m.

## 1b: places on the phone (2026-12-07)

C API 8, `vg_garden_*` (list, add, change, end, summarize). In vg_flutter:
the site map draws the places, named; **Add a place** (the pin, top right)
taps a bed's corners on the map, with its name and kind; a tap on a place
opens its sheet: its sun a day over the year with the spread across it and
its class, its best and worst months and the bars by month, how well it's
mapped (no hours under half), its sky view, slope and age; a raised bed's
measured rim offered to confirm; removing it (kept in the history). The
site page lists the places.

## 1c: corners in the yard (2026-12-07)

In a run placed in the site, the recorder's **Mark a place** (the pin under
the sun check): stand at each corner of the bed, hold the phone flat over it
(screen up, so the camera is right above the corner) and tap **Corner**; a
corner within 15 cm of the last is refused; **Done** from three corners asks
the place's name and kind and saves it, as one drawn on the map. A corner is
where the phone is in the AR session's world, turned into the site frame by
the session's placement (C API 9, `vg_site_tracking_frame_placement`: a
walk of it added, else relocalization's). Not yet: the outline drawn over
the camera while marking (the overlay draws the site's layers, not the
garden); its accuracy against a bed's outline drawn on the map, on the
yard.

## Alternatives considered

| Option | Why not (for now) |
| --- | --- |
| SQLite as the store (the proposal) | A dependency in vg_core and the app for dozens of places; the edit log is needed for sync anyway. Kept as a cache built from the log if observations make replay slow. |
| JSON files per entity | No atomic multi-entity edits; no history. Fine for export. |
| Protobuf | Good for messages, not a store. Possibly the wire format for edits during sync. |
| Positions in WGS84 | GPS error (metres) is larger than a bed. |
| CRDT-based sync | Handles multiple masters, but VG Home is the master by decision. |
| Places as raster masks | Brittle across cell-size changes and awkward to edit. Polygons rasterize on demand. |
| One garden per place group (front, back) | See decision 6. |

## Rollout

Each phase is useful alone.

| # | Task | Done when |
| --- | --- | --- |
| 1a | **Places and summaries in core**: the edit log, places, `summarize()` and the place summary over today's layers; `vg garden`; the dashboard shows places and their summaries | On the yard, a few beds drawn on the PC, with sun by month, spread, coverage and age that agree with the sun map |
| 1b | **Places on the phone**: C API `vg_garden_*`; the site map draws places and their names; add a place by tapping corners (decision 1, 2D first); a place's sheet with its summary (sun by month as bars, the class, coverage, age); edit, end | On the phone, the yard's beds drawn and their sun read off |
| 1c | **Corners in the yard** (AR): mark a place's corners by standing at them in a placed run | A bed walked and drawn, against its outline drawn on the map |
| 2 | ~~Sun by month, sun over the site~~ | Done (stage 4) |
| 3 | **Plantings with vg_data**: vg_data's first plant records (light needs: plant-data.md), taxa, `planned` plantings, a light suitability check per planting over the growing season | "Tomatoes in bed 3: 6.4 h a day June-August, enough" on the phone |
| 4 | **Observations and media**: notes, photos, harvests, care; the sun checks moved in | |
| 5 | **Sync with VG Home** | |
| 6 | **Goals and recommendations**: their own design | |

## Decisions for Jacob

1. **Drawing a place: on the map first, then corners in the yard**
   (recommended). 1b taps the corners on the site map (as the edits do);
   1c adds standing at each corner in AR. *Or*: AR only, or the map only.
2. **The edit log as the store, no SQLite** (recommended; changes the
   proposal): `garden/edits.csv`, replayed in memory, as the site's edits.
   *Or*: SQLite as the proposal had it.
3. **A raised bed's height measured and offered** (recommended): the summary
   measures the surface inside the outline against just outside; the app
   offers it ("this bed's rim looks 0.35 m high: right?") and the user's
   answer is what's kept. *Or*: typed only.
4. **Core does the summaries; the app only draws** (recommended): the place
   summary in vg_core through the C API, so the phone, the PC and later VG
   Home agree to the number. *Or*: the app reduces the sun grids it already
   reads (quicker for 1b, but two implementations).
5. **Plantings as a point, line or polygon in a place** (recommended for
   phase 3): a square-foot grid is a drawing aid that makes polygons, not a
   type of its own. *Or*: grids as their own type.
6. **One garden per site** (recommended): front and back yards are one site
   if one run can walk both, else two sites; a site's places can carry a
   group name ("front", "back") for the app to filter by. *Or*: several
   gardens per site.
7. **Coverage below 50% shows no number** (recommended): under half the
   place's area mapped, its summary says to map it instead of giving hours;
   50-80% gives the number marked as partly mapped. *Or*: always a number,
   with its coverage.

Open for later (no decision needed now): where media lives with VG Home
(the phone's copies of large photos), rain exposure's design, and how the
recommender's goals are shaped.
