# The garden: places and their summaries

The gardener's places (beds, containers, borders) in the site frame, and
what the site's layers say about each: its sun by month, how well its ground
is mapped, a raised bed's rim, its slope. Phase 1a of the garden model
([design/garden-model.md](../design/garden-model.md)); in code
`vg_core/garden.hpp`.

## Places

A place is a polygon in the site frame (metres, counter-clockwise) with a
name, a kind (`in_ground_bed`, `raised_bed`, `container`, `grow_bag`,
`lawn`, `border`, `tree_area`, `other`), an optional group ("front",
"back"), height (a raised bed's or container's rim, as the user gave or
confirmed it) and note. Ids (`p1`, `p2`, ...) are never reused; an ended
place is kept, for history.

```
vg garden place add <site> "x y;x y;..." --name "Bed 3" --kind raised_bed
vg garden place set <site> p3 --height 0.35 --group back
vg garden place end <site> p3
vg garden list <site> [--all]
```

They're stored in the site's `garden/edits.csv`, an append-only log: each
change is one line (`add_place`, `set_place`, `end_place`), and the garden
is the log replayed. A line torn by a kill is skipped (and ended before the
next append); a change that doesn't validate (an unknown place or kind, an
outline under 3 points or without area) throws before anything is written.
The site's export carries it.

## Summaries

`summarize()` reduces a site grid over a polygon: each cell counts by the
share of its area inside it (8 x 8 samples a cell, so a 30 cm pot over
6-inch cells isn't distorted), giving the mean, the extremes, the 10th, 50th
and 90th percentiles across the place, and the share of its area with data.

A place's summary (`summarize_place()`, `vg garden summary <site> [id]`)
over the layers there are:

| What | From | Notes |
| --- | --- | --- |
| Sun on each month's 15th, and the year | `layers/sun/hours_MM.asc`, `hours_year.asc` | The class by the year's median a day: full sun (6 h or more), part sun (3-6), shade |
| Status | the sun layer's coverage | `mapped` (80% or more of the place), `partly_mapped` (50-80%), `unmapped`: under half, apps show no hours (the design's decision 7) |
| Sky view | `layers/sun/sky_view.asc` | |
| Ground | `layers/ground/state.asc` | Shares measured, filled, covered, unknown, unmapped |
| Raised | `current/surface.asc` over `layers/ground/ground.asc` | The surface's height over the ground inside (its lower quarter: the soil, past plants) against 0.3-0.8 m outside: a raised bed's rim, roughly, for the user to confirm |
| Slope | `layers/ground/ground.asc` | A plane fitted under the place: degrees, and which way it runs down (from true north, when the site is placed on the Earth) |
| Age | `current/visit.asc` | The newest and oldest walk under it |
| Assumptions | `layers/sun/layer.json` | What the sun layer assumes |

`vg garden summary` also writes every active place's summary to
`garden/summaries.json`, which the dashboard reads: it draws the places on
the site's map, named, with their sun a day and class.

On the phone (C API `vg_garden_*`): the site map draws the places; a place
is added by tapping its corners on the map, or in the yard by standing at
each corner with the phone held flat over it (the recorder's Mark a place,
in a run placed in the site: `vg_site_tracking_frame_placement` turns the
phone's position into the site frame); a tap on one shows its summary, with
a raised bed's measured rim offered to confirm.

On a copy of the 12-05 yard: a bed in the open east, 9.1 h a day over the
year (5.9-10.1 across it), full sun, 5 h on December 15; one under the
trees, shade; one between, 4.6 h (3.3-5.6), part sun, from 1 h in December
to 10 h in June.
