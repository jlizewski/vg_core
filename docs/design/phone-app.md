# The phone app, organized around the site (stage 2.5 on)

Status: Built (2.5a-e, segmentation, 2.6); 2.5f waits for the graphics, the 3D model over the camera is a stretch · Updated: 2026-12-04

## Summary

vg_flutter becomes one app built around **the site's map**. Home lists your
sites; a site opens on its map (the ground, the boundary, what's left to
look at, you); mapping happens in **runs**: a guided sequence of steps
(boundary walk, then ground fill until the ground is done, later stations),
each step recorded, added to the site, and shown on the map. Later features
(planning beds, sun, the garden model) are views and tools over the same map
rather than separate apps.

This settles the questions stage 2.5 (the guided run's screens) raised; the
decisions came from Jacob on 2026-11-21. vg_android is retired: vg_flutter is
the app ([D12](../decisions.md#d12-phone-apps-in-flutter-with-native-capture)).

## Decisions

| # | Question | Decision |
| --- | --- | --- |
| 1 | What is the app organized around? | **The site.** Home lists sites; a site's page is its map, its steps and "start a run". The "constellation of sub-apps" first imagined would all reference the map, so the map is the centerpiece and they become views or tools on it. |
| 2 | How strict is a run? | **A guided sequence** (boundary walk, then ground fill until done, the next step suggested), with **repeat** and **skip**. |
| 3 | The map on the phone | **2D, top-down, drawn by Flutter**; it shows what the dashboard does (ground states, boundary, holes and spots, features) and you. **Heading-up while walking, site-fixed while reviewing.** |
| 4 | The screen during a ground fill | **Camera with the live guidance panel and a minimap.** Stretch: the site's 3D model over the camera, to see what's mapped from where you stand. |
| 5 | Edits on the phone | **Tap the corners** (as on the dashboard) on the review map: not ground, ground, boundary line. To be revisited by feel. |
| 6 | A step that doesn't line up | **Say why, and offer**: add it anyway, discard it, or keep the recording for the PC. |
| 7 | Units | **A setting; feet by default** (vg_core stays in SI). |
| 8 | A run interrupted (tracking lost, app killed) | **The run ends**; a new run starts with a short boundary stretch so it can be placed, until relocalization (stage 5). |
| 9 | Phone to PC | **Export site**: a zip through the share sheet. |
| 10 | Recordings after a step | **Kept until the site is exported**, then offered for deletion (60-150 MB a step; the walk built from it is what the site needs). |
| 11 | Look and feel | **Jacob makes the icons and graphics**; the app takes them as described below. |
| 12 | Drawing over the camera (2.6, and the stretch 3D model) | **Natively, in the camera's GL renderer**, in the same frame as the camera image, with ARCore's view and projection: no lag or drift. Flutter's panel and minimap stay on top as widgets, so the preview stays a platform view. |
| 13 | vg_android | **Deleted.** Its segmentation (on-device labels) was ported first: it runs through vg_core now (see [Labels while recording](#labels-while-recording)). |

## Screens

```
Sites (home)
 └─ Site: the map, the run's steps, what's left ("3 holes, 8 m²"), Start/continue a run
     ├─ Run: the recorder for the current step
     │    boundary walk → (added) → ground fill → (added) → … → ground done
     │    camera + live guidance panel + minimap; Repeat / Skip / Next step
     ├─ Review: the map, site-fixed; tap a hole, a spot, an edit; edit mode
     ├─ Export: zip the site, share; offer to delete recordings
     └─ Walks: the site's walks and recordings (today's Recordings list)
Settings: units, site processing, diagnostics
```

### The run

A run is one AR session (D17). Its steps, in order, each one recording:

1. **Boundary walk**, if the site has no boundary yet (or the run can't be
   placed otherwise: a new run starts with a stretch of boundary).
2. **Ground fill**, with live guidance (stage 2.4), until the ground is done;
   after each fill is added the app says what's left and suggests another.
3. Later stages: skyline, structure and canopy stations.

After each step the recording is added to the site (stage 2.3, 10-20 s); the
next step can't start live guidance until it has, so the app waits for it
(showing progress) before offering the next step. **Repeat** records the same
step again; **Skip** moves on. If the step didn't line up (6), the app says
why and offers its three choices.

If the AR session restarts mid-run (the app was paused, tracking lost for
good), the run's tracking frame is gone: the run ends with what was added,
and a new run starts as in step 1.

### The map

Drawn with Flutter (`CustomPainter`) from the C API: the ground layer's
grids (`vg_site_layers_ground_grid`), the boundary, features, guidance
targets and edits (`vg_site_layers_*`), plus, during a ground fill, live
guidance (`vg_live_guidance_*`: your position, the holes' progress). Colors
as the dashboard's (measured, filled, covered, unknown), unless the graphics
say otherwise. Pinch to zoom, drag to pan; heading-up with you in the middle
while walking (the minimap), site-fixed in review.

The minimap shows the holes filling cell by cell as the phone sees them:
unseen cells yellow, seen ones green (`vg_live_guidance_cells`). Live
guidance's arrow aims at the nearest patch of hole not yet seen, ahead of
you, rather than at the plan's fixed spots ([pipeline/sites.md](../pipeline/sites.md#live-guidance)).
A tilt gauge on the recorder shows how to hold the phone: 40-55 degrees
below the horizon is best ([pipeline/building.md](../pipeline/building.md#how-to-hold-the-phone)).

### Edits

On the site's page, the pencil opens edit mode: pick *not ground*, *ground*
or *boundary*, tap the corners on the map (drawn as you go; undo), add a
note, save (`vg_site_add_edit` on a background isolate: the site's layers
are remade, then the map). Edits are listed under the walks with their size,
when they were made and what the walks since say about them, and can be
deleted after a confirmation (`vg_site_delete_edit`). The same rules as the
dashboard (D16).

### Export

The site's share button zips it (on a background isolate) into
`exports/<site>-<stamp>.zip`, laid out as the phone's folders: `sites/<site>/`
and, if chosen, `recordings/`. Unzipped on the PC it opens with
`vg dashboard --recordings <dir>/recordings --sites <dir>/sites`. The
recordings go in by default only when a walk didn't line up (the PC needs
its recording). After sharing, the app offers to delete the recordings the
site no longer needs (10); one of a walk that didn't line up and wasn't
exported is the only copy, so it's kept. Each export replaces the site's
last.

### Labels while recording

Recordings carry semantic labels again, as vg_android's did, now through
vg_core: the capture plugin labels each depth image from the camera image
taken with it (`vg_segmenter_*`: DeepLabV3 on ADE20K, bundled, run by LiteRT
on the GPU where the phone can). One segmentation thread lives as long as
the AR session; it takes one image being labeled and one waiting, and the
rest are recorded without labels instead of falling behind
([pipeline/semantics.md](../pipeline/semantics.md)).

### Over the camera (2.6, stretch)

The camera image is drawn by the plugin's GL renderer (vg_android's, kept),
which has ARCore's view and projection matrices for the frame. Overlays are
drawn there, after the camera background, in the run's world frame (12):

- **2.6, built**: the boundary as a ribbon on the ground (white; assumed
  stretches magenta, edited blue) and the ground layer's cells as a
  see-through surface (measured light cyan, filled purple, covered red,
  unknown yellow: a palette that shows against grass, leaves and soil),
  fading out with distance, so you can check by looking what the site thinks
  its boundary and ground are. Boundary and Ground switches show or hide
  each. The geometry comes from `vg_site_overlay_*`, in the AR session's
  world, so it appears once a step of the run is in the site and goes when
  the session pauses ([pipeline/sites.md](../pipeline/sites.md#the-overlay-over-the-camera)).
- **Stretch, the site's 3D model**: `model.glb`'s parts (ground, objects,
  canopy, boundary) over the camera, placed the same way; it needs the mesh
  through the C API (`model.glb`'s parts, by name).

## Graphics and icons

Jacob makes them; wiring them in is part of the app's work. What the app
needs, and how to hand it over:

- **Launcher icon**: an adaptive icon, a foreground on transparent and a
  background color or image, each 432 x 432 px (108 dp at xxxhdpi), the
  important part inside the middle 288 px circle; and a 1024 x 1024 px full
  icon for iOS and the stores. PNG.
- **In-app icons** (steps, layers, actions): **SVG**, square, one color where
  they should follow the theme (the app tints them), drawn on a 24 x 24
  grid. Name them by what they mean: `step_boundary_walk.svg`,
  `step_ground_fill.svg`, `layer_ground.svg`, `action_repeat.svg`.
- **Illustrations** (empty states, onboarding): SVG, or PNG at 1x, 2x and 3x
  (`name.png`, `2.0x/name.png`, `3.0x/name.png`).
- **Colors**: a palette (hex values) for the theme and the map's states, if
  you want them to differ from the dashboard's.

Put them in `vg_flutter/assets/` (`icons/`, `images/`, `launcher/`); the app
loads them from there (SVGs through `flutter_svg`), and the launcher icon is
generated from `assets/launcher/` with `flutter_launcher_icons`.

## Rollout

Each useful on its own, in this order:

| # | Task | Done when | Status |
| --- | --- | --- | --- |
| 2.5a | **App shell**: Sites (home), create a site, the Site page; the recorder and recordings move under the site | The app opens on your sites; a run records into the chosen site | Built |
| 2.5b | **The map**: the site's layers drawn from the C API; pan and zoom; units setting | The site's map on the phone looks like the dashboard's | Built |
| 2.5c | **The run**: the guided sequence, waiting for each step to be added, repeat and skip, a step that doesn't line up, an interrupted run; minimap during a ground fill (with live guidance's cells in the C API) | You can map the yard's ground in one run without the PC | Built; done on the phone 2026-12-04 |
| 2.5d | **Review and edits** on the map | You can mark the leaf pile as not ground on the phone | Built |
| 2.5e | **Export** (zip, share) and recordings kept until then | The dashboard opens a site exported from the phone | Built |
| 2.5f | **Graphics**: Jacob's icons and graphics in place | The app looks as designed | Waits on the graphics |
| — | **Segmentation on the phone**: vg_android's on-device model, now through vg_core (labels per depth pixel) | vg_flutter's recordings carry labels again (`vg mcap stats` shows them) | Built |
| 2.6 | **The boundary and ground states over the camera**, in the GL renderer | You can check the boundary and what the phone thinks is ground by looking | Built |
| stretch | **The 3D model over the camera** | You can see what's mapped from where you stand | Not started |

"Built" is built and checked on the PC; each still needs its check on the
phone (vg_core's TODO.md lists them).

Segmentation is needed before the next mapping-quality work, not before
2.5: the ground layer and guidance work without labels, but the canopy (sky
evidence) and the classes need them.

## Open questions

- Edits by tapping corners may feel wrong on a phone (5); tracing with a
  finger is the alternative.
- How much of the map's detail fits a minimap while walking.
- Whether "done" should be the guidance's (no hole above a size) or the
  user's call, with guidance only advising.
