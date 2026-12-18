# TODO

The working list: what's waiting on Jacob, and what's next on the active
plan. Kept current as work lands; the long view is in
[docs/roadmap.md](docs/roadmap.md), the plan behind it in
[docs/design/guided-mapping.md](docs/design/guided-mapping.md#rollout).

Updated: 2026-12-16

## For Jacob

Things only you can do, most pressing first.

- [x] ~~**The landmark test**~~ (done 2026-12-10, yard6; see below) (new, 2026-12-07; any weather with light, the
      app on screen throughout; the build from vg_flutter `app/landmarks`):
  1. **A new site** (call it `yard3`): the run starts with **Landmark**.
     Stand 1-5 m from something fixed with clear detail (a house corner with
     its trim, a door, the shed), start, and step slowly sideways keeping it
     in view until the meter fills (10-20 s); stop. The status line says
     whether it was kept, and how good. Then the boundary walk as usual.
  2. **Leave the recorder** (so the AR session ends), come back, **Start a
     run**: the panel says "Point the phone at" your landmark, with its
     picture. Point at it from about where you captured it, then from a few
     metres to one side. Note how many seconds until "Found where you are,
     from your landmark?", and whether the white line sits on the fence:
     **It lines up** or **Not right**.
  3. **`yard` or `yard2`**: start a run as before (walk until it's placed);
     the run then offers **Landmark**: capture one. Then leave, come back
     and point at it (step 2).
  4. If you can, return to one landmark at another time of day (sun on it,
     then shade) and on another day.
  5. Then export the sites with their recordings and pull the `logs`
     folder (`VgLandmark` lines: each try's timing and why it failed).
  Note anything that felt slow or confusing: how long a try takes on the
  phone is the open question (2-3 a second on the PC's numbers).
- [ ] **The field session** (from 2026-12-07; one run in the yard, the app
      on screen throughout, the latest build from vg_flutter `main`). Each
      part tests something built but never run in the yard:
  - [ ] **Relocalization**: start near the places the site's map
        highlights; is the run placed before you've walked far?
  - [ ] **Structures** (stage 3): a ground fill along the house wall, 2-3 m
        out, looking at its base; then the structure station it offers
        (pan along the roofline until it turns green); the same for a
        fence. **Measure by tape** the eaves at 2-3 points and the fence at
        2, noting where. Tests: does the wall become a facade, and do the
        traced heights match the tape (within about 30 cm)?
  - [ ] **Skyline** (4.4): a skyline station at 2-3 open spots, 3 m or more
        apart (opposite ends of the yard is best), the phone a little over
        level, a full circle at each; any weather with sky to see. Note the
        neighbours' houses and tall trees in view. Tests: does done come at
        sensible coverage, do the spots agree on the far horizon, are near
        things placed believably?
        12-17 (experiment 14): one station, under a 21 m crown, so not a
        skyline check. Redo in the open, away from the woods' edge.
  - [ ] **Canopy** (4.4): a canopy station under each big tree, three spots
        round the trunk, looking up and turning. Note each tree's rough
        spread. Tests: does the (winter) canopy land where the trees are;
        are three spots enough?
        12-17 (experiment 14): two stations; all canopy found is under
        the lidar's. One stood at a single spot (crown base 4.7 m, as the
        lidar); the other's heights spread 2-36 m. Still to do: the
        dogwood/maple, with three spots 1.5 m+ apart.
  - [ ] **Sun checks** (4.6), **sunny day only**: 10-20 spots in sun and
        shade, under the trees and in the open, at 2-3 times of day. Tests
        everything above: which layers agree with what you saw.
  - [ ] **Places** (garden 1c, 1b): mark 2-3 real beds by their corners in
        the run; later draw the same beds on the site's map; tap each: does
        its sun by month look right for that spot?
  - [ ] **Overlay** (2.6): does the boundary line sit on the fence and stay
        put?
  - [ ] Then **export the site with its recordings** and pull the `logs`
        folder; Claude rebuilds the walks (their skyline rays), remakes the
        layers, runs `vg site sun-check`, compares the eaves with the tape.

- [x] ~~Run the vg_flutter phone test~~ (2026-11-20, at night, Pixel 10a):
      session types ✅, magnetometer at 50 Hz ✅, every message type ✅. The
      boundary walk and the first ground fill got **different** tracking
      frames because the app left the screen for ~7 s between them (logcat
      18:43:24-31: UI hidden, then background), which restarts the AR
      session; the frame logic itself is right.
- [x] ~~Push and merge vg_core and vg_flutter~~ (2026-11-20: merged to main).
- [x] ~~Daylight test~~ (2026-11-21 morning): the phone still ran
      yesterday's build (the app process from 11-20 17:29), so no site adding
      or live guidance on it; but the recordings were good (tracking normal
      throughout, one tracking frame for a boundary walk and two fills).
      Replayed on the PC, they found that a fill in the boundary walk's
      session was left out of the site (fixed: `1ec9aec`), and live guidance
      on real phone data agreed with adding the fill on 87% of cells, never
      calling one seen that stayed unknown.
- [x] ~~Next daylight test, with the new build~~ (2026-12-04): the run
      worked end to end: a boundary walk (106 m, closing within 32 cm),
      added, then a ground fill to done; the site's map matched. Feedback
      from it became 2.5c+ (the minimap filling in, the arrow aiming ahead,
      the tilt gauge) and 2.6 (the boundary over the camera).
- [ ] **Try Identify (Pl@ntNet's model on the phone)**, any time, from the
      same build. Once, from `vg_vision` (PowerShell):
      `python scripts/get_base_model.py`, then
      `adb shell mkdir -p /sdcard/Android/data/com.victorygarden.vg_flutter/files/models/plantnet-mnv4s`
      and `adb push data/models/plantnet-mnv4s/model.onnx data/models/plantnet-mnv4s/labels.json /sdcard/Android/data/com.victorygarden.vg_flutter/files/models/plantnet-mnv4s/`.
      In the app: the flower icon on the home screen. Photograph plants you
      know (garden plants, weeds, trees); note what it gets right, and run
      **Benchmark** once. Then pull the `logs` folder: each result and timing
      is in it (VgDart). First check: `example.jpg` from that folder
      (`adb push` it to the phone's Pictures) should give *Serapias neglecta*
      about 19% first, as on the PC.
- [x] ~~Merge the open pull requests~~ (2026-12-05): all of stage 2 and
      relocalization 5.1-5.5 are in main (vg_core #20-#30, vg_flutter
      #1-#8). From now on Jacob reviews and merges every PR; the phone
      checks below all run from vg_flutter's `main` (`flutter run`).
- [ ] **vg_vision #3** (the base model on a phone), whenever you've
      reviewed it.
- [ ] **Mark the leaf pile on the phone** (2.5d): open the yard, the pencil (top right), **Not ground**,
      tap the pile's corners on the map, a note, **Save** (10-20 s while the
      map is remade). The pile's cells should turn covered; the edit is
      listed under the walks, and **Delete** takes it back out.
- [ ] **Export the yard from the phone** (2.5e):
      the yard's share button (top right), Export, send the zip to the PC
      (Drive, Quick Share, or `adb pull /sdcard/Android/data/com.victorygarden.vg_flutter/files/exports`).
      Unzip it to a folder and open it:
      `python -m vg_tools.cli dashboard --recordings <folder>/recordings --sites <folder>/sites`.
      Back on the phone, the app offers to delete the recordings: only say
      yes once the zip is on the PC.
- [ ] **Labels on the phone** (segmentation):
      record any walk (a minute is enough). The recording's result line
      should say "Labels on N of M depth images (LiteRT GPU, X ms each)";
      if it says "No labels" or "LiteRT CPU (GPU failed: ...)", send me that
      line. Then `adb pull` the recording and the `logs` folder; on the PC
      `python -m vg_tools.cli mcap stats <recording>.vgcap.mcap` should show
      the labels.
- [ ] **The overlay on the phone** (2.6): in the yard,
      Start a run and record a boundary walk (or any step). Once it's added,
      the camera shows the site: the boundary as a white line on the ground
      (magenta where assumed) and the ground tinted (light cyan measured,
      yellow holes), with Boundary / Ground switches at the top right. Check
      the line sits on the fence / lawn edge and stays put as you walk and
      turn; note anything that floats, drifts or is offset (a screenshot
      helps). Then pull the `logs` folder ("Overlay for frame" lines).
- [x] ~~Design decisions for the Flutter app~~ (2026-11-21): in
      [docs/design/phone-app.md](docs/design/phone-app.md), D18.
- [ ] **Icons and graphics** for the app, whenever they're ready: launcher
      icon (PNG, 432 px adaptive foreground + background, and 1024 px),
      in-app icons as SVG on a 24 px grid, named by meaning; put them in
      `vg_flutter/assets/` and I'll wire them in (phone-app.md, "Graphics
      and icons").
- [ ] **Deleting vg_android**: fine any time now: its segmentation runs in
      vg_flutter through vg_core (once the labels check on the phone passes).
      Keeping its repository archived costs nothing.
- [ ] *Optional:* mark the leaf pile and the lawn chairs on `yard-guided` as
      *not ground* in the dashboard (Sites → Edit → not ground → click round
      each → Save edit). Guidance then stops sending you to them.
- [ ] *Optional:* make `vg` work directly in PowerShell: add
      `C:\Users\jacob\AppData\Local\Python\pythoncore-3.15-64\Scripts` to
      `PATH`, or use a virtual environment (README, "On Windows"; activating
      it needs `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, which is
      your call).
- [ ] *Optional:* `flutter doctor` reports missing Android cmdline-tools and
      unaccepted licenses; the build doesn't need them yet, Play/release
      builds will.

## Active: day zero, a site from public data

Design: [docs/design/day-zero.md](docs/design/day-zero.md) (Accepted,
2026-12-16; accepted with #74, recorded as D19), from experiments 7-11 in
vg_ws/reports. Next: D3, the app (fetch, seed, show); the plan is in the design's D3 section.

| # | Task | State | Done when |
| --- | --- | --- | --- |
| D1 | Source codes and `sources.json`; ENU-anchored site frame; `vg site seed` builds ground, buildings, house and canopy from files | ✅ #75; yard10 matches experiments 9 and 10; lidar-only buildings (the deck) and the footprint check left for later | yard10 seeded from its geodata matches experiments 9 and 10 |
| D2 | Sun map over a seeded site; C API for the seed job and the public layer | ✅ #76 (C API 16); yard10: the station within 0.5 h of experiment 8's skyline; December's walks match leaf-off on open cells; the walks miss the canopy overhead (experiment 12). vg_flutter's header to 16 with D3 | yard10's day-zero sun map compared with its walks' and the skyline station |
| D3 | The app: fetch (3DEP lidar, our footprint tiles), seed, show the map, draw the boundary; attribution | vg_core part #77: the seed reads fetched EPT folders (laz-perf), keeps its inputs; footprints hosted on our CloudFront (Pennsylvania, experiment 13). ✅ #77; lidar index hosted. App: vg_flutter #34 (GPS fix, fetch, seed, map with sun, buildings, trees, attribution); not yet tried on a phone. Phone seed works (#35). Next: draw the boundary over NAIP imagery, then seed around it: vg_core part ✅ #78 (C API 17, experiment 15). Jacob: switch between NAIP and lidar views with and without crowns to draw on; vg_core part on `dayzero/d3-views` (C API 18, experiment 16), then the app (fetch the image and lidar first, draw, seed) | A new site on the phone shows house, trees and sun from GPS alone |
| D4 | First walk placed against the public layers; public -> walks transform; merge rules; `public_reviews.csv` | | yard10's walks land within experiment 7's numbers, merged without seams |
| D5 | After site 2 (about 2026-12-23): fixes and fallbacks | | Both sites seed and merge |

## Active plan: stage 2, guided capture on the phone

| # | Task | State | Done when |
| --- | --- | --- | --- |
| 2.1 | C API recorder: session type, tracking frame, magnetometer (format 0.2) | ✅ `2ac146f` | The Flutter plugin records guided steps through the C API |
| 2.2 | C API for a site's layers (ground grids, boundary, features, guidance, edits) and their jobs; `vg site delete-edit` | ✅ `eb1e196` | The dashboard's layer views could be rebuilt from it (a ctypes test does) |
| — | vg_flutter recorder parity (agent), the JNI crash fix, keep the screen on while recording | ✅ `fd02a47`..`7beef6e`; shared frame to re-check outdoors | The phone test passes |
| 2.3 | The site pipeline on the phone after each step: `vg_session_*` in the C API; vg_core's apps built for Android and timed on the Pixel 10a (8-12 s replay + 1-3 s add per step; same layers as the PC once a boundary tie-break was made portable); the app adds each guided step to a site and reports it | ✅ vg_core `8620b22`, `26bd64d`; vg_flutter `27dd2fa`; ⏳ the app flow on the phone (next daylight test) | After a boundary walk and a ground fill, the phone shows the same layers as the PC, in acceptable time |
| 2.4 | Live guidance during a ground fill: holes closing as the live map sees them, the next spot and which way to turn (`LiveGuidance`, `vg_live_guidance_*`, `vg live guidance`); on the phone, natively on the recorded frames, with a panel over the camera | ✅ vg_core `808b797`, `9b307c8`; vg_flutter `3339c1a`; ⏳ the daylight test | Walking to a guidance spot visibly closes that hole within seconds |
| 2.5a | App shell around the site: Sites (home), create a site, the Site page (what it has, next step, Start a run, its walks); the recorder runs for one site ([phone-app.md](docs/design/phone-app.md)) | ✅ vg_flutter `app/site-shell` | The app opens on your sites; a run records into the chosen site |
| 2.5b | The map: the site's layers from the C API (on a background isolate), site-fixed, pan and zoom, scale bar, legend; units (feet by default) everywhere | ✅ vg_flutter `app/site-map` `cae2d19`; yard-guided rendered through the app's widget matches the dashboard | The site's map on the phone looks like the dashboard's |
| 2.5c | The run: boundary walk, then ground fills until done; repeat and skip; the next step waits for the last to be added; add anyway / discard / keep for a step that doesn't line up; a restarted AR session ends the run; heading-up minimap during a ground fill (vg_core: a walk is placed by its tracking session when nothing fits better; live guidance's facing) | ✅ vg_flutter `app/guided-run` `a6c858d`; vg_core `stage2/session-placement`; ⏳ the next daylight test | You can map the yard's ground in one run without the PC |
| 2.5c+ | From the first guided-run test (2026-12-04; the run worked: boundary walk, added, ground fill, done; one 120 m² hole after the boundary): the minimap fills in (unseen yellow, seen green; `vg_live_guidance_cells`), and the arrow aims at the nearest unseen patch ahead instead of the plan's fixed spots (on two real fills its turns matched unguided walkers 36% and 42% vs 18% and 27%) | ✅ vg_core `7a98764`, `8dab8c7` (branch `stage2/live-cells`); vg_flutter `336120a`, `dc161cd` (branch `app/minimap-fill`); ⏳ a fill on the phone | Unseen hole cells are yellow on the minimap and change as you look |
| 2.5c+ | Phone tilt: studied (`vg mcap tilt`, 25 walks: below 30 degrees maps under 3/4 of the ground and jumps 2-5x as often; 40-60 best; nothing past 60); now a tilt gauge on the recorder, green 40-55, amber 30-40 and 55-65 (upper end provisional) | ✅ study `c609bb5` (vg_core `stage2/tilt-study`); gauge vg_flutter `app/tilt-gauge`; ⏳ on the phone, and the steep walk | The recorder shows whether the phone's tilt is good for mapping |
| 2.5d | Review and edits on the map: the site page's Edit mode (not ground / ground / boundary, tap the corners, undo, note, save; the layers are remade), and its edits listed with what the walks since say about them, each deletable | ✅ vg_flutter `7280c8f` (branch `app/site-edits`); ⏳ on the phone | You can mark the leaf pile as not ground on the phone |
| 2.5e | Export: the site page's share button zips the site (and, if chosen, its recordings) as `sites/<site>/` + `recordings/`, through the share sheet; then offers to delete the recordings the site no longer needs (never the only copy of a walk that didn't line up) | ✅ vg_flutter `5a1494d` (branch `app/site-export`); the 12-04 yard with its recordings (2.3 GB) zips in 4 s on the PC, unzips identical, the dashboard reads it; ⏳ on the phone | The dashboard opens a site exported from the phone |
| 2.5f | **Next** (when the graphics are ready; otherwise the segmentation port or 2.6). Your icons and graphics in place | waits on the graphics | The app looks as designed |
| — | Segmentation on the phone: vg_android's model (DeepLabV3, ADE20K) through vg_core, not ported Kotlin: a LiteRT backend (`vg_core_litert`, GPU else CPU, Android only) and `vg_segmenter_*` in the C API (version 3); the recorder labels depth images on a segmentation thread, as many as it keeps up with | ✅ vg_core `78194c0` (branch `stage2/segmentation`, #21); vg_flutter `9254ed3` (branch `app/segmentation`, #4); ⏳ on the phone | vg_flutter's recordings carry labels again |
| 2.6 | Over the camera, drawn in the camera's GL renderer: the boundary as a ribbon on the ground (Jacob's idea, 2026-12-04: inspect it in-world) and the ground states as a see-through surface, in a camera palette, with switches; in the AR session's world once a step of the run is in the site (`site_overlay`, `vg_site_overlay_*`); `vg site overlay` draws it on a recording's images to check on the PC (the 12-04 yard: on the fence and lawn edge) | ✅ vg_core `284b9b0` (branch `stage2/overlay`, #22); vg_flutter `08e88ab` (branch `app/overlay`, #5); ⏳ on the phone | You can check the boundary and what the phone thinks is ground by looking |
| stretch | The site's 3D model over the camera | | You can see what's mapped from where you stand |
| 2.7 | Wrap-up: the docs brought up to date with the code (the app's README rewritten; the phone app and guided mapping designs, roadmap, capture format, semantics, code tour, architecture's bindings); D14 decided for the boundary and ground, D17 within a run | ✅ vg_core `58d047f` (#23); vg_flutter `9eeef36` (#6) | Docs match the code |

Stage 2 is built, but for 2.5f (the graphics) and the stretch; what's left
is the phone checks above.

## Next: landmarks (relocalization, part 2)

Plan: [docs/design/landmarks.md](docs/design/landmarks.md) (Accepted,
2026-12-07; L2-L4 built). Something fixed, captured as pictures with 3D
points before a site's first walk, places a return run in seconds;
structure stations add more landmarks as they trace walls.

- [x] ~~Jacob: the decisions~~ (2026-12-07): a landmark before every new
      site's first walk, required; the rest as recommended (XFeat, keep
      images, own solver, overlay confirms, markers optional, station
      landmarks automatic).
- [x] ~~L2, the measure~~ (2026-12-07): on the 12-04 to 12-07 recordings,
      XFeat places views across days to within the truth's own error; the
      wrong fixes come from look-alike walls, and the finder's rule (30
      fitting matches over 4 cells, three agreeing) never went clear on one.
      Recall needs a deliberate capture: the yard test.
- [x] ~~L3, core and C API 11~~ (2026-12-07): `landmarks.hpp`,
      `vg landmark make|locate|consistency`, `vg_landmark_*`.
- [x] ~~L4, the phone~~ (2026-12-07): built; not yet tried in the yard.
- [x] ~~First try (yard4, 2026-12-10)~~: the landmark step couldn't record
      (the recorder refused the `landmark` session type); and an unseen 65 m²
      in the middle of the yard was called outside, not a hole (it reached
      the map's edge through a gap in the seen ground). Both fixed (vg_core
      #62, vg_flutter #26); the landmark test is still to do.
- [x] ~~The landmark test (yard6, 2026-12-10)~~: a capture, then two return
      runs in new AR sessions, each placed from the landmark (clear 3.7 and
      6.2 s in, on replay), one of them a station map matching couldn't
      place. Fixed from it: the self-check's rule (one stray keyframe failed
      a good capture), and looks kept with their camera image. See
      landmarks.md.
- [ ] **Jacob, next**: return to yard6's landmark at another time of day
      (sun on it, then shade) and another day; and once on a site with
      several landmarks (a structure station's too), pointing at the
      station's wall instead of the primary.
- [ ] **Jacob: the landmark test** (from vg_flutter `app/landmarks`, once
      merged). See "For Jacob" above.
- [ ] **Process the 12-07 exports** (`vg_sites/exports/exports`: `yard`,
      `yard2`): the structure and skyline stations, and why `yard`
      relocalized less easily (its station placed only with GPS's help).
- [ ] L5's rest (uniqueness against the site's other keyframes, GPS to pick
      among many landmarks) and L6 (markers), once there are landmarks to
      try them on.
- [x] ~~The finder on return visits~~ (2026-12-15, branch
      `landmarks/return-visits`, C API 14): experiment 4's four changes
      checked on the reloc truth set (`vg_ws/reports`, experiment 5). On by
      default: fixes whose fitting matches all lie on one flat surface are
      dropped (the yard7 patio look-alike), and fixes far off the run's GPS
      heading are vetoed (`vg_landmark_finder_add_gps`). Built but off:
      the flat-surface mask, agreement within a time window, and
      re-acquisition (each added near misses or churn).
- [x] ~~**vg_flutter**: feed the finder the run's GPS fixes~~ (2026-12-16,
      vg_flutter #33): with the relocalizer's, so the heading veto works on
      the phone.
- [ ] Flat fixes back in once the GPS heading is known to about 15°: the
      flat-match test costs yard9's walk 18 s (its patio fixes were right).
- [x] ~~Recall: a third of the truth set's trials were never placed~~
      (2026-12-15, experiments 5-6): the late walks look at the ground
      (41-45 degrees down, 1-9% structure). Pooling the matches of the last
      6 s in one fit (`locate_pooled`, `vg landmark locate --pool-s`):
      31 of 36 placed (was 23), 19 right, 1 wrong (a 1.18 m near miss),
      median 14 s to a right placement (was 35 s). Image retrieval alone
      (DINOv2) is too coarse to place a run (2.1 m / 21 degrees a view).
- [x] ~~Pooled fits in `LandmarkFinder` and the C API~~ (2026-12-16,
      branch `landmarks/finder-pooling`, C API 15): `FinderOptions::pool_s`
      6 s; `pooled_views`, `own_inliers` in the finder state. Half the
      pooled fixes are echoes of an earlier view (none of their own
      matches); counting them is what places 31 of 36, so they count
      (`pool_own_inliers` 0).
- [x] ~~**vg_flutter**: C API 15~~ (2026-12-16, vg_flutter #33): a
      `VgLandmark` line per finder try (fix or why not, matches, its own,
      views pooled, timings). Not yet tried on a phone: the finder's memory
      and locate time per try with pooling are to check on the next yard
      test.
- [x] ~~Check the C++ finder end to end on the truth set~~ (2026-12-16):
      31 of 36 placed, 18 right, 2 wrong, median 25 s to right (the replay
      said 19, 1, 14 s: its mid-walk trials started with a full pool). See
      landmarks.md.
- [ ] Guidance to look up at structures when a run's views show mostly
      ground; retrieval as a prior (which landmarks to try, rough heading)
      if needed.

## Next: stage 5, relocalization (planning)

Plan: [docs/design/relocalization.md](docs/design/relocalization.md)
(Draft). A new run finds the site while it walks, by matching its live map
against the site, guided toward parts that match well and confirmed on the
overlay; then the overlay, live guidance and adding steps work from the
start.

- [x] ~~Jacob: the six decisions~~ (2026-12-04): as recommended (automatic
      in a run's first step, always confirmed on the overlay at first, the
      compass as a ±30° prior, visual recognition only if needed, the target
      60 m / 80% / never wrong, Jacob records return visits for 5.5-5.6).
- [x] ~~5.1, the truth set~~ (2026-12-04): 14 walks of the yard over six days
      (10-09 to 12-04) placed in one frame, in `vg_sites/reloc/`
      (`truth.csv`); GPS placed two October walks 3-4 m off on the way.
      The 2026-11-20/21 recordings are of another place: a second site,
      if it's useful.
- [x] ~~5.2, the relocalizer and `vg reloc eval`~~ (2026-12-04): with GPS
      as a prior that can't vouch for a fit (a new registration setting),
      and a placement clear once the best fit agrees over two tries, 17 of
      39 trials placed right within 60 m (44%), none wrongly; the 80% target
      isn't met, and the data caps it near 67%. A simulated compass didn't
      help: the ambiguity is position, not heading.
- [x] ~~Jacob: where next for stage 5~~ (2026-12-04): guide the walk (5.3).
- [x] ~~5.3, the localizability map~~ (2026-12-05): `vg site localizability`;
      each walk's patches against the other days' walks. It predicts which
      trials place (AUC 0.72; trials walking where it's high placed right
      within 60 m 9 of 13 times, against 17 of 39 from anywhere). The first
      try, discs of the site's own map matched back against it, didn't
      (AUC 0.51). On the dashboard: a site layer, and a Localizability button.
- [x] ~~5.4, the C API~~ (2026-12-05): `vg_relocalizer_*` fed from the live
      map builder, the candidate's overlay, `vg_site_place_tracking_frame`
      (kept in relocalized.csv; live guidance, the overlay and adding steps
      honor it), the localizability layer. Found and fixed on the way: a
      windowed build wrote the whole walk's path. Re-measured as the phone
      computes it: 12 of 39 trials placed right within 60 m (31%, was 44%),
      none wrongly.
- [x] ~~5.5, the phone~~ (2026-12-05): built (vg_flutter #7, in main);
      not yet tried in the yard.
- [x] ~~A better matcher~~ (2026-12-05): free-space consistency (a fit
      that puts beds where the walk saw lawn loses), in the relocalizer at
      weight 1: 14 of 39 trials right within 60 m (36%, from 31%), none
      wrongly; heights in the coarse search didn't help. `vg reloc eval
      --cache` now makes a matcher change a few minutes to measure.
- [x] ~~First relocalization in the yard~~ (2026-12-05): placed twice (one
      after 97 m, right; one after 47 m, a near miss, 7°); see
      relocalization.md. The logs were lost to a layout error (fixed,
      vg_flutter #9). "Find where to start" failed on the phone: try it
      again with #9's build, and pull the logs.
- [x] ~~A steep-tilt walk~~ (2026-12-05, `yard2`, 72-77°): better depth (two
      to three times as many confident readings) but half the ground per
      frame. The gauge's green 40-55 stands; above 65 is slow rather than
      bad: worth making the upper amber wider (to 70?) — Jacob's call.
- [ ] **Kick-starters for relocalization** (Jacob's idea): a GPS circle on
      the map the user drags to where they are, as a switchable hint; later
      structures. Measured with simulated taps (2026-12-05): an honest tap
      helps (18 of 39 trials, from 14, none wrong, with an 8 m circle for
      3-5 m taps), but a wrong one forced wrong placements. Safeguard
      (refuse when the fit outside the circle isn't clearly worse, ratio
      0.9): honest taps lose nothing; wrong taps' forced placements 8-9 ->
      0-1. Map screen built (C API 4; vg_flutter "Mark where I am", 8 m
      circle). Next: Jacob tries it in the yard.
- [x] ~~5.6, return visits~~ (2026-12-05): a relocalized run's first step
      is refined from the accepted placement with the whole step
      (refine_alignment), not only checked there; later steps follow it.
      Over the truth set's tries: right placements 0.42 -> 0.29 m mean
      error over the walk, 29 of 63 near ones become right, none made
      worse by more than 9 cm; it neither rescues nor catches wrong places
      (the clear rule's job). The check is a whole return visit in the yard.
- [ ] **Jacob: relocalization in the yard** (5.5's check, and 5.6 when it
      works), on a day other than the
      site's walks:
  1. The yard's page: **Find where to start** (minutes; leave the app open),
     then **Where to start**: green where a run can find its place.
  2. **Start a run** from a green area and record the first step (a stretch
     of boundary). The panel says "Finding where you are in the site"; walk
     past beds, fences and posts.
  3. If it says "Found where you are in the site?": check the white line
     lies on the fence; **It lines up** or **Not right**.
  4. Note how far you'd walked when it found it (or that it didn't), and
     whether it was right; then pull the `logs` folder (`VgRelocalize`
     lines: each try, how long it took).
  Start a few runs from different places, green and not.

## Next: stage 3, structures (planning)

Plan: [docs/design/structures.md](docs/design/structures.md) (Accepted
2026-12-05; part 2 Proposed 2026-12-11). The yard has no free-standing structure (its biggest covered
region is 1.6 m²); its structures are at the edge (79 of 189 boundary
points on structure: the house wall, the fences). So the plan adds
**facades** (a wall's base line and the height along it, traced against
the sky) and builds them first; footprints wait for a site with a shed.

- [ ] **Part 2, the rework after yard7** (Accepted 2026-12-11, in
      structures.md): a wall walk (along the structure 2-4 m out, the path
      on the minimap and on the ground over the camera), walls from the 3D
      map's vertical surfaces instead of label cells, heights by carving
      with every walk's sky rays, stations only to fill gaps (as targets on
      the minimap and over the camera). yard7's facades came in 36 pieces,
      and its station was placed wrong by a bug (fixed: vg_core #64).
  - [x] ~~Jacob: the five decisions~~ (2026-12-11): as recommended.
  - [x] ~~S1, first look~~ (2026-12-11, prototype): walls from the walks'
        voxels, square to the site's dominant direction: clean on yard6
        (9 walls, not 60 facades), but walls appear only where a step looked
        at them; the walks we have look down. The wall walk below decides it.
  - [x] ~~Jacob: a wall walk by hand and the tape heights~~ (2026-12-11):
        three free walks along yard7's house; eaves 4.27 m, ridge 5.49 m,
        deck 1.7-1.8 m and its railing 3.05 m, chain link 1.22 m
        (`vg_sites/free-walks-12-11/tape.md`).
  - [x] ~~S1 walls from the 3D map, S2 the eave~~ (2026-12-11): the house's
        walls and the deck's edges (yard7: 4 facades, not 38; 0 stations,
        not 20); eaves from depth's top 3.9-4.7 m (tape 4.27). The roof's
        ridge can't be placed from the front alone (an upper bound, kept but
        not used): open.
  - [ ] S3 the wall walk step, S4 stations as targets (2026-12-11, in
        review): `wall_walk.csv` planned with the layer (along walls still
        needing rays, 3 m out; the boundary's structure edges on a site with
        no walls from the 3D map); the `wall_walk` session type (C API 13);
        on the phone the path on the minimap and as a ribbon over the
        camera, two coverage bars, the minimap in every guided step, a
        station as a post and arrow over the camera.
  - [ ] Jacob: a guided wall walk in yard7 (S3's measure: the house's walls
        and tops from one walk round them, without a station), and walking
        to a station by its marker (S4's).
  - [ ] S5 footprints; the roof from rays at several distances or the side.
- [x] ~~Jacob: the six decisions~~ (2026-12-05): as recommended.
- [x] ~~3.1, rooflines from the existing walks~~ (2026-12-05): `vg roofline`.
      Where checkable (fence tops, which depth maps too) the rooflines are
      unbiased (-0.01 m) and off by 0.21 m within 5 m of the camera, 0.31 m
      overall; walks agree to 0.1-0.3 m. But walks rarely see a structure's
      top (sky in 10-20% of frames): the house's top by one walk only
      (3.2-4.7 m). The boundary's structure stretches are mostly fences: the
      base comes from the semantic map's structure cells instead.
- [ ] **Jacob: a few heights by hand** (the house's eaves at two or three
      places, a fence top), the check for the house's rooflines.
- [x] ~~3.2, the structures layer~~ (2026-12-05): rays as evidence in each
      walk (rooflines.csv), facades from the semantic map, heights per
      0.5 m (traced / depth / edited / unknown), `vg site structures`, on the
      dashboard's map and in the 3D model; edits (structure_height along a
      wall, not_structure) from `vg site edit` and the dashboard. On
      yard-guided: 21 facades (the fences, 1.0-1.6 m), 23 stretches traced,
      104 from depth. Not yet: structure edits on the phone (C API); merging
      a fence found twice side by side.
- [x] ~~3.3, stations~~ (2026-12-05): where to stand for unknown, depth
      (2 m or more) or doubtful stretches, about as far back as they're
      likely tall, on the site's walkable ground; stations.csv, on the
      dashboard's map. On yard-guided: five, for short unknown facades at
      the boundary's corners; the house's wall isn't a facade yet (no walk
      went along it).
- [x] ~~3.4, the phone: the structure station step~~ (2026-12-05): live
      tracing over the camera (LiveRooflines, C API 5, vg_flutter's station
      step).

## Next: stage 4, sun over the whole site (planning)

Plan: [docs/design/sun.md](docs/design/sun.md) (Draft, 2026-12-06). One sun
map for the site, by month, shaded by everything: what depth maps, the
structures (3.6), the canopy, and the skyline beyond the boundary. Today
there's a sun map per walk only; the canopy isn't used (and `yard-guided`
has none: its walks looked down); there's no skyline.

- [x] ~~Jacob: the six decisions~~ (2026-12-06): as recommended.
- [x] ~~4.1, the site's sun layer~~ (2026-12-06): `vg site sun` (and `vg
      site ground`): hours by month, the year, the sky view, shaded by the
      surface, the structures and the canopy; on the dashboard. The same
      yard: 3664, 2410 or 1594 median hours a year by site, the difference
      the canopy (none seen by the 11-18 walks); what depth maps takes a
      fifth to a quarter everywhere. The canopy matters most and is known
      least: the canopy station (4.4) and the check (4.6) come before the
      skyline for this yard.
- [ ] 4.6, the sun check (built ahead, 2026-12-06): `vg site sun-check`
      against the phone's Sun check (vg_flutter). **Jacob**: on a sunny
      day, a run placed in the yard, Sun check at 10-20 spots (in sun and
      in shade, under the trees and in the open), at two or three times of
      day; then pull the site (layers/sun/checks.csv).
- [ ] 4.4 (first half), the canopy station (2026-12-06): `CanopyStation`,
      C API 6 (`vg_canopy_station_*`); the phone's step (vg_flutter).
      **Jacob**: on the sunny day of the sun checks, a canopy station under
      each big tree (look up and turn a full circle, from three spots
      around it), then add the run and pull the site; `vg site sun-check`
      then says whether the canopy now agrees.
- [x] ~~4.2, the skyline from existing walks~~ (2026-12-06): `vg skyline`.
      The walks don't give it: coverage depends on how the phone was held
      (the 11-18 walks, looking down: 1 of 72 directions), a frame's edge
      under a tree is a gap in the canopy, crossing rays places no better
      than chance, and two walks rarely look the same way from the same
      spot. The 12-05 walks' horizon is low (4° median): 0.3-1.3 h a day.
- [ ] 4.4 (second half), the skyline station (2026-12-06): `skyline_rays()`
      (walks keep `skyline.csv`), `SkylineStation`, C API 7; the phone's
      step (vg_flutter). **Jacob**: on the sunny day, a skyline station at
      two or three open spots of the yard (3 m or more apart, the phone a
      little over level, a full circle at each), then add the run.
- [ ] 4.3, the skyline layer (2026-12-06): `vg site skyline`, in the sun
      layer and the sun check. On a copy of the 12-05 site: 50 of 72
      directions, 106 hours a year. Waits on the skyline stations to be
      checked; then **Jacob**: rebuild the yard's labeled walks
      (`vg replay`) so they add their skyline rays too.

- [x] ~~The sun on the phone's site map~~ (2026-12-06, vg_flutter): a month
      slider, the year, the sky view, gardeners' classes; a spot's sun by
      month on tap.

## Next: M2, the garden model (planning)

Plan: [docs/design/garden-model.md](docs/design/garden-model.md) (Draft,
refreshed 2026-12-06). Places (beds, containers) drawn in the site frame,
summarized over the site's layers (sun by month with its spread, coverage,
age), stored as an edit log with the site; then plantings with vg_data.

- [x] ~~Jacob: the seven decisions~~ (2026-12-06): as recommended.
- [x] ~~1a, places and summaries in core~~ (2026-12-07): `vg garden`,
      `garden/edits.csv`, `summaries.json`, the dashboard's places. On a copy
      of the 12-05 yard the beds' sun agrees with the sun map. **Jacob**,
      any time: draw the real beds (`vg garden place add`, or wait for 1b
      on the phone).
- [x] ~~1b, places on the phone~~ (2026-12-07): C API 8 `vg_garden_*`; the
      site map draws places; Add a place (tap the corners); a place's sheet
      with its sun by month, class, coverage, a raised bed's rim to confirm.
      **Jacob**: draw the yard's beds on the phone and see whether their sun
      looks right.
- [x] ~~1c, a place's corners marked in the yard~~ (2026-12-07): the
      recorder's Mark a place (C API 9, `vg_site_tracking_frame_placement`).
      **Jacob**: in a placed run, mark a bed by its corners and compare it
      with the same bed drawn on the map.

Next, phase 3 (plantings and the light check) needs plant knowledge:
[docs/design/plant-data.md](docs/design/plant-data.md) (Draft, refreshed
2026-12-07).

- [x] ~~Jacob: the eight decisions~~ (2026-12-07): as recommended.
- [x] ~~vg_data step 1~~ (2026-12-07, vg_data #1): schema, validation, build,
      37 vegetables and herbs from four extension publications (Iowa State,
      Virginia Tech, Colorado State). **Jacob**: spot-check a handful of
      rows (the PR has the table) against their sources; make vg_data public
      and cut its first release when you're happy (decision 8).
- [x] ~~1b, the reader in vg_core~~ (2026-12-07): `vg::knowledge::Dataset`,
      C API 10 `vg_knowledge_*`; the phone's Plants list (vg_flutter).
- [ ] Garden phase 3: plantings, the light check, the garden's frost dates.

## Follow-ups

Small things noticed along the way, not yet scheduled.

- vg_flutter: opening Recordings from the recorder doesn't pause the AR
  session (going Home does); the whole app is portrait-only.
- vg_flutter: the overlay and live guidance only work once a step of the
  run is in the site (the session's world is placed by it); relocalization
  (stage 5) would place a run from its start.
- vg_flutter: labeling is always on with depth; vg_android had a model / off
  selector. Add a setting if labeling slows or heats the phone.
- vg_flutter: the APK carries LiteRT and the model (about 11 MB per ABI) and
  ONNX Runtime for Identify (about 18 MB); one runtime would do if Identify
  stays.
- `recording-20261118-122823` (the false start before boundary1) has its own
  tracking frame and isn't in `yard-guided`.
- Night recordings (2026-11-20): depth confidence mostly under 64/255,
  tracking limited by light several times, a 2.6 m pose jump on recovery.
  Fine for testing the app; not for mapping. Worth knowing for 2.4: guidance
  should say when it's too dark to map.
- Does ARCore keep its world frame across a short pause? Its logs mention
  pause/resume handling. If it does, the app could keep the tracking frame
  over brief pauses instead of always making a new one; needs a test
  (record, pause a few seconds, record the same spot, compare poses).
- Live guidance is cautious: on the yard it ended with 10.1 m² unseen where
  adding the fill left 8.1 m² (it misses some cells the full pipeline
  resolves from every frame, not just keyframes). Fine for guidance; could
  be tuned with phone data.
- The release build is rebuilt by the first `vg` app run after C++ changes
  (several minutes after a big change); the dashboard's first job shows it.

## Later stages

From [the rollout](docs/design/guided-mapping.md#rollout): 3 structures
(footprints, stations, roofline tracing), 4 skyline and canopy, 5
relocalization (a research track alongside). D14 is decided for the boundary
and the ground and D17 within a run; the rest of each stays Proposed until
its stage is built.
