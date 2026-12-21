# Landmarks: finding the site in seconds (relocalization, part 2)

Status: Accepted (decisions 2026-12-07); L2-L4 built, first tried in the yard 2026-12-10 (yard6) · Updated: 2026-12-10

## Summary

A **landmark** is something fixed (a house corner with its trim, a shed
door, a meter box) captured as pictures with 3D points behind them, placed in
the site. Pointing the phone at it places the run in a second or two, from
the picture alone. Today a run must walk 50-100 m for its map to match the
site's shape, and even then it's placed only about a third of the time.

Every new site starts with one landmark, captured before the first walk
(Jacob, 2026-12-07), so a site can always be picked up again. **Structure
stations** capture more as they go: they already stand still in front of
walls with depth and segmentation running, and once added they're placed, so
every wall they trace becomes a landmark at no extra cost.

## Goals / Non-goals

Goals:

- A return visit placed within seconds of pointing the phone at the
  landmark, right to within the overlay's check (about 0.3 m and 2°) before
  the first step refines it.
- Robust to time of day, weather and season: matched on structures only,
  with each visit's look of the landmark kept.
- Never a wrong placement accepted unseen: confirmed on the overlay, as
  today.
- More landmarks from structure stations, so any mapped wall in view can
  place a run.

Non-goals (for now):

- Hosting anything off the phone (no Cloud Anchors).
- Telling sites apart by picture (GPS picks the site).
- Placing from vegetation, lawn or sky.

## Background

What relocalization learned ([relocalization.md](relocalization.md)):

- **Matching the yard's shape** places 31-36% of trials right within 60 m
  walked, never wrongly. Its failure is the right heading in the wrong
  place, along repeating structure: a geometric limit, not a tuning one.
- **The first yard test** (2026-12-05) placed runs after 47 and 97 m. On
  2026-12-07 the `yard` structure station was placed only with GPS
  narrowing the search, its best fit 1.47x its rival; `yard2` without.
  Jacob: "clunky and slow", and much harder in `yard` than `yard2`.
- **Decision 4 there** kept visual recognition in reserve "if geometry
  isn't enough". It isn't.

What we have to build on:

- **Segmentation on every frame** ([semantics.md](../pipeline/semantics.md)),
  on the phone (LiteRT) and the PC (ONNX Runtime): ground, plant, tree,
  structure, sky, dynamic. Structure is the model's second-best class (88% on
  the 10-16 walk).
- **Depth and the AR pose** per frame, and gravity from the AR session.
- **Structure stations** (stage 3) and the structures layer's facades.
- **The overlay** (2.6) to confirm a placement, and `refine_alignment()` to
  correct it with the first step (5.6).
- **Recordings** from 10-09 to 12-07 with camera images and the truth set's
  placements (`vg_sites/archive/reloc/`): enough to measure all of this offline.

## How it's done elsewhere

The established recipe for placing a camera in a known place (e.g. hloc,
Sarlin et al. 2019; the long-term localization benchmarks of Sattler et al.
2018) is: find which stored view it resembles, match local features to that
view's 3D points, and solve the camera's pose from the 2D-3D matches with
RANSAC. The parts, and the choices for us:

| Part | Options | For us |
| --- | --- | --- |
| Local features | ORB (ORB-SLAM), SIFT; learned: SuperPoint, DISK, ALIKED, **XFeat** | **XFeat** (2024, Apache-2.0): built for phones, tens of ms on a CPU, far steadier than ORB under lighting change. ALIKED + LightGlue (permissive licenses) as the stronger comparison. Not SuperPoint: its weights are non-commercial only. Not ORB alone: it fails across lighting. |
| Matching | Nearest neighbour + ratio test; learned matchers (LightGlue) | Mutual nearest neighbour + ratio test with XFeat; LightGlue if the measure says it's worth it. |
| Pose | P3P / EPnP + RANSAC; with gravity known, a 2-point solver for 4 DoF | **Gravity-aware, 4 DoF** (x, y, z, heading): the AR session knows down, so 2 matches make a hypothesis; then a least-squares refine. Our own, on Eigen (a few hundred lines); no OpenCV. |
| Change over time | Semantic masking (Stenborg et al. 2018; Toft et al. 2018); **experiences**: keep each visit's look (Churchill & Newman 2013) | Both: match only on structure pixels, and keep each confirmed visit's keyframes. |
| Which view? | Global descriptors (NetVLAD, AnyLoc with DINOv2) | Not needed for one or two landmarks; with many (structure stations), GPS narrows to the nearby ones first, and a global descriptor only if that isn't enough. |
| Markers | AprilTag, ArUco | An option: a printed tag on a post is exact and indifferent to light. |
| Hosted | ARCore Cloud Anchors, Geospatial API | No: images leave the phone, a connection is needed, anchors expire within 365 days, and backyards aren't in Street View. |
| Dense matchers | LoFTR, RoMa, MASt3R | Most robust across seasons, too slow for the phone; useful on the PC to check results. |

## Design

### What a landmark is

A landmark is a few **keyframes** of one fixed thing, each with:

- the **image** (JPEG, about 100 KB), so features can be re-extracted with a
  better model later;
- the camera's **pose in the site frame** and its intrinsics;
- its **features on structure pixels**: keypoints, descriptors, and each
  one's 3D point in the site frame (from depth), with its depth confidence.

Kept with the site:

```
landmarks/
  landmarks.csv          id, kind (primary | station | marker), name, created,
                         source walk, facade (for a station's), quality
  <id>/keyframes.csv     keyframe, visit, time, pose (site frame), intrinsics
  <id>/<keyframe>.jpg
  <id>/<keyframe>.feat   keypoints, descriptors, 3D points (binary)
```

Each landmark keeps at most about 12 keyframes: the most different views and
looks (angle, time of day, season), older ones dropped first when they add
nothing.

### Capturing the primary landmark (every new site)

1. **Before the first walk**, the run's first screen: "Pick a landmark:
   something that won't move: a house corner, a door, the shed. Stand 1-5 m
   from it."
2. The camera view **tints what will be used**: structure pixels with
   confident depth, the features found there as dots.
3. The user **sweeps side to side** (about 10 s). A meter fills from the
   usable points, how they spread over the frame and the angles seen, and
   says what's wrong when it stalls ("mostly plants: aim at the house or a
   fence"; "too far"; "too dark").
4. Done: the landmark is kept in the world of the AR session that captured
   it. The boundary walk follows in the same session, so when it's added
   (and becomes the site's first walk, as today) the landmark is placed with
   it. (Built so, rather than setting the site's frame at the landmark: a
   landmark is placed through its session like any walk, so refining a
   session's placement moves its landmarks too.)

**Self-check**: before accepting, the capture's later keyframes are placed
against its earlier ones as a return visit would be. A landmark that can't
place itself, or that matches itself in several places (a picket fence,
plain siding), is refused with the reason.

### Returning: placing a run from a landmark

1. A run on a site with landmarks starts with "Point at your landmark" (its
   picture shown), or at any landmark nearby once there are several.
2. Each frame (a few a second, on a thread of its own): features on
   structure pixels, matched to the landmark's keyframes; the 4-DoF pose by
   RANSAC from 2D-3D matches; checked by inliers (count, spread over the
   image, reprojection error, and spread in height: matches all on one flat
   surface are dropped), against the run's GPS heading once GPS knows it,
   and by **agreement over consecutive frames** (as the relocalizer's clear
   rule). See "Return visits on the truth set" below.
3. Once clear: the overlay drawn at that placement; **It lines up** /
   **Not right**, as today (relocalization decision 2).
4. Accepted: the AR session is placed (`relocalized.csv`, as now); the
   first step refines it (5.6); and this visit's best keyframes are **added
   to the landmark** as a new look.
5. Not recognized after about 20 s: it says why (few structure points, too
   dark, nothing matched) and falls back to today's map matching.

A landmark's placement is evidence, not a prior: it rests on its own
geometry (inliers of a pose), so unlike GPS or a tap it can make a placement
clear. The overlay confirms it until real runs show how often it's wrong.

### Structure stations as landmarks (two birds, one stone)

A structure station already looks at a wall from a few metres, steadily,
with depth and segmentation. While it records, it keeps keyframes the way a
capture does (every 0.5 m or 10° of movement, structure pixels only). When
the station's step is added to the site, its placement puts those keyframes
in the site frame, and they become a **station landmark** for that facade.
Nothing extra for the user to do.

- **Quality and uniqueness**: each is scored as a capture is, and tested
  against the site's other keyframes: a wall that matches elsewhere too is
  kept out. Windows, doors and trim score well; plain siding and pickets
  don't.
- **Accuracy**: a station landmark is as exact as its station's placement
  (typically 0.1-0.3 m), unlike the primary, which defines the frame. The
  first step's refinement absorbs that.
- **Return visits** can then start wherever a mapped wall is in view, not
  only at the primary. With several landmarks, GPS narrows the candidates to
  those within about 30 m, matched in order of distance.
- **After the fact**: recordings keep their camera images, so stations and
  walks already recorded (12-07's structure stations, and any walk passing
  close to a wall) can yield landmarks offline, without a new visit.

### Markers (optional)

A printed AprilTag, fixed to a post or wall, as a landmark of kind `marker`:
detected exactly in any light, its size known. Offered in the capture screen
("or use a printed marker"); never required.

### Existing sites

`yard` and `yard2` have no landmark and keep their frames. On the next visit,
once a run is placed (by map matching, as today), the app asks to capture
one; it's placed by the run's placement.

### On the phone

- The feature model through an `InferenceBackend`: ONNX Runtime on the PC
  and on the phone (Maven's onnxruntime-android, which the app already
  carried for Identify; LiteRT needs a .tflite, and XFeat's conversion tools
  don't run on this PC's Python). XFeat exported at 640 x 352 is 2.6 MB.
- Matching and the pose solver in vg_core, C++ on Eigen.
- C API 11 as built: `vg_landmark_extractor_*`, `vg_landmark_capture_*`
  (frames in, the meter out), `vg_site_add_landmark` (a landmark from a
  recording), `vg_site_landmarks`, `vg_site_remove_landmark`, and
  `vg_landmark_finder_*` (`_add` per frame, `_reject`, `_accept`: places
  the run's session and adds the look).

## Accuracy

Each placement reports its inliers, their spread, the reprojection error,
and how many frames agreed. The harness reports, per trial, the error
against the truth set (position at the camera, heading), so the clear rule's
thresholds are chosen from measurements, as the relocalizer's were.

## Measuring it first

Before any phone work, `vg landmark eval` (with a Python experiment first, as
`reloc_experiment.py`):

- **Landmarks**: cut from recordings: the first seconds of each day's walk
  near the house (all start there), and 12-07's structure stations, placed
  by the truth set.
- **Queries**: frames from the other days, at other times of day (10-09 to
  12-07: two months of autumn, morning and afternoon).
- **Report**: recognized or not; pose error against the truth; any wrong
  placement passing the clear rule (must be none). Compared: XFeat vs
  ALIKED + LightGlue vs ORB; structure-only vs all pixels; 4-DoF vs 6-DoF;
  one look vs several.

Done when it says which features and rule to build, and whether a landmark
captured on one day places runs on the others.

### What the recordings said (L2, 2026-12-07)

The yard's recordings of 12-04, 12-05 and 12-07, none made for this: a
landmark from the first 20 s of each (`vg landmark make --to 20`), and every
recording replayed against all of them every 0.5 s (`vg landmark locate
--site`), each fix judged against where the site places both recordings.
A view *faces* a landmark when, by that truth, 30 or more of its points fall
in the view's image, seen from within 60 degrees of a keyframe's direction.

- **The pieces work.** In the same session every fix is right (0.00-0.05 m);
  across days, where the truth is sound, 12-05's landmarks place 12-04's walk
  0.23-0.28 m and 2-3 degrees from the truth (median), which is about how
  well the truth itself is known (12-05's runs were placed by relocalization,
  one 7 degrees off). XFeat takes 3-4 ms a view on the PC, a whole try under
  10 ms.
- **Wrong fixes come from walls that look alike.** With loose thresholds (10
  fitting matches, 2 cells) some views were placed 90 or 176 degrees off,
  nearly all against the landmark cut from the 10:33 structure station, whose
  roofline and siding repeat round the house's corners, and bunched in one or
  two cells of the image. Requiring 30 fitting matches over 4 cells keeps the
  right ones that matter; the finder's three agreeing fixes, then the overlay,
  are the rest of the guard.
- **The finder at the defaults** (30 fitting matches over 4 cells, three
  fixes agreeing within 0.3 m and 2 degrees) went clear in 6 of the 7
  replays and never wrongly: the same session's landmark within 0.04 m;
  12-04's boundary walk from 12-05's landmarks after 93 s, 0.27 m and 2.3
  degrees from the truth; and one "near" (0.43 m, 4.5 degrees) on a 12-05 run
  whose own truth is that uncertain. Single wrong fixes remained (10 of the 75
  judged, 9 of them against the station's look-alike walls); none lasted
  three views.
- **Recall can't be judged from these.** Walks and stations don't look at
  any one thing for long, so few views face a landmark (330 of 6,795 tries),
  and those mostly at a glance. That is what a deliberate capture, and
  pointing at it on return, changes: the first yard test measures it.
- **The depth's field of view**: ARCore's depth is 16:9 on the Pixel 10a
  while the CPU image is 4:3. The recorder writes the depth's intrinsics as
  the image's scaled (the same field of view); matching consecutive views
  agreed better that way than with the depth as a crop of the image's middle,
  so the maps aren't stretched. (`vg landmark consistency` measures it.)

Not done, for now: ALIKED + LightGlue and ORB for comparison (XFeat worked
first time; they'd be measured on the yard test's recordings if XFeat
struggles), and 4- against 6-DoF (gravity from the AR session is good).

### The first yard test (yard6, 2026-12-10)

A new site: a landmark captured (16:54, 14 s, 12 keyframes, 3,700 points
on structures, across 72 degrees), then the boundary walk in the same
session; then two return runs, each a new AR session, each placed from the
landmark and accepted over the camera: a relocalization walk (16:58) and a
structure station (17:01), which made a station landmark too.

- **Found in seconds.** Replayed at the phone's pace (a try every 0.33 s)
  against the landmark as captured: clear 3.7 s into the walk and 6.2 s
  into the station (whose first 5 s didn't face it), each within 0.1-0.15 m
  and 2 degrees of the placement the phone made and Jacob accepted.
- **Right, as far as map matching can say.** Placed by map matching alone
  (a fresh site of the boundary walk, `vg site add`), the walk's best fit
  is 1.4 degrees and about 0.3 m from the landmark's placement, though too
  loose for map matching to accept it; the station is ambiguous to map
  matching (two fits 6 degrees apart, rival ratio 1.28): only the landmark
  placed it.
- **Single fixes scatter** (0.25-0.4 m, up to 8 degrees in the first views
  of a return); three agreeing is what makes the placement.
- **Two fixes, from it**: the self-check failed the capture (quality 0.60)
  on one stray keyframe (11 of 12 placed, one 0.97 m off, while every view
  of the capture placed right on replay): it now judges the median error,
  with two thirds placed (quality 0.97). And a look added on return kept
  no camera image (the phone's frames are NV21): it's now kept as a JPEG
  (`io/image_encode.hpp`).

### Return visits on the truth set (experiment 5, 2026-12-15)

Experiment 4 (`vg_ws/reports/2026-12-14-live-correction-yard10.md`, outside
this repo; experiment 5 beside it) placed walks from other AR sessions in yard10 from
keyframes cut automatically from yard10's own walks. It found a look-alike:
yard7's ground fill started over a basket-weave paver patio, whose pattern
matched yard10's 180 degrees off with 71-86 fitting matches, and the finder
went clear on it at 0.8 s. It suggested four changes. Experiment 5 checked
them on the relocalization truth set (13 walks, two months; landmarks cut
every 10 s from the other days' walks; 36 trials).

| Change | Option | Default | Why |
| --- | --- | --- | --- |
| Drop fixes whose fitting matches spread under 0.2 m in height (10th to 90th percentile) | `LocateOptions::min_height_spread` | **0.2 m** | Matches all on one flat surface fix the heading by the pattern alone. The patio's spread 4-6 cm; on the truth set 3% of fixes are that flat and dropping them changed no trial. Cost: yard9's walk, which starts over the same patio, is placed at 18 s instead of 0.8 s (still right). |
| Veto fixes more than 30 degrees (or 3 sigma) off the run's GPS heading | `FinderOptions::veto_deg`, `heading_sigmas`; `LandmarkFinder::set_heading`, `heading_from_gps`; C API `vg_landmark_finder_add_gps` | **On** | Vetoed 5 fixes and changed no trial. Live, the heading is unknown for a walk's first seconds, so it can't catch an early look-alike; it costs nothing. |
| No points on near-horizontal surfaces in keyframes | `LiftOptions::max_surface_up` | **Off** (1) | Lost a fifth of the right fixes: right placements 17 -> 11 of 36. |
| Agreement within a time window, not only in a row | `FinderOptions::window_s` | **Off** (0) | 3-5 more trials placed, mostly near misses, with more time placed wrongly. |
| Re-acquisition: fixes that keep disagreeing replace a placement | `FinderOptions::replace_after` | **Off** (0) | Less time placed wrongly, but good placements swapped for worse ones: 3-6 walks ended placed wrongly against 2. |

At the defaults the truth set is placed right in 17 of 36 trials, near in
5, wrong in 1 (0.63 m, 8 degrees); every wrong placement under every rule was
a near miss, none a 90 or 180 degree look-alike. The open problem is recall:
13 trials were never placed.

### Pooled fits and retrieval (experiment 6, 2026-12-15)

Experiment 6 (`vg_ws/reports/2026-12-15-pooled-fits-and-retrieval.md`)
tried two ways to place more of those trials, on the same truth set.

**Pooled fit.** ARCore puts every view of a run in one world, so the
matches of several views can go into one 4-DoF fit, with the same checks
as a single view (cells counted over all of them). `match_landmark()`
finds one view's matches; `locate_pooled()` fits several views' matches
together; `locate()` is now the two in turn, its output unchanged.
`vg landmark locate --pool-s S` pools the matches of the last S seconds.

| Rule (3 agreeing fixes in a row) | Placed | Right | Near | Wrong | Median to right |
| --- | --- | --- | --- | --- | --- |
| Single views | 23 | 17 | 5 | 1 | 35 s |
| Pool 3 s | 31 | 19 | 8 | 4 | 19 s |
| **Pool 6 s** | **31** | **19** | 11 | **1** | **14 s** |

Pooling 6 s roughly doubles the views that give a fix and places a right
placement much sooner; its one wrong placement is a near miss (1.18 m).
It doesn't help walks that look at the ground (20261204-122552 still gives
no fix).

In `LandmarkFinder` (`FinderOptions::pool_s`, default 6 s; C API 15)
since 2026-12-16. Building it found that half the pooled fixes (1,341 of
2,709) have no fitting matches of their own view: a view of lawn right
after one of the wall fixes again on the wall's matches. The numbers above
count those. Such a fix is refitted with the views since and must still
pass, so it says the walk hasn't contradicted the fix, and on the truth
set it behaves so: a single fix placing (no agreement) is wrong 4 times,
2 agreeing 6, but 3 pooled agreeing once. Asking each fix for 5-15
fitting matches of its own (`pool_own_inliers`) loses most of the gain
(26 placed, 17 right, 2 wrong, 32 s), so it's off by default.

**End to end** (2026-12-16): the C++ finder itself, through `vg landmark
locate --finder-only` on a site placing each truth walk as truth.csv does
(`--tracking-frame` names the older recordings' sessions), each trial
starting fresh: 31 placed, **18 right**, 11 near, **2 wrong** (0.54 m and
7.6 degrees; 0.82 m and 5.0), median 25 s to a right placement. The replay
above was slightly optimistic: it cut mid-walk trials from a run from the
walk's start, so their pool already held earlier views. The 12 trials from
a walk's start came out identical. Taking the landmark most matches fit,
not the first that fixes, changed nothing.

**Retrieval** (DINOv2 global descriptors, pose of the best match from
other days, fused over the walk by a 4-DoF fit to the ARCore track) is a
median 2.1 m / 21 degrees off per view, and fused about 1 m after 10 s and
0.5 m after a minute, but it can't tell when it has converged: every
placement rule tried placed wrongly often or placed few. It's kept as an
idea for a prior (which landmarks to try, a rough heading), not a fix.

## Alternatives considered

- **Keep improving map matching**: the remaining failure is geometric
  ambiguity; more walking is the cost the user objected to.
- **Cloud Anchors**: proven and quick to try, but off-device, online-only
  and expiring.
- **The user marks where they stand on the map** (built as a kick-starter):
  helps (14 -> 18 of 39 trials), but still needs a walk, and a wrong mark is
  dangerous.
- **Outlining structures by hand to sample from**: segmentation does it per
  pixel without asking.

## Rollout

| # | Task | Done when |
| --- | --- | --- |
| L1 | This doc, and Jacob's decisions | **Done** (2026-12-07, all as recommended) |
| L2 | **The measure**: landmarks and queries from the recordings; features, masking, solver and rule compared | **Done** for XFeat and the rule (above); recall waits for a deliberate capture |
| L3 | **Core**: the landmark store, capture from frames (segmentation + depth), the finder (match, 4-DoF RANSAC, the clear rule), the C API | **Built** (`landmarks.hpp`, `io/landmark_recording.hpp`, C API 11, `vg landmark`): unit tests on a synthetic wall, a C API test, and the real model through the DLL |
| L4 | **Phone**: capture before every new site's first walk, with the meter; "Point at your landmark" on return; the overlay to confirm; looks added; the fallback | **Built**; in the yard (yard6): two return runs placed, clear 4-6 s in |
| L5 | **Station landmarks**: keyframes kept by structure stations, scored, made landmarks when added; extracted from past recordings | **Built in part**: a structure station, once added, makes a landmark of its recording (a view a second); uniqueness against the site's other keyframes, and GPS narrowing many landmarks, wait for more than a few |
| L6 | Markers (AprilTag), and a global descriptor if GPS isn't enough to pick among many landmarks | As needed |

## Decisions

Taken by Jacob on 2026-12-07, as recommended:

1. **A landmark before every new site's first walk: required.**
2. **Features**: build with XFeat unless L2 shows ALIKED + LightGlue is
   clearly better. Recommended.
3. **Keep the images** with each landmark (about 1-2 MB a landmark), so
   features can be redone with a better model. Recommended.
4. **Our own pose solver on Eigen**, not OpenCV (which would add tens of MB
   to the app for one function). Recommended.
5. **Confirm on the overlay**, as map matching does, until real runs show
   it's never wrong. Recommended.
6. **Markers**: offered as an option (L6), never required. Recommended.
7. **Station landmarks automatic**: every structure station keeps
   keyframes, with no extra step. Recommended.

## Open questions

- How well do structure features hold up between a sunny afternoon and an
  overcast morning? (L2 measures it.)
- Does the landmark's look in winter (bare trees, low sun) carry into
  summer, or does each season need its own look first?
- How many structure points does a typical yard landmark give at 1-5 m, and
  is depth confident enough on dark or shiny surfaces?
- Should the boundary walk and ground fills also keep keyframes near walls,
  or are stations enough?
