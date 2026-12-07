# Landmarks: finding the site in seconds (relocalization, part 2)

Status: Proposed · Updated: 2026-12-07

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
  placements (`vg_sites/reloc/`): enough to measure all of this offline.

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
4. Done: the landmark is kept, and **the site's frame is set at it** (origin
   at the landmark, the first walk's gravity). The boundary walk starts in
   the same AR session, so it's placed by it.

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
   image, reprojection error) and by **agreement over consecutive frames**
   (as the relocalizer's clear rule).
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

- The feature model through the same `InferenceBackend` as segmentation
  (LiteRT on the phone, ONNX Runtime on the PC); XFeat's model is about 1-2
  MB.
- Matching and the pose solver in vg_core, C++ on Eigen.
- C API (a sketch): `vg_landmark_capture_*` (feed frames, the meter, keep),
  `vg_landmark_finder_open(site)`, `vg_landmark_finder_try(finder, frame,
  &state)` (the candidate, inliers, clear), `vg_landmark_add_look(site,
  landmark, frames)`.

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
| L1 | This doc, and Jacob's decisions | Accepted |
| L2 | **The measure**: landmarks and queries from the recordings; features, masking, solver and rule compared | A choice of features and rule, and how often a landmark from one day places the others |
| L3 | **Core**: the landmark store, capture from frames (segmentation + depth), the finder (match, 4-DoF RANSAC, the clear rule), the C API | A C API test captures a landmark from a recording and places another day's run against it |
| L4 | **Phone**: capture before every new site's first walk, with the meter; "Point at your landmark" on return; the overlay to confirm; looks added; the fallback | In the yard, a return run placed within seconds |
| L5 | **Station landmarks**: keyframes kept by structure stations, scored, made landmarks when added; extracted from past recordings | A run placed from a wall other than the primary |
| L6 | Markers (AprilTag), and a global descriptor if GPS isn't enough to pick among many landmarks | As needed |

## Decisions for Jacob

1. **A landmark before every new site's first walk: required.** (Decided
   2026-12-07.)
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
