# Roadmap

The [priorities](vision.md#priorities) as milestones. Each milestone is
something a gardener could use, and lists what it still needs. ✅ built,
🔨 in progress or partly built, ⬜ not started.

## M1. Map a garden with a phone

*Priority 1.* A walk around the yard gives accurate maps of ground, what
stands on it, the canopy and sun, and many walks combine into one site.

| Item | Status | Notes |
| --- | --- | --- |
| Capture format and recorder (Android) | ✅ | [capture-format.md](capture-format.md) |
| 3D map from depth and poses, cleanup | ✅ | [pipeline/building.md](pipeline/building.md) |
| Ground, terrain, features, objects | ✅ | [pipeline/derived-maps.md](pipeline/derived-maps.md) |
| Semantic labels, label quality | ✅ | Model choice must be revisited before shipping ([semantics.md](pipeline/semantics.md#before-shipping-re-evaluate-the-model)) |
| Sky evidence and canopy | ✅ | [pipeline/sun-and-sky.md](pipeline/sun-and-sky.md#sky-and-canopy) |
| Annual sun hours and energy per walk | ✅ | |
| Sites: register walks, current maps, change | ✅ | [pipeline/sites.md](pipeline/sites.md) |
| Guided mapping: layered site model | 🔨 | [design/guided-mapping.md](design/guided-mapping.md). Built: ground layer, boundary, feature elements, ground-fill guidance, edits ([pipeline/sites.md](pipeline/sites.md#the-ground-layer)); on the phone, guided runs, live guidance, the site over the camera ([design/phone-app.md](design/phone-app.md)); structures and their stations ([structures.md](design/structures.md)); the sun over the site with the canopy and skyline stations and the sun check ([sun.md](design/sun.md)); relocalization ([relocalization.md](design/relocalization.md)) and landmarks ([landmarks.md](design/landmarks.md): built through the phone, not yet tried in the yard). Waiting on data: a landmark captured and returned to; the yard's stations and sun checks; the canopy by season (4.5), footprints (3.5) |
| Dashboard for the workflow | ✅ | README |
| iOS recorder | ⬜ | In vg_flutter ([D12](decisions.md#d12-phone-apps-in-flutter-with-native-capture)); vg_core needs an iOS build |
| Sun by month | ✅ | Needed for planning ([garden-model.md](design/garden-model.md#what-exists-now-2026-12-06)); on the phone's site map too |
| Sun over the site, with the canopy as occluder | ✅ | Site-wide geo-reference from all walks' GPS |
| Diffuse light (sky-view fraction) | ✅ | Same rays as the sun map |
| Run the pipeline on the phone after a walk | ✅ | After each step of a run, 10-14 s on a Pixel 10a; the same layers as the PC ([pipeline/sites.md](pipeline/sites.md#on-the-phone)) |
| C API for bindings | 🔨 | Version 12: recording, reading recordings, live map, grids, packages, sites, site layers, live guidance, the site overlay, segmentation, jobs, relocalization, structures, the canopy and skyline stations, the garden's places (version 8), plant knowledge (10), landmarks (11), carved structure heights (12) ([c-api.md](c-api.md)). Next: plantings, job progress and cancel. |
| vg_core builds for iOS and Android from vg_flutter | 🔨 | Android ✅ (the plugin's CMake, with LiteRT); iOS: a static C API, Core ML for segmentation |
| Commercially usable segmentation model | ⬜ | Licenses, yard accuracy, phone cost |

## M2. Plan and track the garden

*Priority 2.* Beds and plantings drawn by the user, checked against the maps
and plant knowledge; history kept.

| Item | Status | Notes |
| --- | --- | --- |
| Garden model design | ✅ | [design/garden-model.md](design/garden-model.md) (Accepted 2026-12-06) |
| Places and summaries | 🔨 | Phase 1: core ✅ (1a, [pipeline/garden.md](pipeline/garden.md)); the phone ✅ (1b); corners in the yard ✅ (1c) |
| vg_data repository: taxa, regions | 🔨 | [design/plant-data.md](design/plant-data.md) (Accepted). Step 1: 37 taxa, schema, validation, build (vg_data #1); the reader in vg_core and C API 10 (1b) |
| Plantings, light suitability | ⬜ | |
| Companion relations, with evidence levels | ⬜ | |
| Observations, photos, harvests | ⬜ | |
| Water design | ⬜ | Rain exposure (rain shadow from the canopy and eaves, like sun), a water balance per place by kind and soil, forecasts as input. Design doc needed. |
| Warnings design | ⬜ | Frost, heat, waterlogging, disease-favoring weather, as typed events. Design doc needed. |
| Sync with VG Home | ⬜ | |
| Goals and recommendations | ⬜ | Design doc needed |

## M3. Plant health detection

*Priority 3.* Spot problems from photos and sensors.

| Item | Status | Notes |
| --- | --- | --- |
| Health detection design | ⬜ | Models, training data and licenses, on-phone cost, how results become observations with confidence |
| Image datasets | ⬜ | Separate from vg_data |
| Sensor readings as observations | ⬜ | Via VG Home devices |

## M4. Organic remedy recommendations

*Priority 4.* For a problem found, what to do about it, organically.

| Item | Status | Notes |
| --- | --- | --- |
| Problems in vg_data | ⬜ | Pests, diseases, disorders, conditions favoring them |
| Remedies in vg_data | ⬜ | Cultural and mechanical first; NOP status for materials |
| Recommendation logic | ⬜ | Design doc needed |

## Apps

Outside vg_core, but they decide what vg_core must support.

| App | Status | Notes |
| --- | --- | --- |
| vg_android: recorder | retired | Replaced by vg_flutter (2026-11-21); its on-device segmentation now runs in vg_flutter through vg_core (2026-12-04). |
| Desktop dev interface | ⬜ | Settle presentation and map interaction before phone screens ([D13](decisions.md#d13-a-desktop-dev-interface-before-the-phone-ui)) |
| vg_flutter: the app, around the site's map | 🔨 | Sites and their maps, guided runs with live guidance and a minimap, edits, export, labels while recording, the site over the camera ([design/phone-app.md](design/phone-app.md), [D18](decisions.md#d18-the-phone-app-is-organized-around-the-sites-map)). Next: Jacob's graphics; iOS later. |
| VG Home | ⬜ | Python service + Home Assistant integration; needs Python bindings |
| VG ROS2 package | ⬜ | C++ directly; needs a ROS-topic producer of the capture format or live structs |

## Design docs still to write

In rough order of need:

1. **Dev interface**: what it shows first, and how it reaches vg_core ([D13](decisions.md#d13-a-desktop-dev-interface-before-the-phone-ui)).
2. **Water**: rain exposure map, per-place water balance.
3. **Warnings**: event types, thresholds, how forecasts come in.
4. **Recommendations**: goals, suitability, layout suggestions.
5. **Health detection**.
