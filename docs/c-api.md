# C API

`vg_core_c` is vg_core's C interface, for apps written in other languages:
vg_flutter's Dart UI (through `dart:ffi`), its Kotlin and Swift capture
plugins, the desktop dev interface, and Python (through `ctypes`). It's one
header, [include/vg_core_c/vg_core_c.h](../include/vg_core_c/vg_core_c.h),
over the C++ library. Decision: [D11](decisions.md#d11-a-c-api-for-the-app-bindings).

## What it covers

| Area | Functions | Used by |
| --- | --- | --- |
| Library | `vg_api_version`, `vg_version_string`, `vg_last_error` | Everyone |
| Recording | `vg_recorder_*` | Capture plugins: write a recording in the [capture format](capture-format.md), including guided mapping's session type, tracking frame and magnetometer (format 0.2) |
| Reading recordings | `vg_session_*` | A recording's session info without its frames: what it's for, which tracking session made it, how long it is, whether it was closed |
| Live map | `vg_map_builder_*` | The phone's live preview while walking |
| 2D maps | `vg_grid_*` | Showing any `.asc` map: ground, sun hours, ... |
| Packages | `vg_package_*` | The 3D voxel view, where a walk is on the Earth |
| Sites | `vg_site_*` | Listing a site's walks and how they lined up |
| Site layers | `vg_site_layers_*` | The ground's states and grids, the boundary, feature elements, ground-fill guidance and the user's edits with their reviews: what guided mapping shows over the site |
| Live guidance | `vg_live_guidance_*` | Holes closing as the phone sees them during a ground fill, and where to go next |
| Relocalization | `vg_relocalizer_*`, `vg_site_place_tracking_frame`, `vg_site_overlay_open_placed`, `vg_site_make_localizability` | Placing a new run in the site while it walks: the live map tried against the site every few meters, the candidate shown over the camera, the placement kept for the session (API version 3) |
| Placing on public data | `vg_site_place_public` | A seeded site's first walk (one that saw a corner of the house, replayed with `vg_replay`) placed against the lidar's ground and the house's footprint: the placement, the eave, the faces its walls ran along and why not if it isn't; kept for the AR session on request, so `vg_site_add` takes the session's walks ([pipeline/sites.md](pipeline/sites.md#placing-walks-in-a-seeded-site), API version 25) |
| Site overlay | `vg_site_overlay_*` | The site's boundary and ground states placed in the running AR session's world, to draw over the camera (API version 3) |
| Landmarks | `vg_landmark_*`, `vg_site_add_landmark`, `vg_site_landmarks`, `vg_site_remove_landmark` | Something fixed, captured as keyframes with 3D points, that places a later run in seconds ([design/landmarks.md](design/landmarks.md)): the feature model (XFeat, ONNX), a capture's live meter, a landmark made from a recording (a landmark step or a structure station) and kept with the site, the site's landmarks, and the finder (clear once views agree; accepting places the run and adds a look; since API version 14, `vg_landmark_finder_add_gps` feeds it the run's GPS fixes, and fixes far off the run's GPS heading are vetoed; since 15, each view is fitted with those of the 6 s before it). The model runs on ONNX Runtime where it's built in: the desktop, and Android (`VG_CORE_BUILD_ONNX`) (API version 11) |
| Plant knowledge | `vg_knowledge_*` | A vg_data release: every taxon with what it needs (season, frost class, light, days to harvest, spacing), what each figure rests on, and the sources it cites (API version 10) |
| Garden | `vg_garden_*` | The garden's places (beds, containers, borders) in the site frame: list, add, change, end, and a place's summary over the site's layers: sun by month with its spread, class and how well it's mapped, the sky view, the ground, a raised bed's rim, the slope, the data's age (API version 8) |
| Structures | `vg_structures_*` | A site's walls and fences, each 0.5 m stretch with its height and where it came from (`VG_STRETCH_*`: traced, depth, edited, unknown, and carved since API version 12: from rays passing over the wall), traced live at a structure station or on a wall walk (`VG_SESSION_WALL_WALK`, API version 13), and the stations to stand at (API version 5) |
| Wall walk path | `vg_wall_path_*`, `vg_wall_cue_name` | Guiding a wall walk live ([wall_path.hpp](../include/vg_core/wall_path.hpp)): the next few meters of ground path along the wall, a spot on the wall for the camera, one cue at a time, the trail and whether it closed a loop round the house. Takes the tracker's camera poses as they are and undoes its jumps; gives every point back in the tracker's current world, to draw over the camera (API version 26) |
| Skyline station | `vg_skyline_station_*` | Turning a full circle at a few spots, the phone a little over level: at each, how much of the circle's skyline was seen, and where spots agree (something far), live, in the AR session's world (API version 7) |
| Canopy station | `vg_canopy_station_*` | Looking up under a tree from a few spots: at each, how much of the sky overhead was seen and how much of it is canopy, live, in the AR session's world (API version 6) |
| Segmentation | `vg_segmenter_*`, `vg_upright_rotation` | Labeling each depth image with vg's classes while recording (API version 3). The model runs on a runtime built into the library: LiteRT on Android (`VG_CORE_BUILD_LITERT`, a .tflite model, on the GPU where it can be); elsewhere opening a segmenter fails |
| Pipeline jobs | `vg_replay`, `vg_map_stages`, `vg_site_add`, `vg_site_make_maps`, `vg_site_make_ground`, `vg_site_add_edit`, `vg_site_delete_edit` | Building maps after a walk; re-tuning them; correcting a site's layers |

The jobs are the same code the command-line apps run: `vg replay`, `vg map`
and `vg site` call the functions in
[config/jobs.hpp](../include/vg_core/config/jobs.hpp), and so does the C API.
A job run from an app gives the same result as the same job on the command
line.

Not covered yet, and added as the apps need them: the garden model, and
cancelling or reporting the progress of a job beyond its log.

## Rules

These hold for every function. The header repeats them at the top.

**Errors.** Every function that can fail returns a `vg_status`: `VG_OK`
(0), or one of the following. `vg_last_error()` then gives the message, on
the same thread, until the next call.

| Status | Meaning |
| --- | --- |
| `VG_ERROR_INVALID_ARGUMENT` | A NULL pointer, bad size or bad value from the caller |
| `VG_ERROR_CONFIG` | A setting that doesn't exist or doesn't parse |
| `VG_ERROR_FAILED` | The work failed: a file couldn't be read or written, a recording was bad |
| `VG_ERROR_INTERNAL` | A bug, or out of memory |

No C++ exception ever crosses the boundary; each function catches
everything and turns it into a status.

**Handles.** Objects are opaque pointers: `*_open` or `*_new` makes one,
`*_free` releases it (and accepts NULL). A handle may be used from any
thread, but by one thread at a time. The exception is `vg_recorder`, which
locks around each write, because capture plugins write from several threads
(camera, IMU, location).

**Memory.** What you pass in is copied, so you keep ownership. Arrays a
function returns belong to the handle and stay valid until the next call on
that handle that returns the same kind of array, or until the handle is
freed. Copy what you keep.

**Types.** Strings and paths are UTF-8. Units are SI. Times are int64
nanoseconds on the recording's monotonic clock. Booleans are `int32_t`.
Poses are a unit quaternion `(x, y, z, w)` plus a position, and take points
from the child frame to the parent frame (`world_from_body`). Frames are as
in the [capture format](capture-format.md#conventions).

**Versions.** `VG_C_API_VERSION` in the header must equal
`vg_api_version()` from the library. Check it at start-up. The number goes up
whenever a declaration changes in a way that breaks existing callers.
Version 2 (2026-11-19) added `session_type` and `tracking_frame` to
`vg_session_info` (a layout change) and `vg_recorder_write_magnetometer`,
then the site layers (`vg_site_layers_*`) and their jobs, and reading a
recording's session info (`vg_session_*`), and live guidance
(`vg_live_guidance_*`). Version 6 (2026-12-06) added the canopy station
(`vg_canopy_station_*`), version 7 (2026-12-06) the skyline station
(`vg_skyline_station_*`), version 8 (2026-12-07) the garden (`vg_garden_*`), version 9
(2026-12-07) `vg_site_tracking_frame_placement`, version 10 (2026-12-07) plant
knowledge (`vg_knowledge_*`), version 14 (2026-12-15)
`vg_landmark_finder_add_gps`, version 15 (2026-12-16) `pooled_views` and
`own_inliers` in `vg_landmark_finder_state` (a layout change: the finder
fits each view with the views of the 6 s before it), version 16 (2026-12-17)
day zero: `vg_site_seed`, the public layers (`vg_public_layers_*`) and the
source codes `VG_PROVENANCE_PUBLIC` and `VG_PROVENANCE_PUBLIC_INFERRED`,
version 17 (2026-12-18) the aerial image (`vg_public_layers_imagery`),
version 18 (2026-12-18) the lidar's views of it (`vg_public_views`),
version 19 (2026-12-18) paved ground (`--infrared`,
`VG_PUBLIC_GRID_PAVED`), version 20 (2026-12-18) the crowns' colours in the
image (`has_colour`, `red`, `green`, `blue` and `distinct_colour` appended to
`vg_public_tree`: a layout change), version 21 (2026-12-18) the world for
the 3D view (`layers/public/world.json`, `--world-lidar` for the ground past
the site), version 22 (2026-12-19) the soil and the hardiness zone (`--soil`,
`--zone`; `layers/public/soil.json`, `zone.json`), version 23 (2026-12-20) the
frost dates (`--frost`; `layers/public/frost.json`), version 24 (2026-12-20)
the objects the user took out (`vg_site_remove_objects`), version 25
(2026-12-22) a walk's AR session placed on a seeded site's public layers
(`vg_site_place_public`, `vg_public_placement`, `vg_house_face`), version 26
(2026-12-22) guiding a wall walk live (`vg_wall_path_*`, `vg_wall_cue_name`).

## Examples

### Recording a walk (capture plugin)

```c
vg_session_info info = {0};
info.producer = "vg_flutter 0.1.0";
info.platform = "arcore";
info.start_time_ns = now_ns;
info.utc_offset_ns = utc_ns - now_ns;
info.session_type = VG_SESSION_BOUNDARY_WALK;  // NULL for a free walk
info.tracking_frame = ar_session_uuid;         // new each time the AR session (re)starts

vg_recorder* rec = NULL;
if (vg_recorder_open(path, &info, &rec) != VG_OK) {
  log_error(vg_last_error());
  return;
}
vg_recorder_write_calibration(rec, t, "rgb", &intrinsics);

// Each frame, from whichever thread has it:
vg_recorder_write_pose(rec, t, &world_from_body);
vg_depth_frame depth = {0};
depth.timestamp_ns = t;
depth.intrinsics = depth_intrinsics;
depth.depth_mm = arcore_depth;        // or depth_m for float meters
depth.confidence = arcore_confidence; // optional
vg_recorder_write_depth(rec, "rgb", &depth);

// From the sensor thread (Android: TYPE_MAGNETIC_FIELD, in body axes):
vg_magnetometer_sample mag = {t, {mx, my, mz}, accuracy};  // microtesla, 0-3
vg_recorder_write_magnetometer(rec, &mag);

vg_recorder_close(rec);  // writes the index; check its status
vg_recorder_free(rec);
```

### Live preview while walking

```c
vg_map_builder_config config;
vg_map_builder_config_defaults(&config);  // vg replay's defaults
config.keyframe_translation = 0.15;       // fuse keyframes live, defer the rest
config.keyframe_rotation = 0.17;
vg_map_builder* map = NULL;
vg_map_builder_new(&config, &map);

// Per frame:
vg_map_builder_add_pose(map, t, &world_from_body);
vg_map_builder_add_depth(map, "rgb", &depth);

// A few times a second, on the mapping thread:
vg_map_update update;
vg_map_builder_update(map, &update);
for (size_t i = 0; i < update.cell_count; ++i) {
  redraw_cell(update.cells[i].x, update.cells[i].y, update.cells[i].height);  // NaN: cleared
}

// After the walk:
vg_map_builder_flush(map);
size_t left = 1;
while (left > 0) vg_map_builder_integrate_deferred(map, 10, &left);
```

### Building and showing maps after a walk

```c
const char* settings[] = {"--set", "sun.year=2027"};
int32_t complete = 0;
if (vg_replay(recording, package_dir, settings, 2, on_log_line, ctx, &complete) != VG_OK) {
  show_error(vg_last_error());
}
// complete == 0: a stage was skipped (the log says why, e.g. no GPS for the sun)

vg_grid* sun = NULL;
vg_grid_load("garden/sun_hours.asc", &sun);
vg_grid_info info;
vg_grid_get_info(sun, &info);
const float* hours = vg_grid_values(sun);  // row y = 0 is the bottom (south when x is east)
float lo, hi;
vg_grid_range(sun, &lo, &hi, NULL);        // for the color scale
vg_grid_free(sun);
```

### Guided mapping: a site's layers

```c
// After a step of a mapping run (on a worker thread):
vg_site_add(site_dir, &package_dir, 1, 0, NULL, 0, on_log_line, ctx, NULL);  // remakes the layers

vg_site_layers* layers = NULL;
vg_site_layers_open(site_dir, &layers);
vg_site_layers_info info;
vg_site_layers_get_info(layers, &info);   // info.done: the ground is finished

vg_grid* state = NULL;                    // VG_GROUND_MEASURED, _FILLED, _COVERED, _UNKNOWN
vg_site_layers_ground_grid(layers, VG_GROUND_GRID_STATE, &state);

const vg_guidance_target* targets; const vg_look_spot* spots;
size_t target_count, spot_count;
vg_site_layers_guidance(layers, &targets, &target_count, &spots, &spot_count);
for (size_t t = 0; t < target_count; ++t) {            // in visiting order
  for (size_t k = 0; k < targets[t].spot_count; ++k) {
    const vg_look_spot* s = &spots[targets[t].first_spot + k];
    show_spot(s->x, s->y, s->heading);                  // stand here, face this way
  }
}
vg_grid_free(state);
vg_site_layers_free(layers);              // strings and arrays above go with it

// The user marks a leaf pile: not ground. Remakes the layers; open them again.
const double pile[] = {1.0, 2.0, 2.5, 2.0, 2.5, 3.0, 1.0, 3.0};  // x, y pairs, site frame
char id[32];
vg_site_add_edit(site_dir, VG_EDIT_NOT_GROUND, pile, 4, "leaf pile", id, sizeof id, NULL, NULL);
vg_site_delete_edit(site_dir, id, NULL, NULL);  // and taking it back
```

Jobs take settings exactly as the command line does (`--config FILE`,
`--set PATH=VALUE`, or a short flag), so anything in
[config/mapping.yaml](../config/mapping.yaml) can be changed from an app.

## Binding it

### Dart (vg_flutter, the desktop dev interface)

Generate bindings with [`ffigen`](https://pub.dev/packages/ffigen) from the
header, and load the library per platform:

| Platform | Library | Notes |
| --- | --- | --- |
| Windows | `vg_core_c.dll` | Next to the app's executable |
| Linux | `libvg_core_c.so` | |
| macOS | `libvg_core_c.dylib` | |
| Android | `libvg_core_c.so` | Built by the app's Gradle CMake step, per ABI |
| iOS | Static (`-DVG_CORE_C_SHARED=OFF`), in an xcframework | `DynamicLibrary.process()` |

Jobs and file loading block, so call them on a background isolate.
Callbacks (`vg_log_fn`) run on the calling thread; from Dart, use
`NativeCallable.listener` for callbacks that may come from other threads.

### Swift and Kotlin (capture plugins)

Swift imports the header directly through a module map. Kotlin calls it
through a thin JNI layer, or the plugin's C++ calls the header directly.

### Python

`ctypes.CDLL("vg_core_c")` works for scripts and tests, but VG Home will use
pybind11 over the C++ API instead (see [architecture](architecture.md#bindings)).

## Building it

`vg_core_c` is built by default (`VG_CORE_BUILD_C`), as a shared library
(`VG_CORE_C_SHARED`). Turning on the shared library builds everything it links
as position-independent code. It needs `vg_core_io` and `vg_core_config`.

```sh
cmake --preset debug
cmake --build --preset debug --target vg_core_c
```

## Where the code is

| File | Holds |
| --- | --- |
| [include/vg_core_c/vg_core_c.h](../include/vg_core_c/vg_core_c.h) | The whole API, with comments |
| [src/c_api/common.hpp](../src/c_api/common.hpp) | Exception-to-status `guard`, struct conversions, the log adapter |
| [src/c_api/library.cpp](../src/c_api/library.cpp) | Version, errors, conversions |
| [src/c_api/recorder.cpp](../src/c_api/recorder.cpp) | `vg_recorder_*` over `io::SessionWriter` |
| [src/c_api/session.cpp](../src/c_api/session.cpp) | `vg_session_*` over `io::SessionReader` |
| [src/c_api/live_guidance.cpp](../src/c_api/live_guidance.cpp) | `vg_live_guidance_*` over `LiveGuidance` |
| [src/c_api/wall_path.cpp](../src/c_api/wall_path.cpp) | `vg_wall_path_*` over `WallPath` after `PoseJumpFilter` |
| [src/c_api/relocalizer.cpp](../src/c_api/relocalizer.cpp) | `vg_relocalizer_*` over `Relocalizer` (fed from a live map builder: `live_registration_input`), placing a tracking frame, the localizability layer |
| [src/c_api/overlay.cpp](../src/c_api/overlay.cpp) | `vg_site_overlay_*` over `site_overlay` |
| [src/c_api/segmenter.cpp](../src/c_api/segmenter.cpp) | `vg_segmenter_*` over `Segmenter`, with the LiteRT backend ([src/litert/litert_backend.cpp](../src/litert/litert_backend.cpp)) when built in |
| [src/c_api/map_builder.cpp](../src/c_api/map_builder.cpp) | `vg_map_builder_*` over `MapBuilder` and `PoseJumpFilter` |
| [src/c_api/maps.cpp](../src/c_api/maps.cpp) | Grids, packages, sites |
| [src/c_api/layers.cpp](../src/c_api/layers.cpp) | `vg_site_layers_*` over `load_site_layers`, and the layers' jobs |
| [src/c_api/pipeline.cpp](../src/c_api/pipeline.cpp) | The jobs, over [config/jobs.hpp](../include/vg_core/config/jobs.hpp) |
| [tests/c_api_test.cpp](../tests/c_api_test.cpp) | Every area end to end on a synthetic yard: record, live map, replay, stages, site |
| [tests/c_api_header_check.c](../tests/c_api_header_check.c) | Compiles the header as C |
| [tools/tests/test_c_api_layers.py](../tools/tests/test_c_api_layers.py) | The site layers through `ctypes`, against what the dashboard reads from the files |

Each function follows the same shape: `guard([&] { require(...); convert;
call C++; write outputs; })`. To add one, declare it in the header with
`VG_API`, implement it in that pattern in the matching source file, add a
test, and add it to the table above.
