/*
 * vg_core_c: the C API of vg_core, for apps written in other languages
 * (Dart through dart:ffi, Swift, Kotlin through JNI, Python through ctypes).
 * docs/c-api.md is the guide: the design, examples, and how to bind it.
 *
 * Conventions
 * -----------
 * - Every function that can fail returns a vg_status: VG_OK (0), or an
 *   error whose message vg_last_error() returns on the same thread.
 * - Results come back through out-parameters, written only on VG_OK.
 * - Objects are opaque handles: made by a *_open / *_new function, released
 *   by the matching *_free (which accepts NULL). A handle may be used from
 *   any thread, but from one thread at a time, except vg_recorder, which
 *   serializes writes from several threads itself.
 * - Arrays a function returns are owned by the handle they came from, and
 *   stay valid until the next call on that handle that returns the same kind
 *   of array, or until the handle is freed. Copy what you keep.
 * - Arrays and strings passed in are copied; the caller keeps ownership.
 * - Strings are UTF-8 and NUL-terminated. Paths are UTF-8 too.
 * - Units are SI: meters, seconds, radians. Times are nanoseconds on the
 *   recording's monotonic clock (int64). Frames follow docs/capture-format.md:
 *   world z up; camera frames x right, y down, z forward (OpenCV).
 * - Booleans are int32: 0 false, anything else true.
 */
#ifndef VG_CORE_C_H
#define VG_CORE_C_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#if defined(VG_CORE_C_BUILD)
#define VG_API __declspec(dllexport)
#elif defined(VG_CORE_C_SHARED)
#define VG_API __declspec(dllimport)
#else
#define VG_API
#endif
#else
#define VG_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ===== Library ========================================================= */

/* Version of this header. Compare with vg_api_version() at start-up: a
 * library built from a different header may not match these declarations. */
#define VG_C_API_VERSION 26

typedef int32_t vg_status;
enum {
  VG_OK = 0,
  VG_ERROR_INVALID_ARGUMENT = 1, /* NULL where not allowed, bad size, bad value */
  VG_ERROR_CONFIG = 2,           /* a bad setting (unknown, or doesn't parse) */
  VG_ERROR_FAILED = 3,           /* the work failed: a file, a recording, ... */
  VG_ERROR_INTERNAL = 4          /* a bug or out of memory */
};

/* VG_C_API_VERSION of the library. */
VG_API int32_t vg_api_version(void);

/* vg_core version, "major.minor.patch". Static; never freed. */
VG_API const char* vg_version_string(void);

/* Message of the last error on this thread ("" if none). Valid until the
 * next vg_ call on this thread. */
VG_API const char* vg_last_error(void);

/* Receives log output from long jobs, one line at a time (no newline). */
typedef void (*vg_log_fn)(void* user_data, const char* line);

/* ===== Shared types ==================================================== */

/* Pinhole intrinsics in pixels; pixel centers at integer coordinates. */
typedef struct vg_intrinsics {
  int32_t width;
  int32_t height;
  double fx;
  double fy;
  double cx;
  double cy;
} vg_intrinsics;

/* A rigid transform: rotation as a unit quaternion (x, y, z, w), then
 * translation. Takes points from the child frame to the parent frame (e.g.
 * world_from_body). */
typedef struct vg_pose {
  double orientation[4]; /* x, y, z, w */
  double position[3];    /* meters */
} vg_pose;

/* A depth image registered to a camera, row-major with no row padding
 * (width * height values). Depth is along the camera's z axis; 0 (or NaN)
 * means no reading. Give depth either in meters (depth_m) or in millimeters
 * (depth_mm, as ARCore delivers it): exactly one of them non-NULL. */
typedef struct vg_depth_frame {
  int64_t timestamp_ns;
  vg_intrinsics intrinsics;
  const float* depth_m;
  const uint16_t* depth_mm;
  const uint8_t* confidence; /* 0 none .. 255 full, or NULL */
  const uint8_t* labels;     /* a vg_semantic_class per pixel, or NULL */
} vg_depth_frame;

/* Semantic classes (include/vg_core/semantics.hpp). */
enum {
  VG_CLASS_UNKNOWN = 0,
  VG_CLASS_GROUND = 1,
  VG_CLASS_PLANT = 2,
  VG_CLASS_TREE = 3,
  VG_CLASS_STRUCTURE = 4,
  VG_CLASS_SKY = 5,
  VG_CLASS_DYNAMIC = 6
};

/* Where a map's frame sits on the Earth. */
typedef struct vg_geo_reference {
  double latitude;  /* degrees, WGS84 */
  double longitude; /* degrees */
  double altitude;  /* meters above the ellipsoid */
  /* Compass bearing of the map's +x axis, degrees clockwise from north, and
   * its 1-sigma uncertainty (infinite when the heading wasn't observed). */
  double x_bearing_deg;
  double bearing_sigma_deg;
} vg_geo_reference;

/* ===== Recording a capture session (docs/capture-format.md) ============ */

typedef struct vg_recorder vg_recorder;

/* What a recording is for in guided mapping (vg_session_info.session_type;
 * docs/capture-format.md#guided-mapping-sessions). NULL or "" is a free walk. */
#define VG_SESSION_BOUNDARY_WALK "boundary_walk"
#define VG_SESSION_GROUND_FILL "ground_fill"
#define VG_SESSION_SKYLINE_STATION "skyline_station"
#define VG_SESSION_STRUCTURE_STATION "structure_station"
#define VG_SESSION_CANOPY_STATION "canopy_station"
#define VG_SESSION_RELOCALIZATION "relocalization"
#define VG_SESSION_LANDMARK "landmark" /* since API version 11: a landmark's capture */
#define VG_SESSION_WALL_WALK "wall_walk" /* since API version 13: along walls, for structures */

typedef struct vg_session_info {
  const char* producer;     /* e.g. "vg_flutter 0.1.0" */
  const char* platform;     /* "arcore", "arkit", "rig", ... */
  const char* device_model; /* may be NULL */
  int64_t start_time_ns;
  int64_t utc_offset_ns; /* UTC = session clock + this */
  const char* notes;     /* may be NULL */
  /* Since API version 2. A VG_SESSION_* value, or NULL / "" for a free walk;
   * anything else is refused. */
  const char* session_type;
  /* Since API version 2. The tracker's world frame: a new unique string (a
   * UUID) each time the AR session starts or restarts, the same in every
   * recording made while it keeps running. NULL or "" if unknown. */
  const char* tracking_frame;
} vg_session_info;

enum {
  VG_TRACKING_UNKNOWN = 0,
  VG_TRACKING_NORMAL = 1,
  VG_TRACKING_LIMITED = 2,
  VG_TRACKING_LOST = 3
};

typedef struct vg_static_transform {
  const char* parent_frame; /* e.g. "body" */
  const char* child_frame;  /* e.g. "cam/rgb" */
  vg_pose parent_from_child;
} vg_static_transform;

typedef struct vg_imu_sample {
  int64_t timestamp_ns;
  double angular_velocity[3];    /* rad/s, body frame */
  double linear_acceleration[3]; /* m/s^2, body frame */
} vg_imu_sample;

/* Magnetometer (since API version 2): the platform-calibrated field in the
 * body frame, microtesla, with the platform's accuracy: 0 unreliable, 1 low,
 * 2 medium, 3 high (Android's SENSOR_STATUS_*), 0 if unknown. */
typedef struct vg_magnetometer_sample {
  int64_t timestamp_ns;
  double field[3]; /* microtesla, body frame */
  int32_t accuracy;
} vg_magnetometer_sample;

typedef struct vg_gps_fix {
  int64_t timestamp_ns;
  double latitude;  /* degrees */
  double longitude; /* degrees */
  double altitude;  /* meters above the ellipsoid */
  /* East-North-Up position covariance, m^2, row-major. All zero if unknown. */
  double position_covariance[9];
} vg_gps_fix;

/* Starts a recording at path (replacing any file there). Write messages in
 * roughly timestamp order. */
VG_API vg_status vg_recorder_open(const char* path, const vg_session_info* info,
                                  vg_recorder** out);
VG_API vg_status vg_recorder_write_calibration(vg_recorder* recorder, int64_t timestamp_ns,
                                               const char* camera,
                                               const vg_intrinsics* intrinsics);
VG_API vg_status vg_recorder_write_static_transforms(vg_recorder* recorder,
                                                     int64_t timestamp_ns,
                                                     const vg_static_transform* transforms,
                                                     size_t count);
/* An encoded camera image; format "jpeg" or "png". */
VG_API vg_status vg_recorder_write_image(vg_recorder* recorder, int64_t timestamp_ns,
                                         const char* camera, const char* format,
                                         const uint8_t* data, size_t size);
/* Depth, with its confidence and labels when given. */
VG_API vg_status vg_recorder_write_depth(vg_recorder* recorder, const char* camera,
                                         const vg_depth_frame* frame);
VG_API vg_status vg_recorder_write_pose(vg_recorder* recorder, int64_t timestamp_ns,
                                        const vg_pose* world_from_body);
VG_API vg_status vg_recorder_write_tracking(vg_recorder* recorder, int64_t timestamp_ns,
                                            int32_t state, const char* reason);
VG_API vg_status vg_recorder_write_imu(vg_recorder* recorder, const vg_imu_sample* sample);
VG_API vg_status vg_recorder_write_magnetometer(vg_recorder* recorder,
                                                const vg_magnetometer_sample* sample);
VG_API vg_status vg_recorder_write_gps(vg_recorder* recorder, const vg_gps_fix* fix);
/* Finishes the file (writes its index). Writing after this fails. */
VG_API vg_status vg_recorder_close(vg_recorder* recorder);
/* Closes the recording if still open (errors are lost: call
 * vg_recorder_close first to see them) and frees the handle. */
VG_API void vg_recorder_free(vg_recorder* recorder);

/* ===== Reading a recording's session info ============================== */

/* A recording's session info, read without its frames: for listing
 * recordings by what they're for and which tracking session made them.
 * Since API version 2. */
typedef struct vg_session vg_session;

typedef struct vg_session_summary {
  const char* format_version; /* capture format, e.g. "0.2" */
  vg_session_info info;       /* strings never NULL ("" when unset) */
  int32_t indexed;            /* 0: never closed (cut short); vg mcap repair fixes it */
  int32_t has_time_range;     /* from the index: 0 when not indexed */
  int64_t first_ns;           /* first and last message, session clock */
  int64_t last_ns;
} vg_session_summary;

/* Opens the recording at path and reads its session info.
 * VG_ERROR_FAILED if it can't be read or isn't a capture session. */
VG_API vg_status vg_session_open(const char* path, vg_session** out);
VG_API void vg_session_free(vg_session* session);
/* Strings belong to the handle and live until it's freed. */
VG_API vg_status vg_session_get_summary(const vg_session* session, vg_session_summary* out);

/* ===== Building a map live (include/vg_core/map_builder.hpp) =========== */

typedef struct vg_map_builder vg_map_builder;

typedef struct vg_map_builder_config {
  /* 3D map (TsdfConfig). */
  double voxel_size;          /* meters */
  double truncation_distance; /* meters */
  double min_depth;           /* readings outside [min_depth, max_depth] are */
  double max_depth;           /* ignored, meters */
  int32_t min_confidence;     /* 0-255 */
  double edge_ratio;          /* depth edges dropped; 0 keeps them */
  double max_incidence_deg;   /* surfaces seen edge-on dropped; 90 keeps all */
  int32_t quality_weights;    /* weigh readings by confidence, range, angle */
  int32_t carve;              /* free-space carving */
  int32_t pixel_stride;       /* place blocks from every Nth pixel */
  int32_t threads;            /* 0: all hardware threads */
  float min_weight;           /* fused weight a voxel needs to show */
  uint32_t drop_classes;      /* bit i set: readings of class i left out */
  /* Live height map and keyframes (MapBuilderConfig). */
  double height_cell_size;     /* meters */
  int64_t max_pose_age_ns;     /* pose must be this close to a depth frame */
  double keyframe_translation; /* meters; 0 with keyframe_rotation 0: */
  double keyframe_rotation;    /* radians; fuse every frame live */
  const char* deferred_path;   /* spool file for deferred frames; NULL: memory */
  /* Undo the tracker's pose jumps (pose_jumps.hpp), as vg replay does. */
  int32_t remove_pose_jumps;
  /* Since API version 2. Drop depth frames that aren't keyframes instead of
   * deferring them, when only the live map is wanted (live guidance): the
   * defaults keep them (0). */
  int32_t drop_non_keyframes;
} vg_map_builder_config;

/* Fills config with the settings vg replay uses by default
 * (config/mapping.yaml). min_weight is 0: set it with
 * vg_map_builder_set_min_weight once it's known whether the depth has
 * confidence (vg replay uses 0.05 with confidence, 0.5 without). */
VG_API vg_status vg_map_builder_config_defaults(vg_map_builder_config* config);

VG_API vg_status vg_map_builder_new(const vg_map_builder_config* config, vg_map_builder** out);
VG_API void vg_map_builder_free(vg_map_builder* builder);

/* Fixed pose of a camera on the body (body_from_camera); identity if unset. */
VG_API vg_status vg_map_builder_set_camera_extrinsics(vg_map_builder* builder,
                                                      const char* camera,
                                                      const vg_pose* body_from_camera);
VG_API vg_status vg_map_builder_add_pose(vg_map_builder* builder, int64_t timestamp_ns,
                                         const vg_pose* world_from_body);
/* Whether the tracker trusts its poses; depth arriving while not is skipped. */
VG_API vg_status vg_map_builder_set_tracking_ok(vg_map_builder* builder, int32_t ok);
/* While not live, every depth frame is deferred (e.g. the caller is behind). */
VG_API vg_status vg_map_builder_set_live(vg_map_builder* builder, int32_t live);
VG_API vg_status vg_map_builder_add_depth(vg_map_builder* builder, const char* camera,
                                          const vg_depth_frame* frame);
/* Settles the last depth frame still waiting for a pose. Call at the end. */
VG_API vg_status vg_map_builder_flush(vg_map_builder* builder);
/* Fuses up to max_frames deferred frames; remaining (may be NULL) gets how
 * many are still deferred. */
VG_API vg_status vg_map_builder_integrate_deferred(vg_map_builder* builder, size_t max_frames,
                                                   size_t* remaining);
VG_API vg_status vg_map_builder_set_min_weight(vg_map_builder* builder, float min_weight);

/* One live height map cell: it covers [x, x + 1) * cell_size by
 * [y, y + 1) * cell_size in the world frame. height is NaN when the cell no
 * longer has a surface. */
typedef struct vg_height_cell {
  int32_t x;
  int32_t y;
  float height;
} vg_height_cell;

/* What changed since the previous update, for a live view to redraw. */
typedef struct vg_map_update {
  const vg_height_cell* cells;
  size_t cell_count;
  /* Voxel blocks whose contents may have changed: 3 int32 (x, y, z) each.
   * Re-read each with vg_map_builder_block_voxels. */
  const int32_t* blocks;
  size_t block_count;
} vg_map_update;

/* Brings the live height map up to date. The arrays in out are owned by the
 * builder until the next vg_map_builder_update. */
VG_API vg_status vg_map_builder_update(vg_map_builder* builder, vg_map_update* out);
/* The occupied voxels of one block, 3 int32 (i, j, k) each: voxel (i, j, k)
 * spans [i, j, k] * voxel_size to [i + 1, j + 1, k + 1] * voxel_size. Owned
 * by the builder until the next vg_map_builder_block_voxels. */
VG_API vg_status vg_map_builder_block_voxels(vg_map_builder* builder, const int32_t block[3],
                                             const int32_t** voxels, size_t* count);

typedef struct vg_map_builder_stats {
  uint64_t integrated;
  uint64_t skipped_no_pose;
  uint64_t skipped_tracking;
  uint64_t deferred; /* ever deferred */
  uint64_t dropped;
  uint64_t waiting; /* deferred and not yet integrated */
  uint64_t height_cells;
} vg_map_builder_stats;

VG_API vg_status vg_map_builder_get_stats(const vg_map_builder* builder,
                                          vg_map_builder_stats* out);

typedef struct vg_grid vg_grid;

/* A copy of the live height map as of the last update, as a new grid (free
 * it with vg_grid_free). */
VG_API vg_status vg_map_builder_height_map(const vg_map_builder* builder, vg_grid** out);

/* ===== 2D maps (.asc grids) ============================================ */

typedef struct vg_grid_info {
  int32_t width;
  int32_t height;
  double origin_x;  /* lower-left corner of cell (0, 0), meters */
  double origin_y;
  double cell_size; /* meters */
} vg_grid_info;

/* Loads an ESRI ASCII grid such as a package's ground.asc. */
VG_API vg_status vg_grid_load(const char* path, vg_grid** out);
VG_API void vg_grid_free(vg_grid* grid);
VG_API vg_status vg_grid_get_info(const vg_grid* grid, vg_grid_info* out);
/* width * height values, row-major from the bottom row (y = 0) up: cell
 * (x, y) is values[y * width + x]. NaN where there is no data. Owned by the
 * grid. */
VG_API const float* vg_grid_values(const vg_grid* grid);
/* Smallest and largest value, and how many cells have data (lowest and
 * highest are NaN when none do). Any out-parameter may be NULL. */
VG_API vg_status vg_grid_range(const vg_grid* grid, float* lowest, float* highest, size_t* cells);

/* ===== Map packages (include/vg_core/map_package.hpp) ================== */

typedef struct vg_package vg_package;

/* Opens a package and loads its 3D map (map.vgm). */
VG_API vg_status vg_package_open(const char* dir, vg_package** out);
VG_API void vg_package_free(vg_package* package);
/* The occupied voxels (specks left out, as the stages see them): 3 int32
 * (i, j, k) each, and per voxel its vg_semantic_class (VG_CLASS_UNKNOWN when
 * unlabeled). voxel_size in meters. Arrays owned by the package. */
VG_API vg_status vg_package_voxels(vg_package* package, const int32_t** voxels,
                                   const uint8_t** classes, size_t* count, double* voxel_size);
/* has is set to 0 (and out left alone) when the recording had no GPS. */
VG_API vg_status vg_package_geo_reference(const vg_package* package, vg_geo_reference* out,
                                          int32_t* has);

/* ===== Sites (include/vg_core/site.hpp) ================================ */

typedef struct vg_site vg_site;

typedef struct vg_site_visit {
  const char* package_dir; /* resolved; owned by the site */
  const char* recorded;    /* YYYYMMDD-HHMMSS, or "" if unknown */
  /* Transform into the site frame: turn about z, then shift. */
  double yaw;              /* radians, counter-clockwise */
  double x, y, z;          /* meters */
  int32_t has_fit;         /* 0 for the first visit, which sets the frame */
  double overlap;          /* the fit when added (see registration.hpp) */
  double inliers_30cm;
  double median_distance;
} vg_site_visit;

/* Opens the site in dir (created if needed). Reflects site.csv when opened;
 * open again after adding visits. */
VG_API vg_status vg_site_open(const char* dir, vg_site** out);
VG_API void vg_site_free(vg_site* site);
VG_API vg_status vg_site_visit_count(const vg_site* site, size_t* count);
/* Visits are oldest first. */
VG_API vg_status vg_site_get_visit(const vg_site* site, size_t index, vg_site_visit* out);

/* ===== Site layers (include/vg_core/site_layers.hpp) ================= */

/* A site's layers as vg_site_make_ground (or vg_site_add, vg_site_make_maps)
 * last made them: the ground with a state per cell, the boundary, feature
 * elements, ground-fill guidance and the user's edits. All in the site frame,
 * meters. See docs/pipeline/sites.md. Since API version 2. */
typedef struct vg_site_layers vg_site_layers;

/* Ground cell states (the VG_GROUND_STATE grid's values; NaN is outside). */
enum {
  VG_GROUND_OUTSIDE = 0,
  VG_GROUND_MEASURED = 1, /* seen as ground */
  VG_GROUND_FILLED = 2,   /* a small hole or under something low, filled in */
  VG_GROUND_COVERED = 3,  /* under something standing; the ground runs on beneath */
  VG_GROUND_UNKNOWN = 4   /* a hole not yet seen: go and look */
};

/* Where a ground cell's value came from (the VG_GROUND_PROVENANCE grid). */
enum {
  VG_PROVENANCE_NONE = 0,
  VG_PROVENANCE_MEASURED = 1,
  VG_PROVENANCE_INFERRED = 2,
  VG_PROVENANCE_EDITED = 3,
  VG_PROVENANCE_CONFIRMED = 4,
  VG_PROVENANCE_PUBLIC = 5,         /* read from a public dataset (since 16) */
  VG_PROVENANCE_PUBLIC_INFERRED = 6 /* built from public data by a model (since 16) */
};

/* The ground layer's grids (vg_site_layers_ground_grid). */
enum {
  VG_GROUND_GRID_HEIGHT = 0,       /* m; NaN outside and over unknown cells */
  VG_GROUND_GRID_STATE = 1,        /* VG_GROUND_*; NaN outside */
  VG_GROUND_GRID_PROVENANCE = 2,   /* VG_PROVENANCE_*; NaN where none */
  VG_GROUND_GRID_OBSERVATIONS = 3, /* how many walks measured the cell */
  VG_GROUND_GRID_SPREAD = 4        /* m: how far the farthest walk is from the height */
};

/* How a boundary vertex was found. */
enum {
  VG_EDGE_STRUCTURE = 0,  /* a fence, a wall, a hedge */
  VG_EDGE_GROUND_END = 1, /* where the seen ground ends */
  VG_EDGE_ASSUMED = 2,    /* neither nearby: assumed, for the user to confirm */
  VG_EDGE_EDITED = 3      /* drawn by the user */
};

typedef struct vg_boundary_vertex {
  double x, y;
  int32_t edge; /* VG_EDGE_* */
  double push;  /* how far out from the walk's path, m */
} vg_boundary_vertex;

enum { VG_FEATURE_POST = 0, VG_FEATURE_LINE = 1, VG_FEATURE_BLOCK = 2 };

/* A feature element: its footprint (a box) and what it is. */
typedef struct vg_feature {
  const char* id;         /* e.g. "post-3"; owned by the layers */
  int32_t kind;           /* VG_FEATURE_* */
  int32_t semantic_class; /* VG_CLASS_* */
  double x, y;            /* center */
  double length, width;   /* along and across its axis, m */
  double axis;            /* radians from x, [0, pi) */
  double height;          /* top above the ground, m */
  int32_t seen;           /* walks that saw it */
  int32_t missed;         /* walks in a row since that covered it but didn't */
  int32_t retired;        /* missed too often; kept, not current */
  double spread;          /* farthest sighting from its position, m */
} vg_feature;

/* A spot to stand on to see a hole, and which way to face. */
typedef struct vg_look_spot {
  double x, y;
  double heading;  /* radians from x, toward what it sees */
  double distance; /* to the hole's nearest cell, m */
  double sees;     /* share of the hole in view from here, 0-1 */
} vg_look_spot;

/* A hole in the ground (unknown cells) to go and look at. */
typedef struct vg_guidance_target {
  int32_t rank;  /* 1 = largest */
  int32_t order; /* when to visit it, 1 = first (nearest next) */
  double area;   /* m^2 */
  double center_x, center_y;
  double seen;       /* share of it in view from its spots together */
  size_t first_spot; /* its spots: spots[first_spot .. first_spot + spot_count) */
  size_t spot_count;
} vg_guidance_target;

enum { VG_EDIT_GROUND = 0, VG_EDIT_NOT_GROUND = 1, VG_EDIT_BOUNDARY = 2 };

/* A user's edit, and (area edits) how walks recorded after it agree. */
typedef struct vg_site_edit {
  const char* id;       /* "edit-N" */
  const char* time;     /* ISO 8601 UTC */
  int32_t kind;         /* VG_EDIT_* */
  const double* points; /* x0, y0, x1, y1, ...: an area, or a boundary line */
  size_t point_count;
  const char* note; /* "" if none */
  int32_t reviewed; /* 0 for boundary lines and before the layers are made again */
  size_t cells;     /* the area's cells */
  size_t disagreeing_cells;
  const char* disagreeing_walks; /* walks since the edit that disagree, ';'-separated */
} vg_site_edit;

typedef struct vg_site_layers_info {
  int32_t has_ground; /* the ground layer has been made */
  int32_t has_guidance;
  int32_t done;        /* no unknown hole left worth looking at */
  double unknown_area; /* m^2 of unknown ground, over all targets */
  size_t boundary_vertex_count;
  size_t feature_count;
  size_t target_count;
  size_t spot_count;
  size_t edit_count;
} vg_site_layers_info;

/* Reads the layers of the site in dir (none made yet: all empty). Open again
 * after a job changes them. Strings and arrays below belong to the handle
 * and live until it's freed. */
VG_API vg_status vg_site_layers_open(const char* dir, vg_site_layers** out);
VG_API void vg_site_layers_free(vg_site_layers* layers);
VG_API vg_status vg_site_layers_get_info(const vg_site_layers* layers, vg_site_layers_info* out);
/* One of the ground layer's grids (VG_GROUND_GRID_*), as a new grid: free it
 * with vg_grid_free. VG_ERROR_FAILED if the ground layer isn't made. */
VG_API vg_status vg_site_layers_ground_grid(const vg_site_layers* layers, int32_t which,
                                            vg_grid** out);
/* The site's boundary, counter-clockwise (count 0 with no boundary walk). */
VG_API vg_status vg_site_layers_boundary(const vg_site_layers* layers,
                                         const vg_boundary_vertex** vertices, size_t* count);
VG_API vg_status vg_site_layers_features(const vg_site_layers* layers, const vg_feature** features,
                                         size_t* count);
/* Targets in visiting order; spots as indexed by the targets. */
VG_API vg_status vg_site_layers_guidance(const vg_site_layers* layers,
                                         const vg_guidance_target** targets, size_t* target_count,
                                         const vg_look_spot** spots, size_t* spot_count);
/* Area edits, then boundary lines, each in the order made. */
VG_API vg_status vg_site_layers_edits(const vg_site_layers* layers, const vg_site_edit** edits,
                                      size_t* count);

/* ===== Day zero: a site from public data (include/vg_core/public_data.hpp)
 *
 * Before anyone walks the yard: the USGS 3DEP lidar and building footprints
 * (USA Structures) around an anchor give the ground, the buildings with their
 * roofs, the trees, and the sun (docs/design/day-zero.md,
 * docs/pipeline/sites.md). The site's frame is east-north-up at the anchor:
 * x east, y north, z up, meters, z 0 at the lidar's ground under the anchor.
 * The sun lands in layers/sun/ as for a walked site (hours_MM.asc,
 * hours_year.asc: crowns solid; hours_MM_leaf_off.asc,
 * hours_year_leaf_off.asc: letting light through as the leaf-off lidar did;
 * sky_view.asc): read them with vg_grid_load. Since API version 16. */

/* vg site seed: seeds site_dir (it must have no walks) from the lidar (a
 * folder with a fetched EPT dataset: ept.json and the ept-data/<node>.laz
 * nodes covering the site, as from USGS 3DEP; or a file: a CSV of latitude,
 * longitude, z, class, return, returns, or vg_core's binary lidar file;
 * docs/formats.md) and a footprint GeoJSON (may be NULL: no buildings), then
 * makes its sun layer. The lidar cropped to the site and the footprints are
 * kept in layers/public/input/, so the fetched files can be deleted after.
 * flags are pairs: "--lidar-name", "--lidar-captured", "--footprints-name",
 * "--footprints-captured", "--vertical-datum" (text),
 * "--half-size", "--cell", "--min-tree-top", "--sample-radius",
 * "--sample-height" (m); "--boundary" "LAT,LON;LAT,LON;..." (the user's,
 * drawn: it becomes the site's boundary, read with vg_site_layers_boundary,
 * and the sun is sampled inside it; it must lie inside the seeded square);
 * "--imagery" FILE (PNG or JPEG, north up in Web Mercator) with
 * "--imagery-bounds" "S,W,N,E" (degrees), "--imagery-name",
 * "--imagery-captured" (an aerial image, kept for the map: see
 * vg_public_layers_imagery; since 17; with the lidar's views of its
 * bounds, as vg_public_views makes, since 18); "--infrared" FILE (PNG or
 * JPEG of the same bounds as --imagery, which it needs: NAIP's bands near
 * infrared, red and green as the image's red, green and blue, as USGS's
 * image service exports with bandIds 3,0,1 and no rendering) with
 * "--infrared-name", "--infrared-captured": the paved ground, read with
 * VG_PUBLIC_GRID_PAVED (since 19). With an image that decodes, the
 * trees' colours in it (vg_public_tree, since 20). Since 21 the seed also
 * writes the site as a world to show in 3D, layers/public/world.json
 * (docs/formats.md), and takes "--world-lidar" DIR: a fetched EPT folder of
 * the lidar's coarse levels round the site, for the ground past it (600 m
 * each way in 5 m cells; without it, or if it can't be read, the world
 * stops at the site). Since 22 it takes "--soil" FILE (USDA Soil Data
 * Access's answers for the boundary: docs/formats.md, "Soil survey answers")
 * and "--zone" FILE (the 2023 USDA hardiness grid's tile round the anchor:
 * "Hardiness zone tile") and writes layers/public/soil.json and zone.json,
 * read as files; either skipped, with a line in the log, if it can't be
 * read. Since 23 it takes "--frost" FILE (the climate normals' frost-date
 * cell round the anchor: "Frost-date cell") and writes
 * layers/public/frost.json, the same way. flags may be NULL when
 * flag_count is 0. VG_ERROR_CONFIG on a bad flag or anchor; VG_ERROR_FAILED if a file
 * can't be read, the boundary is bad (crosses itself, past the square),
 * there's no lidar ground near the anchor, or the site has walks. */
VG_API vg_status vg_site_seed(const char* site_dir, double latitude, double longitude,
                              const char* lidar_path, const char* footprints_path,
                              const char* const* flags, size_t flag_count, vg_log_fn log,
                              void* user_data);

typedef struct vg_public_layers vg_public_layers;

typedef struct vg_public_info {
  double latitude, longitude; /* the anchor, WGS84 degrees */
  double ground_height;       /* z 0 in the lidar's vertical datum, m */
  double cell_size;           /* of the grids, m */
  size_t dataset_count;
  size_t building_count;
  size_t tree_count;
  int32_t has_house; /* a building at or near the anchor */
} vg_public_info;

/* A dataset the site was made from: show its attribution with anything from it. */
typedef struct vg_public_dataset {
  const char* role; /* "lidar", "footprints", "imagery" (since 17) or "infrared" (since 19) */
  const char* name;
  const char* captured; /* when the data was captured, as known; may be "" */
  const char* licence;
  const char* attribution;
  const char* file;
  const char* sha256;
} vg_public_dataset;

typedef struct vg_public_building {
  const char* id;        /* the footprint dataset's */
  int32_t house;         /* the building at or nearest the anchor */
  int32_t roof_source;   /* VG_PROVENANCE_PUBLIC: planes fitted to the lidar;
                            VG_PROVENANCE_PUBLIC_INFERRED: flat, from few returns
                            or the footprint's height */
  int32_t roof_planes;
  double area;           /* m^2 */
  double eaves, ridge;   /* the roof over the ground at the outline (median), and its highest, m */
  const double* outline; /* x0, y0, x1, y1, ... counter-clockwise, site frame */
  size_t outline_count;  /* points */
} vg_public_building;

typedef struct vg_public_tree {
  double x, y;     /* its top, site frame */
  double height;   /* over the ground, m */
  double radius;   /* of a circle of the crown's area, m */
  double base;     /* where the crown starts over the ground, m; NaN if unknown */
  double through;  /* share of the lidar's returns there that reached the ground (leaf-off) */
  int32_t standalone; /* a tree on its own, not part of a canopy */
  /* Since 20: the crown's colour in the aerial image the site was seeded with
   * (its median, sRGB 0-1), on the image's day: show it with that date.
   * has_colour 0: no image, or too little of the crown on it. distinct: it
   * stands out from the greens (a red maple; a tree in bloom that day). */
  int32_t has_colour;
  float red, green, blue;
  int32_t distinct_colour;
} vg_public_tree;

/* The public layers' grids (vg_public_layers_grid). */
enum {
  VG_PUBLIC_GRID_GROUND = 0,         /* site z, m */
  VG_PUBLIC_GRID_GROUND_SOURCE = 1,  /* VG_PROVENANCE_PUBLIC or _PUBLIC_INFERRED (filled) */
  VG_PUBLIC_GRID_CANOPY_TOP = 2,     /* trees' height over the ground, m; NaN off the canopy */
  VG_PUBLIC_GRID_CANOPY_BASE = 3,    /* where crowns start over the ground, m */
  VG_PUBLIC_GRID_CANOPY_THROUGH = 4, /* 0-1: the lidar's returns reaching the ground */
  /* 1 paved (driveways, streets, patios, paths: nowhere to plant), 0 not,
   * NaN off the image; at 0.5 m over the seeded square. Seeded with
   * "--infrared" only: VG_ERROR_FAILED without. Since 19. */
  VG_PUBLIC_GRID_PAVED = 5
};

/* A seeded site's objects (include/vg_core/public_objects.hpp): the house
 * and other buildings, the trees, and with lidar of at least 8 returns a m^2
 * the walls, fences and shrubs, each in layers/public/world.json with its id
 * ("object": building/<id>, tree/<n>, wall/<n>, shrub/<n>). The ones the
 * user took out are listed in layers/objects/removed.json (docs/formats.md,
 * "Removed objects"); the world shows the rest, and the sun leaves them out.
 * vg_site_remove_objects sets that list to ids (count may be 0: none taken
 * out; ids may be NULL then) and makes the sun layer again without them, as
 * the seed made it (seconds to a minute). VG_ERROR_FAILED if the site wasn't
 * seeded or a file can't be written. Since 24. */
VG_API vg_status vg_site_remove_objects(const char* site_dir, const char* const* ids,
                                        size_t count, vg_log_fn log, void* user_data);

/* Reads a seeded site's public layers. VG_ERROR_FAILED if it wasn't seeded.
 * Strings and arrays below belong to the handle and live until it's freed. */
VG_API vg_status vg_public_layers_open(const char* site_dir, vg_public_layers** out);
VG_API void vg_public_layers_free(vg_public_layers* layers);
VG_API vg_status vg_public_layers_get_info(const vg_public_layers* layers, vg_public_info* out);
VG_API vg_status vg_public_layers_datasets(const vg_public_layers* layers,
                                           const vg_public_dataset** datasets, size_t* count);
VG_API vg_status vg_public_layers_buildings(const vg_public_layers* layers,
                                            const vg_public_building** buildings, size_t* count);
VG_API vg_status vg_public_layers_trees(const vg_public_layers* layers,
                                        const vg_public_tree** trees, size_t* count);
/* One of the grids (VG_PUBLIC_GRID_*), as a new grid: free it with vg_grid_free. */
VG_API vg_status vg_public_layers_grid(const vg_public_layers* layers, int32_t which,
                                       vg_grid** out);

/* The aerial image the site was seeded with: its file and where it lies,
 * to draw it under the map. file is "" without one. Since 17; the lidar's
 * views of the same bounds (vg_public_views) since 18, "" without them. */
typedef struct vg_public_imagery {
  const char* file;                /* PNG or JPEG; belongs to the handle */
  double south, west, north, east; /* WGS84 degrees */
  double x0, y0, x1, y1;           /* the image's left, bottom, right, top, site frame, m */
  const char* lidar_crowns;        /* PNG, the surface with the tree crowns */
  const char* lidar_bare;          /* PNG, without them */
} vg_public_imagery;
VG_API vg_status vg_public_layers_imagery(const vg_public_layers* layers, vg_public_imagery* out);

/* Renders views of the lidar to draw a boundary over, beside an aerial
 * image of the same bounds (south, west, north, east; WGS84 degrees), and
 * writes them into out_dir (made if need be): lidar_crowns.png, the surface
 * with the tree crowns, and lidar_bare.png, without them (the ground, the
 * buildings, and what's under 2.5 m: hedges, fences, sheds). Hillshaded and
 * tinted, RGBA, north up in Web Mercator over the bounds, so either draws in
 * the image's place; transparent where there's no lidar. lidar_path and
 * footprints_path (may be NULL) as vg_site_seed's. VG_ERROR_INVALID_ARGUMENT
 * for bounds that aren't a box or are over 2 km across; VG_ERROR_FAILED if a
 * file can't be read or written. Since 18. */
VG_API vg_status vg_public_views(const char* lidar_path, const char* footprints_path,
                                 double south, double west, double north, double east,
                                 const char* out_dir, vg_log_fn log, void* user_data);

/* ===== Live guidance (include/vg_core/live_guidance.hpp) =============== */

/* Ground-fill guidance while walking: the site's holes closing as the live
 * map (vg_map_builder) sees them, and where to go next. For a walk recorded
 * in the same tracking session as one of the site's walks (the same
 * vg_session_info.tracking_frame), which places it in the site. Give the
 * live map the stages' minimum voxel weight
 * (vg_map_builder_set_min_weight(builder, 0.05) for depth with confidence,
 * as ARCore's), or faint far readings count as seeing holes. Since API
 * version 2. */
typedef struct vg_live_guidance vg_live_guidance;

typedef struct vg_live_target {
  int32_t rank;  /* 1 = largest, as in vg_site_layers_guidance */
  int32_t order; /* the planned visiting order */
  double area;   /* m^2 */
  double center_x, center_y;
  size_t cells;
  size_t seen_cells;
  double seen;  /* share seen while walking, 0-1 */
  int32_t done; /* seen enough */
} vg_live_target;

typedef struct vg_live_guidance_state {
  int32_t done;         /* every hole done */
  double unseen_area;   /* m^2 of the holes not yet seen */
  int32_t has_position; /* once a camera pose is set */
  double x, y;          /* the camera, site frame */
  /* Where to go next: the nearest spot of a hole not yet done. */
  int32_t has_next;
  int32_t next_rank;
  double next_x, next_y;
  double next_heading;  /* which way to face there, radians from x */
  double next_distance; /* m */
  double next_turn;     /* radians to turn to walk toward it, + left, (-pi, pi] */
  double facing;        /* which way the camera faces, radians from x (with has_position) */
} vg_live_guidance_state;

/* For the site in site_dir (its layers as last made) and the tracking frame
 * of the walk being recorded. VG_ERROR_FAILED, saying why, when the site has
 * no ground layer or no walk in that tracking frame. */
VG_API vg_status vg_live_guidance_open(const char* site_dir, const char* tracking_frame,
                                       vg_live_guidance** out);
VG_API void vg_live_guidance_free(vg_live_guidance* live);
/* The live height map's changed cells (vg_map_update.cells), with its cell
 * size (vg_map_builder_config.height_cell_size). */
VG_API vg_status vg_live_guidance_update(vg_live_guidance* live, const vg_height_cell* cells,
                                         size_t count, double cell_size);
/* The camera's pose in the walk's world frame, optical frame (z forward):
 * world_from_body times body_from_camera. */
VG_API vg_status vg_live_guidance_set_camera_pose(vg_live_guidance* live,
                                                  const vg_pose* world_from_camera);
VG_API vg_status vg_live_guidance_get_state(const vg_live_guidance* live,
                                            vg_live_guidance_state* out);
/* The holes by rank; owned by the handle until the next call of this. */
VG_API vg_status vg_live_guidance_targets(vg_live_guidance* live, const vg_live_target** targets,
                                          size_t* count);
/* The holes' cells on the ground layer's grid (info: its origin, cell size,
 * width and height): info.width * info.height bytes, row-major from the
 * bottom row up, 0 not a hole, 1 not yet seen, 2 seen. For a map to show the
 * holes filling in. Owned by the handle until the next call of this. */
VG_API vg_status vg_live_guidance_cells(vg_live_guidance* live, const uint8_t** cells,
                                        vg_grid_info* info);

/* ===== Pipeline jobs (include/vg_core/config/jobs.hpp) ================= */

/* Each job takes settings as command-line arguments, applied in order over
 * the defaults: "--config", FILE, "--set", "PATH=VALUE", or a short flag and
 * its value. settings may be NULL when settings_count is 0. Progress goes to
 * log (may be NULL). Jobs run on the calling thread and can take minutes:
 * call them from a worker thread. */

/* vg replay. complete (may be NULL) is 0 if a stage couldn't run (the sun
 * stage, with no location). */
VG_API vg_status vg_replay(const char* session, const char* package_dir,
                           const char* const* settings, size_t settings_count, vg_log_fn log,
                           void* user_data, int32_t* complete);
/* vg map: re-run stages ("surface", "ground", ..., or "all"). */
VG_API vg_status vg_map_stages(const char* package_dir, const char* const* stages,
                               size_t stage_count, const char* const* settings,
                               size_t settings_count, vg_log_fn log, void* user_data,
                               int32_t* complete);
/* vg site add. all_added (may be NULL) is 0 if a walk didn't line up. */
VG_API vg_status vg_site_add(const char* site_dir, const char* const* package_dirs,
                             size_t package_count, int32_t force, const char* const* settings,
                             size_t settings_count, vg_log_fn log, void* user_data,
                             int32_t* all_added);
/* vg site maps. */
VG_API vg_status vg_site_make_maps(const char* site_dir, const char* const* settings,
                                   size_t settings_count, vg_log_fn log, void* user_data);
/* vg site ground: remakes the site's layers (ground, boundary, features,
 * guidance) from its walks and edits. Since API version 2. */
VG_API vg_status vg_site_make_ground(const char* site_dir, const char* const* settings,
                                     size_t settings_count, vg_log_fn log, void* user_data);
/* vg site edit: adds an edit (kind VG_EDIT_*; points x0, y0, x1, y1, ... in
 * the site frame: an area of 3 or more, a boundary line of 2 or more; note
 * one line, may be NULL), then remakes the layers. The new edit's id
 * ("edit-N") is copied to id (may be NULL) if it fits in id_size bytes with
 * its terminating NUL. Since API version 2. */
VG_API vg_status vg_site_add_edit(const char* site_dir, int32_t kind, const double* points,
                                  size_t point_count, const char* note, char* id, size_t id_size,
                                  vg_log_fn log, void* user_data);
/* vg site delete-edit: takes the edit out, then remakes the layers.
 * VG_ERROR_CONFIG if the site has no such edit. Since API version 2. */
VG_API vg_status vg_site_delete_edit(const char* site_dir, const char* id, vg_log_fn log,
                                     void* user_data);

/* ---- Garden ------------------------------------------------------------- */

/* The garden's places (include/vg_core/garden.hpp, docs/pipeline/garden.md):
 * beds, containers, borders as polygons in the site frame, stored in the
 * site's garden/edits.csv, and each place's summary over the site's layers
 * (sun by month with its spread, its class and how well it's mapped, the
 * sky view, the ground, a raised bed's rim, the slope, the data's age).
 * Since API version 8. */
typedef struct vg_garden vg_garden;

/* Place kinds, as text: "in_ground_bed", "raised_bed", "container",
 * "grow_bag", "lawn", "border", "tree_area", "other". */
typedef struct vg_garden_place {
  const char* id;         /* "p1", ...; ignored when adding */
  const char* name;
  const char* kind;
  const char* group;      /* "" for none */
  const double* outline;  /* x0, y0, x1, y1, ...: the site frame, m */
  size_t outline_points;
  int32_t has_height;     /* a raised bed's or container's rim (m) */
  double height;
  const char* note;
  const char* created;    /* UTC, "YYYY-MM-DDTHH:MM:SSZ"; ignored when adding */
  const char* ended;      /* "" while it exists; ignored when adding */
} vg_garden_place;

/* What vg_garden_set_place changes: NULL strings and outline_points 0 keep
 * a field; "" clears a group or note. */
enum { VG_GARDEN_HEIGHT_KEEP = 0, VG_GARDEN_HEIGHT_SET = 1, VG_GARDEN_HEIGHT_CLEAR = 2 };
typedef struct vg_garden_change {
  const char* name;
  const char* kind;
  const char* group;
  const char* note;
  const double* outline;
  size_t outline_points;
  int32_t height_change;  /* VG_GARDEN_HEIGHT_* */
  double height;
} vg_garden_change;

/* A grid over a place: the spread across it; coverage 0 without data. */
typedef struct vg_garden_stats {
  double mean, min, max, p10, p50, p90;
  double coverage; /* share of the place's area with data, 0..1 */
} vg_garden_stats;

/* How far to trust a place's hours: under half of it mapped, show none. */
enum { VG_GARDEN_UNMAPPED = 0, VG_GARDEN_PARTLY_MAPPED = 1, VG_GARDEN_MAPPED = 2 };
/* By the year's median a day: under 3 h, 3 to 6, 6 or more. */
enum { VG_SUN_UNKNOWN = 0, VG_SUN_SHADE = 1, VG_SUN_PART = 2, VG_SUN_FULL = 3 };

typedef struct vg_garden_summary {
  double area_m2;
  int32_t status;              /* VG_GARDEN_* */
  int32_t sun_class;           /* VG_SUN_* */
  vg_garden_stats sun_months[12]; /* hours on each month's 15th, January first */
  vg_garden_stats sun_year;    /* hours over the year */
  vg_garden_stats sky_view;    /* 0..1 */
  double ground[5];            /* shares: unmapped, measured, filled, covered, unknown */
  int32_t has_raised;          /* the surface inside over just outside */
  double raised_m;
  double slope_deg;
  double downhill_compass_deg; /* from true north; NaN where not placed on the Earth */
  char newest[24], oldest[24]; /* when the data under it was recorded; "" unknown */
  char sun_assumes[256];       /* what the sun layer assumes (cut to fit) */
} vg_garden_summary;

/* The garden of the site in site_dir (empty if it has none yet). */
VG_API vg_status vg_garden_open(const char* site_dir, vg_garden** out);
VG_API void vg_garden_free(vg_garden* garden);
/* Its places in the order added (ended ones only with include_ended);
 * owned by the handle until the next call on it. */
VG_API vg_status vg_garden_places(vg_garden* garden, int32_t include_ended,
                                  const vg_garden_place** places, size_t* count);
/* Adds a place (3 points or more, with area; a known kind), saved at once.
 * Its id is copied to id (may be NULL) if it fits in id_size bytes with its
 * NUL. VG_ERROR_INVALID_ARGUMENT for a bad place, nothing saved. */
VG_API vg_status vg_garden_add_place(vg_garden* garden, const vg_garden_place* place, char* id,
                                     size_t id_size);
VG_API vg_status vg_garden_set_place(vg_garden* garden, const char* id,
                                     const vg_garden_change* change);
VG_API vg_status vg_garden_end_place(vg_garden* garden, const char* id);
/* A place's summary over the site's layers as they are now. */
VG_API vg_status vg_garden_summarize(vg_garden* garden, const char* id, vg_garden_summary* out);

/* ---- Plant knowledge ---------------------------------------------------- */

/* A vg_data release (include/vg_core/config/knowledge.hpp,
 * docs/design/plant-data.md): what plants need, every fact cited. Since API
 * version 10. */
typedef struct vg_knowledge vg_knowledge;

/* A value, or [low, high] where sources or plants vary (low == high for one
 * value); both NaN when no source gives it. */
typedef struct vg_range {
  double low, high;
} vg_range;

enum { VG_SEASON_UNKNOWN = 0, VG_SEASON_COOL = 1, VG_SEASON_WARM = 2 };
enum {
  VG_FROST_UNKNOWN = 0,
  VG_FROST_HARDY = 1,      /* grows with 40 F days, may survive a light frost */
  VG_FROST_SEMI_HARDY = 2, /* needs 40-50 F days, less frost tolerant */
  VG_FROST_TENDER = 3,     /* needs days above 55 F, no frost */
  VG_FROST_VERY_TENDER = 4 /* needs days above 60 F, no frost */
};
/* What a light figure rests on: the crop named by a source, its group, or a
 * source's rule for most vegetables. */
enum { VG_LIGHT_UNKNOWN = 0, VG_LIGHT_CROP = 1, VG_LIGHT_GROUP = 2, VG_LIGHT_GENERAL_RULE = 3 };
enum { VG_DAYS_UNSPECIFIED = 0, VG_DAYS_FROM_TRANSPLANT = 1, VG_DAYS_FROM_SEED = 2 };

typedef struct vg_taxon {
  const char* id;
  const char* scientific_name;
  const char* cultivar_group; /* "" for a species */
  const char* family;
  const char* common_name;  /* the usual one (en-US) */
  const char* common_names; /* all of them, "; "-separated */
  int32_t taxonomy_checked;
  int32_t season;           /* VG_SEASON_* */
  int32_t frost;            /* VG_FROST_* */
  vg_range light_min_hours; /* direct sun a day it needs */
  vg_range light_ideal_hours;
  int32_t light_basis;      /* VG_LIGHT_* */
  const char* light_note;
  vg_range days_to_harvest;
  int32_t days_from;        /* VG_DAYS_* */
  vg_range spacing_in_row, spacing_between_rows, block_spacing; /* m */
  const char* sources;      /* the source ids its facts cite, "; "-separated */
} vg_taxon;

typedef struct vg_knowledge_source {
  const char* id;
  const char* kind;
  const char* title;
  const char* publisher;
  const char* url;
  const char* accessed;
} vg_knowledge_source;

/* Reads a release. VG_ERROR_FAILED, saying why, if it can't be read or has a
 * schema version this library doesn't know. */
VG_API vg_status vg_knowledge_open(const char* release_json, vg_knowledge** out);
VG_API void vg_knowledge_free(vg_knowledge* knowledge);
/* Its dataset version ("2026.12.0"); owned by the handle. */
VG_API const char* vg_knowledge_version(const vg_knowledge* knowledge);
/* Every taxon, by id; owned by the handle. */
VG_API vg_status vg_knowledge_taxa(const vg_knowledge* knowledge, const vg_taxon** taxa,
                                   size_t* count);
/* A source by id; its strings owned by the handle. VG_ERROR_INVALID_ARGUMENT
 * if there's none. */
VG_API vg_status vg_knowledge_get_source(const vg_knowledge* knowledge, const char* id,
                                         vg_knowledge_source* out);

/* ---- Site overlay ------------------------------------------------------- */

/* What to draw over the camera image (include/vg_core/site_overlay.hpp): the
 * site's boundary as a line on the ground and its ground states as cells on
 * the ground, in the world frame of a tracking session (vg's: z up, meters),
 * so the user can check them by looking. Works once a walk recorded in that
 * session is in the site (as for live guidance). Since API version 3. */
typedef struct vg_site_overlay vg_site_overlay;

typedef struct vg_overlay_point {
  double x, y, z;
  int32_t edge; /* VG_EDGE_* of the stretch it's on */
} vg_overlay_point;

typedef struct vg_overlay_cell {
  double x, y, z; /* the cell's center, on the ground */
  /* Its corners (x, y, z each), counter-clockwise; neighbors share theirs, so
   * the cells draw as one surface over the ground. */
  double corners[4][3];
  int32_t state; /* VG_GROUND_* (never VG_GROUND_OUTSIDE) */
} vg_overlay_cell;

/* VG_ERROR_FAILED if the site has no ground layer yet or no walk recorded in
 * tracking_frame. */
VG_API vg_status vg_site_overlay_open(const char* site_dir, const char* tracking_frame,
                                      vg_site_overlay** out);
VG_API void vg_site_overlay_free(vg_site_overlay* overlay);
/* The boundary as a closed line (the last point repeats the first), with a
 * point every 25 cm or so; count 0 with no boundary. Owned by the overlay. */
VG_API vg_status vg_site_overlay_boundary(const vg_site_overlay* overlay,
                                          const vg_overlay_point** points, size_t* count);
/* The ground cells inside the boundary, squares of cell_size meters whose
 * sides run along yaw (radians, counter-clockwise from the world's x) and
 * across it. Owned by the overlay. */
VG_API vg_status vg_site_overlay_cells(const vg_site_overlay* overlay,
                                       const vg_overlay_cell** cells, size_t* count,
                                       double* cell_size, double* yaw);

/* ---- Structures --------------------------------------------------------- */

/* A site's structures (include/vg_core/structures.hpp, stage 3): its facades
 * (walls and fences) in stretches with heights, and the stations to trace
 * the unknown or doubtful ones from, in the world frame of the AR session
 * being recorded (placed as live guidance is), with the heights traced live
 * from the frames fed to it: to draw the roofline over the camera while the
 * user pans along it at a station. The station's recording, added to the
 * site as a walk, is the evidence that counts. Since API version 5. */
typedef struct vg_structures vg_structures;

/* Where a stretch's height came from. */
enum {
  VG_STRETCH_TRACED = 0,
  VG_STRETCH_DEPTH = 1,
  VG_STRETCH_UNKNOWN = 2,
  VG_STRETCH_EDITED = 3,
  VG_STRETCH_CARVED = 4 /* since API version 12: carved from rays over the wall (its eave) */
};

typedef struct vg_structure_stretch {
  int32_t facade;          /* index of its facade */
  double from[3], to[3];   /* its base line's ends, on the ground */
  double height;           /* the layer's (m over the ground; 0 if unknown) */
  int32_t source;          /* VG_STRETCH_* */
  int32_t live_hits;       /* rays of the frames fed that met it */
  double live_height;      /* their median (0 without) */
} vg_structure_stretch;

/* Why a station is there. */
enum { VG_STATION_UNKNOWN = 0, VG_STATION_DEPTH = 1, VG_STATION_DOUBTFUL = 2 };

typedef struct vg_structure_station {
  int32_t facade;        /* the facade it looks at */
  double position[3];    /* where to stand, on the ground */
  double heading;        /* to face: radians counter-clockwise from the world's x */
  double target[3];      /* the middle of the stretch it looks at, on the ground */
  double distance;       /* to it (m) */
  double look_up;        /* how far up to look at its expected top (radians) */
  double expected;       /* the height expected (m) */
  double s_from, s_to;   /* the run of the facade it looks at (m along it) */
  int32_t reason;        /* VG_STATION_* */
} vg_structure_station;

/* For the site in site_dir (its structures layer as last made) and the
 * tracking frame of the walk being recorded. VG_ERROR_FAILED, saying why,
 * without facades or a placement. */
VG_API vg_status vg_structures_open(const char* site_dir, const char* tracking_frame,
                                    vg_structures** out);
VG_API void vg_structures_free(vg_structures* structures);
/* A frame with labels (none: nothing traced), seen from world_from_camera
 * (optical frame, z forward, in the walk's world). */
VG_API vg_status vg_structures_add_depth(vg_structures* structures, const vg_depth_frame* frame,
                                         const vg_pose* world_from_camera);
/* Every stretch of every facade; owned by the handle until the next call. */
VG_API vg_status vg_structures_stretches(vg_structures* structures,
                                         const vg_structure_stretch** stretches, size_t* count);
/* The stations, most needed first; owned by the handle. */
VG_API vg_status vg_structures_stations(const vg_structures* structures,
                                        const vg_structure_station** stations, size_t* count);

/* ---- Canopy station ----------------------------------------------------- */

/* A canopy station (include/vg_core/canopy_station.hpp, stage 4.4): the user
 * looks up under a tree from a few spots around it. Followed live from the
 * frames fed to it, in the AR session's world (no site needed): the spots
 * stood at, and at each how much of the sky overhead was seen and how much
 * of that is canopy. The station's recording, added to the site as a walk,
 * is the evidence that counts. Since API version 6. */
typedef struct vg_canopy_station vg_canopy_station;

typedef struct vg_canopy_spot {
  double position[3]; /* where the camera was when the spot began */
  int32_t frames;     /* frames looking up from here */
  double seen;        /* share of the sky overhead seen from here, 0..1 */
  double cover;       /* of that, the share that is canopy (not sky), 0..1 */
} vg_canopy_spot;

typedef struct vg_canopy_station_state {
  int32_t current;     /* the spot of the last frame (-1 before any) */
  int32_t spots_done;  /* spots that have seen enough (done_seen) of the sky overhead */
  int32_t spots_wanted;
  int32_t done;        /* spots_done >= spots_wanted */
  double min_elevation; /* the sky overhead: this far up and more (radians) */
  double done_seen;     /* a spot has seen enough with this share of it */
} vg_canopy_station_state;

VG_API vg_status vg_canopy_station_new(vg_canopy_station** out);
VG_API void vg_canopy_station_free(vg_canopy_station* station);
/* A frame with labels (none: nothing), seen from world_from_camera (optical
 * frame, z forward, in the walk's world). */
VG_API vg_status vg_canopy_station_add_depth(vg_canopy_station* station,
                                             const vg_depth_frame* frame,
                                             const vg_pose* world_from_camera);
/* The spots in the order stood at; owned by the handle until the next call. */
VG_API vg_status vg_canopy_station_spots(vg_canopy_station* station, const vg_canopy_spot** spots,
                                         size_t* count, vg_canopy_station_state* state);

/* ---- Skyline station ---------------------------------------------------- */

/* A skyline station (include/vg_core/skyline.hpp, stage 4.4): at two or
 * three spots several metres apart, the phone a little over level, a full
 * circle at each. Followed live from the frames fed to it, in the AR
 * session's world (no site needed): the spots, at each how much of the
 * circle's skyline was seen, and where two spots agree (something far). The
 * station's recording, added to the site as a walk, is the evidence that
 * counts (its skyline.csv). Since API version 7. */
typedef struct vg_skyline_station vg_skyline_station;

typedef struct vg_skyline_spot {
  double position[3]; /* where the camera was when the spot began */
  int32_t frames;     /* frames with skyline edges from here */
  double seen;        /* share of the circle's directions seen, 0..1 */
  double horizon;     /* the median direction's lowest edge (radians over level) */
} vg_skyline_spot;

typedef struct vg_skyline_station_state {
  int32_t current;     /* the spot of the last frame (-1 before any) */
  int32_t spots_done;  /* spots that have seen done_seen of the circle */
  int32_t spots_wanted;
  int32_t done;        /* spots_done >= spots_wanted */
  double done_seen;    /* a spot has seen enough with this share of it */
  double spot_spacing; /* a new spot begins this far from the others (m) */
  double far_share;    /* of directions two spots saw, the share they agree on */
} vg_skyline_station_state;

VG_API vg_status vg_skyline_station_new(vg_skyline_station** out);
VG_API void vg_skyline_station_free(vg_skyline_station* station);
/* A frame with labels (none: nothing), seen from world_from_camera (optical
 * frame, z forward, in the walk's world). */
VG_API vg_status vg_skyline_station_add_depth(vg_skyline_station* station,
                                              const vg_depth_frame* frame,
                                              const vg_pose* world_from_camera);
/* The spots in the order stood at; owned by the handle until the next call. */
VG_API vg_status vg_skyline_station_spots(vg_skyline_station* station,
                                          const vg_skyline_spot** spots, size_t* count,
                                          vg_skyline_station_state* state);

/* ---- Wall walk path ---------------------------------------------------- */

/* Guiding a wall walk live (include/vg_core/wall_path.hpp): from the walls
 * the walk's depth has seen so far, the next few meters of ground path along
 * the wall beside the walker, a spot on the wall to keep the camera on, one
 * cue at a time, and the trail walked with whether it has closed a loop round
 * the house. No site and no placement: all in the AR session's world. Feed it
 * the tracker's camera poses as they are: it undoes the tracker's jumps
 * itself (pose_jumps.hpp, as vg live path and vg replay do), and gives every
 * point back in the tracker's current world, to draw over the camera as it is.
 * Since API version 26. */
typedef struct vg_wall_path vg_wall_path;

/* What to tell the walker, most pressing first. */
enum {
  VG_WALL_CUE_NONE = 0,          /* nothing to say */
  VG_WALL_CUE_NO_WALL = 1,       /* no wall within reach: turn toward the house */
  VG_WALL_CUE_TOO_CLOSE = 2,     /* step out from the wall */
  VG_WALL_CUE_TURN_SLOWER = 3,   /* turning faster than the tracker likes */
  VG_WALL_CUE_FACE_THE_WALL = 4, /* bring the camera back onto the wall or its spot */
  VG_WALL_CUE_TOO_FAR = 5,       /* step in toward the wall */
  VG_WALL_CUE_WALK_ALONG = 6     /* a wall, but no direction yet: walk along it */
};

/* The cue's name ("too_close"); "?" for an unknown value. Static. */
VG_API const char* vg_wall_cue_name(int32_t cue);

typedef struct vg_wall_path_config {
  double standoff;           /* how far from the wall to walk (m); 2 */
  double distance_tolerance; /* too close / too far beyond this of the standoff (m); 1 */
  double lookahead;          /* the path ahead (m); 3 */
  double target_ahead;       /* the camera's spot: by the path this far ahead (m); 1.5 */
  double target_height;      /* ... this high above the walker's ground (m); 1 */
  double max_turn_rate_deg;  /* the camera turning faster (degrees a second); 30 */
  double max_facing_off_deg; /* the camera further off the wall and its spot (degrees); 35 */
  double min_top;            /* a wall is seen at least this high (m); 1.9 */
  double min_loop;           /* walked before the loop can close (m); 15 */
  double close_radius;       /* back this near the start closes it (m); 1.5 */
  int32_t undo_jumps;        /* undo the tracker's pose jumps; 1 */
} vg_wall_path_config;

VG_API vg_status vg_wall_path_config_defaults(vg_wall_path_config* config);

typedef struct vg_wall_path_state {
  double time;              /* s since the first frame */
  double position[3];       /* the walker, on the ground */
  int32_t wall;             /* a wall within reach; the rest of the wall fields only with it */
  double target[3];         /* the camera's spot, on the wall */
  double wall_point[3];     /* the nearest wall, on the ground */
  double wall_distance;     /* m */
  double facing_deg;        /* the camera off the wall or its spot, whichever is nearer */
  int32_t moving;           /* walking (travel_facing_deg only with it) */
  double travel_facing_deg; /* the camera against the way of walking */
  double turn_rate_deg;     /* the camera's heading, degrees a second */
  double speed;             /* m/s */
  int32_t side;             /* +1: the house on the walker's left; -1: right; 0: not yet */
  int32_t cue;              /* VG_WALL_CUE_* */
  double walked;            /* the trail's length (m), over all its pieces */
  int32_t loop_closed;      /* the trail since the last restart came back to its start */
  double loop_gap;          /* how near it came (m), with loop_closed */
  int32_t jumps_undone;     /* the tracker's jumps undone so far */
  int32_t restarts;         /* jumps it couldn't undo: walls and trail started over */
  int32_t restarted;        /* on this frame */
  size_t wall_cells;
  size_t path_points; /* VG_WALL_PATH_AHEAD's count */
} vg_wall_path_state;

/* Which points vg_wall_path_points gives. */
enum {
  VG_WALL_PATH_AHEAD = 0,          /* the path ahead, from the walker, on the ground */
  VG_WALL_PATH_TRAIL = 1,          /* walked since the last restart, a point every 25 cm */
  VG_WALL_PATH_WALLS = 2,          /* the wall cells (20 cm), on the ground */
  VG_WALL_PATH_PREVIOUS_TRAIL = 3, /* before the last restart, where tracking had it */
  VG_WALL_PATH_PREVIOUS_WALLS = 4
};

/* config NULL: the defaults. */
VG_API vg_status vg_wall_path_new(const vg_wall_path_config* config, vg_wall_path** out);
VG_API void vg_wall_path_free(vg_wall_path* path);
/* A depth frame (with labels: unlabeled frames only move the walker) seen
 * from world_from_camera (optical frame, z forward, the tracker's world as it
 * gave it). out (or NULL): the state after it. */
VG_API vg_status vg_wall_path_add_depth(vg_wall_path* path, const vg_depth_frame* frame,
                                        const vg_pose* world_from_camera, vg_wall_path_state* out);
VG_API vg_status vg_wall_path_get_state(const vg_wall_path* path, vg_wall_path_state* out);
/* VG_WALL_PATH_* points as x, y, z triples (count points, 3 * count
 * doubles), in the tracker's current world. Owned by the handle until the
 * next call of this with the same which. */
VG_API vg_status vg_wall_path_points(vg_wall_path* path, int32_t which, const double** xyz,
                                     size_t* count);

/* ---- Relocalization ---------------------------------------------------- */

/* Placing a new walk in the site while it's walked, before any of it is
 * added (docs/design/relocalization.md): every few meters, the live map so
 * far (a vg_map_builder fed the walk) is registered against the site, and a
 * placement is clear once its best fit stays the same over two tries, each
 * fitting well. Show the candidate over the camera (vg_site_overlay_open_placed)
 * for the user to confirm, then vg_site_place_tracking_frame(): live guidance,
 * the overlay and adding the walk's steps place the run there. Where to start
 * walking: the site's localizability layer (vg_site_make_localizability,
 * then vg_grid_load of layers/localizability/localizability.asc: 0 to 1,
 * higher places better). Since API version 3. */
typedef struct vg_relocalizer vg_relocalizer;

/* A placement of a walk's world in the site: site_from_world, turned yaw
 * (radians, counter-clockwise about z) and shifted. */
typedef struct vg_site_placement {
  double yaw;
  double x, y, z;
} vg_site_placement;

typedef struct vg_relocalization_state {
  int32_t placed;              /* the placement is clear */
  vg_site_placement placement; /* when placed */
  double placed_at_m;          /* meters walked when it became clear */
  double walked_m;             /* meters walked so far (the live map's path) */
  int32_t tries;
  /* The last try's best fit, clear or not: a candidate. */
  int32_t has_candidate;
  vg_site_placement candidate;
  double overlap;      /* share of the live map within 1 m of the site */
  double inliers_30cm; /* share of that within 0.3 m */
  double rival_ratio;  /* points lined up over the best rival's (0: no rival) */
  /* With a position hint (since API version 4): the best fit putting the
   * walker outside the hint's circle, over the candidate's (0: none), and
   * whether that refused the try (the walk fits better away from where the
   * user said they are: tell them, and let them move the hint). */
  double outside_ratio;
  int32_t hint_disagrees;
} vg_relocalization_state;

/* Loads the site's walks as the reference (seconds, for a site of many
 * walks). VG_ERROR_FAILED if the site has no walks. */
VG_API vg_status vg_relocalizer_open(const char* site_dir, vg_relocalizer** out);
VG_API void vg_relocalizer_free(vg_relocalizer* relocalizer);
/* A compass heading for the walk's world in the site (site_from_world yaw,
 * radians) and its 1-sigma: narrows the heading search; it can't make a fit
 * clear on its own. */
VG_API vg_status vg_relocalizer_set_heading(vg_relocalizer* relocalizer, double yaw,
                                            double sigma);
/* A kick-starter (since API version 4): the user says that a point of the
 * walk's world (world_x, world_y: e.g. where the camera was when they set
 * it) is at (site_x, site_y) in the site, to within radius meters (e.g. by
 * dragging GPS's circle on the site's map to where they stand). Tries choose
 * among placements putting it inside the circle, and are refused when one
 * outside fits clearly better (hint_disagrees). It can't make a fit clear on
 * its own. A new call replaces the hint; radius 0 removes it. */
VG_API vg_status vg_relocalizer_set_position(vg_relocalizer* relocalizer, double site_x,
                                             double site_y, double world_x, double world_y,
                                             double radius);
/* Where a GPS position (degrees) is in the site, through the site's walks'
 * GPS: where to draw GPS's circle on the site's map (a few meters off, as
 * phone GPS is). VG_ERROR_FAILED if no walk of the site has GPS. Since API
 * version 4. */
VG_API vg_status vg_relocalizer_site_position_of_gps(const vg_relocalizer* relocalizer,
                                                     double latitude, double longitude,
                                                     double* site_x, double* site_y);
/* A GPS fix of the walk, on the same clock as the poses fed to the live map:
 * orders near ties; it can't make a fit clear on its own. */
VG_API vg_status vg_relocalizer_add_gps(vg_relocalizer* relocalizer, const vg_gps_fix* fix);
/* One try with the live map as it is now (seconds: call it off the UI
 * thread, every few meters walked). The state is the relocalizer's so far. */
VG_API vg_status vg_relocalizer_try(vg_relocalizer* relocalizer, const vg_map_builder* live,
                                    vg_relocalization_state* out);
/* The user says the clear placement is wrong (it doesn't line up over the
 * camera): dropped, and not made clear again; the tries go on. */
VG_API vg_status vg_relocalizer_reject(vg_relocalizer* relocalizer);
/* The user accepted the placement of the AR session tracking_frame: kept
 * with the site (relocalized.csv). */
VG_API vg_status vg_site_place_tracking_frame(const char* site_dir, const char* tracking_frame,
                                              const vg_site_placement* placement);
/* Where the AR session tracking_frame sits in the site: a walk of it added,
 * else relocalization's placement. A point of its world p is in the site at
 * Rz(yaw) p + (x, y, z). VG_ERROR_FAILED if the site can't place it. Since
 * API version 9. */
VG_API vg_status vg_site_tracking_frame_placement(const char* site_dir,
                                                  const char* tracking_frame,
                                                  vg_site_placement* out);
/* A face of the house's footprint and the walls a walk ran along it
 * (vg_site_place_public). */
typedef struct vg_house_face {
  double from_x, from_y, to_x, to_y; /* the face, in the site frame (m) */
  int32_t walls;                     /* wall voxels along it */
  double seen;                       /* the length of it they cover (m) */
  double inside;                     /* their median depth inside the footprint (m); NaN: too few */
} vg_house_face;

typedef struct vg_public_placement {
  /* Placed: the walk saw a corner of the house and the fit took. Else
   * problem says why (the faces still say what it saw). */
  int32_t placed;
  char problem[160];
  vg_site_placement placement; /* the AR session's, when placed */
  double eave;                 /* walls stand this far inside the footprint (m) */
  double score;                /* lower is better */
  double moved_deg, moved_m;   /* from the walk's GPS placement, at the house */
  /* Two faces seen at least 45 degrees apart; two facing opposite ways (the
   * eave measured, not assumed: without, the placement can be off along the
   * corner's diagonal by the eave's error). */
  int32_t corner, opposite_faces;
  int32_t ground_points, wall_points; /* evidence used */
  /* The best fit more than 3 degrees or 1 m away: its score (NaN if none). */
  double rival_score, rival_deg, rival_m;
  /* The house's faces, in outline order. Valid until the next
   * vg_site_place_public call on this thread. */
  const vg_house_face* faces;
  size_t face_count;
} vg_public_placement;

/* vg site place: the AR session of a walk (a map package with labels, from
 * vg_replay) placed in a site seeded from public data, against the lidar's
 * ground and the house's footprint, from its GPS
 * (include/vg_core/public_placement.hpp). The walk has to have seen a corner
 * of the house (a wall walk round it); opposite faces make it surer. With
 * keep and placed, the placement is kept for the session (as
 * vg_site_place_tracking_frame) and vg_site_add then puts the session's walks
 * there; else nothing is written (show it over the camera first with
 * vg_site_overlay_open_placed, then keep it). Not being placed is VG_OK with
 * placed 0. VG_ERROR_FAILED if the site wasn't seeded, the package can't be
 * read, has no labels or no tracking frame. Seconds: call it off the UI
 * thread. Since 25. */
VG_API vg_status vg_site_place_public(const char* site_dir, const char* package_dir, int32_t keep,
                                      vg_public_placement* out, vg_log_fn log, void* user_data);
/* The site's overlay placed by a candidate, to confirm it over the camera
 * (as vg_site_overlay_open, which places it by a tracking frame). */
VG_API vg_status vg_site_overlay_open_placed(const char* site_dir,
                                             const vg_site_placement* placement,
                                             vg_site_overlay** out);
/* vg site localizability: the site's localizability layer, from its walks
 * of two days or more (minutes). */
VG_API vg_status vg_site_make_localizability(const char* site_dir, vg_log_fn log,
                                             void* user_data);

/* ---- Segmentation ------------------------------------------------------ */

/* Labels depth images with vg_semantic_class values from the camera image
 * taken with them (include/vg_core/segmentation.hpp: the image turned
 * upright, the model run, its classes mapped to vg's and shrunk to the depth
 * image), for vg_depth_frame.labels. The model runs where the library has a
 * runtime built in: LiteRT on Android (.tflite models, on the GPU where the
 * phone can run them there). Elsewhere vg_segmenter_open fails.
 *
 * Make, use and free a segmenter on one thread: LiteRT's GPU delegate belongs
 * to the thread that made it. Since API version 3. */
typedef struct vg_segmenter vg_segmenter;

typedef struct vg_segmenter_options {
  const char* model_path; /* the model file, e.g. deeplabv3_mnv2_ade20k.tflite */
  /* Which model it is, for its normalization and classes:
   * "deeplabv3_mnv2_ade20k" or "segformer_b0_ade20k". */
  const char* model;
  int32_t gpu;     /* nonzero: try the GPU first, then the CPU */
  int32_t threads; /* CPU threads when on the CPU; 0 for the runtime's default */
} vg_segmenter_options;

typedef struct vg_segment_timing {
  double preprocess_ms;  /* camera image to model input */
  double inference_ms;   /* the model */
  double postprocess_ms; /* scores to depth labels */
} vg_segment_timing;

/* VG_ERROR_CONFIG for an unknown model name; VG_ERROR_FAILED if the model
 * can't be loaded or run, or no runtime is built in. */
VG_API vg_status vg_segmenter_open(const vg_segmenter_options* options, vg_segmenter** out);
VG_API void vg_segmenter_free(vg_segmenter* segmenter);
/* Where the model runs, e.g. "LiteRT GPU" or "LiteRT CPU (GPU failed: ...)".
 * Owned by the segmenter. */
VG_API const char* vg_segmenter_backend(const vg_segmenter* segmenter);
/* Labels a depth_width x depth_height depth image from the NV21 camera image
 * taken with it (width x height, rows packed: the Y plane, then interleaved V
 * and U at half resolution). rotation_cw (0, 90, 180 or 270) turns the camera
 * image upright (vg_upright_rotation). Writes depth_width * depth_height
 * VG_CLASS_* values to labels, row-major in the camera's orientation as the
 * depth image is. timing may be NULL. */
VG_API vg_status vg_segmenter_label_nv21(vg_segmenter* segmenter, const uint8_t* nv21,
                                         int32_t width, int32_t height, int32_t rotation_cw,
                                         int32_t depth_width, int32_t depth_height,
                                         uint8_t* labels, vg_segment_timing* timing);
/* How far to turn a camera image clockwise (0, 90, 180 or 270) to make it
 * upright: the image edge the world's up (+z) points toward goes to the top.
 * world_from_camera in vg's camera frame (OpenCV's: x right, y down). Since
 * API version 3. */
VG_API int32_t vg_upright_rotation(const vg_pose* world_from_camera);

/* ---- Landmarks ---------------------------------------------------------- */

/* Something fixed (a house corner, a shed door) captured as camera keyframes
 * with 3D points, so a later run finds where it is by pointing the phone at
 * it (docs/design/landmarks.md, include/vg_core/landmarks.hpp). A landmark
 * is kept with the site (landmarks/) in the world of the AR session that
 * captured it, and placed wherever the site places that session.
 *
 *  - Capture: a landmark step is recorded as any step; while it is, feed its
 *    frames to a vg_landmark_capture for the meter; once it ends,
 *    vg_site_add_landmark() makes the landmark from the recording.
 *  - A structure station's recording makes one too (kind "station").
 *  - Return: feed a run's frames to a vg_landmark_finder; once clear, show
 *    the overlay placed by it (vg_site_overlay_open_placed) to confirm, then
 *    vg_landmark_finder_accept().
 *
 * The feature model (XFeat, an ONNX file) runs with ONNX Runtime where the
 * library has it built in (the desktop; Android). Since API version 11. */
typedef struct vg_landmark_extractor vg_landmark_extractor;

/* A camera frame for landmarks: the NV21 camera image (Y plane, then
 * interleaved V and U at half resolution, rows packed), its intrinsics, the
 * camera's pose, and the depth image taken with it (with labels: structure
 * points are what landmarks keep). */
typedef struct vg_landmark_frame {
  int64_t timestamp_ns;
  const uint8_t* nv21;
  int32_t width;
  int32_t height;
  vg_intrinsics intrinsics;
  vg_pose world_from_camera;
  const vg_depth_frame* depth;
} vg_landmark_frame;

/* VG_ERROR_FAILED if the model can't be loaded or no runtime is built in.
 * threads: CPU threads (0: the runtime's default). Use it on one thread. */
VG_API vg_status vg_landmark_extractor_open(const char* model_path, int32_t threads,
                                            vg_landmark_extractor** out);
VG_API void vg_landmark_extractor_free(vg_landmark_extractor* extractor);
/* Where it runs, e.g. "ONNX Runtime CPU". Owned by the extractor. */
VG_API const char* vg_landmark_extractor_backend(const vg_landmark_extractor* extractor);

typedef struct vg_landmark_capture vg_landmark_capture;

typedef struct vg_landmark_capture_state {
  double progress; /* 0-1 */
  int32_t done;
  int32_t keyframes;
  int32_t points;         /* structure points over the keyframes */
  double span_deg;        /* across the angles it was seen from */
  int32_t view_points;    /* structure points in the last frame */
  double view_structure;  /* share of its points with depth on structures */
  double extract_ms;      /* the feature model on the last frame */
  char hint[128];         /* what to do when it isn't going well; "" when it is */
} vg_landmark_capture_state;

VG_API vg_status vg_landmark_capture_new(vg_landmark_capture** out);
VG_API void vg_landmark_capture_free(vg_landmark_capture* capture);
/* A frame of the capture (about 0.1 s of work: call it off the UI thread,
 * a few times a second). */
VG_API vg_status vg_landmark_capture_add(vg_landmark_capture* capture,
                                         vg_landmark_extractor* extractor,
                                         const vg_landmark_frame* frame,
                                         vg_landmark_capture_state* out);

#define VG_LANDMARK_PRIMARY "primary"
#define VG_LANDMARK_STATION "station"

typedef struct vg_landmark_made {
  char id[64];
  int32_t kept;   /* saved with the site (it had keyframes) */
  int32_t keyframes;
  int32_t points;
  double quality; /* 0-1 */
  /* The self-check: later keyframes placed against earlier ones. */
  int32_t check_ok;
  int32_t check_placed;
  int32_t check_tries;
  char why[160];  /* why the check failed, or why nothing was kept */
} vg_landmark_made;

/* Makes a landmark from a recording (a landmark step, or a structure
 * station) with the feature model at model_path and keeps it with the site.
 * kind: VG_LANDMARK_*; name may be NULL. Seconds: off the UI thread. */
VG_API vg_status vg_site_add_landmark(const char* site_dir, const char* recording_path,
                                      const char* model_path, const char* kind,
                                      const char* name, vg_landmark_made* out);

typedef struct vg_landmark_info {
  const char* id;
  const char* kind;
  const char* name;
  const char* tracking_frame;
  const char* created;    /* ISO 8601 UTC */
  const char* image_path; /* its first keyframe's camera image, or "" */
  double quality;
  int32_t keyframes;
  int32_t points;
  int32_t placed; /* the site places its AR session */
} vg_landmark_info;

typedef struct vg_landmark_list vg_landmark_list;

/* The site's landmarks; items live until vg_landmark_list_free(). */
VG_API vg_status vg_site_landmarks(const char* site_dir, vg_landmark_list** list,
                                   const vg_landmark_info** items, size_t* count);
VG_API void vg_landmark_list_free(vg_landmark_list* list);
VG_API vg_status vg_site_remove_landmark(const char* site_dir, const char* id);

typedef struct vg_landmark_finder vg_landmark_finder;

typedef struct vg_landmark_finder_state {
  int32_t clear;               /* fixes agreed: the placement is clear */
  vg_site_placement placement; /* the run's world in the site: when clear, or the last fix */
  int32_t has_fix;
  int32_t tries;
  int32_t agreeing;            /* fixes in a row agreeing with the last */
  int32_t landmarks;           /* placed landmarks it looks for */
  /* The last try: */
  int32_t fixed;               /* it placed a landmark */
  int32_t matches;
  int32_t inliers;
  double extract_ms;
  double locate_ms;
  char landmark[64];           /* the landmark of the last fix */
  char why[160];               /* why the last try didn't fix */
  /* API version 15: each try fits its view's matches with those of the
   * views of the 6 s before it (the AR session puts them in one world). */
  int32_t pooled_views;        /* views in the last try's fit (1: alone) */
  int32_t own_inliers;         /* of its fitting matches, its own view's */
} vg_landmark_finder_state;

/* Loads the site's placed landmarks; VG_ERROR_FAILED if it has none. */
VG_API vg_status vg_landmark_finder_open(const char* site_dir, vg_landmark_finder** out);
VG_API void vg_landmark_finder_free(vg_landmark_finder* finder);
/* One frame of the run (a fraction of a second: off the UI thread, a few
 * times a second). Since API version 15 the finder keeps the views of the
 * last 6 s (their features, a few MB) to fit them together. */
VG_API vg_status vg_landmark_finder_add(vg_landmark_finder* finder,
                                        vg_landmark_extractor* extractor,
                                        const vg_landmark_frame* frame,
                                        vg_landmark_finder_state* out);
/* A GPS fix of the run, on the same clock as its frames (API version 14).
 * Once the run's GPS heading is sure enough, fixes far off it are dropped
 * (why: "vetoed: ..."); it never makes a placement clear on its own. */
VG_API vg_status vg_landmark_finder_add_gps(vg_landmark_finder* finder, const vg_gps_fix* fix);
/* The user says the clear placement is wrong: the agreement starts over. */
VG_API vg_status vg_landmark_finder_reject(vg_landmark_finder* finder);
/* The user accepted the clear placement of the AR session tracking_frame:
 * kept with the site (as vg_site_place_tracking_frame), and the frame that
 * placed it added to its landmark as a new look (visit: the run's
 * YYYYMMDD-HHMMSS, or NULL). VG_ERROR_FAILED if it isn't clear. */
VG_API vg_status vg_landmark_finder_accept(vg_landmark_finder* finder, const char* site_dir,
                                           const char* tracking_frame, const char* visit);

#ifdef __cplusplus
}
#endif

#endif /* VG_CORE_C_H */
