#ifndef FIELD_MAP_H
#define FIELD_MAP_H

#include "vision.h"

/* cm, degrees clockwise from the top of the field. Red circle is approximate.
 * Place the wheel-centre reference here BEFORE resetting/powering the MCU. */
#define FIELD_START_X_CM 285.0f
#define FIELD_START_Y_CM 69.5f
#define FIELD_START_YAW_DEG 0.0f

/* Vision calibration origin relative to wheel centre: right, forward, clockwise.
 * The upper camera is on the centreline, 7.5 cm ahead of the wheel centre. */
#define FIELD_VISION_X_CM 0.0f
#define FIELD_VISION_Y_CM 7.5f
#define FIELD_VISION_YAW_DEG 0.0f

typedef struct { uint32_t tick; float x, y, yaw; } FieldPose; /* yaw radians */
#define FIELD_MATCH_BASE_CM 4.0f
#define FIELD_MATCH_DISTANCE_SCALE 0.05f
#define FIELD_TRACK_CAPACITY 48U
#define FIELD_TRACK_HISTORY 8U
#define FIELD_ASSOCIATION_GATE 5.991464547f /* Squared Mahalanobis distance, 95% in 2D. */
#define FIELD_MOTION_VARIANCE_PER_CM 0.09f
#define FIELD_CONFIRM_FRAMES 3U
typedef struct {
    uint32_t tick;
    float x, y;
    uint8_t accepted; /* Raw observation associated with this confirmed ID. */
} FieldSample;
typedef struct {
    uint32_t id, seen_ms, position_ms, observations, revision;
    float x, y, distance, variance; /* KF position and variance of either axis (cm²). */
    uint8_t kind, visible, review, history_count, history_next; /* review is retained for M1 compatibility. */
    FieldSample history[FIELD_TRACK_HISTORY];
} FieldTrack;
typedef struct {
    float x, y, radius;
    uint32_t track_id; /* Stable map-only ID; never modifies vision/task IDs. */
    uint8_t present;
} FieldPoint;
typedef struct {
    FieldPose robot, observed;
    uint32_t frame;
    uint8_t aligned, count, heading_valid;
    FieldPoint points[VISION_MAX_OBJECTS];
    uint32_t epoch, revision, unmapped_count;
    uint8_t track_count;
} FieldMap;
/* Material positions for route planning. Indices have no identity across frames. */
#define MATERIAL_SECTOR_MIN_CM 10.0f
#define MATERIAL_SECTOR_MAX_CM 150.0f
#define MATERIAL_SECTOR_HALF_DEG 40.0f
typedef struct {
    float x, y;
    uint8_t kind, in_safety_zone;
    uint32_t track_id;
} FieldMaterial;
typedef struct {
    FieldMaterial points[FIELD_TRACK_CAPACITY];
    uint32_t frame, captured_ms, dropped;
    uint8_t count, first_current, observed;
    /* For points[first_current + k], the 1-based upper-camera slot in this frame. */
    uint8_t upper_slots[VISION_MAX_OBJECTS];
} FieldMaterialMap;
extern FieldMaterialMap field_material_map;
extern FieldMap field_map;
extern FieldTrack field_tracks[FIELD_TRACK_CAPACITY]; /* Whole-round RAM map. */
/* Upper-camera ground coordinates to wheel-centred body coordinates, in cm. */
void field_map_camera_to_body(float right, float forward, float *body_x, float *body_y);
uint8_t field_map_material_in_range(const VisionObject *object);
void field_map_reset(uint32_t now);
void field_map_correct_pose(float x, float y, float yaw); /* Apply a surveyed field pose, cm/rad. */
/* Continuous position-only correction: retains odometry samples and tracks. */
void field_map_translate(float dx, float dy);
void field_map_forget_material(VisionKind kind, uint32_t track_id, float x, float y, uint32_t picked_tick);
int field_map_pose_at(uint32_t tick, FieldPose *out);
float field_map_travel_cm(void);
void field_map_gap(void); /* Clear interpolation across an unavailable heading. */
void field_map_record(uint32_t sample_tick, float odom_x, float odom_y, float odom_yaw);
void field_map_update(const VisionObservation *observation, uint32_t now);
void field_map_process(void); /* Independent scheduler task; no motion/UART writes. */

#endif
