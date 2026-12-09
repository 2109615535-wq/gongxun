#include "hui_ku.h"

#include "decode_move.h"
#include "faraway.h"
#include "field_map.h"
#include "imu.h"
#include "motor.h"
#include <limits.h>
#include <math.h>
#include <string.h>

#define DEG_RAD (3.14159265358979323846f / 180.0f)
#define HUI_OBS_MAX_MS 200U
#define HUI_LOSS_MS 800U
#define HUI_POS_TOL_CM 2.0f
#define HUI_ANGLE_TOL_DEG 2.0f
#define HUI_KEY3_POS_TOL_CM 4.0f
#define HUI_KEY3_MAX_FIX_CM 50.0f
#define HUI_STOP_CM_S 2.0f
#define HUI_SETTLE_MS 200U
#define HUI_APPROACH_KP 5.0f
#define HUI_TERMINAL_YAW_KP 5.0f
#define HUI_SCAN_DEG_S 90.0f
#define HUI_PENDING_FRAMES 8U
#define HUI_FIRMWARE_VERSION 2026112605U

#define COUNTS_TO_CM (3.14159265358979323846f * wheel_diameter / 40810.0f)

enum {
    LOG_START = 1, LOG_STEP, LOG_FIX, LOG_OBS, LOG_NAV, LOG_WHEEL, LOG_END
};
enum {
    REASON_NONE, REASON_BEGIN, REASON_FIX, REASON_EMPTY, REASON_OTHER_ZONE,
    REASON_AMBIGUOUS, REASON_INVALID, REASON_STALE, REASON_ALIGN,
    REASON_OUTLIER, REASON_SILENCE, REASON_LOSS_TIME, REASON_LOSS_TRAVEL,
    REASON_AT_POINT, REASON_SETTLED, REASON_IMU, REASON_HAZARD, REASON_KEY4,
    REASON_BUSY, REASON_NO_POSE, REASON_TURN, REASON_RESET, REASON_OLD,
    REASON_KEY4_HELD, REASON_SCAN_TIMEOUT, REASON_SCAN_FULL, REASON_ANGLE_WAIT,
    REASON_SCAN_PROGRESS
};
enum { ACTION_STOP, ACTION_PREDICTED, ACTION_CAMERA, ACTION_SEARCH };
enum { OUTCOME_INTERRUPTED, OUTCOME_COMPLETE, OUTCOME_REJECTED, OUTCOME_FAILED };

/* Log payloads are fixed little-endian layouts over the versioned UART5
 * channel. Keep the compact samples aligned and in sync with vision_xy.html. */
typedef struct {
    uint32_t source, result, epoch, zone, valid, obs_max_ms, loss_ms, settle_ms;
    float zx, zy, gx, gy, x, y, yaw, odom_x, odom_y, odom_yaw, imu_yaw;
    float loss_cm, pos_tol, angle_tol, stop_speed, max_fix, ex_x, ex_y, ex_yaw; /* max_fix: 0 means no cap */
    uint32_t firmware_version;
} StartLog;
typedef struct {
    uint32_t from, to, reason, action, frame, age_ms;
    float dx, dy, bearing, loss_cm;
    uint32_t terminal_lost_ms;
    float scan_angle_deg;
} StepLog;
typedef struct {
    uint32_t frame, obs_tick;
    int16_t x_mm, y_mm, angle, yaw, pred_x, pred_y, dx, dy, before_x, before_y, reserved;
    uint8_t flags, matches;
} FixLog;
typedef struct {
    uint32_t reason, first_tick, last_tick, first_frame, last_frame, count, last_good_frame, flags;
    float loss_cm;
} ObsLog;
typedef struct {
    uint32_t frame, applied_tick;
    uint16_t imu_age, obs_age;
    uint8_t stage, action, valid, drive;
    int16_t x, y, yaw, odom_x, odom_y, odom_yaw;
    uint16_t imu_yaw;
    int16_t bearing;
    int16_t forward, right, turn, reserved, applied_forward, applied_right, applied_turn, padding;
    uint32_t terminal_lost_ms;
    float scan_angle_deg;
} NavLog;
typedef struct {
    uint32_t sample_tick, dt_ms;
    int16_t targets[4];
    int32_t delta[4];
} WheelLog;
typedef struct {
    uint32_t source, stage, reason, outcome, drive, started_tick, stopped_tick, encoder_tick;
    uint32_t frame, seen, fixes, rejected, longest_loss_ms, outputs_zero;
    int32_t speed[4];
    float x, y, yaw, dx, dy, bearing, longest_loss_cm;
    uint32_t terminal_lost_ms;
    float scan_angle_deg;
} EndLog;
typedef char HuiLogSizes[(sizeof(StartLog) == 112 && sizeof(StepLog) == 48 &&
                         sizeof(FixLog) == 32 && sizeof(ObsLog) == 36 &&
                         sizeof(NavLog) == 56 && sizeof(WheelLog) == 32 &&
                         sizeof(EndLog) == 108) ? 1 : -1];

typedef HuiKuZone Zone;

typedef struct {
    HuiKuStage stage;
    uint8_t action, reason;
    float forward, right, turn;
} Plan;

typedef struct {
    uint32_t frame, tick;
    int32_t x_mm, y_mm;
    float angle;
    uint8_t reason, flags;
} UpperFrame;

static const Encoder_t *const encoders[4] = { &encoder1, &encoder2, &encoder3, &encoder4 };
static struct {
    Zone zone;
    HuiKuStage stage;
    uint32_t epoch, started, settling_at, frame, obs_tick, last_good_tick, good_frame, applied_tick;
    uint32_t seen, fixes, rejected, longest_loss_ms, nav_tick, wheel_tick;
    uint32_t observed_before, input_frame, terminal_tick, terminal_lost_ms, scan_imu_tick;
    int64_t wheel_count[4];
    float good_travel, longest_loss_cm, bearing, good_heading, good_angle, scan_yaw, scan_turn;
    uint8_t owns, embedded, action, reason, obs_reason, frame_seen, settling, rejected_start, has_reference;
    uint8_t input_seen, pending_start, pending_count, terminal_active, new_reference;
    UpperFrame pending[HUI_PENDING_FRAMES];
    ObsLog missed;
} run;

static float angle_deg(float angle_rad)
{
    return atan2f(sinf(angle_rad), cosf(angle_rad)) / DEG_RAD;
}

static int16_t scaled(float value, float scale)
{
    value *= scale;
    if (value >= INT16_MAX) return INT16_MAX;
    if (value <= INT16_MIN) return INT16_MIN;
    return (int16_t)lroundf(value);
}

static uint8_t pose_flags(uint32_t now)
{
    return (field_map.heading_valid ? 1U : 0U) | (imu_fresh(now) ? 2U : 0U);
}

static uint16_t age16(uint32_t age)
{
    return age < UINT16_MAX ? (uint16_t)age : UINT16_MAX;
}

static float goal_x(void) { return run.zone.gx - field_map.robot.x; }
static float goal_y(void) { return run.zone.gy - field_map.robot.y; }

static float lost_travel(void)
{
    return fmaxf(0.0f, field_map_travel_cm() - run.good_travel);
}

static float scan_degrees(void)
{
    return fmaxf(0.0f, run.scan_turn / DEG_RAD);
}

static void remember_loss(uint32_t now)
{
    uint32_t elapsed = now - run.last_good_tick;
    if (elapsed > run.longest_loss_ms) run.longest_loss_ms = elapsed;
    run.longest_loss_cm = fmaxf(run.longest_loss_cm, lost_travel());
}

static void flush_misses(uint32_t now)
{
    if (!run.missed.reason) return;
    hui_log_record(LOG_OBS, now, &run.missed, sizeof(run.missed));
    memset(&run.missed, 0, sizeof(run.missed));
}

static void observe_miss(uint8_t reason, uint32_t now, uint8_t flags, uint8_t new_frame)
{
    ObsLog *o = &run.missed;
    if (o->reason != reason) {
        flush_misses(now);
        o->reason = reason;
        o->first_tick = now;
        o->first_frame = run.frame;
    }
    o->last_tick = now;
    o->last_frame = run.frame;
    o->count += new_frame;
    o->last_good_frame = run.good_frame;
    o->flags = flags;
    o->loss_cm = lost_travel();
    if (now - o->first_tick >= 500U) flush_misses(now);
    run.obs_reason = reason;
    run.rejected += new_frame;
    remember_loss(now);
}

static void record_nav(uint32_t now)
{
    NavLog r;
    memset(&r, 0, sizeof(r));
    r.frame = run.new_reference ? run.good_frame : run.frame;
    r.applied_tick = body_motion.updated_ms;
    r.imu_age = imu.ready ? age16(now - imu.tick) : UINT16_MAX;
    r.obs_age = run.frame_seen ? age16(now - (run.new_reference ? run.last_good_tick : run.obs_tick)) :
                UINT16_MAX;
    r.stage = (uint8_t)run.stage;
    r.action = run.action;
    r.valid = pose_flags(now);
    r.drive = Motor_DriveEnabled();
    r.x = scaled(field_map.robot.x, 10.0f);
    r.y = scaled(field_map.robot.y, 10.0f);
    r.yaw = scaled(angle_deg(field_map.robot.yaw), 100.0f);
    r.odom_x = scaled(x_body, 10.0f);
    r.odom_y = scaled(y_body, 10.0f);
    r.odom_yaw = scaled(angle_deg(angle_body), 100.0f);
    r.imu_yaw = imu.ready ? (uint16_t)lroundf(imu.raw_yaw * 100.0f) : 0U;
    r.bearing = scaled(run.bearing, 100.0f);
    r.forward = scaled(body_motion.target_forward, 10.0f);
    r.right = scaled(body_motion.target_right, 10.0f);
    r.turn = scaled(body_motion.target_turn, 10.0f);
    r.applied_forward = scaled(body_motion.forward, 10.0f);
    r.applied_right = scaled(body_motion.right, 10.0f);
    r.applied_turn = scaled(body_motion.turn, 10.0f);
    r.terminal_lost_ms = run.terminal_lost_ms;
    r.scan_angle_deg = scan_degrees();
    hui_log_record(LOG_NAV, now, &r, sizeof(r));
    run.nav_tick = now;
}

static void record_wheels(uint32_t now)
{
    unsigned i;
    WheelLog r;
    r.sample_tick = encoder1.last_tick;
    r.dt_ms = r.sample_tick - run.wheel_tick;
    Motor_GetWheelTargets(r.targets);
    for (i = 0; i < 4; ++i) {
        int64_t count = encoder_get_count(encoders[i]);
        int64_t delta = count - run.wheel_count[i];
        r.delta[i] = delta > INT32_MAX ? INT32_MAX : delta < INT32_MIN ? INT32_MIN : (int32_t)delta;
        run.wheel_count[i] = count;
    }
    hui_log_record(LOG_WHEEL, now, &r, sizeof(r));
    run.wheel_tick = r.sample_tick;
}

static uint8_t change_stage(HuiKuStage stage, uint8_t action, uint8_t reason, uint32_t now)
{
    StepLog r;
    run.action = action;
    run.reason = reason;
    if (run.stage == stage) return 0;
    r.from = run.stage;
    r.to = stage;
    r.reason = reason;
    r.action = action;
    r.frame = run.new_reference ? run.good_frame : run.frame;
    r.age_ms = run.frame_seen ? now - (run.new_reference ? run.last_good_tick : run.obs_tick) :
               UINT32_MAX;
    r.dx = goal_x();
    r.dy = goal_y();
    r.bearing = run.bearing;
    r.loss_cm = lost_travel();
    r.terminal_lost_ms = run.terminal_lost_ms;
    r.scan_angle_deg = scan_degrees();
    hui_log_record(LOG_STEP, now, &r, sizeof(r));
    run.stage = stage;
    if (run.owns && !run.embedded) step = (uint8_t)stage;
    return 1;
}

static void record_start(uint8_t source, uint8_t blocked, uint32_t now)
{
    StartLog r = {
        source, blocked, run.epoch, run.zone.kind, pose_flags(now),
        HUI_OBS_MAX_MS, HUI_LOSS_MS, HUI_SETTLE_MS,
        run.zone.zx, run.zone.zy, run.zone.gx, run.zone.gy,
        field_map.robot.x, field_map.robot.y, angle_deg(field_map.robot.yaw),
        x_body, y_body, angle_deg(angle_body), imu.raw_yaw,
        0.0f, HUI_POS_TOL_CM, HUI_ANGLE_TOL_DEG, HUI_STOP_CM_S, 0.0f,
        FIELD_VISION_X_CM, FIELD_VISION_Y_CM, FIELD_VISION_YAW_DEG, HUI_FIRMWARE_VERSION
    };
    hui_log_record(LOG_START, now, &r, sizeof(r));
}

static void fix_position(const UpperFrame *zone, const FieldPose *pose, uint32_t now)
{
    float u, v, x, y, dx, dy;
    float c = cosf(pose->yaw), s = sinf(pose->yaw);
    FixLog r;

    field_map_camera_to_body(zone->x_mm * 0.1f, zone->y_mm * 0.1f, &u, &v);
    x = run.zone.zx - (u * c + v * s);
    y = run.zone.zy - (-u * s + v * c);
    dx = x - pose->x;
    dy = y - pose->y;

    if (!(x >= 0.0f && x <= 300.0f && y >= 0.0f && y <= 300.0f) ||
        (run.embedded && hypotf(dx, dy) > HUI_KEY3_MAX_FIX_CM)) {
        observe_miss(REASON_OUTLIER, now, zone->flags, 1);
        return;
    }
    if (run.obs_reason != REASON_FIX || now - run.applied_tick > HUI_OBS_MAX_MS)
        remember_loss(now);
    flush_misses(now);
    r.frame = run.frame;
    r.obs_tick = pose->tick;
    r.x_mm = scaled((float)zone->x_mm, 1.0f);
    r.y_mm = scaled((float)zone->y_mm, 1.0f);
    r.angle = scaled(zone->angle, 100.0f);
    r.yaw = scaled(angle_deg(pose->yaw), 100.0f);
    r.pred_x = scaled(pose->x, 10.0f);
    r.pred_y = scaled(pose->y, 10.0f);
    r.dx = scaled(dx, 10.0f);
    r.dy = scaled(dy, 10.0f);
    r.before_x = scaled(field_map.robot.x, 10.0f);
    r.before_y = scaled(field_map.robot.y, 10.0f);
    r.reserved = 0;
    r.flags = zone->flags;
    r.matches = 1U;
    field_map_translate(dx, dy);
    heading_log_event(now, HEADING_VISION_FIX);
    hui_log_record(LOG_FIX, now, &r, sizeof(r));
    ++run.fixes;
    run.good_frame = run.frame;
    run.last_good_tick = pose->tick;
    run.good_travel = field_map_travel_cm();
    run.good_angle = zone->angle;
    run.good_heading = pose->yaw;
    run.has_reference = 1;
    run.applied_tick = now;
    if (run.terminal_active) run.terminal_tick = now;
    run.new_reference = 1;
    run.obs_reason = REASON_FIX;
}

static void process_pending(uint32_t now)
{
    while (run.pending_count) {
        const UpperFrame *frame = &run.pending[run.pending_start];
        uint8_t reason = frame->reason;
        FieldPose pose;
        if (reason == REASON_NONE && now - frame->tick >= HUI_OBS_MAX_MS)
            reason = REASON_STALE;
        if (reason == REASON_NONE && run.has_reference && (int32_t)(frame->tick - run.last_good_tick) < 0)
            reason = REASON_OLD;
        if (reason == REASON_NONE) {
            if (pose_flags(now) != 3U) {
                reason = REASON_ALIGN;
            } else if (!field_map_pose_at(frame->tick, &pose)) {
                if ((int32_t)(frame->tick - field_map.robot.tick) > 0)
                    return; /* Wait for the next wheel sample to bracket it. */
                reason = REASON_ALIGN;
            }
        }
        run.frame = frame->frame;
        run.obs_tick = frame->tick;
        run.frame_seen = 1;
        ++run.seen;
        if (reason != REASON_NONE) observe_miss(reason, now, frame->flags, 1);
        else fix_position(frame, &pose, now);
        run.pending_start = (uint8_t)((run.pending_start + 1U) % HUI_PENDING_FRAMES);
        --run.pending_count;
    }
}

static void enqueue_upper(uint32_t now)
{
    const VisionObservation *o = &vision.upper;
    const VisionObject *zone = NULL;
    UpperFrame frame;
    unsigned i, matches = 0;

    if ((!o->updated_ms && !o->fresh) || o->age_ms == UINT32_MAX ||
        (run.input_seen && run.input_frame == o->frame_id))
        return;
    if (run.input_seen && (int32_t)(o->frame_id - run.input_frame) < 0 &&
        now - run.observed_before <= 400U)
        return;
    memset(&frame, 0, sizeof(frame));
    frame.frame = o->frame_id;
    frame.tick = o->updated_ms - o->age_ms;
    frame.flags = (o->fresh ? 8U : 0U) | (o->available ? 16U : 0U);
    if (o->status != VISION_OBS_OK && o->status != VISION_OBS_EMPTY && o->status != VISION_OBS_STALE) {
        frame.reason = REASON_INVALID;
    } else if (!o->fresh || now - frame.tick >= HUI_OBS_MAX_MS || o->status == VISION_OBS_STALE) {
        frame.reason = REASON_STALE;
    } else if (o->status == VISION_OBS_EMPTY) {
        frame.reason = REASON_EMPTY;
    } else if (!o->available || o->status != VISION_OBS_OK || o->count > VISION_MAX_OBJECTS) {
        frame.reason = REASON_INVALID;
    } else {
        for (i = 0; i < o->count; ++i) {
            if (o->objects[i].kind != run.zone.kind) continue;
            zone = &o->objects[i];
            ++matches;
        }
        if (!matches) frame.reason = REASON_OTHER_ZONE;
        else if (matches != 1) frame.reason = REASON_AMBIGUOUS;
        else {
            frame.flags |= (zone->position_present ? 1U : 0U) | (zone->angle_present ? 2U : 0U) |
                           (zone->distance_valid ? 4U : 0U);
            /* Accept numeric estimates for this test; keep the original valid bit in the log. */
            if ((frame.flags & 3U) != 3U || !(zone->angle >= -180.0f && zone->angle <= 180.0f) ||
                (!zone->x_mm && !zone->y_mm))
                frame.reason = REASON_INVALID;
            frame.x_mm = zone->x_mm;
            frame.y_mm = zone->y_mm;
            frame.angle = zone->angle;
        }
    }
    run.input_seen = 1;
    run.input_frame = frame.frame;
    run.observed_before = now;
    if (run.pending_count == HUI_PENDING_FRAMES) {
        /* The oldest sample still could not be bracketed. Preserve the next
         * radio frame and explicitly account for the unalignable observation. */
        run.pending[run.pending_start].reason = REASON_ALIGN;
        process_pending(now);
    }
    run.pending[(run.pending_start + run.pending_count) % HUI_PENDING_FRAMES] = frame;
    ++run.pending_count;
}

void hui_ku_observe_upper(void)
{
    uint32_t now;
    if (!run.owns || run.epoch != field_map.epoch || run.stage == HUI_COMPLETE ||
        run.stage == HUI_PROTECT || run.stage == HUI_FAILED) return;
    now = HAL_GetTick();
    if (run.stage == HUI_INIT && pose_flags(now) != 3U) return;
    enqueue_upper(now);
    process_pending(now);
}

static uint8_t is_settled(uint32_t now)
{
    unsigned i;
    for (i = 0; i < 4; ++i) {
        if (now - encoders[i]->last_tick > 100U ||
            fabsf((float)encoders[i]->speed) * COUNTS_TO_CM > HUI_STOP_CM_S) {
            run.settling = 0;
            return 0;
        }
    }
    if (!run.settling) {
        run.settling = 1;
        run.settling_at = now;
    }
    return now - run.settling_at >= HUI_SETTLE_MS;
}

static Plan scan_plan(uint8_t reason)
{
    Plan p = { HUI_REACQUIRE, ACTION_SEARCH, reason, 0, 0, HUI_SCAN_DEG_S };
    return p;
}

static Plan terminal_plan(uint32_t now, uint8_t visual_fresh, uint8_t in_tolerance, float yaw)
{
    Plan p = { HUI_ALIGN, ACTION_STOP, REASON_ANGLE_WAIT, 0, 0, 0 };

    if (!run.terminal_active) {
        run.terminal_active = 1;
        run.terminal_tick = now;
    }
    run.terminal_lost_ms = now - run.terminal_tick;
    if (run.terminal_lost_ms >= HUI_LOSS_MS) {
        run.settling = 0;
        run.scan_yaw = angle_imu;
        run.scan_turn = 0.0f;
        run.scan_imu_tick = imu.tick;
        return scan_plan(REASON_SCAN_TIMEOUT);
    }
    if (!run.has_reference || now - run.applied_tick >= HUI_LOSS_MS) {
        run.settling = 0;
        return p;
    }

    /* The accepted exposure fixes the field bearing; carry it over brief gaps. */
    run.bearing = angle_deg(run.good_heading + run.good_angle * DEG_RAD -
                            (yaw + (angle_imu - angle_body)));
    if (fabsf(run.bearing) > HUI_ANGLE_TOL_DEG) {
        p.action = visual_fresh ? ACTION_CAMERA : ACTION_PREDICTED;
        p.reason = REASON_TURN;
        p.turn = HUI_TERMINAL_YAW_KP * run.bearing;
        run.settling = 0;
        return p;
    }

    p.reason = REASON_AT_POINT;
    /* Publish terminal alignment on entry. Recovery from a scan can go straight
     * to confirmation when both position and heading are already in tolerance. */
    if (run.stage != HUI_ALIGN && run.stage != HUI_CONFIRM && run.stage != HUI_REACQUIRE)
        return p;

    p.stage = HUI_CONFIRM;
    if (is_settled(now) && run.stage == HUI_CONFIRM && in_tolerance &&
        visual_fresh && fabsf(run.good_angle) <= HUI_ANGLE_TOL_DEG) {
        p.stage = HUI_COMPLETE;
        p.reason = REASON_SETTLED;
    }
    return p;
}

static Plan next_plan(uint32_t now, uint8_t hazard)
{
    Plan p = { HUI_PROTECT, ACTION_STOP, REASON_NONE, 0, 0, 0 };
    float dx, dy, yaw, c, s, gain;
    uint8_t visual_fresh, use_camera, in_tolerance;

    if (run.stage == HUI_COMPLETE || run.stage == HUI_PROTECT || run.stage == HUI_FAILED) {
        p.stage = run.stage;
        p.reason = run.reason;
        return p;
    }
    if (run.terminal_active) run.terminal_lost_ms = now - run.terminal_tick;
    if (run.epoch != field_map.epoch) { p.reason = REASON_RESET; return p; }
    if (hazard) { p.reason = REASON_HAZARD; return p; }
    if (pose_flags(now) != 3U) {
        if (run.stage == HUI_INIT) {
            p.stage = HUI_INIT;
            p.reason = REASON_NO_POSE;
        } else {
            p.reason = REASON_IMU;
        }
        return p;
    }

    if (run.stage == HUI_REACQUIRE) {
        if (imu.tick - run.scan_imu_tick > IMU_TIMEOUT_MS) {
            p.reason = REASON_IMU;
            return p;
        }
        run.scan_imu_tick = imu.tick;
        /* imu.c unwraps the sensor angle. Net clockwise motion subtracts any
         * reverse movement instead of counting the same arc twice. */
        run.scan_turn = angle_imu - run.scan_yaw;
        if (!run.new_reference) {
            if (run.scan_turn < 360.0f * DEG_RAD) return scan_plan(REASON_SCAN_PROGRESS);
            p.stage = HUI_FAILED;
            p.reason = REASON_SCAN_FULL;
            return p;
        }
        /* An observation accepted this cycle wins even at a full turn. */
    }

    dx = goal_x();
    dy = goal_y();
    yaw = field_map.robot.yaw;
    visual_fresh = run.has_reference && run.obs_reason == REASON_FIX &&
                   now - run.last_good_tick < HUI_OBS_MAX_MS;
    use_camera = visual_fresh || run.new_reference;
    in_tolerance = run.embedded ? hypotf(dx, dy) <= HUI_KEY3_POS_TOL_CM :
                   (fabsf(dx) <= HUI_POS_TOL_CM && fabsf(dy) <= HUI_POS_TOL_CM);
    run.bearing = use_camera ? angle_deg(run.good_angle * DEG_RAD + run.good_heading - yaw) :
                  angle_deg(atan2f(run.zone.zx - field_map.robot.x,
                                   run.zone.zy - field_map.robot.y) - yaw);

    if (run.embedded && in_tolerance) {
        p.stage = HUI_COMPLETE;
        p.reason = REASON_AT_POINT;
        return p;
    }

    /* A new fix can put the robot outside the stopping tolerance. Resume the
     * approach then; keep alignment through odometry jitter between fixes. */
    if (run.stage != HUI_INIT &&
        (in_tolerance || (run.terminal_active && !run.new_reference)))
        return terminal_plan(now, visual_fresh, in_tolerance, yaw);

    run.settling = 0;
    run.terminal_active = 0;
    run.terminal_lost_ms = 0;
    p.stage = use_camera ? HUI_VISUAL : HUI_SEEK;
    p.reason = REASON_BEGIN;
    if (use_camera) p.reason = REASON_FIX;
    else if (run.stage == HUI_VISUAL)
        p.reason = run.obs_reason == REASON_FIX ? REASON_STALE : run.obs_reason;
    if (in_tolerance) return p;

    /* Position controls translation independently of where the camera points. */
    gain = fminf(HUI_APPROACH_KP, (run.embedded ? HUI_KEY3_RETURN_SPEED_CM_S :
                                  TASK_DEFAULT_SPEED_CM_S) / hypotf(dx, dy));
    c = cosf(yaw);
    s = sinf(yaw);
    p.action = use_camera ? ACTION_CAMERA : ACTION_PREDICTED;
    p.forward = (dx * s + dy * c) * gain;
    p.right = (dx * c - dy * s) * gain;
    p.turn = 2.5f * run.bearing;
    return p;
}

HuiKuZone hui_ku_zone(uint8_t casualty)
{
    /* 300 cm field; 60 cm interior split into two 30 cm halves.
     * The 50 cm staging distance is the existing material-zone datum. */
    if (RETURN_TEAM == VISION_RED)
        return casualty ? (Zone){165, 282, 165, 232, VISION_RED_CASUALTY_ZONE} :
                          (Zone){135, 282, 135, 232, VISION_RED_MATERIAL_ZONE};
    return casualty ? (Zone){135, 18, 135, 68, VISION_BLUE_CASUALTY_ZONE} :
                      (Zone){165, 18, 165, 68, VISION_BLUE_MATERIAL_ZONE};
}

static void begin_run(uint8_t source, uint8_t blocked, uint32_t now, uint8_t embedded, uint8_t casualty)
{
    unsigned i;

    memset(&run, 0, sizeof(run));
    run.zone = hui_ku_zone(casualty);
    run.epoch = field_map.epoch;
    run.embedded = embedded;
    run.started = run.last_good_tick = run.observed_before = now;
    run.good_travel = field_map_travel_cm();
    run.frame = vision.upper.frame_id;
    run.obs_tick = vision.upper.updated_ms - vision.upper.age_ms;
    run.frame_seen = vision.upper.fresh ||
        (vision.upper.updated_ms && vision.upper.age_ms != UINT32_MAX);
    run.wheel_tick = encoder1.last_tick;
    for (i = 0; i < 4; ++i) run.wheel_count[i] = encoder_get_count(encoders[i]);
    if (!embedded) record_start(source, blocked, now);
    if (blocked != HUI_START_OK) {
        run.rejected_start = 1;
        change_stage(HUI_PROTECT, ACTION_STOP,
                     blocked == HUI_START_KEY4_HELD ? REASON_KEY4_HELD : REASON_BUSY, now);
    } else {
        run.owns = 1;
        goto_target.valid = 0;
        change_stage(HUI_INIT, ACTION_STOP,
                     pose_flags(now) == 3U ? REASON_BEGIN : REASON_NO_POSE, now);
    }
    record_nav(now);
    record_wheels(now);
}

uint8_t hui_ku_start(uint8_t source, uint8_t blocked)
{
    uint32_t now = HAL_GetTick();
    if (!hui_log_begin(now)) return HUI_START_BUSY;
    begin_run(source,blocked,now,0,0);
    return blocked;
}

void hui_ku_start_embedded_zone(uint8_t casualty)
{
    begin_run(0,HUI_START_OK,HAL_GetTick(),1,casualty);
}

static void update_run(uint8_t hazard, HuiMotionFilter filter)
{
    uint32_t now, nav_period, wheel_period;
    uint8_t changed = 0;

    if (!hui_log_active()) return;
    now = HAL_GetTick();
    if (run.owns) {
        Plan p;
        if (run.stage != HUI_COMPLETE && run.stage != HUI_PROTECT &&
            run.stage != HUI_FAILED && run.epoch == field_map.epoch) {
            hui_ku_observe_upper();
            if (!run.pending_count && now - run.observed_before >= HUI_OBS_MAX_MS)
                observe_miss(REASON_SILENCE, now, 0U, 0);
        }
        p = next_plan(now, hazard);
        if (p.stage == HUI_PROTECT) run.settling = 0;
        /* KEY3 writes the push command in this same control cycle. */
        if (!run.embedded || p.stage != HUI_COMPLETE) {
            if (p.action == ACTION_STOP || (filter && !filter(p.stage,&p.forward,&p.right,&p.turn))) {
                if (Motor_DriveEnabled()) Motor_SetDriveEnabled(0);
            } else {
                Motor_SetDriveEnabled(1);
                body_move(p.forward, p.right, p.turn);
            }
        }
        changed = change_stage(p.stage, p.action, p.reason, now);
        task_info.reason = TASK_OK;
        if (p.reason == REASON_HAZARD) task_info.reason = TASK_HAZARD;
        else if (p.stage == HUI_PROTECT || p.reason == REASON_NO_POSE)
            task_info.reason = TASK_RETURN_POSE_WAIT;
        else if (p.stage == HUI_FAILED) task_info.reason = TASK_SEARCH_TIMEOUT;
        else if (p.stage == HUI_REACQUIRE || p.reason == REASON_ANGLE_WAIT ||
                 (p.stage == HUI_CONFIRM && (run.obs_reason != REASON_FIX ||
                                              now - run.last_good_tick >= HUI_OBS_MAX_MS)))
            task_info.reason = TASK_RETURN_X_NO_ZONE;
    }
    nav_period = run.stage == HUI_COMPLETE ? 1000U : 100U;
    wheel_period = run.stage == HUI_COMPLETE ? 1000U : 200U;
    if (changed || now - run.nav_tick >= nav_period) record_nav(now);
    run.new_reference = 0;
    if (encoder1.last_tick - run.wheel_tick >= wheel_period) record_wheels(now);
}

void hui_ku_update(uint8_t hazard)
{
    update_run(hazard,0);
}

void hui_ku_update_embedded(HuiMotionFilter filter)
{
    if (run.embedded) update_run(0,filter);
}

void hui_ku_cancel_embedded(void)
{
    if (!run.embedded) return;
    flush_misses(HAL_GetTick());
    run.embedded = run.owns = 0;
}

void hui_ku_end(uint8_t source)
{
    unsigned i;
    int16_t targets[4];
    uint32_t now;
    EndLog r;
    if (!hui_log_active()) return;
    now = HAL_GetTick();
    if (run.owns && run.stage != HUI_COMPLETE && run.stage != HUI_FAILED && run.stage != HUI_PROTECT) {
        if (run.obs_reason != REASON_FIX) remember_loss(now);
        if (run.terminal_active) run.terminal_lost_ms = now - run.terminal_tick;
    }
    flush_misses(now);
    r.source = source;
    r.stage = run.stage;
    r.reason = run.reason;
    r.outcome = run.rejected_start ? OUTCOME_REJECTED :
                run.stage == HUI_FAILED || run.stage == HUI_PROTECT ? OUTCOME_FAILED :
                run.stage == HUI_COMPLETE ? OUTCOME_COMPLETE : OUTCOME_INTERRUPTED;
    r.drive = Motor_DriveEnabled();
    r.started_tick = run.started;
    r.stopped_tick = now;
    r.encoder_tick = encoder1.last_tick;
    r.frame = run.frame;
    r.seen = run.seen;
    r.fixes = run.fixes;
    r.rejected = run.rejected;
    r.longest_loss_ms = run.longest_loss_ms;
    r.outputs_zero = !r.drive && body_motion.forward == 0.0f && body_motion.right == 0.0f &&
                     body_motion.turn == 0.0f;
    Motor_GetWheelTargets(targets);
    for (i = 0; i < 4; ++i) {
        r.speed[i] = encoders[i]->speed;
        r.outputs_zero = r.outputs_zero && targets[i] == 0;
    }
    r.x = field_map.robot.x;
    r.y = field_map.robot.y;
    r.yaw = angle_deg(field_map.robot.yaw);
    r.dx = goal_x();
    r.dy = goal_y();
    r.bearing = run.bearing;
    r.longest_loss_cm = run.longest_loss_cm;
    r.terminal_lost_ms = run.terminal_lost_ms;
    r.scan_angle_deg = scan_degrees();
    change_stage(HUI_IDLE, ACTION_STOP, REASON_KEY4, now);
    record_nav(now);
    record_wheels(now);
    hui_log_record(LOG_END, now, &r, sizeof(r));
    hui_log_end();
    run.owns = 0;
}

uint8_t hui_ku_controls(void) { return run.owns && !run.embedded; }
HuiKuStage hui_ku_stage(void) { return run.stage; }
float hui_ku_bearing_deg(void) { return run.bearing; }
