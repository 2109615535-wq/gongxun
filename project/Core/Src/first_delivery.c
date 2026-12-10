#include "first_delivery.h"
#include "decode_move.h"
#include "faraway.h"
#include "field_map.h"
#include "hui_ku.h"
#include "imu.h"
#include "key.h"
#include "motor.h"
#include "servo.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define FD_RAD (3.14159265358979323846f/180.0f)
#define FD_VOTES 3U
#define FD_LOWER_AGE_MS 400U
#define FD_WAIT 3000U
#define FD_UPPER_LOST_MS 1000U
#define FD_TARGET_LOST_MS 500U
#define FD_RECOVERY_RECHECK_MS 500U
#define FD_ROUTE_RECHECK_MS 400U
#define FD_OMIT 12U
#define FD_TARGET_MATCH_CM 14.0f
#define FD_APPROACH_MATCH_CM 25.0f
#define FD_APPROACH_WAIT_MS 500U
#define FD_APPROACH_YAW_KP 2.5f
#define FD_PICKUP_FORWARD_CM 1.0f
#define FD_PICKUP_ADVANCE_CM 35.0f
#define FD_GRIP_WAIT_MS 300U
#define FD_GRIP_BACK_CM 5.0f
#define FD_BLACK_CARRY_ADVANCE_CM 10.0f
#define FD_BLACK_CARRY_ADVANCE_SPEED_CM_S 25.0f
#define FD_GRIP_EMPTY_VOTES 2U
#define FD_EMPTY_CLAW_DEG 50
#define FD_LOADED_CLAW_DEG SERVO_GREEN_ORANGE_GRIP_DEG
#define FD_RETREAT_SPEED_CM_S 50.0f
#define FD_PILE_ARRIVAL_CM 2.0f
#define FD_START_PILE_MIN_BLOCKS 3U
#define FD_START_PILE_CENTER_RADIUS_CM 60.0f
#define FD_START_PILE_NEIGHBOR_CM 22.0f
#define FD_START_PILE_MATCH_CM 12.0f
#define FD_START_AIM_MIN_CM 30.0f
#define FD_START_SPIN_DEG_S 180.0f
#define FD_START_REVERSE_CM 20.0f
#define FD_HOME_FINAL_CM 15.0f
#define FD_HOME_FINAL_SPEED_CM_S 30.0f
#define FD_HOME_SLOWDOWN_GAIN 5.0f /* cm/s per cm beyond the final approach. */
#define FD_INSERT_SPEED_CM_S 30.0f
#define FD_INSERT_ESTIMATE_CM 40.0f
#define FD_INSERT_MAP_CM 30.0f
#define FD_INSERT_HEADING_KP 1.0f /* Wheel speed correction in cm/s per degree. */
#define FD_INSERT_PITCH_DEG (-4.0f)
#define FD_WEIGHTED_INSERT_TIMEOUT_MS 2500U
/* Prototype clearances in cm. Survey the open guide, load and coast before
 * qualifying these envelopes on the field. Origin is the four-wheel centre. */
#define FD_HALF_WIDTH 13.0f
#define FD_NOSE 19.0f
#define FD_LOAD_NOSE 24.0f
#define FD_REAR 16.0f
#define FD_PAD 1.0f
#define FD_PATH_HALF_CM 5.0f
#define FD_BLUE_PATH_HALF_CM 1.0f
#define FD_PAIR_DISTANCE_CM 10.0f
#define FD_PAIR_DEPTH_CM 4.0f
#define FD_PAIR_REASSOCIATE_CM 5.0f
#define FD_DETOUR_OFFSET_CM 12.0f
#define FD_BYPASS_OFFSET_CM 16.0f
#define FD_BRAKE 4.0f
#define FD_BAY_HALF_WIDTH 33.0f
#define FD_BAY_DEPTH 36.0f
#define FD_ROUND_MS 180000U
#define FD_SCAN_MS 8500U
#define FD_WEIGHTED_SCAN_DEG_S 90.0f
#define FD_RESELECT_RATIO 1.20f
#define FD_MAX_TARGET_SWITCHES 3U
#define FD_PICKUP_LOCK_CM 25.0f
#define FD_ENDGAME_S 30.0f
#define FD_DOCK_ESTIMATE_S 3.0f
#define FD_EXIT_CM 35.0f
#define FD_EXIT_REVERSE_CM 15.0f
#define FD_RECOVERY_CM 15.0f
#define FD_MOUTH_MAX_LEGS 2U
#define FD_MOUTH_STOP_CM_S 2.0f
#define FD_SWING_ANGLE_DEG 135.0f
#define FD_SWING_SPEED_DEG_S 270.0f
#define FD_SWING_TOL_DEG 2.0f
#define FD_SWING_FIND_MS 1000U
#define FD_CLEAR_ESTIMATE_S 1.3f
#define FD_SEARCH_CELLS 25U

enum {
    FD_BEGIN, FD_PICK_ROUTE, FD_VISIBLE_OBJECT, FD_VERIFY_LOAD, FD_LOAD_CONFIRMED,
    FD_OLD_EMPTY, FD_NO_ROUTE, FD_UPPER_WAIT, FD_LOWER_WAIT, FD_BLUE_PATH,
    FD_BLUE_MOUTH, FD_UNCERTAIN_LOAD, FD_POSITION_LOST=13,
    FD_KEY4_STOP=22, FD_TIMEOUT, FD_DOCK_FAILED, FD_NO_TARGET=26,
    FD_INSERT_FORWARD, FD_RESELECT=30, FD_KEEP_ROUTE, FD_NO_TIME=36,
    FD_RELEASE_REVERSE, FD_EXIT_TURN, FD_START_NEXT, FD_SEQUENCE_DONE,
    FD_RECOVER_REVERSE, FD_RECOVER_LOOK, FD_RECOVER_RESUME, FD_RECOVER_EMPTY,
    FD_NEXT_WEIGHTED_TRIP, FD_SCAN_NO_TARGET, FD_GRIP_CLOSING,
    FD_MOUTH_AVOID, FD_MOUTH_RECHECK, FD_MOUTH_RESELECT,
    /* Keep reason IDs stable for exported logs. */
    FD_PICKUP_REVERSE=54, FD_PICKUP_REACQUIRE,
    FD_GRIP_RECHECK=62, FD_GRIP_RECHECK_EMPTY,
    FD_MOUTH_WRONG_COLOR, FD_MOUTH_MULTIPLE, FD_CLEAR_MOUTH_BACK,
    FD_CLEAR_MOUTH_WAIT, FD_CLEAR_MOUTH_DONE,
    FD_BLOCK_VERIFY=112, FD_BLOCK_SEND, FD_BLOCK_BYPASS,
    FD_SWING_OUT=116, FD_SWING_BACK, FD_BLOCK_OTHER=119, FD_SWING_SHORT_BACK, FD_SEARCH_MOVE, FD_SEARCH_SCAN,
    FD_CLEAR_SWING_SETTLE, FD_CLEAR_SWING_VERIFY, FD_CLEAR_SWING_STUCK, FD_CLEAR_SWING_DONE, FD_CLEAR_SWING_FAILED,
    FD_ORANGE_RECHECK_BACK, FD_ORANGE_RECHECK_STOP, FD_ORANGE_RECHECK_OK,
    FD_ORANGE_RECHECK_EMPTY, FD_ORANGE_RECHECK_TIMEOUT, FD_ROUTE_RECHECK,
    FD_GRIP_BACK, FD_GRIP_BACK_SETTLE, FD_ROUTE_RECHECK_TIMEOUT,
    FD_ORANGE_ADVANCE, FD_ORANGE_ADVANCE_LOOK,
    FD_BLACK_ADVANCE, FD_BLACK_GRIP_BACK, FD_BLACK_GRIP_SETTLE, FD_BLACK_GRIP_LOOK, FD_BLACK_GRIP_RETRY,
    FD_ENTRY_FAILED, FD_BLACK_ADVANCE_8CM, FD_GRIP_RECHECK_FAILED, FD_MOUTH_ADOPT,
    FD_INSERT_OPEN_PUSH, FD_INSERT_PITCH_REACHED, FD_EXIT_TURN_INWARD,
    FD_PILE_APPROACH, FD_PILE_TURN, FD_PILE_LOOK, FD_PILE_FAILED,
    FD_ADVANCE_FORWARD, FD_ADVANCE_WRONG_CARGO, FD_ADVANCE_NO_CARGO, FD_BLUE_SWING_OPEN,
    FD_SWING_MOUTH_BACK, FD_SWING_MOUTH_BLOCKED, FD_INSERT_TIMEOUT,
    FD_START_TO_CENTER, FD_START_AT_CENTER, FD_START_SPUN, FD_START_DONE,
    FD_START_CLEARANCE=167, FD_TARGET_RECHECK_MISSED,
    FD_START_PILE_LOCKED, FD_START_AT_PILE,
    FD_SWING_FIND_CHECK, FD_SWING_FIND_TURN, FD_SWING_FIND_LOOK, FD_SWING_TARGET_FOUND, FD_SWING_TARGET_MISSED,
    FD_SWING_PICK_VISIBLE, FD_BLACK_CARRY_ADVANCE=178
};
enum { FD_RUNNING, FD_SUCCESS, FD_PROTECTED, FD_INTERRUPTED=4 };
enum { FD_NO_PATH, FD_DIRECT, FD_LEFT, FD_RIGHT, FD_SWITCH };
enum { FD_NEXT_NONE, FD_NEXT_OBJECT, FD_NEXT_POINT, FD_NEXT_BAY, FD_NEXT_INSERT };
enum { FD_PICKUP_PLAN, FD_PICKUP_PARTNER, FD_PICKUP_LOADED, FD_PICKUP_BLOCKED, FD_PICKUP_OPEN, FD_PICKUP_OPTION };
enum { FD_RECOVERY_IDLE, FD_RECOVERY_BACK, FD_RECOVERY_RECHECK, FD_RECOVERY_FIND,
       FD_RECOVERY_OPEN, FD_RECOVERY_SETTLE, FD_RECOVERY_ADVANCE, FD_RECOVERY_ADVANCE_BACK,
       FD_RECOVERY_DROP_FIND };
enum { FD_MOUTH_IDLE, FD_MOUTH_SIDESTEP, FD_MOUTH_CHECK };
enum { FD_MOUTH_ENTER, FD_MOUTH_LEG_START, FD_MOUTH_LEG_STOP, FD_MOUTH_REVIEW, FD_MOUTH_INTERRUPTED };
enum { FD_E_LOWER=1, FD_E_UPPER=2, FD_E_BOX_CENTRES=4, FD_E_BLUE_XY=512 };
/* Pack upper-camera diagnostics into unused version-4 evidence bits. */
enum { FD_E_UPPER_STATUS=1U<<10, FD_E_UPPER_STATE_SHIFT=11, FD_E_UPPER_COUNT_SHIFT=17 };
enum { FD_LOWER_NO_VOTE, FD_LOWER_MATCH, FD_LOWER_EMPTY, FD_LOWER_ORANGE_OUTSIDE };
enum { FD_LOWER_IN_ROI=16, FD_LOWER_IN_ZONE=32, FD_LOWER_HAS_XY=64, FD_LOWER_RANGE_VALID=128 };

typedef struct { float x,y; } FdPoint;
typedef struct { FdPoint p; VisionKind kind; uint32_t frame; uint8_t upper_slot; } FdObstacle;
/* Keep slot 2 and the D index stable for recorded telemetry. */
enum { FD_SEND, FD_BYPASS, FD_UNUSED_C, FD_OTHER, FD_OPTION_COUNT, FD_NO_OPTION=FD_OPTION_COUNT };
/* Keep exported rejection bit numbers stable for older logs. */
enum {
    FD_REJ_KIND=1U<<0, FD_REJ_OUT=1U<<2, FD_REJ_HOME=1U<<3,
    FD_REJ_TIME=1U<<4, FD_REJ_VIA=1U<<5,
    FD_REJ_TRIED=1U<<8, FD_REJ_NO_OTHER=1U<<9, FD_REJ_EDGE=1U<<10, FD_REJ_BAY=1U<<11,
    FD_REJ_BLUE=1U<<13, FD_REJ_OBJECT=1U<<14
};
typedef struct { FdPoint waypoint; float length; uint8_t mode; uint16_t rejected; } FdRoute;
typedef struct { FdPoint world; const VisionObject *object; float range; uint32_t track; } FdTarget;
static const FdTarget no_target={{0,0},NULL,FLT_MAX,0};
typedef struct { FdPoint point; uint32_t track; } FdPickupTarget;
typedef struct {
    FdPickupTarget target;
    float separation,depth;
    uint8_t kind,visible,missing_frames;
} FdPartner;
static const FdPartner no_partner;
typedef struct {
    const VisionObject *item;
    FdPoint point;
} FdPickupLeg;
typedef struct {
    FdPickupTarget target;
    FdPoint car,blocker;
    uint8_t kind,block_kind,clear_frames,tried_entry;
} FdDeferredRoute;
typedef struct { FdPoint next,goal; uint8_t stage,kind; } FdPlan;
typedef struct { VisionKind kind; uint16_t kinds; uint8_t count; } FdMouth;
typedef struct { int16_t x_cm,y_cm; uint8_t flags; } FdLowerObject;
typedef struct {
    uint32_t observed_ms,frame;
    uint16_t roi_kinds;
    uint8_t kind,count,roi_count;
    FdLowerObject objects[VISION_MAX_OBJECTS];
} FdLowerSample;
typedef struct {
    FdPoint point;
    float seconds, probability, weight, outbound_cm, return_cm;
    uint32_t frame;
    uint32_t track;
    FdPartner partner;
    uint8_t kind, zone, origin, route, return_route, value, blockers;
    uint16_t rejected;
} FdChoice;
static const FdChoice no_choice;

static FdChoice fd_rejected(uint16_t reason)
{
    FdChoice c=no_choice;
    c.rejected=reason;
    return c;
}
typedef struct {
    uint32_t from,stage,reason,outcome,source,stop_source,team,substage,route,cargo,evidence;
    uint32_t upper_frame,lower_frame,upper_age_ms,lower_age_ms,dock_age_ms,origin,release_state,dock_frame;
    float x,y,yaw,green_x,green_y,blue_right,blue_forward,dock_error,vision_bearing;
    uint8_t trip_low,target_kind,zone_kind,released_low;
    uint8_t record_version,trip_high,released_high,reserved;
} FdLog;

static struct {
    uint8_t owns,stage,reason,outcome,source,stop_source,route,loaded,origin,release_state;
    uint8_t blocked_blue,upper_seen,lower_seen,upper_ready,lower_ready;
    uint8_t lower_resume_seen;
    uint8_t phase_changed,motion_written;
    uint8_t new_upper,lower_count,lower_clear,old_empty;
    FdLowerSample lower_samples[FD_VOTES];
    uint8_t chase_forward,failed_pickup_count,approach_aimed;
    uint16_t trip,released_count,held_kinds;
    uint8_t pickup_locked,seen_alternative,grip_pending,grip_after_clear;
    uint8_t blocked_route_frames;
    uint8_t target_switches,target_switch_started,target_route_failed;
    uint32_t previous_upper_frame,alternative_frame,blocked_route_frame;
    uint8_t mouth_phase,mouth_reselect;
    uint8_t recovery;
    struct {
        uint32_t opened_at,stop_frame,stop_encoder_tick;
        FdPoint exit_origin;
        float exit_yaw;
        uint16_t segment;
        uint8_t cause,resume_stage;
    } mouth_reverse;
    uint8_t omitted_kind[FD_OMIT];
    FdDeferredRoute deferred_routes[FIELD_TRACK_CAPACITY];
    uint8_t deferred_route_count;
    VisionKind target_kind;
    FdChoice alternative;
    struct {
        FdObstacle block;
        FdPoint goal, via, entry;
        FdChoice replacement;
        VisionKind goal_kind;
        uint8_t action, tried, defer, left, right, blue_swing_resume;
        int8_t direction;
        float yaw;
        uint32_t phase_tick, review_lower_frame;
    } encounter;
    struct { FdPoint next, last; uint32_t visited; uint8_t moving; } search;
    struct { FdPoint point; float yaw; uint32_t since; uint8_t tried; } pile;
    struct { FdPoint pile; float spin_yaw; uint8_t seen,locked; } startup;
    uint8_t omitted_count,block_found,recorded_substage,recorded_route,waiting,dock_active,filter_blocked,via_mode;
    uint8_t recorded_upper_state;
    VisionKind block_kind;
    FdPlan plan, sent_plan;
    uint32_t plan_tick;
    uint32_t started,entered,epoch,now,upper_frame,lower_frame,wait_since,dock_age,dock_frame;
    uint32_t lower_resumed_at;
    uint32_t approach_aim_at,recheck_since,grip_started,mouth_checked_after,route_recheck_since;
    uint32_t insert_imu_frame;
    uint8_t orange_recheck, orange_outside_frames;
    FdPartner partner;
    FdPoint detour_entry,detour_end;
    uint8_t detour_tried,grip_count;
    uint32_t evidence;
    uint32_t logged_target_track;
    uint8_t logged_target_kind,logged_pickup_locked;
    FdPoint goal,selected,approach,blocked,insert_origin,retreat_origin,via,via_goal;
    FdPoint chase_from,mouth_waypoint;
    FdPickupTarget target_lock,failed_pickups[FD_OMIT];
    float chase_progress;
    FdPoint omitted[FD_OMIT];
    FieldPose exposure;
    float dock_error,vision_bearing,insert_yaw,insert_imu_yaw,retreat_yaw,search_yaw;
    VisionKind zone_kind;
} mission;

static uint8_t fd_startup_stage(uint8_t stage)
{
    return stage>=FD_START_CENTER && stage<=FD_START_REVERSE;
}

static uint8_t fd_public_stage(uint8_t stage)
{
    if (stage==FD_ADVANCE_RESELECT) return 201U;
    if (stage==FD_RECOVER || stage==FD_SWING || stage==FD_PILE_CLEAR || fd_startup_stage(stage))
        return stage;
    return stage>=FD_SELECT ? (uint8_t)(stage-FD_SELECT+201U) : stage;
}

static void fd_log_lower(void);
static void fd_log_mouth_reverse(uint8_t event,const FdMouth *mouth);
static uint8_t fd_field_object(FdPoint p);
static uint8_t fd_pick_blocked_target(void);
static uint8_t fd_route_blockage_confirmed(void);
static void fd_log_pickup(uint8_t event,FdChoice choice,uint8_t count);
static FdPickupLeg fd_live_partner(const VisionObject *primary);
static uint8_t fd_omitted(VisionKind kind,FdPoint p);
static uint8_t fd_route_deferred(VisionKind kind,FdPoint point,uint32_t track);
static void fd_run_other(void);
static void fd_choose_block(FdObstacle block,FdMouth mouth,uint8_t known,const VisionObject *target);
static uint8_t fd_execute_bypass(const VisionObject *target);
static void fd_recover_wrong_mouth(void);
static void fd_begin_swing(void);
static void fd_run_swing(void);
static uint8_t fd_begin_swing_find(uint8_t resume,uint32_t cleared_after);
static uint8_t fd_collect_after_clear(FdMouth mouth);
static void fd_retreat(void);
static uint8_t fd_try_pile_clear(FdPoint point,VisionKind kind);

static void fd_choose_zone(VisionKind kind)
{
    HuiKuZone zone=hui_ku_zone(kind==VISION_ORANGE);
    mission.goal=(FdPoint){zone.gx,zone.gy};
    mission.zone_kind=zone.kind;
}

static float fd_dist(FdPoint a,FdPoint b) { return hypotf(a.x-b.x,a.y-b.y); }
static FdPoint fd_midpoint(FdPoint a,FdPoint b)
{
    return (FdPoint){(a.x+b.x)*.5f,(a.y+b.y)*.5f};
}

static uint8_t fd_pair_geometry(FdPoint a,FdPoint b,FdPoint entry,float *separation,float *depth)
{
    const FdPoint center=fd_midpoint(a,b);
    const float dx=b.x-a.x,dy=b.y-a.y;
    const float yaw=fd_dist(entry,center)>.01f?
        atan2f(center.x-entry.x,center.y-entry.y):field_map.robot.yaw;
    *separation=hypotf(dx,dy);
    *depth=dx*sinf(yaw)+dy*cosf(yaw);
    return *separation<=FD_PAIR_DISTANCE_CM+.0001f && fabsf(*depth)<=FD_PAIR_DEPTH_CM+.0001f;
}
static FdPoint fd_car(void) { return (FdPoint){field_map.robot.x,field_map.robot.y}; }
static float fd_wrap(float a) { return atan2f(sinf(a),cosf(a)); }

static FdPoint fd_at(FdPoint origin,float yaw,float right,float forward)
{
    float c=cosf(yaw),s=sinf(yaw);
    return (FdPoint){origin.x+right*c+forward*s,origin.y-right*s+forward*c};
}

static FdPoint fd_body(FdPoint p,FdPoint origin,float yaw)
{
    return fd_at((FdPoint){0,0},-yaw,p.x-origin.x,p.y-origin.y);
}

static uint32_t fd_age(const VisionObservation *o,uint32_t now)
{
    return o->age_ms==UINT32_MAX?UINT32_MAX:now-(o->updated_ms-o->age_ms);
}

static uint8_t fd_fresh(const VisionObservation *o,uint32_t now,uint32_t limit)
{
    return vision.connected && o->fresh && o->available && fd_age(o,now)<=limit &&
           o->count<=VISION_MAX_OBJECTS && (o->status==VISION_OBS_OK || o->status==VISION_OBS_EMPTY);
}

static uint8_t fd_lower_paused(void)
{
    return mission.stage==FD_INSERT || mission.stage==FD_RETREAT;
}

static uint8_t fd_lower_fresh(uint32_t now)
{
    const VisionObservation *o=&vision.lower;
    return !fd_lower_paused() && fd_fresh(o,now,FD_LOWER_AGE_MS) &&
           (!mission.lower_resume_seen || (int32_t)(o->updated_ms-o->age_ms-mission.lower_resumed_at)>0);
}

static void fd_stop(void)
{
    mission.motion_written=1;
    mission.chase_forward=0;
    if (Motor_DriveEnabled()) Motor_SetDriveEnabled(0);
}

static void fd_drive(float forward,float right,float turn)
{
    mission.motion_written=1;
    Motor_SetDriveEnabled(1);
    body_move(forward,right,turn);
}

static void fd_insert_drive(void)
{
    float correction=FD_INSERT_HEADING_KP*fd_wrap(mission.insert_imu_yaw-angle_imu)/FD_RAD;
    const float speed=FD_INSERT_SPEED_CM_S;
    Motor_SetDriveEnabled(1);
    mission.motion_written=1;
    Motor_SetWheelSpeedCmS(speed-correction,speed+correction,
                          speed+correction,speed-correction);
}

static void fd_plan(uint8_t kind,FdPoint next,FdPoint goal)
{
    mission.plan=(FdPlan){next,goal,fd_public_stage(mission.stage),kind};
}

static void fd_send_plan(void)
{
    const FdPlan *p=&mission.plan,*last=&mission.sent_plan;
    uint16_t coords[4];
    uint8_t data[10];
    unsigned i;
    if (!hui_log_active() || mission.now-mission.plan_tick<250U) return;
    if (p->kind==last->kind &&
        (!p->kind || (p->stage==last->stage && fd_dist(p->next,last->next)<5 &&
                      fd_dist(p->goal,last->goal)<5))) return;
    data[0]=p->kind?p->stage:fd_public_stage(mission.stage); data[1]=p->kind;
    coords[0]=(uint16_t)lroundf(p->next.x); coords[1]=(uint16_t)lroundf(p->next.y);
    coords[2]=(uint16_t)lroundf(p->goal.x); coords[3]=(uint16_t)lroundf(p->goal.y);
    for (i=0;i<4;++i) {
        data[2+2*i]=(uint8_t)coords[i]; data[3+2*i]=(uint8_t)(coords[i]>>8);
    }
    hui_log_record(FIRST_LOG_PLAN,mission.now,data,sizeof(data));
    mission.sent_plan=*p; mission.plan_tick=mission.now;
}

static uint8_t fd_upper_state(void)
{
    return (uint8_t)((vision.upper.status&7U) | (vision.upper.available?8U:0U) |
                     (vision.upper.fresh?16U:0U) | (vision.connected?32U:0U));
}

static void fd_record(uint8_t kind,uint8_t from)
{
    const uint8_t has_blue=mission.block_found && mission.block_kind==VISION_BLUE;
    const uint8_t upper_state=fd_upper_state();
    FdPoint blue=fd_body(mission.blocked,fd_car(),field_map.robot.yaw);
    FdLog row = {
        from,fd_public_stage(mission.stage),mission.reason,mission.outcome,mission.source,mission.stop_source,
        RETURN_TEAM,mission.dock_active?hui_ku_stage():0U,mission.route,
        mission.loaded?mission.target_kind:VISION_NONE,mission.evidence,
        vision.upper.frame_id,vision.lower.frame_id,fd_age(&vision.upper,mission.now),
        fd_age(&vision.lower,mission.now),
        mission.dock_age,mission.origin,mission.release_state,mission.dock_frame,
        field_map.robot.x,field_map.robot.y,fd_wrap(field_map.robot.yaw)/FD_RAD,
        mission.selected.x,mission.selected.y,
        has_blue?blue.x:0,has_blue?blue.y:0,mission.dock_error,mission.vision_bearing,
        (uint8_t)mission.trip,mission.target_kind,mission.zone_kind,(uint8_t)mission.released_count,
        4,(uint8_t)(mission.trip>>8),(uint8_t)(mission.released_count>>8),0
    };
    if (has_blue) row.evidence|=FD_E_BLUE_XY;
    if (mission.block_found) {
        row.blue_right=blue.x; row.blue_forward=blue.y;
        row.evidence|=(uint32_t)mission.block_kind<<25;
    }
    row.evidence|=FD_E_UPPER_STATUS | ((uint32_t)upper_state<<FD_E_UPPER_STATE_SHIFT) |
                  ((uint32_t)vision.upper.count<<FD_E_UPPER_COUNT_SHIFT);
    if (mission.reason==FD_UNCERTAIN_LOAD || mission.reason==FD_LOWER_WAIT ||
        mission.reason==FD_BLUE_MOUTH || mission.reason==FD_GRIP_CLOSING ||
        mission.reason==FD_BLOCK_VERIFY ||
        mission.reason==FD_MOUTH_AVOID || mission.reason==FD_MOUTH_RECHECK ||
        mission.reason==FD_MOUTH_RESELECT || mission.reason==FD_PICKUP_REVERSE ||
        mission.reason==FD_RECOVER_REVERSE || mission.reason==FD_RECOVER_LOOK ||
        mission.reason==FD_RECOVER_EMPTY || mission.reason==FD_RECOVER_RESUME ||
        mission.reason==FD_GRIP_RECHECK || mission.reason==FD_GRIP_RECHECK_EMPTY ||
        (mission.reason>=FD_ORANGE_RECHECK_BACK && mission.reason<=FD_ORANGE_RECHECK_TIMEOUT) ||
         mission.reason==FD_CLEAR_SWING_STUCK || mission.reason==FD_CLEAR_SWING_DONE ||
          mission.reason==FD_ORANGE_ADVANCE_LOOK || mission.reason==FD_ADVANCE_WRONG_CARGO) fd_log_lower();
    hui_log_record(kind,mission.now,&row,sizeof(row));
    mission.recorded_substage=(uint8_t)row.substage;
    mission.recorded_route=mission.route;
    mission.recorded_upper_state=upper_state;
}

static void fd_state(uint8_t stage,uint8_t reason)
{
    uint8_t old=mission.stage,previous=mission.reason;
    if (stage!=old) {
        if (stage==FD_SEARCH) {
            mission.target_switches=mission.target_switch_started=0;
            mission.target_route_failed=0;
        }
        mission.phase_changed=1; mission.motion_written=0;
        mission.chase_forward=0;
        mission.entered=mission.now; mission.waiting=0;
        mission.via_mode=0; mission.approach_aimed=0; mission.mouth_phase=FD_MOUTH_IDLE;
        mission.recovery=FD_RECOVERY_IDLE;
        mission.mouth_reverse.cause=0;
        mission.orange_recheck=0;
        if (stage!=FD_SWING) mission.encounter.blue_swing_resume=0;
    }
    mission.stage=stage;
    step=fd_public_stage(stage);
    mission.reason=reason;
    if ((stage==FD_APPROACH || stage==FD_CHASE) && reason==FD_ROUTE_RECHECK &&
        (stage!=old || previous!=reason))
        mission.route_recheck_since=mission.now;
    if (old!=stage || previous!=reason || mission.recorded_route!=mission.route ||
        (reason==FD_UPPER_WAIT && mission.recorded_upper_state!=fd_upper_state()) ||
        (mission.dock_active && mission.recorded_substage!=hui_ku_stage()))
        fd_record(FIRST_LOG_CHANGE,fd_public_stage(old));
}

static void fd_end(uint8_t outcome,uint8_t reason)
{
    fd_stop();
    mission.outcome=outcome;
    mission.reason=reason;
    if (mission.stage==FD_RECOVER && mission.mouth_reverse.cause)
        fd_log_mouth_reverse(FD_MOUTH_INTERRUPTED,NULL);
    faraway_replay_stop(mission.now);
    fd_record(FIRST_LOG_END,fd_public_stage(mission.stage));
    hui_ku_cancel_embedded();
    hui_log_end();
    mission.dock_active=0;
    task_info.reason=outcome==FD_SUCCESS?TASK_OK:TASK_STOPPED;
}

static void fd_wait(uint8_t reason)
{
    fd_stop();
    if (!mission.waiting) { mission.waiting=1; mission.wait_since=mission.now; }
    fd_state(mission.stage,reason);
    if (mission.now-mission.wait_since>=FD_WAIT) {
        if (reason==FD_BLUE_PATH && mission.stage==FD_CHASE && mission.block_found &&
            fd_try_pile_clear(mission.blocked,mission.block_kind)) return;
        fd_end(FD_PROTECTED,reason);
    }
}

static uint8_t fd_world(const VisionObject *v,FdPoint *world)
{
    float right,forward;
    if (!v->position_present) return 0;
    field_map_camera_to_body(v->x_mm*.1f,v->y_mm*.1f,&right,&forward);
    *world=fd_at((FdPoint){mission.exposure.x,mission.exposure.y},mission.exposure.yaw,right,forward);
    return 1;
}

static uint8_t fd_pickup_world(const VisionObject *v,FdPoint *world)
{
    return field_map_material_in_range(v) && fd_world(v,world);
}

/* The inner sector excludes clipped edges and objects that may occlude the ray. */
static uint8_t fd_seen_clear(FdPoint point,VisionKind kind)
{
    FdPoint pose={mission.exposure.x,mission.exposure.y},body;
    float right,forward,bearing,range;
    unsigned i;
    if (!mission.upper_ready) return 0;
    field_map_camera_to_body(0,0,&right,&forward);
    body=fd_body(point,pose,mission.exposure.yaw);
    range=hypotf(body.x-right,body.y-forward);
    bearing=atan2f(body.x-right,body.y-forward)/FD_RAD;
    if (range<24 || range>135 || fabsf(bearing)>35) return 0;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        if (v->kind>=VISION_RED_CASUALTY_ZONE && v->kind<=VISION_BLUE_MATERIAL_ZONE) continue;
        if (!fd_world(v,&p)) {
            if (v->kind==VISION_BLUE) continue;
            if (!v->angle_present || fabsf(v->angle-bearing)<12) return 0;
        } else {
            FdPoint local=fd_body(p,pose,mission.exposure.yaw);
            if ((v->kind==kind && fd_dist(p,point)<15) ||
                (hypotf(local.x-right,local.y-forward)<range+8 &&
                 fabsf(atan2f(local.x-right,local.y-forward)/FD_RAD-bearing)<9)) return 0;
        }
    }
    return 1;
}

static void fd_upper(void)
{
    const VisionObservation *o=&vision.upper;
    mission.upper_ready=fd_fresh(o,mission.now,400) &&
        field_map_pose_at(o->updated_ms-o->age_ms,&mission.exposure);
    mission.new_upper=mission.upper_ready && (!mission.upper_seen || mission.upper_frame!=o->frame_id);
    if (mission.new_upper) {
        mission.previous_upper_frame=mission.upper_frame;
        mission.upper_seen=1;
        mission.upper_frame=o->frame_id;
    }
}

static FdMouth fd_mouth(const VisionObservation *o)
{
    FdMouth mouth={VISION_NONE,0,0};
    unsigned i;
    for (i=0;i<o->count;++i) {
        const VisionObject *v=&o->objects[i];
        VisionKind kind;
        if (!v->in_roi || (v->kind>=VISION_RED_CASUALTY_ZONE && v->kind<=VISION_BLUE_MATERIAL_ZONE)) continue;
        kind=v->kind>=VISION_GREEN && v->kind<=VISION_BLUE?v->kind:VISION_UNKNOWN;
        ++mouth.count;
        mouth.kinds|=(uint16_t)(1U<<kind);
        if (kind==VISION_BLUE) mouth.kind=VISION_BLUE;
        else if (mouth.kind!=VISION_BLUE) mouth.kind=mouth.count==1?kind:VISION_UNKNOWN;
    }
    return mouth;
}

/* Check whether cargo belongs to the current pursuit or confirmed load. */
static uint8_t fd_cargo_matches(uint8_t count,uint16_t kinds)
{
    const VisionKind target=mission.target_kind;
    const uint16_t material=(1U<<VISION_GREEN)|(1U<<VISION_BLACK);
    if (target<VISION_GREEN || target>VISION_ORANGE) return 0;
    if (mission.trip==1) return target==VISION_GREEN && count==1 && kinds==(1U<<target);
    if (target==VISION_ORANGE) return count>0 && kinds==(1U<<VISION_ORANGE);
    if (kinds&~material) return 0;
    if (kinds&(1U<<target)) return count<=3;
    return !mission.loaded && mission.partner.kind && count==1 && kinds==(1U<<mission.partner.kind);
}

static uint8_t fd_legal_mouth_cargo(uint8_t count,uint16_t kinds)
{
    const uint16_t material=(1U<<VISION_GREEN)|(1U<<VISION_BLACK);
    const uint16_t orange=1U<<VISION_ORANGE;
    if (mission.trip==1 && !mission.release_state)
        return count==1 && kinds==(1U<<VISION_GREEN);
    return count && (kinds==orange || (!(kinds&~material) && count<=3));
}

static void fd_save_lower(FdLowerSample *sample,const VisionObservation *o,FdMouth mouth)
{
    unsigned i;
    sample->observed_ms=o->updated_ms-o->age_ms;
    sample->frame=o->frame_id;
    sample->kind=(uint8_t)mouth.kind;
    sample->count=o->count;
    sample->roi_count=mouth.count;
    sample->roi_kinds=mouth.kinds;
    for (i=0;i<sample->count;++i) {
        const VisionObject *v=&o->objects[i];
        FdLowerObject *object=&sample->objects[i];
        object->x_cm=v->position_present?(int16_t)(v->x_mm/10):0;
        object->y_cm=v->position_present?(int16_t)(v->y_mm/10):0;
        object->flags=(uint8_t)v->kind |
                      (v->in_roi?FD_LOWER_IN_ROI:0) |
                      (v->in_safety_zone?FD_LOWER_IN_ZONE:0) |
                      (v->position_present?FD_LOWER_HAS_XY:0) |
                      (v->distance_valid?FD_LOWER_RANGE_VALID:0);
    }
}

static uint8_t fd_lower_sample_eligible(const FdLowerSample *sample,uint32_t now)
{
    return now-sample->observed_ms<=FD_LOWER_AGE_MS &&
           ((!mission.grip_pending && !mission.orange_recheck && mission.recovery!=FD_RECOVERY_RECHECK) ||
            (int32_t)(sample->observed_ms-mission.recheck_since)>0);
}

static uint8_t fd_lower_vote(const FdLowerSample *sample,uint32_t now)
{
    if (!fd_lower_sample_eligible(sample,now)) return FD_LOWER_NO_VOTE;
    if (sample->kind==VISION_NONE) {
        unsigned i;
        if (mission.stage==FD_ALIGN && (int32_t)(sample->observed_ms-mission.entered)<=0)
            return FD_LOWER_NO_VOTE;
        if (mission.target_kind==VISION_ORANGE && (mission.grip_pending || mission.orange_recheck)) {
            for (i=0;i<sample->count;++i)
                if ((sample->objects[i].flags&15U)==VISION_ORANGE) return FD_LOWER_ORANGE_OUTSIDE;
        }
        return FD_LOWER_EMPTY;
    }
    const uint8_t matches=mission.grip_pending || mission.orange_recheck?
        fd_legal_mouth_cargo(sample->roi_count,sample->roi_kinds):
        fd_cargo_matches(sample->roi_count,sample->roi_kinds);
    return matches?FD_LOWER_MATCH:FD_LOWER_NO_VOTE;
}

static FdMouth fd_confirmed_cargo(void)
{
    const FdMouth empty={VISION_NONE,0,0};
    unsigned i=mission.lower_count;
    if (!mission.lower_ready || !i) return empty;
    const FdLowerSample *latest=&mission.lower_samples[i-1U];
    /* An occupied, illegal latest frame vetoes any earlier positive vote. */
    if (latest->roi_count && fd_lower_sample_eligible(latest,mission.now) &&
        !fd_legal_mouth_cargo(latest->roi_count,latest->roi_kinds)) return empty;
    while (i) {
        const FdLowerSample *sample=&mission.lower_samples[--i];
        if (fd_lower_vote(sample,mission.now)==FD_LOWER_MATCH)
            return (FdMouth){(VisionKind)sample->kind,sample->roi_kinds,sample->roi_count};
    }
    return empty;
}

static uint8_t fd_lower_window_after(uint32_t since)
{
    unsigned i;
    if (!mission.lower_ready || mission.lower_count!=FD_VOTES) return 0;
    /* Stored frames were fresh when received. */
    for (i=0;i<FD_VOTES;++i) {
        if ((int32_t)(mission.lower_samples[i].observed_ms-since)<=0) return 0;
    }
    return 1;
}

static uint8_t fd_empty_lower_window(void)
{
    const uint16_t target=(uint16_t)(1U<<mission.target_kind);
    unsigned i;
    /* Only the latest frame can confirm that the mouth is still empty. */
    if (fd_lower_vote(&mission.lower_samples[FD_VOTES-1U],mission.now)!=FD_LOWER_EMPTY) return 0;
    for (i=0;i<FD_VOTES;++i) {
        if (mission.lower_samples[i].roi_kinds&target) return 0;
    }
    return 1;
}

static void fd_log_lower(void)
{
    const VisionObservation *o=&vision.lower;
    const uint8_t flags=(mission.lower_ready?1U:0U)|(o->available?2U:0U)|
                        (o->fresh?4U:0U)|(mission.blocked_blue?8U:0U);
    FdLowerSample latest;
    const FdLowerSample *samples=mission.lower_samples;
    uint8_t count=mission.lower_count,in_window=1;
    unsigned i,j;
    struct {
        uint32_t frame,age_ms;
        uint16_t trip;
        uint8_t stage,reason,target_kind,match_count,empty_count,status,flags,count;
        uint8_t reserved[2];
    } header={o->frame_id,fd_age(o,mission.now),mission.trip,fd_public_stage(mission.stage),
              mission.reason,mission.target_kind,task_info.inside_frames,task_info.outside_frames,
              o->status,flags,0,{0,0}};
    uint8_t data[UINT8_MAX],*p=data+sizeof(header);
    /* Blue clears the voting window. Preserve that observation for diagnosis. */
    if (!count && mission.lower_ready && mission.blocked_blue) {
        fd_save_lower(&latest,o,fd_mouth(o));
        samples=&latest; count=1; in_window=0;
    }
    for (i=0;i<count;++i) {
        const FdLowerSample *sample=&samples[i];
        const uint32_t age=mission.now-sample->observed_ms;
        if ((unsigned)(p-data)+12U+5U*sample->count>sizeof(data)) {
            memcpy(data,&header,sizeof(header));
            hui_log_record(FIRST_LOG_LOWER,mission.now,data,(uint8_t)(p-data));
            p=data+sizeof(header);
            header.count=0;
        }
        ++header.count;
        memcpy(p,&sample->frame,4); p+=4;
        memcpy(p,&age,4); p+=4;
        *p++=sample->kind; *p++=sample->count; *p++=in_window;
        *p++=in_window?fd_lower_vote(sample,mission.now):FD_LOWER_NO_VOTE;
        for (j=0;j<sample->count;++j) {
            const FdLowerObject *object=&sample->objects[j];
            *p++=object->flags;
            memcpy(p,&object->x_cm,2); p+=2;
            memcpy(p,&object->y_cm,2); p+=2;
        }
    }
    memcpy(data,&header,sizeof(header));
    hui_log_record(FIRST_LOG_LOWER,mission.now,data,(uint8_t)(p-data));
}

void first_delivery_observe_lower(void)
{
    const VisionObservation *o=&vision.lower;
    uint32_t now=HAL_GetTick();
    unsigned i;
    if (!mission.owns || mission.outcome!=FD_RUNNING || mission.stage==FD_INSERT || fd_lower_paused()) return;
    mission.lower_ready=fd_lower_fresh(now);
    if (!mission.lower_ready) {
        mission.lower_count=mission.lower_clear=0;
    } else if (!mission.lower_seen || mission.lower_frame!=o->frame_id) {
        FdMouth mouth=fd_mouth(o);
        mission.lower_seen=1;
        mission.lower_frame=o->frame_id;
        if (mouth.kind==VISION_BLUE) {
            mission.blocked_blue=1;
            mission.lower_clear=0;
            mission.lower_count=0;
        } else {
            if (mission.blocked_blue) {
                if (mouth.count && !fd_cargo_matches(mouth.count,mouth.kinds)) mission.lower_clear=0;
                else if (++mission.lower_clear>=FD_VOTES) mission.blocked_blue=0;
            }
            if (mission.lower_count==FD_VOTES) {
                memmove(mission.lower_samples,mission.lower_samples+1,
                        (FD_VOTES-1U)*sizeof(mission.lower_samples[0]));
                --mission.lower_count;
            }
            fd_save_lower(&mission.lower_samples[mission.lower_count++],o,mouth);
        }
    }
    mission.orange_outside_frames=task_info.inside_frames=task_info.outside_frames=0;
    for (i=0;i<mission.lower_count;++i) {
        uint8_t vote=fd_lower_vote(&mission.lower_samples[i],now);
        if (vote==FD_LOWER_MATCH) ++task_info.inside_frames;
        else if (vote==FD_LOWER_EMPTY) ++task_info.outside_frames;
        else if (vote==FD_LOWER_ORANGE_OUTSIDE) ++mission.orange_outside_frames;
    }
}


static uint8_t fd_box(FdPoint a,FdPoint b,float left,float right,float bottom,float top)
{
    float start[2]={a.x,a.y},end[2]={b.x,b.y},lo[2]={left,bottom},hi[2]={right,top};
    float t_min=0,t_max=1;
    unsigned axis;
    for (axis=0;axis<2;++axis) {
        float delta=end[axis]-start[axis],t1,t2;
        if (fabsf(delta)<0.0001f) {
            if (start[axis]<lo[axis] || start[axis]>hi[axis]) return 0;
        } else {
            t1=(lo[axis]-start[axis])/delta; t2=(hi[axis]-start[axis])/delta;
            t_min=fmaxf(t_min,fminf(t1,t2)); t_max=fminf(t_max,fmaxf(t1,t2));
            if (t_min>t_max) return 0;
        }
    }
    return 1;
}

static float fd_radius(uint8_t loaded)
{
    return hypotf(FD_HALF_WIDTH,loaded?FD_LOAD_NOSE:FD_NOSE)+FD_PAD;
}

static float fd_block_progress(FdPoint a,FdPoint b,FdPoint p,VisionKind kind)
{
    const float half_width=kind==VISION_BLUE?FD_BLUE_PATH_HALF_CM:FD_PATH_HALF_CM;
    float dx=b.x-a.x,dy=b.y-a.y,span=dx*dx+dy*dy;
    float u=span>.0001f?((p.x-a.x)*dx+(p.y-a.y)*dy)/span:0;
    float x,y;
    u=fminf(1,fmaxf(0,u));
    x=p.x-a.x-u*dx; y=p.y-a.y-u*dy;
    return x*x+y*y<=half_width*half_width?u:FLT_MAX;
}

static const VisionObject *fd_upper_item(uint32_t frame,uint8_t slot)
{
    if (!mission.upper_ready || frame!=vision.upper.frame_id || !slot || slot>vision.upper.count) return NULL;
    return &vision.upper.objects[slot-1U];
}

static uint32_t fd_upper_track(unsigned i)
{
    return field_map.aligned && field_map.frame==vision.upper.frame_id && i<field_map.count &&
           field_map.points[i].present?field_map.points[i].track_id:0;
}

static const VisionObject *fd_material_item(unsigned i)
{
    if (i<field_material_map.first_current || i-field_material_map.first_current>=VISION_MAX_OBJECTS ||
        field_material_map.captured_ms!=vision.upper.updated_ms-vision.upper.age_ms) return NULL;
    return fd_upper_item(field_material_map.frame,field_material_map.upper_slots[i-field_material_map.first_current]);
}

static float fd_blue_progress(FdPoint a,FdPoint b,const VisionObject *target,
                              const VisionObject *moved)
{
    float best=FLT_MAX;
    unsigned i;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        float u;
        if (v==target || v==moved || v->kind!=VISION_BLUE || !fd_world(v,&p)) continue;
        u=fd_block_progress(a,b,p,v->kind);
        if (u>=best) continue;
        best=u; mission.blocked=p; mission.block_kind=VISION_BLUE;
    }
    return best;
}

static uint8_t fd_block_pickup(FdPoint a,FdPoint b,uint8_t loaded,VisionKind pickup_kind,
    const VisionObject *target,const VisionObject *partner,const FdObstacle *except)
{
    const VisionObservation *o=&vision.upper;
    const VisionObject *moved=except?fd_upper_item(except->frame,except->upper_slot):NULL;
    float best=fd_blue_progress(a,b,target,moved);
    unsigned i;
    if (mission.upper_ready) {
        for (i=0;i<o->count;++i) {
            const VisionObject *v=&o->objects[i];
            FdPoint p;
            float u;
            if (v==target || v==partner || v==moved || v->kind<VISION_GREEN || v->kind>=VISION_BLUE ||
                (!loaded && v->kind==pickup_kind) || v->in_roi || !fd_world(v,&p)) continue;
            if (loaded && mission.loaded &&
                (v->kind==mission.target_kind || (mission.held_kinds&(1U<<v->kind)))) {
                FdPoint local=fd_body(p,fd_car(),field_map.robot.yaw);
                if (local.y>=0 && local.y<=FD_LOAD_NOSE && fabsf(local.x)<=FD_PATH_HALF_CM)
                    continue;
            }
            u=fd_block_progress(a,b,p,v->kind);
            if (u>=best) continue;
            best=u; mission.blocked=p; mission.block_kind=v->kind;
        }
    }
    if (best==FLT_MAX) return 0;
    mission.block_found=1;
    return 1;
}

/* Count physical blockers along the original pickup corridor, before routing
 * around or moving anything. Same-kind materials never penalize a pickup. */
static uint8_t fd_pickup_blockers(FdPoint a,FdPoint b,VisionKind pickup_kind,
                                  const VisionObject *target,const VisionObject *partner)
{
    unsigned i,count=0;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        if (v==target || v==partner || v->kind==pickup_kind || v->kind<VISION_GREEN || v->kind>VISION_BLUE ||
            v->in_roi || !fd_world(v,&p)) continue;
        if (fd_block_progress(a,b,p,v->kind)!=FLT_MAX) ++count;
    }
    return (uint8_t)count;
}

static uint8_t fd_block_in_segment(FdPoint a,FdPoint b,uint8_t loaded,const VisionObject *target)
{
    return fd_block_pickup(a,b,loaded,target?target->kind:VISION_NONE,target,NULL,NULL);
}

static uint8_t fd_bay_in_segment(FdPoint a,FdPoint b)
{
    return fd_box(a,b,150-FD_BAY_HALF_WIDTH,150+FD_BAY_HALF_WIDTH,0,FD_BAY_DEPTH) ||
           fd_box(a,b,150-FD_BAY_HALF_WIDTH,150+FD_BAY_HALF_WIDTH,300-FD_BAY_DEPTH,300);
}

static uint16_t fd_clearance_rejection(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning)
{
    float radius=fd_radius(loaded);
    float s=fabsf(sinf(yaw)),c=fabsf(cosf(yaw)),reach=fmaxf(FD_REAR,loaded?FD_LOAD_NOSE:FD_NOSE);
    float mx=turning?radius:FD_HALF_WIDTH*c+reach*s+FD_PAD;
    float my=turning?radius:FD_HALF_WIDTH*s+reach*c+FD_PAD;
    if (fminf(a.x,b.x)<mx || fmaxf(a.x,b.x)>300-mx || fminf(a.y,b.y)<my || fmaxf(a.y,b.y)>300-my)
        return FD_REJ_EDGE;
    return fd_bay_in_segment(a,b)?FD_REJ_BAY:0;
}

static uint16_t fd_pickup_leg_rejection(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
    VisionKind pickup_kind,const VisionObject *target,const VisionObject *partner,float margin,const FdObstacle *except)
{
    float dx=b.x-a.x,dy=b.y-a.y,length=hypotf(dx,dy);
    uint16_t rejected;
    if (length>0.01f && margin>0) {
        dx*=1.0f+margin/length; dy*=1.0f+margin/length;
        b=(FdPoint){a.x+dx,a.y+dy};
    }
    rejected=fd_clearance_rejection(a,b,loaded,yaw,turning);
    if (rejected) return rejected;
    if (fd_block_pickup(a,b,loaded,pickup_kind,target,partner,except))
        return mission.block_kind==VISION_BLUE?FD_REJ_BLUE:FD_REJ_OBJECT;
    return 0;
}

static uint16_t fd_leg_rejection(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
                                  const VisionObject *target,float margin,const FdObstacle *except)
{
    return fd_pickup_leg_rejection(a,b,loaded,yaw,turning,target?target->kind:VISION_NONE,target,NULL,margin,except);
}

static uint8_t fd_leg_with_margin(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
                                  const VisionObject *target,float margin,const FdObstacle *except)
{
    return !fd_leg_rejection(a,b,loaded,yaw,turning,target,margin,except);
}

static uint8_t fd_leg(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
                      const VisionObject *target)
{
    return fd_leg_with_margin(a,b,loaded,yaw,turning,target,FD_BRAKE,NULL);
}

static uint8_t fd_value(VisionKind kind)
{
    return kind==VISION_GREEN?5:kind==VISION_BLACK?10:kind==VISION_ORANGE?15:0;
}

static uint8_t fd_mate_leads(VisionKind kind,VisionKind mate,float depth)
{
    return depth<-.0001f || (fabsf(depth)<=.0001f && fd_value(mate)>fd_value(kind));
}

static FdRoute fd_route_pickup(FdPoint a,FdPoint goal,uint8_t loaded,VisionKind pickup_kind,
    const VisionObject *target,float goal_margin,const FdObstacle *except,const FdPickupLeg *partner,
    uint8_t choose_main)
{
    FdRoute best={{0,0},FLT_MAX,FD_NO_PATH,0};
    float yaw=field_map.robot.yaw,dist=fd_dist(a,goal);
    FdPoint dir,block;
    const VisionObject *mate=partner?partner->item:NULL;
    const FdPoint primary=partner?(FdPoint){2*goal.x-partner->point.x,2*goal.y-partner->point.y}:goal;
    float separation,depth=0;
    /* For a new pair, the entry direction decides which material leads. */
    const uint8_t direct_pair=!partner || loaded || fd_pair_geometry(primary,partner->point,a,&separation,&depth);
    const VisionKind direct_kind=choose_main && mate && fd_mate_leads(pickup_kind,mate->kind,depth)?
        mate->kind:pickup_kind;
    VisionKind block_kind;
    int side;
    mission.block_found=0;
    best.rejected=fd_pickup_leg_rejection(a,goal,loaded,yaw,0,direct_kind,target,mate,goal_margin,except);
    if (!best.rejected) {
        if (direct_pair)
            return (FdRoute){goal,dist,FD_DIRECT,0};
        best.rejected=FD_REJ_VIA;
        return best;
    }
    if (!mission.block_found || dist<1) return best;
    block=mission.blocked; block_kind=mission.block_kind;
    dir=(FdPoint){(goal.x-a.x)/dist,(goal.y-a.y)/dist};
    for (side=-1;side<=1;side+=2) {
        FdPoint p={block.x+dir.y*FD_DETOUR_OFFSET_CM*side,
                   block.y-dir.x*FD_DETOUR_OFFSET_CM*side};
        float via=fd_dist(a,p)+fd_dist(p,goal);
        if (via>=best.length) continue;
        const uint8_t via_pair=!partner || loaded || fd_pair_geometry(primary,partner->point,p,&separation,&depth);
        const VisionKind via_kind=choose_main && mate && fd_mate_leads(pickup_kind,mate->kind,depth)?
            mate->kind:pickup_kind;
        uint16_t rejected=fd_pickup_leg_rejection(a,p,loaded,yaw,0,via_kind,
            partner&&!loaded?NULL:target,NULL,FD_BRAKE,except);
        if (!rejected && !via_pair) rejected=FD_REJ_VIA;
        if (!rejected) rejected=fd_pickup_leg_rejection(p,goal,loaded,yaw,0,via_kind,target,mate,goal_margin,except);
        if (!rejected) best=(FdRoute){p,via,side<0?FD_LEFT:FD_RIGHT,0};
        else if (!best.mode) best.rejected|=rejected;
    }
    mission.block_found=1; mission.blocked=block; mission.block_kind=block_kind;
    return best;
}

static FdRoute fd_route(FdPoint a,FdPoint goal,uint8_t loaded,const VisionObject *target,float goal_margin)
{
    return fd_route_pickup(a,goal,loaded,target?target->kind:VISION_NONE,target,goal_margin,NULL,NULL,0);
}

/* Keep detours stable while the checked two-leg path remains usable. */
static FdRoute fd_motion_pickup(FdPoint destination,uint8_t loaded,VisionKind pickup_kind,
    const VisionObject *target,float goal_margin,const FdPickupLeg *partner)
{
    FdPoint here=fd_car();
    float yaw=field_map.robot.yaw;
    const VisionObject *mate=partner?partner->item:NULL;
    const FdPoint primary=partner?(FdPoint){2*destination.x-partner->point.x,2*destination.y-partner->point.y}:destination;
    float separation,depth;
    FdRoute path;
    mission.block_found=0;
    if (!fd_pickup_leg_rejection(here,destination,loaded,yaw,0,pickup_kind,target,mate,goal_margin,NULL) &&
        (!partner || fd_pair_geometry(primary,partner->point,here,&separation,&depth))) {
        mission.via_mode=0;
        return (FdRoute){destination,fd_dist(here,destination),FD_DIRECT,0};
    }
    if (mission.via_mode && fd_dist(destination,mission.via_goal)<1 &&
        fd_dist(here,mission.via)>2 &&
        !fd_pickup_leg_rejection(here,mission.via,loaded,yaw,0,pickup_kind,partner?NULL:target,NULL,FD_BRAKE,NULL) &&
        (!partner || fd_pair_geometry(primary,partner->point,mission.via,&separation,&depth)) &&
        !fd_pickup_leg_rejection(mission.via,destination,loaded,yaw,0,pickup_kind,target,mate,goal_margin,NULL))
        return (FdRoute){mission.via,fd_dist(here,mission.via)+fd_dist(mission.via,destination),mission.via_mode,0};

    path=fd_route_pickup(here,destination,loaded,pickup_kind,target,goal_margin,NULL,partner,0);
    mission.via_mode=path.mode;
    mission.via=path.waypoint;
    mission.via_goal=destination;
    return path;
}

static FdRoute fd_motion_route(FdPoint destination,uint8_t loaded,VisionKind pickup_kind,
                               const VisionObject *target,float goal_margin)
{
    return fd_motion_pickup(destination,loaded,pickup_kind,target,goal_margin,NULL);
}

static void fd_note_detour(FdPoint waypoint)
{
    if (fd_dist(fd_car(),waypoint)<=2) return;
    if (!mission.detour_tried) mission.detour_entry=fd_car();
    mission.detour_end=waypoint;
    mission.detour_tried=1;
}

static void fd_walk(FdPoint p,float speed,float turn)
{
    FdPoint d=fd_body(p,fd_car(),field_map.robot.yaw);
    float factor=fminf(4,speed/fmaxf(.01f,hypotf(d.x,d.y)));
    fd_drive(d.y*factor,d.x*factor,turn);
}

static uint8_t fd_field_object(FdPoint p)
{
    return p.x>=0 && p.x<=300 && p.y>=0 && p.y<=300 &&
           !(fabsf(p.x-150)<=FD_BAY_HALF_WIDTH && (p.y<=FD_BAY_DEPTH || p.y>=300-FD_BAY_DEPTH));
}

static uint8_t fd_pickup_failed(FdPoint p,uint32_t track)
{
    unsigned i;
    for (i=0;i<mission.failed_pickup_count;++i) {
        const FdPickupTarget *failed=&mission.failed_pickups[i];
        if (track && failed->track ? track==failed->track : fd_dist(p,failed->point)<=FD_TARGET_MATCH_CM)
            return 1;
    }
    return 0;
}

static uint8_t fd_same_target(VisionKind kind,FdPoint point,uint32_t track)
{
    const FdPickupTarget current=mission.target_lock;
    unsigned i;
    if (!mission.origin || kind!=mission.target_kind) return 0;
    if (track && track==current.track) return 1;
    if (fd_dist(point,current.point)>FD_PATH_HALF_CM) return 0;
    /* A new ID near the old point can be a re-association. Keep objects that
     * are simultaneously visible under distinct IDs separate. */
    if (track && current.track && mission.upper_ready)
        for (i=0;i<vision.upper.count;++i)
            if (fd_upper_track(i)==current.track) return 0;
    return 1;
}

static uint8_t fd_choice_allowed(VisionKind kind,FdPoint point,uint32_t track)
{
    return mission.target_switches<FD_MAX_TARGET_SWITCHES || mission.target_route_failed ||
           fd_same_target(kind,point,track);
}

static void fd_commit_target(VisionKind kind,FdPoint point,uint32_t track,uint8_t count_switch)
{
    const uint8_t same=fd_same_target(kind,point,track);
    if (count_switch && mission.target_switch_started && mission.origin && !same &&
        mission.target_switches<UINT8_MAX) ++mission.target_switches;
    mission.target_switch_started=1;
    mission.target_route_failed=0;
    mission.selected=point;
    mission.target_lock=(FdPickupTarget){point,!track && same?mission.target_lock.track:track};
}

/* A visible but unreachable match can still identify the goal for obstacle
 * decisions. Ordinary pursuit continues to prefer a reachable candidate. */
static FdTarget fd_select_live(FdTarget *blocked_match)
{
    const VisionObservation *o=&vision.upper;
    const uint8_t backing=mission.stage==FD_RECOVER && mission.recovery==FD_RECOVERY_BACK;
    const uint8_t locked_chase=mission.stage==FD_CHASE && mission.pickup_locked;
    FdTarget best=no_target;
    float best_score=FLT_MAX, blocked_distance=FLT_MAX;
    unsigned i;
    if (blocked_match) *blocked_match=best;
    if (!mission.upper_ready) return best;
    for (i=0;i<o->count;++i) {
        const VisionObject *v=&o->objects[i];
        float range=v->distance_mm*.1f,score,distance;
        uint32_t track;
        uint8_t same_track;
        FdPoint p;
        if (v->kind!=mission.target_kind || v->in_safety_zone || v->object_inside ||
            v->in_roi || !v->angle_present ||
            !(range>0 && range<=MATERIAL_SECTOR_MAX_CM && fabsf(v->angle)<MATERIAL_SECTOR_HALF_DEG) ||
            !fd_pickup_world(v,&p) || !fd_field_object(p)) continue;
        track=fd_upper_track(i);
        if (fd_pickup_failed(p,track) || (mission.stage==FD_SEARCH && fd_omitted(v->kind,p))) continue;
        if (!fd_choice_allowed(v->kind,p,track) ||
            (mission.trip==1 && !mission.pickup_locked && !backing && fd_route_deferred(v->kind,p,track)))
            continue;
        distance=fd_dist(p,mission.selected);
        same_track=track && track==mission.target_lock.track;
        if (backing || mission.recovery==FD_RECOVERY_FIND || mission.recovery==FD_RECOVERY_DROP_FIND) {
            if (distance>FD_APPROACH_MATCH_CM) continue;
        } else if (!mission.pickup_locked) {
            const float limit=mission.stage==FD_APPROACH?FD_APPROACH_MATCH_CM:FD_TARGET_MATCH_CM;
            const FdPickupLeg mate=fd_live_partner(v);
            FdRoute path=mate.item?fd_route_pickup(fd_car(),fd_midpoint(p,mate.point),0,v->kind,v,0,NULL,&mate,0):
                                   (FdRoute){.mode=FD_NO_PATH};
            if (!path.mode) path=fd_route(fd_car(),p,0,v,0);
            if (!path.mode) {
                if (blocked_match && distance<=limit && distance<blocked_distance) {
                    *blocked_match=(FdTarget){p,v,range,track};
                    blocked_distance=distance;
                }
                continue;
            }
        } else if (mission.stage==FD_CHASE && mission.target_lock.track && track) {
            if (!same_track && (!locked_chase ||
                fd_dist(p,mission.target_lock.point)>FD_TARGET_MATCH_CM)) continue;
        } else if (mission.stage!=FD_SEARCH &&
                   fd_dist(p,mission.stage==FD_CHASE?mission.target_lock.point:mission.selected)>
                   (mission.stage==FD_APPROACH?FD_APPROACH_MATCH_CM:FD_TARGET_MATCH_CM))
            continue;
        score=(backing || locked_chase)?(same_track?-1.0f:distance):
              (!mission.pickup_locked?range:distance);
        if (score<best_score) {
            best_score=score;
            best=(FdTarget){p,v,range,track};
        }
    }
    return best;
}

static FdTarget fd_live_target(void)
{
    return fd_select_live(NULL);
}

static FdPoint fd_staging(FdPoint here,FdPoint object)
{
    float scale=fminf(1,26/fmaxf(.01f,fd_dist(here,object)));
    return (FdPoint){object.x+(here.x-object.x)*scale,object.y+(here.y-object.y)*scale};
}

static FdPickupLeg fd_live_partner(const VisionObject *primary)
{
    FdPickupLeg mate={NULL,{0,0}};
    const FdPoint entry=mission.detour_tried?mission.detour_end:fd_car();
    FdPoint primary_point;
    uint32_t main_track;
    float nearest=FD_PAIR_REASSOCIATE_CM;
    unsigned i;
    if (!mission.partner.kind || !primary || !mission.upper_ready || !fd_world(primary,&primary_point))
        return mate;
    main_track=fd_upper_track((unsigned)(primary-vision.upper.objects));
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        const uint32_t track=fd_upper_track(i);
        float distance,separation,depth;
        FdPoint p;
        if (v==primary || (track && track==main_track) || v->kind!=mission.partner.kind ||
            v->in_roi || v->in_safety_zone || v->object_inside || !fd_pickup_world(v,&p) ||
            !fd_field_object(p)) continue;
        if (track && track==mission.partner.target.track) return (FdPickupLeg){v,p};
        distance=fd_dist(p,mission.partner.target.point);
        if (distance>nearest || !fd_pair_geometry(primary_point,p,entry,&separation,&depth)) continue;
        nearest=distance;
        mate=(FdPickupLeg){v,p};
    }
    return mate;
}

static float fd_expected(FdChoice choice)
{
    float value=choice.probability*(choice.value+.60f*fd_value((VisionKind)choice.partner.kind));
    unsigned i;
    for (i=0;i<choice.blockers;++i) value*=.75f;
    return value;
}

static uint8_t fd_pickup_kind_allowed(VisionKind kind)
{
    return kind>=VISION_GREEN && kind<=(mission.trip==1?VISION_GREEN:VISION_ORANGE);
}

static FdChoice fd_score_pickup(VisionKind kind,FdPoint object,uint8_t origin,FdPoint here,FdPoint entry,
    uint8_t at_mouth,float extra_seconds,const VisionObject *item,const FdObstacle *except,
    const FdPickupLeg *partner,uint8_t choose_main)
{
    FdChoice c=no_choice;
    HuiKuZone zone=hui_ku_zone(kind==VISION_ORANGE);
    FdPoint goal={zone.gx,zone.gy},contact;
    const FdPoint pickup=partner?fd_midpoint(object,partner->point):object;
    FdRoute out,back;
    float aim,home,remaining=(FD_ROUND_MS-(mission.now-mission.started))*.001f;
    if (!fd_pickup_kind_allowed(kind) || (mission.trip==1 && partner)) return fd_rejected(FD_REJ_KIND);
    out=at_mouth?(FdRoute){here,0,FD_DIRECT,0}:
        fd_route_pickup(here,pickup,0,kind,item,0,except,partner,choose_main);
    if (!out.mode) return fd_rejected(FD_REJ_OUT|out.rejected);
    contact=at_mouth?here:fd_staging(out.mode==FD_DIRECT?here:out.waypoint,pickup);
    back=fd_route_pickup(contact,goal,1,VISION_NONE,item,0,except,partner,0);
    if (!back.mode) return fd_rejected(FD_REJ_HOME|back.rejected);
    aim=at_mouth?field_map.robot.yaw:atan2f(pickup.x-here.x,pickup.y-here.y);
    home=atan2f(goal.x-contact.x,goal.y-contact.y);
    c.seconds=(out.length+back.length)/TASK_DEFAULT_SPEED_CM_S+
              FD_INSERT_ESTIMATE_CM/FD_INSERT_SPEED_CM_S+
              FD_EXIT_CM/FD_RETREAT_SPEED_CM_S+FD_DOCK_ESTIMATE_S+extra_seconds+
              (fabsf(fd_wrap(aim-field_map.robot.yaw))+fabsf(fd_wrap(home-aim))+
               fabsf(fd_wrap((RETURN_TEAM==VISION_RED?0:180)*FD_RAD-home))+
               180*FD_RAD)/(90*FD_RAD);
    if (c.seconds>remaining) return fd_rejected(FD_REJ_TIME);
    c.point=object; c.kind=kind; c.zone=zone.kind; c.route=out.mode; c.origin=origin;
    c.outbound_cm=out.length; c.return_cm=back.length; c.return_route=back.mode;
    c.frame=origin==2?vision.upper.frame_id:0;
    c.value=fd_value(kind);
    if (item && origin==2) c.track=fd_upper_track((unsigned)(item-vision.upper.objects));
    if (partner) {
        const VisionKind mate_kind=partner->item->kind;
        const uint32_t mate_track=fd_upper_track((unsigned)(partner->item-vision.upper.objects));
        float depth;
        if (!fd_pair_geometry(object,partner->point,out.mode==FD_DIRECT?here:out.waypoint,
                              &c.partner.separation,&depth)) return fd_rejected(FD_REJ_OUT|FD_REJ_VIA);
        c.partner.depth=fabsf(depth);
        c.partner.target=(FdPickupTarget){partner->point,mate_track};
        c.partner.kind=mate_kind;
        c.partner.visible=1;
        if (choose_main && fd_mate_leads(kind,mate_kind,depth)) {
            c.partner.target=(FdPickupTarget){c.point,c.track};
            c.partner.kind=c.kind;
            c.point=partner->point; c.track=mate_track; c.kind=mate_kind;
            c.value=fd_value(mate_kind);
        }
    }
    c.blockers=at_mouth?0:fd_pickup_blockers(entry,pickup,(VisionKind)c.kind,item,partner?partner->item:NULL);
    c.probability=origin==2?.90f:.35f;
    c.weight=fd_expected(c)/c.seconds;
    return c;
}

static FdChoice fd_score_from(VisionKind kind,FdPoint object,uint8_t origin,FdPoint here,
                               uint8_t at_mouth,float extra_seconds,const VisionObject *item,
                               const FdObstacle *except)
{
    return fd_score_pickup(kind,object,origin,here,here,at_mouth,extra_seconds,item,except,NULL,0);
}

static FdChoice fd_score_current(FdTarget live,FdPoint from,FdPoint entry,float extra,const FdObstacle *except)
{
    const FdPickupLeg mate=fd_live_partner(live.object);
    const FdPoint p=live.object?live.world:mission.selected;
    FdChoice c=no_choice;
    if (mate.item) c=fd_score_pickup(mission.target_kind,p,2,from,entry,0,extra,live.object,except,&mate,0);
    if (!c.kind) {
        c=fd_score_pickup(mission.target_kind,p,live.object?2:mission.origin,
                          from,entry,0,extra,live.object,except,NULL,0);
        if (c.kind && mission.partner.missing_frames) {
            c.partner=mission.partner;
            c.weight=fd_expected(c)/c.seconds;
        }
    }
    return c;
}

static uint8_t fd_better(FdChoice a,FdChoice b)
{
    float pa=fd_expected(a),pb=fd_expected(b);
    if (FD_ROUND_MS-(mission.now-mission.started)<=FD_ENDGAME_S*1000 && pa!=pb)
        return pa>pb;
    if (a.weight!=b.weight) return a.weight>b.weight;
    if (a.origin!=b.origin) return a.origin>b.origin;
    return a.seconds<b.seconds;
}

static uint8_t fd_omitted(VisionKind kind,FdPoint p)
{
    unsigned i;
    for (i=0;i<mission.omitted_count;++i)
        if (kind==mission.omitted_kind[i] && fd_dist(p,mission.omitted[i])<FD_TARGET_MATCH_CM)
            return 1;
    return 0;
}

static uint8_t fd_deferred_matches(const FdDeferredRoute *entry,VisionKind kind,FdPoint point,uint32_t track)
{
    if (entry->kind!=kind) return 0;
    if (track && entry->target.track && track==entry->target.track) return 1;
    return (entry->tried_entry || !track || !entry->target.track) &&
           fd_dist(point,entry->target.point)<=FD_PATH_HALF_CM;
}

static uint8_t fd_route_deferred(VisionKind kind,FdPoint point,uint32_t track)
{
    unsigned i;
    for (i=0;i<mission.deferred_route_count;++i) {
        const FdDeferredRoute *entry=&mission.deferred_routes[i];
        if (fd_deferred_matches(entry,kind,point,track)) return 1;
    }
    return 0;
}

static void fd_store_deferred(FdDeferredRoute entry)
{
    unsigned i;
    for (i=0;i<mission.deferred_route_count;++i) {
        FdDeferredRoute *old=&mission.deferred_routes[i];
        if (!fd_deferred_matches(old,(VisionKind)entry.kind,entry.target.point,entry.target.track)) continue;
        if (entry.tried_entry) *old=entry;
        return;
    }
    if (mission.deferred_route_count==FIELD_TRACK_CAPACITY) {
        memmove(mission.deferred_routes,mission.deferred_routes+1,
                (FIELD_TRACK_CAPACITY-1U)*sizeof(entry));
        --mission.deferred_route_count;
    }
    mission.deferred_routes[mission.deferred_route_count++]=entry;
}

static void fd_defer_current_route(FdTarget live)
{
    const FdPoint point=live.object?live.world:mission.selected;
    const uint32_t track=live.track?live.track:mission.target_lock.track;
    FdDeferredRoute entry={{point,track},fd_car(),mission.blocked,(uint8_t)mission.target_kind,0,0,0};
    if (mission.block_found && (mission.block_kind!=mission.target_kind ||
        fd_dist(point,mission.blocked)>FD_PATH_HALF_CM))
        entry.block_kind=(uint8_t)mission.block_kind;
    fd_store_deferred(entry);
    mission.target_route_failed=1;
}

static void fd_defer_lost_target(void)
{
    if (!mission.origin) return;
    /* Keep the old map point out of selection until the robot changes its view. */
    fd_store_deferred((FdDeferredRoute){{mission.selected,mission.target_lock.track},
        fd_car(),{0,0},(uint8_t)mission.target_kind,0,0,0});
    mission.target_route_failed=1;
}

static uint8_t fd_deferred_blocker_clear(const FdDeferredRoute *entry)
{
    uint8_t shifted=0;
    unsigned i;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *object=&vision.upper.objects[i];
        FdPoint point;
        float distance;
        /* A return leg can still be blocked by a same-kind material. */
        if (object->kind<VISION_GREEN || object->kind>VISION_BLUE ||
            (entry->block_kind!=entry->kind && object->kind==entry->kind)) continue;
        if (!fd_world(object,&point)) {
            if (object->kind==entry->block_kind) return 0;
            continue;
        }
        distance=fd_dist(point,entry->blocker);
        if (distance<=FD_PATH_HALF_CM) return 0;
        if (object->kind==entry->block_kind && distance<=FD_TARGET_MATCH_CM) shifted=1;
    }
    return shifted || fd_seen_clear(entry->blocker,(VisionKind)entry->block_kind);
}

static uint8_t fd_tried_entry_clear(const FdDeferredRoute *entry,FdPoint here)
{
    const FdPoint goal=entry->target.point;
    const float span=fd_dist(entry->car,goal);
    const float side=span>.01f?
        fabsf((goal.x-entry->car.x)*(here.y-entry->car.y)-(goal.y-entry->car.y)*(here.x-entry->car.x))/span:0;
    unsigned i;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint point;
        if (v->kind!=entry->kind || v->in_roi || v->in_safety_zone || v->object_inside ||
            !fd_world(v,&point) || !fd_deferred_matches(entry,v->kind,point,fd_upper_track(i))) continue;
        if (side>FD_PATH_HALF_CM && fd_leg_with_margin(here,point,0,field_map.robot.yaw,0,v,0,NULL))
            return 1;
        return fd_deferred_blocker_clear(entry) &&
               fd_leg_with_margin(entry->car,point,0,field_map.robot.yaw,0,v,0,NULL);
    }
    return 0;
}

static void fd_update_deferred_routes(void)
{
    FdPoint here=fd_car();
    const FdPoint previous_block=mission.blocked;
    const VisionKind previous_kind=mission.block_kind;
    const uint8_t previous_found=mission.block_found;
    unsigned i=0;
    while (i<mission.deferred_route_count) {
        FdDeferredRoute *entry=&mission.deferred_routes[i];
        if (!mission.upper_ready) entry->clear_frames=0;
        if (!entry->tried_entry && mission.new_upper && entry->block_kind) {
            if (fd_deferred_blocker_clear(entry)) ++entry->clear_frames;
            else entry->clear_frames=0;
        }
        if (entry->tried_entry) {
            if (mission.new_upper && fd_tried_entry_clear(entry,here)) ++entry->clear_frames;
            else if (mission.new_upper) entry->clear_frames=0;
        }
        if ((!entry->tried_entry && fd_dist(here,entry->car)>=FD_PATH_HALF_CM) || entry->clear_frames>=2) {
            if (entry->tried_entry)
                fd_log_pickup(FD_PICKUP_OPEN,(FdChoice){.kind=entry->kind,.point=entry->target.point},0);
            *entry=mission.deferred_routes[--mission.deferred_route_count];
        } else ++i;
    }
    mission.blocked=previous_block;
    mission.block_kind=previous_kind;
    mission.block_found=previous_found;
}

static void fd_consider(FdChoice *best,FdChoice c)
{
    if (c.kind && fd_better(c,*best)) *best=c;
    else if (!best->kind) best->rejected|=c.rejected;
}

static void fd_omit_current(void)
{
    if (mission.target_switches>=FD_MAX_TARGET_SWITCHES && !mission.target_route_failed) return;
    if (mission.omitted_count==FD_OMIT || fd_omitted(mission.target_kind,mission.selected)) return;
    mission.omitted_kind[mission.omitted_count]=mission.target_kind;
    mission.omitted[mission.omitted_count++]=mission.selected;
}

static uint8_t fd_skip_mouth_target(VisionKind kind,FdPoint p)
{
    if (mission.encounter.defer && kind==mission.encounter.goal_kind &&
        fd_dist(p,mission.encounter.goal)<FD_TARGET_MATCH_CM)
        return 1;
    return mission.mouth_reselect && kind==mission.target_kind &&
           fd_dist(p,mission.selected)<FD_TARGET_MATCH_CM;
}

static uint8_t fd_option_excluded(VisionKind kind,FdPoint p,uint32_t track,const FdObstacle *block)
{
    if (!block) return 0;
    const uint8_t current=mission.trip==1?fd_same_target(kind,p,track):
        kind==mission.target_kind && fd_dist(p,mission.selected)<FD_TARGET_MATCH_CM;
    return current || (kind==block->kind && fd_dist(p,block->p)<=FD_PATH_HALF_CM);
}

static FdChoice fd_best_partner_from(const VisionObject *primary,FdPoint p,FdPoint from,float extra,
                                      const FdObstacle *block,uint8_t other_only,uint8_t choose_main)
{
    FdChoice best=no_choice;
    unsigned j;
    const unsigned main_index=(unsigned)(primary-vision.upper.objects);
    const uint32_t main_track=fd_upper_track(main_index);
    if (mission.trip<=1 || primary->kind>VISION_BLACK) return best;
    for (j=choose_main && !other_only?main_index+1U:0;j<vision.upper.count;++j) {
        const VisionObject *v=&vision.upper.objects[j];
        const uint32_t track=fd_upper_track(j);
        FdPickupLeg mate={v,{0,0}};
        FdChoice c;
        if (v==primary || (main_track && main_track==track) ||
            v->kind<VISION_GREEN || v->kind>VISION_BLACK || v->in_roi ||
            v->in_safety_zone || v->object_inside || !v->angle_present ||
            !fd_pickup_world(v,&mate.point) || fd_dist(p,mate.point)>FD_PAIR_DISTANCE_CM+.0001f ||
            !fd_field_object(mate.point) || fd_pickup_failed(mate.point,track) ||
            fd_route_deferred(v->kind,mate.point,track) ||
            fd_option_excluded(v->kind,mate.point,track,block) || fd_skip_mouth_target(v->kind,mate.point) ||
            (fd_omitted(v->kind,mate.point) && !mission.new_upper)) continue;
        c=fd_score_pickup(primary->kind,p,2,from,from,0,extra,primary,NULL,&mate,choose_main);
        if (other_only && c.kind==mission.target_kind) continue;
        fd_consider(&best,c);
    }
    return best;
}

static FdChoice fd_best_visible_from(uint8_t other_only,FdPoint from,float extra,const FdObstacle *block)
{
    FdChoice best=no_choice;
    unsigned i;
    if (!mission.upper_ready) return best;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        FdChoice c;
        const uint32_t track=fd_upper_track(i);
        if (!fd_pickup_kind_allowed(v->kind) ||
            v->in_roi || v->in_safety_zone || v->object_inside || !v->angle_present ||
            !fd_pickup_world(v,&p) || !fd_field_object(p) ||
            (other_only && (mission.trip==1?fd_same_target(v->kind,p,track):v->kind==mission.target_kind)) ||
            fd_skip_mouth_target(v->kind,p) || fd_option_excluded(v->kind,p,track,block) ||
            fd_route_deferred(v->kind,p,track) ||
            (mission.trip==1 && fd_pickup_failed(p,track)) ||
            (fd_omitted(v->kind,p) && !mission.new_upper)) continue;
        c=fd_score_from(v->kind,p,2,from,0,extra,v,NULL);
        if (!c.kind || block || other_only || fd_choice_allowed((VisionKind)c.kind,c.point,c.track))
            fd_consider(&best,c);
        c=fd_best_partner_from(v,p,from,extra,block,other_only,1);
        if (!c.kind || block || other_only || fd_choice_allowed((VisionKind)c.kind,c.point,c.track))
            fd_consider(&best,c);
    }
    return best;
}

static FdChoice fd_best_from(uint8_t other_only,FdPoint from,float extra,const FdObstacle *block)
{
    FdChoice best=fd_best_visible_from(other_only,from,extra,block);
    unsigned i;
    if (!other_only) {
        for (i=0;i<field_material_map.count;++i) {
            const FieldMaterial *m=&field_material_map.points[i];
            FdPoint p={m->x,m->y};
            FdChoice c;
            if (!fd_pickup_kind_allowed((VisionKind)m->kind) || m->in_safety_zone ||
                !fd_field_object(p) || fd_omitted((VisionKind)m->kind,p) ||
                fd_route_deferred((VisionKind)m->kind,p,m->track_id) ||
                (mission.trip==1 && fd_pickup_failed(p,m->track_id)) ||
                fd_skip_mouth_target((VisionKind)m->kind,p) ||
                (!block && !fd_choice_allowed((VisionKind)m->kind,p,m->track_id)) ||
                fd_option_excluded((VisionKind)m->kind,p,m->track_id,block)) continue;
            c=fd_score_from((VisionKind)m->kind,p,1,from,0,extra,fd_material_item(i),NULL);
            if (c.kind) c.track=m->track_id;
            fd_consider(&best,c);
        }
    }
    if (!best.kind && !best.rejected) best.rejected=FD_REJ_NO_OTHER;
    return best;
}

static FdChoice fd_best_choice(uint8_t other_only)
{
    return fd_best_from(other_only,fd_car(),0,NULL);
}

static void fd_decision(uint8_t reason,FdChoice current,FdChoice candidate)
{
    struct {
        uint32_t frame,old_frame;
        float old_x,old_y,new_x,new_y,old_s,new_s,old_p,new_p,old_weight,new_weight;
        float old_out_cm,new_out_cm,old_back_cm,new_back_cm;
        uint8_t stage,reason,old_kind,new_kind,old_zone,new_zone,old_origin,new_origin;
        uint8_t old_route,new_route,old_value,new_value,old_return_route,new_return_route;
        uint16_t trip;
        uint8_t old_mate,new_mate,old_n,new_n;
    } row={
        candidate.frame,current.frame,current.point.x,current.point.y,candidate.point.x,candidate.point.y,
        current.seconds,candidate.seconds,current.probability,candidate.probability,
        current.weight,candidate.weight,current.outbound_cm,candidate.outbound_cm,
        current.return_cm,candidate.return_cm,fd_public_stage(mission.stage),reason,
        current.kind,candidate.kind,current.zone,candidate.zone,current.origin,candidate.origin,
        current.route,candidate.route,current.value,candidate.value,current.return_route,candidate.return_route,
        mission.trip,current.partner.kind,candidate.partner.kind,current.blockers,candidate.blockers
    };
    hui_log_record(FIRST_LOG_DECISION,mission.now,&row,sizeof(row));
}

static void fd_log_pickup(uint8_t event,FdChoice choice,uint8_t count)
{
    struct {
        float x,y,mate_x,mate_y,separation,depth,expected,seconds,weight;
        uint32_t track,mate_track;
        uint16_t trip;
        uint8_t stage,event,kind,mate,blockers,count,visible,route;
        uint16_t reserved;
    } row={choice.point.x,choice.point.y,choice.partner.target.point.x,choice.partner.target.point.y,
        choice.partner.separation,choice.partner.depth,choice.seconds*choice.weight,choice.seconds,choice.weight,
        choice.track,choice.partner.target.track,mission.trip,fd_public_stage(mission.stage),event,choice.kind,choice.partner.kind,
        choice.blockers,count,choice.partner.visible,choice.route,0};
    hui_log_record(FIRST_LOG_PICKUP,mission.now,&row,sizeof(row));
}

static void fd_set_choice(FdChoice c,uint8_t count_switch)
{
    fd_commit_target((VisionKind)c.kind,c.point,c.track,count_switch);
    mission.target_kind=(VisionKind)c.kind;
    fd_choose_zone(mission.target_kind);
    mission.partner=c.partner;
    mission.approach=fd_staging(fd_car(),c.partner.kind?fd_midpoint(c.point,c.partner.target.point):c.point);
    mission.origin=c.origin;
    mission.route=c.route;
    mission.block_found=0;
    mission.mouth_reselect=0;
    mission.old_empty=mission.pickup_locked=mission.seen_alternative=0;
    mission.blocked_route_frames=0;
    mission.chase_progress=0;
    mission.detour_tried=0;
    fd_log_pickup(FD_PICKUP_PLAN,c,0);
}

static void fd_apply_choice(FdChoice c,uint8_t reason)
{
    fd_set_choice(c,1);
    fd_state(FD_APPROACH,reason);
}

static uint8_t fd_worth_replacing(FdChoice current,FdChoice alternative)
{
    return !current.kind ||
        (alternative.weight>=FD_RESELECT_RATIO*current.weight && fd_better(alternative,current));
}

static uint8_t fd_alternative_ready(FdChoice candidate)
{
    if (candidate.kind!=mission.alternative.kind ||
        (mission.trip==1 && candidate.track && mission.alternative.track &&
         candidate.track!=mission.alternative.track) ||
        fd_dist(candidate.point,mission.alternative.point)>FD_APPROACH_MATCH_CM)
        mission.seen_alternative=0;
    mission.alternative=candidate;
    if (mission.upper_ready && (!mission.seen_alternative ||
        mission.alternative_frame!=vision.upper.frame_id)) {
        if (mission.alternative_frame!=mission.previous_upper_frame) mission.seen_alternative=0;
        mission.alternative_frame=vision.upper.frame_id;
        if (mission.seen_alternative<3) ++mission.seen_alternative;
    }
    return mission.seen_alternative>=2;
}

static uint8_t fd_route_blockage_confirmed(void)
{
    if (mission.upper_ready && (!mission.blocked_route_frames ||
        mission.blocked_route_frame!=vision.upper.frame_id)) {
        if (mission.blocked_route_frame!=mission.previous_upper_frame) mission.blocked_route_frames=0;
        mission.blocked_route_frame=vision.upper.frame_id;
        if (mission.blocked_route_frames<2) ++mission.blocked_route_frames;
    }
    if (mission.blocked_route_frames>=2) return 1;
    fd_stop();
    fd_state(mission.stage,FD_ROUTE_RECHECK);
    return 0;
}

static uint8_t fd_detour_arrived(FdTarget live)
{
    FdPickupLeg mate=fd_live_partner(live.object);
    FdPoint here=fd_car(),goal=live.object?live.world:mission.selected;
    float separation,depth;
    FdDeferredRoute entry;
    if (!mission.detour_tried || !mission.upper_ready || fd_dist(here,mission.detour_end)>2 ||
        fd_dist(here,mission.detour_entry)<=2) return 0;
    if (mate.item && fd_pair_geometry(goal,mate.point,here,&separation,&depth)) goal=fd_midpoint(goal,mate.point);
    else mate.item=NULL;
    if (!fd_block_pickup(here,goal,0,mission.target_kind,live.object,mate.item,NULL)) {
        mission.detour_tried=mission.blocked_route_frames=0;
        mission.encounter.action=FD_NO_OPTION;
        mission.via_mode=0;
        return 0;
    }
    if (!fd_route_blockage_confirmed()) return 1;
    entry=(FdDeferredRoute){{live.object?live.world:mission.selected,
        live.track?live.track:mission.target_lock.track},here,mission.blocked,
        (uint8_t)mission.target_kind,(uint8_t)mission.block_kind,0,1};
    fd_store_deferred(entry);
    mission.target_route_failed=1;
    fd_log_pickup(FD_PICKUP_BLOCKED,(FdChoice){.kind=mission.target_kind,.point=entry.target.point,
        .partner=mission.partner,.blockers=fd_pickup_blockers(here,goal,mission.target_kind,live.object,mate.item)},0);
    mission.detour_tried=mission.pickup_locked=0;
    mission.encounter.action=FD_NO_OPTION;
    fd_state(FD_SELECT,FD_ENTRY_FAILED);
    return 1;
}

static void fd_refresh_partner(FdTarget live)
{
    const FdPartner old=mission.partner;
    FdPickupLeg mate;
    float separation,depth;
    unsigned i;
    uint8_t changed=live.object && fd_dist(live.world,mission.target_lock.point)>FD_PATH_HALF_CM;
    if (!changed && live.track && mission.target_lock.track && live.track!=mission.target_lock.track)
        for (i=0;i<vision.upper.count;++i)
            if (fd_upper_track(i)==mission.target_lock.track) { changed=1; break; }
    if (!mission.pickup_locked && live.object) {
        if (!old.kind)
            mission.partner=fd_best_partner_from(live.object,live.world,fd_car(),0,NULL,0,0).partner;
        if (changed) mission.detour_tried=0;
    }
    const FdPoint entry=mission.detour_tried?mission.detour_end:fd_car();
    mate=fd_live_partner(live.object);
    if (mate.item && fd_pair_geometry(live.world,mate.point,entry,&separation,&depth)) {
        const uint32_t track=fd_upper_track((unsigned)(mate.item-vision.upper.objects));
        if (track) mission.partner.target.track=track;
        mission.partner.target.point=mate.point;
        mission.partner.separation=separation;
        mission.partner.depth=fabsf(depth);
        mission.partner.visible=1;
        mission.partner.missing_frames=0;
    } else if (old.kind) {
        if (old.missing_frames) mission.partner=no_partner;
        else {
            mission.partner.visible=0;
            mission.partner.missing_frames=1;
        }
    }
    if (old.kind!=mission.partner.kind || old.visible!=mission.partner.visible ||
        old.target.track!=mission.partner.target.track ||
        fd_dist(old.target.point,mission.partner.target.point)>FD_PATH_HALF_CM)
    {
        FdChoice score=fd_score_current(live,fd_car(),entry,0,NULL);
        score.kind=mission.target_kind;
        score.track=live.track?live.track:mission.target_lock.track;
        score.point=live.object?live.world:mission.selected;
        score.partner=mission.partner;
        fd_log_pickup(FD_PICKUP_PARTNER,score,0);
    }
}

static uint8_t fd_replace_choice(FdTarget live)
{
    FdChoice alternative,current;
    uint8_t invalid,alternative_ready;
    if (!mission.origin || mission.pickup_locked || !mission.new_upper ||
        !task_info.outside_frames) return 0;
    alternative=fd_best_choice(1);
    if (!alternative.kind) mission.seen_alternative=0;
    if (!alternative.kind && mission.stage!=FD_APPROACH &&
        mission.target_switches<FD_MAX_TARGET_SWITCHES) return 0;
    alternative_ready=alternative.kind && fd_alternative_ready(alternative);
    current=fd_score_current(live,fd_car(),mission.detour_tried?mission.detour_entry:fd_car(),0,NULL);
    if (current.rejected&(FD_REJ_OUT|FD_REJ_HOME)) {
        if (!fd_route_blockage_confirmed()) return 1;
        if (mission.stage==FD_APPROACH || mission.target_switches>=FD_MAX_TARGET_SWITCHES) {
            fd_defer_current_route(live);
            if (!alternative_ready) {
                fd_state(FD_ABANDON,FD_NO_ROUTE);
                return 1;
            }
        }
    } else if (mission.target_switches>=FD_MAX_TARGET_SWITCHES) return 0;
    if (!alternative_ready) return 0;
    if (!fd_worth_replacing(current,alternative)) {
        if (mission.seen_alternative==2) fd_decision(FD_KEEP_ROUTE,current,alternative);
        return 0;
    }
    invalid=current.kind==0;
    if (invalid) {
        current.point=mission.selected;
        current.kind=mission.target_kind; current.zone=mission.zone_kind;
        current.origin=mission.origin;
        if (mission.stage!=FD_APPROACH || !(current.rejected&(FD_REJ_OUT|FD_REJ_HOME))) fd_omit_current();
    }
    fd_decision(invalid?FD_NO_ROUTE:FD_RESELECT,current,alternative);
    fd_apply_choice(alternative,FD_RESELECT);
    return 1;
}

static void fd_abandon_lost_target(uint8_t reason)
{
    if (mission.upper_ready) fd_defer_lost_target();
    fd_state(FD_ABANDON,reason);
}

static void fd_begin_chase(FdTarget green)
{
    fd_commit_target(mission.target_kind,green.world,green.track,1);
    mission.origin=2;
    mission.chase_progress=0;
    task_reset_green_chase();
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
}

static uint8_t fd_enter_pickup(void)
{
    if (!task_info.inside_frames || mission.chase_progress<FD_PICKUP_FORWARD_CM) return 0;
    fd_state(FD_LOAD,FD_VERIFY_LOAD);
    fd_stop();
    return 1;
}

static void fd_chase(FdTarget green)
{
    FdPoint here=fd_car();
    FdPoint aim=green.object?green.world:mission.selected;
    FdPickupLeg mate=fd_live_partner(green.object);
    float bearing=green.object?green.object->angle:0,range=green.range;
    uint8_t was_forward=mission.chase_forward;
    if (was_forward)
        mission.chase_progress+=fd_dist(mission.chase_from,mission.selected)-fd_dist(here,mission.selected);
    mission.chase_forward=0;
    if (green.object) {
        if (mission.recovery==FD_RECOVERY_FIND || mission.recovery==FD_RECOVERY_DROP_FIND) {
            mission.recovery=FD_RECOVERY_IDLE;
            mission.pickup_locked=0;
            fd_begin_chase(green);
        }
        fd_commit_target(mission.target_kind,green.world,green.track,1);
        mission.origin=2;
        mission.vision_bearing=green.object->angle;
    }
    if (green.object || (mission.upper_ready && mission.via_mode)) {
        FdRoute path={here,0,FD_DIRECT,0};
        uint8_t paired_aim=0;
        mission.block_found=0;
        /* Direct KEY1 pursuit has no map clearance check. Only a located
         * obstacle in the target corridor hands control to the planner. */
        if (mate.item) {
            aim=fd_midpoint(green.world,mate.point);
            path=fd_motion_pickup(aim,0,mission.target_kind,green.object,FD_BRAKE,&mate);
            paired_aim=path.mode!=FD_NO_PATH;
        }
        if (!paired_aim && green.object && mission.partner.missing_frames) {
            const FdPoint last=mission.partner.target.point;
            const FdPoint center=fd_midpoint(green.world,last);
            float separation,depth;
            /* Preserve aim for one missing frame without excluding a detected partner. */
            if (fd_pair_geometry(green.world,last,here,&separation,&depth) &&
                fd_leg(here,center,0,field_map.robot.yaw,0,green.object)) {
                aim=center;
                path=(FdRoute){center,fd_dist(here,center),FD_DIRECT,0};
                paired_aim=1;
            }
        }
        if (paired_aim && path.mode==FD_DIRECT) {
            const FdPoint pose={mission.exposure.x,mission.exposure.y};
            const FdPoint local=fd_body(aim,pose,mission.exposure.yaw);
            float cx,cy;
            field_map_camera_to_body(0,0,&cx,&cy);
            bearing=atan2f(local.x-cx,local.y-cy)/FD_RAD;
            range=hypotf(local.x-cx,local.y-cy);
        }
        if (!paired_aim) {
            aim=green.object?green.world:mission.selected;
            path=(FdRoute){here,0,FD_DIRECT,0};
            if (fd_block_pickup(here,mission.selected,0,mission.target_kind,green.object,NULL,NULL) ||
                fd_bay_in_segment(here,mission.selected))
                path=fd_motion_route(mission.selected,0,mission.target_kind,green.object,FD_BRAKE);
        }
        if (path.mode!=FD_DIRECT) {
            if (path.mode==FD_NO_PATH) {
                if (task_info.outside_frames) {
                    if (fd_route_blockage_confirmed()) {
                        mission.target_route_failed=1;
                        if (mission.block_found && fd_try_pile_clear(mission.blocked,mission.block_kind)) return;
                        fd_state(FD_ABANDON,FD_BLUE_PATH);
                    }
                } else if (!mission.block_found ||
                           !fd_try_pile_clear(mission.blocked,mission.block_kind))
                    fd_end(FD_PROTECTED,FD_BLUE_PATH);
                return;
            }
            mission.blocked_route_frames=0;
            mission.route=path.mode;
            mission.waiting=0;
            fd_state(FD_CHASE,FD_PICK_ROUTE);
            fd_plan(FD_NEXT_POINT,path.waypoint,aim);
            fd_note_detour(path.waypoint);
            fd_walk(path.waypoint,TASK_DEFAULT_SPEED_CM_S,0);
            return;
        }
        mission.route=FD_DIRECT;
        mission.via_mode=mission.detour_tried=0;
        mission.blocked_route_frames=0;
    }
    if (!green.object) {
        if (was_forward && fd_enter_pickup()) return;
        fd_stop();
        if (mission.recovery==FD_RECOVERY_FIND) {
            fd_state(FD_CHASE,FD_PICKUP_REACQUIRE);
            if (mission.now-mission.entered>=FD_RECOVERY_RECHECK_MS) fd_abandon_lost_target(FD_PICKUP_REACQUIRE);
            return;
        }
        if (!mission.waiting) { mission.waiting=1; mission.wait_since=mission.now; }
        fd_state(FD_CHASE,mission.upper_ready?FD_NO_TARGET:FD_UPPER_WAIT);
        const uint32_t timeout_ms=mission.reason==FD_NO_TARGET?FD_TARGET_LOST_MS:FD_UPPER_LOST_MS;
        if (mission.now-mission.wait_since>=timeout_ms) fd_abandon_lost_target(mission.reason);
        return;
    }
    mission.waiting=0;
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
    mission.motion_written=1;
    task_follow_green(bearing,vision.upper.frame_id,range);
    if (body_motion.target_forward>0) {
        if (fd_enter_pickup()) return;
        if (range<=FD_PICKUP_LOCK_CM) mission.pickup_locked=1;
        mission.chase_forward=1;
        mission.chase_from=here;
    }
    fd_plan(FD_NEXT_OBJECT,aim,aim);
}

static uint8_t fd_mouth_block_right(FdPoint here,float *right)
{
    unsigned i,kinds=0;
    float best=FLT_MAX,yaw=field_map.robot.yaw;
    if (!mission.upper_ready) return 0;
    for (i=0;i<vision.lower.count;++i) {
        const VisionObject *v=&vision.lower.objects[i];
        if (v->in_roi && v->kind>=VISION_GREEN && v->kind<=VISION_ORANGE &&
            v->kind!=mission.target_kind) kinds|=1U<<v->kind;
    }
    if (!kinds) return 0;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p,local;
        float distance;
        if (v->kind<VISION_GREEN || v->kind>VISION_ORANGE ||
            !(kinds&(1U<<v->kind)) || !fd_world(v,&p)) continue;
        local=fd_body(p,here,yaw);
        if (local.y<0 || local.y>FD_LOAD_NOSE ||
            fabsf(local.x)>FD_HALF_WIDTH+FD_PATH_HALF_CM) continue;
        distance=fd_dist(here,p);
        if (distance<best) { best=distance; *right=local.x; }
    }
    return best!=FLT_MAX;
}

static void fd_reselect_after_mouth(void)
{
    fd_omit_current();
    mission.mouth_reselect=1;
    fd_state(FD_SELECT,FD_MOUTH_RESELECT);
}

static uint8_t fd_chase_clear_mouth(FdPoint here,FdTarget live)
{
    const float yaw=field_map.robot.yaw;
    if (mission.mouth_phase==FD_MOUTH_IDLE) {
        float right,side;
        FdPoint point;
        if (task_info.inside_frames || task_info.outside_frames ||
            !fd_mouth_block_right(here,&right)) return 0;
        side=right>=0?-FD_DETOUR_OFFSET_CM:FD_DETOUR_OFFSET_CM;
        point=fd_at(here,yaw,side,0);
        if (fd_pickup_leg_rejection(here,point,0,yaw,0,mission.target_kind,NULL,NULL,FD_BRAKE,NULL)) {
            side=-side;
            point=fd_at(here,yaw,side,0);
            if (fabsf(side-right)<=FD_PATH_HALF_CM ||
                fd_pickup_leg_rejection(here,point,0,yaw,0,mission.target_kind,NULL,NULL,FD_BRAKE,NULL)) {
                fd_reselect_after_mouth();
                return 1;
            }
        }
        mission.mouth_waypoint=point;
        mission.mouth_phase=FD_MOUTH_SIDESTEP;
        mission.chase_forward=mission.via_mode=mission.waiting=0;
    }

    if (mission.mouth_phase==FD_MOUTH_SIDESTEP) {
        if (fd_dist(here,mission.mouth_waypoint)<=2.0f) {
            fd_stop();
            mission.mouth_phase=FD_MOUTH_CHECK;
            mission.mouth_checked_after=mission.now;
            mission.waiting=0;
            fd_state(FD_CHASE,FD_MOUTH_RECHECK);
        } else if (!mission.upper_ready) {
            fd_wait(FD_UPPER_WAIT);
        } else if (fd_pickup_leg_rejection(here,mission.mouth_waypoint,0,yaw,0,mission.target_kind,
                                           NULL,NULL,FD_BRAKE,NULL)) {
            fd_reselect_after_mouth();
        } else {
            mission.waiting=0;
            fd_state(FD_CHASE,FD_MOUTH_AVOID);
            fd_plan(FD_NEXT_POINT,mission.mouth_waypoint,mission.selected);
            fd_walk(mission.mouth_waypoint,TASK_DEFAULT_SPEED_CM_S,0);
        }
        return 1;
    }

    if (!mission.upper_ready ||
        (int32_t)(vision.lower.updated_ms-vision.lower.age_ms-mission.mouth_checked_after)<=0) {
        fd_wait(FD_MOUTH_RECHECK);
        return 1;
    }
    {
        const VisionKind kind=fd_mouth(&vision.lower).kind;
        if ((kind!=VISION_NONE && kind!=mission.target_kind) ||
            !fd_route_pickup(here,live.object?live.world:mission.selected,0,mission.target_kind,
                             live.object,FD_BRAKE,NULL,NULL,0).mode) {
            fd_reselect_after_mouth();
        } else {
            mission.mouth_phase=FD_MOUTH_IDLE;
            mission.waiting=0;
            fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
        }
    }
    return 1;
}

static uint8_t fd_filter_home(HuiKuStage stage,float *forward,float *right,float *turn)
{
    FdPoint here=fd_car(),end;
    float yaw=field_map.robot.yaw;
    float move_speed=hypotf(*forward,*right);
    mission.block_found=0;
    if (stage==HUI_ALIGN) {
        mission.filter_blocked=fd_block_in_segment(here,here,1,NULL);
        return !mission.filter_blocked;
    }
    if (move_speed>.01f) {
        FdRoute path=fd_motion_route(mission.goal,1,VISION_NONE,NULL,0);
        const float speed=fminf(HUI_KEY3_RETURN_SPEED_CM_S,FD_HOME_FINAL_SPEED_CM_S+
                                FD_HOME_SLOWDOWN_GAIN*fmaxf(0,fd_dist(here,mission.goal)-FD_HOME_FINAL_CM));
        mission.route=path.mode;
        if (!path.mode) { mission.filter_blocked=1; return 0; }
        if (path.mode!=FD_DIRECT) {
            FdPoint d=fd_body(path.waypoint,here,yaw);
            float factor=fminf(4,speed/fmaxf(.01f,hypotf(d.x,d.y)));
            *forward=d.y*factor; *right=d.x*factor; *turn=0;
            fd_plan(FD_NEXT_POINT,path.waypoint,mission.goal);
        } else if (speed<HUI_KEY3_RETURN_SPEED_CM_S) {
            float factor=speed/move_speed;
            *forward*=factor;
            *right*=factor;
        }
    }
    end=fd_at(here,yaw,*right*.25f,*forward*.25f);
    if (fd_leg(here,end,1,yaw,fabsf(*turn)>.1f,NULL)) return 1;
    if (fd_dist(here,end)>.01f && fd_leg(here,end,1,yaw,0,NULL)) {
        *turn=0; return 1;
    }
    mission.filter_blocked=1;
    return 0;
}


static void fd_dock_diagnostics(void)
{
    FdPoint a={0,0},b={0,0};
    unsigned i,m=0,n=0;
    const VisionKind casualty=hui_ku_zone(1).kind,material=hui_ku_zone(0).kind;
    const VisionKind other=mission.zone_kind==material?casualty:material;
    mission.dock_age=UINT32_MAX;
    mission.dock_frame=0;
    if (!mission.upper_ready) return;
    mission.dock_age=fd_age(&vision.upper,mission.now); mission.dock_frame=vision.upper.frame_id;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *item=&vision.upper.objects[i];
        if (item->kind==mission.zone_kind) {
            if (item->angle_present) mission.vision_bearing=item->angle;
            if (fd_world(item,&a)) ++m;
        } else if (item->kind==other && fd_world(item,&b)) ++n;
    }
    if (m==1 && n==1 && fd_dist(a,b)>10) {
        /* Axis-aligned ROI centres are not calibrated normal measurements. */
        mission.evidence|=FD_E_BOX_CENTRES;
        mission.dock_error=fd_wrap(atan2f(b.x-a.x,b.y-a.y)-
                            ((RETURN_TEAM==VISION_RED)==(mission.zone_kind==material)?90:-90)*FD_RAD)/FD_RAD;
    }
}

static void fd_start_home(uint8_t reason)
{
    hui_ku_start_embedded_zone(mission.target_kind==VISION_ORANGE);
    mission.dock_active=1;
    fd_state(FD_ALIGN,reason);
}

static void fd_black_carry_advance(void)
{
    const FdPoint here=fd_car();
    const FdPoint end=fd_at(mission.retreat_origin,mission.retreat_yaw,0,FD_BLACK_CARRY_ADVANCE_CM);
    if (fd_body(here,mission.retreat_origin,mission.retreat_yaw).y>=FD_BLACK_CARRY_ADVANCE_CM ||
        !fd_leg_with_margin(here,end,1,field_map.robot.yaw,0,NULL,0,NULL)) {
        fd_stop();
        fd_start_home(FD_LOAD_CONFIRMED);
        return;
    }
    fd_plan(FD_NEXT_POINT,end,mission.goal);
    fd_drive(FD_BLACK_CARRY_ADVANCE_SPEED_CM_S,0,0);
}

static void fd_align(void)
{
    float bearing;

    fd_plan(FD_NEXT_BAY,mission.goal,mission.goal);
    fd_dock_diagnostics();
    if (hui_ku_stage()!=HUI_COMPLETE) {
        mission.filter_blocked=0;
        hui_ku_update_embedded(fd_filter_home);
        if (hui_ku_stage()==HUI_PROTECT || hui_ku_stage()==HUI_FAILED) {
            fd_end(FD_PROTECTED,FD_DOCK_FAILED);
            return;
        }
        if (mission.filter_blocked) {
            fd_plan(FD_NEXT_BAY,mission.goal,mission.goal);
            fd_wait(FD_BLUE_PATH);
            return;
        }
        mission.waiting=0;
        fd_state(FD_ALIGN,FD_LOAD_CONFIRMED);
        if (hui_ku_stage()!=HUI_COMPLETE) return;
    }
    bearing=hui_ku_bearing_deg()*FD_RAD;
    mission.insert_origin=fd_car();
    mission.insert_yaw=field_map.robot.yaw+bearing;
    /* angle_body shares the map pose's sample tick; angle_imu may be newer. */
    mission.insert_imu_yaw=angle_body+bearing;
    mission.insert_imu_frame=imu.frame;
    task_set_claw(FD_EMPTY_CLAW_DEG);
    fd_state(FD_INSERT,FD_INSERT_OPEN_PUSH);
    hui_ku_cancel_embedded(); mission.dock_active=0;
    fd_plan(FD_NEXT_INSERT,fd_at(mission.insert_origin,mission.insert_yaw,0,FD_INSERT_MAP_CM),mission.goal);
    fd_insert_drive();
}

static void fd_release(float insert_distance,uint8_t reason)
{
    /* Use the nominal insertion distance to account for wheel slip on either exit. */
    const FdPoint correction=fd_at((FdPoint){0,0},mission.insert_yaw,0,
                                  FD_INSERT_MAP_CM-insert_distance);
    field_map_translate(correction.x,correction.y);
    mission.loaded=0;
    mission.held_kinds=0;
    task_info.held_kind=VISION_NONE;
    /* Frames received while pushing cannot vote on the next pickup. */
    mission.lower_count=mission.lower_clear=mission.lower_ready=mission.blocked_blue=0;
    mission.lower_frame=vision.lower.frame_id;
    mission.lower_seen=1;
    task_info.inside_frames=task_info.outside_frames=0;
    mission.release_state=1;
    ++mission.released_count;
    mission.retreat_origin=fd_car();
    mission.retreat_yaw=field_map.robot.yaw;
    fd_state(FD_RETREAT,reason);
    fd_retreat();
}

static void fd_insert(void)
{
    const uint8_t new_imu=imu.frame!=mission.insert_imu_frame;
    const float distance=fd_body(fd_car(),mission.insert_origin,mission.insert_yaw).y;
    const float pitch=imu.pitch_deg;
    mission.insert_imu_frame=imu.frame;
    if (new_imu && pitch<FD_INSERT_PITCH_DEG) {
        const struct { uint32_t stage, frame; float pitch, distance, yaw_error; } row={
            fd_public_stage(FD_INSERT),imu.frame,pitch,distance,
            fd_wrap(mission.insert_imu_yaw-angle_imu)/FD_RAD
        };
        hui_log_record(FIRST_LOG_INSERT_PITCH,mission.now,&row,sizeof(row));
        fd_release(distance,FD_INSERT_PITCH_REACHED);
        return;
    }
    if (mission.now-mission.entered>=FD_WEIGHTED_INSERT_TIMEOUT_MS) {
        fd_release(distance,FD_INSERT_TIMEOUT);
        return;
    }
    fd_state(FD_INSERT,FD_INSERT_OPEN_PUSH);
    fd_plan(FD_NEXT_INSERT,fd_at(mission.insert_origin,mission.insert_yaw,0,FD_INSERT_MAP_CM),mission.goal);
    fd_insert_drive();
}

static void fd_approach(FdTarget green,FdTarget blocked_match)
{
    FdPoint here=fd_car();
    FdRoute path;
    float err=fd_wrap(atan2f(mission.selected.x-here.x,mission.selected.y-here.y)-field_map.robot.yaw);
    uint8_t at_approach=fd_dist(here,mission.approach)<=2;
    if (mission.new_upper) {
        mission.old_empty=fd_seen_clear(mission.selected,mission.target_kind)?
                          (uint8_t)(mission.old_empty+1U):0U;
        if (mission.old_empty>=FD_VOTES && !green.object) {
            fd_defer_lost_target();
            fd_state(FD_ABANDON,FD_OLD_EMPTY);
            return;
        }
    }
    if (fd_replace_choice(green.object || mission.target_switches<FD_MAX_TARGET_SWITCHES?green:blocked_match)) return;
    if (green.object) {
        fd_begin_chase(green);
        fd_chase(green);
        return;
    }
    if (at_approach && fabsf(err)<=5*FD_RAD) {
        if (mission.reason==FD_ROUTE_RECHECK && mission.new_upper) {
            mission.blocked_route_frames=0;
            mission.waiting=0;
            fd_state(FD_APPROACH,FD_PICK_ROUTE);
        }
        fd_stop();
        if (!mission.approach_aimed) {
            mission.approach_aimed=1; mission.approach_aim_at=mission.now;
        }
        if (mission.now-mission.approach_aim_at>=FD_APPROACH_WAIT_MS) {
            if (mission.upper_ready) {
                if (blocked_match.object) {
                    fd_defer_current_route(blocked_match);
                    fd_state(FD_ABANDON,FD_NO_ROUTE);
                } else {
                    fd_defer_lost_target();
                    fd_state(FD_ABANDON,FD_TARGET_RECHECK_MISSED);
                }
            } else fd_state(FD_ABANDON,FD_UPPER_WAIT);
        }
        return;
    }
    mission.approach_aimed=0;
    if (!fd_fresh(&vision.upper,mission.now,400)) { fd_wait(FD_UPPER_WAIT); return; }
    if (at_approach) {
        if (!fd_pickup_leg_rejection(here,here,0,field_map.robot.yaw,1,mission.target_kind,NULL,NULL,FD_BRAKE,NULL)) {
            mission.blocked_route_frames=0;
            mission.waiting=0;
            fd_state(FD_APPROACH,FD_PICK_ROUTE);
            fd_drive(0,0,err>0?45:-45);
        } else fd_stop();
        return;
    }
    path=fd_motion_route(mission.approach,0,mission.target_kind,NULL,FD_BRAKE);
    if (!path.mode) path=fd_motion_route(mission.selected,0,mission.target_kind,NULL,FD_BRAKE);
    if (!path.mode) {
        if (fd_route_blockage_confirmed()) {
            fd_defer_current_route(no_target);
            fd_state(FD_ABANDON,FD_NO_ROUTE);
        }
        return;
    }
    mission.blocked_route_frames=0;
    mission.route=path.mode; mission.waiting=0;
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    fd_plan(FD_NEXT_POINT,path.waypoint,mission.selected);
    if (path.mode==FD_LEFT || path.mode==FD_RIGHT) fd_note_detour(path.waypoint);
    fd_walk(path.waypoint,TASK_DEFAULT_SPEED_CM_S,
            fabsf(err)>5*FD_RAD?FD_APPROACH_YAW_KP*err/FD_RAD:0);
}

static void fd_start_next_trip(void)
{
    uint8_t from=fd_public_stage(mission.stage);
    ++mission.trip;
    mission.target_switches=mission.target_switch_started=mission.target_route_failed=0;
    mission.search.moving=0;
    mission.selected=(FdPoint){0,0};
    mission.target_kind=VISION_NONE;
    mission.zone_kind=VISION_NONE;
    mission.target_lock=(FdPickupTarget){{0,0},0};
    mission.partner=no_partner;
    mission.detour_tried=mission.grip_count=0;
    mission.chase_progress=0;
    mission.route=mission.origin=mission.release_state=0;
    mission.old_empty=mission.omitted_count=0;
    mission.pile.tried=0;
    mission.failed_pickup_count=mission.pickup_locked=mission.seen_alternative=0;
    mission.blocked_route_frames=0;
    mission.mouth_phase=mission.mouth_reselect=0;
    memset(&mission.encounter,0,sizeof(mission.encounter));
    mission.encounter.action=FD_NO_OPTION;
    mission.dock_frame=0; mission.dock_age=UINT32_MAX;
    mission.dock_error=mission.vision_bearing=0;
    task_reset_green_chase();
    /* Preserve the public turn stage from the completed trip in the log. */
    mission.stage=FD_SELECT;
    mission.reason=mission.trip==2?FD_START_NEXT:FD_NEXT_WEIGHTED_TRIP;
    mission.entered=mission.now;
    mission.waiting=mission.via_mode=mission.approach_aimed=0;
    step=fd_public_stage(mission.stage);
    fd_record(FIRST_LOG_CHANGE,from);
}

static void fd_turn_home(void)
{
    const float yaw=field_map.robot.yaw;
    const uint8_t red=RETURN_TEAM==VISION_RED;
    const float err=fd_wrap((red?180:0)*FD_RAD-yaw);
    const float field_y=red?-TASK_DEFAULT_SPEED_CM_S:TASK_DEFAULT_SPEED_CM_S;
    const uint8_t aligned=fabsf(err)<=2*FD_RAD;
    fd_drive(field_y*cosf(yaw),-field_y*sinf(yaw),aligned?0:err/FD_RAD*2.5f);
    if (aligned) fd_start_next_trip();
}

static float fd_reverse_distance(FdPoint here)
{
    return -fd_body(here,mission.retreat_origin,mission.retreat_yaw).y;
}

static uint8_t fd_reverse_leg(float cm,uint8_t moving_reason)
{
    FdPoint here=fd_car(),next;
    if (fd_reverse_distance(here)>=cm) return 1;
    next=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-cm);
    if (moving_reason) {
        mission.block_found=0;
        mission.waiting=0;
        fd_state(mission.stage,moving_reason);
    }
    fd_plan(FD_NEXT_POINT,next,next);
    fd_drive(-FD_RETREAT_SPEED_CM_S,0,0);
    return 0;
}

static void fd_start_recovery(uint8_t reason)
{
    if (mission.dock_active) {
        hui_ku_cancel_embedded();
        mission.dock_active=0;
    }
    fd_state(FD_RECOVER,reason);
    fd_plan(FD_NEXT_NONE,mission.selected,mission.selected);
}

static void fd_resume_chase(uint8_t reason)
{
    fd_state(FD_CHASE,reason);
    mission.recovery=reason==FD_RECOVER_EMPTY?FD_RECOVERY_DROP_FIND:FD_RECOVERY_FIND;
    mission.pickup_locked=1;
    mission.chase_progress=0;
    fd_plan(FD_NEXT_NONE,mission.selected,mission.selected);
}

static void fd_begin_reverse_leg(void)
{
    mission.retreat_origin=fd_car();
    mission.retreat_yaw=field_map.robot.yaw;
    mission.recovery=FD_RECOVERY_BACK;
}

static void fd_log_mouth_reverse(uint8_t event,const FdMouth *mouth)
{
    const uint8_t measuring=mission.recovery==FD_RECOVERY_BACK ||
                            mission.recovery==FD_RECOVERY_SETTLE ||
                            mission.recovery==FD_RECOVERY_RECHECK;
    struct {
        uint32_t frame;
        float distance_cm;
        uint16_t trip,segment,kinds;
        uint8_t cause,event,target_kind,count;
        uint16_t reserved;
    } row={
        mouth?vision.lower.frame_id:0,
        measuring?fmaxf(0,fd_reverse_distance(fd_car())):0,
        mission.trip,mission.mouth_reverse.segment,mouth?mouth->kinds:0,
        mission.mouth_reverse.cause,event,mission.target_kind,mouth?mouth->count:0,0
    };
    hui_log_record(FIRST_LOG_MOUTH_REVERSE,mission.now,&row,sizeof(row));
}

static uint8_t fd_mouth_leg_stopped(void)
{
    static const Encoder_t *const wheels[]={&encoder1,&encoder2,&encoder3,&encoder4};
    const float limit=FD_MOUTH_STOP_CM_S*ODOM_ENCODER_COUNTS_PER_REV/(3.14159265358979323846f*wheel_diameter);
    unsigned i;
    for (i=0;i<sizeof(wheels)/sizeof(wheels[0]);++i) {
        if (wheels[i]->last_tick==mission.mouth_reverse.stop_encoder_tick ||
            fabsf((float)wheels[i]->speed)>limit) return 0;
    }
    return 1;
}

static void fd_resume_after_mouth_clear(FdMouth mouth)
{
    /* Discard votes from before the last stop. */
    mission.lower_count=1;
    fd_save_lower(&mission.lower_samples[0],&vision.lower,mouth);
    task_info.inside_frames=0;
    task_info.outside_frames=1;
    mission.blocked_blue=mission.lower_clear=0;
    if (mission.encounter.action==FD_OTHER) {
        fd_run_other();
    } else if (mission.encounter.action==FD_BYPASS) {
        fd_state(FD_CHASE,FD_BLOCK_BYPASS);
        fd_execute_bypass(NULL);
    } else {
        fd_resume_chase(FD_CLEAR_MOUTH_DONE);
    }
}

static void fd_recover_wrong_mouth(void)
{
    const VisionObservation *o=&vision.lower;
    if (mission.recovery==FD_RECOVERY_OPEN &&
        HAL_GetTick()-mission.mouth_reverse.opened_at<FD_GRIP_WAIT_MS) return;
    if (mission.recovery==FD_RECOVERY_SETTLE) {
        fd_stop();
        mission.waiting=0;
        fd_state(FD_RECOVER,FD_CLEAR_MOUTH_WAIT);
        if (fd_mouth_leg_stopped()) {
            mission.recovery=FD_RECOVERY_RECHECK;
            mission.recheck_since=HAL_GetTick();
            mission.mouth_reverse.stop_frame=o->frame_id;
            task_info.inside_frames=task_info.outside_frames=0;
            fd_log_mouth_reverse(FD_MOUTH_LEG_STOP,NULL);
        }
        return;
    }
    if (mission.recovery==FD_RECOVERY_RECHECK) {
        FdMouth mouth;
        if (!mission.lower_ready || o->frame_id==mission.mouth_reverse.stop_frame ||
            (int32_t)(o->updated_ms-o->age_ms-mission.recheck_since)<=0) {
            fd_stop();
            mission.waiting=0;
            fd_state(FD_RECOVER,FD_CLEAR_MOUTH_WAIT);
            return;
        }
        mouth=fd_mouth(o);
        fd_log_mouth_reverse(FD_MOUTH_REVIEW,&mouth);
        const uint8_t after_swing=mission.mouth_reverse.cause==FD_SWING_MOUTH_BACK;
        const uint8_t resume=after_swing?mission.mouth_reverse.resume_stage:0;
        if (resume!=FD_START_CENTER && fd_collect_after_clear(mouth)) return;
        if (!mouth.count) {
            if (after_swing && fd_begin_swing_find(resume,mission.recheck_since)) return;
            if (resume) {
                if (resume==FD_RETREAT) {
                    mission.retreat_origin=mission.mouth_reverse.exit_origin;
                    mission.retreat_yaw=mission.mouth_reverse.exit_yaw;
                }
                mission.blocked_blue=mission.lower_clear=0;
                fd_state(resume,FD_CLEAR_SWING_DONE);
            } else fd_resume_after_mouth_clear(mouth);
            return;
        }
        if (mission.mouth_reverse.segment>=FD_MOUTH_MAX_LEGS) {
            if (after_swing) fd_end(FD_PROTECTED,FD_SWING_MOUTH_BLOCKED);
            else {
                fd_begin_swing();
                fd_run_swing();
            }
            return;
        }
        ++mission.mouth_reverse.segment;
        mission.recovery=FD_RECOVERY_IDLE;
    }
    if (mission.recovery!=FD_RECOVERY_BACK) {
        fd_begin_reverse_leg();
        fd_log_mouth_reverse(FD_MOUTH_LEG_START,NULL);
    }
    if (!fd_reverse_leg(FD_RECOVERY_CM,FD_CLEAR_MOUTH_BACK)) return;
    fd_stop();
    mission.recovery=FD_RECOVERY_SETTLE;
    mission.mouth_reverse.stop_encoder_tick=encoder1.last_tick;
    task_info.inside_frames=task_info.outside_frames=0;
    fd_state(FD_RECOVER,FD_CLEAR_MOUTH_WAIT);
}

static void fd_start_mouth_reverse(uint8_t cause,FdMouth mouth)
{
    const uint8_t was_closed=servo_angle!=FD_EMPTY_CLAW_DEG;
    if (cause==FD_SWING_MOUTH_BACK) {
        mission.mouth_reverse.resume_stage=mission.encounter.blue_swing_resume;
        mission.mouth_reverse.exit_origin=mission.retreat_origin;
        mission.mouth_reverse.exit_yaw=mission.retreat_yaw;
    }
    fd_start_recovery(cause);
    fd_stop();
    task_set_claw(FD_EMPTY_CLAW_DEG);
    mission.grip_pending=mission.orange_recheck=0;
    mission.mouth_reverse.cause=cause;
    mission.mouth_reverse.segment=1;
    if (was_closed) {
        mission.recovery=FD_RECOVERY_OPEN;
        mission.mouth_reverse.opened_at=HAL_GetTick();
    }
    fd_log_mouth_reverse(FD_MOUTH_ENTER,&mouth);
    fd_recover_wrong_mouth();
}

static uint8_t fd_start_wrong_mouth_recovery(void)
{
    FdMouth mouth;
    if (!mission.lower_ready || mission.loaded || !mission.origin ||
        mission.target_kind<VISION_GREEN || mission.target_kind>VISION_ORANGE ||
        mission.stage<FD_SELECT || mission.stage>FD_ABANDON) return 0;
    mouth=fd_mouth(&vision.lower);
    if (mouth.kind==VISION_BLUE) return 0;
    if (fd_cargo_matches(mouth.count,mouth.kinds)) return 0;
    if (mouth.count>1) fd_start_mouth_reverse(FD_MOUTH_MULTIPLE,mouth);
    else if (mouth.kind>=VISION_GREEN && mouth.kind<=VISION_ORANGE &&
             mouth.kind!=mission.target_kind) fd_start_mouth_reverse(FD_MOUTH_WRONG_COLOR,mouth);
    else return 0;
    return 1;
}

static void fd_reselect_after_advance(uint8_t reason)
{
    fd_defer_lost_target();
    fd_stop();
    fd_state(FD_ADVANCE_RESELECT,reason);
}

static void fd_recover(void)
{
    const uint8_t reason=mission.loaded?FD_RECOVER_REVERSE:FD_PICKUP_REVERSE;
    if (mission.recovery==FD_RECOVERY_ADVANCE_BACK) {
        if (fd_reverse_leg(FD_RECOVERY_CM,FD_ADVANCE_WRONG_CARGO))
            fd_reselect_after_advance(FD_ADVANCE_WRONG_CARGO);
        return;
    }
    if (mission.recovery==FD_RECOVERY_IDLE) fd_begin_reverse_leg();
    if (mission.recovery==FD_RECOVERY_BACK) {
        if (!mission.loaded && mission.new_upper &&
            (int32_t)(mission.exposure.tick-mission.entered)>0) {
            const FdTarget live=fd_live_target();
            if (live.object) {
                mission.pickup_locked=0;
                fd_begin_chase(live);
                fd_chase(live);
                return;
            }
        }
        if (!fd_reverse_leg(FD_RECOVERY_CM,reason)) return;
        fd_stop();
        if (!mission.loaded) {
            fd_resume_chase(FD_PICKUP_REACQUIRE);
        } else {
            mission.recovery=FD_RECOVERY_SETTLE;
            mission.mouth_reverse.stop_encoder_tick=encoder1.last_tick;
            task_info.inside_frames=task_info.outside_frames=0;
            fd_plan(FD_NEXT_NONE,mission.selected,mission.selected);
            fd_state(FD_RECOVER,FD_RECOVER_LOOK);
        }
        return;
    }
    if (mission.recovery==FD_RECOVERY_SETTLE) {
        if (!fd_mouth_leg_stopped()) return;
        mission.recovery=FD_RECOVERY_RECHECK;
        mission.recheck_since=mission.now;
        mission.lower_count=0;
        task_info.inside_frames=task_info.outside_frames=0;
        return;
    }
    if (!mission.lower_ready || !mission.lower_count) return;
    const FdLowerSample *sample=&mission.lower_samples[mission.lower_count-1U];
    const uint8_t vote=fd_lower_vote(sample,mission.now);
    if (vote==FD_LOWER_MATCH) {
        mission.held_kinds=sample->roi_kinds;
        fd_start_home(FD_RECOVER_RESUME);
    } else if (vote==FD_LOWER_EMPTY) {
        mission.loaded=0;
        mission.held_kinds=0;
        task_info.held_kind=VISION_NONE;
        task_set_claw(FD_EMPTY_CLAW_DEG);
        mission.selected=fd_at(mission.retreat_origin,mission.retreat_yaw,0,FD_LOAD_NOSE);
        fd_resume_chase(FD_RECOVER_EMPTY);
    }
}

static void fd_use_received_member(uint16_t kinds)
{
    const VisionKind mate=(VisionKind)mission.partner.kind;
    const FdPickupTarget original={mission.selected,mission.target_lock.track};
    if (!mate || !(kinds&(1U<<mate)) ||
        ((kinds&(1U<<mission.target_kind)) && mate!=VISION_BLACK)) return;
    if (mate==mission.target_kind) return;
    mission.selected=mission.partner.target.point;
    mission.target_lock=mission.partner.target;
    mission.partner.target=original;
    mission.partner.kind=(uint8_t)mission.target_kind;
    mission.target_kind=mate;
    fd_choose_zone(mate);
}

static void fd_close_claw(void)
{
    const FdMouth mouth=mission.lower_ready?fd_mouth(&vision.lower):(FdMouth){VISION_NONE,0,0};
    fd_stop();
    if (fd_cargo_matches(mouth.count,mouth.kinds)) fd_use_received_member(mouth.kinds);
    task_set_claw(mission.target_kind==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG);
    mission.grip_started=HAL_GetTick();
    fd_state(FD_LOAD,FD_GRIP_CLOSING);
    mission.recheck_since=mission.grip_started+FD_GRIP_WAIT_MS;
    mission.grip_pending=1;
    mission.grip_after_clear=0;
    mission.recovery=FD_RECOVERY_IDLE;
}

static FdPickupTarget fd_mouth_pickup_target(VisionKind kind,FdPoint tip)
{
    FdPickupTarget target={tip,0};
    float nearest=FD_PATH_HALF_CM;
    unsigned i;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *item=&vision.upper.objects[i];
        FdPoint point;
        float distance;
        if (item->kind!=kind || item->in_safety_zone || item->object_inside ||
            !fd_world(item,&point)) continue;
        distance=fd_dist(point,tip);
        if (distance>nearest) continue;
        nearest=distance;
        target=(FdPickupTarget){point,fd_upper_track(i)};
    }
    return target;
}

static VisionKind fd_mouth_primary(uint16_t kinds)
{
    if (kinds&(1U<<VISION_ORANGE)) return VISION_ORANGE;
    return kinds&(1U<<VISION_BLACK)?VISION_BLACK:VISION_GREEN;
}

static void fd_confirm_grip(uint8_t reason,FdMouth mouth)
{
    fd_stop();
    fd_log_lower();
    const VisionKind actual=fd_mouth_primary(mouth.kinds);
    const uint16_t mixed=(1U<<VISION_GREEN)|(1U<<VISION_BLACK);
    const FdPoint tip=fd_at(fd_car(),field_map.robot.yaw,0,FD_NOSE);
    fd_use_received_member(mouth.kinds);
    if (actual!=mission.target_kind) {
        const FdPickupTarget target=fd_mouth_pickup_target(actual,tip);
        mission.partner=mouth.kinds&(1U<<mission.target_kind)?
            (FdPartner){.target=mission.target_lock,.kind=mission.target_kind}:no_partner;
        fd_commit_target(actual,target.point,target.track,0);
        mission.target_kind=actual;
        fd_choose_zone(actual);
    }
    if (mouth.kinds==mixed && mission.partner.kind!=VISION_GREEN)
        mission.partner=(FdPartner){.target=fd_mouth_pickup_target(VISION_GREEN,tip),.kind=VISION_GREEN};
    mission.held_kinds=mouth.kinds;
    mission.grip_count=mouth.count;
    task_set_claw(mission.target_kind==VISION_BLACK?SERVO_BLACK_GRIP_DEG:FD_LOADED_CLAW_DEG);
    field_map_forget_material(mission.target_kind,mission.target_lock.track,
                              mission.selected.x,mission.selected.y,mission.now);
    if (mission.partner.kind && mouth.count>=2 && (mouth.kinds&(1U<<mission.partner.kind)))
        field_map_forget_material((VisionKind)mission.partner.kind,mission.partner.target.track,
                                  mission.partner.target.point.x,mission.partner.target.point.y,mission.now);
    fd_log_pickup(FD_PICKUP_LOADED,(FdChoice){.point=mission.selected,.partner=mission.partner,
        .kind=mission.target_kind,.track=mission.target_lock.track},mission.grip_count);
    mission.grip_pending=0;
    mission.orange_recheck=mission.waiting=0;
    mission.recovery=FD_RECOVERY_IDLE;
    mission.loaded=1;
    task_info.held_kind=mission.target_kind;
    if (actual==VISION_BLACK) {
        mission.retreat_origin=fd_car();
        mission.retreat_yaw=field_map.robot.yaw;
        fd_state(FD_ALIGN,FD_BLACK_CARRY_ADVANCE);
    } else fd_start_home(reason);
}

static void fd_take_mouth_cargo(FdMouth mouth,uint8_t keep_choice)
{
    const uint16_t material=(1U<<VISION_GREEN)|(1U<<VISION_BLACK);
    FdChoice choice=no_choice;
    FdPickupTarget target;
    FdPoint tip;
    if (!keep_choice) {
        choice.kind=fd_mouth_primary(mouth.kinds);
        tip=fd_at(fd_car(),field_map.robot.yaw,0,FD_NOSE);
        target=fd_mouth_pickup_target((VisionKind)choice.kind,tip);
        choice.point=target.point;
        choice.track=target.track;
        choice.origin=2;
        choice.route=FD_DIRECT;
        if (mouth.kinds==material) {
            choice.partner.kind=VISION_GREEN;
            choice.partner.target=fd_mouth_pickup_target(VISION_GREEN,tip);
        }
        /* Accept the load already at the claw without spending a pursuit switch. */
        fd_set_choice(choice,0);
    }
    mission.encounter.action=FD_NO_OPTION;
    mission.encounter.defer=0;
    mission.pickup_locked=1;
    mission.waiting=mission.blocked_blue=mission.lower_clear=0;
    fd_state(FD_LOAD,FD_MOUTH_ADOPT);
    fd_close_claw();
}

static uint8_t fd_adopt_mouth_cargo(void)
{
    const uint8_t pursuing=mission.origin && (mission.stage==FD_APPROACH ||
        mission.stage==FD_CHASE || mission.stage==FD_LOAD || mission.stage==FD_ABANDON);
    if (mission.loaded || mission.grip_pending || !mission.lower_ready ||
        (!pursuing && mission.stage!=FD_SELECT && mission.stage!=FD_ADVANCE_RESELECT &&
         mission.stage!=FD_SEARCH)) return 0;
    const FdMouth mouth=fd_mouth(&vision.lower);
    if (!fd_legal_mouth_cargo(mouth.count,mouth.kinds)) return 0;
    const uint8_t keep_choice=pursuing && fd_cargo_matches(mouth.count,mouth.kinds) &&
        !(mouth.kinds&~((1U<<mission.target_kind)|(1U<<mission.partner.kind)));
    if (keep_choice && (mouth.kinds&(1U<<mission.target_kind))) return 0;
    fd_take_mouth_cargo(mouth,keep_choice);
    return 1;
}

static uint8_t fd_collect_after_clear(FdMouth mouth)
{
    if (!fd_legal_mouth_cargo(mouth.count,mouth.kinds)) return 0;
    if (mission.release_state) fd_start_next_trip();
    fd_take_mouth_cargo(mouth,0);
    mission.grip_after_clear=1;
    return 1;
}

static uint8_t fd_grip_reverse_stopped(float cm,uint8_t backing,uint8_t settling)
{
    if (mission.recovery==FD_RECOVERY_IDLE) fd_begin_reverse_leg();
    if (mission.recovery==FD_RECOVERY_BACK) {
        if (!fd_reverse_leg(cm,backing)) return 0;
        fd_stop();
        mission.recovery=FD_RECOVERY_SETTLE;
        mission.mouth_reverse.stop_encoder_tick=encoder1.last_tick;
        fd_state(mission.stage,settling);
        return 0;
    }
    return fd_mouth_leg_stopped();
}

static void fd_recheck_orange(void)
{
    const FdMouth mouth=fd_confirmed_cargo();
    if (mouth.count) {
        fd_confirm_grip(mouth.kinds==(1U<<VISION_ORANGE)?FD_ORANGE_RECHECK_OK:FD_LOAD_CONFIRMED,mouth);
    } else if (fd_grip_reverse_stopped(FD_RECOVERY_CM,FD_ORANGE_RECHECK_BACK,FD_ORANGE_RECHECK_STOP)) {
        const uint8_t reason=task_info.outside_frames>=FD_GRIP_EMPTY_VOTES?
                             FD_ORANGE_RECHECK_EMPTY:FD_GRIP_RECHECK_FAILED;
        task_set_claw(FD_EMPTY_CLAW_DEG);
        fd_resume_chase(reason);
    }
}

static void fd_finish_grip(void)
{
    if (mission.now-mission.grip_started<FD_GRIP_WAIT_MS) {
        fd_state(FD_LOAD,FD_GRIP_CLOSING);
        return;
    }
    if (mission.grip_after_clear) {
        if (mission.lower_ready &&
            (int32_t)(vision.lower.updated_ms-vision.lower.age_ms-mission.recheck_since)>0) {
            const FdMouth mouth=fd_mouth(&vision.lower);
            if (fd_legal_mouth_cargo(mouth.count,mouth.kinds)) {
                fd_confirm_grip(FD_LOAD_CONFIRMED,mouth);
                return;
            }
        } else if (mission.now-mission.recheck_since<FD_RECOVERY_RECHECK_MS) return;
        mission.grip_after_clear=0;
    }
    const FdMouth mouth=fd_confirmed_cargo();
    if (mouth.count) {
        fd_confirm_grip(FD_LOAD_CONFIRMED,mouth);
        return;
    }
    if (mission.lower_count &&
        fd_lower_sample_eligible(&mission.lower_samples[mission.lower_count-1U],mission.now) &&
        fd_start_wrong_mouth_recovery()) return;
    if (!fd_grip_reverse_stopped(FD_GRIP_BACK_CM,FD_GRIP_BACK,FD_GRIP_BACK_SETTLE)) return;

    if (mission.target_kind==VISION_ORANGE && mission.orange_outside_frames &&
        (unsigned)mission.orange_outside_frames+task_info.outside_frames>=FD_GRIP_EMPTY_VOTES) {
        fd_start_recovery(FD_ORANGE_RECHECK_BACK);
        mission.grip_pending=0;
        mission.orange_recheck=1;
        mission.recheck_since=mission.now;
        mission.orange_outside_frames=task_info.inside_frames=task_info.outside_frames=0;
        fd_grip_reverse_stopped(FD_RECOVERY_CM,FD_ORANGE_RECHECK_BACK,FD_ORANGE_RECHECK_STOP);
        return;
    }
    mission.grip_pending=0;
    fd_start_recovery(task_info.outside_frames>=FD_GRIP_EMPTY_VOTES?
                     FD_GRIP_RECHECK_EMPTY:FD_GRIP_RECHECK_FAILED);
    task_set_claw(FD_EMPTY_CLAW_DEG);
    fd_recover();
}

static void fd_retreat(void)
{
    if (fd_reverse_leg(FD_EXIT_REVERSE_CM,0)) {
        /* Resume from exposures taken after leaving the straight retreat. */
        mission.lower_resumed_at=mission.now;
        mission.lower_resume_seen=1;
        fd_state(FD_TURN,FD_EXIT_TURN_INWARD);
        fd_turn_home();
    }
}

static unsigned fd_search_cell(FdPoint p)
{
    return (unsigned)(p.y/60)*5U+(unsigned)(p.x/60);
}

static uint8_t fd_observation_point(FdPoint from,FdPoint *next)
{
    const float yaw=field_map.robot.yaw;
    float best=-FLT_MAX;
    unsigned i,j;
    for (i=0;i<12;++i) {
        float bearing=yaw+i*30*FD_RAD;
        for (j=0;j<3;++j) {
            float distance=45.0f-12.0f*j;
            FdPoint p=fd_at(from,bearing,0,distance);
            float score;
            unsigned cell;
            if (!fd_leg(from,p,0,yaw,0,NULL)) continue;
            cell=fd_search_cell(p);
            score=distance+8*cosf(bearing-yaw);
            if (cell<FD_SEARCH_CELLS && !(mission.search.visited&(1UL<<cell))) score+=60;
            if (fd_dist(p,mission.search.last)<15) score-=100;
            if (score>best) { best=score; *next=p; }
        }
    }
    return best!=-FLT_MAX;
}

static void fd_drive_observation(FdPoint next)
{
    mission.search.moving=1;
    mission.search.next=next;
    fd_state(FD_SEARCH,FD_SEARCH_MOVE);
    fd_plan(FD_NEXT_POINT,next,next);
    fd_walk(next,TASK_DEFAULT_SPEED_CM_S,0);
}

static void fd_relocate_search(FdPoint here)
{
    FdPoint next;
    fd_state(FD_SEARCH,FD_SEARCH_MOVE);
    if (fd_observation_point(here,&next)) fd_drive_observation(next);
    else {
        mission.search.moving=2; /* A new view may open a route. */
        mission.search.next=here;
        fd_stop();
    }
}

/* Apply the selected goal and hand off to its first checked movement now. */
static void fd_drive_choice(FdChoice choice,uint8_t reason)
{
    const FdPoint here=fd_car();
    const VisionObject *item=NULL;
    FdRoute path;
    unsigned i;
    mission.search.moving=0;
    fd_apply_choice(choice,reason);
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        if (v->kind==choice.kind && fd_world(v,&p) && fd_dist(p,choice.point)<=.2f) {
            item=v; break;
        }
    }
    path=fd_motion_route(mission.approach,0,(VisionKind)choice.kind,item,FD_BRAKE);
    if (!path.mode) path=fd_motion_route(mission.selected,0,(VisionKind)choice.kind,item,0);
    if (!path.mode) { fd_relocate_search(here); return; }
    if (fd_dist(here,path.waypoint)<=2 && item && item->angle_present) {
        FdTarget target={choice.point,item,item->distance_mm*.1f,0};
        fd_begin_chase(target);
        fd_chase(target);
        return;
    }
    fd_plan(FD_NEXT_POINT,path.waypoint,mission.selected);
    fd_walk(path.waypoint,TASK_DEFAULT_SPEED_CM_S,0);
}

static void fd_search_round(FdPoint here)
{
    if (mission.new_upper) {
        FdChoice choice=fd_best_choice(0);
        if (choice.kind) {
            fd_decision(FD_PICK_ROUTE,no_choice,choice);
            fd_drive_choice(choice,FD_PICK_ROUTE);
            return;
        }
        if (!mission.search.moving && task_info.outside_frames && fd_pick_blocked_target()) return;
    }
    if (mission.search.moving==2) {
        if (mission.new_upper) fd_relocate_search(here);
        else fd_stop();
        return;
    }
    if (mission.search.moving) {
        FdPoint next=mission.search.next;
        if (fd_dist(here,next)<=2) {
            if (!fd_leg(here,here,0,field_map.robot.yaw,1,NULL)) { fd_relocate_search(here); return; }
            mission.search.moving=0;
            mission.search.last=here;
            mission.search.visited|=1UL<<fd_search_cell(here);
            mission.entered=mission.now;
            mission.search_yaw=angle_imu;
            fd_state(FD_SEARCH,FD_SEARCH_SCAN);
        } else if (fd_leg(here,next,0,field_map.robot.yaw,0,NULL)) {
            fd_drive_observation(next); return;
        } else { fd_relocate_search(here); return; }
    }
    if (mission.now-mission.entered>=FD_SCAN_MS || angle_imu-mission.search_yaw>=360*FD_RAD ||
        !fd_leg(here,here,0,field_map.robot.yaw,1,NULL)) {
        mission.search.last=here;
        if (fd_field_object(here) && here.x<300 && here.y<300)
            mission.search.visited|=1UL<<fd_search_cell(here);
        fd_relocate_search(here);
    } else fd_drive(0,0,FD_WEIGHTED_SCAN_DEG_S);
}

/* The original scoring target stays in mission.selected throughout B and C. */
static uint8_t fd_block_visible(FdObstacle *block,const VisionObject *target)
{
    FdPoint found=block->p;
    float nearest=FD_PATH_HALF_CM;
    unsigned i;
    block->upper_slot=0;
    block->frame=vision.upper.frame_id;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        float distance;
        if (v==target || v->kind!=block->kind || v->in_safety_zone || v->object_inside ||
            !fd_world(v,&p) || !fd_field_object(p)) continue;
        distance=fd_dist(p,block->p);
        if (distance>nearest) continue;
        nearest=distance; found=p; block->upper_slot=(uint8_t)(i+1U);
    }
    block->p=found;
    return block->upper_slot!=0;
}

static void fd_log_options(FdObstacle block,uint8_t at_mouth,unsigned best,const FdChoice *options,
                           uint8_t fallback)
{
    struct {
        float seconds[FD_OPTION_COUNT],weights[FD_OPTION_COUNT],x,y;
        uint16_t trip;
        uint8_t stage,original,block,option,at_mouth,reserved;
        uint16_t rejected[FD_OPTION_COUNT];
        float observation_x,observation_y;
    } row;
    unsigned i;
    for (i=0;i<FD_OPTION_COUNT;++i) {
        row.seconds[i]=options[i].seconds; row.weights[i]=options[i].weight;
        row.rejected[i]=options[i].rejected;
    }
    row.x=block.p.x; row.y=block.p.y; row.trip=mission.trip;
    row.stage=fd_public_stage(mission.stage); row.original=(uint8_t)mission.target_kind;
    row.block=(uint8_t)block.kind; row.option=(uint8_t)best; row.at_mouth=at_mouth; row.reserved=0;
    row.observation_x=mission.encounter.via.x; row.observation_y=mission.encounter.via.y;
    /* 48 bytes for a scoring choice, 56 for an unavailable path, 64 for D with a waypoint. */
    hui_log_record(FIRST_LOG_BLOCK_OPTIONS,mission.now,&row,
                   (uint8_t)(fallback==2?64:((fallback || best==FD_NO_OPTION)?56:48)));
}

static void fd_swing_phase(uint8_t reason)
{
    struct {
        float entry_deg,relative_deg;
        uint16_t trip;
        uint8_t phase,left,right,block,target,reserved;
    } row;
    mission.encounter.phase_tick=mission.now;
    row.entry_deg=mission.encounter.yaw/FD_RAD;
    row.relative_deg=(angle_imu-mission.encounter.yaw)/FD_RAD;
    row.trip=mission.trip; row.phase=reason; row.left=mission.encounter.left;
    row.right=mission.encounter.right; row.block=(uint8_t)mission.encounter.block.kind;
    row.target=(uint8_t)mission.target_kind; row.reserved=0;
    fd_state(FD_SWING,reason);
    hui_log_record(FIRST_LOG_SWING,mission.now,&row,sizeof(row));
}

static void fd_begin_swing(void)
{
    unsigned i;
    mission.encounter.left=mission.encounter.right=0;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        float side;
        if (v->kind<VISION_GREEN || v->kind>VISION_BLUE) continue;
        side=v->position_present?(float)v->x_mm:(v->angle_present?v->angle:0);
        if (side<0) ++mission.encounter.left;
        if (side>0) ++mission.encounter.right;
    }
    mission.encounter.direction=mission.encounter.left<=mission.encounter.right?-1:1;
    mission.encounter.yaw=angle_imu;
    task_set_claw(FD_EMPTY_CLAW_DEG);
    fd_swing_phase(FD_SWING_OUT);
}

static void fd_run_other(void)
{
    const FdPoint here=fd_car();
    FdChoice c=mission.encounter.replacement;
    FdPoint next=mission.encounter.via;
    mission.encounter.action=FD_NO_OPTION;
    if (c.kind) fd_drive_choice(c,FD_BLOCK_OTHER);
    else if (fd_dist(here,next)>2 && fd_leg(here,next,0,field_map.robot.yaw,0,NULL))
        fd_drive_observation(next);
    else if (!fd_try_pile_clear(mission.encounter.block.p,mission.encounter.block.kind))
        fd_relocate_search(here);
}

static void fd_abandon_block(FdMouth mouth)
{
    if (mission.pickup_locked && mouth.count && !mission.loaded && !mission.grip_pending) {
        mission.encounter.action=FD_NO_OPTION;
    } else {
        mission.encounter.defer=1;
        if (mission.encounter.action!=FD_OTHER) {
            const FdPoint here=fd_car();
            const FdPoint from=mouth.count?fd_at(here,field_map.robot.yaw,0,-FD_RECOVERY_CM):here;
            mission.encounter.replacement=
                fd_best_from(0,from,mouth.count?FD_CLEAR_ESTIMATE_S:0,&mission.encounter.block);
            mission.encounter.via=from;
        }
        mission.encounter.action=FD_OTHER;
    }
    if (mouth.count) {
        uint8_t cause=mouth.count>1?FD_MOUTH_MULTIPLE:FD_MOUTH_WRONG_COLOR;
        if (mission.loaded) mission.selected=fd_at(fd_car(),field_map.robot.yaw,0,FD_LOAD_NOSE);
        mission.loaded=0;
        mission.held_kinds=0;
        task_info.held_kind=VISION_NONE;
        fd_start_mouth_reverse(cause,mouth);
    } else fd_run_other();
}

/* Only the field and the bays constrain this leg. The objects are meant to move. */
static void fd_drive_into_pile(FdPoint here,FdPoint point,FdPoint goal,float yaw,float turn)
{
    const FdPoint offset=fd_body(point,here,yaw);
    const float factor=TASK_DEFAULT_SPEED_CM_S/hypotf(offset.x,offset.y);
    fd_plan(FD_NEXT_POINT,point,goal);
    fd_drive(offset.y*factor,offset.x*factor,turn);
}

static uint8_t fd_start_pile_center(FdPoint center,FdPoint here,float yaw,FdPoint *pile)
{
    FdPoint points[VISION_MAX_OBJECTS];
    unsigned count=0,best_count=0;
    float best_distance=FLT_MAX;
    for (unsigned i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint point;
        if (v->kind<VISION_GREEN || v->kind>VISION_ORANGE || v->in_roi ||
            v->in_safety_zone || v->object_inside || !fd_world(v,&point) ||
            !fd_field_object(point) || fd_dist(point,center)>FD_START_PILE_CENTER_RADIUS_CM) continue;
        points[count++]=point;
    }
    /* The densest neighborhood gives a centre without including isolated blocks. */
    for (unsigned i=0;i<count;++i) {
        FdPoint candidate={0,0};
        unsigned neighbors=0;
        for (unsigned j=0;j<count;++j) {
            const float dx=points[i].x-points[j].x,dy=points[i].y-points[j].y;
            if (dx*dx+dy*dy>FD_START_PILE_NEIGHBOR_CM*FD_START_PILE_NEIGHBOR_CM) continue;
            candidate.x+=points[j].x;
            candidate.y+=points[j].y;
            ++neighbors;
        }
        if (neighbors<FD_START_PILE_MIN_BLOCKS || neighbors<best_count) continue;
        candidate.x/=neighbors;
        candidate.y/=neighbors;
        const float distance=fd_dist(candidate,center);
        if ((neighbors==best_count && distance>=best_distance) ||
            fd_clearance_rejection(here,candidate,0,yaw,0) ||
            fd_clearance_rejection(candidate,candidate,0,yaw,1)) continue;
        *pile=candidate;
        best_count=neighbors;
        best_distance=distance;
    }
    return best_count!=0;
}

static void fd_lock_start_pile(FdPoint center,FdPoint here,float yaw)
{
    FdPoint pile;
    if (mission.startup.locked) return;
    if (!mission.upper_ready) {
        mission.startup.seen=0;
        return;
    }
    if (!mission.new_upper || (int32_t)(mission.exposure.tick-mission.entered)<0) return;
    if (!fd_start_pile_center(center,here,yaw,&pile)) {
        mission.startup.seen=0;
        return;
    }
    if (mission.startup.seen && fd_dist(mission.startup.pile,pile)<=FD_START_PILE_MATCH_CM) {
        mission.startup.locked=1;
        fd_state(FD_START_CENTER,FD_START_PILE_LOCKED);
    }
    mission.startup.pile=pile;
    mission.startup.seen=1;
}

static void fd_run_startup(void)
{
    const FdPoint center={150,150},here=fd_car();
    const float yaw=field_map.robot.yaw;

    switch (mission.stage) {
    case FD_START_CENTER: {
        fd_lock_start_pile(center,here,yaw);
        const FdPoint goal=mission.startup.locked?mission.startup.pile:center;
        const float distance=fd_dist(here,goal);
        if (distance<=FD_PILE_ARRIVAL_CM) {
            mission.startup.spin_yaw=angle_imu;
            fd_state(FD_START_SPIN,mission.startup.locked?FD_START_AT_PILE:FD_START_AT_CENTER);
        } else if (fd_clearance_rejection(here,goal,0,yaw,0)) {
            fd_end(FD_PROTECTED,FD_START_CLEARANCE);
        } else {
            float turn=0;
            /* Bring the centre into the upper camera's view during the initial approach. */
            if (!mission.startup.locked && distance>FD_START_AIM_MIN_CM &&
                !fd_clearance_rejection(here,goal,0,yaw,1)) {
                const float error=fd_wrap(atan2f(goal.x-here.x,goal.y-here.y)-yaw)/FD_RAD;
                if (fabsf(error)>5) turn=FD_APPROACH_YAW_KP*error;
            }
            fd_drive_into_pile(here,goal,goal,yaw,turn);
        }
        break;
    }
    case FD_START_SPIN:
        if (angle_imu-mission.startup.spin_yaw>=360.0f*FD_RAD) {
            mission.retreat_origin=here;
            mission.retreat_yaw=yaw;
            fd_state(FD_START_REVERSE,FD_START_SPUN);
        } else if (fd_clearance_rejection(here,here,0,yaw,1)) {
            fd_end(FD_PROTECTED,FD_START_CLEARANCE);
        } else fd_drive(0,0,FD_START_SPIN_DEG_S);
        break;
    case FD_START_REVERSE: {
        const FdPoint end=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-FD_START_REVERSE_CM);
        if (fd_reverse_distance(here)>=FD_START_REVERSE_CM) {
            /* Confirm the claw mouth again after scattering the blocks. */
            mission.lower_count=mission.lower_ready=0;
            mission.lower_seen=1;
            mission.lower_frame=vision.lower.frame_id;
            task_info.inside_frames=task_info.outside_frames=0;
            fd_state(FD_INIT,FD_START_DONE);
        } else if (fd_clearance_rejection(here,end,0,yaw,0)) {
            fd_end(FD_PROTECTED,FD_START_CLEARANCE);
        } else fd_reverse_leg(FD_START_REVERSE_CM,0);
        break;
    }
    }
}

static void fd_run_pile_clear(void)
{
    const FdPoint here=fd_car();
    const float yaw=field_map.robot.yaw;
    if (mission.reason==FD_PILE_LOOK) {
        fd_stop();
        if (mission.new_upper && (int32_t)(mission.exposure.tick-mission.pile.since)>0)
            fd_state(FD_SELECT,FD_PILE_LOOK);
        return;
    }
    if (mission.reason==FD_PILE_APPROACH) {
        if (fd_dist(here,mission.pile.point)>FD_PILE_ARRIVAL_CM && mission.now-mission.entered<FD_WAIT) {
            if (fd_clearance_rejection(here,mission.pile.point,0,yaw,0)) {
                fd_end(FD_PROTECTED,FD_PILE_FAILED);
                return;
            }
            fd_drive_into_pile(here,mission.pile.point,mission.selected,yaw,0);
            return;
        }
        if (fd_clearance_rejection(here,here,0,yaw,1)) {
            fd_end(FD_PROTECTED,FD_PILE_FAILED);
            return;
        }
        mission.pile.yaw=angle_imu;
        mission.pile.since=mission.now;
        fd_state(FD_PILE_CLEAR,FD_PILE_TURN);
    }
    if (angle_imu-mission.pile.yaw>=360*FD_RAD) {
        fd_stop();
        mission.pile.since=mission.now;
        fd_state(FD_PILE_CLEAR,FD_PILE_LOOK);
    } else if (mission.now-mission.pile.since>=FD_WAIT) {
        fd_end(FD_PROTECTED,FD_PILE_FAILED);
    } else {
        fd_drive(0,0,FD_SWING_SPEED_DEG_S);
    }
}

static uint8_t fd_try_pile_clear(FdPoint point,VisionKind kind)
{
    const FdPoint here=fd_car();
    const float yaw=field_map.robot.yaw;
    FdObstacle block={point,kind,0,0};
    if (mission.loaded || mission.grip_pending || task_info.inside_frames ||
        !fd_block_visible(&block,NULL)) return 0;
    if (mission.pile.tried && fd_dist(mission.pile.point,block.p)<=FD_PATH_HALF_CM) return 0;
    if (fd_clearance_rejection(here,block.p,0,yaw,0) ||
        fd_clearance_rejection(block.p,block.p,0,yaw,1)) return 0;
    mission.pile.point=block.p;
    mission.pile.tried=1;
    mission.encounter.action=FD_NO_OPTION;
    task_set_claw(FD_EMPTY_CLAW_DEG);
    fd_state(FD_PILE_CLEAR,FD_PILE_APPROACH);
    fd_run_pile_clear();
    return 1;
}

static uint8_t fd_execute_bypass(const VisionObject *target)
{
    const FdPoint here=fd_car(),via=mission.encounter.via;
    const float distance=fd_dist(here,via),yaw=field_map.robot.yaw;
    FdPoint aim=mission.selected;
    float error,turn=0;
    if (distance<=2) {
        mission.encounter.tried|=1U<<FD_BYPASS;
        mission.encounter.action=FD_NO_OPTION;
        return 0;
    }
    if (fd_pickup_leg_rejection(here,via,0,yaw,0,mission.target_kind,NULL,NULL,0,NULL)) return 0;
    if (mission.upper_ready && target) fd_world(target,&aim);
    error=fd_wrap(atan2f(aim.x-here.x,aim.y-here.y)-yaw);
    if (fabsf(error)>5*FD_RAD) {
        const float step_fraction=fminf(1.0f,.25f*TASK_DEFAULT_SPEED_CM_S/distance);
        const FdPoint ahead={here.x+(via.x-here.x)*step_fraction,
                             here.y+(via.y-here.y)*step_fraction};
        if (!fd_pickup_leg_rejection(here,ahead,0,yaw,1,mission.target_kind,target,NULL,0,NULL))
            turn=FD_APPROACH_YAW_KP*error/FD_RAD;
    }
    mission.waiting=0;
    fd_state(FD_CHASE,FD_BLOCK_BYPASS);
    fd_plan(FD_NEXT_POINT,via,mission.selected);
    fd_note_detour(via);
    fd_walk(via,TASK_DEFAULT_SPEED_CM_S,turn);
    return 1;
}

static uint8_t fd_begin_swing_find(uint8_t resume,uint32_t cleared_after)
{
    if ((resume!=FD_SELECT && (resume || mission.encounter.action!=FD_NO_OPTION)) ||
        mission.release_state || !mission.origin || !fd_pickup_kind_allowed(mission.target_kind)) return 0;
    mission.blocked_blue=mission.lower_clear=0;
    fd_state(FD_SWING,FD_SWING_FIND_CHECK);
    mission.encounter.phase_tick=cleared_after;
    return 1;
}

static FdTarget fd_swing_target(float max_shift)
{
    FdTarget best=no_target;
    float nearest=max_shift;
    unsigned i;
    for (i=0;i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdPoint p;
        float d;
        const uint32_t track=fd_upper_track(i);
        const float range=v->distance_mm*.1f;
        if (v->kind!=mission.target_kind || v->in_roi || v->in_safety_zone || v->object_inside ||
            !v->angle_present || fabsf(v->angle)>=MATERIAL_SECTOR_HALF_DEG ||
            !(range>0 && range<=MATERIAL_SECTOR_MAX_CM) || !fd_pickup_world(v,&p) || !fd_field_object(p) ||
            fd_pickup_failed(p,track)) continue;
        if (track && track==mission.target_lock.track) return (FdTarget){p,v,range,track};
        d=fd_dist(p,mission.selected);
        if (d<=nearest) {
            nearest=d;
            best=(FdTarget){p,v,range,track};
        }
    }
    return best;
}

static void fd_run_swing_find(void)
{
    const FdPoint here=fd_car();
    const uint8_t turning=mission.reason==FD_SWING_FIND_TURN;
    if (mission.lower_ready && fd_mouth(&vision.lower).count) {
        fd_stop();
        fd_state(FD_SELECT,FD_CLEAR_SWING_DONE);
        return;
    }
    if (turning) {
        const float turned=mission.encounter.direction*(angle_imu-mission.encounter.yaw)/FD_RAD;
        if (turned>=FD_SWING_ANGLE_DEG || mission.now-mission.encounter.phase_tick>=FD_SWING_FIND_MS ||
            !fd_leg(here,here,0,field_map.robot.yaw,1,NULL)) {
            fd_stop();
            fd_swing_phase(FD_SWING_FIND_LOOK);
        } else fd_drive(0,0,mission.encounter.direction*FD_SWING_ANGLE_DEG*1000.0f/FD_SWING_FIND_MS);
        return;
    }

    fd_stop();
    const uint8_t checking=mission.reason==FD_SWING_FIND_CHECK;
    if (mission.lower_ready && mission.upper_ready &&
        (int32_t)(mission.exposure.tick-mission.encounter.phase_tick)>0) {
        const FdTarget target=fd_swing_target(checking?FD_PATH_HALF_CM:FD_APPROACH_MATCH_CM);
        if (target.object) {
            FdChoice choice=fd_score_from(mission.target_kind,target.world,2,here,0,0,target.object,NULL);
            if (choice.kind) {
                fd_set_choice(choice,0);
                fd_state(FD_APPROACH,FD_SWING_TARGET_FOUND);
                return;
            }
            fd_defer_current_route(target);
        }
        if (checking) {
            /* A lost or blocked target can be replaced even at the pursuit switch limit. */
            const uint8_t route_failed=mission.target_route_failed;
            mission.target_route_failed=1;
            const FdChoice alternative=fd_best_visible_from(0,here,0,NULL);
            mission.target_route_failed=route_failed;
            if (alternative.kind) {
                if (!target.object) fd_defer_lost_target();
                fd_apply_choice(alternative,FD_SWING_PICK_VISIBLE);
                fd_decision(FD_SWING_PICK_VISIBLE,no_choice,alternative);
                return;
            }
        }
        if (target.object) {
            fd_state(FD_SELECT,FD_NO_ROUTE);
            return;
        }
        if (checking && fd_leg(here,here,0,field_map.robot.yaw,1,NULL)) {
            mission.encounter.yaw=angle_imu;
            fd_swing_phase(FD_SWING_FIND_TURN);
            fd_drive(0,0,mission.encounter.direction*FD_SWING_ANGLE_DEG*1000.0f/FD_SWING_FIND_MS);
            return;
        }
        /* The camera may send more than one usable view at the new heading. */
        if (checking) {
            fd_defer_lost_target();
            fd_state(FD_SELECT,FD_SWING_TARGET_MISSED);
            return;
        }
    }
    if (mission.now-mission.encounter.phase_tick>=FD_APPROACH_WAIT_MS) {
        fd_defer_lost_target();
        fd_state(FD_SELECT,FD_SWING_TARGET_MISSED);
    }
}

static void fd_run_swing(void)
{
    if (mission.reason==FD_BLUE_SWING_OPEN) {
        if (mission.now-mission.entered<FD_GRIP_WAIT_MS) {
            fd_stop();
            return;
        }
        fd_begin_swing();
    }

    switch (mission.reason) {
    case FD_SWING_FIND_CHECK:
    case FD_SWING_FIND_TURN:
    case FD_SWING_FIND_LOOK:
        fd_run_swing_find();
        return;
    case FD_CLEAR_SWING_SETTLE:
        fd_stop();
        if (fd_mouth_leg_stopped()) {
            mission.encounter.review_lower_frame=vision.lower.frame_id;
            fd_swing_phase(FD_CLEAR_SWING_VERIFY);
        }
        return;
    case FD_CLEAR_SWING_VERIFY: {
        fd_stop();
        if (!mission.lower_ready || vision.lower.frame_id==mission.encounter.review_lower_frame ||
            (int32_t)(vision.lower.updated_ms-vision.lower.age_ms-mission.encounter.phase_tick)<=0) return;
        const FdMouth mouth=fd_mouth(&vision.lower);
        if (mission.encounter.blue_swing_resume!=FD_START_CENTER && fd_collect_after_clear(mouth)) return;
        if (mouth.count) fd_start_mouth_reverse(FD_SWING_MOUTH_BACK,mouth);
        else {
            const uint8_t resume=mission.encounter.blue_swing_resume;
            const uint32_t cleared_after=mission.encounter.phase_tick;
            fd_state(FD_SWING,FD_CLEAR_SWING_DONE);
            if (fd_begin_swing_find(resume,cleared_after)) {
                fd_run_swing_find();
                return;
            }
            if (resume) {
                mission.blocked_blue=mission.lower_clear=0;
                fd_state(mission.encounter.blue_swing_resume,FD_CLEAR_SWING_DONE);
            } else fd_resume_after_mouth_clear(mouth);
        }
        return;
    }
    case FD_CLEAR_SWING_FAILED:
        fd_stop();
        return;
    }

    const float speed=FD_SWING_SPEED_DEG_S;
    const float delta=(angle_imu-mission.encounter.yaw)/FD_RAD;
    const float outward=mission.encounter.direction*FD_SWING_ANGLE_DEG;
    if (mission.reason==FD_SWING_OUT) {
        if (mission.encounter.direction*delta>=FD_SWING_ANGLE_DEG-FD_SWING_TOL_DEG)
            fd_swing_phase(FD_SWING_BACK);
        else if (mission.now-mission.encounter.phase_tick>=FD_WAIT)
            fd_swing_phase(FD_SWING_SHORT_BACK);
    }
    const float error=mission.reason==FD_SWING_OUT?outward-delta:-delta;
    if (mission.reason!=FD_SWING_OUT && fabsf(error)<=FD_SWING_TOL_DEG) {
        fd_stop();
        mission.mouth_reverse.stop_encoder_tick=encoder1.last_tick;
        fd_state(FD_SWING,FD_CLEAR_SWING_SETTLE);
    } else if (mission.reason!=FD_SWING_OUT && mission.now-mission.encounter.phase_tick>=FD_WAIT) {
        fd_stop();
        fd_state(FD_SWING,FD_CLEAR_SWING_FAILED);
    } else fd_drive(0,0,fmaxf(-speed,fminf(speed,10.0f*error)));
}

static uint8_t fd_handle_blue_mouth(void)
{
    const VisionObservation *o=&vision.lower;
    if (mission.stage==FD_SWING ||
        (mission.stage==FD_RECOVER && mission.mouth_reverse.cause==FD_SWING_MOUTH_BACK)) return 0;
    if (!fd_lower_fresh(mission.now) || fd_mouth(o).kind!=VISION_BLUE) return 0;

    const uint8_t was_closed=servo_angle!=FD_EMPTY_CLAW_DEG;
    fd_stop();
    task_set_claw(FD_EMPTY_CLAW_DEG);
    if (mission.dock_active) hui_ku_cancel_embedded();
    mission.dock_active=mission.loaded=mission.grip_pending=mission.orange_recheck=0;
    mission.held_kinds=mission.grip_count=0;
    task_info.held_kind=VISION_NONE;
    mission.pickup_locked=mission.detour_tried=mission.seen_alternative=0;
    mission.search.moving=0;
    mission.encounter.action=FD_NO_OPTION;
    mission.encounter.defer=mission.encounter.tried=0;
    mission.encounter.block=(FdObstacle){.kind=VISION_BLUE};
    /* Resume the opening from the centre approach, or finish a counted delivery's exit. */
    if (fd_startup_stage(mission.stage)) {
        mission.startup.seen=mission.startup.locked=0;
        mission.encounter.blue_swing_resume=FD_START_CENTER;
    } else {
        mission.encounter.blue_swing_resume=mission.stage==FD_RETREAT || mission.stage==FD_TURN?
            mission.stage:FD_SELECT;
    }
    mission.lower_count=mission.lower_clear=0;
    mission.lower_ready=mission.blocked_blue=1;
    task_info.inside_frames=task_info.outside_frames=0;
    if (was_closed) fd_state(FD_SWING,FD_BLUE_SWING_OPEN);
    else {
        fd_begin_swing();
        fd_run_swing();
    }
    fd_log_lower();
    return 1;
}

static FdChoice fd_bypass_score(FdObstacle block,FdPoint from,float extra,FdPoint *waypoint,
                                const VisionObject *target)
{
    FdChoice best=no_choice;
    const FdPickupLeg mate=fd_live_partner(target);
    const FdPoint entry=mission.detour_tried?mission.detour_entry:fd_car();
    const float yaw=atan2f(mission.selected.x-from.x,mission.selected.y-from.y);
    int side;
    for (side=-1;side<=1;side+=2) {
        FdPoint p=fd_at(block.p,yaw,side*FD_BYPASS_OFFSET_CM,0);
        FdChoice c;
        uint16_t rejection;
        float separation,depth;
        const uint8_t paired=mate.item && fd_pair_geometry(mission.selected,mate.point,p,&separation,&depth);
        const FdPoint aim=paired?fd_midpoint(mission.selected,mate.point):mission.selected;
        if (fd_block_progress(from,p,block.p,block.kind)!=FLT_MAX ||
            fd_block_progress(p,aim,block.p,block.kind)!=FLT_MAX)
            rejection=block.kind==VISION_BLUE?FD_REJ_BLUE:FD_REJ_OBJECT;
        else {
            rejection=fd_pickup_leg_rejection(from,p,0,field_map.robot.yaw,0,
                mission.target_kind,NULL,NULL,0,NULL);
            if (!rejection)
                rejection=fd_pickup_leg_rejection(p,aim,0,field_map.robot.yaw,0,
                    mission.target_kind,target,paired?mate.item:NULL,0,NULL);
        }
        if (rejection) {
            if (!best.kind) best.rejected|=FD_REJ_VIA|rejection;
            continue;
        }
        c=fd_score_pickup(mission.target_kind,mission.selected,mission.origin,p,entry,0,
            extra+fd_dist(from,p)/TASK_DEFAULT_SPEED_CM_S,target,NULL,paired?&mate:NULL,0);
        if (c.kind && fd_better(c,best)) { best=c; *waypoint=p; }
        else if (!best.kind) best.rejected|=c.rejected;
    }
    return best;
}

static uint8_t fd_two_at_mouth(VisionKind kind)
{
    const FdLowerSample *a,*b;
    if (mission.lower_count<2) return 0;
    a=&mission.lower_samples[mission.lower_count-2];
    b=a+1;
    return a->kind==kind && b->kind==kind && a->frame!=b->frame &&
           (int32_t)(b->observed_ms-a->observed_ms)>0 && mission.now-a->observed_ms<=FD_LOWER_AGE_MS;
}

static void fd_choose_block(FdObstacle block,FdMouth mouth,uint8_t known,const VisionObject *target)
{
    const FdPoint here=fd_car();
    const VisionObject *block_item=fd_upper_item(block.frame,block.upper_slot);
    const uint8_t at_mouth=mouth.count!=0;
    const uint8_t locked=mission.pickup_locked;
    const uint8_t at_switch_limit=mission.target_switches>=FD_MAX_TARGET_SWITCHES;
    const FdPoint from=at_mouth?fd_at(here,field_map.robot.yaw,0,-FD_RECOVERY_CM):here;
    const float clear_time=at_mouth?FD_CLEAR_ESTIMATE_S:0;
    const float grip_time=FD_GRIP_WAIT_MS*.001f;
    FdPoint via=here,observation=from;
    FdChoice options[FD_OPTION_COUNT];
    unsigned i,pick=FD_OTHER;
    uint8_t fallback=0,route_confirmed=1;
    if (mission.encounter.goal_kind!=mission.target_kind ||
        fd_dist(mission.encounter.goal,mission.selected)>FD_TARGET_MATCH_CM ||
        mission.encounter.block.kind!=block.kind ||
        (!at_mouth && fd_dist(mission.encounter.block.p,block.p)>FD_PATH_HALF_CM)) {
        mission.encounter.tried=0;
        mission.encounter.defer=0;
        mission.encounter.entry=here;
    }
    mission.encounter.block=block;
    mission.encounter.goal=mission.selected;
    mission.encounter.goal_kind=mission.target_kind;
    if (locked || !at_mouth || mouth.count!=1) options[FD_SEND]=fd_rejected(FD_REJ_KIND);
    else options[FD_SEND]=fd_score_from(block.kind,block.p,2,here,at_mouth,grip_time,block_item,&block);
    options[FD_BYPASS]=known?fd_bypass_score(block,from,clear_time+grip_time,&via,target):
                            fd_rejected(FD_REJ_VIA);
    options[FD_UNUSED_C]=no_choice;
    for (i=FD_SEND;i<=FD_BYPASS;++i) {
        if (mission.encounter.tried&(1U<<i)) options[i]=fd_rejected(options[i].rejected|FD_REJ_TRIED);
        if (options[i].kind && (pick==FD_OTHER || fd_better(options[i],options[pick]))) pick=i;
    }
    if (at_switch_limit && options[FD_BYPASS].kind) pick=FD_BYPASS;
    const uint8_t has_bypass=options[FD_BYPASS].kind!=0;
    /* Defer the failed entry before scoring replacements so D cannot pick it again. */
    options[FD_OTHER]=no_choice;
    if (!at_mouth && pick==FD_OTHER) {
        route_confirmed=fd_route_blockage_confirmed();
        if (route_confirmed && (mission.stage==FD_APPROACH || mission.stage==FD_CHASE)) {
            mission.block_found=1;
            mission.blocked=block.p;
            mission.block_kind=block.kind;
            fd_defer_current_route(no_target);
        }
    }
    if (!locked || pick==FD_OTHER) {
        options[FD_OTHER]=fd_best_from(0,from,clear_time+grip_time,&block);
        if (!at_mouth && block_item && block.kind>=VISION_GREEN && block.kind<=VISION_ORANGE &&
            !fd_skip_mouth_target(block.kind,block.p) && !fd_omitted(block.kind,block.p) &&
            !fd_route_deferred(block.kind,block.p,0))
            fd_consider(&options[FD_OTHER],fd_score_from(block.kind,block.p,2,here,0,grip_time,block_item,&block));
    }
    if (at_mouth) {
        if ((!at_switch_limit || !has_bypass) && options[FD_OTHER].kind &&
            fd_better(options[FD_OTHER],options[pick])) pick=FD_OTHER;
    } else {
        const uint8_t other_ready=options[FD_OTHER].kind && fd_alternative_ready(options[FD_OTHER]);
        if (!options[FD_OTHER].kind) mission.seen_alternative=0;
        if (pick==FD_OTHER) {
            if (!route_confirmed) return;
            if (options[FD_OTHER].kind && !other_ready) {
                fd_stop();
                fd_state(mission.stage,FD_ROUTE_RECHECK);
                return;
            }
        } else if (!at_switch_limit && other_ready && fd_worth_replacing(options[pick],options[FD_OTHER])) {
            pick=FD_OTHER;
        }
    }
    mission.blocked_route_frames=0;
    if (pick==FD_OTHER && !options[pick].kind) {
        fallback=fd_observation_point(from,&observation)?2:1;
        mission.encounter.via=observation;
    }
    fd_log_options(block,at_mouth,pick,options,fallback);
    if (options[pick].kind) fd_log_pickup(FD_PICKUP_OPTION,options[pick],0);
    mission.waiting=0;
    mission.encounter.action=(uint8_t)pick;
    if (at_mouth && !has_bypass) mission.target_route_failed=1;
    if (pick==FD_SEND) {
        mission.encounter.defer=1;
        mission.encounter.action=FD_NO_OPTION;
        fd_set_choice(options[pick],0);
        mission.pickup_locked=1;
        mission.lower_count=0;
        task_info.inside_frames=task_info.outside_frames=0;
        fd_state(FD_LOAD,FD_BLOCK_SEND);
        fd_close_claw();
    } else if (pick==FD_BYPASS) {
        mission.encounter.via=via;
        if (at_mouth) fd_start_mouth_reverse(FD_MOUTH_WRONG_COLOR,mouth);
        else fd_execute_bypass(target);
    } else {
        mission.encounter.replacement=options[FD_OTHER];
        fd_abandon_block(mouth);
    }
}

static uint8_t fd_handle_block(FdTarget live)
{
    FdObstacle block;
    const FdPoint here=fd_car();
    FdMouth mouth;
    FdPickupLeg mate;
    FdPoint aim;
    float separation,depth;
    if (mission.loaded || mission.grip_pending ||
        servo_angle!=FD_EMPTY_CLAW_DEG || mission.stage<FD_SELECT ||
        (mission.stage>FD_ABANDON && mission.stage!=FD_SEARCH) || !mission.lower_ready) return 0;
    mouth=fd_mouth(&vision.lower);
    if (mouth.count) {
        uint8_t known;
        if (mission.stage>=FD_APPROACH && mission.stage<=FD_ABANDON &&
            fd_cargo_matches(mouth.count,mouth.kinds)) {
            const uint8_t grasp=!mission.blocked_blue &&
                ((mission.partner.kind && (mission.stage==FD_APPROACH || mission.stage==FD_CHASE)) ||
                 (mission.stage==FD_CHASE && (mission.pickup_locked || mission.encounter.action==FD_BYPASS)));
            mission.encounter.action=FD_NO_OPTION;
            if (grasp) {
                mission.pickup_locked=1;
                fd_state(FD_LOAD,FD_VERIFY_LOAD);
                fd_stop();
            }
            return grasp;
        }
        if (mission.pickup_locked && (mission.stage==FD_CHASE || mission.stage==FD_LOAD)) {
            mission.encounter.action=FD_NO_OPTION;
            return fd_start_wrong_mouth_recovery();
        }
        if (mouth.count!=1 || mouth.kind<VISION_GREEN || mouth.kind>VISION_ORANGE) {
            mission.encounter.action=FD_NO_OPTION;
            return 0;
        }
        if (!fd_two_at_mouth(mouth.kind)) {
            fd_wait(FD_BLOCK_VERIFY); return 1;
        }
        block=(FdObstacle){fd_at(here,field_map.robot.yaw,0,FD_NOSE),mouth.kind,0,0};
        known=fd_block_visible(&block,live.object);
        if (live.object) fd_commit_target(mission.target_kind,live.world,live.track,1);
        fd_choose_block(block,mouth,known,live.object);
        return 1;
    }
    if (!task_info.inside_frames && (mission.stage==FD_CHASE || mission.stage==FD_APPROACH) &&
        fd_detour_arrived(live)) return 1;
    if (mission.encounter.action==FD_BYPASS) {
        if (fd_execute_bypass(live.object)) return 1;
        if (mission.encounter.action==FD_BYPASS) {
            fd_choose_block(mission.encounter.block,mouth,1,live.object);
            return 1;
        }
    }
    if (!mission.origin || mission.blocked_blue || !mission.new_upper || !live.object ||
        (mission.stage!=FD_CHASE && mission.stage!=FD_APPROACH)) return 0;
    mate=fd_live_partner(live.object);
    if (mate.item && !fd_pair_geometry(live.world,mate.point,here,&separation,&depth)) mate.item=NULL;
    aim=mate.item?fd_midpoint(live.world,mate.point):live.world;
    if (!fd_block_pickup(here,aim,0,mission.target_kind,live.object,mate.item,NULL)) return 0;
    block=(FdObstacle){mission.blocked,mission.block_kind,0,0};
    if (!fd_block_visible(&block,live.object) && block.kind!=VISION_BLUE) return 0;
    fd_commit_target(mission.target_kind,live.world,live.track,1);
    fd_choose_block(block,mouth,1,live.object);
    return 1;
}

/* Normal routing may reject every candidate before pursuit sees its blocker. */
static uint8_t fd_pick_blocked_target(void)
{
    const FdPoint here=fd_car();
    FdChoice best=no_choice,blocked_only=no_choice;
    FdObstacle best_block={{0,0},VISION_NONE,0,0},fallback_block=best_block;
    const VisionObject *best_item=NULL,*fallback_item=NULL;
    float nearest=FLT_MAX;
    unsigned i;
    for (i=0;mission.upper_ready && i<vision.upper.count;++i) {
        const VisionObject *v=&vision.upper.objects[i];
        FdObstacle block;
        FdPoint p;
        FdChoice c;
        if (!fd_pickup_kind_allowed(v->kind) || v->in_safety_zone ||
            v->object_inside || v->in_roi || !fd_pickup_world(v,&p) || !fd_field_object(p) ||
            !fd_choice_allowed(v->kind,p,fd_upper_track(i)) ||
            fd_skip_mouth_target(v->kind,p) || fd_omitted(v->kind,p) ||
            fd_route_deferred(v->kind,p,fd_upper_track(i)) ||
            (mission.trip==1 && fd_pickup_failed(p,fd_upper_track(i))) ||
            !fd_block_in_segment(here,p,0,v)) continue;
        block=(FdObstacle){mission.blocked,mission.block_kind,0,0};
        if (!fd_block_visible(&block,v) && block.kind!=VISION_BLUE) continue;
        if (fd_dist(here,p)<nearest) {
            nearest=fd_dist(here,p);
            blocked_only=no_choice;
            blocked_only.kind=v->kind; blocked_only.origin=2; blocked_only.point=p;
            blocked_only.track=fd_upper_track(i);
            fallback_block=block; fallback_item=v;
        }
        if (block.kind==VISION_BLUE) continue;
        c=fd_score_from(v->kind,p,2,here,0,0,v,&block);
        if (c.kind && fd_better(c,best)) { best=c; best_block=block; best_item=v; }
    }
    if (!best.kind) {
        best=blocked_only; best_block=fallback_block; best_item=fallback_item;
    }
    if (!best.kind) return 0;
    fd_apply_choice(best,FD_PICK_ROUTE);
    fd_choose_block(best_block,(FdMouth){VISION_NONE,0,0},1,best_item);
    return 1;
}

static uint8_t fd_check_chase_mouth(void)
{
    FdMouth mouth;
    if (!mission.lower_ready) return 0;
    mouth=fd_mouth(&vision.lower);
    if (!mouth.count) return 0;
    if (fd_legal_mouth_cargo(mouth.count,mouth.kinds)) {
        if (fd_adopt_mouth_cargo()) return 1;
        if (fd_cargo_matches(mouth.count,mouth.kinds)) {
            mission.encounter.action=FD_NO_OPTION;
            fd_close_claw();
            return 1;
        }
        if (mission.recovery!=FD_RECOVERY_ADVANCE) return 0;
    }
    mission.encounter.action=FD_NO_OPTION;
    fd_start_recovery(FD_ADVANCE_WRONG_CARGO);
    task_set_claw(FD_EMPTY_CLAW_DEG);
    fd_begin_reverse_leg();
    mission.recovery=FD_RECOVERY_ADVANCE_BACK;
    fd_recover();
    return 1;
}

/* A close target can leave the upper image before it reaches the claw. */
static void fd_advance_after_loss(void)
{
    if (fd_check_chase_mouth()) return;
    if (fd_body(fd_car(),mission.retreat_origin,mission.retreat_yaw).y>=FD_PICKUP_ADVANCE_CM) {
        fd_reselect_after_advance(FD_ADVANCE_NO_CARGO);
        return;
    }
    mission.waiting=0;
    fd_plan(FD_NEXT_POINT,fd_at(mission.retreat_origin,mission.retreat_yaw,0,FD_PICKUP_ADVANCE_CM),mission.selected);
    fd_drive(TASK_DEFAULT_SPEED_CM_S,0,0);
}

static void fd_select_weighted(void)
{
    const FdChoice choice=fd_best_choice(0);
    if (!task_info.outside_frames) fd_wait(FD_UNCERTAIN_LOAD);
    else if (choice.kind) {
        mission.encounter.action=FD_NO_OPTION;
        fd_decision(FD_PICK_ROUTE,no_choice,choice);
        fd_apply_choice(choice,FD_PICK_ROUTE);
    } else if (!fd_pick_blocked_target()) {
        mission.encounter.action=FD_NO_OPTION;
        mission.mouth_reselect=0;
        fd_relocate_search(fd_car());
    }
}

static void fd_run(void)
{
    FdPoint here;
    FdTarget live=no_target,blocked_match=no_target;
    mission.now=HAL_GetTick();
    if (mission.outcome!=FD_RUNNING) { fd_stop(); return; }
    if (mission.now-mission.started>=FD_ROUND_MS) {
        fd_end(FD_PROTECTED,FD_TIMEOUT); return;
    }
    if (!field_map.heading_valid || !imu_fresh(mission.now) || field_map.epoch!=mission.epoch) {
        fd_end(FD_PROTECTED,FD_POSITION_LOST); return;
    }
    mission.evidence=0;
    fd_upper();
    if (fd_handle_blue_mouth()) return;
    if (mission.stage==FD_INSERT) { fd_insert(); return; }
    first_delivery_observe_lower();
    if (mission.upper_ready) mission.evidence|=FD_E_UPPER;
    if (mission.lower_ready) mission.evidence|=FD_E_LOWER;
    if (fd_startup_stage(mission.stage)) { fd_run_startup(); return; }
    if (mission.stage==FD_CHASE && mission.recovery==FD_RECOVERY_ADVANCE) { fd_advance_after_loss(); return; }
    if (mission.stage==FD_RECOVER && mission.recovery==FD_RECOVERY_ADVANCE_BACK) { fd_recover(); return; }
    if (mission.stage==FD_CHASE && mission.origin && fd_check_chase_mouth()) return;
    if (mission.deferred_route_count) fd_update_deferred_routes();
    if (mission.stage==FD_ADVANCE_RESELECT) {
        if (!fd_adopt_mouth_cargo()) fd_select_weighted();
        return;
    }
    if (mission.stage==FD_RETREAT) { fd_retreat(); return; }
    if (mission.stage==FD_TURN) { fd_turn_home(); return; }
    if (mission.stage==FD_SWING) { fd_run_swing(); return; }
    if (mission.stage==FD_PILE_CLEAR) { fd_run_pile_clear(); return; }
    if (mission.stage==FD_RECOVER && mission.mouth_reverse.cause) {
        fd_recover_wrong_mouth();
        return;
    }
    if (mission.stage==FD_LOAD && mission.grip_pending) {
        fd_finish_grip();
        return;
    }
    if (mission.stage==FD_RECOVER && mission.orange_recheck) { fd_recheck_orange(); return; }
    if (mission.encounter.defer && mission.new_upper &&
        (fd_seen_clear(mission.encounter.block.p,mission.encounter.block.kind) ||
         (fd_dist(fd_car(),mission.encounter.entry)>FD_DETOUR_OFFSET_CM &&
          fd_block_progress(fd_car(),mission.encounter.goal,mission.encounter.block.p,
                            mission.encounter.block.kind)==FLT_MAX))) {
        mission.encounter.defer=0;
        mission.encounter.tried=0;
    }
    /* Both checks consume the same upper exposure and the same detection.
     * The pointer is local to this control cycle; array slots can change next frame. */
    const uint8_t can_advance=mission.stage==FD_CHASE && (mission.chase_forward || mission.pickup_locked) &&
        mission.recovery==FD_RECOVERY_IDLE && mission.upper_ready && !task_info.inside_frames;
    if ((mission.lower_ready || can_advance) && (mission.stage==FD_CHASE || mission.stage==FD_APPROACH ||
        (mission.stage==FD_LOAD && !mission.grip_pending)))
        live=fd_select_live(&blocked_match);
    if (mission.recovery==FD_RECOVERY_DROP_FIND && !live.object && !mission.blocked_blue) {
        fd_stop();
        if (mission.now-mission.entered>=FD_RECOVERY_RECHECK_MS) fd_abandon_lost_target(FD_PICKUP_REACQUIRE);
        return;
    }
    if (can_advance && !live.object && !blocked_match.object) {
        mission.retreat_origin=fd_car();
        mission.retreat_yaw=field_map.robot.yaw;
        fd_state(FD_CHASE,FD_ADVANCE_FORWARD);
        mission.recovery=FD_RECOVERY_ADVANCE;
        fd_advance_after_loss();
        return;
    }
    if (fd_adopt_mouth_cargo()) return;
    if (mission.trip>1 && mission.lower_ready && mission.new_upper &&
        (mission.stage==FD_CHASE || mission.stage==FD_APPROACH))
        fd_refresh_partner(live.object?live:blocked_match);
    if (fd_handle_block(live.object?live:blocked_match)) return;
    if (mission.blocked_blue) { fd_wait(FD_BLUE_MOUTH); return; }
    if (mission.target_kind!=VISION_BLACK && !mission.loaded &&
        !mission.grip_pending && mission.origin && mission.lower_ready &&
        mission.stage>=FD_SELECT && mission.stage<=FD_ABANDON && mission.stage!=FD_LOAD) {
        FdMouth mouth=fd_mouth(&vision.lower);
        if (mouth.count>1 && fd_cargo_matches(mouth.count,mouth.kinds)) {
            mission.encounter.action=FD_NO_OPTION;
            fd_close_claw();
            return;
        }
    }
    if (fd_start_wrong_mouth_recovery()) return;
    here=fd_car();
    if (!mission.loaded && !mission.grip_pending && !mission.lower_ready) {
        fd_wait(FD_LOWER_WAIT); return;
    }
    if (mission.stage==FD_RECOVER) { fd_recover(); return; }
    if (mission.stage==FD_CHASE && fd_chase_clear_mouth(here,live)) return;
    if (mission.reason==FD_ROUTE_RECHECK && mission.upper_ready && !mission.new_upper) {
        fd_stop();
        return;
    }
    if (!mission.loaded && mission.stage!=FD_LOAD &&
        !task_info.inside_frames && !task_info.outside_frames) { fd_wait(FD_UNCERTAIN_LOAD); return; }
    if (mission.reason==FD_BLUE_MOUTH || mission.reason==FD_LOWER_WAIT ||
        (mission.reason==FD_UNCERTAIN_LOAD && task_info.outside_frames))
        mission.waiting=0;
    switch (mission.stage) {
    case FD_INIT:
        if (!task_info.outside_frames) fd_wait(FD_UNCERTAIN_LOAD);
        else fd_state(FD_SELECT,FD_BEGIN);
        break;
    case FD_SELECT: {
        mission.old_empty=0;
        fd_select_weighted();
        break;
    }
    case FD_APPROACH: fd_approach(live,blocked_match); break;
    case FD_CHASE:
        if (!fd_replace_choice(live.object || mission.target_switches<FD_MAX_TARGET_SWITCHES?live:blocked_match))
            fd_chase(live);
        break;
    case FD_LOAD:
        if (task_info.inside_frames) {
            fd_close_claw();
        } else if (mission.now-mission.entered>=FD_WAIT) {
            if (mission.failed_pickup_count<FD_OMIT)
                mission.failed_pickups[mission.failed_pickup_count++]=mission.target_lock;
            fd_state(FD_ABANDON,FD_UNCERTAIN_LOAD);
        }
        break;
    case FD_ABANDON:
        if (task_info.inside_frames) {
            fd_close_claw();
        } else if (!task_info.outside_frames) {
            fd_wait(FD_UNCERTAIN_LOAD);
        } else {
            if (!fd_route_deferred(mission.target_kind,mission.selected,mission.target_lock.track)) fd_omit_current();
            fd_state(FD_SELECT,mission.reason);
        }
        break;
    case FD_ALIGN:
        if (fd_lower_window_after(mission.entered) && fd_empty_lower_window()) {
            fd_start_recovery(FD_RECOVER_REVERSE);
            fd_recover();
        } else if (mission.reason==FD_BLACK_CARRY_ADVANCE) fd_black_carry_advance();
        else fd_align();
        break;
    case FD_SEARCH: fd_search_round(here); break;
    }
}

uint8_t first_delivery_start(uint8_t source)
{
    const uint32_t now=HAL_GetTick();
    if (mission.owns || hui_ku_controls() || Motor_DriveEnabled() || task_info.held_kind!=VISION_NONE ||
        (step!=0 && step!=51 && step!=90 && step!=99 && step!=66) || !hui_log_begin_first(now))
        return HUI_START_BUSY;
    memset(&mission,0,sizeof(mission));
    mission.encounter.action=FD_NO_OPTION;
    mission.owns=1; mission.now=mission.started=mission.entered=now;
    mission.stage=FD_START_CENTER; mission.reason=FD_START_TO_CENTER;
    mission.source=source; mission.epoch=field_map.epoch;
    mission.trip=1;
    mission.target_kind=VISION_GREEN;
    fd_choose_zone(VISION_GREEN);
    mission.dock_age=UINT32_MAX;
    goto_target.valid=0;
    task_prepare();
    step=fd_public_stage(mission.stage);
    fd_record(FIRST_LOG_START,0);
    return 0;
}

uint8_t first_delivery_controls(void) { return mission.owns; }

void first_delivery_update(void)
{
    mission.plan=(FdPlan){{0,0},{0,0},0,FD_NEXT_NONE};
    mission.phase_changed=mission.motion_written=0;
    fd_run();
    /* Check after replanning, including branches that returned without selecting a route. */
    if (mission.outcome==FD_RUNNING && (mission.stage==FD_APPROACH || mission.stage==FD_CHASE) &&
        mission.reason==FD_ROUTE_RECHECK && mission.now-mission.route_recheck_since>=FD_ROUTE_RECHECK_MS) {
        if (mission.encounter.action==FD_BYPASS) {
            mission.block_found=mission.encounter.block.kind!=VISION_NONE;
            mission.block_kind=mission.encounter.block.kind;
            mission.blocked=mission.encounter.block.p;
        }
        fd_defer_current_route(no_target);
        mission.encounter.action=FD_NO_OPTION;
        fd_state(FD_SELECT,FD_ROUTE_RECHECK_TIMEOUT);
        fd_stop();
        fd_plan(FD_NEXT_NONE,mission.selected,mission.selected);
    }
    /* A phase that did not take ownership of motion must leave no old command. */
    if (mission.phase_changed && !mission.motion_written) fd_stop();
    if (mission.outcome==FD_RUNNING &&
        (mission.logged_target_track!=mission.target_lock.track ||
         mission.logged_target_kind!=mission.target_kind ||
         mission.logged_pickup_locked!=mission.pickup_locked)) {
        struct {
            uint32_t track,epoch;
            float x,y;
            uint8_t kind,locked,reserved[2];
        } row={mission.target_lock.track,field_map.epoch,mission.selected.x,mission.selected.y,
               mission.target_kind,mission.pickup_locked,{0,0}};
        mission.logged_target_track=row.track;
        mission.logged_target_kind=row.kind;
        mission.logged_pickup_locked=row.locked;
        hui_log_record(FIRST_LOG_TARGET,mission.now,&row,sizeof(row));
    }
    fd_send_plan();
}

void first_delivery_stop(uint8_t source)
{
    if (!mission.owns) return;
    mission.now=HAL_GetTick();
    mission.stop_source=source;
    if (mission.outcome==FD_RUNNING) fd_end(FD_INTERRUPTED,FD_KEY4_STOP);
    mission.owns=0;
}

