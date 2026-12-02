#include "first_delivery.h"
#include "decode_move.h"
#include "faraway.h"
#include "field_map.h"
#include "hui_ku.h"
#include "imu.h"
#include "key.h"
#include "motor.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define FD_RAD (3.14159265358979323846f/180.0f)
#define FD_VOTES 3U
#define FD_LOWER_AGE_MS 300U
#define FD_WAIT 3000U
#define FD_BLUES 16U
#define FD_OMIT 12U
#define FD_TARGET_MATCH_CM 14.0f
#define FD_APPROACH_MATCH_CM 25.0f
#define FD_APPROACH_WAIT_MS 500U
#define FD_APPROACH_YAW_KP 2.5f
#define FD_PICKUP_FORWARD_CM 1.0f
#define FD_GRIP_WAIT_MS 300U
#define FD_GRIP_EMPTY_VOTES 2U
#define FD_EMPTY_CLAW_DEG 50
#define FD_LOADED_CLAW_DEG 130
#define FD_RETREAT_SPEED_CM_S 50.0f
#define FD_INSERT_CM 36.0f
#define FD_INSERT_MAP_CM 30.0f
#define FD_INSERT_HEADING_KP 1.0f /* Wheel speed correction in cm/s per degree. */
/* Prototype clearances in cm. Survey the open guide, load and coast before
 * qualifying these envelopes on the field. Origin is the four-wheel centre. */
#define FD_HALF_WIDTH 13.0f
#define FD_NOSE 19.0f
#define FD_LOAD_NOSE 24.0f
#define FD_REAR 16.0f
#define FD_PAD 1.0f
#define FD_PATH_HALF_CM 5.0f
#define FD_DETOUR_OFFSET_CM 12.0f
#define FD_BRAKE 4.0f
#define FD_BAY_HALF_WIDTH 33.0f
#define FD_BAY_DEPTH 36.0f
#define FD_ROUND_MS 180000U
#define FD_SCAN_MS 8500U
#define FD_RESELECT_RATIO 1.20f
#define FD_PICKUP_LOCK_CM 25.0f
#define FD_ENDGAME_S 30.0f
#define FD_DOCK_ESTIMATE_S 3.0f
#define FD_EXIT_CM 35.0f
#define FD_RECOVERY_CM 15.0f
#define FD_MOUTH_STOP_CM_S 2.0f
#define FD_REACQUIRE_TURN_DPS 120.0f

enum {
    FD_BEGIN, FD_PICK_ROUTE, FD_VISIBLE_OBJECT, FD_VERIFY_LOAD, FD_ONE_OBJECT,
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
    FD_REACQUIRE_LEFT=59, FD_REACQUIRE_RIGHT, FD_REACQUIRE_CENTRE,
    FD_GRIP_RECHECK, FD_GRIP_RECHECK_EMPTY,
    FD_MOUTH_WRONG_COLOR, FD_MOUTH_MULTIPLE, FD_CLEAR_MOUTH_BACK,
    FD_CLEAR_MOUTH_WAIT, FD_CLEAR_MOUTH_DONE
};
enum { FD_RUNNING, FD_SUCCESS, FD_PROTECTED, FD_INTERRUPTED=4 };
enum { FD_NO_PATH, FD_DIRECT, FD_LEFT, FD_RIGHT, FD_SWITCH };
enum { FD_NEXT_NONE, FD_NEXT_OBJECT, FD_NEXT_POINT, FD_NEXT_BAY, FD_NEXT_INSERT };
enum { FD_RECOVERY_IDLE, FD_RECOVERY_BACK, FD_RECOVERY_RECHECK, FD_RECOVERY_FIND,
       FD_RECOVERY_OPEN, FD_RECOVERY_SETTLE };
enum { FD_MOUTH_IDLE, FD_MOUTH_SIDESTEP, FD_MOUTH_CHECK };
enum { FD_MOUTH_ENTER, FD_MOUTH_LEG_START, FD_MOUTH_LEG_STOP, FD_MOUTH_REVIEW, FD_MOUTH_INTERRUPTED };
enum { FD_E_LOWER=1, FD_E_UPPER=2, FD_E_BOX_CENTRES=4, FD_E_BLUE_XY=512 };
enum { FD_LOWER_NO_VOTE, FD_LOWER_MATCH, FD_LOWER_EMPTY };
enum { FD_LOWER_IN_ROI=16, FD_LOWER_IN_ZONE=32, FD_LOWER_HAS_XY=64, FD_LOWER_RANGE_VALID=128 };

typedef struct { float x,y; } FdPoint;
typedef struct { FdPoint p; uint8_t misses; } FdBlue;
typedef struct { FdPoint waypoint; float length; uint8_t mode; } FdRoute;
typedef struct { FdPoint world; const VisionObject *object; float range; uint32_t track; } FdTarget;
typedef struct { FdPoint point; uint32_t track; } FdPickupTarget;
typedef struct { FdPoint next,goal; uint8_t stage,kind; } FdPlan;
typedef struct { VisionKind kind; uint16_t kinds; uint8_t count; } FdMouth;
typedef struct { int16_t x_cm,y_cm; uint8_t flags; } FdLowerObject;
typedef struct {
    uint32_t observed_ms,frame;
    uint8_t kind,count;
    FdLowerObject objects[VISION_MAX_OBJECTS];
} FdLowerSample;
typedef struct {
    FdPoint point;
    float seconds, probability, weight, outbound_cm, return_cm;
    uint32_t frame;
    uint8_t kind, zone, origin, route, return_route, value;
} FdChoice;
static const FdChoice no_choice;
typedef struct {
    uint32_t from,stage,reason,outcome,source,stop_source,team,substage,route,cargo,evidence;
    uint32_t upper_frame,lower_frame,upper_age_ms,lower_age_ms,dock_age_ms,origin,release_state,dock_frame;
    float x,y,yaw,green_x,green_y,blue_right,blue_forward,dock_error,vision_bearing;
    uint8_t trip_low,target_kind,zone_kind,released_low;
    uint8_t record_version,trip_high,released_high,reserved;
} FdLog;

static struct {
    uint8_t owns,stage,reason,outcome,source,stop_source,route,loaded,origin,release_state;
    uint8_t blocked_blue,unknown_blue,upper_seen,lower_seen,upper_ready,lower_ready;
    uint8_t new_upper,lower_count,lower_clear,old_empty;
    FdLowerSample lower_samples[FD_VOTES];
    uint8_t chase_forward,failed_pickup_count,approach_aimed;
    uint16_t trip,released_count;
    uint8_t pickup_locked,seen_alternative,grip_pending;
    uint8_t mouth_phase,mouth_reselect;
    uint8_t recovery,reacquire_turn;
    struct {
        uint32_t opened_at,stop_frame,stop_encoder_tick;
        uint16_t segment;
        uint8_t cause;
    } mouth_reverse;
    uint8_t omitted_kind[FD_OMIT];
    VisionKind target_kind;
    FdChoice alternative;
    uint8_t blue_count,omitted_count,block_found,recorded_substage,recorded_route,waiting,dock_active,filter_blocked,via_mode;
    VisionKind block_kind;
    FdPlan plan, sent_plan;
    uint32_t plan_tick;
    uint32_t started,entered,epoch,now,upper_frame,lower_frame,wait_since,dock_age,dock_frame;
    uint32_t approach_aim_at,recheck_since,grip_started,mouth_checked_after;
    uint32_t evidence;
    FdPoint goal,selected,approach,blocked,insert_origin,retreat_origin,via,via_goal;
    FdPoint chase_from,mouth_waypoint;
    FdPickupTarget target_lock,failed_pickups[FD_OMIT];
    float chase_progress;
    FdPoint omitted[FD_OMIT];
    FdBlue blue[FD_BLUES];
    FieldPose exposure;
    float dock_error,vision_bearing,insert_yaw,insert_imu_yaw,retreat_yaw,search_yaw;
    VisionKind zone_kind;
} mission;

static uint8_t fd_public_stage(uint8_t stage)
{
    if (stage==FD_RECOVER) return FD_RECOVER;
    return mission.trip>1 && stage>=FD_SELECT ? (uint8_t)(stage-FD_SELECT+201U) : stage;
}

static void fd_log_lower(void);
static void fd_log_mouth_reverse(uint8_t event,const FdMouth *mouth);

static void fd_choose_zone(VisionKind kind)
{
    HuiKuZone zone=hui_ku_zone(kind==VISION_ORANGE);
    mission.goal=(FdPoint){zone.gx,zone.gy};
    mission.zone_kind=zone.kind;
}

static float fd_dist(FdPoint a,FdPoint b) { return hypotf(a.x-b.x,a.y-b.y); }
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

static void fd_stop(void)
{
    mission.chase_forward=0;
    if (Motor_DriveEnabled()) Motor_SetDriveEnabled(0);
}

static void fd_drive(float forward,float right,float turn)
{
    Motor_SetDriveEnabled(1);
    body_move(forward,right,turn);
}

static void fd_insert_drive(void)
{
    float correction=FD_INSERT_HEADING_KP*fd_wrap(mission.insert_imu_yaw-angle_imu)/FD_RAD;
    const float front_speed=15.0f;
    const float rear_speed=TASK_DEFAULT_SPEED_CM_S;
    Motor_SetDriveEnabled(1);
    Motor_SetWheelSpeedCmS(front_speed-correction,front_speed+correction,
                          rear_speed+correction,rear_speed-correction);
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

static void fd_record(uint8_t kind,uint8_t from)
{
    const uint8_t has_blue=mission.block_found && mission.block_kind==VISION_BLUE;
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
    if (mission.reason==FD_UNCERTAIN_LOAD || mission.reason==FD_LOWER_WAIT ||
        mission.reason==FD_BLUE_MOUTH || mission.reason==FD_GRIP_CLOSING ||
        mission.reason==FD_MOUTH_AVOID || mission.reason==FD_MOUTH_RECHECK ||
        mission.reason==FD_MOUTH_RESELECT || mission.reason==FD_PICKUP_REVERSE ||
        mission.reason==FD_RECOVER_REVERSE || mission.reason==FD_RECOVER_LOOK ||
        mission.reason==FD_RECOVER_EMPTY || mission.reason==FD_RECOVER_RESUME ||
        mission.reason==FD_GRIP_RECHECK || mission.reason==FD_GRIP_RECHECK_EMPTY) fd_log_lower();
    hui_log_record(kind,mission.now,&row,sizeof(row));
    mission.recorded_substage=(uint8_t)row.substage;
    mission.recorded_route=mission.route;
}

static void fd_state(uint8_t stage,uint8_t reason)
{
    uint8_t old=mission.stage,previous=mission.reason;
    if (stage!=old) {
        fd_stop(); mission.entered=mission.now; mission.waiting=0;
        mission.via_mode=0; mission.approach_aimed=0; mission.mouth_phase=FD_MOUTH_IDLE;
        mission.recovery=FD_RECOVERY_IDLE;
        mission.mouth_reverse.cause=0;
    }
    mission.stage=stage;
    step=fd_public_stage(stage);
    mission.reason=reason;
    if (old!=stage || previous!=reason || mission.recorded_route!=mission.route ||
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
    if (mission.now-mission.wait_since>=FD_WAIT)
        fd_end(FD_PROTECTED,reason);
}

static uint8_t fd_world(const VisionObject *v,FdPoint *world)
{
    float right,forward;
    if (!v->position_present) return 0;
    field_map_camera_to_body(v->x_mm*.1f,v->y_mm*.1f,&right,&forward);
    *world=fd_at((FdPoint){mission.exposure.x,mission.exposure.y},mission.exposure.yaw,right,forward);
    return 1;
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

static void fd_keep_blue(FdPoint p)
{
    unsigned i;
    for (i=0;i<mission.blue_count;++i) {
        if (fd_dist(p,mission.blue[i].p)<=10) {
            mission.blue[i]=(FdBlue){p,0};
            return;
        }
    }
    if (mission.blue_count<FD_BLUES) mission.blue[mission.blue_count++]=(FdBlue){p,0};
    else mission.unknown_blue=FD_VOTES;
}

static void fd_upper(void)
{
    const VisionObservation *o=&vision.upper;
    uint8_t unknown=0;
    unsigned i;
    mission.upper_ready=fd_fresh(o,mission.now,400) &&
        field_map_pose_at(o->updated_ms-o->age_ms,&mission.exposure);
    mission.new_upper=mission.upper_ready && (!mission.upper_seen || mission.upper_frame!=o->frame_id);
    if (!mission.new_upper) return;
    mission.upper_seen=1;
    mission.upper_frame=o->frame_id;
    for (i=0;i<o->count;++i) {
        FdPoint p;
        if (o->objects[i].kind!=VISION_BLUE) continue;
        if (fd_world(&o->objects[i],&p)) fd_keep_blue(p);
        else unknown=1;
    }
    if (unknown) mission.unknown_blue=FD_VOTES;
    else if (mission.unknown_blue && mission.blue_count<FD_BLUES) --mission.unknown_blue;
    for (i=0;i<mission.blue_count;) {
        FdBlue *b=&mission.blue[i];
        b->misses=fd_seen_clear(b->p,VISION_BLUE)?(uint8_t)(b->misses+1U):0U;
        if (b->misses>=FD_VOTES) *b=mission.blue[--mission.blue_count];
        else ++i;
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

static void fd_save_lower(FdLowerSample *sample,const VisionObservation *o,VisionKind kind)
{
    unsigned i;
    sample->observed_ms=o->updated_ms-o->age_ms;
    sample->frame=o->frame_id;
    sample->kind=(uint8_t)kind;
    sample->count=o->count;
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

static uint8_t fd_lower_vote(const FdLowerSample *sample,uint32_t now)
{
    if (now-sample->observed_ms>FD_LOWER_AGE_MS ||
        (mission.grip_pending &&
         (int32_t)(sample->observed_ms-(mission.grip_started+FD_GRIP_WAIT_MS))<=0) ||
        (mission.recovery==FD_RECOVERY_RECHECK &&
         (int32_t)(sample->observed_ms-mission.recheck_since)<=0)) return FD_LOWER_NO_VOTE;
    if (sample->kind==VISION_NONE) {
        if (mission.stage==FD_ALIGN && (int32_t)(sample->observed_ms-mission.entered)<=0)
            return FD_LOWER_NO_VOTE;
        return FD_LOWER_EMPTY;
    }
    return sample->kind==mission.target_kind?FD_LOWER_MATCH:FD_LOWER_NO_VOTE;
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
    uint8_t data[20U+FD_VOTES*(12U+5U*VISION_MAX_OBJECTS)],*p=data;
    /* Blue clears the voting window. Preserve that observation for diagnosis. */
    if (!count && mission.lower_ready && mission.blocked_blue) {
        fd_save_lower(&latest,o,fd_mouth(o).kind);
        samples=&latest; count=1; in_window=0;
    }
    header.count=count;
    memcpy(p,&header,sizeof(header)); p+=sizeof(header);
    for (i=0;i<count;++i) {
        const FdLowerSample *sample=&samples[i];
        const uint32_t age=mission.now-sample->observed_ms;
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
    hui_log_record(FIRST_LOG_LOWER,mission.now,data,(uint8_t)(p-data));
}

void first_delivery_observe_lower(void)
{
    const VisionObservation *o=&vision.lower;
    uint32_t now=HAL_GetTick();
    unsigned i;
    if (!mission.owns || mission.outcome!=FD_RUNNING) return;
    mission.lower_ready=fd_fresh(o,now,FD_LOWER_AGE_MS);
    if (!mission.lower_ready) {
        mission.lower_count=mission.lower_clear=0;
    } else if (!mission.lower_seen || mission.lower_frame!=o->frame_id) {
        VisionKind kind=fd_mouth(o).kind;
        mission.lower_seen=1;
        mission.lower_frame=o->frame_id;
        if (kind==VISION_BLUE) {
            mission.blocked_blue=1;
            mission.lower_clear=0;
            mission.lower_count=0;
        } else {
            if (mission.blocked_blue) {
                if (kind!=VISION_NONE && kind!=mission.target_kind) mission.lower_clear=0;
                else if (++mission.lower_clear>=FD_VOTES) mission.blocked_blue=0;
            }
            if (mission.lower_count==FD_VOTES) {
                memmove(mission.lower_samples,mission.lower_samples+1,
                        (FD_VOTES-1U)*sizeof(mission.lower_samples[0]));
                --mission.lower_count;
            }
            fd_save_lower(&mission.lower_samples[mission.lower_count++],o,kind);
        }
    }
    task_info.inside_frames=task_info.outside_frames=0;
    for (i=0;i<mission.lower_count;++i) {
        uint8_t vote=fd_lower_vote(&mission.lower_samples[i],now);
        if (vote==FD_LOWER_MATCH) ++task_info.inside_frames;
        else if (vote==FD_LOWER_EMPTY) ++task_info.outside_frames;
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

static float fd_block_progress(FdPoint a,FdPoint b,FdPoint p)
{
    float dx=b.x-a.x,dy=b.y-a.y,span=dx*dx+dy*dy;
    float u=span>.0001f?((p.x-a.x)*dx+(p.y-a.y)*dy)/span:0;
    float x,y;
    u=fminf(1,fmaxf(0,u));
    x=p.x-a.x-u*dx; y=p.y-a.y-u*dy;
    return x*x+y*y<=FD_PATH_HALF_CM*FD_PATH_HALF_CM?u:FLT_MAX;
}

static float fd_blue_progress(FdPoint a,FdPoint b)
{
    float best=FLT_MAX;
    unsigned i;
    for (i=0;i<mission.blue_count;++i) {
        FdPoint p=mission.blue[i].p;
        float u=fd_block_progress(a,b,p);
        if (u>=best) continue;
        best=u; mission.blocked=p; mission.block_kind=VISION_BLUE;
    }
    return best;
}

static uint8_t fd_block_in_segment(FdPoint a,FdPoint b,uint8_t loaded,const FdPoint *target)
{
    const VisionObservation *o=&vision.upper;
    float best=fd_blue_progress(a,b);
    unsigned i;
    if (mission.upper_ready) {
        for (i=0;i<o->count;++i) {
            const VisionObject *v=&o->objects[i];
            FdPoint p;
            float u;
            if (v->kind<VISION_GREEN || v->kind>=VISION_BLUE || v->in_roi || !fd_world(v,&p)) continue;
            if (target && fd_dist(p,*target)<=.2f) continue;
            if (loaded && mission.loaded && v->kind==mission.target_kind) {
                FdPoint local=fd_body(p,fd_car(),field_map.robot.yaw);
                if (local.y>=0 && local.y<=FD_LOAD_NOSE && fabsf(local.x)<=FD_PATH_HALF_CM)
                    continue;
            }
            u=fd_block_progress(a,b,p);
            if (u>=best) continue;
            best=u; mission.blocked=p; mission.block_kind=v->kind;
        }
    }
    if (best==FLT_MAX) return 0;
    mission.block_found=1;
    return 1;
}

static uint8_t fd_bay_in_segment(FdPoint a,FdPoint b)
{
    return fd_box(a,b,150-FD_BAY_HALF_WIDTH,150+FD_BAY_HALF_WIDTH,0,FD_BAY_DEPTH) ||
           fd_box(a,b,150-FD_BAY_HALF_WIDTH,150+FD_BAY_HALF_WIDTH,300-FD_BAY_DEPTH,300);
}

static uint8_t fd_leg_with_margin(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
                                  const FdPoint *target,float margin)
{
    float dx=b.x-a.x,dy=b.y-a.y,length=hypotf(dx,dy),radius=fd_radius(loaded);
    float s=fabsf(sinf(yaw)),c=fabsf(cosf(yaw)),reach=fmaxf(FD_REAR,loaded?FD_LOAD_NOSE:FD_NOSE);
    float mx=turning?radius:FD_HALF_WIDTH*c+reach*s+FD_PAD;
    float my=turning?radius:FD_HALF_WIDTH*s+reach*c+FD_PAD;
    if (length>0.01f && margin>0) {
        dx*=1.0f+margin/length; dy*=1.0f+margin/length;
        b=(FdPoint){a.x+dx,a.y+dy};
    }
    if (fminf(a.x,b.x)<mx || fmaxf(a.x,b.x)>300-mx || fminf(a.y,b.y)<my || fmaxf(a.y,b.y)>300-my)
        return 0;
    if (fd_bay_in_segment(a,b)) return 0;
    return !mission.unknown_blue && !fd_block_in_segment(a,b,loaded,target);
}

static uint8_t fd_leg(FdPoint a,FdPoint b,uint8_t loaded,float yaw,uint8_t turning,
                      const FdPoint *target)
{
    return fd_leg_with_margin(a,b,loaded,yaw,turning,target,FD_BRAKE);
}

static FdRoute fd_route(FdPoint a,FdPoint goal,uint8_t loaded,const FdPoint *target,float goal_margin)
{
    FdRoute best={{0,0},FLT_MAX,FD_NO_PATH};
    float yaw=field_map.robot.yaw,dist=fd_dist(a,goal);
    FdPoint dir,block;
    VisionKind block_kind;
    int side;
    mission.block_found=0;
    if (fd_leg_with_margin(a,goal,loaded,yaw,0,target,goal_margin))
        return (FdRoute){goal,dist,FD_DIRECT};
    if (!mission.block_found || dist<1) return best;
    block=mission.blocked; block_kind=mission.block_kind;
    dir=(FdPoint){(goal.x-a.x)/dist,(goal.y-a.y)/dist};
    for (side=-1;side<=1;side+=2) {
        FdPoint p={block.x+dir.y*FD_DETOUR_OFFSET_CM*side,
                   block.y-dir.x*FD_DETOUR_OFFSET_CM*side};
        float via=fd_dist(a,p)+fd_dist(p,goal);
        if (via<best.length && fd_leg(a,p,loaded,yaw,0,target) &&
            fd_leg_with_margin(p,goal,loaded,yaw,0,target,goal_margin))
            best=(FdRoute){p,via,side<0?FD_LEFT:FD_RIGHT};
    }
    mission.block_found=1; mission.blocked=block; mission.block_kind=block_kind;
    return best;
}

/* Keep detours stable while the checked two-leg path remains usable. */
static FdRoute fd_motion_route(FdPoint destination,uint8_t loaded,const FdPoint *target,float goal_margin)
{
    FdPoint here=fd_car();
    float yaw=field_map.robot.yaw;
    FdRoute path;
    mission.block_found=0;
    if (fd_leg_with_margin(here,destination,loaded,yaw,0,target,goal_margin)) {
        mission.via_mode=0;
        return (FdRoute){destination,fd_dist(here,destination),FD_DIRECT};
    }
    if (mission.via_mode && fd_dist(destination,mission.via_goal)<1 &&
        fd_dist(here,mission.via)>2 && fd_leg(here,mission.via,loaded,yaw,0,target) &&
        fd_leg_with_margin(mission.via,destination,loaded,yaw,0,target,goal_margin))
        return (FdRoute){mission.via,fd_dist(here,mission.via)+fd_dist(mission.via,destination),mission.via_mode};

    path=fd_route(here,destination,loaded,target,goal_margin);
    mission.via_mode=path.mode;
    mission.via=path.waypoint;
    mission.via_goal=destination;
    return path;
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

static FdTarget fd_live_target(void)
{
    const VisionObservation *o=&vision.upper;
    FdTarget best={{0,0},0,FLT_MAX,0};
    float best_score=FLT_MAX;
    unsigned i;
    if (!mission.upper_ready) return best;
    for (i=0;i<o->count;++i) {
        const VisionObject *v=&o->objects[i];
        float range=v->distance_mm*.1f,score;
        uint32_t track;
        FdPoint p;
        if (v->kind!=mission.target_kind || v->in_safety_zone || v->object_inside ||
            v->in_roi || !v->angle_present ||
            !(range>0 && range<=MATERIAL_SECTOR_MAX_CM && fabsf(v->angle)<MATERIAL_SECTOR_HALF_DEG) ||
            !fd_world(v,&p) || !fd_field_object(p)) continue;
        track=field_map.aligned && field_map.frame==o->frame_id && i<field_map.count &&
              field_map.points[i].present?field_map.points[i].track_id:0;
        if (fd_pickup_failed(p,track)) continue;
        if (mission.recovery==FD_RECOVERY_FIND) {
            if (fd_dist(p,mission.selected)>FD_APPROACH_MATCH_CM) continue;
        } else if (mission.trip>1 && !mission.pickup_locked) {
            FdRoute path=fd_route(fd_car(),p,0,&p,0);
            if (!path.mode) continue;
        } else if (mission.stage==FD_CHASE && mission.target_lock.track && track) {
            if (track!=mission.target_lock.track) continue;
        } else if (mission.stage!=FD_SEARCH &&
                   fd_dist(p,mission.stage==FD_CHASE?mission.target_lock.point:mission.selected)>
                   (mission.stage==FD_APPROACH?FD_APPROACH_MATCH_CM:FD_TARGET_MATCH_CM))
            continue;
        score=mission.stage==FD_SEARCH || (mission.trip>1 && !mission.pickup_locked)?
              range:fd_dist(p,mission.selected);
        if (score<best_score) {
            best_score=score;
            best=(FdTarget){p,v,range,track};
        }
    }
    return best;
}

static uint8_t fd_select(void)
{
    FdPoint here=fd_car();
    float best=FLT_MAX;
    unsigned i,j;
    for (i=0;i<field_material_map.count;++i) {
        const FieldMaterial *m=&field_material_map.points[i];
        FdPoint p={m->x,m->y},approach;
        FdRoute out,back;
        float cost,factor;
        uint8_t live=i>=field_material_map.first_current && mission.upper_ready &&
                     field_material_map.frame==vision.upper.frame_id;
        if (m->kind!=VISION_GREEN || m->in_safety_zone || !fd_field_object(p) ||
            fd_pickup_failed(p,0)) continue;
        for (j=0;j<mission.omitted_count;++j) if (fd_dist(p,mission.omitted[j])<14) break;
        if (j<mission.omitted_count && !live) continue;
        factor=fminf(1,26/fmaxf(.01f,fd_dist(here,p)));
        approach=(FdPoint){p.x+(here.x-p.x)*factor,p.y+(here.y-p.y)*factor};
        out=fd_route(here,p,0,&p,FD_BRAKE);
        if (!out.mode) continue;
        back=fd_route(p,mission.goal,1,&p,FD_BRAKE);
        if (!back.mode) continue;
        cost=(out.length+back.length)/TASK_DEFAULT_SPEED_CM_S;
        if (cost>=best) continue;
        best=cost; mission.selected=p; mission.approach=approach;
        mission.origin=live?2U:1U;
        mission.route=mission.omitted_count && fd_dist(p,mission.omitted[mission.omitted_count-1U])>=14?
                      FD_SWITCH:out.mode;
    }
    return best<FLT_MAX;
}

static FdPoint fd_staging(FdPoint here,FdPoint object)
{
    float scale=fminf(1,26/fmaxf(.01f,fd_dist(here,object)));
    return (FdPoint){object.x+(here.x-object.x)*scale,object.y+(here.y-object.y)*scale};
}

static FdChoice fd_score(VisionKind kind,FdPoint object,uint8_t origin)
{
    FdChoice c=no_choice;
    HuiKuZone zone=hui_ku_zone(kind==VISION_ORANGE);
    FdPoint here=fd_car(),goal={zone.gx,zone.gy},contact;
    FdRoute out=fd_route(here,object,0,&object,0),back;
    float aim,home,remaining=(FD_ROUND_MS-(mission.now-mission.started))*.001f;
    if (!out.mode) return c;
    contact=fd_staging(out.mode==FD_DIRECT?here:out.waypoint,object);
    back=fd_route(contact,goal,1,&object,0);
    if (!back.mode) return c;
    aim=atan2f(object.x-here.x,object.y-here.y);
    home=atan2f(goal.x-contact.x,goal.y-contact.y);
    c.seconds=(out.length+back.length+FD_INSERT_CM)/TASK_DEFAULT_SPEED_CM_S+
              FD_EXIT_CM/FD_RETREAT_SPEED_CM_S+FD_DOCK_ESTIMATE_S+
              (fabsf(fd_wrap(aim-field_map.robot.yaw))+fabsf(fd_wrap(home-aim))+
               fabsf(fd_wrap((RETURN_TEAM==VISION_RED?0:180)*FD_RAD-home))+
               180*FD_RAD)/(90*FD_RAD);
    if (c.seconds>remaining) return no_choice;
    c.point=object; c.kind=kind; c.zone=zone.kind; c.route=out.mode; c.origin=origin;
    c.outbound_cm=out.length; c.return_cm=back.length; c.return_route=back.mode;
    c.frame=origin==2?vision.upper.frame_id:0;
    c.value=kind==VISION_GREEN?5:kind==VISION_BLACK?10:15;
    /* Whole-map refresh is not an age for old entries. q is 1 for a feasible route. */
    c.probability=origin==2?.90f:.35f;
    c.weight=c.probability*c.value/c.seconds;
    return c;
}

static uint8_t fd_better(FdChoice a,FdChoice b)
{
    float pa=a.probability*a.value,pb=b.probability*b.value;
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

static void fd_omit_current(void)
{
    if (mission.omitted_count==FD_OMIT || fd_omitted(mission.target_kind,mission.selected)) return;
    mission.omitted_kind[mission.omitted_count]=mission.target_kind;
    mission.omitted[mission.omitted_count++]=mission.selected;
}

static uint8_t fd_skip_mouth_target(VisionKind kind,FdPoint p)
{
    return mission.mouth_reselect && kind==mission.target_kind &&
           fd_dist(p,mission.selected)<FD_TARGET_MATCH_CM;
}

static FdChoice fd_best_choice(uint8_t other_only)
{
    FdChoice best=no_choice;
    unsigned i;
    if (mission.upper_ready) {
        for (i=0;i<vision.upper.count;++i) {
            const VisionObject *v=&vision.upper.objects[i];
            FdPoint p;
            FdChoice c;
            if (v->kind<VISION_GREEN || v->kind>VISION_ORANGE ||
                (other_only && v->kind==mission.target_kind) ||
                v->in_roi || v->in_safety_zone || v->object_inside || !v->angle_present ||
                !fd_world(v,&p) || !fd_field_object(p) ||
                fd_skip_mouth_target(v->kind,p) ||
                (fd_omitted(v->kind,p) && !mission.new_upper)) continue;
            c=fd_score(v->kind,p,2);
            if (c.kind && fd_better(c,best)) best=c;
        }
    }
    if (!other_only) {
        for (i=0;i<field_material_map.count;++i) {
            const FieldMaterial *m=&field_material_map.points[i];
            FdPoint p={m->x,m->y};
            FdChoice c;
            if (m->kind<VISION_GREEN || m->kind>VISION_ORANGE || m->in_safety_zone ||
                !fd_field_object(p) || fd_omitted((VisionKind)m->kind,p) ||
                fd_skip_mouth_target((VisionKind)m->kind,p)) continue;
            c=fd_score((VisionKind)m->kind,p,1);
            if (c.kind && fd_better(c,best)) best=c;
        }
    }
    return best;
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
    } row={
        candidate.frame,current.frame,current.point.x,current.point.y,candidate.point.x,candidate.point.y,
        current.seconds,candidate.seconds,current.probability,candidate.probability,
        current.weight,candidate.weight,current.outbound_cm,candidate.outbound_cm,
        current.return_cm,candidate.return_cm,fd_public_stage(mission.stage),reason,
        current.kind,candidate.kind,current.zone,candidate.zone,current.origin,candidate.origin,
        current.route,candidate.route,current.value,candidate.value,current.return_route,candidate.return_route,
        mission.trip
    };
    hui_log_record(FIRST_LOG_DECISION,mission.now,&row,sizeof(row));
}

static void fd_apply_choice(FdChoice c,uint8_t reason)
{
    mission.target_kind=(VisionKind)c.kind;
    fd_choose_zone(mission.target_kind);
    mission.selected=c.point;
    mission.approach=fd_staging(fd_car(),c.point);
    mission.origin=c.origin;
    mission.route=c.route;
    mission.block_found=0;
    mission.mouth_reselect=0;
    mission.old_empty=mission.pickup_locked=mission.seen_alternative=0;
    mission.chase_progress=0;
    mission.target_lock=(FdPickupTarget){c.point,0};
    fd_state(FD_APPROACH,reason);
}

static uint8_t fd_worth_replacing(FdChoice current,FdChoice alternative)
{
    return !current.kind ||
        (alternative.weight>=FD_RESELECT_RATIO*current.weight && fd_better(alternative,current));
}

static uint8_t fd_replace_choice(void)
{
    FdChoice alternative,current;
    FdTarget live;
    uint8_t invalid;
    if (mission.trip==1 || mission.pickup_locked || !mission.new_upper ||
        !task_info.outside_frames) return 0;
    alternative=fd_best_choice(1);
    if (!alternative.kind) { mission.seen_alternative=0; return 0; }
    if (alternative.kind!=mission.alternative.kind ||
        fd_dist(alternative.point,mission.alternative.point)>FD_APPROACH_MATCH_CM)
        mission.seen_alternative=0;
    mission.alternative=alternative;
    if (mission.seen_alternative<3) ++mission.seen_alternative;
    live=fd_live_target();
    current=fd_score(mission.target_kind,live.object?live.world:mission.selected,live.object?2:1);
    if (current.kind && mission.seen_alternative<2) return 0;
    if (!fd_worth_replacing(current,alternative)) {
        if (mission.seen_alternative==2) fd_decision(FD_KEEP_ROUTE,current,alternative);
        return 0;
    }
    invalid=current.kind==0;
    if (invalid) {
        current.point=mission.selected;
        current.kind=mission.target_kind; current.zone=mission.zone_kind;
        current.origin=mission.origin;
        fd_omit_current();
    }
    fd_decision(invalid?FD_NO_ROUTE:FD_RESELECT,current,alternative);
    fd_apply_choice(alternative,FD_RESELECT);
    return 1;
}

static void fd_search(uint8_t reason)
{
    if (mission.trip>1 && mission.stage==FD_CHASE) {
        fd_state(FD_ABANDON,reason);
        return;
    }
    mission.search_yaw=angle_imu;
    fd_state(FD_SEARCH,reason);
}

static void fd_begin_chase(FdTarget green)
{
    mission.selected=green.world; mission.origin=2;
    mission.target_lock=(FdPickupTarget){green.world,green.track};
    mission.chase_progress=0;
    task_reset_green_chase();
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
}

static uint8_t fd_enter_pickup(void)
{
    if (!task_info.inside_frames || mission.chase_progress<FD_PICKUP_FORWARD_CM) return 0;
    fd_state(FD_LOAD,FD_VERIFY_LOAD);
    return 1;
}

static void fd_reacquire_sweep(FdPoint here)
{
    static const float headings[]={-45*FD_RAD,45*FD_RAD,0};
    static const int8_t direction[]={-1,1,-1};
    static const uint8_t reasons[]={FD_REACQUIRE_LEFT,FD_REACQUIRE_RIGHT,FD_REACQUIRE_CENTRE};
    uint8_t turn=mission.reacquire_turn;
    float yaw=fd_wrap(angle_imu-mission.search_yaw);
    if (mission.now-mission.entered>=FD_WAIT) {
        fd_search(FD_PICKUP_REACQUIRE);
        return;
    }
    if ((headings[turn]-yaw)*direction[turn]<=0) {
        if (++turn==sizeof(headings)/sizeof(headings[0])) {
            fd_search(FD_PICKUP_REACQUIRE);
            return;
        }
        mission.reacquire_turn=turn;
    }
    fd_state(FD_CHASE,reasons[turn]);
    if (fd_leg(here,here,0,field_map.robot.yaw,1,NULL))
        fd_drive(0,0,direction[turn]*FD_REACQUIRE_TURN_DPS);
    else fd_stop();
}

static void fd_chase(FdTarget green)
{
    FdPoint here=fd_car();
    uint8_t was_forward=mission.chase_forward;
    if (was_forward)
        mission.chase_progress+=fd_dist(mission.chase_from,mission.selected)-fd_dist(here,mission.selected);
    mission.chase_forward=0;
    if (green.object) {
        if (mission.recovery==FD_RECOVERY_FIND) {
            mission.recovery=FD_RECOVERY_IDLE;
            mission.pickup_locked=0;
            fd_begin_chase(green);
        }
        mission.selected=green.world; mission.origin=2;
        mission.vision_bearing=green.object->angle;
        if (mission.trip>1 && !mission.pickup_locked)
            mission.target_lock=(FdPickupTarget){green.world,green.track};
        else if (!mission.target_lock.track) mission.target_lock.track=green.track;
    }
    if (green.object || (mission.upper_ready && mission.via_mode)) {
        mission.block_found=0;
        /* Direct KEY1 pursuit has no map clearance check. Only a located
         * obstacle in the target corridor hands control to the planner. */
        if (fd_block_in_segment(here,mission.selected,0,&mission.selected) ||
            fd_bay_in_segment(here,mission.selected)) {
            FdRoute path=fd_motion_route(mission.selected,0,&mission.selected,FD_BRAKE);
            if (path.mode==FD_NO_PATH) {
                if (mission.trip>1 && task_info.outside_frames)
                    fd_state(FD_ABANDON,FD_BLUE_PATH);
                else fd_wait(FD_BLUE_PATH);
                return;
            }
            mission.route=path.mode;
            mission.waiting=0;
            fd_state(FD_CHASE,FD_PICK_ROUTE);
            fd_plan(FD_NEXT_POINT,path.waypoint,mission.selected);
            fd_walk(path.waypoint,TASK_DEFAULT_SPEED_CM_S,0);
            return;
        }
        mission.route=FD_DIRECT;
        mission.via_mode=0;
    }
    if (!green.object) {
        if (was_forward && fd_enter_pickup()) return;
        if (mission.trip>1 && mission.recovery==FD_RECOVERY_FIND) {
            fd_reacquire_sweep(here);
            return;
        }
        fd_stop();
        if (!mission.waiting) { mission.waiting=1; mission.wait_since=mission.now; }
        fd_state(FD_CHASE,mission.recovery==FD_RECOVERY_FIND?FD_PICKUP_REACQUIRE:
                 (mission.upper_ready?FD_NO_TARGET:FD_UPPER_WAIT));
        if (mission.now-mission.wait_since>=FD_WAIT) fd_search(mission.reason);
        return;
    }
    mission.waiting=0;
    fd_state(FD_CHASE,FD_VISIBLE_OBJECT);
    task_follow_green(green.object->angle,vision.upper.frame_id,green.range);
    if (body_motion.target_forward>0) {
        if (fd_enter_pickup()) return;
        if (green.range<=FD_PICKUP_LOCK_CM) mission.pickup_locked=1;
        mission.chase_forward=1;
        mission.chase_from=here;
    }
    fd_plan(FD_NEXT_OBJECT,mission.selected,mission.selected);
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

static uint8_t fd_chase_clear_mouth(FdPoint here)
{
    const float yaw=field_map.robot.yaw;
    if (mission.mouth_phase==FD_MOUTH_IDLE) {
        float right,side;
        FdPoint point;
        if (task_info.inside_frames || task_info.outside_frames ||
            !fd_mouth_block_right(here,&right)) return 0;
        side=right>=0?-FD_DETOUR_OFFSET_CM:FD_DETOUR_OFFSET_CM;
        point=fd_at(here,yaw,side,0);
        if (!fd_leg(here,point,0,yaw,0,NULL)) {
            side=-side;
            point=fd_at(here,yaw,side,0);
            if (fabsf(side-right)<=FD_PATH_HALF_CM || !fd_leg(here,point,0,yaw,0,NULL)) {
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
        } else if (!fd_leg(here,mission.mouth_waypoint,0,yaw,0,NULL)) {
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
            !fd_route(here,mission.selected,0,&mission.selected,FD_BRAKE).mode) {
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
    mission.block_found=0;
    if (stage==HUI_ALIGN) {
        mission.filter_blocked=mission.unknown_blue || fd_block_in_segment(here,here,1,NULL);
        return !mission.filter_blocked;
    }
    if (hypotf(*forward,*right)>.01f) {
        FdRoute path=fd_motion_route(mission.goal,1,NULL,0);
        mission.route=path.mode;
        if (!path.mode) { mission.filter_blocked=1; return 0; }
        if (path.mode!=FD_DIRECT) {
            FdPoint d=fd_body(path.waypoint,here,yaw);
            float factor=fminf(4,TASK_DEFAULT_SPEED_CM_S/fmaxf(.01f,hypotf(d.x,d.y)));
            *forward=d.y*factor; *right=d.x*factor; *turn=0;
            fd_plan(FD_NEXT_POINT,path.waypoint,mission.goal);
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

static void fd_align(void)
{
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
        fd_state(FD_ALIGN,FD_ONE_OBJECT);
        if (hui_ku_stage()!=HUI_COMPLETE) return;
    }
    mission.insert_origin=fd_car();
    mission.insert_yaw=field_map.robot.yaw;
    mission.insert_imu_yaw=angle_imu;
    fd_state(FD_INSERT,FD_INSERT_FORWARD);
    hui_ku_cancel_embedded(); mission.dock_active=0;
    fd_plan(FD_NEXT_INSERT,fd_at(mission.insert_origin,mission.insert_yaw,0,FD_INSERT_CM),mission.goal);
    fd_insert_drive();
}

static void fd_release(float insert_distance)
{
    const FdPoint correction=fd_at((FdPoint){0,0},mission.insert_yaw,0,
                                  FD_INSERT_MAP_CM-insert_distance);
    fd_stop();
    /* Account for docking travel in the field pose before starting the retreat. */
    field_map_translate(correction.x,correction.y);
    task_set_claw(FD_EMPTY_CLAW_DEG);
    mission.loaded=0;
    task_info.held_kind=VISION_NONE;
    mission.release_state=1;
    ++mission.released_count;
    mission.retreat_origin=fd_car();
    mission.retreat_yaw=field_map.robot.yaw;
    fd_state(FD_RETREAT,FD_RELEASE_REVERSE);
}

static void fd_insert(float distance)
{
    FdPoint next;
    fd_state(FD_INSERT,FD_INSERT_FORWARD);
    next=fd_at(fd_car(),field_map.robot.yaw,0,FD_INSERT_CM-distance);
    fd_plan(FD_NEXT_INSERT,next,mission.goal);
    fd_insert_drive();
}

static void fd_approach(void)
{
    FdPoint here=fd_car();
    FdTarget green=fd_live_target();
    FdRoute path;
    float err=fd_wrap(atan2f(mission.selected.x-here.x,mission.selected.y-here.y)-field_map.robot.yaw);
    uint8_t at_approach=fd_dist(here,mission.approach)<=2;
    if (mission.trip>1 && mission.new_upper) {
        mission.old_empty=fd_seen_clear(mission.selected,mission.target_kind)?
                          (uint8_t)(mission.old_empty+1U):0U;
        if (mission.old_empty>=FD_VOTES && !green.object) {
            fd_state(FD_ABANDON,FD_OLD_EMPTY);
            return;
        }
    }
    if (fd_replace_choice()) return;
    if (green.object) {
        fd_begin_chase(green);
        return;
    }
    if (at_approach && fabsf(err)<=5*FD_RAD) {
        fd_stop();
        if (!mission.approach_aimed) {
            mission.approach_aimed=1; mission.approach_aim_at=mission.now;
        }
        if (mission.now-mission.approach_aim_at>=FD_APPROACH_WAIT_MS) {
            if (mission.trip>1) fd_state(FD_ABANDON,FD_UPPER_WAIT);
            else fd_search(FD_UPPER_WAIT);
        }
        return;
    }
    mission.approach_aimed=0;
    if (mission.trip==1 && mission.new_upper) {
        mission.old_empty=fd_seen_clear(mission.selected,VISION_GREEN)?
                          (uint8_t)(mission.old_empty+1U):0U;
        if (mission.old_empty>=FD_VOTES) { fd_state(FD_ABANDON,FD_OLD_EMPTY); return; }
    }
    if (!fd_fresh(&vision.upper,mission.now,400)) { fd_wait(FD_UPPER_WAIT); return; }
    if (at_approach) {
        if (fd_leg(here,here,0,field_map.robot.yaw,1,&mission.selected))
            fd_drive(0,0,err>0?45:-45);
        else fd_stop();
        return;
    }
    path=fd_motion_route(mission.approach,0,&mission.selected,FD_BRAKE);
    if (!path.mode) path=fd_motion_route(mission.selected,0,&mission.selected,FD_BRAKE);
    if (!path.mode) {
        if (mission.trip>1) { fd_state(FD_ABANDON,FD_NO_ROUTE); return; }
        if (mission.omitted_count<FD_OMIT) mission.omitted[mission.omitted_count++]=mission.selected;
        fd_state(FD_SELECT,FD_BLUE_PATH); return;
    }
    mission.route=path.mode; mission.waiting=0;
    fd_state(FD_APPROACH,FD_PICK_ROUTE);
    fd_plan(FD_NEXT_POINT,path.waypoint,mission.selected);
    fd_walk(path.waypoint,TASK_DEFAULT_SPEED_CM_S,
            fabsf(err)>5*FD_RAD?FD_APPROACH_YAW_KP*err/FD_RAD:0);
}

static void fd_start_next_trip(void)
{
    uint8_t from=fd_public_stage(mission.stage);
    fd_stop();
    ++mission.trip;
    mission.selected=(FdPoint){0,0};
    mission.target_kind=VISION_NONE;
    mission.zone_kind=VISION_NONE;
    mission.target_lock=(FdPickupTarget){{0,0},0};
    mission.chase_progress=0;
    mission.route=mission.origin=mission.release_state=0;
    mission.old_empty=mission.omitted_count=0;
    mission.failed_pickup_count=mission.pickup_locked=mission.seen_alternative=0;
    mission.mouth_phase=mission.mouth_reselect=0;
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
    float err=fd_wrap((RETURN_TEAM==VISION_RED?180:0)*FD_RAD-field_map.robot.yaw);
    if (fabsf(err)>2*FD_RAD) {
        fd_drive(0,0,err/FD_RAD*2.5f);
    } else {
        fd_start_next_trip();
    }
}

static float fd_reverse_distance(FdPoint here)
{
    return -fd_body(here,mission.retreat_origin,mission.retreat_yaw).y;
}

static uint8_t fd_reverse_leg(float cm,uint8_t protected_reason)
{
    FdPoint here=fd_car(),next;
    if (fd_reverse_distance(here)>=cm) return 1;
    next=fd_at(mission.retreat_origin,mission.retreat_yaw,0,-cm);
    if (protected_reason) {
        mission.block_found=fd_blue_progress(here,next)!=FLT_MAX;
        if (mission.block_found || mission.unknown_blue) {
            fd_wait(FD_BLUE_PATH);
            return 0;
        }
        mission.waiting=0;
        fd_state(mission.stage,protected_reason);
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
    mission.recovery=FD_RECOVERY_FIND;
    mission.pickup_locked=1;
    mission.chase_progress=0;
    mission.reacquire_turn=0;
    mission.search_yaw=angle_imu;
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
        if (!mouth.count) {
            /* Discard the votes from before the last stop. */
            mission.lower_count=1;
            fd_save_lower(&mission.lower_samples[0],o,mouth.kind);
            task_info.inside_frames=0;
            task_info.outside_frames=1;
            fd_resume_chase(FD_CLEAR_MOUTH_DONE);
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

static uint8_t fd_start_wrong_mouth_recovery(void)
{
    FdMouth mouth;
    uint8_t cause,was_closed;
    if (!mission.lower_ready || mission.loaded || !mission.origin ||
        mission.target_kind<VISION_GREEN || mission.target_kind>VISION_ORANGE ||
        mission.stage<FD_SELECT || mission.stage>FD_ABANDON) return 0;
    mouth=fd_mouth(&vision.lower);
    if (mouth.kind==VISION_BLUE) return 0;
    if (mouth.count>1) cause=FD_MOUTH_MULTIPLE;
    else if (mouth.kind>=VISION_GREEN && mouth.kind<=VISION_ORANGE &&
             mouth.kind!=mission.target_kind) cause=FD_MOUTH_WRONG_COLOR;
    else return 0;

    was_closed=servo_angle!=FD_EMPTY_CLAW_DEG;
    fd_start_recovery(cause);
    task_set_claw(FD_EMPTY_CLAW_DEG);
    mission.grip_pending=0;
    mission.mouth_reverse.cause=cause;
    mission.mouth_reverse.segment=1;
    if (was_closed) {
        mission.recovery=FD_RECOVERY_OPEN;
        mission.mouth_reverse.opened_at=HAL_GetTick();
    }
    fd_log_mouth_reverse(FD_MOUTH_ENTER,&mouth);
    fd_recover_wrong_mouth();
    return 1;
}

static void fd_recover(void)
{
    const uint8_t reason=mission.loaded?FD_RECOVER_REVERSE:FD_PICKUP_REVERSE;
    if (mission.recovery==FD_RECOVERY_IDLE) fd_begin_reverse_leg();
    if (mission.recovery==FD_RECOVERY_BACK) {
        if (!fd_reverse_leg(FD_RECOVERY_CM,reason)) return;
        fd_stop();
        if (!mission.loaded) {
            fd_resume_chase(FD_PICKUP_REACQUIRE);
        } else {
            mission.recovery=FD_RECOVERY_RECHECK;
            mission.recheck_since=mission.now;
            task_info.inside_frames=task_info.outside_frames=0;
            fd_plan(FD_NEXT_NONE,mission.selected,mission.selected);
            fd_state(FD_RECOVER,FD_RECOVER_LOOK);
        }
        return;
    }
    if (task_info.inside_frames) {
        fd_start_home(FD_RECOVER_RESUME);
    } else if (task_info.outside_frames) {
        mission.loaded=0;
        task_info.held_kind=VISION_NONE;
        task_set_claw(FD_EMPTY_CLAW_DEG);
        mission.selected=fd_at(mission.retreat_origin,mission.retreat_yaw,0,FD_LOAD_NOSE);
        fd_resume_chase(FD_RECOVER_EMPTY);
    } else {
        fd_state(FD_RECOVER,FD_RECOVER_LOOK);
    }
}

static void fd_close_claw(void)
{
    task_set_claw(FD_LOADED_CLAW_DEG);
    mission.grip_started=HAL_GetTick();
    fd_state(FD_LOAD,FD_GRIP_CLOSING);
    mission.grip_pending=1;
}

static void fd_finish_grip(void)
{
    if (mission.now-mission.grip_started<FD_GRIP_WAIT_MS) {
        fd_state(FD_LOAD,FD_GRIP_CLOSING);
        return;
    }
    if (task_info.inside_frames) {
        field_map_forget_material(mission.target_kind,mission.target_lock.track,
                                  mission.selected.x,mission.selected.y,mission.now);
        mission.grip_pending=0;
        mission.loaded=1;
        task_info.held_kind=mission.target_kind;
        fd_start_home(FD_ONE_OBJECT);
    } else if (task_info.outside_frames>=FD_GRIP_EMPTY_VOTES) {
        fd_start_recovery(FD_GRIP_RECHECK_EMPTY);
        mission.grip_pending=0;
        task_set_claw(FD_EMPTY_CLAW_DEG);
        fd_recover();
    } else {
        fd_wait(FD_GRIP_RECHECK);
    }
}

static void fd_retreat(void)
{
    if (fd_reverse_leg(FD_EXIT_CM,0)) {
        fd_state(FD_TURN,FD_EXIT_TURN);
        fd_turn_home();
    }
}

static void fd_search_round(FdPoint here)
{
    if (mission.trip>1) {
        float remaining=(FD_ROUND_MS-(mission.now-mission.started))*.001f;
        if (remaining<=FD_DOCK_ESTIMATE_S+FD_EXIT_CM/FD_RETREAT_SPEED_CM_S) {
            fd_end(FD_PROTECTED,FD_NO_TIME);
            return;
        }
        if (mission.new_upper && fd_best_choice(0).kind) {
            fd_state(FD_SELECT,FD_PICK_ROUTE);
            return;
        }
    } else {
        FdTarget green=fd_live_target();
        if (green.object) { fd_begin_chase(green); return; }
    }
    if (mission.now-mission.entered>=(mission.trip>1?FD_SCAN_MS:6000U) ||
        angle_imu-mission.search_yaw>=360*FD_RAD) {
        if (mission.trip==1) fd_end(FD_PROTECTED,FD_NO_ROUTE);
        else fd_end(FD_SUCCESS,FD_SCAN_NO_TARGET);
    } else if (fd_leg(here,here,0,field_map.robot.yaw,1,NULL)) fd_drive(0,0,45);
    else fd_stop();
}

static void fd_run(void)
{
    FdPoint here;
    float insert_distance=0;
    mission.now=HAL_GetTick();
    if (mission.outcome!=FD_RUNNING) { fd_stop(); return; }
    if (mission.now-mission.started>=FD_ROUND_MS) {
        fd_end(FD_PROTECTED,FD_TIMEOUT); return;
    }
    if (!field_map.heading_valid || !imu_fresh(mission.now) || field_map.epoch!=mission.epoch) {
        fd_end(FD_PROTECTED,FD_POSITION_LOST); return;
    }
    mission.evidence=0;
    fd_upper(); first_delivery_observe_lower();
    if (mission.upper_ready) mission.evidence|=FD_E_UPPER;
    if (mission.lower_ready) mission.evidence|=FD_E_LOWER;
    if (mission.stage==FD_RETREAT) { fd_retreat(); return; }
    if (mission.stage==FD_TURN) { fd_turn_home(); return; }
    if (mission.blocked_blue) { fd_wait(FD_BLUE_MOUTH); return; }
    if (mission.stage==FD_RECOVER && mission.mouth_reverse.cause) {
        fd_recover_wrong_mouth();
        return;
    }
    if (fd_start_wrong_mouth_recovery()) return;
    here=fd_car();
    if (mission.stage==FD_INSERT) {
        insert_distance=fd_body(here,mission.insert_origin,mission.insert_yaw).y;
        if (insert_distance>=FD_INSERT_CM) { fd_release(insert_distance); return; }
    }
    if (!mission.loaded && !mission.grip_pending && !mission.lower_ready) {
        fd_wait(FD_LOWER_WAIT); return;
    }
    if (mission.stage==FD_RECOVER) { fd_recover(); return; }
    if ((mission.stage==FD_CHASE || (mission.stage==FD_LOAD && !mission.grip_pending)) &&
        mission.recovery==FD_RECOVERY_IDLE && mission.pickup_locked && mission.upper_ready &&
        !task_info.inside_frames && !fd_live_target().object) {
        fd_start_recovery(FD_PICKUP_REVERSE);
        fd_recover();
        return;
    }
    if (mission.trip>1 && mission.stage==FD_CHASE && fd_chase_clear_mouth(here)) return;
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
        if (mission.trip>1) {
            FdChoice choice=fd_best_choice(0);
            if (!task_info.outside_frames) fd_wait(FD_UNCERTAIN_LOAD);
            else if (choice.kind) {
                fd_decision(FD_PICK_ROUTE,no_choice,choice);
                fd_apply_choice(choice,FD_PICK_ROUTE);
            } else {
                mission.mouth_reselect=0;
                fd_search(FD_NO_ROUTE);
            }
        } else if (fd_select()) fd_state(FD_APPROACH,FD_PICK_ROUTE);
        else fd_search(FD_NO_ROUTE);
        break;
    }
    case FD_APPROACH: fd_approach(); break;
    case FD_CHASE:
        if (!fd_replace_choice()) fd_chase(fd_live_target());
        break;
    case FD_LOAD:
        if (mission.grip_pending) {
            fd_finish_grip();
        } else if (task_info.inside_frames) {
            fd_close_claw();
        } else if (mission.now-mission.entered>=FD_WAIT) {
            if (mission.failed_pickup_count<FD_OMIT)
                mission.failed_pickups[mission.failed_pickup_count++]=mission.target_lock;
            if (mission.trip>1) fd_state(FD_ABANDON,FD_UNCERTAIN_LOAD);
            else fd_search(FD_UNCERTAIN_LOAD);
        }
        break;
    case FD_ABANDON:
        if (mission.trip>1 && task_info.inside_frames) {
            fd_close_claw();
        } else if (mission.trip>1 && !task_info.outside_frames) {
            fd_wait(FD_UNCERTAIN_LOAD);
        } else {
            fd_omit_current();
            fd_state(FD_SELECT,mission.reason);
        }
        break;
    case FD_ALIGN:
        if (task_info.outside_frames && !task_info.inside_frames) {
            fd_start_recovery(FD_RECOVER_REVERSE);
            fd_recover();
        } else fd_align();
        break;
    case FD_INSERT: fd_insert(insert_distance); break;
    case FD_SEARCH: fd_search_round(here); break;
    }
}

uint8_t first_delivery_start(uint8_t source)
{
    unsigned i;
    const uint32_t now=HAL_GetTick();
    if (mission.owns || hui_ku_controls() || Motor_DriveEnabled() || task_info.held_kind!=VISION_NONE ||
        (step!=0 && step!=51 && step!=90 && step!=99 && step!=66) || !hui_log_begin_first(now))
        return HUI_START_BUSY;
    memset(&mission,0,sizeof(mission));
    mission.owns=1; mission.now=mission.started=mission.entered=now;
    mission.stage=FD_INIT; mission.source=source; mission.epoch=field_map.epoch;
    mission.trip=1;
    mission.target_kind=VISION_GREEN;
    fd_choose_zone(VISION_GREEN);
    mission.dock_age=UINT32_MAX;
    for (i=0;i<field_material_map.count;++i) {
        const FieldMaterial *m=&field_material_map.points[i];
        if (m->kind==VISION_BLUE) fd_keep_blue((FdPoint){m->x,m->y});
    }
    goto_target.valid=0;
    task_prepare();
    step=FD_INIT;
    fd_record(FIRST_LOG_START,0);
    return 0;
}

uint8_t first_delivery_controls(void) { return mission.owns; }

void first_delivery_update(void)
{
    mission.plan=(FdPlan){{0,0},{0,0},0,FD_NEXT_NONE};
    fd_run();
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

