#include "faraway.h"
#include "vision.h"
#include "key.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vision_simple.h"
#include "motor.h"
#include "decode_move.h"
#include "field_map.h"
#include "first_delivery.h"
#include "hui_ku.h"
#include "imu.h"
#include <math.h>

/* UART5 upstream binary wire format and bounded payload encoder. */
#define U5_VERSION 1U
#define U5_MAX_PAYLOAD 448U
#define U5_MAX_RAW (U5_MAX_PAYLOAD + 12U)
#define U5_MAX_WIRE (U5_MAX_RAW + U5_MAX_RAW / 254U + 2U)
#define U5_MAX_OBJECTS VISION_MAX_OBJECTS
#define U5_KEY2_MISSION_FLAG 0x80U /* LIVE/EVENT reason high bit distinguishes shared step 90. */

typedef enum {
    U5_LIVE = 1, U5_EVENT, U5_TRACK, U5_HISTORY, U5_INFO, U5_STATS,
    U5_STEER, U5_ACK, U5_CONTROL, U5_ERROR, U5_MAP_SYNC,
    U5_KEY2_META, U5_KEY2_CHUNK, U5_HEADING_META, U5_HEADING_CHUNK
} U5_Type;

typedef enum {
    U5_ERR_TASK_CONTROL = 1, U5_ERR_CONTROL_CRC, U5_ERR_CONTROL_FORMAT,
    U5_ERR_RX_LOST, U5_ERR_LINE, U5_ERR_HIST_UNAVAILABLE
} U5_Error;

enum {
    U5_LINK = 1, U5_IMU_READY = 2, U5_HEADING = 4,
    U5_HAS_UPPER = 8, U5_HAS_LOWER = 16,
    U5_FRESH = 1, U5_AVAILABLE = 2, U5_ALIGNED = 4, U5_PARTIAL = 8,
    U5_DISTANCE = 1, U5_ANGLE = 2, U5_RAW_XY = 4, U5_VALID = 8, U5_FIELD_XY = 16,
    U5_IN_ROI = 1, U5_HAS_ZONE = 2, U5_INSIDE = 4
};

typedef struct {
    int32_t x_mm, y_mm, yaw_cdeg;
} U5_Pose;

typedef struct {
    uint32_t frame, age;
    uint8_t status, flags, count;
} U5_Observation;

typedef struct {
    uint8_t kind, flags;
    uint16_t distance;
    int16_t angle;
    int32_t raw_x, raw_y, field_x, field_y;
    uint32_t track_id;
    uint16_t radius;
} U5_UpperObject;

typedef struct {
    uint8_t kind, flags, zone;
} U5_LowerObject;

typedef struct {
    uint8_t step, reason, held_kind, roi_counts;
    int16_t servo;
    uint8_t flags;
    U5_Pose robot;
    uint32_t imu_age;
    uint16_t imu_yaw;
    U5_Observation upper, lower;
    U5_Pose observed;
    U5_UpperObject upper_objects[U5_MAX_OBJECTS];
    U5_LowerObject lower_objects[U5_MAX_OBJECTS];
} U5_Live;

typedef struct {
    uint32_t epoch, map_rev, unmapped, id, revision;
    uint8_t count, kind, flags;
    int32_t x_mm, y_mm;
    uint16_t radius;
    uint32_t seen, position, observations;
} U5_Track;

typedef struct {
    uint16_t length;
    uint8_t bytes[U5_MAX_PAYLOAD];
} U5_Payload;

static void U5_U8(U5_Payload *p, uint8_t value)
{
    if (p->length < U5_MAX_PAYLOAD) {
        p->bytes[p->length++] = value;
    } else {
        p->length = U5_MAX_PAYLOAD + 1U;
    }
}

static void U5_U16(U5_Payload *p, uint16_t value)
{
    U5_U8(p, (uint8_t)value);
    U5_U8(p, (uint8_t)(value >> 8));
}

static void U5_U32(U5_Payload *p, uint32_t value)
{
    U5_U16(p, (uint16_t)value);
    U5_U16(p, (uint16_t)(value >> 16));
}

static void U5_F32(U5_Payload *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    U5_U32(p, bits);
}

static void U5_PutPose(U5_Payload *p, const U5_Pose *pose)
{
    U5_U32(p, (uint32_t)pose->x_mm);
    U5_U32(p, (uint32_t)pose->y_mm);
    U5_U32(p, (uint32_t)pose->yaw_cdeg);
}

static void put_observation(U5_Payload *p, const U5_Observation *obs)
{
    U5_U32(p, obs->frame);
    U5_U32(p, obs->age);
    U5_U8(p, obs->status);
    U5_U8(p, obs->flags);
    U5_U8(p, obs->count);
}

static void U5_LivePayload(U5_Payload *p, const U5_Live *live)
{
    unsigned i;
    if (((live->flags & U5_HAS_UPPER) && live->upper.count > U5_MAX_OBJECTS) ||
        ((live->flags & U5_HAS_LOWER) && live->lower.count > U5_MAX_OBJECTS)) {
        p->length = U5_MAX_PAYLOAD + 1U;
        return;
    }
    U5_U8(p, live->step);
    U5_U8(p, live->reason);
    U5_U8(p, live->held_kind);
    U5_U8(p, live->roi_counts);
    U5_U16(p, (uint16_t)live->servo);
    U5_U8(p, live->flags);
    U5_PutPose(p, &live->robot);
    U5_U32(p, live->imu_age);
    U5_U16(p, live->imu_yaw);
    if (live->flags & U5_HAS_UPPER) {
        put_observation(p, &live->upper);
        if (live->upper.flags & U5_ALIGNED) U5_PutPose(p, &live->observed);
        for (i = 0; i < live->upper.count; ++i) {
            const U5_UpperObject *o = &live->upper_objects[i];
            U5_U8(p, o->kind);
            U5_U8(p, o->flags);
            if (o->flags & U5_DISTANCE) U5_U16(p, o->distance);
            if (o->flags & U5_ANGLE) U5_U16(p, (uint16_t)o->angle);
            if (o->flags & U5_RAW_XY) {
                U5_U32(p, (uint32_t)o->raw_x);
                U5_U32(p, (uint32_t)o->raw_y);
            }
            if (o->flags & U5_FIELD_XY) {
                U5_U32(p, (uint32_t)o->field_x);
                U5_U32(p, (uint32_t)o->field_y);
                U5_U32(p, o->track_id);
                U5_U16(p, o->radius);
            }
        }
    }
    if (live->flags & U5_HAS_LOWER) {
        put_observation(p, &live->lower);
        for (i = 0; i < live->lower.count; ++i) {
            const U5_LowerObject *o = &live->lower_objects[i];
            U5_U8(p, o->kind);
            U5_U8(p, o->flags);
            if (o->flags & U5_HAS_ZONE) U5_U8(p, o->zone);
        }
    }
}

static void U5_TrackPayload(U5_Payload *p, const U5_Track *t)
{
    U5_U32(p, t->epoch);
    U5_U32(p, t->map_rev);
    U5_U8(p, t->count);
    U5_U32(p, t->unmapped);
    U5_U32(p, t->id);
    U5_U32(p, t->revision);
    U5_U8(p, t->kind);
    U5_U8(p, t->flags);
    U5_U32(p, (uint32_t)t->x_mm);
    U5_U32(p, (uint32_t)t->y_mm);
    U5_U16(p, t->radius);
    U5_U32(p, t->seen);
    U5_U32(p, t->position);
    U5_U32(p, t->observations);
}

static uint16_t U5_Frame(uint8_t *out, U5_Type type, uint16_t seq, uint32_t tick,
                  const U5_Payload *payload)
{
    uint8_t raw[U5_MAX_RAW], block_size = 1, byte;
    uint16_t i, len, crc, write = 1, code_index = 0;
    if (payload->length > U5_MAX_PAYLOAD) return 0;
    raw[0] = U5_VERSION;
    raw[1] = (uint8_t)type;
    raw[2] = (uint8_t)seq;
    raw[3] = (uint8_t)(seq >> 8);
    raw[4] = (uint8_t)payload->length;
    raw[5] = (uint8_t)(payload->length >> 8);
    for (i = 0; i < 4U; ++i) raw[i + 6U] = (uint8_t)(tick >> (i * 8U));
    memcpy(raw + 10U, payload->bytes, payload->length);
    len = (uint16_t)(10U + payload->length);
    crc = VSP_Crc16(raw, len);
    raw[len++] = (uint8_t)crc;
    raw[len++] = (uint8_t)(crc >> 8);
    for (i = 0; i < len; ++i) {
        byte = raw[i];
        if (byte) {
            out[write++] = byte;
            if (++block_size != 255U) continue;
        }
        out[code_index] = block_size;
        code_index = write++;
        block_size = 1;
    }
    out[code_index] = block_size;
    out[write++] = 0;
    return write;
}

#define FARAWAY_RX_SIZE       512U
#define FARAWAY_RX_MASK       (FARAWAY_RX_SIZE - 1U)
#define FARAWAY_TX_SIZE       4096U
#define FARAWAY_TX_CHUNK 64U
#define FARAWAY_TX_GAP_MS 5U
#define FARAWAY_TX_MASK       (FARAWAY_TX_SIZE - 1U)
#define FARAWAY_LINE_SIZE     96U
#define FARAWAY_PROCESS_LIMIT 128U
#define LIVE_RESERVE          39U
#define ACK_CAPACITY         16U
#define EVENT_CAPACITY       16U
#define ERROR_CAPACITY        8U

extern UART_HandleTypeDef huart5;

static uint8_t rx_byte;
static uint8_t rx_buffer[FARAWAY_RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile bool rx_fault;
static uint8_t tx_buffer[FARAWAY_TX_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;
static volatile uint16_t tx_length;
static volatile bool opened;
static volatile uint32_t tx_next_ms;
static volatile bool tx_fast;
static char line[FARAWAY_LINE_SIZE];
static uint16_t line_length;
static bool discard_line;
static uint8_t command_seen, command_status;
static uint32_t command_id;
static uint16_t command_crc;
static uint8_t steer_stream;
static uint32_t steer_stream_tick, steer_last;
static uint8_t packet[U5_MAX_WIRE];
static U5_Payload payload;
static uint16_t tx_seq, tx_budget, tx_high_water, camera_wire_cost;
static volatile uint32_t tx_completed_bytes;
static uint32_t budget_tick, next_live, next_camera, camera_deadline, next_stats, next_track;
static bool live_pending, info_pending, control_pending, history_pending;
static uint32_t merged_snapshots, event_overflow, history_epoch, history_id;
static GotoTarget sent_target;

typedef struct { uint32_t tick, id; uint8_t status, step; } Ack;
typedef struct { uint32_t tick; uint8_t step, reason; } Event;
typedef struct { uint32_t tick; U5_Error reason; } ErrorReply;
static Ack acks[ACK_CAPACITY];
static Event events[EVENT_CAPACITY];
static ErrorReply errors[ERROR_CAPACITY];
static unsigned ack_head, ack_count, event_head, event_count, error_head, error_count;
static uint8_t observed_step, observed_reason;

static uint32_t map_epoch, map_sent[FIELD_TRACK_CAPACITY];
static uint8_t map_delivered[FIELD_TRACK_CAPACITY];
static unsigned map_cursor;
static uint16_t sync_id;
static uint8_t sync_index, sync_total;
static bool sync_active, sync_started, sync_requested, sector_view;

/* Task records share a byte ring in ordinary SRAM and CPU-only CCM.
 * Copy to the UART payload before sending. Only saved ranges may be reclaimed.
 * Samples leave room for state changes and a dedicated END slot. Even a
 * discarded sample consumes a sequence number so the page can show the gap. */
#define HUI_LOG_SRAM_BYTES (58U * 1024U)
#define HUI_LOG_CCM_BYTES (64U * 1024U)
#define HUI_LOG_BYTES (HUI_LOG_SRAM_BYTES + HUI_LOG_CCM_BYTES)
#define HUI_LOG_RECORDS 4096U
#define HUI_LOG_HEADER 10U
#define HUI_LOG_CRITICAL_BYTES 3072U
#define HUI_LOG_END_BYTES (HUI_LOG_HEADER + UINT8_MAX)
#define HUI_CHUNK_HEADER 17U
#define HUI_CHUNK_TARGET 365U
#define HUI_WINDOW_FRAMES 8U
#define HUI_CHUNK_MORE 0x80U
#define U5_CAP_LOG_WINDOW 0x0400U
#define HUI_QUIET_TIMEOUT_MS 3500U
#define HUI_CHASE_SAMPLE_MS 500U
/* Optional traffic during driving aims for 1500 B/s total, counting all packets.
 * After KEY4 the normal 2000 B/s UART budget governs recovery. */
#define HUI_MOVING_CREDIT_MAX 300000L
#define HUI_MOVING_CREDIT_MIN (-1500000L)
#define HUI_SCHEMA_VERSION 2U

/* START, STEP and END use reserved capacity. Record kinds match hui_ku.h. */
enum { HUI_KEEP_START = 1, HUI_KEEP_STEP = 2, HUI_KEEP_END = 7 };

static uint8_t hui_log_sram[HUI_LOG_SRAM_BYTES];
#if defined(__CC_ARM)
__attribute__((section("KEY2_CCM"), zero_init))
#elif (defined(__ARMCC_VERSION) || defined(__arm__)) && !defined(_WIN32)
__attribute__((section("KEY2_CCM")))
#endif
static uint8_t hui_log_ccm[HUI_LOG_CCM_BYTES];
static struct {
    uint32_t boot, session, seq, dropped, start_tick, end_tick, read_seq;
    uint32_t used, head, saved_seq, sent_seq, quiet_tick, chase_tick, meta_tick;
    int32_t moving_credit;
    uint16_t records;
    uint8_t schema, chase_step, window_left;
    bool active, sealed, meta_pending, read_pending, quiet, stream_client, fast_client;
} hui_log;

typedef struct {
    uint32_t id;
    int16_t x,y;
    uint16_t radius;
    uint8_t kind,flags;
} ReplayTrack;

static struct {
    ReplayTrack tracks[FIELD_TRACK_CAPACITY];
    uint32_t map_tick,motion_tick,epoch,upper_frame;
    int16_t grip;
    uint8_t count,stage,drive,upper_status,sector_size;
    uint8_t sector[6U+5U*FIELD_TRACK_CAPACITY];
    bool scene_seen,motion_seen;
} replay;

typedef struct {
    float target_turn;
    int16_t target_forward, wheel_target[4], wheel_measured[4];
    uint16_t pwm[4];
    uint8_t stage, drive;
} ChaseDriveLog;
typedef char ChaseDriveLogSize[(sizeof(ChaseDriveLog) == 32U) ? 1 : -1];

#define HEADING_BANK_SIZE 640U
#define HEADING_CAPACITY (2U * HEADING_BANK_SIZE)
#define HEADING_CHUNK_SIZE 12U

typedef struct {
    uint32_t tick;
    int16_t wheel_delta[4];
    int16_t yaw_cdeg;
    uint16_t flags;
} HeadingRecord;
typedef char HeadingRecordSize[(sizeof(HeadingRecord) == 16U) ? 1 : -1];

#if defined(__CC_ARM)
__attribute__((section("HEADING_LOG_A"), zero_init))
#endif
static HeadingRecord heading_bank_a[HEADING_BANK_SIZE];
#if defined(__CC_ARM)
__attribute__((section("HEADING_LOG_B"), zero_init))
#endif
static HeadingRecord heading_bank_b[HEADING_BANK_SIZE];

static struct {
    int64_t counts[4];
    uint32_t session, start_tick, end_tick, sample_tick, dropped, missing;
    uint16_t count, read_index;
    bool active, has_sample, meta_pending, read_pending;
} heading_log;

static HeadingRecord *heading_at(uint16_t index)
{
    return index < HEADING_BANK_SIZE ? &heading_bank_a[index] : &heading_bank_b[index-HEADING_BANK_SIZE];
}

static void heading_append(const HeadingRecord *record)
{
    if (heading_log.count == HEADING_CAPACITY) {
        if (heading_log.dropped != UINT32_MAX) ++heading_log.dropped;
        return;
    }
    *heading_at(heading_log.count++) = *record;
}

void heading_log_sample(uint32_t tick, const int64_t counts[4], float yaw, bool imu_valid)
{
    HeadingRecord record;
    uint32_t elapsed;
    unsigned wheel;
    if (!heading_log.active || (int32_t)(tick-heading_log.start_tick)<0 ||
        (heading_log.has_sample && (int32_t)(tick-heading_log.sample_tick)<=0)) return;
    memset(&record,0,sizeof(record));
    record.tick = tick;
    if (imu_valid) {
        record.flags = HEADING_IMU_VALID;
        record.yaw_cdeg = (int16_t)lroundf(atan2f(sinf(yaw),cosf(yaw))*5729.5779513f);
    }

    if (heading_log.has_sample) {
        elapsed = tick-heading_log.sample_tick;
        if (elapsed >= ODOM_PERIOD_MS + ODOM_PERIOD_MS/2U) {
            record.flags |= HEADING_TIME_GAP;
            heading_log.missing += (elapsed+ODOM_PERIOD_MS/2U)/ODOM_PERIOD_MS-1U;
        }
        for (wheel=0; wheel<4; ++wheel) {
            const int64_t delta = counts[wheel]-heading_log.counts[wheel];
            if (delta < INT16_MIN || delta > INT16_MAX) record.flags |= HEADING_DELTA_LOST;
            else record.wheel_delta[wheel] = (int16_t)delta;
        }
    } else {
        record.flags |= HEADING_BASELINE;
        heading_log.has_sample = true;
    }
    memcpy(heading_log.counts,counts,sizeof(heading_log.counts));
    heading_log.sample_tick = tick;
    heading_append(&record);
}

void heading_log_event(uint32_t tick, uint16_t event)
{
    if (heading_log.active) {
        HeadingRecord record;
        memset(&record,0,sizeof(record));
        record.tick = tick;
        record.flags = event;
        heading_append(&record);
    }
}

static uint8_t heading_control(uint32_t id, uint32_t operation, uint32_t now)
{
    if (operation) {
        if (!id || heading_log.active) return 3;
        memset(&heading_log,0,sizeof(heading_log));
        heading_log.session = id;
        heading_log.start_tick = now;
        heading_log.active = true;
    } else if (heading_log.active) {
        heading_log.active = false;
        heading_log.end_tick = now;
    }
    heading_log.meta_pending = true;
    return 0;
}

static uint8_t *hui_record_at(uint32_t offset)
{
    offset %= HUI_LOG_BYTES;
    return offset < HUI_LOG_SRAM_BYTES ? hui_log_sram + offset :
           hui_log_ccm + (offset - HUI_LOG_SRAM_BYTES);
}

static void hui_copy(uint32_t offset, void *data, unsigned length, bool write)
{
    uint8_t *bytes = data;
    while (length) {
        const uint32_t pos=offset%HUI_LOG_BYTES;
        const uint32_t end=pos<HUI_LOG_SRAM_BYTES?HUI_LOG_SRAM_BYTES:HUI_LOG_BYTES;
        const unsigned part=length<end-pos?length:(unsigned)(end-pos);
        uint8_t *bank=hui_record_at(pos);
        if (write) memcpy(bank,bytes,part);
        else memcpy(bytes,bank,part);
        bytes+=part; offset+=part; length-=part;
    }
}

static void hui_write_u32(uint8_t *p, uint32_t value)
{
    unsigned i;
    for (i = 0; i < 4U; ++i) p[i] = (uint8_t)(value >> (8U * i));
}

static uint32_t hui_read_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint8_t hui_log_begin(uint32_t tick)
{
    if (hui_log.active) return 0;
    if (++hui_log.session == 0) ++hui_log.session;
    hui_log.seq = hui_log.dropped = 0;
    hui_log.used = hui_log.head = hui_log.saved_seq = hui_log.sent_seq = hui_log.records = 0;
    hui_log.start_tick = tick;
    hui_log.end_tick = 0;
    hui_log.schema = HUI_SCHEMA_VERSION;
    hui_log.chase_step = 0;
    hui_log.sealed = hui_log.read_pending = hui_log.quiet = hui_log.stream_client = false;
    hui_log.fast_client = false;
    hui_log.window_left = 0U;
    hui_log.active = hui_log.meta_pending = true;
    return 1;
}

uint8_t hui_log_begin_first(uint32_t tick)
{
    if (!hui_log_begin(tick)) return 0;
    hui_log.schema = 3U;
    memset(&replay,0,sizeof(replay));
    return 1;
}

uint8_t hui_log_active(void)
{
    return hui_log.active;
}

void hui_log_record(uint8_t kind, uint32_t tick, const void *data, uint8_t size)
{
    unsigned count_limit = HUI_LOG_RECORDS - 1U;
    uint32_t byte_limit = HUI_LOG_BYTES - HUI_LOG_END_BYTES;
    unsigned length = HUI_LOG_HEADER + size;
    uint8_t header[HUI_LOG_HEADER];

    if (!hui_log.active || hui_log.sealed) return;
    if (kind == HUI_KEEP_END || kind == FIRST_LOG_END) {
        byte_limit = HUI_LOG_BYTES;
        count_limit = HUI_LOG_RECORDS;
    } else if (kind != HUI_KEEP_START && kind != HUI_KEEP_STEP &&
               kind != FIRST_LOG_START && kind != FIRST_LOG_CHANGE) {
        byte_limit -= HUI_LOG_CRITICAL_BYTES;
        count_limit -= 64U;
    }
    if (hui_log.used-hui_log.head+length > byte_limit || hui_log.records >= count_limit) {
        ++hui_log.seq;
        ++hui_log.dropped;
        return;
    }

    hui_write_u32(header, hui_log.seq++);
    hui_write_u32(header + 4U, tick);
    header[8] = kind;
    header[9] = size;
    hui_copy(hui_log.used,header,sizeof(header),true);
    if (size) hui_copy(hui_log.used+HUI_LOG_HEADER,(void *)data,size,true);
    hui_log.used += length;
    ++hui_log.records;

    if (kind == HUI_KEEP_END || kind == FIRST_LOG_END) {
        hui_log.end_tick = tick;
        hui_log.sealed = true;
    }
}

void hui_log_end(void)
{
    if (!hui_log.active) return;
    hui_log.active = false;
    hui_log.quiet_tick = HAL_GetTick();
    hui_log.meta_pending = true;
}

static int16_t chase_speed_tenths(float value)
{
    return (int16_t)lroundf(fminf(INT16_MAX, fmaxf(INT16_MIN, value * 10.0f)));
}

void faraway_chase_drive_observe(void)
{
    ChaseDriveLog row;
    uint32_t now;
    unsigned i;
    const Encoder_t *wheels[4] = {&encoder1, &encoder2, &encoder3, &encoder4};
    const float cm_per_count = wheel_diameter * 3.1415926f / (float)ODOM_ENCODER_COUNTS_PER_REV;
    const float target_scale = (float)ENCODER_SPEED_AT_PWM1000 * .001f * cm_per_count;

    if (!hui_log.active || hui_log.schema != 3U || (step != FD_CHASE && step != FD_CHASE + 100U)) {
        hui_log.chase_step = 0;
        return;
    }
    now = HAL_GetTick();
    if (hui_log.chase_step == step && now - hui_log.chase_tick < HUI_CHASE_SAMPLE_MS) return;
    hui_log.chase_step = step;
    hui_log.chase_tick = now;
    row.stage = step;
    row.drive = Motor_DriveEnabled();
    row.target_turn = body_motion.target_turn;
    row.target_forward = chase_speed_tenths(body_motion.target_forward);
    Motor_GetWheelTargets(row.wheel_target);
    Motor_GetWheelPwm(row.pwm);
    for (i = 0; i < 4; ++i) {
        row.wheel_target[i] = chase_speed_tenths(row.wheel_target[i] * target_scale);
        row.wheel_measured[i] = chase_speed_tenths(wheels[i]->speed * cm_per_count);
    }
    hui_log_record(FIRST_LOG_CHASE_DRIVE, now, &row, sizeof(row));
}

volatile uint32_t g_faraway_rx_overflow_count;
volatile uint32_t g_faraway_uart_error_count;
volatile uint32_t g_faraway_tx_drop_count;

/* Called with interrupts masked, or from the UART ISR. The queued storage
 * remains valid until HAL reports that this contiguous part has completed. */
static void faraway_tx_start(void)
{
    uint16_t length;

    if (!opened || tx_length != 0U || tx_tail == tx_head) {
        return;
    }
    length = tx_head > tx_tail ? (uint16_t)(tx_head - tx_tail)
                              : (uint16_t)(FARAWAY_TX_SIZE - tx_tail);
    if ((int32_t)(HAL_GetTick() - tx_next_ms) < 0) return;
    if (!tx_fast && length > FARAWAY_TX_CHUNK) length = FARAWAY_TX_CHUNK;
    tx_length = length;
    if (HAL_UART_Transmit_IT(&huart5, &tx_buffer[tx_tail], length) != HAL_OK) {
        tx_length = 0U;
        g_faraway_uart_error_count++;
    }
}

static bool faraway_send(const uint8_t *bytes, uint16_t length)
{
    uint32_t irq;
    uint16_t free_bytes;
    uint16_t i;
    uint16_t next_head;

    if (!opened || !length) return false;
    irq = __get_PRIMASK();
    __disable_irq();
    free_bytes = (uint16_t)((tx_tail + FARAWAY_TX_SIZE - tx_head - 1U)
                            & FARAWAY_TX_MASK);
    if (length > free_bytes) {
        g_faraway_tx_drop_count++;
        __set_PRIMASK(irq);
        return false;
    }
    next_head = tx_head;
    __set_PRIMASK(irq);
    /* Sole producer is the main loop. Keep RX interrupts enabled while copying
     * a long report; ISR sees the old head until the complete frame is ready. */
    for (i = 0U; i < length; i++) {
        tx_buffer[next_head] = bytes[i];
        next_head = (uint16_t)((next_head + 1U) & FARAWAY_TX_MASK);
    }
    irq = __get_PRIMASK();
    __disable_irq();
    __DMB();
    tx_head = next_head;
    i = (uint16_t)((tx_head + FARAWAY_TX_SIZE - tx_tail) & FARAWAY_TX_MASK);
    if (i > tx_high_water) tx_high_water = i;
    faraway_tx_start();
    __set_PRIMASK(irq);
    return true;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        vision_uart_tx_complete(huart);
        return;
    }
    if (huart->Instance == UART5 && opened) {
        tx_completed_bytes += tx_length;
        tx_tail = (uint16_t)((tx_tail + tx_length) & FARAWAY_TX_MASK);
        tx_length = 0U;
        tx_next_ms = HAL_GetTick() + (tx_fast ? 0U : FARAWAY_TX_GAP_MS);
        if (tx_fast) faraway_tx_start();
    }
}

static uint32_t boot_reset_flags;

void faraway_set_reset_flags(uint32_t flags)
{
    boot_reset_flags = flags;
}

static uint8_t mission_wire_reason(void)
{
    return (uint8_t)(task_info.reason | (hui_ku_controls() ? U5_KEY2_MISSION_FLAG : 0U));
}

bool faraway_init(void)
{
    if (opened) {
        return true;
    }
    if (huart5.Instance != UART5) {
        return false;
    }
#ifdef RCC_AHB1ENR_CCMDATARAMEN
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;
    (void)RCC->AHB1ENR;
#endif
    rx_head = 0U;
    rx_tail = 0U;
    rx_fault = false;
    tx_head = 0U;
    tx_tail = 0U;
    tx_length = 0U;
    tx_fast = false;
    line_length = 0U;
    discard_line = false;
    command_seen = command_status = 0; command_id = 0;
    steer_stream = 0; steer_stream_tick = steer_last = 0;
    g_faraway_rx_overflow_count = 0U;
    g_faraway_uart_error_count = 0U;
    g_faraway_tx_drop_count = 0U;
    tx_next_ms = HAL_GetTick();
    tx_seq = tx_high_water = camera_wire_cost = 0;
    tx_budget = U5_MAX_WIRE;
    hui_log.moving_credit = HUI_MOVING_CREDIT_MAX;
    tx_completed_bytes = 0;
    budget_tick = next_live = next_camera = camera_deadline = next_track = tx_next_ms;
    next_stats = tx_next_ms + 1000U;
    live_pending = history_pending = false;
    control_pending = info_pending = sync_requested = true;
    hui_log.meta_pending = true;
    merged_snapshots = event_overflow = 0;
    ack_head = ack_count = event_head = event_count = error_head = error_count = 0;
    observed_step = step;
    observed_reason = mission_wire_reason();
    map_epoch = field_map.epoch;
    memset(map_delivered, 0, sizeof(map_delivered));
    map_cursor = sync_id = 0;
    sync_active = sector_view = false;
    opened = true;
    __HAL_UART_CLEAR_OREFLAG(&huart5);
    if (HAL_UART_Receive_IT(&huart5, &rx_byte, 1U) != HAL_OK) {
        opened = false;
        g_faraway_uart_error_count++;
        return false;
    }
    return true;
}

void faraway_uart_rx_complete(UART_HandleTypeDef *huart)
{
    uint16_t next;

    if (huart->Instance != UART5 || !opened) {
        return;
    }
    next = (uint16_t)((rx_head + 1U) & FARAWAY_RX_MASK);
    if (next == rx_tail) {
        rx_fault = true;
        g_faraway_rx_overflow_count++;
    } else {
        rx_buffer[rx_head] = rx_byte;
        rx_head = next;
    }
    if (HAL_UART_Receive_IT(huart, &rx_byte, 1U) != HAL_OK) {
        rx_fault = true;
        g_faraway_uart_error_count++;
    }
}

void faraway_uart_error(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART5 || !opened) {
        return;
    }
    g_faraway_uart_error_count++;
    rx_fault = true;
    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    if (HAL_UART_Receive_IT(huart, &rx_byte, 1U) != HAL_OK) {
        g_faraway_uart_error_count++;
    }
}

static char *faraway_trim(char *text)
{
    char *end;

    while (*text == ' ' || *text == '\t') {
        text++;
    }
    end = text + strlen(text);
    while (end > text && (end[-1] == ' ' || end[-1] == '\t')) {
        *--end = '\0';
    }
    return text;
}

static unsigned telemetry_fault(void)
{
    if (!strcmp(vision.fault_code, "waiting_rv3")) return 1;
    if (!strcmp(vision.fault_code, "invalid_packet")) return 2;
    if (!strcmp(vision.fault_code, "uart_error")) return 3;
    if (!strcmp(vision.fault_code, "vision_timeout")) return 4;
    if (!strcmp(vision.fault_code, "upper_unavailable")) return 5;
    return 0;
}

static U5_Pose wire_pose(const FieldPose *pose)
{
    U5_Pose result;
    result.x_mm = (int32_t)(pose->x * 10.0f);
    result.y_mm = (int32_t)(pose->y * 10.0f);
    result.yaw_cdeg = (int32_t)fmodf(pose->yaw * 18000.0f / 3.14159265358979323846f, 36000.0f);
    return result;
}

static U5_Observation wire_observation(const VisionObservation *obs, uint32_t now)
{
    U5_Observation out;
    uint32_t elapsed = now - obs->updated_ms;
    out.frame = obs->frame_id;
    out.age = obs->age_ms;
    out.status = (uint8_t)obs->status;
    out.flags = 0;
    out.count = 0;
    if (out.age != UINT32_MAX && elapsed >= UINT32_MAX - out.age)
        out.age = UINT32_MAX - 1U;
    else if (out.age != UINT32_MAX)
        out.age += elapsed;
    if (obs->fresh && out.age <= VSP_TIMEOUT_MS) {
        out.flags = U5_FRESH | (obs->available ? U5_AVAILABLE : 0);
        out.count = obs->count;
        if (out.count > U5_MAX_OBJECTS) {
            out.status = VISION_OBS_OVERFLOW;
            out.flags = out.count = 0;
        }
    } else if (obs->fresh) {
        out.status = VISION_OBS_STALE;
    }
    return out;
}

static void fill_live_cameras(U5_Live *live, uint32_t now)
{
    /* Reserve the LIVE header and both observation headers. Keep all lower
     * objects, then fit as many complete upper entries as the UART5 packet allows. */
    unsigned i, room=U5_MAX_PAYLOAD-25U-2U*11U;
    live->flags |= U5_HAS_UPPER | U5_HAS_LOWER;
    live->upper = wire_observation(&vision.upper, now);
    live->lower = wire_observation(&vision.lower, now);
    if ((live->upper.flags & U5_FRESH) && field_map.aligned && field_map.frame == live->upper.frame) {
        live->upper.flags |= U5_ALIGNED;
        live->observed = wire_pose(&field_map.observed);
        room-=12U;
    }
    for (i = 0; i < live->lower.count; ++i) {
        const VisionObject *o = &vision.lower.objects[i];
        U5_LowerObject *out = &live->lower_objects[i];
        out->kind = (uint8_t)o->kind;
        out->flags = o->in_roi ? U5_IN_ROI : 0;
        if (o->inside_valid && live->lower.age < 150U) {
            out->flags |= U5_HAS_ZONE | (o->object_inside ? U5_INSIDE : 0);
            out->zone = (uint8_t)o->zone_kind;
        }
        room-=2U+!!(out->flags&U5_HAS_ZONE);
    }
    for (i = 0; i < live->upper.count; ++i) {
        const VisionObject *o = &vision.upper.objects[i];
        const FieldPoint *p = &field_map.points[i];
        U5_UpperObject *out = &live->upper_objects[i];
        unsigned bytes;
        out->kind = (uint8_t)o->kind;
        out->flags = 0;
        if (o->distance_mm >= 0) {
            out->flags |= U5_DISTANCE;
            out->distance = (uint16_t)o->distance_mm;
        }
        if (o->angle_present) {
            out->flags |= U5_ANGLE;
            out->angle = (int16_t)(o->angle * 100.0f + (o->angle < 0 ? -0.5f : 0.5f));
        }
        if (o->position_present) {
            out->flags |= U5_RAW_XY;
            out->raw_x = o->x_mm;
            out->raw_y = o->y_mm;
            if ((live->upper.flags & U5_AVAILABLE) && live->upper.age < 150U &&
                (out->flags & U5_DISTANCE) && (out->flags & U5_ANGLE) &&
                o->distance_valid && o->angle_valid)
                out->flags |= U5_VALID;
        }
        if ((live->upper.flags & U5_ALIGNED) && i < field_map.count && p->present) {
            out->flags |= U5_FIELD_XY;
            out->field_x = (int32_t)(p->x * 10.0f);
            out->field_y = (int32_t)(p->y * 10.0f);
            out->track_id = p->track_id;
            out->radius = (uint16_t)(p->radius * 10.0f);
        }
        bytes=2U+2U*!!(out->flags&U5_DISTANCE)+2U*!!(out->flags&U5_ANGLE)+
              8U*!!(out->flags&U5_RAW_XY)+14U*!!(out->flags&U5_FIELD_XY);
        if (bytes>room) {
            live->upper.count=(uint8_t)i;
            live->upper.flags|=U5_PARTIAL;
            break;
        }
        room-=bytes;
    }
}

static uint16_t encode_live(uint32_t now, bool cameras)
{
    U5_Live live;
    uint8_t inside = task_info.inside_frames > 15U ? 15U : task_info.inside_frames;
    uint8_t outside = task_info.outside_frames > 15U ? 15U : task_info.outside_frames;
    live.step = step;
    live.reason = mission_wire_reason();
    live.held_kind = task_info.held_kind;
    live.roi_counts = (uint8_t)(inside | (outside << 4));
    live.servo = servo_angle;
    live.flags = (uint8_t)((telemetry_fault() << 5) |
                 (vision.connected ? U5_LINK : 0) |
                 (imu.ready ? U5_IMU_READY : 0) |
                 (field_map.heading_valid ? U5_HEADING : 0));
    live.robot = wire_pose(&field_map.robot);
    live.imu_age = imu.ready ? now - imu.tick : 0;
    live.imu_yaw = imu.ready ? (uint16_t)(imu.raw_yaw * 100.0f + 0.5f) : 0;
    if (cameras) fill_live_cameras(&live, now);
    payload.length = 0;
    U5_LivePayload(&payload, &live);
    return U5_Frame(packet, U5_LIVE, tx_seq, now, &payload);
}

static void put_track(const FieldTrack *t)
{
    U5_Track track;
    track.epoch = field_map.epoch;
    track.map_rev = field_map.revision;
    track.count = field_map.track_count;
    track.unmapped = field_map.unmapped_count;
    track.id = t->id;
    track.revision = t->revision;
    track.kind = t->kind;
    track.flags = (uint8_t)((t->visible ? 1 : 0) | (t->review ? 2 : 0));
    track.x_mm = (int32_t)(t->x * 10.0f);
    track.y_mm = (int32_t)(t->y * 10.0f);
    track.radius = (uint16_t)((FIELD_MATCH_BASE_CM + FIELD_MATCH_DISTANCE_SCALE * t->distance) * 10.0f);
    track.seen = t->seen_ms;
    track.position = t->position_ms;
    track.observations = t->observations;
    U5_TrackPayload(&payload, &track);
}

static void put_history(const FieldTrack *track)
{
    unsigned i;
    put_track(track);
    U5_U8(&payload, track->history_count);
    for (i = 0; i < track->history_count; ++i) {
        const FieldSample *h = &track->history[(track->history_next + FIELD_TRACK_HISTORY -
                                                track->history_count + i) % FIELD_TRACK_HISTORY];
        U5_U32(&payload, h->tick);
        U5_U32(&payload, (uint32_t)(int32_t)(h->x * 10.0f));
        U5_U32(&payload, (uint32_t)(int32_t)(h->y * 10.0f));
        U5_U8(&payload, h->accepted);
    }
}

/* Keep 39 B available for the next state message before starting optional
 * traffic. Only ACK and EVENT bypass the bucket. */
static bool send_encoded(uint16_t length, unsigned reserve, bool urgent)
{
    if (!length) {
        ++g_faraway_tx_drop_count;
        return false;
    }
    if (!urgent && tx_budget < (uint16_t)(length + reserve)) return false;
    if (!faraway_send(packet, length)) return false;
    ++tx_seq;
    hui_log.moving_credit -= (int32_t)length * 1000;
    if (hui_log.moving_credit < HUI_MOVING_CREDIT_MIN)
        hui_log.moving_credit = HUI_MOVING_CREDIT_MIN;
    if (!urgent) tx_budget = (uint16_t)(tx_budget - length);
    return true;
}

static bool send_payload(U5_Type type, uint32_t tick, unsigned reserve, bool urgent)
{
    return send_encoded(U5_Frame(packet, type, tx_seq, tick, &payload), reserve, urgent);
}

static void refill_budget(uint32_t now)
{
    uint32_t elapsed = now - budget_tick;
    uint32_t replenished = elapsed >= U5_MAX_WIRE ? U5_MAX_WIRE : tx_budget + elapsed * 2U;
    tx_budget = (uint16_t)(replenished > U5_MAX_WIRE ? U5_MAX_WIRE : replenished);
    if (elapsed >= 2000U) {
        hui_log.moving_credit = HUI_MOVING_CREDIT_MAX;
    } else {
        hui_log.moving_credit += (int32_t)elapsed * 1500;
        if (hui_log.moving_credit > HUI_MOVING_CREDIT_MAX)
            hui_log.moving_credit = HUI_MOVING_CREDIT_MAX;
    }
    budget_tick = now;
}

/* Background traffic may use the credits the observed camera packet and the
 * intervening heartbeat slots will not need by the 400 ms camera deadline. */
static unsigned background_reserve(uint32_t now)
{
    int32_t until_camera = (int32_t)(camera_deadline - now);
    int32_t heartbeat_window = (int32_t)(camera_deadline - next_live);
    unsigned occupied = heartbeat_window > 0 ? ((unsigned)heartbeat_window + 99U) / 100U : 0;
    unsigned needed = camera_wire_cost + occupied * LIVE_RESERVE;
    unsigned earned = until_camera > 0 ? (unsigned)until_camera * 2U : 0;
    return needed > earned + LIVE_RESERVE ? needed - earned : LIVE_RESERVE;
}

static bool wheels_stopped(void)
{
    const float cm_per_count = wheel_diameter * 3.1415926f / (float)ODOM_ENCODER_COUNTS_PER_REV;
    return !(Motor_DriveEnabled() || fabsf(encoder1.speed * cm_per_count) > 2.0f ||
             fabsf(encoder2.speed * cm_per_count) > 2.0f || fabsf(encoder3.speed * cm_per_count) > 2.0f ||
             fabsf(encoder4.speed * cm_per_count) > 2.0f);
}

static bool hui_can_pause_telemetry(void)
{
    return hui_log.sealed && !hui_log.active && !heading_log.active &&
           (!step || step == 51U || first_delivery_controls()) && wheels_stopped();
}

static bool hui_streaming(uint32_t now)
{
    return hui_log.schema==3U && (hui_log.active ||
        (hui_log.sealed && hui_log.stream_client && hui_log.saved_seq<hui_log.seq &&
         now-hui_log.quiet_tick<HUI_QUIET_TIMEOUT_MS));
}

static bool send_hui_meta(uint32_t now)
{
    U5_U32(&payload, hui_log.boot);
    U5_U32(&payload, hui_log.session);
    U5_U32(&payload, hui_log.seq);
    U5_U32(&payload, hui_log.dropped);
    U5_U32(&payload, hui_log.start_tick);
    U5_U32(&payload, hui_log.end_tick);
    U5_U16(&payload, hui_log.records);
    U5_U8(&payload, hui_log.active ? 1U : hui_log.sealed ? 2U : 0U);
    U5_U8(&payload, hui_log.schema ? hui_log.schema : HUI_SCHEMA_VERSION);
    if (hui_log.schema==3U) U5_U32(&payload,hui_log.saved_seq);
    if (!send_payload(U5_KEY2_META, now,
        hui_log.quiet||hui_streaming(now)?0U:background_reserve(now), false)) return false;
    hui_log.meta_tick=now;
    hui_log.meta_pending = false;
    return true;
}

static bool send_heading_meta(uint32_t now)
{
    U5_U32(&payload, heading_log.session);
    U5_U32(&payload, heading_log.start_tick);
    U5_U32(&payload, heading_log.end_tick);
    U5_U32(&payload, heading_log.dropped);
    U5_U32(&payload, heading_log.missing);
    U5_U16(&payload, heading_log.count);
    U5_U16(&payload, HEADING_CAPACITY);
    U5_U8(&payload, heading_log.active ? 1U : heading_log.session ? 2U : 0U);
    U5_U8(&payload, ODOM_PERIOD_MS);
    U5_U32(&payload, ODOM_ENCODER_COUNTS_PER_REV);
    U5_F32(&payload, wheel_diameter);
    U5_F32(&payload, wheel_X_length);
    U5_F32(&payload, wheel_Y_length);
    U5_F32(&payload, ODOM_LATERAL_SCALE);
    U5_F32(&payload, ODOM_FORWARD_SCALE);
    if (!send_payload(U5_HEADING_META,now,background_reserve(now),false)) return false;
    heading_log.meta_pending = false;
    return true;
}

static bool send_heading_chunk(uint32_t now)
{
    uint16_t index, end;
    unsigned wheel;
    if (!wheels_stopped()) return false;
    end = heading_log.read_index + HEADING_CHUNK_SIZE;
    if (end > heading_log.count) end = heading_log.count;
    U5_U32(&payload, heading_log.session);
    U5_U16(&payload, heading_log.read_index);
    U5_U8(&payload, (uint8_t)(end-heading_log.read_index));
    for (index=heading_log.read_index; index<end; ++index) {
        const HeadingRecord *r = heading_at(index);
        U5_U32(&payload,r->tick);
        for (wheel=0; wheel<4; ++wheel) U5_U16(&payload,(uint16_t)r->wheel_delta[wheel]);
        U5_U16(&payload,(uint16_t)r->yaw_cdeg);
        U5_U16(&payload,r->flags);
    }
    if (!send_payload(U5_HEADING_CHUNK,now,background_reserve(now),false)) return false;
    heading_log.read_pending = false;
    return true;
}

static uint32_t hui_find_record(uint32_t seq)
{
    uint8_t header[HUI_LOG_HEADER];
    uint32_t offset=hui_log.head;
    while (offset < hui_log.used) {
        hui_copy(offset,header,sizeof(header),false);
        if (hui_read_u32(header) >= seq) break;
        offset += HUI_LOG_HEADER + header[9];
    }
    return offset;
}

static bool send_hui_chunk(uint32_t now)
{
    const bool stream=hui_streaming(now);
    const bool window=hui_log.window_left!=0U;
    unsigned reserve = hui_log.quiet||stream ? 0U : background_reserve(now);
    /* COBS framing and CRC add at most 15 bytes to these <=365B payloads. */
    unsigned overhead = reserve + 15U;
    int32_t available = window ? (int32_t)U5_MAX_PAYLOAD : (int32_t)tx_budget - (int32_t)overhead;
    unsigned max_payload, count = 0;
    uint32_t offset, scan_next;
    uint8_t header[HUI_LOG_HEADER];

    if (!window && hui_log.active && !stream) {
        int32_t moving = hui_log.moving_credit / 1000 - 15;
        if (moving < available) available = moving;
    }
    if (available < (int32_t)HUI_CHUNK_HEADER) return false;
    max_payload = (unsigned)available;
    if (!window && max_payload > HUI_CHUNK_TARGET) max_payload = HUI_CHUNK_TARGET;
    offset = hui_find_record(hui_log.read_seq);
    payload.length = HUI_CHUNK_HEADER;
    while (offset < hui_log.used) {
        unsigned length;
        hui_copy(offset,header,sizeof(header),false);
        length = HUI_LOG_HEADER + header[9];
        if (payload.length + length > max_payload) break;
        hui_copy(offset,payload.bytes + payload.length,length,false);
        payload.length += length;
        offset += length;
        ++count;
    }
    scan_next=hui_log.seq;
    if (offset<hui_log.used) {
        hui_copy(offset,header,sizeof(header),false);
        scan_next=hui_read_u32(header);
    }
    /* Wait for credit rather than sending an empty chunk at a present record. */
    if (!count && offset < hui_log.used && scan_next == hui_log.read_seq) return false;

    hui_write_u32(payload.bytes, hui_log.boot);
    hui_write_u32(payload.bytes + 4U, hui_log.session);
    hui_write_u32(payload.bytes + 8U, hui_log.read_seq);
    hui_write_u32(payload.bytes + 12U, scan_next);
    const bool more=window && hui_log.window_left>1U && scan_next<hui_log.seq;
    payload.bytes[16] = (uint8_t)(count | (more ? HUI_CHUNK_MORE : 0U));
    if (!send_payload(U5_KEY2_CHUNK, now, reserve, window)) return false;
    if (scan_next>hui_log.sent_seq) hui_log.sent_seq=scan_next;
    hui_log.read_pending = more;
    hui_log.window_left = more ? hui_log.window_left-1U : 0U;
    if (more) hui_log.read_seq=scan_next;
    return true;
}

static bool send_live(uint32_t now)
{
    bool cameras = (int32_t)(now - next_camera) >= 0;
    uint16_t length = encode_live(now, cameras);
    if (cameras && length) camera_wire_cost = length;
    if (cameras && (!length || tx_budget < length)) {
        if (!send_encoded(encode_live(now, false), 0, false)) return false;
        next_camera = (int32_t)(now - camera_deadline) >= 0 ? next_live : next_live + 100U;
        ++merged_snapshots;
    } else {
        if (!send_encoded(length, 0, false)) return false;
        if (cameras) {
            next_camera = next_live + 100U;
            camera_deadline = next_live + 300U;
        }
    }
    live_pending = false;
    return true;
}

void faraway_task_observe(void)
{
    const uint8_t reason = mission_wire_reason();
    if (!opened || (step == observed_step && reason == observed_reason)) return;
    observed_step = step;
    observed_reason = reason;
    if (event_count >= EVENT_CAPACITY) {
        ++event_overflow;
    } else {
        unsigned slot = (event_head + event_count) % EVENT_CAPACITY;
        events[slot].tick = HAL_GetTick();
        events[slot].step = observed_step;
        events[slot].reason = observed_reason;
        ++event_count;
    }
}

static void command_error(U5_Error reason)
{
    unsigned slot;
    if (error_count >= ERROR_CAPACITY) {
        ++g_faraway_tx_drop_count;
        return;
    }
    slot = (error_head + error_count) % ERROR_CAPACITY;
    errors[slot].tick = HAL_GetTick();
    errors[slot].reason = reason;
    ++error_count;
}

static bool send_ack(void)
{
    const Ack *ack = &acks[ack_head];
    U5_U32(&payload, ack->id);
    U5_U8(&payload, ack->status);
    U5_U8(&payload, ack->step);
    if (!send_payload(U5_ACK, ack->tick, 0, true)) return false;
    ack_head = (ack_head + 1U) % ACK_CAPACITY;
    --ack_count;
    return true;
}

static bool send_event(void)
{
    const Event *event = &events[event_head];
    U5_U8(&payload, event->step);
    U5_U8(&payload, event->reason);
    if (!send_payload(U5_EVENT, event->tick, 0, true)) return false;
    event_head = (event_head + 1U) % EVENT_CAPACITY;
    --event_count;
    return true;
}

static bool send_error(void)
{
    const ErrorReply *reply = &errors[error_head];
    U5_U8(&payload, (uint8_t)reply->reason);
    if (!send_payload(U5_ERROR, reply->tick, LIVE_RESERVE, false)) return false;
    error_head = (error_head + 1U) % ERROR_CAPACITY;
    --error_count;
    return true;
}

static void send_info(uint32_t now)
{
    const U5_Pose origin = {(int32_t)(FIELD_START_X_CM * 10.0f),
                            (int32_t)(FIELD_START_Y_CM * 10.0f),
                            (int32_t)(FIELD_START_YAW_DEG * 100.0f)};
    const U5_Pose extrinsic = {(int32_t)(FIELD_VISION_X_CM * 10.0f),
                               (int32_t)(FIELD_VISION_Y_CM * 10.0f),
                               (int32_t)(FIELD_VISION_YAW_DEG * 100.0f)};
    U5_U32(&payload, field_map.epoch);
    U5_PutPose(&payload, &origin);
    U5_PutPose(&payload, &extrinsic);
    U5_U16(&payload, 0x03EFU | U5_CAP_LOG_WINDOW);
    U5_U32(&payload, boot_reset_flags);
    if (send_payload(U5_INFO, now, LIVE_RESERVE, false)) info_pending = false;
}

static void send_control(uint32_t now)
{
    U5_U8(&payload, command_seen);
    if (command_seen) {
        U5_U32(&payload, command_id);
        U5_U8(&payload, command_status);
    }
    U5_U8(&payload, goto_target.valid);
    if (goto_target.valid) {
        U5_U16(&payload, (uint16_t)(goto_target.x * 10.0f));
        U5_U16(&payload, (uint16_t)(goto_target.y * 10.0f));
        U5_F32(&payload, goto_target.speed);
    }
    if (send_payload(U5_CONTROL, now, LIVE_RESERVE, false)) {
        control_pending = false;
        sent_target = goto_target;
    }
}

static uint16_t sector_coord_mm(float cm)
{
    float mm=cm*10.0f;
    if (mm>32767.0f) return 32767U;
    if (mm< -32768.0f) return 32768U;
    return (uint16_t)(int16_t)lroundf(mm);
}

static bool record_replay_payload(uint8_t kind,uint32_t now)
{
    const uint32_t before=hui_log.used;
    hui_log_record(kind,now,payload.bytes,(uint8_t)payload.length);
    return hui_log.used!=before;
}

static void record_replay_motion(uint32_t now,bool final)
{
    const uint8_t drive=Motor_DriveEnabled();
    const Encoder_t *wheels[]={&encoder1,&encoder2,&encoder3,&encoder4};
    const float cm_per_count=wheel_diameter*3.1415926f/(float)ODOM_ENCODER_COUNTS_PER_REV;
    const float target_scale=ENCODER_SPEED_AT_PWM1000*.001f*cm_per_count;
    int16_t targets[4];
    uint16_t pwm[4];
    unsigned i;
    if (!final && replay.motion_seen && step==replay.stage && drive==replay.drive &&
        servo_angle==replay.grip && now-replay.motion_tick<200U) return;
    payload.length=0;
    U5_U8(&payload,step);
    U5_U8(&payload,(uint8_t)(drive | (field_map.heading_valid?2U:0U)));
    U5_U16(&payload,(uint16_t)servo_angle);
    U5_U16(&payload,sector_coord_mm(field_map.robot.x));
    U5_U16(&payload,sector_coord_mm(field_map.robot.y));
    U5_U16(&payload,(uint16_t)(int16_t)lroundf(remainderf(field_map.robot.yaw,6.283185307f)*5729.577951f));
    U5_U16(&payload,(uint16_t)chase_speed_tenths(body_motion.target_forward));
    U5_U16(&payload,(uint16_t)chase_speed_tenths(body_motion.target_right));
    U5_U16(&payload,(uint16_t)chase_speed_tenths(body_motion.target_turn));
    Motor_GetWheelTargets(targets);
    Motor_GetWheelPwm(pwm);
    for (i=0;i<4;++i) {
        U5_U16(&payload,(uint16_t)chase_speed_tenths(targets[i]*target_scale));
        U5_U16(&payload,(uint16_t)chase_speed_tenths(wheels[i]->speed*cm_per_count));
        U5_U16(&payload,pwm[i]);
    }
    record_replay_payload(FIRST_LOG_MOTION,now);
    replay.motion_seen=true; replay.motion_tick=now;
    replay.stage=step; replay.drive=drive; replay.grip=servo_angle;
}

void faraway_replay_stop(uint32_t tick)
{
    if (hui_log.active && hui_log.schema==3U) record_replay_motion(tick,true);
}

static void replay_map_header(uint32_t epoch,bool reset)
{
    payload.length=0;
    U5_U32(&payload,epoch);
    U5_U8(&payload,reset);
    U5_U8(&payload,0); /* Count is filled as entries are appended. */
}

static bool replay_map_entry(const ReplayTrack *track,uint8_t kind,uint32_t now)
{
    bool saved=true;
    if (payload.length+12U>UINT8_MAX) {
        saved=record_replay_payload(FIRST_LOG_MAP,now);
        replay_map_header(field_map.epoch,false);
    }
    ++payload.bytes[5];
    U5_U32(&payload,track->id);
    U5_U16(&payload,(uint16_t)track->x);
    U5_U16(&payload,(uint16_t)track->y);
    U5_U16(&payload,track->radius);
    U5_U8(&payload,kind);
    U5_U8(&payload,track->flags);
    return saved;
}

static void record_replay_map(uint32_t now)
{
    ReplayTrack next[FIELD_TRACK_CAPACITY];
    const bool reset=replay.epoch!=field_map.epoch || !replay.scene_seen;
    const unsigned old_count=reset?0U:replay.count;
    unsigned i,j;
    bool saved=true;
    replay_map_header(field_map.epoch,reset);
    for (i=0;i<field_map.track_count;++i) {
        const FieldTrack *t=&field_tracks[i];
        const ReplayTrack item={t->id,(int16_t)sector_coord_mm(t->x),(int16_t)sector_coord_mm(t->y),
            (uint16_t)((FIELD_MATCH_BASE_CM+FIELD_MATCH_DISTANCE_SCALE*t->distance)*10.0f),
            t->kind,(uint8_t)((t->visible?1U:0U)|(t->review?2U:0U))};
        next[i]=item;
        for (j=0;j<old_count && replay.tracks[j].id!=item.id;++j) {}
        if (j==old_count || memcmp(&replay.tracks[j],&item,sizeof(item)))
            if (!replay_map_entry(&item,item.kind,now)) saved=false;
    }
    for (i=0;i<old_count;++i) {
        for (j=0;j<field_map.track_count && next[j].id!=replay.tracks[i].id;++j) {}
        if (j==field_map.track_count)
            if (!replay_map_entry(&replay.tracks[i],0,now)) saved=false;
    }
    if (reset || payload.bytes[5])
        if (!record_replay_payload(FIRST_LOG_MAP,now)) saved=false;
    if (saved) {
        memcpy(replay.tracks,next,field_map.track_count*sizeof(next[0]));
        replay.count=field_map.track_count;
        replay.epoch=field_map.epoch;
        replay.scene_seen=true;
    }
}

static void record_replay_scene(uint32_t now)
{
    const FieldMaterialMap *map=&field_material_map;
    U5_Live live;
    unsigned i;
    const bool initial=!replay.scene_seen;
    if (!initial && now-replay.map_tick<250U) return;
    replay.map_tick=now;
    record_replay_map(now);

    payload.length=0;
    U5_U32(&payload,map->frame);
    U5_U8(&payload,map->count);
    U5_U8(&payload,(map->observed && field_map.aligned && field_map.frame==map->frame &&
                     now-map->captured_ms<=400U)?map->first_current:map->count);
    for (i=0;i<map->count;++i) {
        const FieldMaterial *p=&map->points[i];
        U5_U8(&payload,(uint8_t)(p->kind|(p->in_safety_zone?0x80U:0U)));
        U5_U16(&payload,sector_coord_mm(p->x));
        U5_U16(&payload,sector_coord_mm(p->y));
    }
    if (replay.sector_size!=payload.length || memcmp(replay.sector,payload.bytes,payload.length)) {
        if (record_replay_payload(FIRST_LOG_SECTOR,now)) {
            memcpy(replay.sector,payload.bytes,payload.length);
            replay.sector_size=(uint8_t)payload.length;
        }
    }

    live.flags=0;
    fill_live_cameras(&live,now);
    if (!initial && live.upper.frame==replay.upper_frame && live.upper.status==replay.upper_status) return;
    payload.length=0;
    U5_U32(&payload,live.upper.frame);
    U5_U16(&payload,(uint16_t)(live.upper.age>=UINT16_MAX?UINT16_MAX:live.upper.age));
    U5_U8(&payload,live.upper.status);
    U5_U8(&payload,live.upper.flags);
    U5_U8(&payload,0);
    for (i=0;i<live.upper.count;++i) {
        const U5_UpperObject *p=&live.upper_objects[i];
        if (!(p->flags&U5_FIELD_XY)) continue;
        ++payload.bytes[8];
        U5_U8(&payload,p->kind);
        U5_U16(&payload,sector_coord_mm(p->field_x*.1f));
        U5_U16(&payload,sector_coord_mm(p->field_y*.1f));
        U5_U32(&payload,p->track_id);
    }
    if (record_replay_payload(FIRST_LOG_UPPER_POINTS,now)) {
        replay.upper_frame=live.upper.frame;
        replay.upper_status=live.upper.status;
    }
}

static void put_material_map(uint32_t now)
{
    const FieldMaterialMap *map=&field_material_map;
    unsigned i;
    U5_U8(&payload,(uint8_t)MATERIAL_SECTOR_HALF_DEG);
    U5_U8(&payload,(uint8_t)MATERIAL_SECTOR_MIN_CM);
    U5_U8(&payload,(uint8_t)MATERIAL_SECTOR_MAX_CM);
    U5_U32(&payload,map->frame);
    U5_U32(&payload,map->captured_ms);
    U5_U32(&payload,map->dropped);
    U5_U8(&payload,map->observed);
    U5_U8(&payload,map->count);
    /* Historical positions occupy the prefix, followed by the latest frame. */
    U5_U8(&payload,(map->observed && field_map.aligned && field_map.frame==map->frame &&
                    now-map->captured_ms<=400U)?map->first_current:map->count);
    for (i=0; i<map->count; ++i) {
        const FieldMaterial *point=&map->points[i];
        U5_U8(&payload,(uint8_t)(point->kind | (point->in_safety_zone?0x80U:0U)));
        U5_U16(&payload,sector_coord_mm(point->x));
        U5_U16(&payload,sector_coord_mm(point->y));
    }
}

static bool send_stats(uint32_t now)
{
    U5_U32(&payload, field_map.epoch);
    U5_U32(&payload, field_map.revision);
    U5_U32(&payload, field_map.unmapped_count);
    U5_U8(&payload, field_map.track_count);
    U5_U32(&payload, vision.rx_packets);
    U5_U32(&payload, vision.bad_packets);
    U5_U32(&payload, vision.uart_errors);
    U5_U32(&payload, g_faraway_tx_drop_count);
    U5_U32(&payload, tx_completed_bytes);
    U5_U32(&payload, merged_snapshots);
    U5_U32(&payload, event_overflow);
    U5_U32(&payload, g_faraway_uart_error_count);
    U5_U16(&payload, tx_high_water);
    if (sector_view) put_material_map(now);
    if (!send_payload(U5_STATS, now, background_reserve(now), false)) return false;
    next_stats += ((now - next_stats) / 1000U + 1U) * 1000U;
    return true;
}

static bool send_steer(uint32_t now)
{
    U5_U8(&payload, steer_state.source);
    U5_U32(&payload, steer_state.source ? now - steer_state.tick : 0);
    U5_F32(&payload, pid_steer.target);
    U5_F32(&payload, pid_steer.current);
    U5_F32(&payload, pid_steer.error_now);
    U5_F32(&payload, pid_steer.output);
    U5_F32(&payload, steer_state.p);
    U5_F32(&payload, steer_state.i);
    U5_F32(&payload, steer_state.d);
    U5_F32(&payload, pid_steer.kp);
    U5_F32(&payload, pid_steer.ki);
    U5_F32(&payload, pid_steer.kd);
    if (!send_payload(U5_STEER, now, background_reserve(now), false)) return false;
    steer_last = now;
    return true;
}

static const FieldTrack *find_track(uint32_t epoch, uint32_t id)
{
    unsigned i;
    if (!id || epoch != field_map.epoch) return NULL;
    for (i = 0; i < field_map.track_count; ++i)
        if (field_tracks[i].id == id) return &field_tracks[i];
    return NULL;
}

static bool send_history(uint32_t now)
{
    const FieldTrack *track = find_track(history_epoch, history_id);
    if (!track) {
        history_pending = false;
        command_error(U5_ERR_HIST_UNAVAILABLE);
        return false;
    }
    put_history(track);
    if (!send_payload(U5_HISTORY, now, background_reserve(now), false)) return false;
    history_pending = false;
    return true;
}

static int find_dirty_track(bool new_only)
{
    unsigned i;
    for (i = 0; i < field_map.track_count; ++i) {
        unsigned slot = (map_cursor + i) % field_map.track_count;
        if (sector_view && field_tracks[slot].kind>=VISION_GREEN && field_tracks[slot].kind<=VISION_BLUE) continue;
        /* Unsent baseline items already carry the complete current track. */
        if (sync_requested || (sync_active && slot >= sync_index && slot < sync_total)) continue;
        if (!map_delivered[slot] ||
            (!new_only && map_sent[slot] != field_tracks[slot].revision)) return (int)slot;
    }
    return -1;
}

static void note_track_sent(unsigned slot)
{
    map_sent[slot] = field_tracks[slot].revision;
    map_delivered[slot] = 1;
}

static bool send_track(uint32_t now)
{
    int slot = find_dirty_track(true);
    if (slot < 0) slot = find_dirty_track(false);
    if (slot < 0) return false;
    put_track(&field_tracks[slot]);
    if (!send_payload(U5_TRACK, now, background_reserve(now), false)) return false;
    note_track_sent((unsigned)slot);
    map_cursor = ((unsigned)slot + 1U) % field_map.track_count;
    next_track = now + 334U;
    return true;
}

static bool send_map_sync(uint32_t now)
{
    uint8_t phase, index;
    if (sync_requested) {
        sync_requested = false;
        sync_active = true;
        sync_started = false;
        sync_index = 0;
        sync_total = field_map.track_count;
        ++sync_id;
    }
    if (!sync_active) return false;
    phase = !sync_started ? 0 : (sync_index < sync_total ? 1 : 2);
    index = sync_index;
    U5_U16(&payload, sync_id);
    U5_U8(&payload, phase);
    U5_U8(&payload, index);
    U5_U8(&payload, sync_total);
    U5_U32(&payload, map_epoch);
    if (phase == 1U) put_track(&field_tracks[index]);
    if (!send_payload(U5_MAP_SYNC, now, background_reserve(now), false)) return false;
    if (phase == 0U) sync_started = true;
    else if (phase == 1U) {
        note_track_sent(index);
        ++sync_index;
    } else {
        sync_active = false;
    }
    return true;
}

void faraway_report(void)
{
    uint32_t now = HAL_GetTick();
    const bool stream=hui_streaming(now);
    if (!opened) return;
    refill_budget(now);
    if (hui_log.active && hui_log.schema==3U) {
        record_replay_motion(now,false);
        record_replay_scene(now);
    }
    if (hui_log.quiet && (now - hui_log.quiet_tick >= HUI_QUIET_TIMEOUT_MS ||
                         !hui_can_pause_telemetry())) hui_log.quiet = false;
    if (hui_log.quiet || stream) {
        next_live = next_camera = camera_deadline = now;
        live_pending = false;
    } else if ((int32_t)(now - next_live) >= 0) {
        const uint32_t slots = (now - next_live) / 100U + 1U;
        merged_snapshots += live_pending ? slots : slots - 1U;
        next_live += slots * 100U;
        live_pending = true;
    }
    if (steer_stream && now - steer_stream_tick > 6000U) steer_stream = 0;
    if (map_epoch != field_map.epoch) {
        map_epoch = field_map.epoch;
        memset(map_delivered, 0, sizeof(map_delivered));
        map_cursor = 0;
        info_pending = true;
        sync_requested = !sector_view;
    }
    tx_fast=stream && hui_log.fast_client;
    /* Keep at most one frame ahead of the active transfer so control ACKs stay prompt. */
    if (tx_fast ? ((tx_head-tx_tail)&FARAWAY_TX_MASK)>=U5_MAX_WIRE :
        tx_head!=tx_tail || (int32_t)(now-tx_next_ms)<0) return;

    payload.length = 0;
    if (ack_count) { (void)send_ack(); return; }
    if (stream && error_count && send_error()) return;
    if (stream) event_count=0;
    else if (event_count) { (void)send_event(); return; }
    if (hui_log.quiet || stream) {
        if ((hui_log.meta_pending || (stream && now-hui_log.meta_tick>=500U)) && send_hui_meta(now)) return;
        if (stream && info_pending) {
            send_info(now);
            if (!info_pending) return;
        }
        if (hui_log.read_pending) (void)send_hui_chunk(now);
        return;
    }
    if (live_pending) { (void)send_live(now); return; }
    if (error_count && send_error()) return;
    payload.length = 0;
    if (info_pending) { send_info(now); return; }
    if (control_pending || goto_target.valid != sent_target.valid ||
        (goto_target.valid && (goto_target.x != sent_target.x ||
         goto_target.y != sent_target.y || goto_target.speed != sent_target.speed))) {
        send_control(now);
        return;
    }
    if ((int32_t)(now - next_stats) >= 0 && send_stats(now)) return;
    payload.length = 0;
    if (history_pending) { (void)send_history(now); return; }
    payload.length = 0;
    if (hui_log.meta_pending && send_hui_meta(now)) return;
    payload.length = 0;
    if (hui_log.read_pending && send_hui_chunk(now)) return;
    payload.length = 0;
    if (heading_log.meta_pending && send_heading_meta(now)) return;
    payload.length = 0;
    if (heading_log.read_pending && send_heading_chunk(now)) return;
    payload.length = 0;
    if ((int32_t)(now - next_track) >= 0 && send_track(now)) return;
    payload.length = 0;
    if (steer_stream && now - steer_last >= 200U && send_steer(now)) return;
    payload.length = 0;
    (void)send_map_sync(now);
}

/* Checksummed, sequenced control lines. No implicit retries or legacy motion commands. */
static uint8_t command_uint(const char *s, uint32_t *value)
{
    uint32_t n = 0, digit;
    if (!*s) return 0;
    while (*s) {
        if (*s < '0' || *s > '9') return 0;
        digit = (uint32_t)(*s++ - '0');
        if (n > (UINT32_MAX-digit)/10U) return 0;
        n = n*10U+digit;
    }
    *value = n; return 1;
}
static void command_ack(uint32_t id, unsigned status)
{
    unsigned slot;
    if (ack_count >= ACK_CAPACITY) {
        ++g_faraway_tx_drop_count;
        return;
    }
    slot = (ack_head + ack_count) % ACK_CAPACITY;
    acks[slot].tick = HAL_GetTick();
    acks[slot].id = id;
    acks[slot].status = (uint8_t)status;
    acks[slot].step = step;
    ++ack_count;
}

static char *command_checksum(char *command, uint16_t *value)
{
    char *star = strrchr(command, '*');
    unsigned i, crc = 0, digit;
    if (!star || strlen(star + 1) != 4U) return NULL;
    for (i = 1; i <= 4U; ++i) {
        if (star[i] >= '0' && star[i] <= '9') digit = (unsigned)(star[i] - '0');
        else if (star[i] >= 'A' && star[i] <= 'F') digit = (unsigned)(star[i] - 'A' + 10);
        else if (star[i] >= 'a' && star[i] <= 'f') digit = (unsigned)(star[i] - 'a' + 10);
        else return NULL;
        crc = crc * 16U + digit;
    }
    *value = VSP_Crc16((const uint8_t *)command, (uint16_t)(star - command));
    return *value == crc ? star : NULL;
}

static void history_command(char *command)
{
    uint16_t checksum;
    char *star = command_checksum(command, &checksum);
    char *comma = strchr(command + 5, ',');
    uint32_t epoch, id;
    if (!star) {
        command_error(U5_ERR_CONTROL_CRC);
        return;
    }
    if (!comma || comma > star) {
        command_error(U5_ERR_CONTROL_FORMAT);
        return;
    }
    *star = *comma = 0;
    if (!command_uint(command + 5, &epoch) || !command_uint(comma + 1, &id)) {
        command_error(U5_ERR_CONTROL_FORMAT);
        return;
    }
    if (!find_track(epoch, id) ||
        (history_pending && (epoch != history_epoch || id != history_id))) {
        command_error(U5_ERR_HIST_UNAVAILABLE);
        return;
    }
    history_epoch = epoch;
    history_id = id;
    history_pending = true;
}
enum { HUI_READ, HUI_READ_QUIET, HUI_SAVE_ACK, HUI_READ_WINDOW };

static void hui_read_command(char *command, unsigned mode)
{
    uint32_t boot, session, first;
    char *separator = strchr(command, ',');
    char *next;

    if (!separator) return;
    *separator = 0;
    next = strchr(separator + 1, ',');
    if (!next) return;
    *next = 0;
    if (!command_uint(command, &boot) || !command_uint(separator + 1, &session) ||
        !command_uint(next + 1, &first)) return;
    if (!hui_log.boot || boot != hui_log.boot || !session || session != hui_log.session ||
        first > hui_log.seq) {
        hui_log.meta_pending = true;
        return;
    }
    if (mode==HUI_SAVE_ACK) {
        if (hui_log.schema==3U && first>hui_log.saved_seq && first<=hui_log.sent_seq) {
            uint8_t header[HUI_LOG_HEADER];
            while (hui_log.head<hui_log.used) {
                hui_copy(hui_log.head,header,sizeof(header),false);
                if (hui_read_u32(header)>=first) break;
                hui_log.head+=HUI_LOG_HEADER+header[9];
                --hui_log.records;
            }
            hui_log.saved_seq=first;
            hui_log.quiet_tick=HAL_GetTick();
            hui_log.meta_pending=true;
        }
        return;
    }
    if (mode==HUI_READ_WINDOW && hui_log.schema!=3U) return;
    if (hui_log.schema==3U) {
        hui_log.quiet_tick=HAL_GetTick();
        hui_log.stream_client=true;
    }
    hui_log.read_seq = first;
    hui_log.read_pending = true;
    hui_log.fast_client = mode==HUI_READ_WINDOW;
    hui_log.window_left = hui_log.fast_client ? HUI_WINDOW_FRAMES : 0U;
    if (mode==HUI_READ_QUIET && first < hui_log.seq && hui_can_pause_telemetry()) {
        hui_log.quiet = true;
        hui_log.quiet_tick = HAL_GetTick();
    }
}

static void heading_read_command(char *command)
{
    char *comma = strchr(command,',');
    uint32_t session, index;
    if (!comma) return;
    *comma = 0;
    if (!command_uint(command,&session) || !command_uint(comma+1,&index)) return;
    if (heading_log.active || !session || session != heading_log.session || index >= heading_log.count) {
        heading_log.meta_pending = true;
        return;
    }
    heading_log.read_index = (uint16_t)index;
    heading_log.read_pending = true;
}

static void faraway_command(char *command)
{
    char *star, *parts[6], *p;
    uint32_t id, args[3];
    unsigned count=1, i, status=3;
    uint16_t actual;
    uint8_t stop=0;
    command=faraway_trim(command);
    if (!strcmp(command,"MSEC")) {
        sector_view=true;
        sync_requested=sync_active=false;
        next_stats=HAL_GetTick();
        return;
    }
    if (!strcmp(command,"MAP")) { sector_view=false; sync_requested=true; return; }
    if (!strcmp(command,"GET")) {
        info_pending = control_pending = hui_log.meta_pending = true;
        return;
    }
    if (!strcmp(command,"HRUN?")) { heading_log.meta_pending = true; return; }
    if (!strncmp(command,"HREAD,",6U)) { heading_read_command(command+6U); return; }
    if (!strcmp(command, "KRUN?")) { hui_log.meta_pending = true; return; }
    if (!strncmp(command, "KRUN?,", 6U)) {
        uint32_t nonce;
        if (command_uint(command + 6, &nonce) && nonce && !hui_log.boot) hui_log.boot = nonce;
        hui_log.meta_pending = true;
        return;
    }
    if (!strncmp(command, "KREAD,", 6U)) { hui_read_command(command + 6U, HUI_READ); return; }
    if (!strncmp(command, "KREADQ,", 7U)) { hui_read_command(command + 7U, HUI_READ_QUIET); return; }
    if (!strncmp(command, "KREADW,", 7U)) { hui_read_command(command + 7U, HUI_READ_WINDOW); return; }
    if (!strncmp(command, "KACK,", 5U)) { hui_read_command(command + 5U, HUI_SAVE_ACK); return; }
    if (!strcmp(command, "KRESUME")) { hui_log.quiet = false; return; }
    if (!strncmp(command,"HIST,",5)) { history_command(command); return; }
    if (strncmp(command,"C1,",3)) { command_error(U5_ERR_TASK_CONTROL); return; }
    star=command_checksum(command,&actual);
    if (!star) { command_error(U5_ERR_CONTROL_CRC); return; }
    *star=0;parts[0]=command;
    for(p=command;*p;p++) if(*p==',') {
        *p=0;if(count>=6){command_error(U5_ERR_CONTROL_FORMAT);return;}
        parts[count++]=p+1;
    }
    if(count<4 || !command_uint(parts[1],&id)) {command_error(U5_ERR_CONTROL_FORMAT);return;}
    for(i=3;i<count;i++) if(!command_uint(parts[i],&args[i-3])){command_ack(id,3);return;}
    stop=count==4 && !strcmp(parts[2],"K") && args[0]==4;
    /* KEY4 is never blocked by sequence ordering. Older movement is rejected. */
    if(command_seen && (int32_t)(id-command_id)<=0) {
        if(stop) {Key_Press(KEY_4);control_pending=true;command_ack(id,0);return;}
        command_ack(id,id==command_id && actual==command_crc ? command_status : 4);return;
    }
    if(count==4 && !strcmp(parts[2],"K") && args[0]>=1 && args[0]<=4)
        status=Key_Press((uint8_t)(1U<<(args[0]-1U)));
    else if(count==6 && !strcmp(parts[2],"G") && args[0]<=3000 && args[1]<=3000 && args[2]>0) {
        if(Key_Read()&KEY_4)status=2;
        else status=task_goto_start(args[0]*0.1f,args[1]*0.1f,args[2]*0.1f)?0:3;
    }
    else if(count==6 && !strcmp(parts[2],"P"))
        status=steering_set_pid(args[0]*0.0001f,args[1]*0.0001f,args[2]*0.0001f)?0:3;
    else if(count==4 && !strcmp(parts[2],"H") && args[0]<=1)
        status=heading_control(id,args[0],HAL_GetTick());
    else if(count==4 && !strcmp(parts[2],"T") && args[0]<=1) {
        if(args[0] && !steer_stream)steer_last=HAL_GetTick()-200U;
        steer_stream=(uint8_t)args[0];steer_stream_tick=HAL_GetTick();status=0;
    }
    command_seen=1;command_id=id;command_crc=actual;command_status=(uint8_t)status;
    control_pending=true;
    command_ack(id,status);
}

void faraway_process(void)
{
    uint16_t i;
    uint8_t byte;
    uint32_t irq;

    if (!opened) {
        return;
    }
    for (i = 0U; i < FARAWAY_PROCESS_LIMIT; i++) {
        irq = __get_PRIMASK();
        __disable_irq();
        if (rx_fault) {
            rx_tail = rx_head;
            rx_fault = false;
            line_length = 0U;
            discard_line = true;
            __set_PRIMASK(irq);
            command_error(U5_ERR_RX_LOST);
            break;
        }
        if (rx_tail == rx_head) {
            faraway_tx_start();
            __set_PRIMASK(irq);
            break;
        }
        byte = rx_buffer[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) & FARAWAY_RX_MASK);
        __set_PRIMASK(irq);

        if (byte == '\r' || byte == '\n') {
            if (!discard_line && line_length != 0U) {
                line[line_length] = '\0';
                faraway_command(line);
                faraway_task_observe();
            }
            line_length = 0U;
            discard_line = false;
        } else if (!discard_line) {
            if (line_length >= FARAWAY_LINE_SIZE - 1U ||
                (byte < 0x20U && byte != '\t') || byte > 0x7EU) {
                line_length = 0U;
                discard_line = true;
                command_error(U5_ERR_LINE);
            } else {
                line[line_length++] = (char)byte;
            }
        }
    }
    /* Give command replies first selection of the newly available frame slot. */
    if (ack_count || error_count) faraway_report();
}
