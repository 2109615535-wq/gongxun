#ifndef HUI_KU_H
#define HUI_KU_H

#include <stdint.h>
#include "vision.h"

enum { HUI_KEY_PHYSICAL = 1, HUI_KEY_REMOTE };
enum { HUI_START_OK = 0, HUI_START_KEY4_HELD = 2, HUI_START_BUSY };

typedef enum {
    HUI_IDLE = 0,
    HUI_INIT = 80, HUI_SEEK, HUI_VISUAL, HUI_ALIGN, HUI_CONFIRM,
    HUI_REACQUIRE, HUI_COMPLETE, HUI_PROTECT,
    HUI_FAILED = 90
} HuiKuStage;

#define HUI_KU_TASK_STEP HUI_INIT
#define HUI_KEY3_RETURN_SPEED_CM_S 75.0f

/* blocked is HUI_START_OK, HUI_START_BUSY, or HUI_START_KEY4_HELD. */
uint8_t hui_ku_start(uint8_t source, uint8_t blocked);
/* Main-loop notification for each newly accepted USART6 upper frame. */
void hui_ku_observe_upper(void);
void hui_ku_update(uint8_t hazard);
/* Call only after the existing immediate-stop path has cleared the drive. */
void hui_ku_end(uint8_t source);
typedef uint8_t (*HuiMotionFilter)(HuiKuStage stage, float *forward, float *right, float *turn);
/* Field coordinates in cm, mirrored for the selected team. */
typedef struct { float zx, zy, gx, gy; VisionKind kind; } HuiKuZone;
HuiKuZone hui_ku_zone(uint8_t casualty);
void hui_ku_start_embedded_zone(uint8_t casualty);
void hui_ku_update_embedded(HuiMotionFilter filter);
void hui_ku_cancel_embedded(void);
uint8_t hui_ku_controls(void);
HuiKuStage hui_ku_stage(void);
float hui_ku_bearing_deg(void); /* Target bearing relative to the mapped vehicle heading. */

#endif
