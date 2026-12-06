#include "key.h"
#include "servo.h"
#include "decode_move.h"
#include "hui_ku.h"
#include "first_delivery.h"

static uint8_t key_sample;
static uint8_t key_state;
static uint8_t key_down;
static uint8_t key_up;
int16_t servo_angle = (int16_t)SERVO_BOOT_ANGLE;

static void key_run(void);

uint8_t Key_Read(void)
{
    uint8_t state = 0U;

    if (HAL_GPIO_ReadPin(key1_Port, key1_Pin) == GPIO_PIN_RESET) state |= KEY_1;
    if (HAL_GPIO_ReadPin(key2_Port, key2_Pin) == GPIO_PIN_RESET) state |= KEY_2;
    if (HAL_GPIO_ReadPin(key3_Port, key3_Pin) == GPIO_PIN_RESET) state |= KEY_3;
    if (HAL_GPIO_ReadPin(key4_Port, key4_Pin) == GPIO_PIN_RESET) state |= KEY_4;

    return state;
}

void Key_Update(void)
{
    uint8_t sample = Key_Read();
    uint8_t changed;

    if (sample == key_sample)
    {
        changed = sample ^ key_state;
        key_down |= changed & sample;
        key_up |= changed & key_state;
        key_state = sample;
    }

    key_run();
    key_sample = sample;
}

static uint8_t key_dispatch(uint8_t keys, uint8_t source)
{
    if (keys & KEY_4) {
        const uint8_t first = first_delivery_controls();
        task_emergency_stop();
        if (first) { first_delivery_stop(source); return 0; }
        if (!SERVO_KEY_TEST && (keys & KEY_2)) task_start_hui_ku(source, HUI_START_KEY4_HELD);
        hui_ku_end(source);
        return 0;
    }
    if (Key_Read() & KEY_4) {
        if (!SERVO_KEY_TEST && (keys & KEY_2)) task_start_hui_ku(source, HUI_START_KEY4_HELD);
        return HUI_START_KEY4_HELD;
    }
    if (first_delivery_controls()) return HUI_START_BUSY;
    if (keys & KEY_1) {
        if (hui_ku_controls()) return HUI_START_BUSY;
        task_start();
        return 0;
    }
#if SERVO_KEY_TEST
    if (keys & (KEY_2 | KEY_3)) {
        int16_t angle = servo_angle + ((keys & KEY_2) ? -5 : 5);
        if (angle < SERVO_ANGLE_MIN) angle = (int16_t)SERVO_ANGLE_MIN;
        else if (angle > SERVO_ANGLE_MAX) angle = (int16_t)SERVO_ANGLE_MAX;
        task_set_claw(angle);
        return 0;
    }
#else
    if (keys & KEY_2) return task_start_hui_ku(source, HUI_START_OK);
    if (keys & KEY_3) return first_delivery_start(source);
#endif
    return 1;
}

uint8_t Key_Press(uint8_t keys)
{
    return key_dispatch(keys, HUI_KEY_REMOTE);
}
static void key_run(void)
{
    /* Stop wins regardless of the other debounced edges. */
    if (key_state & KEY_4) key_dispatch(KEY_4 | (key_down & KEY_2), HUI_KEY_PHYSICAL);
    else if (key_down) key_dispatch(key_down, HUI_KEY_PHYSICAL);
    key_down = 0U;
}

uint8_t Key_GetState(void)
{
    return key_state;
}

uint8_t Key_GetUp(void)
{
    uint8_t events = key_up;
    key_up = 0U;
    return events;
}
