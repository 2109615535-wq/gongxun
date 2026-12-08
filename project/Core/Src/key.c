#include "key.h"
#include "motor.h"
#include "servo.h"
#include "decode_move.h"
#include "hui_ku.h"
#include "first_delivery.h"

static uint8_t key_sample;
static uint8_t key_state;
static uint8_t key_down;
static uint8_t key_up;
int16_t servo_angle = (int16_t)SERVO_BOOT_ANGLE;

#if MOTOR_FULL_PWM_TEST
#define PWM_TEST_START (MOTOR_SPEED_MAX / 10)
#define PWM_TEST_RAMP_MS 20000U
static uint32_t pwm_test_started_ms;
static int32_t pwm_test_duty;
#endif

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

#if MOTOR_FULL_PWM_TEST
    static uint8_t initialized;
    if (!initialized) {
        key_sample = key_state = sample;
        initialized = 1U;
    }
#endif

    if (sample == key_sample)
    {
        changed = sample ^ key_state;
        key_down |= changed & sample;
        key_up |= changed & key_state;
        key_state = sample;
    }

    key_run();
    key_sample = sample;
#if MOTOR_FULL_PWM_TEST
    if (Motor_DriveEnabled()) {
        const uint32_t elapsed = HAL_GetTick() - pwm_test_started_ms;
        const int32_t duty = elapsed >= PWM_TEST_RAMP_MS ? MOTOR_SPEED_MAX :
            PWM_TEST_START + (int32_t)((MOTOR_SPEED_MAX - PWM_TEST_START) * elapsed / PWM_TEST_RAMP_MS);
        if (duty != pwm_test_duty) {
            pwm_test_duty = duty;
            MotorSetPWM(duty, duty, duty, duty);
        }
    }
#endif
}

static uint8_t key_dispatch(uint8_t keys, uint8_t source)
{
#if MOTOR_FULL_PWM_TEST
    (void)source;
    if (keys & KEY_4) {
        Motor_SetDriveEnabled(0);
        return 0;
    }
    if (Key_Read() & KEY_4) return HUI_START_KEY4_HELD;
    if (keys & KEY_1) {
        if (!Motor_DriveEnabled()) {
            pwm_test_started_ms = HAL_GetTick();
            pwm_test_duty = PWM_TEST_START;
            Motor_SetDriveEnabled(1);
            MotorSetPWM(pwm_test_duty, pwm_test_duty, pwm_test_duty, pwm_test_duty);
        }
        return 0;
    }
#else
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
