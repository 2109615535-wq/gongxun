#ifndef SERVO_H
#define SERVO_H

/* TIM9_CH1 / PE5: 1 us per count, 20 ms PWM period. */
#define SERVO_PULSE_ANGLE_MAX 180.0f
#define SERVO_PULSE_MIN  500U
#define SERVO_PULSE_MAX  2500U
#define SERVO_OFFSET     0.0f
#define SERVO_UPDATE_PERIOD_MS 20U
#define SERVO_GREEN_ORANGE_GRIP_DEG 135
#define SERVO_BLACK_GRIP_DEG 155

/* Set to 1 for the gripper bench-test firmware. */
#ifndef SERVO_KEY_TEST
#define SERVO_KEY_TEST 0
#endif
#if SERVO_KEY_TEST
#define SERVO_ANGLE_MIN  0.0f
#define SERVO_ANGLE_MAX  SERVO_PULSE_ANGLE_MAX
#define SERVO_BOOT_ANGLE 140.0f
#else
#define SERVO_ANGLE_MIN  50.0f
#define SERVO_ANGLE_MAX  ((float)SERVO_BLACK_GRIP_DEG)
#define SERVO_BOOT_ANGLE SERVO_ANGLE_MIN
#endif

void Servo_Init(void);
/* speed is degrees/second; speed <= 0 sets the angle immediately. */
void Servo_SetAngle(float angle, float speed);
void Servo_Update(void);
float Servo_GetAngle(void);

#endif
