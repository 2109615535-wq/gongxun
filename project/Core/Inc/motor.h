#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f4xx_hal.h"
#include "pid.h"
#include "encoder.h"

#define motor1_Pin      GPIO_PIN_0
#define motor1_Port     GPIOC
#define motor2_Pin      GPIO_PIN_1
#define motor2_Port     GPIOC
#define motor3_Pin      GPIO_PIN_2
#define motor3_Port     GPIOC
#define motor4_Pin      GPIO_PIN_3
#define motor4_Port     GPIOC
#define motor4_En_Pin   GPIO_PIN_7
#define motor4_En_Port  GPIOE
#define motor3_En_Pin   GPIO_PIN_9
#define motor3_En_Port  GPIOE
#define motor2_En_Pin   GPIO_PIN_11
#define motor2_En_Port  GPIOE
#define motor1_En_Pin   GPIO_PIN_13
#define motor1_En_Port  GPIOE

#define motor1_direction (-1)
#define motor2_direction (1)
#define motor3_direction (1)
#define motor4_direction (-1)

#define MOTOR_SPEED_MAX 1000
#define MOTOR_WHEEL_LIMIT 900 /* 90% maximum; 1000 remains the normalization/PWM denominator. */
/* Build with MOTOR_FULL_PWM_TEST=1 for the isolated KEY1/KEY4 test firmware. */
#ifndef MOTOR_FULL_PWM_TEST
#define MOTOR_FULL_PWM_TEST 0
#endif
/* Disabled for comparison: uncomment the next line to restore the wheel ramp. */
// #define MOTOR_WHEEL_ACCEL_ENABLE
#define MOTOR_WHEEL_ACCEL_CM_S2 100.0f /* Inactive while MOTOR_WHEEL_ACCEL_ENABLE is commented. */
#define ERROR_INT_MAX 3000

#define kp_motor1 2.0f
#define ki_motor1 0.3f
#define kd_motor1 0.0f

#define kp_motor2 2.0f
#define ki_motor2 0.3f 
#define kd_motor2 0.0f

#define kp_motor3 2.0f
#define ki_motor3 0.3f
#define kd_motor3 0.0f

#define kp_motor4 2.0f
#define ki_motor4 0.3f
#define kd_motor4 0.0f

/* Call after GPIO and TIM1 initialization. All motors start at zero duty. */
void Motor_Init(void);
void Motor_SetDriveEnabled(uint8_t enable);
void MotorEnable1(uint8_t Enable);
void MotorEnable2(uint8_t Enable);
void MotorEnable3(uint8_t Enable);
void MotorEnable4(uint8_t Enable);


void motor_process(void);
/* M1..M4 applied speed-PID targets, normalized to the encoder/PWM scale. */
uint8_t Motor_DriveEnabled(void);
void Motor_GetWheelTargets(int16_t targets[4]);
/* PWM magnitude in one-thousandths of the timer period, M1 through M4. */
void Motor_GetWheelPwm(uint16_t duty[4]);
/* Retained four-wheel targets, cm/s; common 90% scale; acceleration ramp currently disabled.
 * Calling once is sufficient. Does not enable the drive. */
void Motor_SetWheelSpeedCmS(float w1, float w2, float w3, float w4);
/* Software ramp stopping time; zero while the ramp is disabled (not measured). */
float Motor_StopTime(void);
/* Speed: normalized encoder speed PID target; four targets scaled together to 900 (90%).
 * Positive: forward; negative: reverse; zero: zero speed target.
 * Any MotorSetSpeed call restores speed PID control for all four motors.
 * Forward PH: high for direction +1, low for direction -1.
 * Motors 1..4 use TIM1 CH4, CH3, CH2, CH1 respectively; EN is active high.
 * PH/EN: PC0/PE13, PC1/PE11, PC2/PE9, PC3/PE7 respectively.
 */
void MotorSetSpeed1(int32_t Speed);
void MotorSetSpeed2(int32_t Speed);
void MotorSetSpeed3(int32_t Speed);
void MotorSetSpeed4(int32_t Speed);

/* Fixed PWM: -150 means reverse at 15%; requests above 900 scale all four together.
 * Manual open-loop API: bypasses speed PID AND wheel acceleration ramp; encoder sampling continues. Zero means PWM off.
 * Applied by motor_process() on its next scheduled run.
 */
void MotorSetPWM(int32_t pwm1, int32_t pwm2, int32_t pwm3, int32_t pwm4);

#endif
