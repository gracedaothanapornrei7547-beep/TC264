/*
 * code/driver/Servo.c
 *
 *  【底层驱动层】前轮转向数字舵机 PWM 驱动
 */

#include "Servo.h"

// ------------------ 舵机占空比计算方式 ------------------
// 舵机活动角度 0~180° 对应高电平脉宽 0.5ms~2.5ms：
//   duty = PWM_DUTY_MAX / (1000.0f / freq) * (0.5f + Angle / 90.0f)
// 示例：200Hz（周期 5ms）下中位 90° 对应 1.5ms，即 30% 占空比 (PWM_DUTY_MAX = 10000 -> 3000)
// ----------------------------------------------------------

float Angle_Limit(float Angle)
{
    if (Angle < SERVO_ANGLE_MIN) Angle = SERVO_ANGLE_MIN;
    if (Angle > SERVO_ANGLE_MAX) Angle = SERVO_ANGLE_MAX;
    return Angle;
}

void Servo_Init(void)
{
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, (uint32_t)SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));
}

void Servo_SetAngle(float angle_deg)
{
    float clamped = Angle_Limit(angle_deg);
    pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(clamped));
}
