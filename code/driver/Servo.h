/*
 * code/driver/Servo.h
 *
 *  【底层驱动层】前轮转向数字舵机 PWM 驱动
 *  核心归属：CPU0 独占（ATOM2_CH1_P33_5，默认 200Hz）
 */

#ifndef CODE_DRIVER_SERVO_H_
#define CODE_DRIVER_SERVO_H_

#include "zf_common_headfile.h"

// 舵机工作模式配置: 1 为 200Hz 数字舵机 (响应更快，推荐)，0 为 50Hz 标准模拟舵机
#define USE_DIGITAL_SERVO_200HZ     1

#if USE_DIGITAL_SERVO_200HZ
#define SERVO_MOTOR_FREQ            (200)
#define SERVO_ANGLE_MIN             (37.5f)
#define SERVO_ANGLE_MID             (92.5f)
#define SERVO_ANGLE_MAX             (147.5f)
#else
#define SERVO_MOTOR_FREQ            (50)
#define SERVO_ANGLE_MIN             (50.5f)
#define SERVO_ANGLE_MID             (90.5f)
#define SERVO_ANGLE_MAX             (150.5f)
#endif

// 单精度浮点占空比换算：0°~180° 对应 0.5ms~2.5ms 脉宽
#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX / (1000.0f / (float)SERVO_MOTOR_FREQ) * (0.5f + (float)(x) / 90.0f))
#define SERVO_MOTOR_PWM             (ATOM2_CH1_P33_5)               // 主板舵机 PWM 引脚

void  Servo_Init(void);
void  Servo_SetAngle(float angle_deg);
float Angle_Limit(float Angle);

#endif /* CODE_DRIVER_SERVO_H_ */
