/*
 * Shared_Data.c
 *
 *  双核 (CPU0 / CPU1) 共享全局变量定义
 */

#include "Shared_Data.h"

/* ---------- 控制环目标与中介变量 ---------- */
volatile float   g_yaw_ref          = 0.0f;
volatile float   steer_lean         = 0.0f;
volatile float   target_rate        = 0.0f;
volatile float   angle_value        = SERVO_ANGLE_MID;
volatile int16_t speed_ref          = -800;
volatile int16_t PWM_Speed          = 0;

/* ---------- 传感器与状态测量变量 ---------- */
volatile float   g_speed_measure    = 0.0f;
volatile int32   g_distance_measure = 0;
volatile int32   g_distance_measure_cnt = 0;
volatile float   Distance_cm        = 0.0f;

/* ---------- 动态自适应与平衡零点参数 ---------- */
volatile float   LingDian           = 5.0f;
volatile float   Steer_Step         = 2.5f;

/* ---------- 系统运行使能与交互标志 ---------- */
volatile uint8   g_keynum           = 0;
volatile uint8   g_balance_enable   = 0;
volatile uint8   g_motor_enable     = 0;
volatile uint8   WIFI_ENABLE        = 0;
volatile uint8   g_current_subject  = 1;
