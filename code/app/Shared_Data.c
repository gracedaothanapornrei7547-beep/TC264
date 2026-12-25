/*
 * code/app/Shared_Data.c
 *
 *  【应用调度层】双核 (CPU0 / CPU1) 共享全局变量定义（普通 DSPR volatile 标量，无 .shared 段）
 */

#include "Shared_Data.h"
#include "Servo.h"

/* ---------- 系统单调 1ms 时基 ---------- */
volatile uint32  g_sys_tick_ms      = 0u;

/* ---------- 控制环目标与中介变量 ---------- */
volatile float   g_yaw_ref          = 0.0f;
volatile float   steer_lean         = 0.0f;
volatile float   g_lean_ff          = 0.0f;
volatile float   g_steer_ff         = 0.0f;
volatile float   target_rate        = 0.0f;
volatile float   angle_value        = SERVO_ANGLE_MID;
volatile int16_t speed_ref          = 0;
volatile int16_t PWM_Speed          = 0;

/* ---------- 传感器、位姿与姿态遥测 ---------- */
volatile float   g_speed_measure    = 0.0f;
volatile int32   g_distance_measure = 0;
volatile float   Distance_cm        = 0.0f;
volatile float   g_pose_x           = 0.0f;
volatile float   g_pose_y           = 0.0f;
volatile float   g_pose_yaw         = 0.0f;
volatile float   g_pose_speed_mps   = 0.0f;
volatile float   g_cross_err        = 0.0f;
volatile float   g_pitch_show       = 0.0f;
volatile float   g_pitch_rate       = 0.0f;
volatile float   g_balance_roll     = 0.0f;

/* ---------- 动态自适应与平衡零点参数 ---------- */
volatile float   LingDian           = 5.0f;
volatile float   Steer_Step         = 2.5f;

/* ---------- 系统运行状态 ---------- */
volatile uint8   g_balance_enable       = 0u;
volatile uint8   g_motor_enable         = 0u;
volatile uint8   g_current_subject      = 1u;
volatile uint8   g_subject_phase        = 0u;
volatile uint32  g_subject_elapsed_ms   = 0u;
volatile uint8   g_fault_flag           = 0u;
volatile uint8   g_imu_cali_status      = 0u;

/* ---------- 调试层状态 ---------- */
volatile uint8   g_debug_comm_active    = 0u;

/* ---------- 命令邮箱与在线调参 ---------- */
volatile uint8   g_cmd_key_event        = 0u;
volatile uint8   g_tune_dirty[8]        = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
volatile float   g_tune_val[8]          = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
