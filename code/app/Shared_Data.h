/*
 * code/app/Shared_Data.h
 *
 *  【应用调度层】双核 (CPU0 / CPU1) 共享数据总线与单调系统时基
 *  所有共享变量均为普通 <=32 位 volatile 标量（严禁加 .shared 段）
 *  单写者所有权：
 *    - CPU0 写入控制状态、遥测标量与单调 1ms 时基 g_sys_tick_ms（CPU1 只读）
 *    - CPU1 仅写入命令邮箱 g_cmd_key_event、在线调参槽位 g_tune_val/g_tune_dirty
 *      与调试通道状态 g_debug_comm_active
 */

#ifndef CODE_APP_SHARED_DATA_H_
#define CODE_APP_SHARED_DATA_H_

#include "zf_common_headfile.h"

/* 跨核内存屏障：保证共享载荷写入完成后再发布标志位，或读取标志位后再读取载荷 */
#if defined(__TASKING__)
#define SHARED_DATA_SYNC()      __dsync()
#elif defined(__GNUC__)
#define SHARED_DATA_SYNC()      __sync_synchronize()
#else
#define SHARED_DATA_SYNC()      ((void)0)
#endif

/* ---------- 系统单调 1ms 时基 (CPU0 1ms 中断独占写入，49.7 天回绕) ---------- */
extern volatile uint32  g_sys_tick_ms;

/* ---------- 控制环目标与中介变量 (CPU0 写，CPU1 只读) ---------- */
extern volatile float   g_yaw_ref;          // 目标航向角 (deg)
extern volatile float   steer_lean;         // 航向环反馈期望侧倾角 (deg)
extern volatile float   g_lean_ff;          // 曲率倾角前馈 (deg)
extern volatile float   g_steer_ff;         // 运动学前轮转角前馈 (deg)
extern volatile float   target_rate;        // 角度环输出期望角速度 (dps)
extern volatile float   angle_value;        // 舵机最终输出角度 (deg)
extern volatile int16_t speed_ref;          // 速度环目标值 (前进为负)
extern volatile int16_t PWM_Speed;          // 速度环输出给电调的占空比

/* ---------- 传感器、位姿与姿态遥测 (CPU0 写，CPU1 只读) ---------- */
extern volatile float   g_speed_measure;    // 后轮实测速度 (原始脉冲/10ms)
extern volatile int32   g_distance_measure; // 后轮测速脉冲积分
extern volatile float   Distance_cm;        // 实际物理位移 (cm)
extern volatile float   g_pose_x;           // 航位推算 X (m)
extern volatile float   g_pose_y;           // 航位推算 Y (m)
extern volatile float   g_pose_yaw;         // 航位推算航向 (deg)
extern volatile float   g_pose_speed_mps;   // 实际车速 (m/s)
extern volatile float   g_cross_err;        // Stanley 前轴横向误差 (m)
extern volatile float   g_pitch_show;       // 车身侧倾角 (deg)
extern volatile float   g_pitch_rate;       // 车身侧倾角速度 (dps)
extern volatile float   g_balance_roll;     // 车身纵向坡度角 (deg)

/* ---------- 动态自适应与平衡零点参数 (CPU0 写) ---------- */
extern volatile float   LingDian;           // 机械平衡零点偏移量 (deg)
extern volatile float   Steer_Step;         // 航向打角步长平滑限制 (deg/10ms)

/* ---------- 系统运行状态 (CPU0 写，CPU1 只读；g_imu_ready 由 IMU.c 维护) ---------- */
extern volatile uint8   g_balance_enable;       // 平衡使能开关 (1: 使能, 0: 关闭)
extern volatile uint8   g_motor_enable;         // 动力电机使能开关 (1: 运行, 0: 停止)
extern volatile uint8   g_current_subject;      // 当前科目 (1/2/3)
extern volatile uint8   g_subject_phase;        // 当前科目相位 (Subject_Phase_t)
extern volatile uint32  g_subject_elapsed_ms;   // 当前科目有效运行时间 (ms)
extern volatile uint8   g_fault_flag;           // 故障标志 (0: 正常, 1: 倾倒, 2: 航向发散)
extern volatile uint8   g_imu_cali_status;      // IMU 校准状态 (0/1/2)

/* ---------- 调试层状态 (CPU1 写，CPU0 只读) ---------- */
extern volatile uint8   g_debug_comm_active;    // 当前生效的 DEBUG_COMM_MODE_*

/* ---------- 命令邮箱与在线调参 (CPU1 写，CPU0 10ms 中断消费并清零) ---------- */
extern volatile uint8   g_cmd_key_event;        // 1: 平衡开关, 2: 电机开关, 3: 切换科目, 4: 重标定+清零
extern volatile uint8   g_tune_dirty[8];        // 在线调参更新标志
extern volatile float   g_tune_val[8];          // 在线调参新值

#endif /* CODE_APP_SHARED_DATA_H_ */
