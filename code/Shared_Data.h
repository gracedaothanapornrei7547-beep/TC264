/*
 * Shared_Data.h
 *
 *  双核 (CPU0 / CPU1) 共享数据定义与外部声明
 *  放置在 CPU0 的 DSPR (0x70000000) 区域，由 CPU1 经 SRI 高速总线无锁访问
 */

#ifndef CODE_SHARED_DATA_H_
#define CODE_SHARED_DATA_H_

#include "zf_common_headfile.h"
#include "Key.h"
#include "IMU.h"
#include "Control.h"
#include "Servo.h"

/* ---------- 控制环目标与中介变量 (跨核与中断共享) ---------- */
extern volatile float   g_yaw_ref;          // 目标航向角 (由科目规划设定)
extern volatile float   steer_lean;         // 航向环输出：期望车身内倾角
extern volatile float   target_rate;        // 角度环输出：期望角速度
extern volatile float   angle_value;        // 角速度环输出：舵机实际输出角度
extern volatile int16_t speed_ref;          // 速度环目标值
extern volatile int16_t PWM_Speed;          // 速度环输出给电调的 PWM 占空比

/* ---------- 传感器与状态测量变量 ---------- */
extern volatile float   g_speed_measure;    // 后轮实测速度 (脉冲/10ms)
extern volatile int32   g_distance_measure; // 后轮测速脉冲积分
extern volatile int32   g_distance_measure_cnt;
extern volatile float   Distance_cm;        // 实际物理位移 (单位: cm)

/* ---------- 动态自适应与平衡零点参数 ---------- */
extern volatile float   LingDian;           // 机械平衡零点偏移量 (随车速微调)
extern volatile float   Steer_Step;         // 航向打角步长平滑限制

/* ---------- 系统运行使能与交互标志 ---------- */
extern volatile uint8   g_keynum;           // 按键键值
extern volatile uint8   g_balance_enable;   // 平衡使能开关 (1: 使能, 0: 关闭)
extern volatile uint8   g_motor_enable;     // 动力电机使能开关 (1: 运行, 0: 停止)
extern volatile uint8   WIFI_ENABLE;        // WiFi 上位机调参使能 (0 或 1)
extern volatile uint8   g_current_subject;  // 当前运行的科目模式 (1: 科目一, 2: 科目二, 3: 科目三)

#endif /* CODE_SHARED_DATA_H_ */
