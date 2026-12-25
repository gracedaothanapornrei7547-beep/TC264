/*
 * code/algorithm/Control.h
 *
 *  【核心算法层】三环串级平衡 PID、后轮速度闭环与前馈合成工具
 *  核心归属：CPU0 实时控制环调用（1ms 角速度 / 5ms 角度 / 10ms 转向与速度）
 */

#ifndef CODE_ALGORITHM_CONTROL_H_
#define CODE_ALGORITHM_CONTROL_H_

#include "zf_common_headfile.h"

/* ================== 滤波系数配置（旧值权重 alpha） ================== */
#define GYRO_LPF_ALPHA              (0.70f)     // 1kHz 下约 68Hz 截止的一阶低通滤波系数
#define GYRO_D_LPF_ALPHA            (0.75f)     // 角速度环微分低通
#define ANGLE_D_LPF_ALPHA           (0.30f)     // 角度环微分轻度低通
#define SPEED_D_LPF_ALPHA           (0.85f)     // 速度环微分低通

/* 积分保护阈值 */
#define ANGLE_I_SEPARATION_DEG      (25.0f)     // 角度误差超过该值停止积分
#define ANGLE_I_DEADBAND_DEG        (0.15f)     // 角度积分死区
#define SPEED_I_DEADBAND_RAW        (2.0f)      // 速度积分死区（抑制低速整数量化极限环）

/* ================== PID 结构体定义 ================== */
typedef struct
{
    float kp;
    float ki;
    float kd;

    float target;           // 目标值
    float measure;          // 实际测量值
    float last_measure;     // 上次测量值
    float meas_filtered;    // 滤波后的测量值

    float error;            // 当前误差
    float last_error;       // 上次误差
    float prev_error;       // 上上次误差

    float integral;         // 积分累加
    float output;           // PID 输出值

    float integral_limit;   // 积分限幅
    float output_limit;     // 输出限幅

    float d_filtered;       // 滤波后的微分项
    uint8 inited;           // 首拍初始化标志（避免使能瞬间微分冲击）
} PID_TypeDef;

/* ================== 全局 PID 控制器声明 ================== */
extern PID_TypeDef Angle_PID;       // 车身平衡角度环 (5ms)
extern PID_TypeDef Gyro_PID;        // 车身横滚角速度内环 (1ms)
extern PID_TypeDef Steering_PID;    // 航向偏航转向环 (10ms)
extern PID_TypeDef Speed_PID;       // 后轮驱动速度环 (10ms)

/* ================== 核心控制接口 ================== */
void  Balance_PID_Init(void);

// 1. 角速度内环（高频 1ms，输出舵机角度偏移量）
float Gyro_Loop_Control(float roll_rate, float target_rate, PID_TypeDef *pid);

// 2. 角度平衡环（5ms，输出期望角速度 target_rate）
float Angle_Loop_Control(float roll_angle, float steer_lean, PID_TypeDef *pid, float MECHANICAL_ZERO_OFFSET);

// 3. 转向/航向环（10ms，输出反馈期望车身内倾角 steer_lean）
float Steering_Control(float yaw_ref, float yaw, PID_TypeDef *pid, float Step);
void  Steering_Reset(void);

// 4. 倾角前馈与反馈合成（统一限幅）
float Control_CombineLean(float steer_lean_fb, float lean_ff, float lean_limit);

// 5. 后轮动力速度环（10ms，输出无刷驱动 PWM 占空比）
int16 Speed_Loop_Control(float speed_ref, float speed_measure, PID_TypeDef *pid);

// 6. 速度参考斜坡限速（平滑加减速，防止俯仰冲击）
float Speed_Ref_Slew(float current_ref, float target_ref, float max_step_per_tick);

// 辅助工具与状态清除
float normalize_angle(float angle);
void  PID_Clear(PID_TypeDef *pid);
void  PID_Clear_All(void);

#endif /* CODE_ALGORITHM_CONTROL_H_ */
