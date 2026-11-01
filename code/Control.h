#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

#include "zf_common_headfile.h"

/* ================== PID 结构体定义 ================== */
typedef struct
{
    float kp;
    float ki;
    float kd;

    float target;       // 目标值
    float measure;      // 实际测量值
    float last_measure; // 上次测量值

    float error;        // 当前误差
    float last_error;   // 上次误差
    float prev_error;   // 上上次误差

    float integral;     // 积分累加
    float output;       // PID 输出值

    float integral_limit; // 积分限幅
    float output_limit;   // 输出限幅

    float d_filtered;   // 滤波后的微分项
} PID_TypeDef;

/* ================== 全局 PID 控制器声明 ================== */
extern PID_TypeDef Angle_PID;      // 车身平衡角度环 (5ms)
extern PID_TypeDef Gyro_PID;       // 车身横滚角速度内环 (1ms)
extern PID_TypeDef Steering_PID;   // 航向偏航转向环 (10ms)
extern PID_TypeDef Speed_PID;      // 后轮驱动速度环 (10ms)

/* ================== 核心控制接口 ================== */
void Balance_PID_Init(void);

// 1. 角速度内环（高频 1ms，直接输出舵机偏移量）
float Gyro_Loop_Control(float roll_rate, float target_rate, PID_TypeDef *pid);

// 2. 角度平衡环（5ms，输出期望角速度 target_rate）
float Angle_Loop_Control(float roll_angle, float steer_lean, PID_TypeDef *pid, float MECHANICAL_ZERO_OFFSET);

// 3. 转向/航向环（10ms，输出期望车身内倾角 steer_lean）
float Steering_Control(float yaw_ref, float yaw, PID_TypeDef *pid, float Step);
void Steering_Reset(void);         // 重置转向平滑步进起点，消除开启平衡或切科目时的甩头冲击

// 4. 后轮动力速度环（10ms，输出无刷驱动 PWM 占空比）
int16 Speed_Loop_Control(float speed_ref, float speed_measure, PID_TypeDef *pid);

// 辅助工具与状态清除
float normalize_angle(float angle);
void PID_Clear(PID_TypeDef *pid);
void PID_Clear_All(void);

#endif /* CODE_CONTROL_H_ */
