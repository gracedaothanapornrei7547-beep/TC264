#include "zf_common_headfile.h"
#include "Control.h"
#include "Shared_Data.h"
#include <math.h>

// ================= 全局 PID 实例 =================
PID_TypeDef Angle_PID;      // 角度环
PID_TypeDef Steering_PID;   // 转向环
PID_TypeDef Speed_PID;      // 速度环
PID_TypeDef Gyro_PID;       // 角速度内环

#define K_SPEED    0.5f     // 速度补偿系数

// 转向平滑步进控制标志
static uint8 s_steering_init_flag = 0;
static float s_yaw_target_step    = 0.0f;

// 角度环绕归一化到 [-180, 180)
float normalize_angle(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// ================= PID 参数初始化 =================
void Balance_PID_Init(void)
{
    // -------- 角速度内环(PID, 1ms执行) --------
    Gyro_PID.kp = 0.08f;
    Gyro_PID.ki = 0.0f;
    Gyro_PID.kd = 0.6f;
    Gyro_PID.integral_limit = 0.0f;
    Gyro_PID.output_limit   = 30.0f;

    // -------- 角度平衡环(PID, 5ms执行) --------
    Angle_PID.kp = 10.5f;
    Angle_PID.ki = 0.0f;
    Angle_PID.kd = 12.5f;
    Angle_PID.integral_limit = 0.0f;
    Angle_PID.output_limit   = 3000.0f;

    // -------- 转向航向环(PID, 10ms执行) --------
    Steering_PID.kp = 0.45f;
    Steering_PID.ki = 0.0f;
    Steering_PID.kd = 0.0f;
    Steering_PID.integral_limit = 0.0f;
    Steering_PID.output_limit   = 6.0f;

    // -------- 后轮速度环(PID, 10ms执行) --------
    Speed_PID.kp = 5.5f;
    Speed_PID.ki = 1.4f;
    Speed_PID.kd = 5.0f;
    Speed_PID.integral_limit = 8000.0f;
    Speed_PID.output_limit   = 6500.0f;

    // 历史变量与状态清零
    Angle_PID.d_filtered   = 0.0f;
    Angle_PID.last_measure = 0.0f;
    Angle_PID.last_error   = 0.0f;

    Steering_PID.d_filtered   = 0.0f;
    Steering_PID.last_measure = 0.0f;
    Steering_PID.last_error   = 0.0f;
    Steering_PID.output       = 0.0f;

    Speed_PID.d_filtered   = 0.0f;
    Speed_PID.last_measure = 0.0f;
    Speed_PID.last_error   = 0.0f;

    s_steering_init_flag = 0;
}

// ================= 1. 角速度内环控制 (1ms 周期) =================
float Gyro_Loop_Control(float roll_rate, float target_rate, PID_TypeDef *pid)
{
    static float gyro_filtered = 0.0f;
    const float alpha = 0.95f;
    gyro_filtered = alpha * gyro_filtered + (1.0f - alpha) * roll_rate;

    pid->target  = target_rate;
    pid->measure = gyro_filtered;

    float error = pid->target - pid->measure;
    pid->error = error;

    float derivative = pid->error - pid->last_error;
    pid->d_filtered = 0.95f * pid->d_filtered + 0.05f * derivative;

    float PID_Out = pid->kp * pid->error + pid->kd * pid->d_filtered;
    pid->output = PID_Out;

    if(pid->output > pid->output_limit)  pid->output = pid->output_limit;
    if(pid->output < -pid->output_limit) pid->output = -pid->output_limit;

    pid->last_measure = pid->measure;
    pid->last_error   = pid->error;
    return -pid->output;
}

// ================= 2. 角度平衡外环控制 (5ms 周期) =================
float Angle_Loop_Control(float roll_angle, float steer_lean, PID_TypeDef *pid, float MECHANICAL_ZERO_OFFSET)
{
    float corrected_angle = roll_angle - MECHANICAL_ZERO_OFFSET;

    pid->target  = steer_lean;
    pid->measure = corrected_angle;

    float PID_error = pid->target - pid->measure;
    pid->error = PID_error;

    float p_term = pid->kp * pid->error;

    float i_term = 0.0f;
    pid->integral += pid->error;
    if(pid->integral > pid->integral_limit)  pid->integral = pid->integral_limit;
    if(pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
    i_term = pid->ki * pid->integral;

    float derivative = pid->error - pid->last_error;
    const float d_filter_alpha = 1.0f;
    pid->d_filtered = d_filter_alpha * derivative + (1.0f - d_filter_alpha) * pid->d_filtered;
    float d_term = pid->kd * pid->d_filtered;

    float PID_Out = p_term + i_term + d_term;
    const float PID_Out_alpha = 1.0f;
    pid->output = PID_Out_alpha * PID_Out + (1.0f - PID_Out_alpha) * pid->output;

    if(pid->output > pid->output_limit)  pid->output = pid->output_limit;
    if(pid->output < -pid->output_limit) pid->output = -pid->output_limit;

    pid->last_measure = pid->measure;
    pid->last_error   = pid->error;
    return pid->output;
}

// ================= 3. 转向航向环控制 (10ms 周期) =================
float Steering_Control(float yaw_ref, float yaw, PID_TypeDef *pid, float Step)
{
    // 如果是第一次调用或刚经历复位，将步进目标同步为当前真实航向
    if(s_steering_init_flag == 0)
    {
        s_yaw_target_step    = yaw;
        s_steering_init_flag = 1;
    }

    float error_step = normalize_angle(yaw_ref - s_yaw_target_step);

    // 目标角度步进平滑（防止目标阶跃突变引发车身剧烈晃动）
    if(error_step >= 0)
    {
        s_yaw_target_step += Step;
        s_yaw_target_step = normalize_angle(s_yaw_target_step);
        if(normalize_angle(yaw_ref - s_yaw_target_step) < 0) s_yaw_target_step = yaw_ref;
    }
    else
    {
        s_yaw_target_step -= Step;
        s_yaw_target_step = normalize_angle(s_yaw_target_step);
        if(normalize_angle(yaw_ref - s_yaw_target_step) > 0) s_yaw_target_step = yaw_ref;
    }

    pid->target  = s_yaw_target_step;
    pid->measure = yaw;

    float PID_error = normalize_angle(pid->target - pid->measure);
    pid->error = PID_error;

    float derivative = pid->measure - pid->last_measure;
    const float d_filter_alpha = 1.0f;
    pid->d_filtered = d_filter_alpha * derivative + (1.0f - d_filter_alpha) * pid->d_filtered;

    float PID_Out = pid->kp * pid->error - pid->kd * pid->d_filtered;
    const float PID_Out_alpha = 1.0f;
    pid->output = PID_Out_alpha * PID_Out + (1.0f - PID_Out_alpha) * pid->output;

    if(pid->output > pid->output_limit)  pid->output = pid->output_limit;
    if(pid->output < -pid->output_limit) pid->output = -pid->output_limit;

    pid->last_measure = pid->measure;
    return pid->output;
}

// 重置转向平滑步进目标
void Steering_Reset(void)
{
    s_steering_init_flag = 0;
}

// ================= 4. 后轮速度闭环控制 (10ms 周期) =================
int16 Speed_Loop_Control(float speed_ref, float speed_measure, PID_TypeDef *pid)
{
    pid->target  = speed_ref;
    pid->measure = speed_measure;

    pid->error = pid->target - pid->measure;
    float derivative = pid->measure - pid->last_measure;
    pid->d_filtered = 0.9f * pid->d_filtered + 0.1f * derivative;

    pid->integral += pid->error;
    if(pid->integral > pid->integral_limit)  pid->integral = pid->integral_limit;
    if(pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;

    pid->output = pid->kp * pid->error
                + pid->ki * pid->integral
                - pid->kd * pid->d_filtered;

    if(pid->output > pid->output_limit)  pid->output = pid->output_limit;
    if(pid->output < -pid->output_limit) pid->output = -pid->output_limit;

    pid->last_error   = pid->error;
    pid->last_measure = pid->measure;

    return (int16)-pid->output;
}

// ================= 清除单环状态 =================
void PID_Clear(PID_TypeDef *pid)
{
    pid->integral     = 0.0f;
    pid->output       = 0.0f;
    pid->d_filtered   = 0.0f;
    pid->last_measure = 0.0f;
    pid->last_error   = 0.0f;
    pid->error        = 0.0f;
    pid->prev_error   = 0.0f;

    if(pid == &Steering_PID)
    {
        s_steering_init_flag = 0;
    }
}

// ================= 清除所有环路状态 =================
void PID_Clear_All(void)
{
    PID_Clear(&Angle_PID);
    PID_Clear(&Gyro_PID);
    PID_Clear(&Steering_PID);
    PID_Clear(&Speed_PID);
    s_steering_init_flag = 0;
}
