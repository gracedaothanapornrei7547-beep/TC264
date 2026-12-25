/*
 * code/algorithm/Control.c
 *
 *  【核心算法层】三环串级平衡 PID、后轮速度闭环与前馈合成工具
 */

#include "zf_common_headfile.h"
#include "Control.h"
#include <math.h>

// ================= 全局 PID 实例 =================
PID_TypeDef Angle_PID;      // 角度环
PID_TypeDef Steering_PID;   // 转向环
PID_TypeDef Speed_PID;      // 速度环
PID_TypeDef Gyro_PID;       // 角速度内环

// 转向平滑步进控制状态
static uint8 s_steering_init_flag = 0u;
static float s_yaw_target_step    = 0.0f;

// 角度环绕归一化到 [-180, 180)
float normalize_angle(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static float clamp_f(float x, float limit)
{
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

// ================= PID 参数初始化 =================
void Balance_PID_Init(void)
{
    // -------- 角速度内环 (PID, 1ms 执行) --------
    Gyro_PID.kp             = 0.08f;
    Gyro_PID.ki             = 0.0f;
    Gyro_PID.kd             = 0.6f;
    Gyro_PID.integral_limit = 0.0f;
    Gyro_PID.output_limit   = 30.0f;

    // -------- 角度平衡环 (PID, 5ms 执行) --------
    Angle_PID.kp             = 10.5f;
    Angle_PID.ki             = 0.0f;
    Angle_PID.kd             = 12.5f;
    Angle_PID.integral_limit = 300.0f;
    Angle_PID.output_limit   = 3000.0f;

    // -------- 转向航向环 (PD, 10ms 执行) --------
    Steering_PID.kp             = 0.45f;
    Steering_PID.ki             = 0.0f;
    Steering_PID.kd             = 0.0f;
    Steering_PID.integral_limit = 0.0f;
    Steering_PID.output_limit   = 12.0f;

    // -------- 后轮速度环 (PID, 10ms 执行) --------
    Speed_PID.kp             = 5.5f;
    Speed_PID.ki             = 1.4f;
    Speed_PID.kd             = 5.0f;
    Speed_PID.integral_limit = 8000.0f;
    Speed_PID.output_limit   = 6500.0f;

    PID_Clear_All();
}

// ================= 1. 角速度内环控制 (1ms 周期) =================
// 使用测量值微分 (-d_meas) 消除 5ms 目标阶跃引发的微分冲击
float Gyro_Loop_Control(float roll_rate, float target_rate, PID_TypeDef *pid)
{
    if (!pid->inited)
    {
        pid->meas_filtered = roll_rate;
        pid->last_measure  = roll_rate;
        pid->d_filtered    = 0.0f;
        pid->inited        = 1u;
    }
    else
    {
        pid->meas_filtered = GYRO_LPF_ALPHA * pid->meas_filtered
                           + (1.0f - GYRO_LPF_ALPHA) * roll_rate;
    }

    pid->target  = target_rate;
    pid->measure = pid->meas_filtered;
    pid->error   = pid->target - pid->measure;

    float derivative = -(pid->measure - pid->last_measure);
    pid->d_filtered  = GYRO_D_LPF_ALPHA * pid->d_filtered
                     + (1.0f - GYRO_D_LPF_ALPHA) * derivative;

    float unsat = pid->kp * pid->error + pid->kd * pid->d_filtered;
    pid->output = clamp_f(unsat, pid->output_limit);

    pid->last_measure = pid->measure;
    pid->last_error   = pid->error;

    return -pid->output;
}

// ================= 2. 角度平衡外环控制 (5ms 周期) =================
// 含积分分离、积分死区、条件抗饱和及测量值微分，消除 10ms steer_lean 更新时的微分尖峰
float Angle_Loop_Control(float roll_angle, float steer_lean, PID_TypeDef *pid, float MECHANICAL_ZERO_OFFSET)
{
    float corrected_angle = roll_angle - MECHANICAL_ZERO_OFFSET;

    if (!pid->inited)
    {
        pid->last_measure = corrected_angle;
        pid->last_error   = steer_lean - corrected_angle;
        pid->d_filtered   = 0.0f;
        pid->inited       = 1u;
    }

    pid->target  = steer_lean;
    pid->measure = corrected_angle;
    pid->error   = pid->target - pid->measure;

    float p_term = pid->kp * pid->error;

    float derivative = -(pid->measure - pid->last_measure);
    pid->d_filtered  = ANGLE_D_LPF_ALPHA * pid->d_filtered
                     + (1.0f - ANGLE_D_LPF_ALPHA) * derivative;
    float d_term = pid->kd * pid->d_filtered;

    // 积分分离 + 死区 + 条件抗饱和
    float i_term = pid->ki * pid->integral;
    float unsat_preview = p_term + i_term + d_term;
    uint8 sat_hi = (unsat_preview >= pid->output_limit)  && (pid->error > 0.0f);
    uint8 sat_lo = (unsat_preview <= -pid->output_limit) && (pid->error < 0.0f);

    if (pid->ki > 0.0f && pid->integral_limit > 0.0f)
    {
        float err_abs = fabsf(pid->error);
        if (err_abs <= ANGLE_I_SEPARATION_DEG && err_abs >= ANGLE_I_DEADBAND_DEG && !sat_hi && !sat_lo)
        {
            pid->integral = clamp_f(pid->integral + pid->error, pid->integral_limit);
        }
        i_term = pid->ki * pid->integral;
    }

    pid->output = clamp_f(p_term + i_term + d_term, pid->output_limit);

    pid->last_measure = pid->measure;
    pid->last_error   = pid->error;

    return pid->output;
}

// ================= 3. 转向航向环控制 (10ms 周期) =================
// 微分项使用 normalize_angle(measure - last_measure)，消除 ±180° 边界跳变尖峰
float Steering_Control(float yaw_ref, float yaw, PID_TypeDef *pid, float Step)
{
    if (s_steering_init_flag == 0u)
    {
        s_yaw_target_step    = yaw;
        s_steering_init_flag = 1u;
    }

    float error_step = normalize_angle(yaw_ref - s_yaw_target_step);

    if (error_step >= 0.0f)
    {
        s_yaw_target_step = normalize_angle(s_yaw_target_step + Step);
        if (normalize_angle(yaw_ref - s_yaw_target_step) < 0.0f)
        {
            s_yaw_target_step = yaw_ref;
        }
    }
    else
    {
        s_yaw_target_step = normalize_angle(s_yaw_target_step - Step);
        if (normalize_angle(yaw_ref - s_yaw_target_step) > 0.0f)
        {
            s_yaw_target_step = yaw_ref;
        }
    }

    if (!pid->inited)
    {
        pid->last_measure = yaw;
        pid->d_filtered   = 0.0f;
        pid->inited       = 1u;
    }

    pid->target  = s_yaw_target_step;
    pid->measure = yaw;
    pid->error   = normalize_angle(pid->target - pid->measure);

    float derivative = normalize_angle(pid->measure - pid->last_measure);
    pid->d_filtered  = derivative;

    float unsat = pid->kp * pid->error - pid->kd * pid->d_filtered;
    pid->output = clamp_f(unsat, pid->output_limit);

    pid->last_measure = pid->measure;
    pid->last_error   = pid->error;

    return pid->output;
}

void Steering_Reset(void)
{
    s_steering_init_flag = 0u;
    Steering_PID.inited  = 0u;
}

// ================= 4. 倾角反馈 + 曲率前馈合成 =================
float Control_CombineLean(float steer_lean_fb, float lean_ff, float lean_limit)
{
    return clamp_f(steer_lean_fb + lean_ff, lean_limit);
}

// ================= 5. 后轮速度闭环控制 (10ms 周期) =================
// 增加积分死区与条件抗饱和，抑制低速整数量化极限环
int16 Speed_Loop_Control(float speed_ref, float speed_measure, PID_TypeDef *pid)
{
    if (!pid->inited)
    {
        pid->last_measure = speed_measure;
        pid->last_error   = speed_ref - speed_measure;
        pid->d_filtered   = 0.0f;
        pid->inited       = 1u;
    }

    pid->target  = speed_ref;
    pid->measure = speed_measure;
    pid->error   = pid->target - pid->measure;

    float derivative = pid->measure - pid->last_measure;
    pid->d_filtered  = SPEED_D_LPF_ALPHA * pid->d_filtered
                     + (1.0f - SPEED_D_LPF_ALPHA) * derivative;

    float p_term = pid->kp * pid->error;
    float d_term = pid->kd * pid->d_filtered;
    float i_term = pid->ki * pid->integral;

    float unsat_preview = p_term + i_term - d_term;
    uint8 sat_hi = (unsat_preview >= pid->output_limit)  && (pid->error > 0.0f);
    uint8 sat_lo = (unsat_preview <= -pid->output_limit) && (pid->error < 0.0f);

    if (pid->ki > 0.0f && pid->integral_limit > 0.0f)
    {
        if (fabsf(pid->error) >= SPEED_I_DEADBAND_RAW && !sat_hi && !sat_lo)
        {
            pid->integral = clamp_f(pid->integral + pid->error, pid->integral_limit);
        }
        i_term = pid->ki * pid->integral;
    }

    pid->output = clamp_f(p_term + i_term - d_term, pid->output_limit);

    pid->last_error   = pid->error;
    pid->last_measure = pid->measure;

    return (int16)(-pid->output);
}

// ================= 6. 速度参考斜坡限速 =================
float Speed_Ref_Slew(float current_ref, float target_ref, float max_step_per_tick)
{
    float diff = target_ref - current_ref;
    if (diff > max_step_per_tick)  return current_ref + max_step_per_tick;
    if (diff < -max_step_per_tick) return current_ref - max_step_per_tick;
    return target_ref;
}

// ================= 清除单环状态 =================
void PID_Clear(PID_TypeDef *pid)
{
    pid->integral      = 0.0f;
    pid->output        = 0.0f;
    pid->d_filtered    = 0.0f;
    pid->meas_filtered = 0.0f;
    pid->last_measure  = 0.0f;
    pid->last_error    = 0.0f;
    pid->error         = 0.0f;
    pid->prev_error    = 0.0f;
    pid->inited        = 0u;

    if (pid == &Steering_PID)
    {
        s_steering_init_flag = 0u;
    }
}

void PID_Clear_All(void)
{
    PID_Clear(&Angle_PID);
    PID_Clear(&Gyro_PID);
    PID_Clear(&Steering_PID);
    PID_Clear(&Speed_PID);
    s_steering_init_flag = 0u;
}
