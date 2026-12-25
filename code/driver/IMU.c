/*
 * code/driver/IMU.c
 *
 *  【底层驱动层】IMU660RB (SPI0) 驱动、Mahony 四元数解算与倾斜补偿航向
 */

#include "IMU.h"

volatile uint8 g_imu_ready = 0u;

static IMU_AngleTypeDef imu_angle = {0};

/* ================== 零漂校准状态变量 (三轴) ================== */
static float g_bias_x = 0.0f;
static float g_bias_y = 0.0f;
static float g_bias_z = 0.0f;

static float g_cali_sum_x = 0.0f;
static float g_cali_sum_y = 0.0f;
static float g_cali_sum_z = 0.0f;

static uint32_t g_cali_count = 0u;
static uint8_t  g_cali_flag  = IMU_CALI_IDLE;

/* ================== Mahony 四元数状态变量 ================== */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float exInt = 0.0f, eyInt = 0.0f, ezInt = 0.0f;

/* 倒置安装符号：直立时 raw_roll 接近 ±180°，机体系重力 vz ≈ -1，故默认 -1.0f，校准完成时自动锁存 */
static float s_vz_sign = -1.0f;

static void imu_led_set(uint8 on)
{
#if IMU_CALI_LED_ENABLE
    gpio_set_level(IMU_CALI_LED_PIN, on ? IMU_CALI_LED_ACTIVE : (IMU_CALI_LED_ACTIVE ? 0 : 1));
#else
    (void)on;
#endif
}

/* ==================================================================================
 * 纵向倾角转换：将原始 roll (直立时接近 ±180°) 转换为以水平为 0° 的纵向坡度俯仰角
 * ================================================================================== */
float convert_balance_roll(float raw_roll)
{
    raw_roll = raw_roll - 180.0f;
    while (raw_roll >= 180.0f) raw_roll -= 360.0f;
    while (raw_roll < -180.0f) raw_roll += 360.0f;
    return raw_roll;
}

/* ==================================================================================
 * 外部接口：启动非阻塞陀螺仪零漂校准
 * ================================================================================== */
void imu_start_calibration(void)
{
    g_cali_sum_x = 0.0f;
    g_cali_sum_y = 0.0f;
    g_cali_sum_z = 0.0f;
    g_cali_count = 0u;
    g_cali_flag  = IMU_CALI_RUNNING;
    imu_led_set(1u);
}

uint8 imu_get_cali_status(void)
{
    return g_cali_flag;
}

void imu_reset_yaw(void)
{
    imu_angle.yaw       = 0.0f;
    imu_angle.yaw_total = 0.0f;
    imu_angle.yaw_show  = 0.0f;
}

/* ==================================================================================
 * 内部函数：联合静止判断（陀螺 + 加速度模长）
 * ================================================================================== */
static bool is_static_condition_met(float gyro_x, float gyro_y, float gyro_z, float acc_norm)
{
    bool gyro_static =
        (fabsf(gyro_x) < GYRO_STATIC_THRESHOLD) &&
        (fabsf(gyro_y) < GYRO_STATIC_THRESHOLD) &&
        (fabsf(gyro_z) < GYRO_STATIC_THRESHOLD);

    bool acc_static =
        (fabsf(acc_norm - ACC_STATIC_CENTER_G) < ACC_STATIC_TOL_G);

    return gyro_static && acc_static;
}

static float apply_deadband(float value, float deadband)
{
    if (fabsf(value) < deadband)
    {
        return 0.0f;
    }
    return value;
}

static float wrap_to_180(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static float hold_display_value(float current_value,
                                float shown_value,
                                float rate_abs,
                                float hold_rate_threshold,
                                float hold_angle_threshold)
{
    if ((rate_abs < hold_rate_threshold) &&
        (fabsf(current_value - shown_value) < hold_angle_threshold))
    {
        return shown_value;
    }
    return current_value;
}

/* ==================================================================================
 * 内部函数：Mahony 四元数核心算法（单精度浮点）
 * 入参：gx/gy/gz 单位为 rad/s；ax/ay/az 内部归一化
 * ================================================================================== */
static void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az)
{
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;
    float halfT = 0.5f * IMU_DT;

    norm = ax * ax + ay * ay + az * az;
    if (norm < 1e-12f)
    {
        return;
    }

    norm = sqrtf(norm);
    ax /= norm;
    ay /= norm;
    az /= norm;

    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    ex = (ay * vz - az * vy);
    ey = (az * vx - ax * vz);
    ez = (ax * vy - ay * vx);

    if (Ki_IMU > 0.0f)
    {
        exInt += ex * Ki_IMU * IMU_DT;
        eyInt += ey * Ki_IMU * IMU_DT;
        ezInt += ez * Ki_IMU * IMU_DT;

        gx += exInt;
        gy += eyInt;
        gz += ezInt;
    }

    gx += Kp_IMU * ex;
    gy += Kp_IMU * ey;
    gz += Kp_IMU * ez;

    {
        float qa = q0, qb = q1, qc = q2, qd = q3;

        q0 += (-qb * gx - qc * gy - qd * gz) * halfT;
        q1 += ( qa * gx + qc * gz - qd * gy) * halfT;
        q2 += ( qa * gy - qb * gz + qd * gx) * halfT;
        q3 += ( qa * gz + qb * gy - qc * gx) * halfT;
    }

    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm < 1e-12f)
    {
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
        return;
    }

    q0 /= norm;
    q1 /= norm;
    q2 /= norm;
    q3 /= norm;
}

/* ==================================================================================
 * 统一更新函数 (1ms PIT 中断调用)
 * ================================================================================== */
void imu_update_angle(void)
{
    float acc_x, acc_y, acc_z;
    float raw_gyro_x, raw_gyro_y, raw_gyro_z;
    float gyro_x_clean, gyro_y_clean, gyro_z_clean;
    float gyro_x_rad, gyro_y_rad, gyro_z_rad;
    float vx, vy, vz;
    float earth_yaw_rate;
    float pitch_arg;
    float delta_yaw;
    bool  system_static;

    /* 硬件未就绪时直接跳过，避免 SPI0 无超时死等拖死 CPU0 */
    if (!g_imu_ready)
    {
        return;
    }

    /* 1. 读取原始数据 */
    imu660rb_get_acc();
    imu660rb_get_gyro();

    /* 2. 转换物理单位 (g / dps) */
    acc_x = imu660rb_acc_transition(imu660rb_acc_x);
    acc_y = imu660rb_acc_transition(imu660rb_acc_y);
    acc_z = imu660rb_acc_transition(imu660rb_acc_z);

    raw_gyro_x = imu660rb_gyro_transition(imu660rb_gyro_x);
    raw_gyro_y = imu660rb_gyro_transition(imu660rb_gyro_y);
    raw_gyro_z = imu660rb_gyro_transition(imu660rb_gyro_z);

    /* 2.1 保存加速度计数据 */
    imu_angle.acc_x    = acc_x;
    imu_angle.acc_y    = acc_y;
    imu_angle.acc_z    = acc_z;
    imu_angle.acc_norm = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);

    /* 3. 非阻塞三轴零漂校准 */
    if (g_cali_flag == IMU_CALI_RUNNING)
    {
        if (is_static_condition_met(raw_gyro_x, raw_gyro_y, raw_gyro_z, imu_angle.acc_norm))
        {
            if (g_cali_count < CALI_COUNT)
            {
                g_cali_sum_x += raw_gyro_x;
                g_cali_sum_y += raw_gyro_y;
                g_cali_sum_z += raw_gyro_z;
                g_cali_count++;
            }
            else
            {
                g_bias_x = g_cali_sum_x / (float)CALI_COUNT;
                g_bias_y = g_cali_sum_y / (float)CALI_COUNT;
                g_bias_z = g_cali_sum_z / (float)CALI_COUNT;

                /* 校准完成时重置 Mahony 积分项并锁存垂直方向符号 */
                exInt = 0.0f;
                eyInt = 0.0f;
                ezInt = 0.0f;
                {
                    float vz_now = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
                    s_vz_sign = (vz_now >= 0.0f) ? 1.0f : -1.0f;
                }

                imu_reset_yaw();
                g_cali_flag = IMU_CALI_DONE;
                imu_led_set(0u);
            }
        }
    }

    /* 4. 数据清洗：减零漂 + 死区 */
    gyro_x_clean = apply_deadband(raw_gyro_x - g_bias_x, GYRO_DEADBAND_DPS);
    gyro_y_clean = apply_deadband(raw_gyro_y - g_bias_y, GYRO_DEADBAND_DPS);
    gyro_z_clean = apply_deadband(raw_gyro_z - g_bias_z, GYRO_DEADBAND_DPS);

    /* 5. 保存机体系清洗后的横滚/俯仰角速度 */
    imu_angle.roll_rate  = gyro_x_clean;
    imu_angle.pitch_rate = -gyro_y_clean;

    /* 6. 送入 Mahony 更新四元数 */
    gyro_x_rad = gyro_x_clean * DTOR;
    gyro_y_rad = gyro_y_clean * DTOR;
    gyro_z_rad = gyro_z_clean * DTOR;

    MahonyAHRSupdateIMU(gyro_x_rad, gyro_y_rad, gyro_z_rad, acc_x, acc_y, acc_z);

    /* 7. 四元数 -> 欧拉角 */
    pitch_arg = -2.0f * (q1 * q3 - q0 * q2);
    if (pitch_arg > 1.0f)  pitch_arg = 1.0f;
    if (pitch_arg < -1.0f) pitch_arg = -1.0f;

    imu_angle.pitch = asinf(pitch_arg) * RTOD;
    imu_angle.roll  = atan2f(2.0f * (q2 * q3 + q0 * q1),
                             q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * RTOD;

    /* 8. 倾斜补偿地理系航向积分（消除侧倾与爬坡时陀螺 Z 轴耦合偏差，保持倒置安装符号一致） */
#if IMU_USE_TILT_COMP_YAW
    vx = 2.0f * (q1 * q3 - q0 * q2);
    vy = 2.0f * (q0 * q1 + q2 * q3);
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    earth_yaw_rate = s_vz_sign * (gyro_x_clean * vx + gyro_y_clean * vy + gyro_z_clean * vz);
#else
    earth_yaw_rate = gyro_z_clean;
#endif
    imu_angle.yaw_rate = earth_yaw_rate;

    delta_yaw = earth_yaw_rate * IMU_DT;
    imu_angle.yaw       += delta_yaw;
    imu_angle.yaw_total += delta_yaw;
    imu_angle.yaw        = wrap_to_180(imu_angle.yaw);

    /* 9. 显示/控制保持判断 */
    system_static = is_static_condition_met(gyro_x_clean, gyro_y_clean, gyro_z_clean, imu_angle.acc_norm);

    if (system_static)
    {
        imu_angle.roll_show = hold_display_value(imu_angle.roll,
                                                 imu_angle.roll_show,
                                                 fabsf(imu_angle.roll_rate),
                                                 DISPLAY_HOLD_GYRO_DPS,
                                                 DISPLAY_HOLD_ANGLE_DEG);

        imu_angle.pitch_show = hold_display_value(imu_angle.pitch,
                                                  imu_angle.pitch_show,
                                                  fabsf(imu_angle.pitch_rate),
                                                  DISPLAY_HOLD_GYRO_DPS,
                                                  DISPLAY_HOLD_ANGLE_DEG);

        imu_angle.yaw_show = hold_display_value(imu_angle.yaw,
                                                imu_angle.yaw_show,
                                                fabsf(imu_angle.yaw_rate),
                                                DISPLAY_HOLD_GYRO_DPS,
                                                DISPLAY_HOLD_ANGLE_DEG);
    }
    else
    {
        imu_angle.roll_show  = imu_angle.roll;
        imu_angle.pitch_show = imu_angle.pitch;
        imu_angle.yaw_show   = imu_angle.yaw;
    }

    /* 实时刷新纵向坡度角 balance_roll */
    imu_angle.balance_roll = convert_balance_roll(imu_angle.roll);
}

/* ==================================================================================
 * 统一初始化函数
 * ================================================================================== */
void imu_init(void)
{
    g_imu_ready = (imu660rb_init() == 0u) ? 1u : 0u;

#if IMU_CALI_LED_ENABLE
    gpio_init(IMU_CALI_LED_PIN, GPO, IMU_CALI_LED_ACTIVE ? 0 : 1, GPO_PUSH_PULL);
#endif

    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;

    exInt = 0.0f;
    eyInt = 0.0f;
    ezInt = 0.0f;
    s_vz_sign = -1.0f;

    imu_angle.roll         = 0.0f;
    imu_angle.pitch        = 0.0f;
    imu_angle.yaw          = 0.0f;
    imu_angle.yaw_total    = 0.0f;
    imu_angle.roll_rate    = 0.0f;
    imu_angle.pitch_rate   = 0.0f;
    imu_angle.yaw_rate     = 0.0f;
    imu_angle.acc_x        = 0.0f;
    imu_angle.acc_y        = 0.0f;
    imu_angle.acc_z        = 0.0f;
    imu_angle.acc_norm     = 0.0f;
    imu_angle.roll_show    = 0.0f;
    imu_angle.pitch_show   = 0.0f;
    imu_angle.yaw_show     = 0.0f;
    imu_angle.balance_roll = 0.0f;

    g_bias_x     = 0.0f;
    g_bias_y     = 0.0f;
    g_bias_z     = 0.0f;
    g_cali_sum_x = 0.0f;
    g_cali_sum_y = 0.0f;
    g_cali_sum_z = 0.0f;
    g_cali_count = 0u;
    g_cali_flag  = IMU_CALI_IDLE;
}

IMU_AngleTypeDef imu_get_angle(void)
{
    uint32 irq_state = interrupt_global_disable();
    IMU_AngleTypeDef snap = imu_angle;
    interrupt_global_enable(irq_state);
    return snap;
}

IMU_AngleTypeDef imu_get_display_angle(void)
{
    return imu_get_angle();
}
