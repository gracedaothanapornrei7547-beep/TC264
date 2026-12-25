/*
 * sim/sil_bridge.c
 *
 * Host Software-in-the-Loop (SIL) bridge linking the REAL unmodified TC264
 * firmware modules (Control.c, Map_Nav.c, Stanley.c, Subject_Tasks.c,
 * Shared_Data.c, Servo.c, small_driver_uart_control.c) into a shared library
 * callable from sim/bike_sim.py via ctypes.
 */

#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Control.h"
#include "IMU.h"
#include "Map_Nav.h"
#include "Stanley.h"
#include "Subject_Tasks.h"
#include "Servo.h"
#include "small_driver_uart_control.h"
#include <math.h>

#if defined(_WIN32)
#define SIL_EXPORT __declspec(dllexport)
#else
#define SIL_EXPORT __attribute__((visibility("default")))
#endif

/* ================== Mock hardware globals ================== */
gnss_info_struct gnss;
uint8            gnss_flag = 0u;
volatile uint8   g_imu_ready = 1u;

static uint32           s_now_ms   = 0u;
static uint8            s_cnt_5ms  = 0u;
static uint8            s_cnt_10ms = 0u;
static uint8            s_fall_cnt = 0u;
static IMU_AngleTypeDef s_sim_ang;

uint32 system_getval_ms(void) { return s_now_ms; }
void   uart_init(uart_index_enum u, uint32 b, uint32 r, uint32 t) { (void)u; (void)b; (void)r; (void)t; }
void   uart_rx_interrupt(uart_index_enum u, uint8 s) { (void)u; (void)s; }
void   uart_write_buffer(uart_index_enum u, const uint8 *buf, uint32 len) { (void)u; (void)buf; (void)len; }
uint8  uart_query_byte(uart_index_enum u, uint8 *dat) { (void)u; (void)dat; return 0u; }
void   gpio_init(gpio_pin_enum p, gpio_mode_enum m, uint8 d, gpio_dir_enum dr) { (void)p; (void)m; (void)d; (void)dr; }
void   gpio_set_level(gpio_pin_enum p, uint8 d) { (void)p; (void)d; }
uint8  gpio_get_level(gpio_pin_enum p) { (void)p; return 1u; }
void   gnss_init(gps_device_enum dev) { (void)dev; memset(&gnss, 0, sizeof(gnss)); gnss_flag = 0u; }
uint8  gnss_data_parse(void) { return 0u; }

IMU_AngleTypeDef imu_get_angle(void) { return s_sim_ang; }
uint8            imu_get_cali_status(void) { return IMU_CALI_DONE; }

/* ================== Exported SIL API ================== */
SIL_EXPORT void sil_init(int subject_mode)
{
    memset(&s_sim_ang, 0, sizeof(s_sim_ang));
    memset(&gnss, 0, sizeof(gnss));
    gnss_flag  = 0u;
    s_now_ms   = 0u;
    s_cnt_5ms  = 0u;
    s_cnt_10ms = 0u;
    s_fall_cnt = 0u;

    g_distance_measure   = 0;
    Distance_cm          = 0.0f;
    g_speed_measure      = 0.0f;
    g_fault_flag         = 0u;
    g_subject_elapsed_ms = 0u;
    PWM_Speed            = 0;
    speed_ref            = 0;
    steer_lean           = 0.0f;
    g_lean_ff            = 0.0f;
    g_steer_ff           = 0.0f;
    target_rate          = 0.0f;
    angle_value          = SERVO_ANGLE_MID;

    Map_Init();
    Subject_Init((Subject_Mode_t)subject_mode);
    Subject_ResetRun();
    g_balance_enable = 1u;
    g_motor_enable   = 1u;
}

SIL_EXPORT void sil_inject_gps(int32 lat_csec, int32 lon_csec,
                               float speed_kmh, float direction_deg,
                               uint8 sat_used, uint8 state)
{
    int32 abs_lat = (lat_csec < 0) ? -lat_csec : lat_csec;
    int32 abs_lon = (lon_csec < 0) ? -lon_csec : lon_csec;

    gnss.ns               = (lat_csec < 0) ? 'S' : 'N';
    gnss.latitude_degree  = (uint16)(abs_lat / 360000);
    gnss.latitude_cent    = (uint16)((abs_lat % 360000) / 6000);
    gnss.latitude_second  = (uint16)(abs_lat % 6000);

    gnss.ew               = (lon_csec < 0) ? 'W' : 'E';
    gnss.longitude_degree = (uint16)(abs_lon / 360000);
    gnss.longitude_cent   = (uint16)((abs_lon % 360000) / 6000);
    gnss.longitude_second = (uint16)(abs_lon % 6000);

    gnss.speed            = speed_kmh;
    gnss.direction        = direction_deg;
    gnss.satellite_used   = sat_used;
    gnss.state            = state;
    gnss_flag             = 1u;
}

SIL_EXPORT void sil_step_1ms(float pitch_deg,
                             float pitch_rate_dps,
                             float yaw_deg,
                             float yaw_rate_dps,
                             float balance_roll_deg,
                             float acc_norm_g,
                             int16 raw_motor_spd,
                             float *out_servo_deg,
                             int16 *out_motor_pwm)
{
    s_now_ms++;

    s_sim_ang.pitch_show   = pitch_deg;
    s_sim_ang.pitch_rate   = pitch_rate_dps;
    s_sim_ang.yaw_show     = yaw_deg;
    s_sim_ang.yaw_rate     = yaw_rate_dps;
    s_sim_ang.balance_roll = balance_roll_deg;
    s_sim_ang.acc_norm     = acc_norm_g;

    g_pitch_show      = pitch_deg;
    g_pitch_rate      = pitch_rate_dps;
    g_balance_roll    = balance_roll_deg;
    g_imu_cali_status = IMU_CALI_DONE;

    /* ---- Mirror cpu0_main.c cc60_pit_ch0_isr (1ms) ---- */
    Map_SampleFast(yaw_deg, -g_speed_measure, balance_roll_deg);

    if (g_balance_enable && g_imu_ready && !g_fault_flag)
    {
        float lean_lim = Subject_GetLeanLimit();
        float fall_lim = (g_current_subject == SUBJECT_MODE_3) ? FAILSAFE_LEAN_S3_DEG : FAILSAFE_LEAN_S12_DEG;
        uint8 fall_thr = (g_current_subject == SUBJECT_MODE_3) ? FAILSAFE_LEAN_S3_TICKS : FAILSAFE_LEAN_S12_TICKS;

        if (fabsf(pitch_deg - LingDian) >= fall_lim)
        {
            if (++s_fall_cnt >= fall_thr)
            {
                g_fault_flag     = 1u;
                g_balance_enable = 0u;
                g_motor_enable   = 0u;
                speed_ref        = 0;
                g_lean_ff        = 0.0f;
                g_steer_ff       = 0.0f;
                angle_value      = SERVO_ANGLE_MID;
            }
        }
        else
        {
            s_fall_cnt = 0u;
        }

        if (g_balance_enable && !g_fault_flag)
        {
            angle_value = Gyro_Loop_Control(pitch_rate_dps, target_rate, &Gyro_PID);
            angle_value = Angle_Limit(angle_value + g_steer_ff + SERVO_ANGLE_MID);

            if (++s_cnt_5ms >= 5u)
            {
                s_cnt_5ms = 0u;
                float total_lean = Control_CombineLean(steer_lean, g_lean_ff, lean_lim);
                target_rate = Angle_Loop_Control(pitch_deg, total_lean, &Angle_PID, LingDian);
            }

            if (++s_cnt_10ms >= 10u)
            {
                s_cnt_10ms = 0u;
                Map_Pose_t p_now = Map_GetPose();
                steer_lean = Steering_Control(g_yaw_ref, p_now.yaw, &Steering_PID, Steer_Step);
            }
        }
    }
    else
    {
        s_fall_cnt  = 0u;
        s_cnt_5ms   = 0u;
        s_cnt_10ms  = 0u;
        angle_value = SERVO_ANGLE_MID;
    }

    /* ---- Mirror cpu0_main.c cc60_pit_ch1_isr (10ms) ---- */
    if ((s_now_ms % 10u) == 0u)
    {
        g_speed_measure = (float)raw_motor_spd;
        g_distance_measure += (int32)(-raw_motor_spd);
        if (g_distance_measure < 0) g_distance_measure = 0;
        Distance_cm = (float)g_distance_measure / MAP_COUNTS_PER_CM;

        Map_Update();
#if ENABLE_GPS_FUSION
        Map_GpsTick10ms();
#endif

        Map_Pose_t pose = Map_GetPose();
        g_pose_x         = pose.x;
        g_pose_y         = pose.y;
        g_pose_yaw       = pose.yaw;
        g_pose_speed_mps = pose.speed;

        if (g_balance_enable && !g_fault_flag)
        {
            Subject_Process();
        }

        if (g_motor_enable && !g_fault_flag)
        {
            PWM_Speed = Speed_Loop_Control((float)speed_ref, g_speed_measure, &Speed_PID);
        }
        else
        {
            PWM_Speed = 0;
        }
    }

    *out_servo_deg = angle_value;
    *out_motor_pwm = PWM_Speed;
}

SIL_EXPORT void sil_get_telemetry(float *out14)
{
    Map_Pose_t p = Map_GetPose();
    out14[0]  = p.x;
    out14[1]  = p.y;
    out14[2]  = p.yaw;
    out14[3]  = p.speed;
    out14[4]  = g_yaw_ref;
    out14[5]  = g_lean_ff;
    out14[6]  = steer_lean;
    out14[7]  = g_cross_err;
    out14[8]  = (float)g_subject_phase;
    out14[9]  = (float)g_fault_flag;
    out14[10] = (float)g_subject_elapsed_ms;
    out14[11] = (float)g_motor_enable;
    out14[12] = (float)g_balance_enable;
    out14[13] = Distance_cm;
}

SIL_EXPORT void sil_get_gps_status(float *out6)
{
    Map_GpsStatus_t st = Map_GpsGetStatus();
    out6[0] = (float)st.fix_valid;
    out6[1] = (float)st.sat_used;
    out6[2] = (float)st.yaw_aligned;
    out6[3] = st.yaw_offset_deg;
    out6[4] = st.pos_err_m;
    out6[5] = (float)st.update_cnt;
}

SIL_EXPORT float sil_get_lingdian(void)
{
    return LingDian;
}
