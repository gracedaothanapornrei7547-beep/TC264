/*
 * code/debug/Debug_Display.c
 *
 *  【调试交互层】IPS114 (240x135, SPI2) 实时状态监控屏显驱动
 *  核心归属：CPU1 独占
 */

#include "Debug_Display.h"
#include "Shared_Data.h"
#include "IMU.h"

/* IPS114 静态标签一次性绘制 (240x135, 8x16 字体 -> 8 行) */
void Debug_Display_Init(void)
{
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_init();
    ips114_clear();

    ips114_show_string(0,   0 * 16, "S:");
    ips114_show_string(40,  0 * 16, "P:");
    ips114_show_string(80,  0 * 16, "C:");
    ips114_show_string(120, 0 * 16, "F:");
    ips114_show_string(160, 0 * 16, "I:");

    ips114_show_string(0,   1 * 16, "Pit:");
    ips114_show_string(120, 1 * 16, "Slp:");

    ips114_show_string(0,   2 * 16, "Yaw:");
    ips114_show_string(120, 2 * 16, "Ref:");

    ips114_show_string(0,   3 * 16, "V_m:");
    ips114_show_string(120, 3 * 16, "eCT:");

    ips114_show_string(0,   4 * 16, "X_m:");
    ips114_show_string(120, 4 * 16, "Y_m:");

    ips114_show_string(0,   5 * 16, "Dcm:");
    ips114_show_string(120, 5 * 16, "Tms:");

    ips114_show_string(0,   6 * 16, "Lff:");
    ips114_show_string(120, 6 * 16, "PWM:");
}

/* IPS114 周期刷新 (~20Hz)，所有坐标严格在 240x135 范围内 */
void Debug_Display_Refresh(void)
{
    ips114_show_uint(16,   0 * 16, g_current_subject, 1);
    ips114_show_uint(56,   0 * 16, g_subject_phase, 1);
    ips114_show_uint(96,   0 * 16, g_imu_cali_status, 1);
    ips114_show_uint(136,  0 * 16, g_fault_flag, 1);
    ips114_show_uint(176,  0 * 16, g_imu_ready, 1);

    ips114_show_float(32,  1 * 16, g_pitch_show, 3, 1);
    ips114_show_float(152, 1 * 16, g_balance_roll, 3, 1);

    ips114_show_float(32,  2 * 16, g_pose_yaw, 4, 1);
    ips114_show_float(152, 2 * 16, g_yaw_ref, 4, 1);

    ips114_show_float(32,  3 * 16, g_pose_speed_mps, 2, 2);
    ips114_show_float(152, 3 * 16, g_cross_err, 2, 2);

    ips114_show_float(32,  4 * 16, g_pose_x, 3, 1);
    ips114_show_float(152, 4 * 16, g_pose_y, 3, 1);

    ips114_show_float(32,  5 * 16, Distance_cm, 4, 0);
    ips114_show_uint(152,  5 * 16, g_subject_elapsed_ms, 5);

    ips114_show_float(32,  6 * 16, g_lean_ff, 3, 1);
    ips114_show_int(152,   6 * 16, PWM_Speed, 5);
}
