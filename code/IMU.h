#ifndef _IMU_H_
#define _IMU_H_

#include "zf_common_typedef.h"
#include "zf_common_headfile.h"
#include "zf_device_imu660rb.h"
#include "zf_driver_gpio.h"
#include <math.h>
#include <stdbool.h>

/* ================== 核心参数配置 ================== */
/* 陀螺仪零漂校准设置 */
#define CALI_COUNT                    600
#define GYRO_STATIC_THRESHOLD         3.0f
#define GYRO_DEADBAND_DPS             0.25f

/* 加速度联合静止判断阈值 */
#define ACC_STATIC_CENTER_G           1.0f     // 静止时加速度模长中心值
#define ACC_STATIC_TOL_G              0.015f   // 允许偏差 0.05~0.10 之间

/* 显示保持参数 */
#define DISPLAY_HOLD_GYRO_DPS         10.0f    // 角速度低于该值，认为可进入显示保持
#define DISPLAY_HOLD_ANGLE_DEG        0.001f   // 二次滤波死区参数

/* 校准状态机 */
#define IMU_CALI_IDLE                 0
#define IMU_CALI_RUNNING              1
#define IMU_CALI_DONE                 2

/* 滤波与周期参数 */
#define IMU_DT                        0.001f
#define M_PI                          3.1415926535f
#define RTOD                          57.2957795f
#define DTOR                          0.01745329f

/* Mahony 算法 PI 调节参数 */
#define Kp_IMU                        3.7f
#define Ki_IMU                        0.003f

/* ================== 数据结构定义 ================== */
typedef struct
{
    /* 姿态角 (单位: 度) */
    float roll;
    float pitch;
    float yaw;

    /* 连续航向 (不限幅) */
    float yaw_total;

    /* 角速度（去零漂，单位: dps） */
    float roll_rate;
    float pitch_rate;
    float yaw_rate;

    /* 加速度（原始转化值，单位: g） */
    float acc_x;
    float acc_y;
    float acc_z;
    float acc_norm;

    /* 二次滤波保持后的角度（用于主控显示/决策） */
    float roll_show;
    float pitch_show;
    float yaw_show;

    /* 纵向倾角/坡度（以水平为0度，专门用于科目三坡道/桥梁识别） */
    float balance_roll;
} IMU_AngleTypeDef;

/* ================== 全局接口 ================== */
void imu_init(void);
void imu_update_angle(void);
IMU_AngleTypeDef imu_get_angle(void);
IMU_AngleTypeDef imu_get_display_angle(void);
void imu_start_calibration(void);
float convert_balance_roll(float raw_roll);

#endif /* _IMU_H_ */

