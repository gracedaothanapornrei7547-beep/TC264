/*
 * code/driver/IMU.h
 *
 *  【底层驱动层】IMU660RB (SPI0) 驱动、Mahony 四元数解算与倾斜补偿航向
 *  核心归属：CPU0 独占（1ms 中断更新，跨上下文读取经关中断快照保护防撕裂）
 */

#ifndef CODE_DRIVER_IMU_H_
#define CODE_DRIVER_IMU_H_

#include "zf_common_typedef.h"
#include "zf_common_headfile.h"
#include "zf_device_imu660rb.h"
#include "zf_driver_gpio.h"
#include <math.h>
#include <stdbool.h>

/* ================== 核心参数配置 ================== */
/* 陀螺仪零漂校准设置 */
#define CALI_COUNT                    600u
#define GYRO_STATIC_THRESHOLD         3.0f
#define GYRO_DEADBAND_DPS             0.25f

/* 加速度联合静止判断阈值（0.06g 容差，兼顾零漂精度与环境微振适应性） */
#define ACC_STATIC_CENTER_G           1.0f
#define ACC_STATIC_TOL_G              0.06f

/* 校准指示灯配置（可选，低电平点亮；校准期间常亮提示勿动车，完成后熄灭） */
#define IMU_CALI_LED_ENABLE           1
#define IMU_CALI_LED_PIN              (P21_4)
#define IMU_CALI_LED_ACTIVE           (0)      // 0: 低电平点亮, 1: 高电平点亮

/* 倾斜补偿地理系航向积分开关（消除大倾角转弯/爬坡时的 yaw 投影误差） */
#define IMU_USE_TILT_COMP_YAW         1

/* 显示保持参数 */
#define DISPLAY_HOLD_GYRO_DPS         10.0f
#define DISPLAY_HOLD_ANGLE_DEG        0.001f

/* 校准状态机 */
#define IMU_CALI_IDLE                 0u
#define IMU_CALI_RUNNING              1u
#define IMU_CALI_DONE                 2u

/* 滤波与周期参数 */
#define IMU_DT                        0.001f
#ifndef M_PI
#define M_PI                          3.1415926535f
#endif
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

    /* 连续航向 (不限幅，用于掉头/八字进度判断) */
    float yaw_total;

    /* 角速度 (去零漂，单位: dps) */
    float roll_rate;
    float pitch_rate;
    float yaw_rate;

    /* 加速度 (单位: g) */
    float acc_x;
    float acc_y;
    float acc_z;
    float acc_norm;

    /* 二次滤波保持后的角度 (用于主控控制/显示) */
    float roll_show;
    float pitch_show;
    float yaw_show;

    /* 纵向倾角/坡度 (以水平为 0°，用于科目三坡道识别与里程水平投影) */
    float balance_roll;
} IMU_AngleTypeDef;

/* ================== 全局状态标志 ================== */
extern volatile uint8 g_imu_ready;

/* ================== 全局接口 ================== */
void             imu_init(void);
void             imu_update_angle(void);
IMU_AngleTypeDef imu_get_angle(void);
IMU_AngleTypeDef imu_get_display_angle(void);
void             imu_start_calibration(void);
uint8            imu_get_cali_status(void);
void             imu_reset_yaw(void);
float            convert_balance_roll(float raw_roll);

#endif /* CODE_DRIVER_IMU_H_ */
