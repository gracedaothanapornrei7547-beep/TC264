/*
 * code/algorithm/Map_Nav.h
 *
 *  【核心算法层】1ms 2D 航位推算、坡度水平投影与可选非 RTK GPS 组合导航
 *  核心归属：CPU0 独占（s_pose 由 1ms 中断单写者更新，读取经关中断快照防撕裂）
 */

#ifndef CODE_ALGORITHM_MAP_NAV_H_
#define CODE_ALGORITHM_MAP_NAV_H_

#include "zf_common_headfile.h"

/* ================== 可选非 RTK GPS (TAU1201) 组合导航开关 ==================
 * 0: 纯惯导 + 轮速航位推算（默认，与当前硬件完全兼容）
 * 1: 启用 TAU1201 低权重航向偏置与门控位置 1D 卡尔曼融合（禁止在科目二开启）
 * 重要：libraries/zf_device/zf_device_gnss.h 默认 GNSS_UART=UART_3，与无刷电机冲突！
 * 开启 ENABLE_GPS_FUSION=1 前必须将其改为 UART_1 (UART1_TX_P02_2 / UART1_RX_P02_3)
 */
#ifndef ENABLE_GPS_FUSION
#define ENABLE_GPS_FUSION           (0)
#endif

#if ENABLE_GPS_FUSION
/* UART_1 / UART_3 为 C 枚举值（预处理阶段均为 0），故使用数组长度做编译期冲突拦截：
 * 若 GNSS_UART 仍为 UART_3（与无刷电调 SMALL_DRIVER_UART 冲突），此处会触发负数组长度编译错误。
 * 请在 libraries/zf_device/zf_device_gnss.h 中将 GNSS_UART 改为 UART_1 (UART1_TX_P02_2 / UART1_RX_P02_3) */
extern int map_nav_gnss_uart_must_not_collide_with_motor_uart[(GNSS_UART != SMALL_DRIVER_UART) ? 1 : -1];
#endif

/* ================== 统一里程与速度标定参数 ==================
 * 标定基准：Distance_cm = g_distance_measure / 285.0f
 *   场地复核：直推 2.0m 若读数有偏差，按比例更新 MAP_COUNTS_PER_CM = 旧值 * (读数 / 2.0f)
 * 符号说明：本车前进时电调回传速度为负值，故 speed_ref = v_mps * MAP_MPS_TO_SPEED_REF
 */
#define MAP_COUNTS_PER_CM           (285.0f)                        // 原始脉冲计数 / cm
#define MAP_SPEED_TO_MPS            (1.0f / MAP_COUNTS_PER_CM)      // 驱动原始速度单位 -> m/s (约 0.0035088)
#define MAP_MPS_TO_SPEED_REF        (-MAP_COUNTS_PER_CM)            // m/s (前进为正) -> speed_ref (前进为负)
#define MAP_WHEELBASE_L             (0.205f)                        // 官方 N1 单车轴距 (m)，用于前轴投影
#define MAP_DT_FAST                 (0.001f)                        // Map_SampleFast 周期 (1ms)
#define MAP_SLOPE_PROJ_MIN_DEG      (4.0f)                          // 超过该坡度时启用水平投影 cos(slope)

/* ================== GPS 融合参数（非 RTK TAU1201） ================== */
#define GPS_MIN_SAT_YAW             (6u)
#define GPS_MIN_SPEED_YAW_MPS       (1.20f)     // 低于此速度 GPS 航向噪声大，不融合航向
#define GPS_YAW_GATE_DEG            (35.0f)     // 航向残差门限 (deg)
#define GPS_POS_GATE_M              (3.00f)     // 位置残差门限 (m)
#define GPS_LATENCY_S               (0.20f)     // 链路/模块延迟外推补偿 (s)
#define GPS_EARTH_M_PER_DEG         (111319.5f) // 纬/经度度->米换算系数

/* ================== 位姿与 GPS 状态结构 ================== */
typedef struct
{
    float x;            // m，后轴 X（沿出发方向）
    float y;            // m，后轴 Y（横向）
    float yaw;          // deg，相对起点航向 [-180, 180)
    float yaw_total;    // deg，连续展开航向（不限幅）
    float dist;         // m，沿路径累计里程（前进为正）
    float speed;        // m/s，当前前进速度
    float x_front;      // m，前轴 X（Stanley 参考点）
    float y_front;      // m，前轴 Y（Stanley 参考点）
} Map_Pose_t;

typedef struct
{
    uint8  fix_valid;       // 1 = GPS 定位有效
    uint8  sat_used;        // 当前参与定位卫星数
    uint8  yaw_aligned;     // 1 = 已完成首次 GPS 航向零点对齐
    float  yaw_offset_deg;  // GPS 估计的航向漂移补偿 (deg)
    float  pos_err_m;       // 最近一次位置残差 (m)
    uint32 update_cnt;      // 有效融合帧计数
} Map_GpsStatus_t;

/* ================== 航位推算接口 ================== */
void       Map_Init(void);
void       Map_ResetOrigin(void);
void       Map_SampleFast(float yaw_deg, float fwd_speed_raw, float slope_deg);
void       Map_Update(void);
Map_Pose_t Map_GetPose(void);

/* ================== 可选 GPS 组合导航接口 ================== */
void            Map_GpsInit(void);
void            Map_GpsSetMode(uint8 allow_yaw_fuse, uint8 allow_pos_fuse);
void            Map_GpsTick10ms(void);
Map_GpsStatus_t Map_GpsGetStatus(void);

#endif /* CODE_ALGORITHM_MAP_NAV_H_ */
