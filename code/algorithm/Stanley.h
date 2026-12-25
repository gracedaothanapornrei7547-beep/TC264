/*
 * code/algorithm/Stanley.h
 *
 *  【核心算法层】增广 Stanley 横向路径跟踪（直线/圆弧/单调滑窗）与双曲率前馈
 *  核心归属：CPU0 10ms 科目调度层调用
 */

#ifndef CODE_ALGORITHM_STANLEY_H_
#define CODE_ALGORITHM_STANLEY_H_

#include "zf_common_headfile.h"
#include "Map_Nav.h"

/* ================== 路径点定义 ================== */
typedef struct
{
    float x;            // m，局部坐标系 X
    float y;            // m，局部坐标系 Y
    float heading_deg;  // deg，路径切向航向 [-180, 180)
    float kappa;        // 1/m，有符号曲率（左转 CCW 为正，右转 CW 为负）
    float v_ref_mps;    // m/s，该路点建议参考车速
} Stanley_PathPoint_t;

/* ================== 增广 Stanley + 曲率倾角前馈配置 ================== */
typedef struct
{
    float k;                    // 横向误差增益 K
    float k_s;                  // 低速软化项 k_s（防止慢速 1/v 奇异放大）
    float k_v;                  // 高速衰减系数 k_v（分母 = k_s + k_v * |v|）
    float k_yaw_damp;           // 航向角速度阻尼（抑制高速画龙，单位: deg / dps）
    float corr_limit_deg;       // 横向修正航向角上限 (deg)
    float ct_sign;              // 横偏修正方向符号（默认 -1.0f，与转向安装极性匹配）
    float lean_ff_sign;         // 曲率倾角前馈符号（默认 +1.0f，需与 Steering_Control 极性一致）
    float lean_ff_limit_deg;    // 曲率倾角前馈限幅 (deg)
    float steer_ff_gain;        // 运动学前轮转角前馈系数 (atan(L*kappa) 比例，1.0=1:1连杆，0=禁用)
    float steer_ff_limit_deg;   // 运动学前轮转角前馈限幅 (deg)
    float lean_ff_lpf_alpha;    // 前馈一阶低通旧值权重（同步平滑 lean_ff 与 steer_ff）
    float ct_lpf_alpha;         // 横向误差一阶低通旧值权重（草地/颠簸段适度滤波）
    float min_speed_mps;        // 低于此速度时不施加横向纠偏（确保起步平稳）
} Stanley_Config_t;

/* ================== 跟踪输出 ================== */
typedef struct
{
    float  yaw_ref;             // 目标航向参考 (deg) -> 输入 Steering_Control
    float  lean_ff;             // 滤波后稳态曲率倾角前馈 (deg) -> 叠加到 Angle_Loop_Control 目标
    float  steer_ff;            // 滤波后运动学前轮转角前馈 (deg) -> 叠加到舵机偏移（消除稳态弯道倾角放大）
    float  cross_err;           // 前轴有符号横向偏差 (m)
    float  heading_err;         // 航向误差 (deg)
    float  kappa;               // 当前位置插值曲率 (1/m)
    uint16 closest_idx;         // 单调滑窗最近路径点索引
    uint8  path_finished;       // 1 = 已到达路径终点
} Stanley_Output_t;

/* ================== 对外接口 ================== */
void Stanley_ResetFilter(void);

Stanley_Output_t Stanley_TrackLine(const Map_Pose_t *pose,
                                   float x0,
                                   float y0,
                                   float heading_deg,
                                   float yaw_rate_dps,
                                   const Stanley_Config_t *cfg);

Stanley_Output_t Stanley_TrackArc(const Map_Pose_t *pose,
                                  float cx,
                                  float cy,
                                  float radius,
                                  int8  ccw,
                                  float yaw_rate_dps,
                                  const Stanley_Config_t *cfg);

Stanley_Output_t Stanley_TrackPath(const Map_Pose_t *pose,
                                   const Stanley_PathPoint_t *pts,
                                   uint16 count,
                                   uint16 *io_cur_idx,
                                   uint16 search_window,
                                   float yaw_rate_dps,
                                   const Stanley_Config_t *cfg);

#endif /* CODE_ALGORITHM_STANLEY_H_ */
