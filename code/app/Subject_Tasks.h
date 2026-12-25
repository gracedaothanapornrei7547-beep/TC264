/*
 * code/app/Subject_Tasks.h
 *
 *  【应用调度层】第 21 届智能车单车定向组三科目状态机、物理增益调度与多层保护
 *  核心归属：CPU0 10ms 低优先级中断调度（参数写入经关中断保护与 1ms 环原子同步）
 */

#ifndef CODE_APP_SUBJECT_TASKS_H_
#define CODE_APP_SUBJECT_TASKS_H_

#include "zf_common_headfile.h"
#include "Shared_Data.h"

/* ================== 科目模式与相位枚举 ================== */
typedef enum
{
    SUBJECT_MODE_1 = 1,     // 科目一：15~30m 直线往返竞速（增广 Stanley + 弧形掉头前馈）
    SUBJECT_MODE_2 = 2,     // 科目二：R=2m 圆内 2m 双锥桶八字慢速（增广 Stanley + 滑窗 + 曲率前馈）
    SUBJECT_MODE_3 = 3      // 科目三：20~30m 颠簸路段往返（坡道滞回 + 草地抗扰 + 锥桶绕桩）
} Subject_Mode_t;

typedef enum
{
    PHASE_IDLE          = 0,
    PHASE_OUT           = 1,    // 去程 / 科目二八字运行
    PHASE_TURN          = 2,    // 180° 掉头半圆
    PHASE_BACK          = 3,    // 返程 / 科目三锥桶绕桩
    PHASE_BRAKING       = 4,    // 两阶段安全闭环减速
    PHASE_DONE          = 5,    // 完赛停止
    PHASE_FAULT         = 6     // 失稳/航向发散保护停机
} Subject_Phase_t;

/* ================== 编译期默认科目与通用安全参数 ================== */
#ifndef DEFAULT_SUBJECT_MODE
#define DEFAULT_SUBJECT_MODE        SUBJECT_MODE_1
#endif

#define SUBJECT_DT_S                (0.01f)     // 科目调度周期 (10ms)
#define STANLEY_CT_SIGN             (-1.0f)     // 横偏纠偏方向符号（与转向极性匹配）
#define LEAN_FF_SIGN                (1.0f)      // 曲率倾角前馈符号（与 Steering_Control 极性一致）
#define STEER_FF_GAIN               (1.0f)      // 运动学前轮转角前馈比例（atan(L*kappa)，按前叉连杆传动比配置，置 0 可禁用）
#define STEER_FF_LIMIT_DEG          (25.0f)     // 运动学前轮转角前馈限幅 (deg)
#define BALANCE_GAIN_MARGIN         (2.7f)      // 相对临界增益 g*L/v^2 的闭环裕度系数
#define LAUNCH_MIN_SPEED_MPS        (0.60f)     // 无扰起步最低初始速度参考 (m/s)

#define BRAKE_STOP_SPEED_MPS        (0.20f)     // 低于此速度视为已停稳，允许切断电机
#define BRAKE_TIMEOUT_MS            (2500u)     // 闭环减速保护超时 (ms)
#define FAILSAFE_YAW_ERR_DEG        (90.0f)     // 直线段航向发散保护阈值 (deg)
#define FAILSAFE_YAW_DEBOUNCE_TICKS (30u)       // 300ms 持续发散才触发保护
#define FAILSAFE_LEAN_S12_DEG       (38.0f)     // 科一/科二摔倒保护倾角 (deg)
#define FAILSAFE_LEAN_S3_DEG        (42.0f)     // 科三坡道/颠簸保护倾角 (deg)
#define FAILSAFE_LEAN_S12_TICKS     (50u)       // 科一/科二 50ms 消抖
#define FAILSAFE_LEAN_S3_TICKS      (80u)       // 科三 80ms 消抖

/* ================== 科目一：直线往返竞速 (15~30m) ================== */
#define S1_OUT_DIST_M               (15.0f)     // 出发直道距离 (m，按赛场实际测量调整)
#define S1_TURN_RADIUS_M            (0.90f)     // 掉头半圆半径 (m)
#define S1_TURN_DIR                 (1)         // 掉头方向：+1 左转(CCW)，-1 右转(CW)
#define S1_RETURN_TO_ORIGIN_Y       (0)         // 0: 沿掉头出口直线返回; 1: 拉回 y=0 原点中线
#define S1_V_CRUISE_MPS             (2.00f)     // 起步巡航目标速度 (m/s)
#define S1_V_SPRINT_MPS             (2.60f)     // 直道冲刺目标速度 (m/s)
#define S1_V_TURN_MPS               (1.25f)     // 掉头目标速度 (m/s)
#define S1_MAX_ACCEL_MPS2           (2.20f)     // 速度参考斜坡加速度限制 (m/s^2)
#define S1_DECEL_LEAD_M             (3.50f)     // 进掉头/终点前提前减速距离 (m)
#define S1_RETURN_FINISH_X_M        (0.50f)     // 返程终点 x 阈值 (m)
#define S1_MAX_TOTAL_DIST_M         (40.0f)     // 总里程跑飞兜底上限 (m)
#define S1_TURN_TIMEOUT_TICKS       (600u)      // 掉头超时保护 (6s)
#define S1_LEAN_LIMIT_DEG           (16.0f)     // 科目一最大目标侧倾角 (deg)

/* ================== 科目二：八字慢速 (R<=2m, 双锥桶间距 2m) ================== */
#define S2_CONE_DIST_M              (2.00f)     // 两锥桶中心间距 (m)
#define S2_LOOP_R_M                 (0.78f)     // 单环半径 (m)，max_r = 1.0+0.78 = 1.78m < 2.0m 规则边界
#define S2_LAUNCH_MODE              (1)         // 1: 切线斜发车（匹配官方图 1.2.1，零曲率尖峰，推荐）; 0: 未旋转场坐标
#define S2_TARGET_SPEED_MPS         (1.15f)     // 慢速巡航目标速度 (m/s，可按地面附着条件微调)
#define S2_MAX_ACCEL_MPS2           (1.20f)     // 柔和起步斜坡 (m/s^2)
#define S2_STANLEY_K                (0.45f)     // 增广 Stanley 横偏增益（置 0.0f 可切换为纯前馈+航向模式）
#define S2_STANLEY_KS               (0.55f)     // 低速软化项 k_s，消除慢速 1/v 奇异放大
#define S2_STANLEY_KV               (0.50f)     // 速度衰减项 k_v
#define S2_CORR_LIMIT_DEG           (22.0f)     // 横偏航向修正限幅 (deg)
#define S2_LEAN_FF_LIMIT_DEG        (14.0f)     // 曲率倾角前馈限幅 (deg)
#define S2_LEAN_FF_LPF_ALPHA        (0.88f)     // M 交叉点倾角反转低通系数
#define S2_LEAN_LIMIT_DEG           (14.0f)     // 科目二最大目标侧倾角 (deg)
#define S2_SEARCH_WINDOW            (12u)       // 单调滑窗搜索宽度（防止八字交叉点 M 跳段）
#define S2_MAX_PATH_PTS             (160u)      // 路径表容量

/* ================== 科目三：颠簸路段往返 (20~30m: 坡道+草地+锥桶) ================== */
#define S3_COURSE_LEN_M             (25.0f)     // 发车区到掉头区距离 (m，按赛场实际测量调整)
#define S3_RAMP_START_M             (4.0f)      // 预计坡道区起点 (m)
#define S3_RAMP_END_M               (11.0f)     // 预计坡道区终点 (m)
#define S3_GRASS_START_M            (13.0f)     // 预计草地区起点 (m)
#define S3_GRASS_END_M              (21.0f)     // 预计草地区终点 (m)
#define S3_TURN_RADIUS_M            (1.00f)     // 掉头半圆半径 (m)
#define S3_TURN_DIR                 (-1)        // -1 右转进入下方返程道（匹配官方图 1.3.1）
#define S3_CONE_COUNT               (3u)        // 锥桶数量（2~5m 间距）
#define S3_CONE_SLALOM_AMP_M        (0.60f)     // 绕桩 S 弯横向偏移幅值 (m)
#define S3_V_FLAT_MPS               (1.50f)     // 平路目标速度 (m/s)
#define S3_V_RAMP_UP_MPS            (1.80f)     // 上坡补动力目标速度 (m/s)
#define S3_V_RAMP_DOWN_MPS          (1.25f)     // 下坡控速目标速度 (m/s)
#define S3_V_GRASS_MPS              (1.45f)     // 草地稳定通过速度 (m/s)
#define S3_V_TURN_MPS               (1.20f)     // 掉头速度 (m/s)
#define S3_V_SLALOM_MPS             (1.30f)     // 绕桩速度 (m/s)
#define S3_MAX_ACCEL_MPS2           (1.60f)     // 加减速斜坡 (m/s^2)
#define S3_LEAN_LIMIT_DEG           (15.0f)     // 科目三最大目标侧倾角 (deg)
#define S3_RAMP_UP_ENTER_DEG        (7.0f)      // 上坡滞回进入阈值 (deg)
#define S3_RAMP_DOWN_ENTER_DEG      (-6.0f)     // 下坡滞回进入阈值 (deg)
#define S3_RAMP_EXIT_ABS_DEG        (4.0f)      // 回平滞回退出阈值 (deg)
#define S3_RAMP_ENTER_TICKS         (5u)        // 上/下坡确认消抖 (50ms)
#define S3_RAMP_EXIT_TICKS          (10u)       // 回平确认消抖 (100ms)
#define S3_BUMP_ACC_TOL_G           (0.25f)     // 颠簸振动检测阈值 |acc_norm - 1.0|
#define S3_MAX_TOTAL_DIST_M         (65.0f)     // 跑飞兜底总里程 (m)
#define S3_MAX_PATH_PTS             (128u)      // 返程绕桩路径表容量

/* ================== 对外接口 ================== */
void  Subject_Init(Subject_Mode_t mode);
void  Subject_Switch(Subject_Mode_t mode);
void  Subject_ResetRun(void);
void  Subject_Process(void);
float Subject_GetLeanLimit(void);

#endif /* CODE_APP_SUBJECT_TASKS_H_ */
