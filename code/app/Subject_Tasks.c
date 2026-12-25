/*
 * code/app/Subject_Tasks.c
 *
 *  【应用调度层】第 21 届智能车单车定向组三科目状态机、物理增益调度与多层保护
 */

#include "Subject_Tasks.h"
#include "Shared_Data.h"
#include "Control.h"
#include "IMU.h"
#include "Map_Nav.h"
#include "Stanley.h"
#include <math.h>

#define SUBJ_PI         (3.14159265f)
#define SUBJ_HALF_PI    (1.57079633f)
#define SUBJ_RAD2DEG    (57.2957795f)

/* ================== 科目内部运行状态 ================== */
static Subject_Phase_t     s_phase               = PHASE_IDLE;
static float               s_speed_ref_mps       = 0.0f;
static uint8               s_speed_inited        = 0u;
static uint32              s_phase_ticks         = 0u;
static uint32              s_brake_start_ms      = 0u;
static uint8               s_yaw_fault_ticks     = 0u;

/* 掉头圆心与进入角 */
static float               s_turn_cx             = 0.0f;
static float               s_turn_cy             = 0.0f;
static float               s_turn_return_y       = 0.0f;
static float               s_turn_start_yaw_tot  = 0.0f;

/* 科目二：精确 G1 切线圆弧八字路径表 */
static Stanley_PathPoint_t s_s2_path[S2_MAX_PATH_PTS];
static uint16              s_s2_count            = 0u;
static uint16              s_s2_idx              = 0u;

/* 科目三：坡道滞回状态机 + 返程锥桶绕桩路径表 */
typedef enum
{
    RAMP_FLAT = 0,
    RAMP_UP   = 1,
    RAMP_DOWN = 2
} ramp_state_t;

static ramp_state_t        s_ramp_state          = RAMP_FLAT;
static uint8               s_ramp_cnt            = 0u;
static const float         s_s3_cones_x[S3_CONE_COUNT] = {18.0f, 14.5f, 11.0f};
static Stanley_PathPoint_t s_s3_slalom[S3_MAX_PATH_PTS];
static uint16              s_s3_count            = 0u;
static uint16              s_s3_idx              = 0u;

static float subj_clamp(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

float Subject_GetLeanLimit(void)
{
    switch ((Subject_Mode_t)g_current_subject)
    {
        case SUBJECT_MODE_1: return S1_LEAN_LIMIT_DEG;
        case SUBJECT_MODE_2: return S2_LEAN_LIMIT_DEG;
        case SUBJECT_MODE_3: return S3_LEAN_LIMIT_DEG;
        default:             return S1_LEAN_LIMIT_DEG;
    }
}

/* ==================================================================================
 * 基于物理模型的 1/v^2 增益调度：
 *   无飞轮单车稳态平衡临界增益 K_crit(v) = g * L / v^2
 *   保证内环等效增益 K_loop = Angle_PID.kp * Gyro_PID.kp ≈ BALANCE_GAIN_MARGIN * K_crit(v)
 *   （同时叠加运动学前轮转角前馈 steer_ff，消除弯道倾角稳态放大）
 * ================================================================================== */
static void Subject_ApplySpeedGainSchedule(float v_mps, Subject_Mode_t mode)
{
    float v_s = subj_clamp(fabsf(v_mps), 0.70f, 3.00f);
    float k_crit = (9.80665f * MAP_WHEELBASE_L) / (v_s * v_s);
    float k_loop_target = BALANCE_GAIN_MARGIN * k_crit;

    float t = subj_clamp((v_s - 0.80f) / 1.80f, 0.0f, 1.0f);
    float angle_kp = 19.5f + t * (10.0f - 19.5f);
    float angle_kd = 16.0f + t * (12.0f - 16.0f);
    float gyro_kd  = 0.55f + t * (0.40f - 0.55f);
    float gyro_kp  = subj_clamp(k_loop_target / angle_kp, 0.055f, 0.36f);
    float steer_kp = 0.42f;
    float steer_kd = 3.2f;

    if (mode == SUBJECT_MODE_1)
    {
        steer_kp = 0.42f + t * (0.58f - 0.42f);
        steer_kd = 3.2f;
    }
    else if (mode == SUBJECT_MODE_2)
    {
        steer_kp = 0.40f;
        steer_kd = 3.8f;
    }

    uint32 irq_state = interrupt_global_disable();
    Angle_PID.kp    = angle_kp;
    Angle_PID.kd    = angle_kd;
    Gyro_PID.kd     = gyro_kd;
    Gyro_PID.kp     = gyro_kp;
    Steering_PID.kp = steer_kp;
    Steering_PID.kd = steer_kd;
    interrupt_global_enable(irq_state);
}

/* ==================================================================================
 * 两阶段安全闭环刹停：先拉 speed_ref -> 0 并保持平衡，待停稳或超时后再断电调
 * ================================================================================== */
static void Subject_EnterBraking(void)
{
    if (s_phase == PHASE_BRAKING || s_phase == PHASE_DONE || s_phase == PHASE_FAULT)
    {
        return;
    }
    s_phase          = PHASE_BRAKING;
    g_subject_phase  = (uint8)s_phase;
    s_brake_start_ms = g_sys_tick_ms;
    g_lean_ff        = 0.0f;
    g_steer_ff       = 0.0f;
}

static void Subject_UpdateBraking(const Map_Pose_t *pose)
{
    s_speed_ref_mps = Speed_Ref_Slew(s_speed_ref_mps, 0.0f, 2.5f * SUBJECT_DT_S);
    speed_ref       = (int16)(s_speed_ref_mps * MAP_MPS_TO_SPEED_REF);
    g_yaw_ref       = pose->yaw;
    g_lean_ff       = 0.0f;
    g_steer_ff      = 0.0f;
    g_cross_err     = 0.0f;

    uint8 stopped = (fabsf(pose->speed) < BRAKE_STOP_SPEED_MPS) ? 1u : 0u;
    uint8 timeout = ((uint32)(g_sys_tick_ms - s_brake_start_ms) >= BRAKE_TIMEOUT_MS) ? 1u : 0u;
    if (stopped || timeout)
    {
        s_speed_ref_mps = 0.0f;
        speed_ref       = 0;
        g_motor_enable  = 0u;
        s_phase         = PHASE_DONE;
        g_subject_phase = (uint8)s_phase;
    }
}

static uint8 Subject_CheckYawDivergence(const Map_Pose_t *pose, float yaw_ref_deg)
{
    if (fabsf(normalize_angle(pose->yaw - yaw_ref_deg)) > FAILSAFE_YAW_ERR_DEG)
    {
        if (++s_yaw_fault_ticks >= FAILSAFE_YAW_DEBOUNCE_TICKS)
        {
            g_fault_flag     = 2u;
            g_balance_enable = 0u;
            g_motor_enable   = 0u;
            speed_ref        = 0;
            g_lean_ff        = 0.0f;
            g_steer_ff       = 0.0f;
            s_phase          = PHASE_FAULT;
            g_subject_phase  = (uint8)s_phase;
            return 1u;
        }
    }
    else
    {
        s_yaw_fault_ticks = 0u;
    }
    return 0u;
}

/* ==================================================================================
 * 科目二路径生成：精确 G1 切线圆弧 + 直线内切交叉八字（匹配官方图 1.2.1）
 * 几何参数（默认 d=1.0m, R=0.78m）：
 *   - 锥桶 C1=(-1, 0), C2=(+1, 0), 中心 M=(0, 0), 发车门 S=(-2, 0)
 *   - 外接最大半径 = d + R = 1.78m < 2.0m（留 22cm 边界余量）
 *   - 距锥桶最小距离 = R = 0.78m（35cm 方桶 + 15cm 车半宽后仍留 38cm 净空）
 *   - 交叉点 M 为长 1.25m 的零曲率直线过渡，全段无曲率尖峰
 *   - S2_LAUNCH_MODE=1 时将整条路径旋转 +alpha 并平移，使发车点为 (0,0)、初航向为 0°
 * ================================================================================== */
static void s2_push_pt(float fx, float fy, float fhdg_rad, float kappa, float v_ref,
                       float sx0, float sy0, float rot_c, float rot_s)
{
    if (s_s2_count >= S2_MAX_PATH_PTS) return;
    float dx = fx - sx0;
    float dy = fy - sy0;
    float rot_deg = atan2f(rot_s, rot_c) * SUBJ_RAD2DEG;

    s_s2_path[s_s2_count].x           = dx * rot_c - dy * rot_s;
    s_s2_path[s_s2_count].y           = dx * rot_s + dy * rot_c;
    s_s2_path[s_s2_count].heading_deg = normalize_angle(fhdg_rad * SUBJ_RAD2DEG + rot_deg);
    s_s2_path[s_s2_count].kappa       = kappa;
    s_s2_path[s_s2_count].v_ref_mps   = v_ref;
    s_s2_count++;
}

static void s2_append_line(float x0, float y0, float x1, float y1, uint16 segs,
                           uint8 skip_first, float v_ref,
                           float sx0, float sy0, float rot_c, float rot_s)
{
    float hdg = atan2f(y1 - y0, x1 - x0);
    uint16 start = skip_first ? 1u : 0u;
    for (uint16 i = start; i <= segs; i++)
    {
        float t = (float)i / (float)segs;
        s2_push_pt(x0 + t * (x1 - x0), y0 + t * (y1 - y0), hdg, 0.0f, v_ref,
                   sx0, sy0, rot_c, rot_s);
    }
}

static void s2_append_arc(float cx, float cy, float r, float th0, float th1, int8 ccw,
                          uint16 segs, uint8 skip_first, float v_ref,
                          float sx0, float sy0, float rot_c, float rot_s)
{
    float dir   = (ccw >= 0) ? 1.0f : -1.0f;
    float kappa = dir / r;
    uint16 start = skip_first ? 1u : 0u;
    for (uint16 i = start; i <= segs; i++)
    {
        float t  = (float)i / (float)segs;
        float th = th0 + t * (th1 - th0);
        float px = cx + r * cosf(th);
        float py = cy + r * sinf(th);
        float hdg = th + dir * SUBJ_HALF_PI;
        s2_push_pt(px, py, hdg, kappa, v_ref, sx0, sy0, rot_c, rot_s);
    }
}

static void Subject2_GenerateFigure8(void)
{
    const float d = S2_CONE_DIST_M * 0.5f;
    float r = S2_LOOP_R_M;
    if (r > d * 0.92f) r = d * 0.92f;

    float alpha = asinf(r / d);
    float sa = sinf(alpha);
    float ca = cosf(alpha);
    float v  = S2_TARGET_SPEED_MPS;

    // 场坐标系关键切点
    float sx = -2.0f * d;
    float sy = 0.0f;

    float t1x = -d - r * sa, t1y = -r * ca;   // C1 下外切点（发车直线入环）
    float t2x = -d + r * sa, t2y = -r * ca;   // C1 下内切点（过 M 上右直线）
    float t3x =  d - r * sa, t3y =  r * ca;   // C2 上内切点
    float t4x =  d - r * sa, t4y = -r * ca;   // C2 下内切点（过 M 上左直线）
    float t5x = -d + r * sa, t5y =  r * ca;   // C1 上内切点
    float t6x = -d - r * sa, t6y =  r * ca;   // C1 上外切点（回发车门）

#if S2_LAUNCH_MODE
    float rot_c = ca;       // 旋转 +alpha：使发车切线方向 (-alpha) 对齐局部 +X (0°)
    float rot_s = sa;
#else
    float rot_c = 1.0f;
    float rot_s = 0.0f;
#endif

    s_s2_count = 0u;
    s_s2_idx   = 0u;

    // 1. 发车直线入 C1 下沿
    s2_append_line(sx, sy, t1x, t1y, 7u, 0u, v, sx, sy, rot_c, rot_s);
    // 2. C1 下圆弧 (CCW)
    s2_append_arc(-d, 0.0f, r, -SUBJ_HALF_PI - alpha, -SUBJ_HALF_PI + alpha,  1, 18u, 1u, v, sx, sy, rot_c, rot_s);
    // 3. 直线穿越交叉点 M (T2 -> T3)
    s2_append_line(t2x, t2y, t3x, t3y, 14u, 1u, v, sx, sy, rot_c, rot_s);
    // 4. C2 外圆弧 (CW，从上绕右到下)
    s2_append_arc( d, 0.0f, r,  SUBJ_HALF_PI + alpha, -SUBJ_HALF_PI - alpha, -1, 48u, 1u, v, sx, sy, rot_c, rot_s);
    // 5. 直线穿越交叉点 M (T4 -> T5)
    s2_append_line(t4x, t4y, t5x, t5y, 14u, 1u, v, sx, sy, rot_c, rot_s);
    // 6. C1 上圆弧 (CCW)
    s2_append_arc(-d, 0.0f, r,  SUBJ_HALF_PI - alpha,  SUBJ_HALF_PI + alpha,  1, 18u, 1u, v, sx, sy, rot_c, rot_s);
    // 7. 直线回到发车门中心 S
    s2_append_line(t6x, t6y, sx, sy, 7u, 1u, v, sx, sy, rot_c, rot_s);
}

/* ==================================================================================
 * 科目三返程路径生成：平滑正弦绕桩（经配置锥桶 s_s3_cones_x[] 左右交替 S 弯避障）
 * 起点：(S3_COURSE_LEN_M, lane_y)，方向 -X (180°)，终点：(0, lane_y)
 * ================================================================================== */
static void Subject3_GenerateSlalomPath(void)
{
    const float lane_y  = (float)S3_TURN_DIR * 2.0f * S3_TURN_RADIUS_M;
    const float x_start = S3_COURSE_LEN_M;
    const float x_end   = 0.0f;
    const float sigma   = 1.15f;    // 单个锥桶高斯绕行包络宽度 (m)
    const uint16 n_pts  = 101u;     // 0.25m 步长

    s_s3_count = 0u;
    s_s3_idx   = 0u;

    for (uint16 i = 0u; i < n_pts && i < S3_MAX_PATH_PTS; i++)
    {
        float x = x_start + (x_end - x_start) * ((float)i / (float)(n_pts - 1u));
        float y = lane_y;
        float dy_dx  = 0.0f;
        float d2y_dx2 = 0.0f;

        for (uint8 c = 0u; c < S3_CONE_COUNT; c++)
        {
            float sign = (c % 2u == 0u) ? 1.0f : -1.0f;
            float amp  = sign * S3_CONE_SLALOM_AMP_M;
            float u    = (x - s_s3_cones_x[c]) / sigma;
            float g    = expf(-0.5f * u * u);
            y       += amp * g;
            dy_dx   += amp * g * (-u / sigma);
            d2y_dx2 += amp * g * ((u * u - 1.0f) / (sigma * sigma));
        }

        // 沿 -X 方向行驶：dx/dt = -1, dy/dt = -dy_dx, d2y/dt2 = d2y_dx2
        float xp = -1.0f;
        float yp = -dy_dx;
        float v2 = xp * xp + yp * yp;
        float denom = v2 * sqrtf(v2);
        if (denom < 1e-4f) denom = 1e-4f;

        s_s3_slalom[i].x           = x;
        s_s3_slalom[i].y           = y;
        s_s3_slalom[i].heading_deg = normalize_angle(atan2f(yp, xp) * SUBJ_RAD2DEG);
        s_s3_slalom[i].kappa       = (xp * d2y_dx2) / denom;
        s_s3_slalom[i].v_ref_mps   = S3_V_SLALOM_MPS;
        s_s3_count++;
    }
}

/* ==================================================================================
 * 科目一：15~30m 直线往返竞速
 * ================================================================================== */
static void Subject1_Run(const Map_Pose_t *pose, const IMU_AngleTypeDef *ang)
{
    Stanley_Config_t cfg;
    cfg.k                 = 0.65f;
    cfg.k_s               = 0.50f;
    cfg.k_v               = 1.20f;
    cfg.k_yaw_damp        = 0.05f;
    cfg.corr_limit_deg    = 25.0f;
    cfg.ct_sign            = STANLEY_CT_SIGN;
    cfg.lean_ff_sign       = LEAN_FF_SIGN;
    cfg.lean_ff_limit_deg  = S1_LEAN_LIMIT_DEG;
    cfg.steer_ff_gain      = STEER_FF_GAIN;
    cfg.steer_ff_limit_deg = STEER_FF_LIMIT_DEG;
    cfg.lean_ff_lpf_alpha  = 0.70f;
    cfg.ct_lpf_alpha       = 0.30f;
    cfg.min_speed_mps      = 0.35f;

    Stanley_Output_t st;
    float target_v = S1_V_CRUISE_MPS;

    if (s_phase == PHASE_OUT)
    {
        st = Stanley_TrackLine(pose, 0.0f, 0.0f, 0.0f, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;

        if (pose->x >= S1_OUT_DIST_M - S1_DECEL_LEAD_M)
        {
            target_v = S1_V_TURN_MPS;
        }
        else if (pose->x >= 4.0f)
        {
            target_v = S1_V_SPRINT_MPS;
        }

        if (Subject_CheckYawDivergence(pose, g_yaw_ref)) return;

        if (pose->x >= S1_OUT_DIST_M)
        {
            s_turn_cx            = pose->x;
            s_turn_cy            = pose->y + (float)S1_TURN_DIR * S1_TURN_RADIUS_M;
            s_turn_return_y      = S1_RETURN_TO_ORIGIN_Y ? 0.0f : (s_turn_cy + (float)S1_TURN_DIR * S1_TURN_RADIUS_M);
            s_turn_start_yaw_tot = pose->yaw_total;
            s_phase_ticks        = 0u;
            s_phase              = PHASE_TURN;
            g_subject_phase      = (uint8)s_phase;
        }
    }
    else if (s_phase == PHASE_TURN)
    {
        cfg.k              = 0.55f;
        cfg.k_yaw_damp     = 0.02f;
        cfg.corr_limit_deg = 28.0f;
        st = Stanley_TrackArc(pose, s_turn_cx, s_turn_cy, S1_TURN_RADIUS_M, S1_TURN_DIR, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;
        target_v    = S1_V_TURN_MPS;

        float turned = fabsf(pose->yaw_total - s_turn_start_yaw_tot);
        float err180 = fabsf(normalize_angle(pose->yaw - 180.0f));
        if ((turned >= 155.0f && err180 <= 25.0f) || s_phase_ticks >= S1_TURN_TIMEOUT_TICKS)
        {
            s_phase_ticks   = 0u;
            s_phase         = PHASE_BACK;
            g_subject_phase = (uint8)s_phase;
        }
    }
    else if (s_phase == PHASE_BACK)
    {
        st = Stanley_TrackLine(pose, s_turn_cx, s_turn_return_y, 180.0f, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;

        if (pose->x <= S1_RETURN_FINISH_X_M + S1_DECEL_LEAD_M)
        {
            target_v = S1_V_CRUISE_MPS * 0.7f;
        }
        else
        {
            target_v = S1_V_SPRINT_MPS;
        }

        if (Subject_CheckYawDivergence(pose, g_yaw_ref)) return;

        if (pose->x <= S1_RETURN_FINISH_X_M || pose->dist >= S1_MAX_TOTAL_DIST_M)
        {
            Subject_EnterBraking();
            return;
        }
    }

    s_speed_ref_mps = Speed_Ref_Slew(s_speed_ref_mps, target_v, S1_MAX_ACCEL_MPS2 * SUBJECT_DT_S);
    speed_ref       = (int16)(s_speed_ref_mps * MAP_MPS_TO_SPEED_REF);
    Subject_ApplySpeedGainSchedule(pose->speed, SUBJECT_MODE_1);
}

/* ==================================================================================
 * 科目二：八字慢速（增广 Stanley + 单调滑窗 + 稳态曲率倾角前馈与 M 点低通）
 * ================================================================================== */
static void Subject2_Run(const Map_Pose_t *pose, const IMU_AngleTypeDef *ang)
{
    Stanley_Config_t cfg;
    cfg.k                 = S2_STANLEY_K;
    cfg.k_s               = S2_STANLEY_KS;
    cfg.k_v               = S2_STANLEY_KV;
    cfg.k_yaw_damp        = 0.02f;
    cfg.corr_limit_deg    = S2_CORR_LIMIT_DEG;
    cfg.ct_sign            = STANLEY_CT_SIGN;
    cfg.lean_ff_sign       = LEAN_FF_SIGN;
    cfg.lean_ff_limit_deg  = S2_LEAN_FF_LIMIT_DEG;
    cfg.steer_ff_gain      = STEER_FF_GAIN;
    cfg.steer_ff_limit_deg = STEER_FF_LIMIT_DEG;
    cfg.lean_ff_lpf_alpha  = S2_LEAN_FF_LPF_ALPHA;
    cfg.ct_lpf_alpha       = 0.45f;
    cfg.min_speed_mps      = 0.30f;

    Stanley_Output_t st = Stanley_TrackPath(pose, s_s2_path, s_s2_count, &s_s2_idx,
                                            S2_SEARCH_WINDOW, ang->yaw_rate, &cfg);
    g_yaw_ref   = st.yaw_ref;
    g_lean_ff   = st.lean_ff;
    g_steer_ff  = st.steer_ff;
    g_cross_err = st.cross_err;

    float target_v = s_s2_path[st.closest_idx].v_ref_mps;
    s_speed_ref_mps = Speed_Ref_Slew(s_speed_ref_mps, target_v, S2_MAX_ACCEL_MPS2 * SUBJECT_DT_S);
    speed_ref       = (int16)(s_speed_ref_mps * MAP_MPS_TO_SPEED_REF);
    Subject_ApplySpeedGainSchedule(pose->speed, SUBJECT_MODE_2);

    if (st.path_finished || pose->dist >= 16.0f)
    {
        Subject_EnterBraking();
    }
}

/* ==================================================================================
 * 科目三：颠簸路段往返（坡道滞回 + 草地抗扰降权 + 掉头 + 锥桶绕桩）
 * ================================================================================== */
static void Subject3_UpdateRampHysteresis(float balance_roll)
{
    switch (s_ramp_state)
    {
        case RAMP_FLAT:
            if (balance_roll >= S3_RAMP_UP_ENTER_DEG)
            {
                if (++s_ramp_cnt >= S3_RAMP_ENTER_TICKS)
                {
                    s_ramp_state = RAMP_UP;
                    s_ramp_cnt   = 0u;
                }
            }
            else if (balance_roll <= S3_RAMP_DOWN_ENTER_DEG)
            {
                if (++s_ramp_cnt >= S3_RAMP_ENTER_TICKS)
                {
                    s_ramp_state = RAMP_DOWN;
                    s_ramp_cnt   = 0u;
                }
            }
            else
            {
                s_ramp_cnt = 0u;
            }
            break;

        case RAMP_UP:
        case RAMP_DOWN:
            if (fabsf(balance_roll) <= S3_RAMP_EXIT_ABS_DEG)
            {
                if (++s_ramp_cnt >= S3_RAMP_EXIT_TICKS)
                {
                    s_ramp_state = RAMP_FLAT;
                    s_ramp_cnt   = 0u;
                }
            }
            else
            {
                s_ramp_cnt = 0u;
            }
            break;
    }
}

static void Subject3_Run(const Map_Pose_t *pose, const IMU_AngleTypeDef *ang)
{
    Subject3_UpdateRampHysteresis(ang->balance_roll);

    uint8 in_ramp_zone  = (pose->x >= S3_RAMP_START_M  && pose->x <= S3_RAMP_END_M)  ? 1u : 0u;
    uint8 in_grass_zone = (pose->x >= S3_GRASS_START_M && pose->x <= S3_GRASS_END_M) ? 1u : 0u;
    uint8 bumpy         = (fabsf(ang->acc_norm - 1.0f) > S3_BUMP_ACC_TOL_G) ? 1u : 0u;

    // 颠簸/草地原则：信航向、少信横偏（降低 K、增大横向低通）
    uint8 anti_disturb = (in_ramp_zone || in_grass_zone || bumpy || s_ramp_state != RAMP_FLAT) ? 1u : 0u;

    Stanley_Config_t cfg;
    cfg.k                 = anti_disturb ? 0.22f : 0.55f;
    cfg.k_s               = 0.55f;
    cfg.k_v               = 0.80f;
    cfg.k_yaw_damp        = 0.03f;
    cfg.corr_limit_deg    = anti_disturb ? 14.0f : 24.0f;
    cfg.ct_sign            = STANLEY_CT_SIGN;
    cfg.lean_ff_sign       = LEAN_FF_SIGN;
    cfg.lean_ff_limit_deg  = S3_LEAN_LIMIT_DEG;
    cfg.steer_ff_gain      = STEER_FF_GAIN;
    cfg.steer_ff_limit_deg = STEER_FF_LIMIT_DEG;
    cfg.lean_ff_lpf_alpha  = 0.82f;
    cfg.ct_lpf_alpha       = anti_disturb ? 0.72f : 0.35f;
    cfg.min_speed_mps      = 0.35f;

    float target_v = S3_V_FLAT_MPS;
    Stanley_Output_t st;

    if (s_phase == PHASE_OUT)
    {
        st = Stanley_TrackLine(pose, 0.0f, 0.0f, 0.0f, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;

        if (s_ramp_state == RAMP_UP)
        {
            target_v = S3_V_RAMP_UP_MPS;
            Speed_PID.output_limit = 7500.0f;
        }
        else if (s_ramp_state == RAMP_DOWN)
        {
            target_v = S3_V_RAMP_DOWN_MPS;
            Speed_PID.output_limit = 6000.0f;
        }
        else if (in_grass_zone)
        {
            target_v = S3_V_GRASS_MPS;
            Speed_PID.output_limit = 7000.0f;
        }
        else
        {
            target_v = S3_V_FLAT_MPS;
            Speed_PID.output_limit = 6000.0f;
        }

        if (Subject_CheckYawDivergence(pose, g_yaw_ref)) return;

        if (pose->x >= S3_COURSE_LEN_M)
        {
            s_turn_cx            = pose->x;
            s_turn_cy            = pose->y + (float)S3_TURN_DIR * S3_TURN_RADIUS_M;
            s_turn_start_yaw_tot = pose->yaw_total;
            s_phase_ticks        = 0u;
            s_phase              = PHASE_TURN;
            g_subject_phase      = (uint8)s_phase;
        }
    }
    else if (s_phase == PHASE_TURN)
    {
        cfg.k              = 0.45f;
        cfg.corr_limit_deg = 25.0f;
        st = Stanley_TrackArc(pose, s_turn_cx, s_turn_cy, S3_TURN_RADIUS_M, S3_TURN_DIR, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;
        target_v    = S3_V_TURN_MPS;

        float turned = fabsf(pose->yaw_total - s_turn_start_yaw_tot);
        float err180 = fabsf(normalize_angle(pose->yaw - 180.0f));
        if ((turned >= 155.0f && err180 <= 25.0f) || s_phase_ticks >= S1_TURN_TIMEOUT_TICKS)
        {
            s_s3_idx        = 0u;
            s_phase_ticks   = 0u;
            s_phase         = PHASE_BACK;
            g_subject_phase = (uint8)s_phase;
        }
    }
    else if (s_phase == PHASE_BACK)
    {
        cfg.k              = anti_disturb ? 0.30f : 0.50f;
        cfg.corr_limit_deg = 24.0f;
        st = Stanley_TrackPath(pose, s_s3_slalom, s_s3_count, &s_s3_idx, 10u, ang->yaw_rate, &cfg);
        g_yaw_ref   = st.yaw_ref;
        g_lean_ff   = st.lean_ff;
        g_steer_ff  = st.steer_ff;
        g_cross_err = st.cross_err;
        target_v    = S3_V_SLALOM_MPS;

        if (st.path_finished || pose->x <= 0.5f || pose->dist >= S3_MAX_TOTAL_DIST_M)
        {
            Subject_EnterBraking();
            return;
        }
    }

    s_speed_ref_mps = Speed_Ref_Slew(s_speed_ref_mps, target_v, S3_MAX_ACCEL_MPS2 * SUBJECT_DT_S);
    speed_ref       = (int16)(s_speed_ref_mps * MAP_MPS_TO_SPEED_REF);
    Subject_ApplySpeedGainSchedule(pose->speed, SUBJECT_MODE_3);
}

/* ==================================================================================
 * 科目初始化 / 复位 / 切换 / 统一调度入口
 * ================================================================================== */
void Subject_ResetRun(void)
{
    s_phase              = PHASE_OUT;
    g_subject_phase      = (uint8)s_phase;
    g_subject_elapsed_ms = 0u;
    g_fault_flag         = 0u;
    g_lean_ff            = 0.0f;
    g_steer_ff           = 0.0f;
    g_cross_err          = 0.0f;
    g_yaw_ref            = 0.0f;
    s_speed_ref_mps      = 0.0f;
    s_speed_inited       = 0u;
    speed_ref            = 0;
    s_phase_ticks        = 0u;
    s_yaw_fault_ticks    = 0u;
    s_s2_idx             = 0u;
    s_s3_idx             = 0u;
    s_ramp_state         = RAMP_FLAT;
    s_ramp_cnt           = 0u;
    Stanley_ResetFilter();
    Steering_Reset();
}

void Subject_Init(Subject_Mode_t mode)
{
    g_current_subject = (uint8)mode;
    Balance_PID_Init();

    switch (mode)
    {
        case SUBJECT_MODE_1:
            LingDian                  = 5.0f;
            Steer_Step                = 2.5f;
            Gyro_PID.kp               = 0.08f;
            Gyro_PID.kd               = 0.60f;
            Gyro_PID.output_limit     = 30.0f;
            Angle_PID.kp              = 10.5f;
            Angle_PID.kd              = 12.5f;
            Angle_PID.output_limit    = 3000.0f;
            Steering_PID.kp           = 0.60f;
            Steering_PID.output_limit = S1_LEAN_LIMIT_DEG;
            Speed_PID.kp              = 5.5f;
            Speed_PID.ki              = 1.4f;
            Speed_PID.kd              = 5.0f;
            Speed_PID.output_limit    = 6500.0f;
            Map_GpsSetMode(1u, 1u);   // 仅在 ENABLE_GPS_FUSION=1 时生效
            break;

        case SUBJECT_MODE_2:
            LingDian                  = 4.5f;
            Steer_Step                = 2.0f;
            Gyro_PID.kp               = 0.12f;
            Gyro_PID.kd               = 0.60f;
            Gyro_PID.output_limit     = 35.0f;
            Angle_PID.kp              = 12.0f;
            Angle_PID.kd              = 14.0f;
            Angle_PID.output_limit    = 2000.0f;
            Steering_PID.kp           = 0.58f;
            Steering_PID.output_limit = S2_LEAN_LIMIT_DEG;
            Speed_PID.kp              = 4.5f;
            Speed_PID.ki              = 1.2f;
            Speed_PID.kd              = 4.0f;
            Speed_PID.output_limit    = 5000.0f;
            Map_GpsSetMode(0u, 0u);   // 科目二 R=2m 尺度严禁使用非 RTK GPS
            Subject2_GenerateFigure8();
            break;

        case SUBJECT_MODE_3:
            LingDian                  = 3.55f;
            Steer_Step                = 2.2f;
            Gyro_PID.kp               = 0.12f;
            Gyro_PID.kd               = 0.65f;
            Gyro_PID.output_limit     = 35.0f;
            Angle_PID.kp              = 14.5f;
            Angle_PID.kd              = 12.0f;
            Angle_PID.output_limit    = 1500.0f;
            Steering_PID.kp           = 0.55f;
            Steering_PID.output_limit = S3_LEAN_LIMIT_DEG;
            Speed_PID.kp              = 6.5f;
            Speed_PID.ki              = 1.85f;
            Speed_PID.kd              = 5.5f;
            Speed_PID.integral_limit  = 8500.0f;
            Speed_PID.output_limit    = 6000.0f;
            Map_GpsSetMode(1u, 1u);   // 仅在 ENABLE_GPS_FUSION=1 时生效
            Subject3_GenerateSlalomPath();
            break;

        default:
            break;
    }

    s_phase          = PHASE_IDLE;
    g_subject_phase  = (uint8)s_phase;
    s_speed_ref_mps  = 0.0f;
    s_speed_inited   = 0u;
    speed_ref        = 0;
    g_lean_ff        = 0.0f;
    g_steer_ff       = 0.0f;
    g_cross_err      = 0.0f;
    g_yaw_ref        = 0.0f;
    s_yaw_fault_ticks = 0u;
    s_ramp_state     = RAMP_FLAT;
    s_ramp_cnt       = 0u;
    Stanley_ResetFilter();
    Steering_Reset();
}

void Subject_Switch(Subject_Mode_t mode)
{
    PID_Clear_All();
    g_distance_measure = 0;
    Distance_cm        = 0.0f;
    Map_ResetOrigin();
    Subject_Init(mode);
}

void Subject_Process(void)
{
    Map_Pose_t pose = Map_GetPose();
    IMU_AngleTypeDef ang = imu_get_angle();

    if (s_phase == PHASE_IDLE)
    {
        s_phase         = PHASE_OUT;
        g_subject_phase = (uint8)s_phase;
        s_phase_ticks   = 0u;
    }

    if (s_phase == PHASE_OUT || s_phase == PHASE_TURN || s_phase == PHASE_BACK)
    {
        if (g_motor_enable || fabsf(pose.speed) > 0.10f)
        {
            s_phase_ticks++;
            g_subject_elapsed_ms += 10u;
        }
    }

    if (s_phase == PHASE_BRAKING)
    {
        Subject_UpdateBraking(&pose);
        return;
    }
    if (s_phase == PHASE_DONE || s_phase == PHASE_FAULT)
    {
        speed_ref  = 0;
        g_lean_ff  = 0.0f;
        g_steer_ff = 0.0f;
        return;
    }

    // 无扰起步：首拍按当前推车速度（不低于 LAUNCH_MIN_SPEED_MPS）初始化速度参考，防起步急刹倒车
    if (!s_speed_inited)
    {
        float v0 = fabsf(pose.speed);
        s_speed_ref_mps = (v0 > LAUNCH_MIN_SPEED_MPS) ? v0 : LAUNCH_MIN_SPEED_MPS;
        s_speed_inited  = 1u;
    }

    switch ((Subject_Mode_t)g_current_subject)
    {
        case SUBJECT_MODE_1:
            Subject1_Run(&pose, &ang);
            break;
        case SUBJECT_MODE_2:
            Subject2_Run(&pose, &ang);
            break;
        case SUBJECT_MODE_3:
            Subject3_Run(&pose, &ang);
            break;
        default:
            Subject1_Run(&pose, &ang);
            break;
    }
}
