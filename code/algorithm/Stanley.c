/*
 * code/algorithm/Stanley.c
 *
 *  【核心算法层】增广 Stanley 横向路径跟踪（直线/圆弧/单调滑窗）与双曲率前馈
 */

#include "Stanley.h"
#include "Control.h"
#include <math.h>

#define STANLEY_GRAVITY_MS2     (9.80665f)
#define STANLEY_DEG2RAD         (0.01745329f)
#define STANLEY_RAD2DEG         (57.2957795f)
#define STANLEY_FINISH_DIST_M   (0.30f)

static float s_lean_ff_filt  = 0.0f;
static float s_steer_ff_filt = 0.0f;
static float s_ct_err_filt   = 0.0f;
static uint8 s_filter_init   = 0u;

static float stanley_clamp(float val, float limit)
{
    if (val > limit)  return limit;
    if (val < -limit) return -limit;
    return val;
}

void Stanley_ResetFilter(void)
{
    s_lean_ff_filt  = 0.0f;
    s_steer_ff_filt = 0.0f;
    s_ct_err_filt   = 0.0f;
    s_filter_init   = 0u;
}

/* ==================================================================================
 * 核心计算：增广 Stanley 航向修正 + 稳态曲率倾角前馈（单精度浮点）
 * 统一符号约定：
 *   e = -(x_f - x_ref) * sin(psi) + (y_f - y_ref) * cos(psi)
 *   corr = ct_sign * atan(K * e_filt / (k_s + k_v * |v|))
 *   yaw_ref = wrap(psi + corr - k_yaw_damp * yaw_rate)
 *   lean_ff_raw = lean_ff_sign * atan(v_eff^2 * kappa / g)
 * ================================================================================== */
static Stanley_Output_t stanley_eval(const Map_Pose_t *pose,
                                     float x_ref,
                                     float y_ref,
                                     float path_heading_deg,
                                     float kappa,
                                     float yaw_rate_dps,
                                     uint16 closest_idx,
                                     uint8 path_finished,
                                     const Stanley_Config_t *cfg)
{
    Stanley_Output_t out;
    float psi_rad = path_heading_deg * STANLEY_DEG2RAD;
    float cross_err = -(pose->x_front - x_ref) * sinf(psi_rad)
                      + (pose->y_front - y_ref) * cosf(psi_rad);

    float ct_alpha = cfg->ct_lpf_alpha;
    if (ct_alpha < 0.0f) ct_alpha = 0.0f;
    if (ct_alpha > 0.99f) ct_alpha = 0.99f;

    float ff_alpha = cfg->lean_ff_lpf_alpha;
    if (ff_alpha < 0.0f) ff_alpha = 0.0f;
    if (ff_alpha > 0.99f) ff_alpha = 0.99f;

    if (!s_filter_init)
    {
        s_ct_err_filt   = cross_err;
        s_lean_ff_filt  = 0.0f;
        s_steer_ff_filt = 0.0f;
        s_filter_init   = 1u;
    }
    else
    {
        s_ct_err_filt = ct_alpha * s_ct_err_filt + (1.0f - ct_alpha) * cross_err;
    }

    float v_abs = fabsf(pose->speed);
    float corr_deg = 0.0f;
    if (v_abs >= cfg->min_speed_mps)
    {
        float denom = cfg->k_s + cfg->k_v * v_abs;
        if (denom < 0.1f) denom = 0.1f;
        corr_deg = cfg->ct_sign * atanf((cfg->k * s_ct_err_filt) / denom) * STANLEY_RAD2DEG;
        corr_deg = stanley_clamp(corr_deg, cfg->corr_limit_deg);
    }

    float yaw_ref = normalize_angle(path_heading_deg + corr_deg - cfg->k_yaw_damp * yaw_rate_dps);

    // 稳态曲率倾角前馈：atan(v^2 * kappa / g)，再经低通平滑八字交叉点倾角反转
    float v_eff = (v_abs >= cfg->min_speed_mps) ? v_abs : cfg->min_speed_mps;
    float lean_ff_raw = cfg->lean_ff_sign * atanf((v_eff * v_eff * kappa) / STANLEY_GRAVITY_MS2) * STANLEY_RAD2DEG;
    lean_ff_raw = stanley_clamp(lean_ff_raw, cfg->lean_ff_limit_deg);
    s_lean_ff_filt = ff_alpha * s_lean_ff_filt + (1.0f - ff_alpha) * lean_ff_raw;

    // 运动学前轮转角前馈：steer_ff_gain * atan(L * kappa)，同步低通消除稳态弯道倾角放大
    float steer_ff_raw = cfg->lean_ff_sign * cfg->steer_ff_gain * atanf(MAP_WHEELBASE_L * kappa) * STANLEY_RAD2DEG;
    steer_ff_raw = stanley_clamp(steer_ff_raw, cfg->steer_ff_limit_deg);
    s_steer_ff_filt = ff_alpha * s_steer_ff_filt + (1.0f - ff_alpha) * steer_ff_raw;

    out.yaw_ref       = yaw_ref;
    out.lean_ff       = s_lean_ff_filt;
    out.steer_ff      = s_steer_ff_filt;
    out.cross_err     = cross_err;
    out.heading_err   = normalize_angle(path_heading_deg - pose->yaw);
    out.kappa         = kappa;
    out.closest_idx   = closest_idx;
    out.path_finished = path_finished;
    return out;
}

/* ==================================================================================
 * 1. 直线跟踪（用于科目一去程/返程、科目三去程）
 * ================================================================================== */
Stanley_Output_t Stanley_TrackLine(const Map_Pose_t *pose,
                                   float x0,
                                   float y0,
                                   float heading_deg,
                                   float yaw_rate_dps,
                                   const Stanley_Config_t *cfg)
{
    return stanley_eval(pose, x0, y0, heading_deg, 0.0f, yaw_rate_dps, 0u, 0u, cfg);
}

/* ==================================================================================
 * 2. 圆弧跟踪（用于科目一/科目三 180° 掉头半圆，ccw=+1 左转 / -1 右转）
 * ================================================================================== */
Stanley_Output_t Stanley_TrackArc(const Map_Pose_t *pose,
                                  float cx,
                                  float cy,
                                  float radius,
                                  int8  ccw,
                                  float yaw_rate_dps,
                                  const Stanley_Config_t *cfg)
{
    float dir = (ccw >= 0) ? 1.0f : -1.0f;
    float r   = (radius > 0.1f) ? radius : 0.1f;

    float dx = pose->x_front - cx;
    float dy = pose->y_front - cy;
    float dist = sqrtf(dx * dx + dy * dy);
    float phi;

    if (dist > 1e-4f)
    {
        phi = atan2f(dy, dx);
    }
    else
    {
        // 退化保护：位于圆心时根据当前航向确定法向
        phi = (pose->yaw - dir * 90.0f) * STANLEY_DEG2RAD;
    }

    float x_ref = cx + r * cosf(phi);
    float y_ref = cy + r * sinf(phi);
    float heading_deg = normalize_angle(phi * STANLEY_RAD2DEG + dir * 90.0f);
    float kappa = dir / r;

    return stanley_eval(pose, x_ref, y_ref, heading_deg, kappa, yaw_rate_dps, 0u, 0u, cfg);
}

/* ==================================================================================
 * 3. 单调滑窗离散路径跟踪（用于科目二八字慢速、科目三锥桶 S 弯绕桩）
 *    关键特性：仅在 [cur_idx, cur_idx + search_window] 内前向搜索，绝不在八字交叉点 M 跳段！
 * ================================================================================== */
Stanley_Output_t Stanley_TrackPath(const Map_Pose_t *pose,
                                   const Stanley_PathPoint_t *pts,
                                   uint16 count,
                                   uint16 *io_cur_idx,
                                   uint16 search_window,
                                   float yaw_rate_dps,
                                   const Stanley_Config_t *cfg)
{
    Stanley_Output_t out;
    if (count < 2u || pts == NULL || io_cur_idx == NULL)
    {
        out.yaw_ref       = pose->yaw;
        out.lean_ff       = 0.0f;
        out.steer_ff      = 0.0f;
        out.cross_err     = 0.0f;
        out.heading_err   = 0.0f;
        out.kappa         = 0.0f;
        out.closest_idx   = 0u;
        out.path_finished = 1u;
        return out;
    }

    uint16 start = *io_cur_idx;
    if (start >= (uint16)(count - 1u))
    {
        start = (uint16)(count - 2u);
    }

    uint16 end = (uint16)(start + search_window);
    if (end >= count)
    {
        end = (uint16)(count - 1u);
    }

    // 单调滑窗寻找前轴最近路径点
    uint16 best = start;
    float  best_d2 = 1e30f;
    for (uint16 i = start; i <= end; i++)
    {
        float dx = pose->x_front - pts[i].x;
        float dy = pose->y_front - pts[i].y;
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2)
        {
            best_d2 = d2;
            best = i;
        }
    }

    // 锁定前进段 [seg_i, seg_i + 1]（只推进不回退）
    uint16 seg_i = best;
    if (seg_i >= (uint16)(count - 1u))
    {
        seg_i = (uint16)(count - 2u);
    }
    if (seg_i > *io_cur_idx)
    {
        *io_cur_idx = seg_i;
    }
    else
    {
        seg_i = *io_cur_idx;
        if (seg_i >= (uint16)(count - 1u))
        {
            seg_i = (uint16)(count - 2u);
        }
    }

    const Stanley_PathPoint_t *p0 = &pts[seg_i];
    const Stanley_PathPoint_t *p1 = &pts[seg_i + 1u];

    float sx = p1->x - p0->x;
    float sy = p1->y - p0->y;
    float seg_len2 = sx * sx + sy * sy;
    float t_raw = 0.0f;
    if (seg_len2 > 1e-8f)
    {
        t_raw = ((pose->x_front - p0->x) * sx + (pose->y_front - p0->y) * sy) / seg_len2;
    }

    float t = t_raw;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    float x_ref = p0->x + t * sx;
    float y_ref = p0->y + t * sy;
    float d_hdg = normalize_angle(p1->heading_deg - p0->heading_deg);
    float heading_deg = normalize_angle(p0->heading_deg + t * d_hdg);
    float kappa = p0->kappa + t * (p1->kappa - p0->kappa);

    // 终点判定：到达末段且投影越过终点，或距离终点小于阈值
    uint8 finished = 0u;
    if (seg_i >= (uint16)(count - 2u))
    {
        float edx = pose->x_front - pts[count - 1u].x;
        float edy = pose->y_front - pts[count - 1u].y;
        float edist = sqrtf(edx * edx + edy * edy);
        if (t_raw >= 0.95f || edist <= STANLEY_FINISH_DIST_M)
        {
            finished = 1u;
        }
    }

    return stanley_eval(pose, x_ref, y_ref, heading_deg, kappa, yaw_rate_dps, seg_i, finished, cfg);
}
