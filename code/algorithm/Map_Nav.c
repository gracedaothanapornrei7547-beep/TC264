/*
 * code/algorithm/Map_Nav.c
 *
 *  【核心算法层】1ms 2D 航位推算、坡度水平投影与可选非 RTK GPS 组合导航
 */

#include "Map_Nav.h"
#include "Control.h"
#include <math.h>

#define MAP_DEG2RAD     (0.01745329f)

/* ================== 航位推算内部状态 ================== */
static Map_Pose_t      s_pose;
static float           s_yaw0_deg      = 0.0f;
static float           s_prev_yaw_rel  = 0.0f;
static float           s_speed_mps     = 0.0f;
static volatile uint8  s_reset_pending = 0u;
static uint8           s_inited        = 0u;

/* ================== GPS 融合内部状态 ================== */
static Map_GpsStatus_t s_gps_status;
static volatile uint8  s_gps_allow_yaw_fuse = 0u;
static volatile uint8  s_gps_allow_pos_fuse = 0u;
static volatile float  s_gps_yaw_offset_deg = 0.0f;
static volatile float  s_gps_corr_dx        = 0.0f;
static volatile float  s_gps_corr_dy        = 0.0f;
static volatile uint8  s_gps_corr_pending   = 0u;

#if ENABLE_GPS_FUSION
typedef struct
{
    float x;
    float p;
    float q;
} map_kf1_t;

static map_kf1_t s_kf_yaw_off;
static map_kf1_t s_kf_pos_x;
static map_kf1_t s_kf_pos_y;

static uint8 s_gps_origin_valid = 0u;
static int32 s_orig_lat_csec    = 0;
static int32 s_orig_lon_csec    = 0;
static float s_orig_cos_lat     = 1.0f;
static uint8 s_gps_dir0_valid   = 0u;
static float s_gps_dir0_deg     = 0.0f;

static int32 gps_to_csec(uint16 deg, uint16 cent, uint16 sec_x100, int8 hemi, int8 neg_char)
{
    int32 total = (int32)deg * 360000 + (int32)cent * 6000 + (int32)sec_x100;
    return (hemi == neg_char) ? -total : total;
}

static void map_kf1_predict(map_kf1_t *kf, float dt)
{
    kf->p += kf->q * dt;
}

static float map_kf1_correct(map_kf1_t *kf, float z, float r)
{
    float k = kf->p / (kf->p + r);
    kf->x += k * (z - kf->x);
    kf->p  = (1.0f - k) * kf->p;
    return k;
}

static void map_gps_reset_state(void)
{
    s_gps_status.fix_valid      = 0u;
    s_gps_status.sat_used       = 0u;
    s_gps_status.yaw_aligned    = 0u;
    s_gps_status.yaw_offset_deg = 0.0f;
    s_gps_status.pos_err_m      = 0.0f;
    s_gps_status.update_cnt     = 0u;

    s_gps_yaw_offset_deg = 0.0f;
    s_gps_corr_dx        = 0.0f;
    s_gps_corr_dy        = 0.0f;
    s_gps_corr_pending   = 0u;

    s_kf_yaw_off.x = 0.0f;  s_kf_yaw_off.p = 25.0f; s_kf_yaw_off.q = 0.05f;
    s_kf_pos_x.x   = 0.0f;  s_kf_pos_x.p   = 1.0f;  s_kf_pos_x.q   = 0.25f;
    s_kf_pos_y.x   = 0.0f;  s_kf_pos_y.p   = 1.0f;  s_kf_pos_y.q   = 0.25f;

    s_gps_origin_valid = 0u;
    s_gps_dir0_valid   = 0u;
    s_gps_dir0_deg     = 0.0f;
}
#endif

static void map_clear_pose(void)
{
    s_pose.x         = 0.0f;
    s_pose.y         = 0.0f;
    s_pose.yaw       = 0.0f;
    s_pose.yaw_total = 0.0f;
    s_pose.dist      = 0.0f;
    s_pose.speed     = 0.0f;
    s_pose.x_front   = MAP_WHEELBASE_L;
    s_pose.y_front   = 0.0f;
    s_prev_yaw_rel   = 0.0f;
    s_speed_mps      = 0.0f;
}

void Map_Init(void)
{
    map_clear_pose();
    s_yaw0_deg           = 0.0f;
    s_reset_pending      = 0u;
    s_gps_allow_yaw_fuse = 0u;
    s_gps_allow_pos_fuse = 0u;
    s_gps_yaw_offset_deg = 0.0f;
    s_gps_corr_dx        = 0.0f;
    s_gps_corr_dy        = 0.0f;
    s_gps_corr_pending   = 0u;

    s_gps_status.fix_valid      = 0u;
    s_gps_status.sat_used       = 0u;
    s_gps_status.yaw_aligned    = 0u;
    s_gps_status.yaw_offset_deg = 0.0f;
    s_gps_status.pos_err_m      = 0.0f;
    s_gps_status.update_cnt     = 0u;

#if ENABLE_GPS_FUSION
    map_gps_reset_state();
#endif
    s_inited = 1u;
}

/* 置位原子原点复位请求；实际清零在 1ms Map_SampleFast 中完成 */
void Map_ResetOrigin(void)
{
    s_reset_pending = 1u;
}

/* ==================================================================================
 * 1ms 高频航位推算（由 CPU0 CCU60_CH0 调用）
 * 参数：yaw_deg       当前 IMU 航向 (deg)
 *       fwd_speed_raw 前进为正的原始速度（传入 -g_speed_measure）
 *       slope_deg     纵向坡度角 (deg，balance_roll)
 * ================================================================================== */
void Map_SampleFast(float yaw_deg, float fwd_speed_raw, float slope_deg)
{
    if (!s_inited) return;

    if (s_reset_pending)
    {
        s_yaw0_deg = yaw_deg;
        map_clear_pose();
#if ENABLE_GPS_FUSION
        map_gps_reset_state();
#endif
        s_reset_pending = 0u;
        return;
    }

    // 应用来自 10ms GPS 融合的原子位置拉回量
    if (s_gps_corr_pending)
    {
        s_pose.x += s_gps_corr_dx;
        s_pose.y += s_gps_corr_dy;
        s_gps_corr_dx = 0.0f;
        s_gps_corr_dy = 0.0f;
        s_gps_corr_pending = 0u;
    }

    s_speed_mps = fwd_speed_raw * MAP_SPEED_TO_MPS;
    s_pose.speed = s_speed_mps;
    float ds = s_speed_mps * MAP_DT_FAST;

    // 坡道水平投影：大于阈值时将斜坡位移投影至水平面
    float slope_abs = fabsf(slope_deg);
    float ds_horiz = ds;
    if (slope_abs > MAP_SLOPE_PROJ_MIN_DEG)
    {
        if (slope_abs > 60.0f) slope_abs = 60.0f;
        ds_horiz = ds * cosf(slope_abs * MAP_DEG2RAD);
    }

    float yaw_off = s_gps_allow_yaw_fuse ? s_gps_yaw_offset_deg : 0.0f;
    float yaw_rel = normalize_angle(yaw_deg - s_yaw0_deg + yaw_off);
    float yaw_rad = yaw_rel * MAP_DEG2RAD;
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);

    s_pose.x    += ds_horiz * c;
    s_pose.y    += ds_horiz * s;
    s_pose.dist += ds;
    s_pose.yaw   = yaw_rel;

    s_pose.yaw_total += normalize_angle(yaw_rel - s_prev_yaw_rel);
    s_prev_yaw_rel    = yaw_rel;

    // 前轴投影（经典 Stanley 参考点）
    s_pose.x_front = s_pose.x + MAP_WHEELBASE_L * c;
    s_pose.y_front = s_pose.y + MAP_WHEELBASE_L * s;
}

void Map_Update(void)
{
    /* s_pose 现由 1ms Map_SampleFast 单写者独占维护，本接口保留以兼容既有调用 */
    (void)s_inited;
}

Map_Pose_t Map_GetPose(void)
{
    uint32 irq_state = interrupt_global_disable();
    Map_Pose_t snap = s_pose;
    interrupt_global_enable(irq_state);
    return snap;
}

/* ================== 可选非 RTK GPS (TAU1201) 组合导航 ================== */
void Map_GpsInit(void)
{
#if ENABLE_GPS_FUSION
    map_gps_reset_state();
    gnss_init(TAU1201);
#endif
}

void Map_GpsSetMode(uint8 allow_yaw_fuse, uint8 allow_pos_fuse)
{
    s_gps_allow_yaw_fuse = allow_yaw_fuse ? 1u : 0u;
    s_gps_allow_pos_fuse = allow_pos_fuse ? 1u : 0u;
    if (!s_gps_allow_yaw_fuse)
    {
        s_gps_yaw_offset_deg = 0.0f;
    }
}

void Map_GpsTick10ms(void)
{
#if ENABLE_GPS_FUSION
    if (!s_inited || !gnss_flag) return;
    gnss_flag = 0u;

    if (gnss_data_parse() != 0u) return;

    s_gps_status.fix_valid = gnss.state ? 1u : 0u;
    s_gps_status.sat_used  = gnss.satellite_used;
    if (!gnss.state) return;

    float v_gps_mps = gnss.speed * (1.0f / 3.6f);
    int32 lat_csec  = gps_to_csec(gnss.latitude_degree,  gnss.latitude_cent,  gnss.latitude_second,  gnss.ns, 'S');
    int32 lon_csec  = gps_to_csec(gnss.longitude_degree, gnss.longitude_cent, gnss.longitude_second, gnss.ew, 'W');

    // 首次有效定位记录局部切平面原点（纯 int32 差分 + float 转换，避免 double 软浮点开销）
    if (!s_gps_origin_valid)
    {
        float orig_lat_deg = (float)lat_csec * (1.0f / 360000.0f);
        s_orig_lat_csec    = lat_csec;
        s_orig_lon_csec    = lon_csec;
        s_orig_cos_lat     = cosf(orig_lat_deg * MAP_DEG2RAD);
        s_gps_origin_valid = 1u;
        s_kf_pos_x.x       = s_pose.x;
        s_kf_pos_y.x       = s_pose.y;
        return;
    }

    // ---- 1. 低权重航向偏置 1D 卡尔曼融合 ----
    if (s_gps_allow_yaw_fuse && gnss.satellite_used >= GPS_MIN_SAT_YAW && v_gps_mps >= GPS_MIN_SPEED_YAW_MPS)
    {
        if (!s_gps_dir0_valid)
        {
            s_gps_dir0_deg   = gnss.direction;
            s_gps_dir0_valid = 1u;
            // 首次对齐 IMU 航向与 GPS 地面航迹方向
            s_kf_yaw_off.x   = 0.0f;
            s_kf_yaw_off.p   = 10.0f;
            s_gps_status.yaw_aligned = 1u;
        }
        else
        {
            // GPS 地面航向通常为顺时针北偏东，取负号对齐左转正约定（若实测符号相反请取正）
            float gps_rel_yaw = normalize_angle(-(gnss.direction - s_gps_dir0_deg));
            float imu_rel_yaw = normalize_angle(s_pose.yaw - s_gps_yaw_offset_deg);
            float obs_off     = normalize_angle(gps_rel_yaw - imu_rel_yaw);
            float innov       = normalize_angle(obs_off - s_kf_yaw_off.x);
            float innov_abs   = fabsf(innov);

            if (innov_abs <= GPS_YAW_GATE_DEG)
            {
                float r = 18.0f;
                if (v_gps_mps < 2.0f)         r *= 2.0f;
                if (gnss.satellite_used < 8u) r *= 1.8f;
                if (innov_abs > 15.0f)        r *= 2.5f;

                map_kf1_predict(&s_kf_yaw_off, 0.1f);
                map_kf1_correct(&s_kf_yaw_off, s_kf_yaw_off.x + innov, r);
                s_kf_yaw_off.x              = normalize_angle(s_kf_yaw_off.x);
                s_gps_yaw_offset_deg        = s_kf_yaw_off.x;
                s_gps_status.yaw_offset_deg = s_kf_yaw_off.x;
                s_gps_status.update_cnt++;
            }
        }
    }

    // ---- 2. 门控低权重位置拉回（仅科目一/科目三允许，科目二强制关闭） ----
    if (s_gps_allow_pos_fuse && s_gps_dir0_valid && gnss.satellite_used >= GPS_MIN_SAT_YAW)
    {
        float north_m = ((float)(lat_csec - s_orig_lat_csec) * (1.0f / 360000.0f)) * GPS_EARTH_M_PER_DEG;
        float east_m  = ((float)(lon_csec - s_orig_lon_csec) * (1.0f / 360000.0f)) * GPS_EARTH_M_PER_DEG * s_orig_cos_lat;

        // 从东/北坐标系旋转到以出发方向为 +X 的局部 map 坐标系
        float dir0_rad = s_gps_dir0_deg * MAP_DEG2RAD;
        float sd = sinf(dir0_rad);
        float cd = cosf(dir0_rad);
        float map_x =  east_m * sd + north_m * cd;
        float map_y = -east_m * cd + north_m * sd;

        // 延迟外推补偿
        float yaw_rad = s_pose.yaw * MAP_DEG2RAD;
        map_x += v_gps_mps * GPS_LATENCY_S * cosf(yaw_rad);
        map_y += v_gps_mps * GPS_LATENCY_S * sinf(yaw_rad);

        float dx = map_x - s_pose.x;
        float dy = map_y - s_pose.y;
        float err = sqrtf(dx * dx + dy * dy);
        s_gps_status.pos_err_m = err;

        if (err <= GPS_POS_GATE_M && !s_gps_corr_pending)
        {
            float r = (gnss.satellite_used >= 10u) ? 9.0f : 16.0f;
            s_kf_pos_x.x = s_pose.x;
            s_kf_pos_y.x = s_pose.y;
            map_kf1_predict(&s_kf_pos_x, 0.1f);
            map_kf1_predict(&s_kf_pos_y, 0.1f);
            float kx = map_kf1_correct(&s_kf_pos_x, map_x, r);
            float ky = map_kf1_correct(&s_kf_pos_y, map_y, r);
            (void)kx;
            (void)ky;
            // 低权重增量拉回，交由 1ms Map_SampleFast 原子应用
            s_gps_corr_dx      = (s_kf_pos_x.x - s_pose.x) * 0.25f;
            s_gps_corr_dy      = (s_kf_pos_y.x - s_pose.y) * 0.25f;
            s_gps_corr_pending = 1u;
        }
    }
#endif
}

Map_GpsStatus_t Map_GpsGetStatus(void)
{
    return s_gps_status;
}
