#include "Subject_Tasks.h"
#include "Shared_Data.h"
#include "Control.h"
#include "IMU.h"
#include "Servo.h"
#include <math.h>

/* ==================================================================================
 * 科目一：高速直线竞速与定距巡航 (极速目标 2.5m/s)
 * 策略：启动平稳加速 -> 中段极速冲刺 (降低增益防自激) -> 尾段快速制动 (加大增益防前倾) -> 停车
 * ================================================================================== */
void Subject1_Straight_Run(void)
{
    g_yaw_ref  = 0.0f;          // 锁定正前方向
    Steer_Step = 2.5f;

    if(Distance_cm <= 800.0f)   // 0 ~ 8 米：中速巡航起步
    {
        speed_ref = -800;
        Gyro_PID.kp     = 0.07f;
        Angle_PID.kp    = 8.0f;
        Steering_PID.kp = 0.6f;
        LingDian        = 5.0f;
    }
    else if(Distance_cm > 800.0f && Distance_cm <= 1200.0f) // 8 ~ 12 米：高速冲刺段 (达 2.5m/s 以上)
    {
        speed_ref = -1000;
        Gyro_PID.kp     = 0.048f; // 高速离心力增大，降低内环增益以防高频抖动
        Angle_PID.kp    = 9.0f;
        Steering_PID.kp = 0.85f;
        LingDian        = 5.0f;
    }
    else if(Distance_cm > 1200.0f && Distance_cm <= 1600.0f) // 12 ~ 16 米：减速缓冲段
    {
        speed_ref = -500;
        Gyro_PID.kp     = 0.14f;  // 低速减速时加大内环刚度，防止车身失速倒伏
        Angle_PID.kp    = 16.0f;
        Steering_PID.kp = 0.6f;
        LingDian        = 5.0f;
    }
    else // 超过 16 米：终点精准停车
    {
        speed_ref = 0;
    }
}

/* ==================================================================================
 * 科目二：复杂多折线 / 八字连续大转弯轨迹跟踪 (30秒限时多路标打点)
 * 策略：低速巡航 (确保大转角倒立摆平衡可行度) -> 基于里程累加精准切换预定航向序列
 * ================================================================================== */
void Subject2_Track_Run(void)
{
    speed_ref  = -450;          // 维持稳定低速巡航
    Steer_Step = 2.0f;          // 限制转向步进速度
    LingDian   = 4.5f;

    // 连续航向折线打点轨迹规划 (全长约 17 米)
    if(Distance_cm <= 80.0f)
    {
        g_yaw_ref = 0.0f;
    }
    else if(Distance_cm > 80.0f && Distance_cm <= 200.0f)
    {
        g_yaw_ref = 80.0f;      // 第一次向右大变轨 80°
    }
    else if(Distance_cm > 200.0f && Distance_cm <= 300.0f)
    {
        g_yaw_ref = 50.0f;
    }
    else if(Distance_cm > 300.0f && Distance_cm <= 630.0f)
    {
        g_yaw_ref = -88.0f;     // 反向大折角左拐 -88°
    }
    else if(Distance_cm > 630.0f && Distance_cm <= 820.0f)
    {
        g_yaw_ref = 30.0f;
    }
    else if(Distance_cm > 820.0f && Distance_cm <= 1000.0f)
    {
        g_yaw_ref = 100.0f;
    }
    else if(Distance_cm > 1000.0f && Distance_cm <= 1100.0f)
    {
        g_yaw_ref = 150.0f;     // 极限大角度回旋
    }
    else if(Distance_cm > 1100.0f && Distance_cm <= 1400.0f)
    {
        g_yaw_ref = -100.0f;
    }
    else if(Distance_cm > 1400.0f && Distance_cm <= 1690.0f)
    {
        g_yaw_ref = 105.0f;
    }
    else if(Distance_cm > 1690.0f && Distance_cm <= 1700.0f)
    {
        g_yaw_ref = -150.0f;
    }
    else // 完成全套轨迹航线，刹车制动
    {
        speed_ref = 0;
    }
}

/* ==================================================================================
 * 科目三：坡道 / 单边桥 / 颠簸地形越野与姿态自适应补偿
 * 策略：实时读取水平归一化纵向俯仰角 (balance_roll) -> 爬坡主动补油门 -> 越野定距停车
 * ================================================================================== */
void Subject3_Ramp_Run(void)
{
    IMU_AngleTypeDef cur_angle = imu_get_angle();

    // 坡度/上桥识别与动力补偿
    if(cur_angle.balance_roll >= 8.0f)  // 检测到车身上仰爬坡 (俯仰角 >= 8°)
    {
        speed_ref = -560;               // 自动追加油门动力，防止冲坡失速倒车
    }
    else
    {
        speed_ref = -500;               // 平地基准巡航动力
    }

    // 跨越障碍后定距停车 (8.5 米赛段终点)
    if(Distance_cm >= 850.0f)
    {
        speed_ref = 0;
    }
}

/* ==================================================================================
 * 科目初始化：根据所选科目预设特定 PID 参数与控制环境
 * ================================================================================== */
void Subject_Init(Subject_Mode_t mode)
{
    g_current_subject = (uint8)mode;
    Balance_PID_Init();                 // 重载基础 PID 配置结构体

    switch(mode)
    {
        case SUBJECT_MODE_1:
            LingDian                = 5.0f;
            Steer_Step              = 2.5f;

            Gyro_PID.kp             = 0.08f;
            Gyro_PID.kd             = 0.6f;
            Gyro_PID.output_limit   = 30.0f;

            Angle_PID.kp            = 10.5f;
            Angle_PID.kd            = 12.5f;
            Angle_PID.output_limit  = 3000.0f;

            Steering_PID.kp         = 0.45f;
            Steering_PID.output_limit = 6.0f;

            Speed_PID.kp            = 5.5f;
            Speed_PID.ki            = 1.4f;
            Speed_PID.kd            = 5.0f;
            Speed_PID.output_limit  = 6500.0f;
            break;

        case SUBJECT_MODE_2:
            LingDian                = 4.5f;
            Steer_Step              = 2.0f;

            Gyro_PID.kp             = 0.12f;
            Gyro_PID.kd             = 0.6f;
            Gyro_PID.output_limit   = 35.0f;

            Angle_PID.kp            = 12.0f;
            Angle_PID.kd            = 14.0f;
            Angle_PID.output_limit  = 2000.0f;

            Steering_PID.kp         = 0.55f;
            Steering_PID.output_limit = 8.0f;

            Speed_PID.kp            = 4.5f;
            Speed_PID.ki            = 1.2f;
            Speed_PID.kd            = 4.0f;
            Speed_PID.output_limit  = 5000.0f;
            break;

        case SUBJECT_MODE_3:
            LingDian                = 3.55f;
            Steer_Step              = 2.5f;

            Gyro_PID.kp             = 0.12f;
            Gyro_PID.kd             = 0.65f;
            Gyro_PID.output_limit   = 35.0f;

            Angle_PID.kp            = 14.50f;
            Angle_PID.kd            = 12.0f;
            Angle_PID.output_limit  = 1000.0f;

            Steering_PID.kp         = 0.55f;
            Steering_PID.output_limit = 8.0f;

            Speed_PID.kp            = 6.5f;
            Speed_PID.ki            = 1.85f;
            Speed_PID.kd            = 5.5f;
            Speed_PID.integral_limit = 8500.0f;
            Speed_PID.output_limit  = 6000.0f;
            break;

        default:
            break;
    }
}

/* ==================================================================================
 * 科目切换：在线切换至新科目并清空历史状态
 * ================================================================================== */
void Subject_Switch(Subject_Mode_t mode)
{
    PID_Clear_All();
    g_distance_measure     = 0;
    g_distance_measure_cnt = 0;
    Distance_cm            = 0.0f;
    g_yaw_ref              = 0.0f;
    Subject_Init(mode);
}

/* ==================================================================================
 * 科目统一执行入口 (在 10ms 中断或主循环中调度)
 * ================================================================================== */
void Subject_Process(void)
{
    switch(g_current_subject)
    {
        case SUBJECT_MODE_1:
            Subject1_Straight_Run();
            break;

        case SUBJECT_MODE_2:
            Subject2_Track_Run();
            break;

        case SUBJECT_MODE_3:
            Subject3_Ramp_Run();
            break;

        default:
            Subject1_Straight_Run();
            break;
    }
}
