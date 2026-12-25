#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Servo.h"
#include "Subject_Tasks.h"
#include "Control.h"
#include "IMU.h"
#include "Map_Nav.h"
#include "small_driver_uart_control.h"
#include <math.h>

#pragma section all "cpu0_dsram"
// 将本语句与 #pragma section all restore 语句之间的全局变量都放在 CPU0 的 DSPR 中

#define WIFI_SSID_TEST          ""
#define WIFI_PASSWORD_TEST      ""
#define TCP_TARGET_IP           ""
#define TCP_TARGET_PORT         ""
#define WIFI_LOCAL_PORT         ""

static IMU_AngleTypeDef s_angle;
static volatile uint8   s_recal_pending = 0u;
static uint8            s_fall_cnt      = 0u;
static uint8            s_reset_isr_req = 0u;
static uint32           s_last_rx_cnt   = 0u;
static uint8            s_no_rx_ticks   = 0u;

void WIFI_ENABLE_INIT(uint8 enable)
{
    if (enable)
    {
        while (wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
        {
            printf("\r\n connect wifi failed. \r\n");
            system_delay_ms(100);
        }
        if (1 != WIFI_SPI_AUTO_CONNECT)
        {
            while (wifi_spi_socket_connect("TCP", TCP_TARGET_IP, TCP_TARGET_PORT, WIFI_LOCAL_PORT))
            {
                printf("\r\n Connect TCP Servers error, try again.");
                system_delay_ms(100);
            }
        }
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    }
}

/* ==================================================================================
 * CPU0 10ms 上下文统一消费 CPU1 的按键命令与在线调参槽位（单写者无竞态）
 * ================================================================================== */
static void cpu0_process_commands(void)
{
    uint8 cmd = g_cmd_key_event;
    if (cmd != 0u)
    {
        g_cmd_key_event = 0u;

        if (cmd == 1u)
        {
            // 按键 1：启停平衡控制
            g_balance_enable = g_balance_enable ? 0u : 1u;
            g_fault_flag     = 0u;
            s_fall_cnt       = 0u;
            if (g_balance_enable)
            {
                PID_Clear_All();
                g_distance_measure = 0;
                Distance_cm        = 0.0f;
                Map_ResetOrigin();
                Subject_ResetRun();
            }
            else
            {
                g_motor_enable = 0u;
                speed_ref      = 0;
                g_lean_ff      = 0.0f;
                g_steer_ff     = 0.0f;
                Steering_Reset();
            }
            s_reset_isr_req = 1u;
        }
        else if (cmd == 2u)
        {
            // 按键 2：启停后轮动力电机
            if (g_motor_enable)
            {
                g_motor_enable = 0u;
                speed_ref      = 0;
            }
            else if (!g_fault_flag)
            {
                PID_Clear(&Speed_PID);
                g_motor_enable = 1u;
            }
        }
        else if (cmd == 3u)
        {
            // 按键 3：安全切科目（先关动力防误动）
            g_motor_enable   = 0u;
            g_balance_enable = 0u;
            g_fault_flag     = 0u;
            s_fall_cnt       = 0u;
            Subject_Mode_t next_sub = (Subject_Mode_t)(g_current_subject + 1u);
            if (next_sub > SUBJECT_MODE_3)
            {
                next_sub = SUBJECT_MODE_1;
            }
            Subject_Switch(next_sub);
            s_reset_isr_req = 1u;
        }
        else if (cmd == 4u)
        {
            // 按键 4：停机 + 启动 IMU 重标定，标定完成后自动清 map/PID/里程
            g_motor_enable   = 0u;
            g_balance_enable = 0u;
            g_fault_flag     = 0u;
            s_fall_cnt       = 0u;
            PID_Clear_All();
            g_distance_measure = 0;
            Distance_cm        = 0.0f;
            imu_start_calibration();
            s_recal_pending = 1u;
            s_reset_isr_req = 1u;
        }
    }

    // 处理异步重标定完成事件
    if (s_recal_pending && imu_get_cali_status() == IMU_CALI_DONE)
    {
        s_recal_pending = 0u;
        Map_ResetOrigin();
        Subject_ResetRun();
        g_subject_phase = (uint8)PHASE_IDLE;
    }

    // 处理 CPU1 上位机下发的在线 PID 调参
    for (uint8 i = 0u; i < 8u; i++)
    {
        if (g_tune_dirty[i])
        {
            float val = g_tune_val[i];
            g_tune_dirty[i] = 0u;
            if (i == 0u) Angle_PID.kp    = val;
            if (i == 1u) Angle_PID.ki    = val;
            if (i == 2u) Angle_PID.kd    = val;
            if (i == 3u) Steering_PID.kp = val;
            if (i == 4u) Steering_PID.kd = val;
            if (i == 5u) Speed_PID.kp    = val;
            if (i == 6u) Speed_PID.ki    = val;
            if (i == 7u) Speed_PID.kd    = val;
        }
    }
}

int core0_main(void)
{
    clock_init();                   // 获取时钟频率
    debug_init();                   // 初始化默认调试串口
    system_start();                 // 启动 CPU0 STM 计时器

    WIFI_ENABLE_INIT(WIFI_ENABLE);

    // 1. 初始化定位层、科目参数、IMU 与执行器（均在开启 PIT 中断之前完成）
    Map_Init();
    Subject_Init((Subject_Mode_t)DEFAULT_SUBJECT_MODE);

    imu_init();
    imu_start_calibration();

    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, (uint32_t)SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));
    small_driver_uart_init();       // 无刷电调 UART3 通信初始化
#if ENABLE_GPS_FUSION
    Map_GpsInit();                  // 可选 TAU1201 GPS 初始化（需改至 UART1）
#endif

    // 2. 初始化逐飞助手默认调试通道
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

    // 3. IPS114 静态标签一次性绘制 (240x135, 8x16 字体 -> 8 行)
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_init();
    ips114_clear();
    ips114_show_string(0,   0*16, "S:");
    ips114_show_string(40,  0*16, "P:");
    ips114_show_string(80,  0*16, "C:");
    ips114_show_string(120, 0*16, "F:");
    ips114_show_string(160, 0*16, "I:");
    ips114_show_string(0,   1*16, "Pit:");
    ips114_show_string(120, 1*16, "Slp:");
    ips114_show_string(0,   2*16, "Yaw:");
    ips114_show_string(120, 2*16, "Ref:");
    ips114_show_string(0,   3*16, "V_m:");
    ips114_show_string(120, 3*16, "eCT:");
    ips114_show_string(0,   4*16, "X_m:");
    ips114_show_string(120, 4*16, "Y_m:");
    ips114_show_string(0,   5*16, "Dcm:");
    ips114_show_string(120, 5*16, "Tms:");
    ips114_show_string(0,   6*16, "Lff:");
    ips114_show_string(120, 6*16, "PWM:");

    // 4. 所有外设就绪后再开启 PIT 中断
    pit_ms_init(CCU60_CH0, 1);      // 1ms 高优先级：姿态解算、航位积分、三环平衡控制
    pit_ms_init(CCU60_CH1, 10);     // 10ms 低优先级：命令消费、测速、GPS融合、科目调度、电机下发

    cpu_wait_event_ready();         // 等待双核初始化完成

    while (TRUE)
    {
        // IPS114 周期刷新 (~20Hz)，所有坐标严格在 240x135 范围内
        ips114_show_uint(16,  0*16, g_current_subject, 1);
        ips114_show_uint(56,  0*16, g_subject_phase, 1);
        ips114_show_uint(96,  0*16, g_imu_cali_status, 1);
        ips114_show_uint(136, 0*16, g_fault_flag, 1);
        ips114_show_uint(176, 0*16, g_imu_ready, 1);

        ips114_show_float(32,  1*16, g_pitch_show, 3, 1);
        ips114_show_float(152, 1*16, g_balance_roll, 3, 1);

        ips114_show_float(32,  2*16, g_pose_yaw, 4, 1);
        ips114_show_float(152, 2*16, g_yaw_ref, 4, 1);

        ips114_show_float(32,  3*16, g_pose_speed_mps, 2, 2);
        ips114_show_float(152, 3*16, g_cross_err, 2, 2);

        ips114_show_float(32,  4*16, g_pose_x, 3, 1);
        ips114_show_float(152, 4*16, g_pose_y, 3, 1);

        ips114_show_float(32,  5*16, Distance_cm, 4, 0);
        ips114_show_uint(152,  5*16, g_subject_elapsed_ms, 5);

        ips114_show_float(32,  6*16, g_lean_ff, 3, 1);
        ips114_show_int(152,   6*16, PWM_Speed, 5);

        system_delay_ms(50);
    }
}

/* ==================================================================================
 * 1ms 高优先级中断 (CCU60_CH0, Prio=35)：姿态更新、1ms 航位推算、前轮三级串级控制
 * 注意：本中断绝不调用 UART 发送，避免抢占/踩踏 10ms 电机通信
 * ================================================================================== */
IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);     // 开启中断嵌套
    pit_clear_flag(CCU60_CH0);

    static uint8 count_5ms  = 0u;
    static uint8 count_10ms = 0u;

    if (s_reset_isr_req)
    {
        s_reset_isr_req = 0u;
        count_5ms       = 0u;
        count_10ms      = 0u;
    }

    // 1. 姿态更新（IMU 未就绪时内部直接返回）
    imu_update_angle();
    s_angle = imu_get_angle();

    g_pitch_show      = s_angle.pitch_show;
    g_pitch_rate      = s_angle.pitch_rate;
    g_balance_roll    = s_angle.balance_roll;
    g_imu_cali_status = imu_get_cali_status();

    // 2. 1ms 航位推算（前进速度 = -g_speed_measure，带坡道水平投影）
    Map_SampleFast(s_angle.yaw_show, -g_speed_measure, s_angle.balance_roll);

    // 3. 平衡控制（要求 IMU 就绪且已完成零漂校准）
    if (g_balance_enable && g_imu_ready && (g_imu_cali_status == IMU_CALI_DONE) && !g_fault_flag)
    {
        float lean_lim = Subject_GetLeanLimit();
        float fall_lim = (g_current_subject == SUBJECT_MODE_3) ? FAILSAFE_LEAN_S3_DEG : FAILSAFE_LEAN_S12_DEG;
        uint8 fall_thr = (g_current_subject == SUBJECT_MODE_3) ? FAILSAFE_LEAN_S3_TICKS : FAILSAFE_LEAN_S12_TICKS;

        // 消抖摔倒保护（科三适当放宽阈值和消抖时间防坡道颠簸误触发）
        if (fabsf(s_angle.pitch_show - LingDian) >= fall_lim)
        {
            if (++s_fall_cnt >= fall_thr)
            {
                g_fault_flag     = 1u;
                g_balance_enable = 0u;
                g_motor_enable   = 0u;
                speed_ref        = 0;
                g_lean_ff        = 0.0f;
                g_steer_ff       = 0.0f;
                pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));
                return;
            }
        }
        else
        {
            s_fall_cnt = 0u;
        }

        // 角速度内环 (1ms) + 运动学前轮转角前馈 g_steer_ff（消除弯道倾角稳态放大）
        angle_value = Gyro_Loop_Control(s_angle.pitch_rate, target_rate, &Gyro_PID);
        angle_value = Angle_Limit(angle_value + g_steer_ff + SERVO_ANGLE_MID);
        pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(angle_value));

        // 角度平衡中环 (5ms)：合成反馈倾角 + 曲率前馈倾角并统一限幅
        if (++count_5ms >= 5u)
        {
            count_5ms = 0u;
            float total_lean = Control_CombineLean(steer_lean, g_lean_ff, lean_lim);
            target_rate = Angle_Loop_Control(s_angle.pitch_show, total_lean, &Angle_PID, LingDian);
        }

        // 航向转向外环 (10ms)
        if (++count_10ms >= 10u)
        {
            count_10ms = 0u;
            Map_Pose_t p_now = Map_GetPose();
            steer_lean = Steering_Control(g_yaw_ref, p_now.yaw, &Steering_PID, Steer_Step);
        }
    }
    else
    {
        s_fall_cnt = 0u;
        count_5ms  = 0u;
        count_10ms = 0u;
        pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));
    }
}

/* ==================================================================================
 * 10ms 低优先级中断 (CCU60_CH1, Prio=30)：命令消费、测速、GPS 融合、科目规划、电机下发
 * 可被 1ms 平衡环中断抢占，保证姿态控制绝不被串口或状态机阻塞
 * ================================================================================== */
IFX_INTERRUPT(cc60_pit_ch1_isr, 0, CCU6_0_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);     // 允许 1ms 平衡中断抢占
    pit_clear_flag(CCU60_CH1);

    // 1. 消费 CPU1 按键命令邮箱与在线调参槽位
    cpu0_process_commands();

    // 2. 检测电调回传是否在线，未收到帧则每 200ms 自动重发 get_speed 请求
    uint32 rx_cnt = small_driver_get_rx_count();
    if (rx_cnt == s_last_rx_cnt)
    {
        if (++s_no_rx_ticks >= 20u)
        {
            s_no_rx_ticks = 0u;
            small_driver_get_speed();
        }
    }
    else
    {
        s_last_rx_cnt = rx_cnt;
        s_no_rx_ticks = 0u;
    }

    // 3. 更新实测速度与里程计
    int16 raw_spd = motor_value.receive_left_speed_data;
    g_speed_measure = (float)raw_spd;

    g_distance_measure += (int32)(-raw_spd);
    if (g_distance_measure < 0) g_distance_measure = 0;
    Distance_cm = (float)g_distance_measure / MAP_COUNTS_PER_CM;

    Map_Update();
#if ENABLE_GPS_FUSION
    Map_GpsTick10ms();
#endif

    // 发布位姿遥测标量供 IPS114 与 CPU1 示波器读取
    Map_Pose_t pose = Map_GetPose();
    g_pose_x         = pose.x;
    g_pose_y         = pose.y;
    g_pose_yaw       = pose.yaw;
    g_pose_speed_mps = pose.speed;

    // 4. 科目状态机调度
    if (g_balance_enable && !g_fault_flag && (g_imu_cali_status == IMU_CALI_DONE))
    {
        Subject_Process();
    }

    // 5. 后轮动力闭环输出（唯一 UART3 发送点）
    if (g_motor_enable && !g_fault_flag)
    {
        PWM_Speed = Speed_Loop_Control((float)speed_ref, g_speed_measure, &Speed_PID);
        small_driver_set_duty(PWM_Speed, 0);
    }
    else
    {
        PWM_Speed = 0;
        small_driver_set_duty(0, 0);
    }
}

#pragma section all restore
