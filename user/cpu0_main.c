#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Servo.h"
#include "Subject_Tasks.h"
#include "Control.h"
#include "IMU.h"
#include "small_driver_uart_control.h"

#pragma section all "cpu0_dsram"
// 将本语句与 #pragma section all restore 语句之间的全局变量都放在 CPU0 的 RAM 中

#define WIFI_SSID_TEST          ""
#define WIFI_PASSWORD_TEST      ""
#define TCP_TARGET_IP           ""
#define TCP_TARGET_PORT         ""
#define WIFI_LOCAL_PORT         ""

IMU_AngleTypeDef angle;

void WIFI_ENABLE_INIT(uint8 enable)
{
    if(enable)
    {
        while(wifi_spi_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
        {
            printf("\r\n connect wifi failed. \r\n");
            system_delay_ms(100);
        }
        if(1 != WIFI_SPI_AUTO_CONNECT)
        {
            while(wifi_spi_socket_connect("TCP", TCP_TARGET_IP, TCP_TARGET_PORT, WIFI_LOCAL_PORT))
            {
                printf("\r\n Connect TCP Servers error, try again.");
                system_delay_ms(100);
            }
        }
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    }
}

int core0_main(void)
{
    clock_init();                   // 获取时钟频率
    debug_init();                   // 初始化默认调试串口

    WIFI_ENABLE_INIT(WIFI_ENABLE);
    Key_Init();

    // 默认加载指定科目配置
    Subject_Init((Subject_Mode_t)g_current_subject);

    imu_init();
    imu_start_calibration();

    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));

    pit_ms_init(CCU60_CH0, 1);      // 1ms PIT 中断：用于姿态更新与平衡三环控制
    pit_ms_init(CCU60_CH1, 10);     // 10ms PIT 中断：用于速度闭环、里程计累加与科目决策

    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);

    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_init();
    ips114_clear();
    ips114_show_string(0*9, 0*16, "Sub:");
    ips114_show_string(7*9, 0*16, "Pitch:");
    ips114_show_string(0*9, 1*16, "P_Rate:");
    ips114_show_string(0*9, 2*16, "Yaw:");
    ips114_show_string(0*9, 3*16, "Speed:");
    ips114_show_string(0*9, 4*16, "Dist_cm:");

    small_driver_uart_init();       // 无刷电调 UART 通信初始化

    cpu_wait_event_ready();         // 等待双核初始化完成

    while (TRUE)
    {
        // 液晶屏刷新 (低优先级，在主循环中运行，不阻塞高频中断)
        ips114_show_int(4*9,   0*16, g_current_subject, 1);
        ips114_show_float(13*9, 0*16, angle.pitch_show, 3, 1);
        ips114_show_float(9*9,  1*16, angle.pitch_rate, 4, 1);
        ips114_show_float(9*9,  2*16, angle.yaw_show, 4, 1);
        ips114_show_float(9*9,  3*16, g_speed_measure, 4, 1);
        ips114_show_float(9*9,  4*16, Distance_cm, 5, 1);

        system_delay_ms(20);
    }
}

/* ==================================================================================
 * 1ms 中断服务函数 (CCU60_CH0)：姿态解算与前轮平衡转向三级串级控制
 * ================================================================================== */
IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);     // 开启中断嵌套
    pit_clear_flag(CCU60_CH0);

    static uint8 Count_1 = 0;
    static uint8 Count_2 = 0;

    // 1ms 周期姿态融合更新
    imu_update_angle();
    angle = imu_get_angle();

    if(g_balance_enable)
    {
        // 跌倒安全保护：车身倾角过大(>30度)判定摔倒，立即断开动力电调防飞车
        if(fabs(angle.pitch_show) >= 30.0f)
        {
            speed_ref      = 0;
            g_motor_enable = 0;
            small_driver_set_duty(0, 0);
        }

        Count_1++;
        Count_2++;

        // 1. 角速度内环 (1ms 执行一次，极高频抗扰，直接输出舵机角度偏移)
        angle_value = Gyro_Loop_Control(angle.pitch_rate, target_rate, &Gyro_PID);
        angle_value += SERVO_ANGLE_MID;
        angle_value = Angle_Limit(angle_value);
        pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(angle_value));

        // 2. 角度平衡环 (5ms 执行一次，输出期望角速度)
        if(Count_1 >= 5)
        {
            Count_1 = 0;
            target_rate = Angle_Loop_Control(angle.pitch_show, steer_lean, &Angle_PID, LingDian);
        }

        // 3. 转向/航向环 (10ms 执行一次，输出期望内倾角)
        if(Count_2 >= 10)
        {
            Count_2 = 0;
            steer_lean = Steering_Control(g_yaw_ref, angle.yaw_show, &Steering_PID, Steer_Step);
        }
    }
    else
    {
        // 未使能平衡时，前轮保持居中中位
        pwm_set_duty(SERVO_MOTOR_PWM, (uint32_t)SERVO_MOTOR_DUTY(SERVO_ANGLE_MID));
    }
}

/* ==================================================================================
 * 10ms 中断服务函数 (CCU60_CH1)：测速、里程累加、科目规划决策与后轮驱动闭环
 * ================================================================================== */
IFX_INTERRUPT(cc60_pit_ch1_isr, 0, CCU6_0_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);     // 开启中断嵌套
    pit_clear_flag(CCU60_CH1);

    // 1. 读取电调回传速度 (霍尔/编码器)
    g_speed_measure = (float)motor_value.receive_left_speed_data;

    // 2. 里程积分累加
    g_distance_measure += (-motor_value.receive_left_speed_data);
    if(g_distance_measure < 0) g_distance_measure = 0;

    // 3. 脉冲数换算为物理厘米 (285 脉冲 ≈ 1cm)
    Distance_cm = (float)g_distance_measure / 285.0f;

    // 4. 在 10ms 周期内精准执行科目状态机规划 (更新 speed_ref 与 g_yaw_ref)
    if(g_balance_enable)
    {
        Subject_Process();
    }

    // 5. 后轮动力闭环控制
    if(g_motor_enable == 1)
    {
        PWM_Speed = Speed_Loop_Control(speed_ref, g_speed_measure, &Speed_PID);
        small_driver_set_duty(PWM_Speed, 0);
    }
    else
    {
        small_driver_set_duty(0, 0);
    }
}

#pragma section all restore
