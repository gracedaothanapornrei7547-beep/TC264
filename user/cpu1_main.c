#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Subject_Tasks.h"
#include "Control.h"
#include "small_driver_uart_control.h"

#pragma section all "cpu1_dsram"
// 将本语句与 #pragma section all restore 语句之间的全局变量都放在 CPU1 的 RAM 中

/* ==================================================================================
 * 逐飞上位机在线调参与示波器波形回传
 * ================================================================================== */
void Seekfree_Assistant_Init(uint8 enable)
{
    if(enable)
    {
        seekfree_assistant_data_analysis();

        // 遍历更新参数通道
        for(uint8_t i = 0; i < SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT; i++)
        {
            if(seekfree_assistant_parameter_update_flag[i])
            {
                seekfree_assistant_parameter_update_flag[i] = 0;

                printf("receive data channel : %d, data : %f\r\n", i, seekfree_assistant_parameter[i]);

                if(i == 0) Angle_PID.kp    = seekfree_assistant_parameter[i];
                if(i == 1) Angle_PID.ki    = seekfree_assistant_parameter[i];
                if(i == 2) Angle_PID.kd    = seekfree_assistant_parameter[i];
                if(i == 3) Steering_PID.kp = seekfree_assistant_parameter[i];
                if(i == 4) Steering_PID.kd = seekfree_assistant_parameter[i];
                if(i == 5) Speed_PID.kp    = seekfree_assistant_parameter[i];
                if(i == 6) Speed_PID.ki    = seekfree_assistant_parameter[i];
                if(i == 7) Speed_PID.kd    = seekfree_assistant_parameter[i];
            }
        }

        // 示波器回传通道：通道0 实测速度，通道1 目标速度/PWM
        seekfree_assistant_oscilloscope_data.data[0] = g_speed_measure;
        seekfree_assistant_oscilloscope_data.data[1] = (float)PWM_Speed;
        seekfree_assistant_oscilloscope_data.channel_num = 2;
        seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
    }
}

/* ==================================================================================
 * CPU1 主入口：人机交互、按键检测与上位机通信
 * ================================================================================== */
void core1_main(void)
{
    disable_Watchdog();                     // 关闭看门狗
    interrupt_global_enable(0);             // 打开全局中断

    cpu_wait_event_ready();                 // 等待双核初始化完成

    while (TRUE)
    {
        g_keynum = Get_KeyNum();

        // 按键 1：启停平衡控制
        if(g_keynum == 1)
        {
            g_balance_enable   = !g_balance_enable;
            g_distance_measure = 0;
            Distance_cm        = 0.0f;
            Steering_Reset();               // 开启或关闭平衡时重置转向步进起点，消除打角冲击
        }

        // 按键 2：动力驱动电机开关
        if(g_keynum == 2)
        {
            if(g_motor_enable == 0)      g_motor_enable = 1;
            else if(g_motor_enable == 1) g_motor_enable = 0;
        }

        // 按键 3：在线循环切换比赛科目 (科目一 -> 科目二 -> 科目三 -> 科目一)
        if(g_keynum == 3)
        {
            Subject_Mode_t next_subject = (Subject_Mode_t)(g_current_subject + 1);
            if(next_subject > SUBJECT_MODE_3)
            {
                next_subject = SUBJECT_MODE_1;
            }
            Subject_Switch(next_subject);
            Steering_Reset();
        }

        // 按键 4：清除所有 PID 积分与历史误差，重置里程计
        if(g_keynum == 4)
        {
            PID_Clear_All();
            g_distance_measure     = 0;
            g_distance_measure_cnt = 0;
            Distance_cm            = 0.0f;
            Steering_Reset();
        }

        // 上位机周期处理
        Seekfree_Assistant_Init(1);

        system_delay_ms(1);
    }
}

/* ==================================================================================
 * UART3 接收中断：解析逐飞双路无刷电调回传的数据帧 (速度、状态)
 * ================================================================================== */
IFX_INTERRUPT(uart3_rx_isr, 0, UART3_RX_INT_PRIO)
{
    interrupt_global_enable(0);             // 开启中断嵌套
    uart_control_callback();
}

#pragma section all restore
