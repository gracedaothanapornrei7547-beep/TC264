#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Key.h"
#include "small_driver_uart_control.h"

#pragma section all "cpu1_dsram"
// 将本语句与 #pragma section all restore 语句之间的全局变量都放在 CPU1 的 DSPR 中

#define ASSISTANT_PERIOD_MS     (20u)       // 示波器回传限频 50Hz，避免挤占带宽

/* ==================================================================================
 * 逐飞上位机在线调参与 8 通道诊断波形回传
 * 调参通道：0=Angle.kp 1=Angle.ki 2=Angle.kd 3=Steer.kp 4=Steer.kd 5=Speed.kp 6=Speed.ki 7=Speed.kd
 * 示波器通道：0=pitch 1=pitch_rate 2=yaw 3=yaw_ref 4=v_mps 5=pose_y 6=cross_err 7=lean_ff
 * 只写邮箱 g_tune_val/g_tune_dirty，由 CPU0 10ms 中断原子应用
 * ================================================================================== */
static void Seekfree_Assistant_Process(void)
{
    seekfree_assistant_data_analysis();

    for (uint8_t i = 0u; i < SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT && i < 8u; i++)
    {
        if (seekfree_assistant_parameter_update_flag[i])
        {
            seekfree_assistant_parameter_update_flag[i] = 0u;
            printf("receive data channel : %d, data : %f\r\n", i, seekfree_assistant_parameter[i]);
            g_tune_val[i]   = seekfree_assistant_parameter[i];
            g_tune_dirty[i] = 1u;
        }
    }

    seekfree_assistant_oscilloscope_data.data[0] = g_pitch_show;
    seekfree_assistant_oscilloscope_data.data[1] = g_pitch_rate;
    seekfree_assistant_oscilloscope_data.data[2] = g_pose_yaw;
    seekfree_assistant_oscilloscope_data.data[3] = g_yaw_ref;
    seekfree_assistant_oscilloscope_data.data[4] = g_pose_speed_mps;
    seekfree_assistant_oscilloscope_data.data[5] = g_pose_y;
    seekfree_assistant_oscilloscope_data.data[6] = g_cross_err;
    seekfree_assistant_oscilloscope_data.data[7] = g_lean_ff;
    seekfree_assistant_oscilloscope_data.channel_num = 8u;
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
}

/* ==================================================================================
 * CPU1 主入口：非阻塞按键扫描、命令邮箱投递与上位机限频通信
 * ================================================================================== */
void core1_main(void)
{
    disable_Watchdog();                     // 关闭看门狗
    interrupt_global_enable(0);             // 打开全局中断
    system_start();                         // 启动 CPU1 STM 计时器（供非阻塞按键与限频使用）
    Key_Init();                             // 在 CPU1 初始化按键（与 Get_KeyNum 同核）

    cpu_wait_event_ready();                 // 等待双核初始化完成

    uint32 last_assistant_ms = system_getval_ms();

    while (TRUE)
    {
        uint8 key = Get_KeyNum();
        if (key != 0u && g_cmd_key_event == 0u)
        {
            g_cmd_key_event = key;
        }

        uint32 now_ms = system_getval_ms();
        if ((uint32)(now_ms - last_assistant_ms) >= ASSISTANT_PERIOD_MS)
        {
            last_assistant_ms = now_ms;
            Seekfree_Assistant_Process();
        }

        system_delay_ms(1);
    }
}

/* ==================================================================================
 * UART3 接收中断：解析逐飞双路无刷电调回传的速度帧
 * 注意：IFX_INTERRUPT 第 2 参数向量表号必须始终为 0（由 isr_config.h 路由至 CPU1）
 * ================================================================================== */
IFX_INTERRUPT(uart3_rx_isr, 0, UART3_RX_INT_PRIO)
{
    interrupt_global_enable(0);             // 开启中断嵌套
    uart_control_callback();
}

#pragma section all restore
