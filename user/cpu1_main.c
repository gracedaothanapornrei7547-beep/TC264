/*
 * user/cpu1_main.c
 *
 *  【系统入口层】CPU1 人机交互、调试通信与电调回传接收核
 *  职责边界：
 *    - 阶段 1（双核屏障前）：仅关闭看门狗、使能中断并启动本核 STM，不提前操作任何外设
 *    - 阶段 2（双核屏障后）：初始化按键、IPS114 (SPI2)、无线/蓝牙/WiFi/串口调试通信
 *    - 主循环：1ms 非阻塞按键扫描 + 50Hz 逐飞助手收发 + 20Hz IPS114 屏显刷新
 *    - 中断：UART3_RX（电调速度帧解析）；UART0/UART2 亦由 isr_config.h 路由至 CPU1
 */

#include "zf_common_headfile.h"
#include "Shared_Data.h"
#include "Key.h"
#include "small_driver_uart_control.h"
#include "Debug_Comm.h"
#include "Debug_Display.h"

#pragma section all "cpu1_dsram"
// 将本语句与 #pragma section all restore 语句之间的全局变量都放在 CPU1 的 DSPR 中

void core1_main(void)
{
    /* ---- 阶段 1：严格等待 CPU0 完成时钟与底层控制外设初始化 ---- */
    disable_Watchdog();                     // 关闭看门狗
    interrupt_global_enable(0);             // 打开全局中断
    system_start();                         // 启动 CPU1 STM 计时器
    cpu_wait_event_ready();                 // 双核启动同步屏障

    /* ---- 阶段 2：CPU1 独占初始化人机交互与调试层外设 ---- */
    Key_Init();                             // 板载 4 路按键（基于 g_sys_tick_ms 非阻塞消抖）
    Debug_Display_Init();                   // IPS114 彩屏 (SPI2)
    Debug_Comm_Init();                      // 无线/蓝牙/WiFi/调试串口上位机链路

    uint32 last_comm_ms    = g_sys_tick_ms;
    uint32 last_display_ms = g_sys_tick_ms;

    while (TRUE)
    {
        /* 1. 非阻塞按键扫描 -> 单写者邮箱投递给 CPU0 10ms 中断消费 */
        uint8 key = Get_KeyNum();
        if (key != 0u && g_cmd_key_event == 0u)
        {
            SHARED_DATA_SYNC();
            g_cmd_key_event = key;
        }

        uint32 now_ms = g_sys_tick_ms;

        /* 2. 逐飞助手 50Hz (20ms) 波形回传与在线 PID 调参 */
        if ((uint32)(now_ms - last_comm_ms) >= DEBUG_COMM_PERIOD_MS)
        {
            last_comm_ms = now_ms;
            Debug_Comm_Process();
        }

        /* 3. IPS114 彩屏 20Hz (50ms) 状态监控刷新 */
        if ((uint32)(now_ms - last_display_ms) >= DEBUG_DISPLAY_PERIOD_MS)
        {
            last_display_ms = now_ms;
            Debug_Display_Refresh();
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
