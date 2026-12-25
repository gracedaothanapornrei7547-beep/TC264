/*
 * code/driver/small_driver_uart_control.h
 *
 *  【底层驱动层】逐飞双路小无刷电调 UART3 通信协议驱动
 *  核心归属：CPU0 负责初始化与 10ms 发送；CPU1 负责 UART3_RX 接收中断解析
 */

#ifndef CODE_DRIVER_SMALL_DRIVER_UART_CONTROL_H_
#define CODE_DRIVER_SMALL_DRIVER_UART_CONTROL_H_

#include "zf_common_headfile.h"

#define SMALL_DRIVER_UART                       (UART_3        )
#define SMALL_DRIVER_BAUDRATE                   (460800        )
/* 命名按“电调侧信号名”保留：
 *   SMALL_DRIVER_RX = UART3_TX_P15_6 -> 单片机 TX 引脚，接电调模块 RX
 *   SMALL_DRIVER_TX = UART3_RX_P15_7 -> 单片机 RX 引脚，接电调模块 TX */
#define SMALL_DRIVER_RX                         (UART3_TX_P15_6)
#define SMALL_DRIVER_TX                         (UART3_RX_P15_7)

typedef struct
{
    uint8           send_data_buffer[7];        // 兼容保留发送缓冲（实际发送使用栈上局部缓冲）
    uint8           receive_data_buffer[7];     // 接收缓冲数组
    uint8           receive_data_count;         // 接收计数
    uint8           sum_check_data;             // 校验位

    volatile int16  receive_left_speed_data;    // 接收到的左侧电机速度数据（跨中断/跨核易变）
    volatile int16  receive_right_speed_data;   // 接收到的右侧电机速度数据（跨中断/跨核易变）
    volatile uint32 receive_frame_cnt;          // 成功解析的速度报文计数（发布屏障后递增）
} small_device_value_struct;

extern small_device_value_struct motor_value;

void   uart_control_callback(void);                                 // 无刷驱动 串口接收回调函数（CPU1）
void   small_driver_set_duty(int16 left_duty, int16 right_duty);    // 无刷驱动 设置电机占空比（CPU0）
void   small_driver_get_speed(void);                                // 无刷驱动 请求周期回传速度信息（CPU0）
int16  small_driver_get_left_speed(void);                           // 无刷驱动 获取左侧实测速度（跨核只读）
int16  small_driver_get_right_speed(void);                          // 无刷驱动 获取右侧实测速度（跨核只读）
uint32 small_driver_get_rx_count(void);                             // 无刷驱动 获取成功接收帧计数
void   small_driver_uart_init(void);                                // 无刷驱动 串口通讯初始化（CPU0）

#endif /* CODE_DRIVER_SMALL_DRIVER_UART_CONTROL_H_ */
