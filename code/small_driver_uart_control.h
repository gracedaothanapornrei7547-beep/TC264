#ifndef SMALL_DRIVER_UART_CONTROL_H_
#define SMALL_DRIVER_UART_CONTROL_H_

#include "zf_common_headfile.h"

#define SMALL_DRIVER_UART                       (UART_3        )
#define SMALL_DRIVER_BAUDRATE                   (460800        )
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
    volatile uint32 receive_frame_cnt;          // 成功解析的速度报文计数（用于检测电调是否上线回传）
} small_device_value_struct;

extern small_device_value_struct motor_value;

void   uart_control_callback(void);                                 // 无刷驱动 串口接收回调函数
void   small_driver_set_duty(int16 left_duty, int16 right_duty);    // 无刷驱动 设置电机占空比
void   small_driver_get_speed(void);                                // 无刷驱动 请求周期回传速度信息
uint32 small_driver_get_rx_count(void);                             // 无刷驱动 获取成功接收帧计数
void   small_driver_uart_init(void);                                // 无刷驱动 串口通讯初始化

#endif
