/*
 * code/driver/small_driver_uart_control.c
 *
 *  【底层驱动层】逐飞双路小无刷电调 UART3 通信协议驱动
 */

#include "small_driver_uart_control.h"
#include "Shared_Data.h"

small_device_value_struct motor_value;      // 通讯参数结构体

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     无刷驱动 串口接收回调函数
// 备注信息     在 CPU1 UART3 接收中断中调用，逐字节解析 7 字节速度帧（帧头 0xA5，功能字 0x02）
//-------------------------------------------------------------------------------------------------------------------
void uart_control_callback(void)
{
    uint8 receive_data;

    while (uart_query_byte(SMALL_DRIVER_UART, &receive_data))
    {
        // 显式索引越界保护，防止异常计数导致写穿接收缓冲
        if (motor_value.receive_data_count >= 7u)
        {
            motor_value.receive_data_count = 0u;
        }

        // 若未同步到帧头则丢弃杂散字节；若缓冲首字节不是 0xA5 则重新对齐
        if (motor_value.receive_data_count == 0u && receive_data != 0xA5u)
        {
            continue;
        }
        if (receive_data == 0xA5u && motor_value.receive_data_buffer[0] != 0xA5u)
        {
            motor_value.receive_data_count = 0u;
        }

        motor_value.receive_data_buffer[motor_value.receive_data_count++] = receive_data;

        if (motor_value.receive_data_count >= 7u)
        {
            if (motor_value.receive_data_buffer[0] == 0xA5u)
            {
                uint8 sum = 0u;
                for (int i = 0; i < 6; i++)
                {
                    sum += motor_value.receive_data_buffer[i];
                }
                motor_value.sum_check_data = sum;

                if (sum == motor_value.receive_data_buffer[6])
                {
                    if (motor_value.receive_data_buffer[1] == 0x02u)
                    {
                        motor_value.receive_left_speed_data = (int16)(
                            ((uint16)motor_value.receive_data_buffer[2] << 8) |
                             (uint16)motor_value.receive_data_buffer[3]);

                        motor_value.receive_right_speed_data = (int16)(
                            ((uint16)motor_value.receive_data_buffer[4] << 8) |
                             (uint16)motor_value.receive_data_buffer[5]);

                        SHARED_DATA_SYNC();
                        motor_value.receive_frame_cnt++;
                    }
                }
            }

            motor_value.receive_data_count = 0u;
            memset(motor_value.receive_data_buffer, 0, 7);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     无刷驱动 设置电机占空比
// 参数说明     left_duty       左侧电机占空比  范围 -10000 ~ 10000  负数为反转
// 参数说明     right_duty      右侧电机占空比  范围 -10000 ~ 10000  负数为反转
// 备注信息     使用栈上局部缓冲，避免并发/重入踩踏共享发送缓冲区；仅在 CPU0 初始化与 10ms 中断调用
//-------------------------------------------------------------------------------------------------------------------
void small_driver_set_duty(int16 left_duty, int16 right_duty)
{
    uint8 tx_buf[7];

    if (left_duty > 10000)   left_duty  = 10000;
    if (left_duty < -10000)  left_duty  = -10000;
    if (right_duty > 10000)  right_duty = 10000;
    if (right_duty < -10000) right_duty = -10000;

    tx_buf[0] = 0xA5u;
    tx_buf[1] = 0x01u;
    tx_buf[2] = (uint8)(((uint16)left_duty >> 8) & 0xFFu);
    tx_buf[3] = (uint8)((uint16)left_duty & 0xFFu);
    tx_buf[4] = (uint8)(((uint16)right_duty >> 8) & 0xFFu);
    tx_buf[5] = (uint8)((uint16)right_duty & 0xFFu);
    tx_buf[6] = 0u;

    for (int i = 0; i < 6; i++)
    {
        tx_buf[6] += tx_buf[i];
    }

    uart_write_buffer(SMALL_DRIVER_UART, tx_buf, 7);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     无刷驱动 请求速度回传
// 备注信息     使用栈上局部缓冲；若上电早期电调尚未就绪，可由 10ms 中断依据 rx_count 周期重发
//-------------------------------------------------------------------------------------------------------------------
void small_driver_get_speed(void)
{
    uint8 tx_buf[7] = {0xA5u, 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0xA7u};
    uart_write_buffer(SMALL_DRIVER_UART, tx_buf, 7);
}

int16 small_driver_get_left_speed(void)
{
    return motor_value.receive_left_speed_data;
}

int16 small_driver_get_right_speed(void)
{
    return motor_value.receive_right_speed_data;
}

uint32 small_driver_get_rx_count(void)
{
    return motor_value.receive_frame_cnt;
}

void small_driver_init(void)
{
    memset(motor_value.send_data_buffer, 0, 7);
    memset(motor_value.receive_data_buffer, 0, 7);

    motor_value.receive_data_count       = 0u;
    motor_value.sum_check_data           = 0u;
    motor_value.receive_right_speed_data = 0;
    motor_value.receive_left_speed_data  = 0;
    motor_value.receive_frame_cnt        = 0u;
    SHARED_DATA_SYNC();
}

void small_driver_uart_init(void)
{
    /* 先清零状态再打开串口接收中断，避免与 CPU1 UART3_RX 中断产生初始化竞态 */
    small_driver_init();
    uart_init(SMALL_DRIVER_UART, SMALL_DRIVER_BAUDRATE, SMALL_DRIVER_RX, SMALL_DRIVER_TX);
    uart_rx_interrupt(SMALL_DRIVER_UART, 1);

    small_driver_set_duty(0, 0);
    small_driver_get_speed();
}
