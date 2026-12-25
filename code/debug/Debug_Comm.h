/*
 * code/debug/Debug_Comm.h
 *
 *  【调试交互层】统一无线/蓝牙/WiFi/串口调试通信与逐飞助手协议封装
 *  核心归属：CPU1 独占（50Hz 示波器回传 + 在线 PID 调参邮箱写入）
 */

#ifndef CODE_DEBUG_DEBUG_COMM_H_
#define CODE_DEBUG_DEBUG_COMM_H_

#include "zf_common_headfile.h"

/* ================== 调试链路模式选择 ================== */
#define DEBUG_COMM_MODE_NONE            (0u)    // 关闭上位机回传
#define DEBUG_COMM_MODE_DEBUG_UART      (1u)    // 调试串口 UART0 (P14_0 / P14_1，默认)
#define DEBUG_COMM_MODE_WIRELESS_UART   (2u)    // 逐飞无线转串口 UART2 (P10_5 / P10_6 / P10_2)
#define DEBUG_COMM_MODE_BLE6A20         (3u)    // 逐飞 BLE6A20 蓝牙透传 UART2
#define DEBUG_COMM_MODE_CH9141          (4u)    // CH9141 蓝牙透传 UART2
#define DEBUG_COMM_MODE_WIFI_UART       (5u)    // 逐飞 WiFi 转串口 UART2
#define DEBUG_COMM_MODE_WIFI_SPI        (6u)    // 逐飞高速 WiFi SPI3 (P22_0~P22_3 / P15_8 / P23_1)

#ifndef DEBUG_COMM_MODE
#define DEBUG_COMM_MODE                 DEBUG_COMM_MODE_DEBUG_UART
#endif

/* 周期、重试与打印控制 */
#define DEBUG_COMM_PERIOD_MS            (20u)   // 逐飞助手回传周期 (50Hz)
#define DEBUG_COMM_RETRY_MAX            (3u)    // 无线/WiFi 初始化最大重试次数（防死循环阻塞）
#define DEBUG_COMM_PRINT_TUNE           (0)     // 1: 调参时 printf 打印（注意与 UART0 二进制帧共用串口时请置 0）

/* WiFi 参数配置（仅在 DEBUG_COMM_MODE_WIFI_UART / WIFI_SPI 下生效） */
#ifndef DEBUG_WIFI_SSID
#define DEBUG_WIFI_SSID                 ""
#endif
#ifndef DEBUG_WIFI_PASSWORD
#define DEBUG_WIFI_PASSWORD             ""
#endif
#ifndef DEBUG_TCP_TARGET_IP
#define DEBUG_TCP_TARGET_IP             ""
#endif
#ifndef DEBUG_TCP_TARGET_PORT
#define DEBUG_TCP_TARGET_PORT           ""
#endif
#ifndef DEBUG_WIFI_LOCAL_PORT
#define DEBUG_WIFI_LOCAL_PORT           ""
#endif

/* ================== 对外接口（仅 CPU1 调用） ================== */
void  Debug_Comm_Init(void);
void  Debug_Comm_Process(void);
uint8 Debug_Comm_GetActiveMode(void);

#endif /* CODE_DEBUG_DEBUG_COMM_H_ */
