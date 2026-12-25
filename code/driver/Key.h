/*
 * code/driver/Key.h
 *
 *  【底层驱动层】板载 4 路独立按键非阻塞消抖驱动
 *  核心归属：CPU1 独占（使用 CPU0 维护的单调 1ms 时基 g_sys_tick_ms）
 */

#ifndef CODE_DRIVER_KEY_H_
#define CODE_DRIVER_KEY_H_

#include "zf_common_headfile.h"

#define KEY_DEBOUNCE_MS         (25u)       // 非阻塞消抖时间 (ms)

#define KEY_1                   (P20_6)
#define KEY_2                   (P20_7)
#define KEY_3                   (P11_2)
#define KEY_4                   (P11_3)

void  Key_Init(void);
uint8 Get_KeyNum(void);                     // 非阻塞消抖扫描，稳定按下沿返回 1..4，其余返回 0

#endif /* CODE_DRIVER_KEY_H_ */
