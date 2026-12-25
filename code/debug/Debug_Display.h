/*
 * code/debug/Debug_Display.h
 *
 *  【调试交互层】IPS114 (240x135, SPI2) 实时状态监控屏显驱动
 *  核心归属：CPU1 独占（只读 Shared_Data.h 遥测标量，不占用 CPU0 控制周期）
 */

#ifndef CODE_DEBUG_DEBUG_DISPLAY_H_
#define CODE_DEBUG_DEBUG_DISPLAY_H_

#include "zf_common_headfile.h"

#define DEBUG_DISPLAY_PERIOD_MS     (50u)       // IPS114 刷新周期 (20Hz)

void Debug_Display_Init(void);
void Debug_Display_Refresh(void);

#endif /* CODE_DEBUG_DEBUG_DISPLAY_H_ */
