#ifndef CODE_KEY_H_
#define CODE_KEY_H_

#include "zf_common_headfile.h"

#define KEY_DEBOUNCE_MS         (25u)       // 非阻塞消抖时间 (ms)

#define KEY_1                   (P20_6)
#define KEY_2                   (P20_7)
#define KEY_3                   (P11_2)
#define KEY_4                   (P11_3)

void  Key_Init(void);
uint8 Get_KeyNum(void);                     // 非阻塞消抖扫描，稳定按下沿返回 1..4，其余返回 0

#endif /* CODE_KEY_H_ */
