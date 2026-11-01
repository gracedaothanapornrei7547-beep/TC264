#ifndef CODE_KEY_H_
#define CODE_KEY_H_

#include "zf_common_headfile.h"

void Key_Init(void);
uint8 Get_KeyNum(void);

#define KEY_1                    (P20_6)
#define KEY_2                    (P20_7)
#define KEY_3                    (P11_2)
#define KEY_4                    (P11_3)

#endif /* CODE_KEY_H_ */
