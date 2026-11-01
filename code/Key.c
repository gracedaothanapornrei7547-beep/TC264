#include "zf_common_headfile.h"
#include "Key.h"

void Key_Init(void)
{
    gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_PULL_UP);           // 锟斤拷始锟斤拷 KEY_1 锟斤拷锟斤拷 默锟较高碉拷平 锟斤拷锟斤拷锟斤拷锟斤拷
    gpio_init(KEY_2, GPI, GPIO_HIGH, GPI_PULL_UP);           // 锟斤拷始锟斤拷 KEY_2 锟斤拷锟斤拷 默锟较高碉拷平 锟斤拷锟斤拷锟斤拷锟斤拷
    gpio_init(KEY_3, GPI, GPIO_HIGH, GPI_PULL_UP);           // 锟斤拷始锟斤拷 KEY_3 锟斤拷锟斤拷 默锟较高碉拷平 锟斤拷锟斤拷锟斤拷锟斤拷
    gpio_init(KEY_4, GPI, GPIO_HIGH, GPI_PULL_UP);           // 锟斤拷始锟斤拷 KEY_4 锟斤拷锟斤拷 默锟较高碉拷平 锟斤拷锟斤拷锟斤拷锟斤拷
}

uint8 Get_KeyNum(void)
{
    if(gpio_get_level(KEY_1) == 0){system_delay_ms(20);if(gpio_get_level(KEY_1)==0){while(gpio_get_level(KEY_1) == 0);return 1;}}
    if(gpio_get_level(KEY_2) == 0){system_delay_ms(20);if(gpio_get_level(KEY_2)==0){while(gpio_get_level(KEY_2) == 0);return 2;}}
    if(gpio_get_level(KEY_3) == 0){system_delay_ms(20);if(gpio_get_level(KEY_3)==0){while(gpio_get_level(KEY_3) == 0);return 3;}}
    if(gpio_get_level(KEY_4) == 0){system_delay_ms(20);if(gpio_get_level(KEY_4)==0){while(gpio_get_level(KEY_4) == 0);return 4;}}

    return 0;
}









