/*
 * code/driver/Key.c
 *
 *  【底层驱动层】板载 4 路独立按键非阻塞消抖驱动
 */

#include "Key.h"
#include "Shared_Data.h"

static const gpio_pin_enum s_key_pins[4] = {KEY_1, KEY_2, KEY_3, KEY_4};
static uint8  s_key_last_raw[4]    = {1u, 1u, 1u, 1u};
static uint8  s_key_stable[4]      = {1u, 1u, 1u, 1u};
static uint32 s_key_change_ms[4]   = {0u, 0u, 0u, 0u};

void Key_Init(void)
{
    gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_1 为上拉输入，默认高电平
    gpio_init(KEY_2, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_2 为上拉输入，默认高电平
    gpio_init(KEY_3, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_3 为上拉输入，默认高电平
    gpio_init(KEY_4, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_4 为上拉输入，默认高电平

    uint32 now_ms = g_sys_tick_ms;
    for (uint8 i = 0u; i < 4u; i++)
    {
        s_key_last_raw[i]  = 1u;
        s_key_stable[i]    = 1u;
        s_key_change_ms[i] = now_ms;
    }
}

// 非阻塞按键消抖状态机：基于 g_sys_tick_ms（49.7 天回绕），在稳定按下沿返回 1..4
uint8 Get_KeyNum(void)
{
    uint32 now_ms = g_sys_tick_ms;
    uint8  event  = 0u;

    for (uint8 i = 0u; i < 4u; i++)
    {
        uint8 raw = gpio_get_level(s_key_pins[i]) ? 1u : 0u;
        if (raw != s_key_last_raw[i])
        {
            s_key_last_raw[i]  = raw;
            s_key_change_ms[i] = now_ms;
        }
        else if ((uint32)(now_ms - s_key_change_ms[i]) >= KEY_DEBOUNCE_MS)
        {
            if (raw != s_key_stable[i])
            {
                s_key_stable[i] = raw;
                if (raw == 0u && event == 0u)
                {
                    event = (uint8)(i + 1u);
                }
            }
        }
    }

    return event;
}
