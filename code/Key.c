#include "zf_common_headfile.h"
#include "Key.h"

static const gpio_pin_enum s_key_pins[4] = {KEY_1, KEY_2, KEY_3, KEY_4};
static uint8  s_key_last_raw[4]    = {1, 1, 1, 1};
static uint8  s_key_stable[4]      = {1, 1, 1, 1};
static uint32 s_key_change_ms[4]   = {0, 0, 0, 0};

void Key_Init(void)
{
    gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_1 为上拉输入，默认高电平
    gpio_init(KEY_2, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_2 为上拉输入，默认高电平
    gpio_init(KEY_3, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_3 为上拉输入，默认高电平
    gpio_init(KEY_4, GPI, GPIO_HIGH, GPI_PULL_UP);  // 初始化 KEY_4 为上拉输入，默认高电平

    uint32 now_ms = system_getval_ms();
    for (uint8 i = 0; i < 4; i++)
    {
        s_key_last_raw[i]  = 1;
        s_key_stable[i]    = 1;
        s_key_change_ms[i] = now_ms;
    }
}

// 非阻塞按键消抖状态机：调用前需已在当前核调用 system_start()
// 在按键稳定按下沿返回 1..4（不会阻塞 CPU1 上位机通信与串口处理）
uint8 Get_KeyNum(void)
{
    uint32 now_ms = system_getval_ms();
    uint8  event  = 0;

    for (uint8 i = 0; i < 4; i++)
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
