/*
 * code/debug/Debug_Comm.c
 *
 *  【调试交互层】统一无线/蓝牙/WiFi/串口调试通信与逐飞助手协议封装
 *  核心归属：CPU1 独占（初始化与周期收发均运行在 CPU1，严禁在 CPU0 中断调用）
 *
 *  说明：
 *    1. 所有 UART 类模块（UART0/UART2）的接收中断均已路由至 CPU1，
 *       读取 FIFO 时使用短关中断临界区消除与同核 RX 中断的竞态。
 *    2. WIFI_SPI 模式无 RX 中断且内部依赖 system_delay_us()（需 stm1_isr），
 *       故严禁在 WIFI_SPI 读取回调外层关中断。
 *    3. 无线/WiFi 连接采用有限次数重试，失败时自动回退至 DEBUG_UART。
 */

#include "Debug_Comm.h"
#include "Shared_Data.h"

extern seekfree_assistant_receive_callback_function seekfree_assistant_receive_callback;

static seekfree_assistant_receive_callback_function s_raw_rx_cb = NULL;
static uint8 s_active_mode = DEBUG_COMM_MODE_NONE;

#if (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIFI_UART) || (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIFI_SPI)
static char s_wifi_ssid[]       = DEBUG_WIFI_SSID;
static char s_wifi_password[]   = DEBUG_WIFI_PASSWORD;
static char s_tcp_target_ip[]   = DEBUG_TCP_TARGET_IP;
static char s_tcp_target_port[] = DEBUG_TCP_TARGET_PORT;
#if (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIFI_SPI)
static char s_wifi_local_port[] = DEBUG_WIFI_LOCAL_PORT;
static char s_tcp_proto[]       = "TCP";
#endif
#endif

static uint32 debug_comm_safe_receive(uint8 *buff, uint32 length)
{
    if (s_raw_rx_cb == NULL)
    {
        return 0u;
    }

    uint32 irq_state = interrupt_global_disable();
    uint32 rx_len = s_raw_rx_cb(buff, length);
    interrupt_global_enable(irq_state);
    return rx_len;
}

static void debug_comm_install_uart_guard(void)
{
    if (seekfree_assistant_receive_callback != debug_comm_safe_receive)
    {
        s_raw_rx_cb = seekfree_assistant_receive_callback;
        seekfree_assistant_receive_callback = debug_comm_safe_receive;
    }
}

static void debug_comm_fallback_debug_uart(void)
{
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);
    debug_comm_install_uart_guard();
    s_active_mode = DEBUG_COMM_MODE_DEBUG_UART;
}

/* ==================================================================================
 * 初始化调试通信链路（必须在 CPU1 且 cpu_wait_event_ready() 之后调用）
 * ================================================================================== */
void Debug_Comm_Init(void)
{
    s_active_mode = DEBUG_COMM_MODE_NONE;

#if (DEBUG_COMM_MODE == DEBUG_COMM_MODE_NONE)
    g_debug_comm_active = s_active_mode;
    return;

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_DEBUG_UART)
    debug_comm_fallback_debug_uart();

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIRELESS_UART)
    uint8 ok = 0u;
    for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
    {
        if (wireless_uart_init() == 0u)
        {
            ok = 1u;
            break;
        }
        system_delay_ms(50);
    }
    if (ok)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIRELESS_UART);
        debug_comm_install_uart_guard();
        s_active_mode = DEBUG_COMM_MODE_WIRELESS_UART;
    }
    else
    {
        debug_comm_fallback_debug_uart();
    }

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_BLE6A20)
    uint8 ok = 0u;
    for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
    {
        if (ble6a20_init() == 0u)
        {
            ok = 1u;
            break;
        }
        system_delay_ms(50);
    }
    if (ok)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_BLE6A20);
        debug_comm_install_uart_guard();
        s_active_mode = DEBUG_COMM_MODE_BLE6A20;
    }
    else
    {
        debug_comm_fallback_debug_uart();
    }

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_CH9141)
    uint8 ok = 0u;
    for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
    {
        if (bluetooth_ch9141_init() == 0u)
        {
            ok = 1u;
            break;
        }
        system_delay_ms(50);
    }
    if (ok)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_CH9141);
        debug_comm_install_uart_guard();
        s_active_mode = DEBUG_COMM_MODE_CH9141;
    }
    else
    {
        debug_comm_fallback_debug_uart();
    }

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIFI_UART)
    uint8 ok = 0u;
    for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
    {
        if (wifi_uart_init(s_wifi_ssid, s_wifi_password, WIFI_UART_STATION) == 0u)
        {
            ok = 1u;
            break;
        }
        system_delay_ms(100);
    }
    if (ok && (1 != WIFI_UART_AUTO_CONNECT))
    {
        ok = 0u;
        for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
        {
            if (wifi_uart_connect_tcp_servers(s_tcp_target_ip, s_tcp_target_port, WIFI_UART_SERIANET) == 0u)
            {
                ok = 1u;
                break;
            }
            system_delay_ms(100);
        }
    }
    if (ok)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_UART);
        debug_comm_install_uart_guard();
        s_active_mode = DEBUG_COMM_MODE_WIFI_UART;
    }
    else
    {
        debug_comm_fallback_debug_uart();
    }

#elif (DEBUG_COMM_MODE == DEBUG_COMM_MODE_WIFI_SPI)
    uint8 ok = 0u;
    for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
    {
        if (wifi_spi_init(s_wifi_ssid, s_wifi_password) == 0u)
        {
            ok = 1u;
            break;
        }
        system_delay_ms(100);
    }
    if (ok && (1 != WIFI_SPI_AUTO_CONNECT))
    {
        ok = 0u;
        for (uint8 i = 0u; i < DEBUG_COMM_RETRY_MAX; i++)
        {
            if (wifi_spi_socket_connect(s_tcp_proto, s_tcp_target_ip, s_tcp_target_port, s_wifi_local_port) == 0u)
            {
                ok = 1u;
                break;
            }
            system_delay_ms(100);
        }
    }
    if (ok)
    {
        /* WIFI_SPI 内部采用轮询 + system_delay_us()，不加关中断包装 */
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
        s_active_mode = DEBUG_COMM_MODE_WIFI_SPI;
    }
    else
    {
        debug_comm_fallback_debug_uart();
    }

#else
#error "Unsupported DEBUG_COMM_MODE value in Debug_Comm.h"
#endif

    SHARED_DATA_SYNC();
    g_debug_comm_active = s_active_mode;
}

/* ==================================================================================
 * 逐飞助手 50Hz 在线调参与 8 通道诊断波形回传
 * 调参通道：0=Angle.kp 1=Angle.ki 2=Angle.kd 3=Steer.kp 4=Steer.kd 5=Speed.kp 6=Speed.ki 7=Speed.kd
 * 示波器通道：0=pitch 1=pitch_rate 2=yaw 3=yaw_ref 4=v_mps 5=pose_y 6=cross_err 7=lean_ff
 * 只写邮箱 g_tune_val/g_tune_dirty（先写值 + 内存屏障 + 再置 dirty），由 CPU0 10ms 中断原子应用
 * ================================================================================== */
void Debug_Comm_Process(void)
{
    if (s_active_mode == DEBUG_COMM_MODE_NONE)
    {
        return;
    }

    seekfree_assistant_data_analysis();

    for (uint8_t i = 0u; i < SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT && i < 8u; i++)
    {
        if (seekfree_assistant_parameter_update_flag[i])
        {
            seekfree_assistant_parameter_update_flag[i] = 0u;
#if DEBUG_COMM_PRINT_TUNE
            printf("receive data channel : %d, data : %f\r\n", i, seekfree_assistant_parameter[i]);
#endif
            g_tune_val[i] = seekfree_assistant_parameter[i];
            SHARED_DATA_SYNC();
            g_tune_dirty[i] = 1u;
        }
    }

    seekfree_assistant_oscilloscope_data.data[0] = g_pitch_show;
    seekfree_assistant_oscilloscope_data.data[1] = g_pitch_rate;
    seekfree_assistant_oscilloscope_data.data[2] = g_pose_yaw;
    seekfree_assistant_oscilloscope_data.data[3] = g_yaw_ref;
    seekfree_assistant_oscilloscope_data.data[4] = g_pose_speed_mps;
    seekfree_assistant_oscilloscope_data.data[5] = g_pose_y;
    seekfree_assistant_oscilloscope_data.data[6] = g_cross_err;
    seekfree_assistant_oscilloscope_data.data[7] = g_lean_ff;
    seekfree_assistant_oscilloscope_data.channel_num = 8u;
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
}

uint8 Debug_Comm_GetActiveMode(void)
{
    return s_active_mode;
}
