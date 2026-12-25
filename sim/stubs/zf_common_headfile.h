#ifndef _ZF_COMMON_HEADFILE_H_
#define _ZF_COMMON_HEADFILE_H_

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "zf_common_typedef.h"

#define PWM_DUTY_MAX        (10000)
#define GPIO_HIGH           (1)
#define GPIO_LOW            (0)
#define ATOM2_CH1_P33_5     (0)

typedef enum
{
    UART_0 = 0,
    UART_1 = 1,
    UART_2 = 2,
    UART_3 = 3
} uart_index_enum;

typedef enum
{
    UART1_TX_P02_2 = 0,
    UART3_TX_P15_6 = 1
} uart_tx_pin_enum;

typedef enum
{
    UART1_RX_P02_3 = 0,
    UART3_RX_P15_7 = 1
} uart_rx_pin_enum;

typedef enum
{
    P21_4 = 0,
    P20_6,
    P20_7,
    P11_2,
    P11_3
} gpio_pin_enum;

typedef enum
{
    GPI = 0,
    GPO = 1
} gpio_mode_enum;

typedef enum
{
    GPI_PULL_UP = 0,
    GPO_PUSH_PULL = 1
} gpio_dir_enum;

typedef enum
{
    TAU1201 = 1,
    GN42A   = 1,
    GN43RFA = 2
} gps_device_enum;

typedef struct
{
    uint8  state;
    uint16 latitude_degree;
    uint16 latitude_cent;
    uint16 latitude_second;
    uint16 longitude_degree;
    uint16 longitude_cent;
    uint16 longitude_second;
    int8   ns;
    int8   ew;
    float  speed;
    float  direction;
    uint8  satellite_used;
} gnss_info_struct;

/* Default mirrors libraries/zf_device/zf_device_gnss.h (UART_3 conflict guard testable).
 * Pass -DGNSS_UART=UART_1 when building the GPS-enabled SIL library. */
#ifndef GNSS_UART
#define GNSS_UART           (UART_3)
#endif
#ifndef GNSS_RX
#define GNSS_RX             (UART1_TX_P02_2)
#endif
#ifndef GNSS_TX
#define GNSS_TX             (UART1_RX_P02_3)
#endif

extern gnss_info_struct gnss;
extern uint8            gnss_flag;

uint32 system_getval_ms(void);
void   uart_init(uart_index_enum uart_n, uint32 baud, uint32 rx_pin, uint32 tx_pin);
void   uart_rx_interrupt(uart_index_enum uart_n, uint8 status);
void   uart_write_buffer(uart_index_enum uart_n, const uint8 *buff, uint32 len);
uint8  uart_query_byte(uart_index_enum uart_n, uint8 *dat);
void   gpio_init(gpio_pin_enum pin, gpio_mode_enum mode, uint8 dat, gpio_dir_enum dir);
void   gpio_set_level(gpio_pin_enum pin, uint8 dat);
uint8  gpio_get_level(gpio_pin_enum pin);
void   gnss_init(gps_device_enum dev);
uint8  gnss_data_parse(void);

#include "small_driver_uart_control.h"

#endif
