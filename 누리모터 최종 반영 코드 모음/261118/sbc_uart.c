#include "sbc_uart.h"
#include "nuri_config.h"

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define UART_START_FLAG                (0xff)
#define UART_DATA_LENGTH               (14u)  // SBC -> Pico: 시작 0xFF + 데이터 14바이트
#define UART_STOP_INDEX                (9u)

static uint8_t sbc_rx_data[UART_DATA_LENGTH];
static volatile uint8_t sbc_ready_data[UART_DATA_LENGTH];
static volatile bool sbc_stop_seen;
static volatile bool sbc_frame_ready;
static bool sbc_rx_active;
static unsigned sbc_rx_count;
static bool sbc_link_established;
static absolute_time_t last_uart_time;
static const uint32_t check_uart_time_out = 5000000;

static void sbc_uart_rx_irq(void)
{
    // ISR에서는 도착한 바이트만 읽고 데이터 14바이트가 완성된 프레임만 공개함
    while (uart_is_readable(UART_ID_SBC)) {
        uint8_t byte = (uint8_t)uart_getc(UART_ID_SBC);
        if (byte == UART_START_FLAG) {
            sbc_rx_count = 0u;
            sbc_rx_active = true;
        }
        else if (sbc_rx_active) {
            sbc_rx_data[sbc_rx_count++] = byte;
            if (sbc_rx_count == UART_DATA_LENGTH) {
                if (sbc_rx_data[UART_STOP_INDEX] == 1u) {
                    sbc_stop_seen = true;
                }
                for (uint i = 0u; i < UART_DATA_LENGTH; ++i) {
                    sbc_ready_data[i] = sbc_rx_data[i];
                }
                sbc_frame_ready = true;
                sbc_rx_active = false;
            }
        }
    }
}

void sbc_uart_init(void)
{
    gpio_set_function(UART_TX_PIN_SBC, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN_SBC, GPIO_FUNC_UART);

    uart_init(UART_ID_SBC, SBC_BAUD_RATE);
    uart_set_hw_flow(UART_ID_SBC, false, false);
    uart_set_format(UART_ID_SBC, DATA_BITS, STOP_BITS, PARITY);
    uart_set_fifo_enabled(UART_ID_SBC, false);

    irq_set_exclusive_handler(UART1_IRQ, sbc_uart_rx_irq);
    irq_set_enabled(UART1_IRQ, true);

    uart_set_irq_enables(UART_ID_SBC, true, false);
}

bool sbc_take_received_frame(sbc_frame_t *frame)
{
    uint32_t irq = save_and_disable_interrupts();
    if (!sbc_frame_ready) {
        restore_interrupts(irq);
        return false;
    }

    *frame = (sbc_frame_t){
        .control_enabled = sbc_ready_data[0],
        .motor_mode = sbc_ready_data[1],
        .channel1_off = sbc_ready_data[2],
        .channel2_off = sbc_ready_data[3],
        .channel3_off = sbc_ready_data[4],
        .gain_pwm = sbc_ready_data[5],
        .cri_set = sbc_ready_data[6],
        .non_cri_set = sbc_ready_data[7],
        .mnq_rst = sbc_ready_data[8],
        .mnq_stop = sbc_ready_data[UART_STOP_INDEX],
        .detect_mode = sbc_ready_data[10],
        .angle_set = sbc_ready_data[11],
        .delay_set = sbc_ready_data[12],
        .move_time_set = sbc_ready_data[13],
        .stop_seen = sbc_stop_seen,
    };
    sbc_stop_seen = false;
    sbc_frame_ready = false;
    restore_interrupts(irq);

    last_uart_time = get_absolute_time();
    sbc_link_established = true;
    return true;
}

bool sbc_link_timed_out(void)
{
    return sbc_link_established &&
           absolute_time_diff_us(last_uart_time, get_absolute_time()) >= check_uart_time_out;
}

void sbc_send_telemetry(int hit_channel, float angle_deg, float current_a)
{
    static char buffer[128];
    snprintf(buffer, sizeof(buffer), "%d, %.2f, %.2f\n", hit_channel, angle_deg, current_a);
    uart_puts(UART_ID_SBC, buffer);
}
