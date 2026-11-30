#include "sbc_uart.h"
#include "nuri_config.h"

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define UART_START_FLAG          (0xFFu)
#define UART_DATA_LENGTH         (8u)   // SBC 송신: 0xFF + 데이터 8B = 총 9B

static uint8_t sbc_rx_data[UART_DATA_LENGTH];
static volatile uint8_t sbc_ready_data[UART_DATA_LENGTH];
static volatile bool sbc_frame_ready = false;
// 10ms 주기로 같은 버퍼가 갱신되어도 1프레임 RST 펄스 유실 방지
static volatile bool sbc_rst_seen = false;
static bool sbc_rx_active = false;
static unsigned sbc_rx_count = 0u;
static bool sbc_link_established = false;
static bool sbc_timeout_notified = false;
static absolute_time_t last_uart_time;
static const uint32_t check_uart_time_out = 5000000u; // 5초

static bool sbc_frame_valid(const uint8_t *data)
{
    // 데이터에 0xFF가 나올 수 없는 현재 사양을 이용해 헤더 재동기화, 체크섬이 없는 SBC 프로토콜이므로 범위를 벗어난 프레임은 버림
    return data[0] <= 2u && data[1] <= 2u &&
           data[2] >= 1u && data[2] <= 30u &&
           data[3] >= 1u && data[3] <= 100u &&
           (data[4] == 0u || (data[4] >= 5u && data[4] <= 80u)) &&
           data[5] <= 9u && data[6] <= 9u && data[7] <= 1u;
}

static void sbc_uart_rx_irq(void)
{
    // 유효한 8B가 모두 수신된 경우에만 메인 루프에 프레임을 전달한다.
    while (uart_is_readable(UART_ID_SBC)) {
        const uint8_t byte = (uint8_t)uart_getc(UART_ID_SBC);
        if (byte == UART_START_FLAG) {
            sbc_rx_count = 0u;
            sbc_rx_active = true;
        }
        else if (sbc_rx_active) {
            sbc_rx_data[sbc_rx_count++] = byte;
            if (sbc_rx_count == UART_DATA_LENGTH) {
                if (sbc_frame_valid(sbc_rx_data)) {
                    if (sbc_rx_data[7] == 1u) {
                        sbc_rst_seen = true;
                    }
                    for (unsigned i = 0u; i < UART_DATA_LENGTH; ++i) {
                        sbc_ready_data[i] = sbc_rx_data[i];
                    }
                    sbc_frame_ready = true;
                }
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
    const uint32_t irq = save_and_disable_interrupts();
    if (!sbc_frame_ready) {
        restore_interrupts(irq);
        return false;
    }

    *frame = (sbc_frame_t){
        .motor_mode    = sbc_ready_data[0],
        .detect_mode   = sbc_ready_data[1],
        .delay_set     = sbc_ready_data[2],
        .move_time_set = sbc_ready_data[3],
        .angle_set     = sbc_ready_data[4],
        .cri_set       = sbc_ready_data[5],
        .non_cri_set   = sbc_ready_data[6],
        .mnq_rst       = sbc_rst_seen ? 1u : sbc_ready_data[7]
    };
    sbc_frame_ready = false;
    sbc_rst_seen = false;
    restore_interrupts(irq);

    last_uart_time = get_absolute_time();
    sbc_link_established = true;
    sbc_timeout_notified = false;
    return true;
}

bool sbc_link_timed_out(void)
{
    // 통신 단절 이벤트를 한 번만 전달, SBC 복구 시 다음 유효 프레임에서 해제
    if (!sbc_link_established || sbc_timeout_notified ||
        absolute_time_diff_us(last_uart_time, get_absolute_time()) < check_uart_time_out) {
        return false;
    }
    sbc_timeout_notified = true;
    return true;
}

void sbc_send_telemetry(int hit_channel, float angle_deg, float current_a)
{
    static char buffer[128];
    snprintf(buffer, sizeof(buffer), "%d, %.2f, %.2f\n", hit_channel, angle_deg, current_a);
    uart_puts(UART_ID_SBC, buffer);
}
