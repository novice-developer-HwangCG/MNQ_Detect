#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

#include "hit_sensor.h"
#include "mnq_controller.h"
#include "motor_control.h"
#include "nuri_config.h"
#include "nuri_uart.h"
#include "sbc_uart.h"

static void start_signal(void)
{
    gpio_put(LED, 1);
    sleep_ms(1000);
    gpio_put(LED, 0);
}

int main(void)
{
    set_sys_clock_khz(PICO_SYS_CLK_kHz, true);
    busy_wait_ms(100);

    sbc_uart_init();
    sleep_ms(10);

    nuri_uart_init();
    sleep_ms(10);

    hit_sensor_init();
    sleep_ms(10);

    start_signal();
    sleep_ms(10);

    //상대 위치제어 모드는 부팅 시 한 번만 설정
    //설정 명령은 EEPROM 반영 시간이 필요하므로 300ms를 확보
    nuri_set_position_mode(MOTOR_ID, false);   // false = 상대 위치제어 모드
    sleep_ms(300);

    // 부팅 시 SBC 수신과 무관하게 모터 제어 ON (이후 SBC/UART 단절 시 OFF하지 않음)
    motor_request_enable();
    sleep_ms(MOTOR_ENABLE_WAIT_MS);
    (void)motor_motion_service();

    while (true) {
        tight_loop_contents();

        mnq_controller_service();
        sleep_us(100);
    }

    return 0;
}
