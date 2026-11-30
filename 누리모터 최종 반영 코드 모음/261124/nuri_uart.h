#ifndef NURI_UART_H
#define NURI_UART_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/time.h"

typedef struct {
    bool valid;
    uint8_t dir;          // 0x00=CCW, 0x01=CW
    float pos_deg;        // 0.01 degree, 상대 운전 위치값
    float speed_rpm;      // 0.1 RPM
    float current_a;      // A 단위, 원본 데이터는 0.1A/LSB
} motor_pos_feedback_t;

typedef struct {
    float angle_deg;              // D9 절대각
    bool d9_valid;
    uint32_t d9_seq;
    motor_pos_feedback_t d1;      // D1 상대 위치, 속도, 전류
    uint32_t d1_seq;
    absolute_time_t d1_update_time;
} nuri_feedback_t;

void nuri_uart_init(void);
void nuri_set_position_mode(uint8_t dev_id, bool absolute);
void nuri_set_onoff(uint8_t dev_id, bool on);
void nuri_reset_position(uint8_t dev_id);
void nuri_hold_stop(uint8_t dev_id);
uint8_t nuri_arrival_ticks(float arrive_s);
int nuri_command_position(uint8_t dev_id, bool cw, float pos_deg, float arrive_s);

// UART0는 메인 루프에서만 소비, 포인터는 모듈이 보관하는 최신 피드백을 가리킴
const nuri_feedback_t *nuri_get_feedback(void);
void nuri_poll_feedback(bool waiting_for_d9, uint32_t previous_d9_seq, bool poll_d1);

#endif  /* NURI_UART_H */
