#ifndef NURI_SBC_UART_H
#define NURI_SBC_UART_H

#include <stdbool.h>
#include <stdint.h>

// SBC -> Pico: 0xFF 헤더 뒤에 오는 8개 데이터 바이트
// delay_set/move_time_set은 0.1초 단위 정수(실수의 바이너리 표현이 아님)
typedef struct {
    uint8_t motor_mode;     // [0] 0=auto, 1=manual UP, 2=manual DOWN
    uint8_t detect_mode;    // [1] 0=none, 1=P1+P2, 2=P2 only
    uint8_t delay_set;      // [2] 1~30  (0.1~3.0s)
    uint8_t move_time_set;  // [3] 1~100 (0.1~10.0s) 이게 fall time이며 실제 구동 시간은 0.8~1.2로 제한, sbc에서 제한하여 보낼 것임
    uint8_t angle_set;      // [4] 0=detect only, 5..80=UP 기준 DOWN 각도
    uint8_t cri_set;        // [5] 0~9
    uint8_t non_cri_set;    // [6] 0~9
    uint8_t mnq_rst;        // [7] 0=none, 1=zero move (UP 복구)
} sbc_frame_t;

void sbc_uart_init(void);
bool sbc_take_received_frame(sbc_frame_t *frame);
bool sbc_link_timed_out(void);
void sbc_send_telemetry(int hit_channel, float angle_deg, float current_a);

#endif  /* NURI_SBC_UART_H */
