#ifndef NURI_SBC_UART_H
#define NURI_SBC_UART_H

#include <stdbool.h>
#include <stdint.h>

// 0xFF 다음 14바이트를 전송 순서대로 해석한결과값
typedef struct {
    uint8_t control_enabled;  // [0] 제어 허용
    uint8_t motor_mode;  // [1] 자동 / 수동 UP / 수동 DOWN
    uint8_t channel1_off;  // [2] 채널 1 제외
    uint8_t channel2_off;  // [3] 채널 2 제외
    uint8_t channel3_off;  // [4] 채널 3 제외
    uint8_t gain_pwm;  // [5] 감도 PWM
    uint8_t cri_set;  // [6] 기존 채널 2 카운트 설정
    uint8_t non_cri_set;  // [7] 기존 채널 1 카운트 설정
    uint8_t mnq_rst;  // [8] UP 복귀 요청
    uint8_t mnq_stop;  // [9] 정지 요청
    uint8_t detect_mode;  // [10] P1+P2 / P2 단독
    uint8_t angle_set;  // [11] 0 감지만, 5~79 이동각, 80 시제 기본
    uint8_t delay_set;  // [12] DOWN 대기, 0.1초 단위
    uint8_t move_time_set;  // [13] 80도 기준 DOWN 이동 시간, 0.1초 단위
    bool stop_seen;  // 직전 소비 이후 완성된 프레임 중 한 번이라도 STOP이 있었음
} sbc_frame_t;

void sbc_uart_init(void);
bool sbc_take_received_frame(sbc_frame_t *frame);
bool sbc_link_timed_out(void);
void sbc_send_telemetry(int hit_channel, float angle_deg, float current_a);

#endif  /* NURI_SBC_UART_H */
