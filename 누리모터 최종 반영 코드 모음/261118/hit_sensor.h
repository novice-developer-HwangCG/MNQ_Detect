#ifndef NURI_HIT_SENSOR_H
#define NURI_HIT_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DETECT_MODE_P1_P2 = 0,     // 기존: P1 5ms 확인 -> 40ms 뒤 P2 5ms 확인
    DETECT_MODE_P2_ONLY = 1    // 비상: P2만 5ms 확인
} detect_mode_t;

typedef struct {
    uint8_t report_channel;  // 0은 새 감지 없음
    uint8_t auto_channel;
} hit_event_t;

void hit_sensor_init(void);
bool hit_sensor_set_mode(uint8_t mode);  // 판정 방식이 달라졌으면 true
detect_mode_t hit_sensor_get_mode(void);
void hit_sensor_set_channel_bans(uint8_t ch1_off, uint8_t ch2_off, uint8_t ch3_off);
void hit_sensor_set_gain(uint8_t gain_pwm);
void hit_sensor_reset(void);
void hit_sensor_update(bool enabled, hit_event_t *event);

#endif  /* NURI_HIT_SENSOR_H */
