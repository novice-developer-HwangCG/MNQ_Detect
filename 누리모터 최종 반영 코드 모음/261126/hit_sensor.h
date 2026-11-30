#ifndef NURI_HIT_SENSOR_H
#define NURI_HIT_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DETECT_MODE_NONE = 0,      // 감지 비활성
    DETECT_MODE_P1_P2 = 1,     // P1 LOW 확인 -> 40ms 뒤 P2 LOW 확인
    DETECT_MODE_P2_ONLY = 2    // P2 단독 5ms 확인
} detect_mode_t;

typedef struct {
    uint8_t report_channel;  // 0은 새 감지 없음
    uint8_t auto_channel;
} hit_event_t;

void hit_sensor_init(void);
bool hit_sensor_set_mode(uint8_t mode);  // 판정 방식이 달라졌으면 true
detect_mode_t hit_sensor_get_mode(void);
void hit_sensor_reset(void);
void hit_sensor_update(bool enabled, hit_event_t *event);

#endif  /* NURI_HIT_SENSOR_H */
