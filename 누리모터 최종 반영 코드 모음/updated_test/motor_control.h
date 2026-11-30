#ifndef NURI_MOTOR_CONTROL_H
#define NURI_MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTOR_MOVE_NONE = 0,
    MOTOR_MOVE_UP,
    MOTOR_MOVE_DOWN,
    MOTOR_MOVE_HALF_DOWN,
    MOTOR_MOVE_RST
} motor_move_kind_t;

typedef enum {
    MOTOR_EVENT_NONE = 0,
    MOTOR_EVENT_UP_CONFIRMED,   // UP 또는 RST 위치를 확인함
    MOTOR_EVENT_FAILED
} motor_event_t;

void motor_update_down_settings(uint8_t angle_code, uint8_t delay_ticks, uint8_t move_time_ticks);
bool motor_detect_only_requested(void);
uint32_t motor_active_down_wait_ms(void);

void motor_request_enable(void);
bool motor_start_move(motor_move_kind_t kind);
bool motor_motion_is_busy(void);
bool motor_is_up_position(void);
bool motor_take_completed(motor_move_kind_t kind);
void motor_clear_completed(void);

// 제어 실패에만 0RPM 요청(ON 유지)하며, SBC 타임아웃에는 호출하지 않음
void motor_hold_position(void);
void motor_rearm_hold(void);
void motor_poll_feedback(void);
motor_event_t motor_motion_service(void);

#endif  /* NURI_MOTOR_CONTROL_H */
