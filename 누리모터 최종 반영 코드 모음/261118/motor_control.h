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

// 반복 STOP/통신 단절에서는 한 번만 hold 명령을 전송
void motor_hold_position(void);
void motor_rearm_hold(void);
// 기존 감속 후 OFF 경로 SBC의 mnq_stop은 motor_hold_position()을 사용
void motor_request_safe_stop(void);

void motor_poll_feedback(void);
motor_event_t motor_motion_service(void);

#endif  /* NURI_MOTOR_CONTROL_H */
