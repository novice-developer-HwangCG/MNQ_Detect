#include "motor_control.h"
#include "nuri_config.h"
#include "nuri_uart.h"

#include <math.h>
#include <stddef.h>
#include "pico/time.h"

typedef enum {
    MOTOR_STATE_DISABLED = 0,
    MOTOR_STATE_ENABLING,
    MOTOR_STATE_READY,
    MOTOR_STATE_WAIT_START_D9,
    MOTOR_STATE_MOVING,
    MOTOR_STATE_WAIT_VERIFY_D9,
    MOTOR_STATE_SAFE_STOP_RAMP
} motor_state_t;

typedef struct {
    motor_move_kind_t kind;
    float target_deg;
    float tol_deg;
    float arrive_s;
    bool allow_outside_limits;     // RST=true, 일반 UP/DOWN=false
    uint8_t correction_count;
    uint32_t wait_d9_seq;
    uint32_t phase_start_ms;
    uint32_t settle_deadline_ms;
} motor_motion_t;

static motor_state_t motor_state = MOTOR_STATE_DISABLED;
static motor_motion_t motor_motion = {0};
static motor_move_kind_t motor_last_completed = MOTOR_MOVE_NONE;

static uint32_t motor_enable_ready_ms = 0u;
static uint32_t motor_safe_stop_off_ms = 0u;

static bool motor_on_state = false;
static bool comm_hold_done = false;

static bool auto_detect_only_requested = false;  // 시작 각도 코드 80: 시제 기본 FULL
// 각도 0에서도 수동 DOWN은 마지막 유효 FULL 목표를 사용, 부팅 시에는 시제 기본 목표 사용
static uint8_t configured_angle_set = ANGLE_SET_MODEL_DEFAULT;
static float configured_down_deg = NORMAL_DOWN_DEG;
static uint32_t configured_down_wait_ms = DEFAULT_DOWN_WAIT_MS;
static uint8_t configured_move_time_ticks = DEFAULT_MOVE_TIME_TICKS;
// DOWN 접수 시 명령 시간을 기억, UP 또는 RST 도달 확인 후 비움
static float active_down_time_s = 0.0f;
static uint32_t active_down_wait_ms = DEFAULT_DOWN_WAIT_MS;
static float active_return_up_tol_deg = UP_TOL_DEG;

bool motor_detect_only_requested(void)
{
    return auto_detect_only_requested;
}

uint32_t motor_active_down_wait_ms(void)
{
    return active_down_wait_ms;
}

void motor_clear_completed(void)
{
    motor_last_completed = MOTOR_MOVE_NONE;
}

void motor_rearm_hold(void)
{
    comm_hold_done = false;
}

void motor_poll_feedback(void)
{
    bool waiting_for_d9 = motor_state == MOTOR_STATE_WAIT_START_D9 ||
                          motor_state == MOTOR_STATE_WAIT_VERIFY_D9;
    bool poll_d1 = motor_state == MOTOR_STATE_READY || motor_state == MOTOR_STATE_MOVING;
    nuri_poll_feedback(waiting_for_d9, motor_motion.wait_d9_seq, poll_d1);
}

static inline uint32_t motor_now_ms(void)
{
    return to_ms_since_boot(get_absolute_time());
}

static inline bool motor_time_reached(uint32_t deadline_ms)
{
    return (int32_t)(motor_now_ms() - deadline_ms) >= 0;
}

/* --------------------- motion state machine --------------------- */
// 이동각은 절대 엔코더 값이 아닌 UP 위치에서 FULL 목표까지의 차이
static float motor_half_down_target(float full_deg)
{
    const float travel_deg = full_deg - NORMAL_UP_DEG;
    if (fabsf(travel_deg) <= HALF_DOWN_THRESHOLD_DEG) {
        return full_deg;
    }
    return NORMAL_UP_DEG + travel_deg * 0.5f;
}

static bool motor_make_down_target(uint8_t angle_code, float *full_deg)
{
    if (full_deg == NULL || angle_code < ANGLE_SET_MIN_DEG || angle_code > ANGLE_SET_MODEL_DEFAULT) {
        return false;
    }

    if (angle_code == ANGLE_SET_MODEL_DEFAULT) {
        *full_deg = NORMAL_DOWN_DEG;
    }
    else {
        const float default_span = NORMAL_DOWN_DEG - NORMAL_UP_DEG;
        if (fabsf(default_span) < 0.01f) {
            return false;
        }
        *full_deg = NORMAL_UP_DEG + copysignf((float)angle_code, default_span);
    }

    const float half_deg = motor_half_down_target(*full_deg);
    return *full_deg >= MIN_LIMIT_DEG && *full_deg < MAX_LIMIT_DEG &&
           half_deg >= MIN_LIMIT_DEG && half_deg < MAX_LIMIT_DEG;
}

void motor_update_down_settings(uint8_t angle_code, uint8_t delay_ticks,
                                       uint8_t move_time_ticks)
{
    float full_deg;
    if (angle_code == ANGLE_SET_DETECT_ONLY) {
        auto_detect_only_requested = true;
    }
    else if (motor_make_down_target(angle_code, &full_deg)) {
        auto_detect_only_requested = false;
        configured_angle_set = angle_code;
        configured_down_deg = full_deg;
    }
    if (delay_ticks <= DELAY_SET_MAX_TICKS) {
        configured_down_wait_ms = (delay_ticks == 0u) ?
            DEFAULT_DOWN_WAIT_MS : (uint32_t)delay_ticks * 100u;
    }
    configured_move_time_ticks = (move_time_ticks == 0u) ? DEFAULT_MOVE_TIME_TICKS : move_time_ticks;
}

static float motor_down_time_s(float target_deg)
{
    const float travel_deg = fabsf(target_deg - NORMAL_UP_DEG);
    const float ticks = roundf(configured_move_time_ticks * travel_deg / MOTOR_MOVE_TIME_REFERENCE_DEG);
    // 모터에 보낼 하강시간을 먼저 0.1초 단위로 확정한 뒤 이 값에 상승 여유를 더함
    return fmaxf(1.0f, ticks) / 10.0f;
}

static float motor_down_tolerance(float base_tol_deg, float target_deg)
{
    // 시제 기본 목표는 기존 허용오차를 쓰고, 짧은 이동은 거리 비율로 허용오차를 줄임
    if (configured_angle_set == ANGLE_SET_MODEL_DEFAULT) {
        return base_tol_deg;
    }
    float travel = fabsf(target_deg - NORMAL_UP_DEG);
    return fminf(base_tol_deg, fmaxf(0.05f, travel * 0.25f));
}

bool motor_motion_is_busy(void)
{
    return (motor_state == MOTOR_STATE_ENABLING && motor_motion.kind != MOTOR_MOVE_NONE) ||
           motor_state == MOTOR_STATE_WAIT_START_D9 ||
           motor_state == MOTOR_STATE_MOVING ||
           motor_state == MOTOR_STATE_WAIT_VERIFY_D9;
}

static void motor_clear_motion_request(void)
{
    motor_motion.kind = MOTOR_MOVE_NONE;
    motor_motion.target_deg = 0.0f;
    motor_motion.tol_deg = 0.0f;
    motor_motion.arrive_s = 0.0f;
    motor_motion.allow_outside_limits = false;
    motor_motion.correction_count = 0u;
    motor_motion.wait_d9_seq = nuri_get_feedback()->d9_seq;
}

static void motor_begin_wait_start_d9(void)
{
    motor_motion.wait_d9_seq = nuri_get_feedback()->d9_seq;
    motor_motion.phase_start_ms = motor_now_ms();
    motor_state = MOTOR_STATE_WAIT_START_D9;
}

static motor_event_t motor_mark_failed(void)
{
    // 같은 서비스 호출에서 제어기가 시퀀스를 취소하고 현재 위치를 유지함
    comm_hold_done = false;
    return MOTOR_EVENT_FAILED;
}

static motor_event_t motor_mark_completed(void)
{
    motor_last_completed = motor_motion.kind;
    bool up_confirmed = motor_motion.kind == MOTOR_MOVE_UP || motor_motion.kind == MOTOR_MOVE_RST;
    if (up_confirmed) {
        active_down_time_s = 0.0f;
    }
    motor_clear_motion_request();
    motor_state = MOTOR_STATE_READY;
    return up_confirmed ? MOTOR_EVENT_UP_CONFIRMED : MOTOR_EVENT_NONE;
}

bool motor_take_completed(motor_move_kind_t kind)
{
    if (motor_last_completed != kind) {
        return false;
    }

    motor_last_completed = MOTOR_MOVE_NONE;
    return true;
}

static bool motor_calc_d9_move(float current_deg, float target_deg,
                               float *move_deg, bool *move_cw,
                               float *predicted_deg)
{
    if (move_deg == NULL || move_cw == NULL || predicted_deg == NULL) {
        return false;
    }

    float diff = target_deg - current_deg;

    if (diff > 0.0f) {
        *move_cw = INCREASE_CMD_CW;
        *move_deg = diff;
    }
    else {
        *move_cw = DECREASE_CMD_CW;
        *move_deg = -diff;
    }

    *predicted_deg = current_deg + diff;
    return true;
}

static motor_event_t motor_issue_position_from_latest_d9(void)
{
    const nuri_feedback_t *feedback = nuri_get_feedback();
    if (!feedback->d9_valid) {
        return motor_mark_failed();
    }

    float current = feedback->angle_deg;
    float target = motor_motion.target_deg;

    if (!motor_motion.allow_outside_limits) {
        if (current < MIN_LIMIT_DEG || current >= MAX_LIMIT_DEG ||
            target < MIN_LIMIT_DEG || target >= MAX_LIMIT_DEG) {
            return motor_mark_failed();
        }

        if (motor_motion.correction_count == 0u &&
            (motor_motion.kind == MOTOR_MOVE_DOWN ||
            motor_motion.kind == MOTOR_MOVE_HALF_DOWN) &&
            current <= UP_NORMAL_MIN_DEG) {
            return motor_mark_failed();
        }
    }

    float err = fabsf(target - current);
    if (err <= motor_motion.tol_deg) {
        return motor_mark_completed();
    }

    float move_deg = 0.0f;
    float predicted_deg = 0.0f;
    bool move_cw = false;

    if (!motor_calc_d9_move(current, target, &move_deg, &move_cw, &predicted_deg) ||
        move_deg < 0.01f) {
        return motor_mark_completed();
    }

    if (!motor_motion.allow_outside_limits &&
        (predicted_deg < MIN_LIMIT_DEG || predicted_deg >= MAX_LIMIT_DEG)) {
        return motor_mark_failed();
    }

    bool is_correction = (motor_motion.correction_count > 0u);

    float command_arrive_s = is_correction ?
        MOTOR_CORRECTION_ARRIVE_TIME_S :
        motor_motion.arrive_s;

    uint32_t extra_wait_ms = is_correction ?
        MOTOR_CORRECTION_EXTRA_WAIT_MS :
        MOTOR_MOVE_EXTRA_WAIT_MS;

    (void)nuri_command_position(MOTOR_ID, move_cw, move_deg, command_arrive_s);

    motor_motion.settle_deadline_ms = motor_now_ms() +
        (uint32_t)nuri_arrival_ticks(command_arrive_s) * 100u +
        extra_wait_ms;

    motor_state = MOTOR_STATE_MOVING;
    return MOTOR_EVENT_NONE;
}

bool motor_start_move(motor_move_kind_t kind)
{
    if (kind == MOTOR_MOVE_NONE || motor_state == MOTOR_STATE_SAFE_STOP_RAMP ||
        motor_state == MOTOR_STATE_DISABLED) {
        return false;
    }

    if (motor_motion_is_busy()) {
        return false;
    }

    motor_clear_motion_request();
    motor_motion.kind = kind;

    switch (kind) {
    case MOTOR_MOVE_UP: {
        // 선행 DOWN이 없는 첫 UP은 현재 설정된 FULL 이동각으로 시간을 계산함
        const float down_time_s = (active_down_time_s > 0.0f) ?
            active_down_time_s : motor_down_time_s(configured_down_deg);
        motor_motion.target_deg = NORMAL_UP_DEG;
        motor_motion.tol_deg = active_return_up_tol_deg;
        motor_motion.arrive_s = down_time_s + MOTOR_UP_EXTRA_S;
        motor_motion.allow_outside_limits = false;
        break;
    }

    case MOTOR_MOVE_DOWN:
        // [MOD angle/delay] 요청 시 목표/허용오차를 고정, 동작 중 설정 수신으로 변경 하지 않음
        motor_motion.target_deg = configured_down_deg;
        motor_motion.tol_deg = motor_down_tolerance(DOWN_TOL_DEG, configured_down_deg);
        motor_motion.allow_outside_limits = false;
        break;

    case MOTOR_MOVE_HALF_DOWN:
        motor_motion.target_deg = motor_half_down_target(configured_down_deg);
        motor_motion.tol_deg = motor_down_tolerance(HALF_DOWN_TOL_DEG, motor_motion.target_deg);
        motor_motion.allow_outside_limits = false;
        break;

    case MOTOR_MOVE_RST:
        motor_motion.target_deg = NORMAL_UP_DEG;
        motor_motion.tol_deg = RST_TOL_DEG;
        motor_motion.arrive_s = MOTOR_RST_ARRIVE_TIME_S;
        motor_motion.allow_outside_limits = true;
        break;

    default:
        motor_clear_motion_request();
        return false;
    }

    if (motor_state != MOTOR_STATE_READY && motor_state != MOTOR_STATE_ENABLING) {
        motor_clear_motion_request();
        return false;
    }
    // 앞선 수동 UP 등의 완료 신호를 지금 시작하는 동작의 완료로 읽지 않게 함
    motor_last_completed = MOTOR_MOVE_NONE;
    if (kind == MOTOR_MOVE_DOWN || kind == MOTOR_MOVE_HALF_DOWN) {
        active_down_wait_ms = configured_down_wait_ms;
        active_return_up_tol_deg = fminf(UP_TOL_DEG, motor_motion.tol_deg);
        motor_motion.arrive_s = motor_down_time_s(motor_motion.target_deg);
        active_down_time_s = motor_motion.arrive_s;
    }

    if (motor_state == MOTOR_STATE_READY) {
        motor_begin_wait_start_d9();
    }
    // ENABLING에서 접수한 요청은 ON 안정화가 끝난 후 D9 확인을 시작함
    return true;
}

void motor_request_enable(void)
{
    if (motor_on_state || motor_state != MOTOR_STATE_DISABLED) {
        return;
    }

    nuri_set_onoff(MOTOR_ID, true);
    motor_enable_ready_ms = motor_now_ms() + MOTOR_ENABLE_WAIT_MS;
    motor_state = MOTOR_STATE_ENABLING;
}

void motor_request_safe_stop(void)
{
    if (motor_state == MOTOR_STATE_DISABLED ||
        motor_state == MOTOR_STATE_SAFE_STOP_RAMP) {
        return;
    }

    motor_clear_motion_request();
    nuri_hold_stop(MOTOR_ID);  // 0x03, 0RPM, 0.2s
    motor_safe_stop_off_ms = motor_now_ms() + MOTOR_SAFE_STOP_RAMP_MS;
    motor_state = MOTOR_STATE_SAFE_STOP_RAMP;
}

// 반복 프레임이 같은 hold 명령을 재전송하지 않게 함
void motor_hold_position(void)
{
    if (comm_hold_done) {
        return;
    }
    if (motor_state == MOTOR_STATE_SAFE_STOP_RAMP) {
        return;
    }

    motor_clear_motion_request();

    if (motor_on_state && motor_state != MOTOR_STATE_DISABLED) {
        nuri_hold_stop(MOTOR_ID);
        motor_state = MOTOR_STATE_READY;
    }

    comm_hold_done = true;
}

motor_event_t motor_motion_service(void)
{
    uint32_t now_ms = motor_now_ms();

    switch (motor_state) {
    case MOTOR_STATE_ENABLING:
        if (motor_time_reached(motor_enable_ready_ms)) {
            motor_on_state = true;
            motor_state = MOTOR_STATE_READY;

            if (motor_motion.kind != MOTOR_MOVE_NONE) {
                motor_begin_wait_start_d9();
            }
            else {
                // 기존 코드의 제어 ON 직후 hold 동작을 유지하되 long sleep은 제거
                nuri_hold_stop(MOTOR_ID);
            }
        }
        break;

    case MOTOR_STATE_WAIT_START_D9:
        if (nuri_get_feedback()->d9_seq != motor_motion.wait_d9_seq) {
            return motor_issue_position_from_latest_d9();
        }
        else if ((uint32_t)(now_ms - motor_motion.phase_start_ms) >=
                 MOTOR_MOVE_FEEDBACK_WAIT_MS) {
            return motor_mark_failed();
        }
        break;

    case MOTOR_STATE_MOVING:
        if (motor_time_reached(motor_motion.settle_deadline_ms)) {
            motor_motion.wait_d9_seq = nuri_get_feedback()->d9_seq;
            motor_motion.phase_start_ms = now_ms;
            motor_state = MOTOR_STATE_WAIT_VERIFY_D9;
        }
        break;

    case MOTOR_STATE_WAIT_VERIFY_D9:
        if (nuri_get_feedback()->d9_seq != motor_motion.wait_d9_seq) {
            float err = fabsf(nuri_get_feedback()->angle_deg - motor_motion.target_deg);

            if (err <= motor_motion.tol_deg) {
                // 정상 도달 후 0x03을 보내지 않음, 0x02 위치제어 상태가 목표 위치를 유지
                return motor_mark_completed();
            }
            else if (motor_motion.correction_count < MOTOR_CORRECTION_COUNT) {
                motor_motion.correction_count++;
                return motor_issue_position_from_latest_d9();
            }
            else {
                return motor_mark_failed();
            }
        }
        else if ((uint32_t)(now_ms - motor_motion.phase_start_ms) >=
                 MOTOR_MOVE_FEEDBACK_WAIT_MS) {
            return motor_mark_failed();
        }
        break;

    case MOTOR_STATE_SAFE_STOP_RAMP:
        if (motor_time_reached(motor_safe_stop_off_ms)) {
            nuri_set_onoff(MOTOR_ID, false);
            motor_on_state = false;
            motor_state = MOTOR_STATE_DISABLED;
        }
        break;

    default:
        break;
    }
    return MOTOR_EVENT_NONE;
}

bool motor_is_up_position(void)
{
    const nuri_feedback_t *feedback = nuri_get_feedback();
    return feedback->d9_valid &&
           feedback->angle_deg >= UP_NORMAL_MIN_DEG &&
           feedback->angle_deg <= UP_NORMAL_MAX_DEG;
}
