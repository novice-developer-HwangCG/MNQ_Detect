#include "mnq_controller.h"
#include "hit_sensor.h"
#include "motor_control.h"
#include "nuri_config.h"
#include "nuri_uart.h"
#include "sbc_uart.h"

#include "pico/stdlib.h"
#include "hardware/gpio.h"

static bool control_signal = false;

static uint8_t cur_cri_set = 0;
static uint8_t cri_hit_count = 0;

static uint8_t cur_non_cri_set = 0;
static uint8_t non_cri_hit_count = 0;

static int hit_channel = 0;
static int pending_auto_hit_channel = 0; // 자동 HALF/FULL 판단용

static uint8_t prev_motor_ctrl = 0xFF;

static uint8_t cur_mnq_rst_cmd = 0;
static bool rst_move_pending = false;  // SBC의 1프레임 RST 펄스는 진행 중인 동작이 끝난 후 처리

static uint8_t current_motor_mode = 0;

// STOP이 한 번이라도 들어오면 해제 후에도 자동 재이동하지 않음
// RST 명령을 받아야 이동 래치가 해제
static bool emergency_stop_active = false;
static bool stop_hold_latched = false;

static absolute_time_t motor_timer_start_time;

typedef enum {
    AUTO_SEQ_IDLE = 0,
    AUTO_SEQ_ENTRY_UP,     // Auto 진입 전 UP 복귀용
    AUTO_SEQ_MOVE_DOWN,
    AUTO_SEQ_WAIT_DOWN,
    AUTO_SEQ_MOVE_UP,
} auto_seq_state_t;

typedef enum {
    MANUAL_RETURN_IDLE,
    MANUAL_RETURN_NEEDED,      // 수동 DOWN 접수 후 자동 전환을 기다림
    MANUAL_RETURN_REQUESTED,   // UP 확인 전까지 반복 자동 프레임으로 재요청하지 않음
} manual_return_state_t;

static bool auto_mode_ready = false;
static auto_seq_state_t auto_seq_state = AUTO_SEQ_IDLE;
static manual_return_state_t manual_return_state = MANUAL_RETURN_IDLE;

static absolute_time_t motor_last_telemetry_time;
static bool motor_last_telemetry_time_valid = false;
static uint32_t motor_last_telemetry_d9_seq = 0;
static uint32_t motor_last_telemetry_d1_seq = 0;  // 추가
static uint8_t motor_last_telemetry_detect_mode = 0xFFu;

static bool request_move(motor_move_kind_t kind)
{
    const bool returning_up = (kind == MOTOR_MOVE_UP && auto_seq_state == AUTO_SEQ_WAIT_DOWN);
    const bool manual_return_up = (kind == MOTOR_MOVE_UP && current_motor_mode == 0u &&
                                   auto_seq_state == AUTO_SEQ_IDLE &&
                                   manual_return_state == MANUAL_RETURN_NEEDED);
    // 각도 0에서도 수동 DOWN 이후 자동 진입 UP, 예약된 자동 복귀 및 RST는 허용
    if (motor_detect_only_requested() && current_motor_mode == 0u && !returning_up && !manual_return_up &&
        kind != MOTOR_MOVE_RST) {
        return false;
    }

    if (!motor_start_move(kind)) {
        return false;
    }
    if (manual_return_up) {
        manual_return_state = MANUAL_RETURN_REQUESTED;
    }
    return true;
}

static void request_hold(void)
{
    rst_move_pending = false;
    control_signal = false;
    auto_seq_state = AUTO_SEQ_IDLE;
    hit_sensor_reset();
    motor_hold_position();
}

static void handle_link_timeout(void)
{
    control_signal = false;
    auto_mode_ready = false;
    auto_seq_state = AUTO_SEQ_IDLE;
    pending_auto_hit_channel = 0;
    cri_hit_count = 0;
    non_cri_hit_count = 0;
    stop_hold_latched = true;
    hit_sensor_reset();
    request_hold();
}

static void start_motor_timer(void)
{
    motor_timer_start_time = get_absolute_time();
}

static bool check_motor_timer(uint32_t duration_ms)
{
    int64_t diff_us = absolute_time_diff_us(motor_timer_start_time, get_absolute_time());
    return diff_us >= ((int64_t)duration_ms * 1000ll);
}

static void register_detected_hit(int report_channel, int auto_channel)
{
    // SBC에는 감지 결과를 항상 1회 전달
    hit_channel = report_channel;

    // 자동 모드에서만 모터 시나리오용 내부 카운트와 pending을 갱신, 감지 전용 모드에서는 SBC 전달만 하고 모터는 움직이지 않음
    if (motor_detect_only_requested() || current_motor_mode != 0u || stop_hold_latched ||
        emergency_stop_active) {
        pending_auto_hit_channel = 0;
        return;
    }

    if (auto_channel == 2) {
        pending_auto_hit_channel = 2;
        cri_hit_count += 1;
    }
    else if (auto_channel == 1) {
        pending_auto_hit_channel = 1;
        non_cri_hit_count += 1;
    }
    else {
        pending_auto_hit_channel = 0;
    }
}

static void service_automatic_mode(void)
{
    // 진행 중인 자동 왕복은 모드/각도 변경 후에도 먼저 복귀까지 마침
    bool skip_auto_switch = false;
    if (!auto_mode_ready && auto_seq_state == AUTO_SEQ_IDLE) {
        pending_auto_hit_channel = 0;
        hit_sensor_reset();
        control_signal = false;
        gpio_put(LED, 0);

        // 수동 DOWN 이후에는 복귀 요청에서 새 D9 각도로 UP 도달을 확인
        if (manual_return_state != MANUAL_RETURN_NEEDED && motor_is_up_position()) {
            auto_mode_ready = true;
            control_signal = true;
        }
        else {
            skip_auto_switch = true;

            if (request_move(MOTOR_MOVE_UP)) {
                auto_mode_ready = true;       // 중복 UP 요청 방지
                auto_seq_state = AUTO_SEQ_ENTRY_UP;
                skip_auto_switch = false;
            }
        }
        prev_motor_ctrl = 0;
    }

    if (!skip_auto_switch) {
        switch (auto_seq_state) {
        case AUTO_SEQ_ENTRY_UP:
            control_signal = false;
            if (motor_take_completed(MOTOR_MOVE_UP)) {
                pending_auto_hit_channel = 0;
                cri_hit_count = 0;
                non_cri_hit_count = 0;

                gpio_put(LED, 0);
                hit_sensor_reset();

                auto_seq_state = AUTO_SEQ_IDLE;
                control_signal = true;
            }
            break;
        case AUTO_SEQ_IDLE:
            control_signal = true;
            if (pending_auto_hit_channel  == 2 && cur_cri_set > 0) {
                control_signal = false;
                motor_clear_completed();
                if (cri_hit_count >= cur_cri_set) {
                    if (request_move(MOTOR_MOVE_DOWN)) {
                        pending_auto_hit_channel = 0;
                        gpio_put(LED, 1);
                        auto_seq_state = AUTO_SEQ_MOVE_DOWN;
                    }
                }
                else {
                    if (request_move(MOTOR_MOVE_HALF_DOWN)) {
                        pending_auto_hit_channel = 0;
                        gpio_put(LED, 1);
                        auto_seq_state = AUTO_SEQ_MOVE_DOWN;
                    }
                }
            }
            else if (pending_auto_hit_channel  == 1 && cur_non_cri_set > 0) {
                control_signal = false;
                motor_clear_completed();
                if (non_cri_hit_count >= cur_non_cri_set) {
                    if (request_move(MOTOR_MOVE_DOWN)) {
                        pending_auto_hit_channel = 0;
                        gpio_put(LED, 1);
                        auto_seq_state = AUTO_SEQ_MOVE_DOWN;
                    }
                }
                else {
                    if (request_move(MOTOR_MOVE_HALF_DOWN)) {
                        pending_auto_hit_channel = 0;
                        gpio_put(LED, 1);
                        auto_seq_state = AUTO_SEQ_MOVE_DOWN;
                    }
                }
            }
            break;
        case AUTO_SEQ_MOVE_DOWN: {
            control_signal = false;
            if (motor_take_completed(MOTOR_MOVE_DOWN) ||
                motor_take_completed(MOTOR_MOVE_HALF_DOWN)) {

                start_motor_timer();
                auto_seq_state = AUTO_SEQ_WAIT_DOWN;
            }
            break;
        }
        case AUTO_SEQ_WAIT_DOWN:
            control_signal = false;
            // [MOD angle/delay] DOWN 요청 때 확정한 대기 시간 사용
            if (check_motor_timer(motor_active_down_wait_ms())) {
                if (request_move(MOTOR_MOVE_UP)) {
                    auto_seq_state = AUTO_SEQ_MOVE_UP;
                }
            }
            break;
        case AUTO_SEQ_MOVE_UP:
            control_signal = false;
            if (motor_take_completed(MOTOR_MOVE_UP)) {
                if ((cur_cri_set > 0 && cri_hit_count >= cur_cri_set) ||
                    (cur_non_cri_set > 0 &&
                     non_cri_hit_count >= cur_non_cri_set)) {
                    cri_hit_count = 0;
                    non_cri_hit_count = 0;
                }
                gpio_put(LED, 0);
                hit_sensor_reset();
                auto_seq_state = AUTO_SEQ_IDLE;
                control_signal = true;
            }
            break;
        default:
            auto_seq_state = AUTO_SEQ_IDLE;
            control_signal = true;
            break;
        }
    }
    prev_motor_ctrl = 0;
}

static void service_manual_mode(void)
{
    // manual: 같은 명령이 반복 수신되어도 1회만 요청
    auto_mode_ready = false;
    hit_sensor_reset();
    auto_seq_state = AUTO_SEQ_IDLE;
    gpio_put(LED, 0);
    control_signal = false;

    if (current_motor_mode == 1u) {
        if (prev_motor_ctrl != 1 &&
            request_move(MOTOR_MOVE_UP)) {
            prev_motor_ctrl = 1;
        }
    }
    else {
        if (prev_motor_ctrl != 2 && request_move(MOTOR_MOVE_DOWN)) {
            prev_motor_ctrl = 2;
            manual_return_state = MANUAL_RETURN_NEEDED;
        }
    }
}

static void service_mode(void)
{
    if (stop_hold_latched) {
        auto_mode_ready = false;
        auto_seq_state = AUTO_SEQ_IDLE;
        pending_auto_hit_channel = 0;
        gpio_put(LED, 0);
        control_signal = (current_motor_mode == 0u && motor_detect_only_requested() &&
                          manual_return_state == MANUAL_RETURN_IDLE);
    }
    // RST/UP/DOWN 이동 중에는 새 이동 명령을 겹쳐 보내지 않기
    else if (motor_motion_is_busy()) {
        control_signal = false;
    }
    else if (current_motor_mode == 0u && auto_seq_state == AUTO_SEQ_IDLE &&
             (manual_return_state == MANUAL_RETURN_REQUESTED ||
              (motor_detect_only_requested() && manual_return_state == MANUAL_RETURN_IDLE))) {
        // 복귀가 중단되면 설정이 바뀌어도 UP 도달 확인 전까지 감지를 보류
        auto_mode_ready = false;
        pending_auto_hit_channel = 0;
        cri_hit_count = 0;
        non_cri_hit_count = 0;
        control_signal = (manual_return_state == MANUAL_RETURN_IDLE);
        prev_motor_ctrl = 0u;
    }
    else if (auto_seq_state != AUTO_SEQ_IDLE || current_motor_mode == 0u) {
        service_automatic_mode();
    }
    else if (current_motor_mode == 1u || current_motor_mode == 2u) {
        service_manual_mode();
    }
    else {
        control_signal = false;
        prev_motor_ctrl = 0xFF;
    }
}

static void handle_frame(const sbc_frame_t *frame)
{
    // 설정 수신과 현재 이동의 정지는 독립적으로 처리
    motor_update_down_settings(frame->angle_set, frame->delay_set, frame->move_time_set);
    const bool rst_requested = (frame->mnq_rst == 1u && cur_mnq_rst_cmd != 1u);
    cur_mnq_rst_cmd = frame->mnq_rst;
    current_motor_mode = frame->motor_mode;
    if (hit_sensor_set_mode(frame->detect_mode)) {
        pending_auto_hit_channel = 0;
    }

    if (frame->mnq_stop == 1u || frame->stop_seen) {
        if (!emergency_stop_active) {
            emergency_stop_active = true;
            stop_hold_latched = true;

            auto_mode_ready = false;
            control_signal = false;
            auto_seq_state = AUTO_SEQ_IDLE;
            pending_auto_hit_channel = 0;
            cri_hit_count = 0;
            non_cri_hit_count = 0;
            gpio_put(LED, 0);
            hit_sensor_reset();

            prev_motor_ctrl = 0xFF;
            motor_clear_completed();

            motor_rearm_hold();
            request_hold();
        }
        else {
            control_signal = false;
        }
        return;
    }
    emergency_stop_active = false;

    if (frame->control_enabled == 0u) {
        auto_mode_ready = false;
        control_signal = false;
        prev_motor_ctrl = 0xFF;
        auto_seq_state = AUTO_SEQ_IDLE;
        pending_auto_hit_channel = 0;
        hit_sensor_reset();

        request_hold();
        return;
    }

    motor_rearm_hold();
    motor_request_enable();
    hit_sensor_set_channel_bans(frame->channel1_off, frame->channel2_off, frame->channel3_off);
    hit_sensor_set_gain(frame->gain_pwm);

    if (frame->cri_set != cur_cri_set) {
        cur_cri_set = frame->cri_set;
        cri_hit_count = 0;
        pending_auto_hit_channel = 0;
    }

    if (frame->non_cri_set != cur_non_cri_set) {
        cur_non_cri_set = frame->non_cri_set;
        non_cri_hit_count = 0;
        pending_auto_hit_channel = 0;
    }

    if (rst_requested) {
        rst_move_pending = true;
    }
    // 자동 복귀를 포함한 기존 동작을 마친 뒤 명시적 RST를 한 번 실행
    if (rst_move_pending && auto_seq_state == AUTO_SEQ_IDLE && request_move(MOTOR_MOVE_RST)) {
        rst_move_pending = false;
        stop_hold_latched = false;
        auto_mode_ready = false;
        control_signal = false;
        auto_seq_state = AUTO_SEQ_IDLE;
        pending_auto_hit_channel = 0;
        gpio_put(LED, 0);
        hit_sensor_reset();
        motor_rearm_hold();
        prev_motor_ctrl = current_motor_mode;
        return;
    }

    service_mode();
}

static void motor_telemetry_service(void)
{
    const nuri_feedback_t *fb = nuri_get_feedback();
    absolute_time_t now = get_absolute_time();

    bool d9_changed =
        (fb->d9_seq != motor_last_telemetry_d9_seq);

    bool d1_changed =
        (fb->d1_seq != motor_last_telemetry_d1_seq);

    bool mode_changed =
        ((uint8_t)hit_sensor_get_mode() !=
         motor_last_telemetry_detect_mode);

    bool interval_due =
        !motor_last_telemetry_time_valid ||
        absolute_time_diff_us(motor_last_telemetry_time, now) >=
            ((int64_t)MOTOR_TELEMETRY_INTERVAL_MS * 1000ll);

    if (hit_channel != 0 ||
        d9_changed ||
        d1_changed ||
        mode_changed ||
        interval_due) {

        bool current_fresh = false;

        if (fb->d1.valid) {
            int64_t current_age_us =
                absolute_time_diff_us(fb->d1_update_time, now);

            current_fresh =
                current_age_us >= 0 &&
                current_age_us <=
                    ((int64_t)MOTOR_D1_STALE_MS * 1000ll);
        }

        float cur_current_a =
            current_fresh ? fb->d1.current_a : 0.0f;

        sbc_send_telemetry(hit_channel, fb->angle_deg, cur_current_a);

        hit_channel = 0;
        motor_last_telemetry_d9_seq = fb->d9_seq;
        motor_last_telemetry_d1_seq = fb->d1_seq;
        motor_last_telemetry_detect_mode =
            (uint8_t)hit_sensor_get_mode();
        motor_last_telemetry_time = now;
        motor_last_telemetry_time_valid = true;
    }
}

void mnq_controller_service(void)
{
    motor_poll_feedback();
    if (sbc_link_timed_out()) {
        handle_link_timeout();
    }

    sbc_frame_t frame;
    if (sbc_take_received_frame(&frame)) {
        handle_frame(&frame);
    }

    // 같은 루프에 도착한 STOP이 새 위치·보정 명령보다 우선
    motor_event_t motion_event = motor_motion_service();
    if (motion_event == MOTOR_EVENT_FAILED) {
        request_hold();
    }
    else if (motion_event == MOTOR_EVENT_UP_CONFIRMED) {
        manual_return_state = MANUAL_RETURN_IDLE;
    }

    hit_event_t hit;
    hit_sensor_update(control_signal, &hit);
    if (hit.report_channel != 0u) {
        register_detected_hit(hit.report_channel, hit.auto_channel);
    }
    motor_telemetry_service();
}
