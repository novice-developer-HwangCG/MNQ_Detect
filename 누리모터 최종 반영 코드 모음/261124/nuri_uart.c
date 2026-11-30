#include "nuri_uart.h"
#include "nuri_config.h"

#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"

// --------------------- Control (common) ---------------------
#define MODE_POS_SPEED                  0x01
#define MODE_ACC_POS                    0x02
#define MODE_ACC_SPEED                  0x03
#define MODE_OPEN_LOOP                  0x11     // SA only

// --------------------- Motor Settings (SA) ---------------------
#define SA_MODE_SET_POS_CTRL     0x04   // 위치 제어기 설정
#define SA_MODE_SET_SPD_CTRL     0x05   // 속도 제어기 설정
#define SA_MODE_SET_ID           0x06   // ID 설정
#define SA_MODE_SET_BAUD         0x07   // 통신 속도 설정
#define SA_MODE_SET_RESPTIME     0x08   // 통신 응답시간 설정
#define SA_MODE_SET_EXT_RATIO    0x09   // 외부 감속비 설정
#define SA_MODE_SET_ONOFF        0x0A   // 제어 On/Off 설정
#define SA_MODE_SET_POSMODE      0x0B   // 위치제어 모드 설정 (0x00 절대, 0x01 상대)
#define SA_MODE_RESET_POS        0x0C   // 위치 초기화
#define SA_MODE_RESET_FACTORY    0x0D   // 공장 초기화

// --------------------- Motor Feedback Requests (SA) ---------------------
#define SA_REQ_PING         0xA0   // Ping 요청
#define SA_REQ_POS          0xA1   // 위치 피드백 요청
#define SA_REQ_SPD          0xA2   // 속도 피드백 요청
#define SA_REQ_POS_CTRL     0xA3   // 위치 제어기 피드백 요청
#define SA_REQ_SPD_CTRL     0xA4   // 속도 제어기 피드백 요청
#define SA_REQ_RESP_TIME    0xA5   // 통신 응답시간 피드백 요청
#define SA_REQ_EXT_RATIO    0xA6   // 외부 감속비 피드백 요청
#define SA_REQ_ONOFF        0xA7   // 제어 On/Off 피드백 요청
#define SA_REQ_POSMODE      0xA8   // 위치제어 모드 피드백 요청
#define SA_REQ_ABS_ENC      0xA9   // 절대 엔코더 피드백 요청
#define SA_REQ_FIRMWARE     0xCD   // 펌웨어 버전 요청

// --------------------- Motor Feedback Responses (SA) ---------------------
#define SA_FEED_PING        0xD0    // ping 응답
#define SA_FEED_POS         0xD1    // 위치 피드백 응답
#define SA_FEED_SPD         0xD2    // 속도 피드백 응답
#define SA_FEED_POS_CTRL    0xD3    // 위치 제어기 피드백 응답
#define SA_FEED_SPD_CTRL    0xD4    // 속도 제어기 피드백 응답
#define SA_FEED_RESP_TIME   0xD5    // 통신 응답시간 피드백 응답
#define SA_FEED_EXT_RATIO   0xD6    // 외부 감속비 피드백 응답
#define SA_FEED_ONOFF       0xD7    // 제어 on/off 피드백 응답
#define SA_FEED_POSMODE     0xD8    // 위치 제어 모드 피드백 응답
#define SA_FEED_ABS_ENC     0xD9    // 절대 엔코더 피드백 응답
#define SA_FEED_FIRMWARE    0xFD    // 펌웨어 버전 응답

#define MOTOR_RX_FRAME_MAX                (32u)

typedef enum {
    MOTOR_FB_NONE = 0,
    MOTOR_FB_D9,
    MOTOR_FB_D1
} motor_feedback_req_t;

static uint8_t motor_rx_frame[MOTOR_RX_FRAME_MAX];
static size_t motor_rx_idx = 0;
static size_t motor_rx_total_len = 0;
static motor_feedback_req_t motor_fb_pending = MOTOR_FB_NONE;
static absolute_time_t motor_fb_request_time;

static absolute_time_t motor_last_d9_request_time;
static bool motor_last_d9_request_valid = false;

static absolute_time_t motor_last_d1_request_time;
static bool motor_last_d1_request_valid = false;

static nuri_feedback_t feedback;

const nuri_feedback_t *nuri_get_feedback(void)
{
    return &feedback;
}

void nuri_uart_init(void)
{
    gpio_set_function(UART_TX_PIN_MOTOR, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN_MOTOR, GPIO_FUNC_UART);

    uart_init(UART_ID_MOTOR, MOTOR_BAUD_RATE);
    uart_set_hw_flow(UART_ID_MOTOR, false, false);
    uart_set_format(UART_ID_MOTOR, DATA_BITS, STOP_BITS, PARITY);
    uart_set_fifo_enabled(UART_ID_MOTOR, false);
}

static inline uint16_t clamp_u16_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return (uint16_t)lo;
    if (v > hi) return (uint16_t)hi;
    return (uint16_t)v;
}

static inline uint8_t clamp_u8_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return (uint8_t)lo;
    if (v > hi) return (uint8_t)hi;
    return (uint8_t)v;
}

static uint8_t calcChecksum(const uint8_t* frame, size_t len)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        if (i == 0 || i == 1 || i == 4) continue;
        sum += frame[i];
    }
    return (uint8_t)(~(sum & 0xFF));
}

static size_t buildFrame(uint8_t dev_id, uint8_t mode, const uint8_t* data,
                  size_t data_len, uint8_t* out, size_t out_max)
{
    size_t total = 6u + data_len;
    if (out_max < total) return 0;

    out[0] = 0xFF;
    out[1] = 0xFE;
    out[2] = dev_id;
    out[3] = (uint8_t)(1u + 1u + data_len);
    out[4] = 0x00;
    out[5] = mode;

    if (data_len > 0u && data != NULL) {
        memcpy(&out[6], data, data_len);
    }

    out[4] = calcChecksum(out, total);
    return total;
}

static void motor_send(uint8_t dev_id, uint8_t mode, const uint8_t* data,
                       size_t data_len)
{
    uint8_t frame[32];
    size_t n = buildFrame(dev_id, mode, data, data_len, frame, sizeof(frame));
    if (n == 0u) return;

    uart_write_blocking(UART_ID_MOTOR, frame, n);
}

static void motor_clear_rx(void)
{
    while (uart_is_readable(UART_ID_MOTOR)) {
        (void)uart_getc(UART_ID_MOTOR);
    }
}

// D9 절대 엔코더 각도를 모델별 제어각으로 변환
static float d9_to_signed_deg(uint8_t dir, float deg)
{
#if NURI_MODEL == 4
    // NM-4: CCW 영역은 실제 각도를 그대로 사용, CW 영역은 360도 기준 연속 각도로 변환
    if (dir == 0x01u){
        return 360.0f - deg;
    }
    return deg;
#else
    // NM-1, NM-2, NM-3, NM-5는 기존 방식 유지
    (void)dir;
    return deg;
#endif
}

// 모터의 도착시간 필드와 도달 판정 타이머가 같은 0.1초 단위를 사용
uint8_t nuri_arrival_ticks(float arrive_s)
{
    return clamp_u8_i32((int32_t)lroundf(arrive_s * 10.0f), 1, UINT8_MAX);
}

//0x02 가감속 위치: [dir(1), pos(2), arrive(1)]
int nuri_command_position(uint8_t dev_id, bool cw, float pos_deg, float arrive_s)
{
    int32_t pos_raw_i = (int32_t)lroundf(pos_deg * 100.0f);
    uint16_t pos_raw = clamp_u16_i32(pos_raw_i, 0, 65533);
    uint8_t arr_raw = nuri_arrival_ticks(arrive_s);

    uint8_t d[4];
    d[0] = (uint8_t)(cw ? 0x01 : 0x00);
    d[1] = (uint8_t)((pos_raw >> 8) & 0xFF);
    d[2] = (uint8_t)(pos_raw & 0xFF);
    d[3] = arr_raw;

    motor_send(dev_id, MODE_ACC_POS, d, sizeof(d));
    return 0;
}

//0x03 가감속 속도: [dir(1), spd(2), arrive(1)]
static int cmd_acc_speed(uint8_t dev_id, bool cw, float spd_rpm, float arrive_s)
{
    int32_t spd_raw_i = (int32_t)lroundf(spd_rpm * 10.0f);
    int32_t arr_raw_i = (int32_t)lroundf(arrive_s * 10.0f);

    uint16_t spd_raw = clamp_u16_i32(spd_raw_i, 0, 65533);
    uint8_t arr_raw = clamp_u8_i32(arr_raw_i, 1, 255);

    uint8_t d[4];
    d[0] = (uint8_t)(cw ? 0x01 : 0x00);
    d[1] = (uint8_t)((spd_raw >> 8) & 0xFF);
    d[2] = (uint8_t)(spd_raw & 0xFF);
    d[3] = arr_raw;

    motor_send(dev_id, MODE_ACC_SPEED, d, sizeof(d));
    return 0;
}

// ON/OFF: 0x00=On, 0x01=Off
void nuri_set_onoff(uint8_t dev_id, bool on)
{
    uint8_t d[1] = { (uint8_t)(on ? 0x00 : 0x01) };
    motor_send(dev_id, SA_MODE_SET_ONOFF, d, 1);
}

// 위치 초기화는 정상 운전 경로에서 사용하지 않음
void nuri_reset_position(uint8_t dev_id)
{
    uint8_t d[1] = { 0x00 };
    motor_send(dev_id, SA_MODE_RESET_POS, d, 1);
}

void nuri_set_position_mode(uint8_t dev_id, bool absolute)
{
    uint8_t d[1] = { (uint8_t)(absolute ? 0x00 : 0x01) };
    motor_send(dev_id, SA_MODE_SET_POSMODE, d, 1);
}

// 0x03은 D1 상대 위치값을 0 부근으로 초기화
// 따라서 정상 UP/DOWN/RST 완료 후에는 호출하지 않음
// 제어 ON 직후 속도 0RPM 초기화 및 이동 실패 시에만 사용
void nuri_hold_stop(uint8_t dev_id)
{
    cmd_acc_speed(dev_id, false, 0.0f, 0.2f);
    feedback.d1.valid = false;
}

/* --------------------- UART0 asynchronous feedback parser --------------------- */
static void motor_rx_reset(void)
{
    motor_rx_idx = 0u;
    motor_rx_total_len = 0u;
}

static void motor_handle_feedback_frame(const uint8_t *frame, size_t len)
{
    if (len < 6u || frame[2] != MOTOR_ID) {
        return;
    }

    if (frame[5] == SA_FEED_ABS_ENC) {
        /* FF FE ID 05 CHK D9 DIR ENC_H ENC_L */

        if (len == 9u) {
            uint8_t dir = frame[6];

            uint16_t raw =
                ((uint16_t)frame[7] << 8) | frame[8];

            float raw_deg = (float)raw / 100.0f;

#if NURI_MODEL == 4
            // NM-4 D9 방향 및 수신각 유효성 검사
            if ((dir != 0x00u && dir != 0x01u) ||
                raw > 18000u) {
                feedback.d9_valid = false;
                return;
            }
#endif

            feedback.angle_deg =
                d9_to_signed_deg(dir, raw_deg);

            feedback.d9_valid = true;
            feedback.d9_seq++;

            if (motor_fb_pending == MOTOR_FB_D9) {
                motor_fb_pending = MOTOR_FB_NONE;
            }
        }

        return;
    }

    if (frame[5] == SA_FEED_POS) {
        /* FF FE ID 08 CHK D1 DIR POS_H POS_L SPD_H SPD_L CURRENT */

        if (len == 12u) {
            uint16_t pos_raw =
                ((uint16_t)frame[7] << 8) | frame[8];

            uint16_t spd_raw =
                ((uint16_t)frame[9] << 8) | frame[10];

            feedback.d1.dir = frame[6];
            feedback.d1.pos_deg = (float)pos_raw / 100.0f;
            feedback.d1.speed_rpm = (float)spd_raw / 10.0f;
            feedback.d1.current_a = (float)frame[11] / 10.0f;
            feedback.d1.valid = true;
            feedback.d1_update_time = get_absolute_time();
            feedback.d1_seq++;

            if (motor_fb_pending == MOTOR_FB_D1) {
                motor_fb_pending = MOTOR_FB_NONE;
            }
        }
    }
}

static void motor_rx_push_byte(uint8_t b)
{
    if (motor_rx_idx == 0u) {
        if (b == 0xFFu) {
            motor_rx_frame[motor_rx_idx++] = b;
        }
        return;
    }

    if (motor_rx_idx == 1u) {
        if (b == 0xFEu) {
            motor_rx_frame[motor_rx_idx++] = b;
        }
        else if (b == 0xFFu) {
            motor_rx_frame[0] = 0xFFu;
            motor_rx_idx = 1u;
        }
        else {
            motor_rx_reset();
        }
        return;
    }

    if (motor_rx_idx >= MOTOR_RX_FRAME_MAX) {
        motor_rx_reset();
        return;
    }

    motor_rx_frame[motor_rx_idx++] = b;

    if (motor_rx_idx == 4u) {
        motor_rx_total_len = (size_t)motor_rx_frame[3] + 4u;
        if (motor_rx_total_len < 6u || motor_rx_total_len > MOTOR_RX_FRAME_MAX) {
            motor_rx_reset();
            return;
        }
    }

    if (motor_rx_total_len > 0u && motor_rx_idx >= motor_rx_total_len) {
        if (calcChecksum(motor_rx_frame, motor_rx_total_len) == motor_rx_frame[4]) {
            motor_handle_feedback_frame(motor_rx_frame, motor_rx_total_len);
        }
        motor_rx_reset();
    }
}

static bool motor_feedback_begin_request(motor_feedback_req_t req)
{
    if (motor_fb_pending != MOTOR_FB_NONE) {
        return false;
    }

    uint8_t mode = (req == MOTOR_FB_D9) ? SA_REQ_ABS_ENC : SA_REQ_POS;
    uint8_t frame[8];
    size_t n = buildFrame(MOTOR_ID, mode, NULL, 0u, frame, sizeof(frame));
    if (n == 0u) {
        return false;
    }

    motor_clear_rx();
    motor_rx_reset();
    uart_write_blocking(UART_ID_MOTOR, frame, n);

    motor_fb_pending = req;
    motor_fb_request_time = get_absolute_time();

    if (req == MOTOR_FB_D9) {
        motor_last_d9_request_time = motor_fb_request_time;
        motor_last_d9_request_valid = true;
    }
    else {
        motor_last_d1_request_time = motor_fb_request_time;
        motor_last_d1_request_valid = true;
    }

    return true;
}

static bool motor_d9_request_due(absolute_time_t now, bool waiting_for_d9, uint32_t previous_d9_seq)
{
    if (waiting_for_d9 && feedback.d9_seq == previous_d9_seq) {
        return true;
    }

    if (!motor_last_d9_request_valid) {
        return true;
    }

    return absolute_time_diff_us(motor_last_d9_request_time, now) >=
           ((int64_t)MOTOR_D9_POLL_INTERVAL_MS * 1000ll);
}

static bool motor_d1_request_due(absolute_time_t now)
{
    if (!motor_last_d1_request_valid) {
        return true;
    }

    return absolute_time_diff_us(motor_last_d1_request_time, now) >=
           ((int64_t)MOTOR_D1_POLL_INTERVAL_MS * 1000ll);
}

void nuri_poll_feedback(bool waiting_for_d9, uint32_t previous_d9_seq, bool poll_d1)
{
    while (uart_is_readable(UART_ID_MOTOR)) {
        motor_rx_push_byte(uart_getc(UART_ID_MOTOR));
    }

    absolute_time_t now = get_absolute_time();

    if (motor_fb_pending != MOTOR_FB_NONE &&
        absolute_time_diff_us(motor_fb_request_time, now) >=
            ((int64_t)MOTOR_FEEDBACK_TIMEOUT_MS * 1000ll)) {
        // 응답 1회 누락은 즉시 안전정지하지 않고, 다음 poll에서 재요청
        motor_fb_pending = MOTOR_FB_NONE;
        motor_rx_reset();
    }

    if (motor_fb_pending == MOTOR_FB_NONE) {
        if (motor_d9_request_due(now, waiting_for_d9, previous_d9_seq)) {
            (void)motor_feedback_begin_request(MOTOR_FB_D9);
        }
        else if (poll_d1 && motor_d1_request_due(now)) {
            (void)motor_feedback_begin_request(MOTOR_FB_D1);
        }
    }
}
