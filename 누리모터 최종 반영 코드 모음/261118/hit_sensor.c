#include "hit_sensor.h"
#include "nuri_config.h"

#include <stddef.h>
#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

#define P1_HIST_SIZE           64
#define P2_HIST_SIZE           128
#define ACTIVE_IDX_NONE        0xFFu

typedef enum {
    SIG_IDLE = 0,
    SIG_WAIT_P2_DELAY,
    SIG_CONFIRM_P2,
    SIG_CONFIRM_P2_ONLY,
    SIG_COOLDOWN
} signal_detect_state_t;

typedef struct {
    uint32_t start_us;      // active-low 시작: FALL 시각
    uint32_t end_us;        // active-low 종료: RISE 시각
    uint32_t width_us;      // end_us - start_us
    uint32_t start_seq;
    uint32_t end_seq;
    bool valid;
    bool ended;
} active_low_pulse_t;

static volatile uint32_t sig_event_seq = 0;

static volatile bool     isr_p1_active = false;
static volatile uint32_t isr_p1_start_us = 0;
static volatile uint32_t isr_p1_start_seq = 0;
static volatile active_low_pulse_t isr_p1_hist[P1_HIST_SIZE];
static volatile uint8_t  isr_p1_write_idx = 0;

// P1 IRQ trace for SBC diagnostics
// active-low 기준: FALL 시 p1_irq_start_us 갱신,
// 1ms x 5회 LOW 확인 성공 시 p1_irq_end_us/width/seq 갱신
// P1 RISE 인터럽트는 사용하지 않으므로 p1_irq_rise_cnt는 0으로 유지
static volatile uint32_t p1_irq_start_us = 0;
static volatile uint32_t p1_irq_end_us = 0;
static volatile uint32_t p1_irq_width_us = 0;
static volatile uint32_t p1_irq_end_seq = 0;
static volatile uint32_t p1_irq_fall_cnt = 0;
static volatile uint32_t p1_irq_rise_cnt = 0;

// P1 FALL 이후 1ms x 5회 샘플링용 상태
static volatile bool     p1_sample_running = false;
static volatile uint8_t  p1_sample_count = 0;
static volatile uint32_t p1_sample_start_us = 0;
static volatile uint32_t p1_sample_start_seq = 0;
static volatile bool     p1_confirm_pending = false;
static volatile uint32_t p1_confirm_start_us = 0;
static volatile uint32_t p1_confirm_end_us = 0;
static volatile uint32_t p1_confirm_width_us = 0;
static volatile uint32_t p1_confirm_seq = 0;

static volatile bool     isr_p2_active = false;
static volatile uint32_t isr_p2_start_us = 0;
static volatile uint32_t isr_p2_start_seq = 0;
static volatile active_low_pulse_t isr_p2_hist[P2_HIST_SIZE];
static volatile uint8_t  isr_p2_write_idx = 0;
static volatile uint8_t  isr_p2_active_idx = ACTIVE_IDX_NONE;

static signal_detect_state_t sig_state = SIG_IDLE;
static volatile detect_mode_t current_detect_mode = DETECT_MODE_P1_P2;

// P2 단독 모드에서 FALL 발생을 main loop로 넘기기 위한 플래그
static volatile bool p2_only_fall_pending = false;
static volatile uint32_t p2_only_fall_us = 0;

static uint32_t active_p1_end_us = 0;
static uint32_t active_p1_seq = 0;
static uint32_t last_used_p1_seq = 0;
static uint32_t sig_cooldown_start_us = 0;

// P1 확인 완료 후 40ms 단순 지연 뒤, P2를 1ms x 5회 샘플링하여 5ms LOW 확인
static uint32_t p2_sample_next_us = 0;
static uint8_t  p2_sample_count = 0;

static volatile bool first_channel_ban = false;
static volatile bool second_channel_ban = false;

static const uint8_t default_gain_pwm = 0;
static uint8_t current_gain_pwm = 0;

static void gpio_irq_callback(uint gpio, uint32_t events);
static int64_t p1_sample_alarm_callback(alarm_id_t id, void *user_data);

bool hit_sensor_set_mode(uint8_t mode)
{
    if (mode > DETECT_MODE_P2_ONLY) {
        mode = DETECT_MODE_P1_P2;
    }
    if (current_detect_mode == (detect_mode_t)mode) {
        return false;
    }
    current_detect_mode = (detect_mode_t)mode;
    hit_sensor_reset();
    return true;
}

detect_mode_t hit_sensor_get_mode(void)
{
    return current_detect_mode;
}

void hit_sensor_set_channel_bans(uint8_t ch1_off, uint8_t ch2_off, uint8_t ch3_off)
{
    first_channel_ban = (ch1_off == 1u && ch3_off == 1u);
    second_channel_ban = (ch2_off == 1u);
}

void hit_sensor_set_gain(uint8_t gain_pwm)
{
    if (gain_pwm == current_gain_pwm) {
        return;
    }
    if (gain_pwm > 254u) {
        gain_pwm = 254u;
    }
    current_gain_pwm = gain_pwm;
    pwm_set_gpio_level(GAIN, current_gain_pwm);
}

void hit_sensor_init(void)
{
    const float pwm_freq_hz = 5000.0f;

    gpio_init(LED);
    gpio_set_dir(LED, GPIO_OUT);

    gpio_init(DETECT_1_P1);
    gpio_set_dir(DETECT_1_P1, GPIO_IN);
    gpio_pull_up(DETECT_1_P1);     // active-low: 평상시 HIGH, 감지 시 LOW

    gpio_init(DETECT_2_P2);
    gpio_set_dir(DETECT_2_P2, GPIO_IN);
    gpio_pull_up(DETECT_2_P2);     // active-low: 평상시 HIGH, 감지 시 LOW

    uint32_t now = time_us_32();
    uint32_t irq = save_and_disable_interrupts();

    sig_event_seq = 0;
    isr_p1_write_idx = 0;
    isr_p2_write_idx = 0;
    isr_p2_active_idx = ACTIVE_IDX_NONE;

    p1_irq_start_us = 0;
    p1_irq_end_us = 0;
    p1_irq_width_us = 0;
    p1_irq_end_seq = 0;
    p1_irq_fall_cnt = 0;
    p1_irq_rise_cnt = 0;
    p1_sample_running = false;
    p1_sample_count = 0;
    p1_sample_start_us = 0;
    p1_sample_start_seq = 0;
    p1_confirm_pending = false;
    p1_confirm_start_us = 0;
    p1_confirm_end_us = 0;
    p1_confirm_width_us = 0;
    p1_confirm_seq = 0;
    p2_sample_next_us = 0;
    p2_sample_count = 0;
    p2_only_fall_pending = false;
    p2_only_fall_us = 0;

    for (int i = 0; i < P1_HIST_SIZE; i++) {
        isr_p1_hist[i].start_us = 0;
        isr_p1_hist[i].end_us = 0;
        isr_p1_hist[i].width_us = 0;
        isr_p1_hist[i].start_seq = 0;
        isr_p1_hist[i].end_seq = 0;
        isr_p1_hist[i].valid = false;
        isr_p1_hist[i].ended = false;
    }

    for (int i = 0; i < P2_HIST_SIZE; i++) {
        isr_p2_hist[i].start_us = 0;
        isr_p2_hist[i].end_us = 0;
        isr_p2_hist[i].width_us = 0;
        isr_p2_hist[i].start_seq = 0;
        isr_p2_hist[i].end_seq = 0;
        isr_p2_hist[i].valid = false;
        isr_p2_hist[i].ended = false;
    }

    // 부팅/초기화 시점의 실제 핀 상태와 ISR 내부 상태를 맞춤
    isr_p1_active = (gpio_get(DETECT_1_P1) == 0);
    if (isr_p1_active) {
        isr_p1_start_us = now;
        isr_p1_start_seq = ++sig_event_seq;
    }
    else {
        isr_p1_start_us = 0;
        isr_p1_start_seq = 0;
    }

    isr_p2_active = (gpio_get(DETECT_2_P2) == 0);
    if (isr_p2_active) {
        isr_p2_start_us = now;
        isr_p2_start_seq = ++sig_event_seq;

        uint8_t idx = isr_p2_write_idx;
        isr_p2_write_idx = (uint8_t)((isr_p2_write_idx + 1u) % P2_HIST_SIZE);
        isr_p2_active_idx = idx;

        isr_p2_hist[idx].start_us = now;
        isr_p2_hist[idx].end_us = 0;
        isr_p2_hist[idx].width_us = 0;
        isr_p2_hist[idx].start_seq = isr_p2_start_seq;
        isr_p2_hist[idx].end_seq = 0;
        isr_p2_hist[idx].valid = true;
        isr_p2_hist[idx].ended = false;
    }
    else {
        isr_p2_start_us = 0;
        isr_p2_start_seq = 0;
    }

    restore_interrupts(irq);

    gpio_set_irq_enabled_with_callback(DETECT_1_P1,
                                       GPIO_IRQ_EDGE_FALL,
                                       true,
                                       &gpio_irq_callback);
    gpio_set_irq_enabled(DETECT_2_P2,
                         GPIO_IRQ_EDGE_FALL,
                         true);

    // gpio_init(DETECT_3);
    // gpio_set_dir(DETECT_3, GPIO_IN);
    // gpio_pull_up(DETECT_3);
    // gpio_set_irq_enabled(DETECT_3, GPIO_IRQ_EDGE_FALL|GPIO_IRQ_EDGE_RISE, true);

    gpio_set_function(GAIN, GPIO_FUNC_PWM);
    uint gain_slice_num = pwm_gpio_to_slice_num(GAIN);

    pwm_set_wrap(gain_slice_num, 255);

    float div = (float)PICO_SYS_CLK / ((255 + 1.0f) * pwm_freq_hz);
    if (div < 1.0f) div = 1.0f;
    if (div > 255.0f) div = 255.0f;

    pwm_set_clkdiv(gain_slice_num, div);
    pwm_set_gpio_level(GAIN, 0);

    pwm_set_enabled(gain_slice_num, true);

    pwm_set_gpio_level(GAIN, default_gain_pwm);
}

static void gpio_irq_callback(uint gpio, uint32_t events)
{
    uint32_t now = time_us_32();

    if (gpio == DETECT_1_P1) {
        // active-low P1: FALL만 사용, RISE 인터럽트는 사용하지 않음
        if (events & GPIO_IRQ_EDGE_FALL) {
            p1_irq_fall_cnt++;

            // 이미 1ms x 5회 확인 중이면 새 FALL은 무시,  P1은 active-low라서 HIGH 복귀 후 다시 LOW가 될 때만 FALL이 다시 발생함
            if (!p1_sample_running && !p1_confirm_pending) {
                uint32_t seq = ++sig_event_seq;

                isr_p1_active = true;
                isr_p1_start_us = now;
                isr_p1_start_seq = seq;

                p1_sample_running = true;
                p1_sample_count = 0;
                p1_sample_start_us = now;
                p1_sample_start_seq = seq;

                // SBC 진단용: FALL을 Pico가 읽은 순간 갱신, 아직 4회 LOW 확인 전이므로 width는 0으로 초기화함
                p1_irq_start_us = now;
                p1_irq_width_us = 0;

                alarm_id_t alarm_id = add_alarm_in_us(P1_SAMPLE_INTERVAL_US,
                                                    p1_sample_alarm_callback,
                                                    NULL,
                                                    true);
                if (alarm_id < 0) {
                    // alarm 등록 실패 시 샘플링 상태가 영구 busy가 되지 않도록 해제
                    p1_sample_running = false;
                    p1_sample_count = 0;
                    isr_p1_active = false;
                }
            }
        }
    }
    else if (gpio == DETECT_2_P2) {
        // active-low P2: FALL만 사용, RISE 인터럽트는 사용하지 않음
        // 실제 channel 2 판정은 P1 확인 완료 + 40ms 뒤에 P2 핀을 1ms x 5회 샘플링하여 수행함
        if (events & GPIO_IRQ_EDGE_FALL) {
            uint32_t seq = ++sig_event_seq;
            isr_p2_start_us = now;
            isr_p2_start_seq = seq;

            if (current_detect_mode == DETECT_MODE_P2_ONLY) {
                p2_only_fall_us = now;
                p2_only_fall_pending = true;
            }

            // FALL 발생 시각만 기록, RISE를 쓰지 않으므로 pulse 폭은 계산하지 않음
            uint8_t idx = isr_p2_write_idx;
            isr_p2_write_idx = (uint8_t)((isr_p2_write_idx + 1u) % P2_HIST_SIZE);
            isr_p2_active_idx = ACTIVE_IDX_NONE;
            isr_p2_active = false;

            isr_p2_hist[idx].start_us = now;
            isr_p2_hist[idx].end_us = now;
            isr_p2_hist[idx].width_us = 0;
            isr_p2_hist[idx].start_seq = seq;
            isr_p2_hist[idx].end_seq = seq;
            isr_p2_hist[idx].valid = true;
            isr_p2_hist[idx].ended = true;
        }
    }
}

static int64_t p1_sample_alarm_callback(alarm_id_t id, void *user_data)
{
    (void)id;
    (void)user_data;

    if (!p1_sample_running) {
        return 0;
    }

    // active-low: 0이면 LOW 유지, 1이면 HIGH 복귀로 판단하여 실패
    if (gpio_get(DETECT_1_P1) != 0) {
        p1_sample_running = false;
        p1_sample_count = 0;
        isr_p1_active = false;
        return 0;
    }

    p1_sample_count++;

    if (p1_sample_count >= P1_SAMPLE_COUNT) {
        uint32_t end_us = time_us_32();
        uint32_t seq = ++sig_event_seq;
        uint32_t width_us = end_us - p1_sample_start_us;

        p1_confirm_start_us = p1_sample_start_us;
        p1_confirm_end_us = end_us;
        p1_confirm_width_us = width_us;
        p1_confirm_seq = seq;
        p1_confirm_pending = true;

        // SBC 진단용: P1이 1ms x 5회 모두 LOW였을 때만 end/width/seq 갱신
        p1_irq_end_us = end_us;
        p1_irq_width_us = width_us;
        p1_irq_end_seq = seq;

        p1_sample_running = false;
        p1_sample_count = 0;
        isr_p1_active = false;
        return 0;
    }

    return (int64_t)P1_SAMPLE_INTERVAL_US;
}

static inline bool time_after_u32(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b) > 0;
}

static inline bool time_reached_u32(uint32_t now, uint32_t target)
{
    return (int32_t)(now - target) >= 0;
}

static bool signal_take_confirmed_p1(uint32_t *start_us, uint32_t *end_us, uint32_t *width_us, uint32_t *seq)
{
    bool found = false;

    uint32_t irq = save_and_disable_interrupts();

    if (p1_confirm_pending && time_after_u32(p1_confirm_seq, last_used_p1_seq)) {
        if (start_us) {
            *start_us = p1_confirm_start_us;
        }
        if (end_us) {
            *end_us = p1_confirm_end_us;
        }
        if (width_us) {
            *width_us = p1_confirm_width_us;
        }
        if (seq) {
            *seq = p1_confirm_seq;
        }
        p1_confirm_pending = false;
        found = true;
    }
    else if (p1_confirm_pending) {
        p1_confirm_pending = false;
    }

    restore_interrupts(irq);

    return found;
}

static void signal_clear_p1_pending(void)
{
    uint32_t irq = save_and_disable_interrupts();

    p1_sample_running = false;
    p1_sample_count = 0;
    p1_confirm_pending = false;
    isr_p1_active = false;
    last_used_p1_seq = sig_event_seq;

    restore_interrupts(irq);
}

static bool signal_take_p2_only_fall(uint32_t *fall_us)
{
    bool found = false;
    uint32_t irq = save_and_disable_interrupts();

    if (p2_only_fall_pending) {
        if (fall_us != NULL) {
            *fall_us = p2_only_fall_us;
        }
        p2_only_fall_pending = false;
        found = true;
    }

    restore_interrupts(irq);
    return found;
}

void hit_sensor_reset(void)
{
    sig_state = SIG_IDLE;
    active_p1_end_us = 0;
    active_p1_seq = 0;
    sig_cooldown_start_us = 0;
    p2_sample_next_us = 0;
    p2_sample_count = 0;

    // reset 전에 들어온 P1 부분 신호를 버림
    signal_clear_p1_pending();

    // 인터럽트에서 들어온 P2-only 부분 신호도 버림
    uint32_t irq = save_and_disable_interrupts();

    p2_only_fall_pending = false;
    p2_only_fall_us = 0;

    restore_interrupts(irq);
}

void hit_sensor_update(bool enabled, hit_event_t *event)
{
    *event = (hit_event_t){0};

    // motor stop, 수동 이동, 자동 동작 중에는 센서 판정을 하지 않음
    if (!enabled) {
        hit_sensor_reset();
        return;
    }

    // 채널 ban은 기존 P1+P2 모드에만 적용
    // 비상 P2-only 모드는 채널 ban과 무관하게 피격 여부를 확인
    if (current_detect_mode == DETECT_MODE_P1_P2 && first_channel_ban) {
        hit_sensor_reset();
        return;
    }

    uint32_t now = time_us_32();

    switch (sig_state) {
    case SIG_IDLE:
        if (current_detect_mode == DETECT_MODE_P2_ONLY) {
            uint32_t fall_us = 0;

            if (signal_take_p2_only_fall(&fall_us)) {
                p2_sample_count = 0;
                p2_sample_next_us = fall_us + P2_SAMPLE_INTERVAL_US;
                sig_state = SIG_CONFIRM_P2_ONLY;
            }
        }
        else {
            uint32_t p1_start_us = 0;
            uint32_t p1_end_us = 0;
            uint32_t p1_width_us = 0;
            uint32_t p1_seq = 0;

            if (signal_take_confirmed_p1(&p1_start_us,
                                         &p1_end_us,
                                         &p1_width_us,
                                         &p1_seq)) {
                // P1 FALL 이후 1ms 간격으로 5번 모두 LOW였던 경우만 진입
                (void)p1_start_us;
                (void)p1_width_us;

                last_used_p1_seq = p1_seq;
                active_p1_end_us = p1_end_us;
                active_p1_seq = p1_seq;
                p2_sample_count = 0;
                p2_sample_next_us = active_p1_end_us +
                                    P1_P2_DELAY_US +
                                    P2_SAMPLE_INTERVAL_US;
                sig_state = SIG_WAIT_P2_DELAY;
            }
        }
        break;

    case SIG_WAIT_P2_DELAY: {
        if (current_detect_mode != DETECT_MODE_P1_P2) {
            hit_sensor_reset();
            break;
        }

        uint32_t p2_check_start_us = active_p1_end_us + P1_P2_DELAY_US;

        // P1 LOW 확인 완료 후 40ms 단순 지연
        if (time_reached_u32(now, p2_check_start_us)) {
            p2_sample_count = 0;
            p2_sample_next_us = p2_check_start_us + P2_SAMPLE_INTERVAL_US;
            sig_state = SIG_CONFIRM_P2;
        }
        break;
    }

    case SIG_CONFIRM_P2:
        if (current_detect_mode != DETECT_MODE_P1_P2) {
            hit_sensor_reset();
            break;
        }

        if (time_reached_u32(now, p2_sample_next_us)) {
            bool p2_low = (gpio_get(DETECT_2_P2) == 0);

            if (!p2_low) {
                // P2 5ms LOW 확인 실패 -> non-critical / channel 1
                *event = (hit_event_t){.report_channel = 1, .auto_channel = 1};

                sig_cooldown_start_us = now;
                p2_sample_count = 0;
                p2_sample_next_us = 0;
                sig_state = SIG_COOLDOWN;
                break;
            }

            p2_sample_count++;

            if (p2_sample_count >= P2_SAMPLE_COUNT) {
                if (!second_channel_ban) {
                    // P2 1ms x 5회 성공 -> critical / channel 2
                    *event = (hit_event_t){.report_channel = 2, .auto_channel = 2};
                }
                else {
                    // channel 2 ban이면 기존 로직처럼 channel 1 처리
                    *event = (hit_event_t){.report_channel = 1, .auto_channel = 1};
                }

                sig_cooldown_start_us = now;
                p2_sample_count = 0;
                p2_sample_next_us = 0;
                sig_state = SIG_COOLDOWN;
            }
            else {
                p2_sample_next_us += P2_SAMPLE_INTERVAL_US;
            }
        }
        break;

    case SIG_CONFIRM_P2_ONLY:
        if (current_detect_mode != DETECT_MODE_P2_ONLY) {
            hit_sensor_reset();
            break;
        }

        if (time_reached_u32(now, p2_sample_next_us)) {
            if (gpio_get(DETECT_2_P2) != 0) {
                // 5ms 유지 전 HIGH로 복귀하면 유효 피격 X
                p2_sample_count = 0;
                p2_sample_next_us = 0;
                sig_state = SIG_IDLE;
                break;
            }

            p2_sample_count++;

            if (p2_sample_count >= P2_SAMPLE_COUNT) {
                // 외부 전달값 3 = P2-only 비상 감지
                // 자동 모드에서는 기존 critical 시나리오를 사용
                *event = (hit_event_t){.report_channel = 3, .auto_channel = 2};

                sig_cooldown_start_us = now;
                p2_sample_count = 0;
                p2_sample_next_us = 0;
                sig_state = SIG_COOLDOWN;
            }
            else {
                p2_sample_next_us += P2_SAMPLE_INTERVAL_US;
            }
        }
        break;

    case SIG_COOLDOWN:
        if ((uint32_t)(now - sig_cooldown_start_us) >= DETECT_COOLDOWN_US) {
            // 200ms 동안 들어온 P1/P2 FALL과 부분 확인 결과는 모두 무시
            hit_sensor_reset();
        }
        break;

    default:
        hit_sensor_reset();
        break;
    }
}
