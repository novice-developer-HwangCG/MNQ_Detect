#include "hit_sensor.h"
#include "nuri_config.h"

#include <stddef.h>
#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

/* 시험용 A안, 기존 nuri_config.h의 시제별 P1_SAMPLE_COUNT는 변경하지 않dma
 * P1+P2 모드만 28ms / 3ms로 시험, P2-only는 기존 5ms 유지
 * CMakeLists.txt 변경 없이 이 파일을 hit_sensor.c로 교체하여 빌드
 */
#define TEST_P1_SAMPLE_COUNT       28u
#define TEST_P2_SAMPLE_COUNT        3u
#define TEST_A_TOTAL_CHECK_US     50000u
#define TEST_A_P2_DELAY_US         5000u
#define TEST_P1_CONFIRM_US (TEST_P1_SAMPLE_COUNT * P1_SAMPLE_INTERVAL_US)
#define P1_EDGES (GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE)

//예정 시각에서 한 샘플 주기 이상 늦으면 누락된 샘플을 소급하지 않고 현재 판정을 폐기 일반적인 IRQ 지터는 허용
#define SAMPLE_MAX_LATE_US  1000u

#if P1_SAMPLE_INTERVAL_US != 1000u || P2_SAMPLE_INTERVAL_US != 1000u
#error "Sensor test requires 1ms sampling intervals"
#endif
#if P2_SAMPLE_COUNT != 5u
#error "Keep original P2-only sample count at 5"
#endif
#if TEST_A_TOTAL_CHECK_US <= TEST_P1_CONFIRM_US
#error "A total check must exceed P1 confirm time"
#endif

typedef enum {
    SIG_IDLE = 0,
    SIG_CONFIRM_P1,
    SIG_WAIT_RISE,
    SIG_WAIT_P2_DELAY,
    SIG_CONFIRM_P2,
    SIG_CONFIRM_P2_ONLY,
    SIG_COOLDOWN
} signal_detect_state_t;

// 기존처럼 core0에서 초기화/호출, GPIO IRQ, alarm IRQ, main 사이의 공유 상태는 짧은 IRQ 임계 구역으로 보호함 ISR에서는 UART/모터/출력 호출을 하지 않음
static volatile signal_detect_state_t sig_state = SIG_IDLE;
static volatile detect_mode_t current_detect_mode = DETECT_MODE_NONE;
static volatile bool sensor_enabled = false;
static volatile alarm_id_t active_alarm = 0;
static volatile uint64_t alarm_due_us = 0;
static volatile uint64_t p1_fall_us = 0;
static volatile uint64_t sig_cooldown_start_us = 0;
static volatile uint8_t sample_count = 0;
static volatile uint8_t pending_report_channel = 0;
static volatile uint8_t pending_auto_channel = 0;

static void gpio_irq_callback(uint gpio, uint32_t events);
static int64_t sensor_alarm_callback(alarm_id_t id, void *user_data);

//아래 내부 함수는 IRQ가 비활성화된 임계 구역에서만 호출
static void signal_cancel_alarm(void)
{
    alarm_id_t id = active_alarm;
    active_alarm = 0;
    alarm_due_us = 0;
    if (id > 0) {
        (void)cancel_alarm(id);
    }
}

static void signal_clear_candidate(void)
{
    sig_state = SIG_IDLE;
    sample_count = 0;
    p1_fall_us = 0;
    sig_cooldown_start_us = 0;
}

static void signal_reset_locked(void)
{
    sensor_enabled = false;
    signal_cancel_alarm();
    signal_clear_candidate();
    pending_report_channel = 0;
    pending_auto_channel = 0;
    gpio_acknowledge_irq(DETECT_1_P1, P1_EDGES);
    gpio_acknowledge_irq(DETECT_2_P2, GPIO_IRQ_EDGE_FALL);
}

/* 새 FALL 또는 A안의 RISE에서 한 번만 새 알람 등록 fire_if_past=false는 이미 지난 시각에 콜백을 동기 실행하지 않게 하기 위함, 예약 실패 시 현재 후보를 폐기해 stale/busy 상태를 남기지 않음 */
static bool signal_schedule_alarm(uint64_t due_us)
{
    alarm_due_us = due_us;
    alarm_id_t id = add_alarm_at(from_us_since_boot(due_us),
                                sensor_alarm_callback, NULL, false);
    if (id <= 0) {
        active_alarm = 0;
        alarm_due_us = 0;
        signal_clear_candidate();
        return false;
    }
    active_alarm = id;
    return true;
}

/* 콜백에서 다음 알람을 기존 예정 시각 기준으로 예약, Pico SDK의 음수 반환값: 이전 예정 시각 기준 재예약 (누적 drift 억제) */
static int64_t signal_alarm_next(uint64_t due_us)
{
    uint64_t previous_due = alarm_due_us;
    if (due_us <= previous_due || due_us <= time_us_64()) {
        active_alarm = 0;
        alarm_due_us = 0;
        signal_clear_candidate();
        return 0;
    }
    alarm_due_us = due_us;
    return -(int64_t)(due_us - previous_due);
}

static void signal_finish(uint8_t report_channel, uint8_t auto_channel,
                          uint64_t now)
{
    pending_report_channel = report_channel;
    pending_auto_channel = auto_channel;
    sig_cooldown_start_us = now;
    sig_state = SIG_COOLDOWN;
    sample_count = 0;
    active_alarm = 0;
    alarm_due_us = 0;
}

bool hit_sensor_set_mode(uint8_t mode)
{
    if (mode > DETECT_MODE_P2_ONLY) {
        mode = DETECT_MODE_NONE;
    }
    uint32_t irq = save_and_disable_interrupts();
    if (current_detect_mode == (detect_mode_t)mode) {
        restore_interrupts(irq);
        return false;
    }
    signal_reset_locked();
    current_detect_mode = (detect_mode_t)mode;
    restore_interrupts(irq);
    return true;
}

detect_mode_t hit_sensor_get_mode(void)
{
    return current_detect_mode;
}

void hit_sensor_init(void)
{
    gpio_init(LED);
    gpio_set_dir(LED, GPIO_OUT);

    gpio_init(DETECT_1_P1);
    gpio_set_dir(DETECT_1_P1, GPIO_IN);
    gpio_pull_up(DETECT_1_P1);

    gpio_init(DETECT_2_P2);
    gpio_set_dir(DETECT_2_P2, GPIO_IN);
    gpio_pull_up(DETECT_2_P2);

    uint32_t irq = save_and_disable_interrupts();
    current_detect_mode = DETECT_MODE_NONE;
    signal_reset_locked();
    gpio_set_irq_enabled_with_callback(DETECT_1_P1, P1_EDGES,
                                       true, &gpio_irq_callback);
    gpio_set_irq_enabled(DETECT_2_P2, GPIO_IRQ_EDGE_FALL, true);
    restore_interrupts(irq);
}

static void gpio_irq_callback(uint gpio, uint32_t events)
{
    uint32_t irq = save_and_disable_interrupts();
    uint64_t now = time_us_64();

    if (!sensor_enabled || current_detect_mode == DETECT_MODE_NONE) {
        goto done;
    }

    if (gpio == DETECT_1_P1 && current_detect_mode == DETECT_MODE_P1_P2) {
        if (sig_state == SIG_IDLE) {
            // RISE+FALL이 동시에 pending이면 순서를 알 수 없어 후보 폐기
            if ((events & P1_EDGES) == GPIO_IRQ_EDGE_FALL &&
                gpio_get(DETECT_1_P1) == 0) {
                p1_fall_us = now;
                sample_count = 0;
                sig_state = SIG_CONFIRM_P1;
                (void)signal_schedule_alarm(now + P1_SAMPLE_INTERVAL_US);
            }
        }
        else if (sig_state == SIG_CONFIRM_P1) {
            // 28회 통과 전에는 짧은 RISE 및 재차 FALL도 노이즈
            if (events & P1_EDGES) {
                signal_cancel_alarm();
                signal_clear_candidate();
            }
        }
        else if (sig_state == SIG_WAIT_RISE && (events & GPIO_IRQ_EDGE_RISE)) {
            // 최초 28ms 검증 성공 후 첫 RISE만 P2 기준 시각에 반영
            uint64_t deadline = p1_fall_us + TEST_A_TOTAL_CHECK_US;
            uint64_t base = now < deadline ? now : deadline;
            signal_cancel_alarm();
            sig_state = SIG_WAIT_P2_DELAY;
            (void)signal_schedule_alarm(base + TEST_A_P2_DELAY_US +
                                        P2_SAMPLE_INTERVAL_US);
        }
        //28회 통과 후 새 FALL은 무시, P2 판정/쿨다운 중 재시작하지 않음
    }
    else if (gpio == DETECT_2_P2 &&
             current_detect_mode == DETECT_MODE_P2_ONLY &&
             sig_state == SIG_IDLE && (events & GPIO_IRQ_EDGE_FALL)) {
        // 기존 P2-only: FALL 시작, 1ms x 5회, HIGH면 취소
        sample_count = 0;
        sig_state = SIG_CONFIRM_P2_ONLY;
        (void)signal_schedule_alarm(now + P2_SAMPLE_INTERVAL_US);
    }
    // 조합 모드의 P2 FALL은 판정에 필요하지 안믛ㅇㅁ GPIO 샘플만 사용
done:
    restore_interrupts(irq);
}

static int64_t sensor_alarm_callback(alarm_id_t id, void *user_data)
{
    (void)user_data;
    uint32_t irq = save_and_disable_interrupts();
    int64_t result = 0;

    // 취소 후 남은 이전 알람이 새로운 후보를 건드리지 못하도록 막기
    if (id != active_alarm || id <= 0) {
        goto done;
    }
    if (!sensor_enabled || current_detect_mode == DETECT_MODE_NONE) {
        goto abort_candidate;
    }

    uint64_t now = time_us_64();
    uint64_t due = alarm_due_us;
    // 샘플 누락 시 연속으로 읽어서 1ms 확인으로 간주하지 않음
    if (now < due || now - due >= SAMPLE_MAX_LATE_US) {
        goto abort_candidate;
    }

    switch (sig_state) {
    case SIG_CONFIRM_P1:
        // GPIO IRQ가 아직 실행되지 않았어도 pending edge가 있으면 노이즈 처리
        if (gpio_get(DETECT_1_P1) != 0 ||
            (gpio_get_irq_event_mask(DETECT_1_P1) & P1_EDGES)) {
            // pending RISE/FALL이 새 후보를 즉시 시작하지 않도록 소비함
            gpio_acknowledge_irq(DETECT_1_P1, P1_EDGES);
            goto abort_candidate;
        }
        if (++sample_count < TEST_P1_SAMPLE_COUNT) {
            result = signal_alarm_next(due + P1_SAMPLE_INTERVAL_US);
            break;
        }
        // 28번째 LOW 확인 완료, 이후 P1은 유효하며 새 FALL로 취소하지 않음
        sample_count = 0;
        sig_state = SIG_WAIT_RISE;
        result = signal_alarm_next(p1_fall_us + TEST_A_TOTAL_CHECK_US);
        break;

    case SIG_WAIT_RISE:
        // 최초 FALL + 50ms: RISE가 없어도 유효 P1으로 인정
        sig_state = SIG_WAIT_P2_DELAY;
        result = signal_alarm_next(p1_fall_us + TEST_A_TOTAL_CHECK_US +
                                   TEST_A_P2_DELAY_US + P2_SAMPLE_INTERVAL_US);
        break;

    case SIG_WAIT_P2_DELAY:
        // 예약 시각은 delay 완료 + 1ms: 첫 P2 샘플을 여기서 읽rl
        sig_state = SIG_CONFIRM_P2;
        /* fall through */
    case SIG_CONFIRM_P2:
        if (gpio_get(DETECT_2_P2) != 0) {
            signal_finish(1u, 1u, now);   // Non-CRI
        }
        else if (++sample_count >= TEST_P2_SAMPLE_COUNT) {
            signal_finish(2u, 2u, now);   // CRI
        }
        else {
            result = signal_alarm_next(due + P2_SAMPLE_INTERVAL_US);
        }
        break;

    case SIG_CONFIRM_P2_ONLY:
        if (gpio_get(DETECT_2_P2) != 0) {
            goto abort_candidate;
        }
        if (++sample_count >= P2_SAMPLE_COUNT) {
            signal_finish(3u, 2u, now);   // 기존 P2-only 결과
        }
        else {
            result = signal_alarm_next(due + P2_SAMPLE_INTERVAL_US);
        }
        break;

    default:
        goto abort_candidate;
    }
    goto done;

abort_candidate:
    active_alarm = 0;
    alarm_due_us = 0;
    signal_clear_candidate();
done:
    restore_interrupts(irq);
    return result;
}

void hit_sensor_reset(void)
{
    uint32_t irq = save_and_disable_interrupts();
    signal_reset_locked();
    restore_interrupts(irq);
}

void hit_sensor_update(bool enabled, hit_event_t *event)
{
    *event = (hit_event_t){0};
    uint32_t irq = save_and_disable_interrupts();
    if (!enabled || current_detect_mode == DETECT_MODE_NONE) {
        signal_reset_locked();
        restore_interrupts(irq);
        return;
    }

    if (!sensor_enabled) {
        // 비활성 기간의 edge로 새 감지가 시작되지 않도록 함
        gpio_acknowledge_irq(DETECT_1_P1, P1_EDGES);
        gpio_acknowledge_irq(DETECT_2_P2, GPIO_IRQ_EDGE_FALL);
        sensor_enabled = true;
    }

    // ISR은 판정만 저장하고 기존 main/controller가 한 번만 결과 소비
    if (pending_report_channel != 0u) {
        event->report_channel = pending_report_channel;
        event->auto_channel = pending_auto_channel;
        pending_report_channel = 0;
        pending_auto_channel = 0;
    }

    if (sig_state == SIG_COOLDOWN &&
        time_us_64() - sig_cooldown_start_us >= DETECT_COOLDOWN_US) {
        // 쿨다운 중 들어온 pending edge도 다음 후보에 사용하지 않음
        gpio_acknowledge_irq(DETECT_1_P1, P1_EDGES);
        gpio_acknowledge_irq(DETECT_2_P2, GPIO_IRQ_EDGE_FALL);
        signal_clear_candidate();
    }
    restore_interrupts(irq);
}
