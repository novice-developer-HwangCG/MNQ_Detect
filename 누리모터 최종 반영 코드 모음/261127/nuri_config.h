#ifndef NURI_CONFIG_H
#define NURI_CONFIG_H

// 시제별 기구 보정값과 Pico 공통 설정, 각도 단위는 도(°)
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"

#ifndef NURI_MODEL
#define NURI_MODEL 2
#endif

/* 새 시제는 이 분기에 실측 각도, 허용오차, 명령 방향을 함께 등록
 * DOWN은 angle_set=80일 때 도달할 절대각 소프트 리밋은 MIN, MAX
 * 현재 D9 각도 해석은 NM-2의 양수 영역 기준
 */
#if NURI_MODEL == 2
/* NM-2 / P05F */
#define NORMAL_UP_DEG              (86.5f)
#define NORMAL_DOWN_DEG            (162.5f)
#define MIN_LIMIT_DEG              (70.0f)
#define MAX_LIMIT_DEG              (177.5f)
#define INCREASE_CMD_CW            (true)
#define DECREASE_CMD_CW            (false)
#define P1_SAMPLE_COUNT        20u      // 1ms × 20회 = 20ms

#elif NURI_MODEL == 5
/* NM-5 / P06-2 */
#define NORMAL_UP_DEG          (135.0f)
#define NORMAL_DOWN_DEG        (55.0f)
#define MIN_LIMIT_DEG          (42.5f)
#define MAX_LIMIT_DEG          (145.0f)
#define INCREASE_CMD_CW        (false)
#define DECREASE_CMD_CW        (true)
#define P1_SAMPLE_COUNT        20u     // 1ms × 20회 = 20ms

#elif NURI_MODEL == 1
/* NM-1 / P06-1 */
#define NORMAL_UP_DEG          (132.5f)
#define NORMAL_DOWN_DEG        (50.5f)
#define MIN_LIMIT_DEG          (42.5f)
#define MAX_LIMIT_DEG          (140.0f)
#define INCREASE_CMD_CW        (false)
#define DECREASE_CMD_CW        (true)
#define P1_SAMPLE_COUNT        20u     // 1ms × 20회 = 20ms

#elif NURI_MODEL == 3
/* NM-3 / P05L */
#define NORMAL_UP_DEG          (79.5f)
#define NORMAL_DOWN_DEG        (155.5f)
#define MIN_LIMIT_DEG          (65.0f)
#define MAX_LIMIT_DEG          (167.5f)
#define INCREASE_CMD_CW        (true)
#define DECREASE_CMD_CW        (false)
#define P1_SAMPLE_COUNT        20u     // 1ms × 20회 = 20ms

#elif NURI_MODEL == 4
/* NM-4 / P06-3 
D9 절대각은 180도 경계를 기준으로 방향 값이 변경됨, nuri_uart.c에서 0~360도 제어각으로 변환하여 사용
*/
#define NORMAL_UP_DEG          (115.0f)     // 실측 up state deg, 위치 방향 CCW, down→up 이동 시 방향 값도 CCW
#define NORMAL_DOWN_DEG        (360.0f - 165.0f)    // 195°, 실측 down state deg, 위치 방향 CW, up→down 이동 시 방향 값도 CW
#define MIN_LIMIT_DEG          (105.0f)     // up state deg에서 down 방향이 아닌 반대 방향으로 움직였을 때 각도 값은 감소, 위치 방향 CCW
#define MAX_LIMIT_DEG          (360.0f - 155.0f)     // 205°, down state deg에서 up 방향이 아닌 반대 방향으로 움직였을 때 각도 값은 감소, 위치 방향 CW
#define INCREASE_CMD_CW        (true)
#define DECREASE_CMD_CW        (false)
#define P1_SAMPLE_COUNT        20u     // 1ms × 20회 = 20ms

#else
#error "Unsupported NURI_MODEL"
#endif

// 모든 시제 공통
#define UP_TOL_DEG                 (5.0f)
#define DOWN_TOL_DEG               (5.0f)
#define HALF_DOWN_TOL_DEG          (5.0f)
#define RST_TOL_DEG                (3.5f)

#define UP_NORMAL_MIN_DEG          (NORMAL_UP_DEG - RST_TOL_DEG)
#define UP_NORMAL_MAX_DEG          (NORMAL_UP_DEG + RST_TOL_DEG)

#define HALF_DOWN_THRESHOLD_DEG    (10.0f)  // FULL 이동각이 이 값 이하이면 HALF도 같은 목표 사용

// 수동·자동 공통: 85도 기준 DOWN 시간을 이동각에 비례해 0.1초 단위로 계산
#define DEFAULT_MOVE_TIME_TICKS          (10u)   // fall_set 기본 1.0초 (10틱)
#define MOVE_TIME_MAX_TICKS              (100u)  // SBC fall=0.1~10.0초
#define MOTOR_MOVE_TIME_REFERENCE_DEG    (85.0f)
#define MOTOR_UP_EXTRA_S                 (0.3f)  // UP 명령시간 = 해당 DOWN 명령시간 + 이 값

// RST 복구 이동 시간
#define MOTOR_RST_ARRIVE_TIME_S       (1.2f)

#define MOTOR_MOVE_EXTRA_WAIT_MS                (100u)
#define MOTOR_CORRECTION_ARRIVE_TIME_S          (0.3f)
#define MOTOR_CORRECTION_EXTRA_WAIT_MS          (100u)
#define MOTOR_CORRECTION_COUNT                  (1u)

// SBC -> Pico 각도 코드: 0은 자동 감지 전용, 5~79는 FULL 이동각, 80은 시제별 기본 FULL
#define ANGLE_SET_DETECT_ONLY       (0u)
#define ANGLE_SET_MIN_DEG           (5u)
#define ANGLE_SET_MODEL_DEFAULT     (80u)
#define DEFAULT_DOWN_WAIT_MS        (500u)  // delay_set 기본 0.5초
#define DELAY_SET_MAX_TICKS         (30u)   // 1 tick = 100ms, 최대 3초

// 보드 배선, UART 포맷 및 클럭

#define LED             PICO_DEFAULT_LED_PIN

// --------------------- MOTOR UART 0 ---------------------
#define UART_TX_PIN_MOTOR              (0)
#define UART_RX_PIN_MOTOR              (1)

#define UART_ID_MOTOR                  (uart0)
#define MOTOR_BAUD_RATE                (9600)

#define MOTOR_ID                       0x00     // 공장 초기 값

// --------------------- SBC UART 1 ---------------------
#define UART_TX_PIN_SBC                (8)
#define UART_RX_PIN_SBC                (9)

#define UART_ID_SBC                    (uart1)
#define SBC_BAUD_RATE                  (115200)

// --------------------- Detect Sensor ---------------------
#define DETECT_1_P1        19
#define DETECT_2_P2        20
//#define DETECT_3        21
//#define GAIN               14  // gain_pwm 기능 제거, 핀 지정만 주석으로 보존

#define DATA_BITS                       (8)
#define STOP_BITS                       (1)
#define PARITY                          (UART_PARITY_NONE)

#define PICO_SYS_CLK_kHz                (125000)            // 125000 kHz
#define PICO_SYS_CLK                    (125000000)

// 피드백 · 이동 판정 주기

#define MOTOR_TELEMETRY_INTERVAL_MS       (100u)  // SBC로 "hit, angle, current" 송신 주기
#define MOTOR_D9_POLL_INTERVAL_MS         (100u)  // 절대각 갱신 주기
#define MOTOR_D1_POLL_INTERVAL_MS         (150u)  // 이동 중 D1 피드백 주기
#define MOTOR_D1_STALE_MS                 (500u)  // 전류값 유효시간
#define MOTOR_FEEDBACK_TIMEOUT_MS         (35u)   // D9/D1 응답 1회 대기 한도
#define MOTOR_ENABLE_WAIT_MS              (120u)  // 제어 ON 후 안정화 시간
#define MOTOR_MOVE_FEEDBACK_WAIT_MS       (500u)  // 시작/검증 D9 피드백 대기 한도

// 센서 샘플링 · 재감지 대기

#define P1_SAMPLE_INTERVAL_US  1000u      // P1 FALL 이후 1ms 간격으로 LOW 확인
#define P1_CONFIRM_US          (P1_SAMPLE_INTERVAL_US * P1_SAMPLE_COUNT)
#define P1_P2_DELAY_US         40000u     // P1 시제별 P1 LOW 확인 완료 후 P2 판정 시작까지 40ms 대기
#define P2_SAMPLE_INTERVAL_US  1000u      // P2 확인 시작 후 1ms 간격으로 LOW 확인
#define P2_SAMPLE_COUNT        5u         // 1ms x 5회 = 약 5ms LOW 확인
#define P2_CONFIRM_US          (P2_SAMPLE_INTERVAL_US * P2_SAMPLE_COUNT)
#define DETECT_COOLDOWN_US     200000u    // 유효 판정 직후 200ms 중복 감지 방지

#endif
