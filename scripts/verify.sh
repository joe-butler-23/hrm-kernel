#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

echo "[1/5] Strict C99 firmware + QMK shim + UBSan checks..."
mkdir -p target/c_driver
gcc -std=c99 -Os -Wall -Wextra -Werror -pedantic -Wconversion \
    -Ifirmware -c firmware/hrm_kernel.c -o target/c_driver/hrm_kernel.o
size target/c_driver/hrm_kernel.o

gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic -Wconversion \
    -fsanitize=undefined -fno-sanitize-recover=all \
    -Ifirmware firmware/hrm_kernel.c firmware/hrm_cli_driver.c \
    -o target/c_driver/hrm_cli_driver_ubsan

gcc -std=c99 -Os -Wall -Wextra -Werror -pedantic -Wconversion \
    -Ifirmware -x c - -c -o target/c_driver/stage0_shim.o <<'EOF'
#include "hrm_qmk_stage0_shim.h"
#include "hrm_qmk_stage1_shim.h"
static bool dummy_try_send(const uint8_t *d, uint8_t l) { (void)d; (void)l; return true; }
uint8_t hrm_stage0_smoke(void) {
    hrm_stage0_logger_t log;
    hrm_stage0_init(&log, 1u, 0u);
    /* Disarmed at boot: edges must be dropped */
    hrm_stage0_record_matrix_edge(&log, true, 1u, 2u, true, 50u);
    if (log.count != 0u) return 99u;
    /* Physical arm lease */
    (void)hrm_stage0_toggle_capture(&log, 80u, HRM_RAW_CAPTURE_LEASE_MS);
    hrm_stage0_record_matrix_edge(&log, false, 253u, 0u, true, 90u);
    hrm_stage0_record_matrix_edge(&log, true, 1u, 2u, true, 100u);
    hrm_stage0_record_incumbent_decision(&log, true, 1u, 2u, false, 155u);
    hrm_stage0_record_matrix_edge(&log, true, 1u, 2u, false, 160u);
    hrm_matrix_pos_t mp = hrm_corne_pos_to_matrix(HRM_POS_F);
    if (mp.row != 1u || mp.col != 4u) return 98u;
    return hrm_stage0_drain(&log, dummy_try_send, 1u);
}
EOF

gcc -std=c99 -Os -Wall -Wextra -Werror -pedantic -Wconversion \
    -Ifirmware -x c - -x none target/c_driver/hrm_kernel.o -o target/c_driver/stage1_qmk_smoke <<'EOF'
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define KEY_EVENT 0u
typedef struct { uint8_t row; uint8_t col; } keypos_t;
typedef struct { keypos_t key; bool pressed; uint16_t time; uint8_t type; } keyevent_t;
typedef struct { uint8_t count; bool interrupted; } tap_t;
typedef struct { keyevent_t event; tap_t tap; } keyrecord_t;
static uint32_t mock_now_ms = 0u;
static uint32_t timer_read32(void) { return mock_now_ms; }
static void clear_weak_mods(void) {}
static uint8_t log_pos[16];
static uint8_t log_pressed[16];
static uint8_t log_tap_count[16];
static uint8_t log_len = 0u;
static void process_record(keyrecord_t *rec);
#include "hrm_corne_calibrated.h"
#define HRM_QMK_STAGE1_IMPLEMENTATION
#include "hrm_qmk_stage1_shim.h"
static void process_record(keyrecord_t *rec) {
    if (log_len < 16u) {
        log_pos[log_len] = hrm_corne_matrix_to_pos(rec->event.key.row, rec->event.key.col);
        log_pressed[log_len] = rec->event.pressed ? 1u : 0u;
        log_tap_count[log_len] = rec->tap.count;
        log_len++;
    }
}
static void feed_key(uint8_t pos, bool pressed, uint32_t ts) {
    while (mock_now_ms < ts) {
        mock_now_ms++;
        housekeeping_task_user();
    }
    hrm_matrix_pos_t mp = hrm_corne_pos_to_matrix(pos);
    keyrecord_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.event.key.row = mp.row;
    rec.event.key.col = mp.col;
    rec.event.pressed = pressed;
    rec.event.time = (uint16_t)ts;
    rec.event.type = KEY_EVENT;
    (void)pre_process_record_user(0u, &rec);
}
int main(void) {
    keyboard_post_init_user();
    feed_key(HRM_POS_F, true, 1000u);
    feed_key(HRM_POS_I, true, 1038u);
    feed_key(HRM_POS_I, false, 1102u);
    feed_key(HRM_POS_F, false, 1110u);
    for (uint32_t t = 1111u; t <= 1250u; ++t) {
        mock_now_ms = t;
        housekeeping_task_user();
    }
    if (log_len != 4u) return 1;
    if (log_pos[0] != HRM_POS_F || log_pressed[0] != 1u || log_tap_count[0] != 0u) return 2;
    if (log_pos[1] != HRM_POS_I || log_pressed[1] != 1u || log_tap_count[1] != 1u) return 3;
    if (log_pos[2] != HRM_POS_I || log_pressed[2] != 0u || log_tap_count[2] != 1u) return 4;
    if (log_pos[3] != HRM_POS_F || log_pressed[3] != 0u || log_tap_count[3] != 0u) return 5;
    suspend_wakeup_init_user();
    return 0;
}
EOF
./target/c_driver/stage1_qmk_smoke

gcc -std=c11 -Wall -Wextra -Werror -x c - -c -o target/c_driver/keycodes_check.o <<'EOF'
#include <linux/input-event-codes.h>
_Static_assert(KEY_MAX == 767 && KEY_A == 30 && KEY_S == 31 && KEY_D == 32 && KEY_F == 33, "left home");
_Static_assert(KEY_J == 36 && KEY_K == 37 && KEY_L == 38 && KEY_SEMICOLON == 39 && KEY_SLASH == 53, "right home");
_Static_assert(KEY_102ND == 86 && KEY_DELETE == 111 && KEY_LEFTMETA == 125 && KEY_RIGHTMETA == 126, "synth keys");
EOF

echo "[2/5] cargo fmt --check..."
cargo fmt --check

echo "[3/5] cargo clippy --all-targets -- -D warnings..."
cargo clippy --all-targets -- -D warnings

echo "[4/5] cargo test..."
cargo test

echo "[5/5] CLI & daemon dry-run checks..."
cargo run --quiet --bin hrm-kernel -- dp-check
cargo run --quiet --bin hrm-evdev -- --dry-run-check

echo "ALL CHECKS PASSED."
