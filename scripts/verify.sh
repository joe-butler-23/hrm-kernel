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

mkdir -p target/c_driver/mock_qmk
cat > target/c_driver/mock_qmk/eeconfig.h <<'EOF'
#include <stdint.h>
static uint32_t mock_ee_user = 4u;
static inline uint32_t eeconfig_read_user(void) { return mock_ee_user; }
static inline void eeconfig_update_user(uint32_t v) { mock_ee_user = v; }
EOF
cat > target/c_driver/mock_qmk/raw_hid.h <<'EOF'
#include <stdint.h>
EOF
cat > target/c_driver/mock_qmk/usb_driver.h <<'EOF'
#include <stdbool.h>
#include <stdint.h>
#define TIME_IMMEDIATE 0u
typedef struct { uint8_t dummy; } usb_endpoint_in_t;
static bool mock_try_send_cb(const uint8_t *d, uint8_t n);
static inline bool usb_endpoint_in_is_inactive(usb_endpoint_in_t *ep) { (void)ep; return true; }
static inline bool usb_endpoint_in_send(usb_endpoint_in_t *ep, const uint8_t *d, uint8_t n, uint32_t t, bool z) {
    (void)ep; (void)t; (void)z; return mock_try_send_cb(d, n);
}
EOF
cat > target/c_driver/mock_qmk/usb_endpoints.h <<'EOF'
#define USB_ENDPOINT_IN_RAW 0u
#define USB_ENDPOINT_IN_COUNT 1u
EOF
cat > target/c_driver/mock_qmk/usb_device_state.h <<'EOF'
typedef enum {
    USB_DEVICE_STATE_NO_INIT = 0,
    USB_DEVICE_STATE_INIT = 1,
    USB_DEVICE_STATE_CONFIGURED = 2,
    USB_DEVICE_STATE_SUSPEND = 3
} usb_configure_state_t;
struct usb_device_state {
    usb_configure_state_t configure_state;
};
EOF

gcc -std=c99 -Os -Wall -Wextra -Werror -pedantic -Wconversion \
    -Ifirmware -Itarget/c_driver/mock_qmk -DRAW_ENABLE -DHRM_STAGE1_STATS_HID \
    -x c - -x none target/c_driver/hrm_kernel.o -o target/c_driver/stage1_qmk_stats_smoke <<'EOF'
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
static void process_record(keyrecord_t *rec) { (void)rec; }
static uint8_t tx_pkts[32][32];
static uint8_t tx_len = 0u;
static bool mock_try_send_cb(const uint8_t *d, uint8_t n) {
    if (n != 32u || tx_len >= 32u) return false;
    memcpy(tx_pkts[tx_len++], d, 32u);
    return true;
}
#include "hrm_corne_calibrated.h"
#define HRM_QMK_STAGE1_IMPLEMENTATION
#include "hrm_qmk_stage1_shim.h"
usb_endpoint_in_t usb_endpoints_in[USB_ENDPOINT_IN_COUNT];
static void step_to(uint32_t ts) {
    while (mock_now_ms < ts) {
        mock_now_ms++;
        housekeeping_task_user();
    }
}
static void feed_key(uint8_t pos, bool pressed, uint32_t ts) {
    step_to(ts);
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
    /* Clean tap J before host PING: zero packets must drain */
    feed_key(HRM_POS_J, true, 100u);
    feed_key(HRM_POS_J, false, 150u);
    step_to(6500u);
    if (tx_len != 0u) return 1;

    /* Host sends PING -> immediate PONG drains even before idle, then queued clean tap flushes */
    uint8_t ping[32];
    memset(ping, 0, sizeof(ping));
    ping[0] = HRM_HID_MAGIC;
    ping[1] = HRM_HID_VERSION;
    ping[2] = (uint8_t)HRM_MSG_PING;
    ping[4] = 0x34u;
    ping[5] = 0x12u;
    ping[31] = hrm_crc8(ping, 31u);
    raw_hid_receive(ping, 32u);
    step_to(6502u);
    if (tx_len < 1u || tx_pkts[0][2] != (uint8_t)HRM_MSG_PONG) return 2;
    uint32_t pong_hash = (uint32_t)tx_pkts[0][8] | ((uint32_t)tx_pkts[0][9] << 8u) |
                         ((uint32_t)tx_pkts[0][10] << 16u) | ((uint32_t)tx_pkts[0][11] << 24u);
    if (pong_hash != hrm_params.param_hash) return 3;
    tx_len = 0u;

    /* Active typing: clean tap J + chord F+I hold + FalseTap on D (D tap -> Bspc -> D hold) */
    feed_key(HRM_POS_J, true, 7000u);
    feed_key(HRM_POS_J, false, 7050u);
    feed_key(HRM_POS_F, true, 7400u);
    feed_key(HRM_POS_I, true, 7438u);
    feed_key(HRM_POS_I, false, 7502u);
    feed_key(HRM_POS_F, false, 7510u);
    feed_key(HRM_POS_D, true, 8000u);
    feed_key(HRM_POS_D, false, 8045u);
    feed_key(HRM_POS_BSPC, true, 8200u);
    feed_key(HRM_POS_BSPC, false, 8245u);
    feed_key(HRM_POS_D, true, 8400u);
    feed_key(HRM_POS_I, true, 8550u);
    feed_key(HRM_POS_I, false, 8620u);
    feed_key(HRM_POS_D, false, 8720u);

    /* At +4999 ms idle: ZERO stats packets may drain */
    step_to(8720u + 4999u);
    if (tx_len != 0u) return 4;

    /* At +5010 ms idle: stats packets drain with zero RAW_EDGE and scrubbed prev_pos */
    step_to(8720u + 5010u);
    if (tx_len < 3u) return 5;
    bool saw_f_hold = false;
    bool saw_d_ft = false;
    bool saw_j_delta = false;
    for (uint8_t i = 0u; i < tx_len; ++i) {
        if (hrm_crc8(tx_pkts[i], 31u) != tx_pkts[i][31]) return 6;
        uint8_t mtype = tx_pkts[i][2];
        if (mtype == (uint8_t)HRM_MSG_RAW_EDGE) return 7;
        if (mtype == (uint8_t)HRM_MSG_TELEMETRY_DECISION) {
            if (tx_pkts[i][12] != HRM_POS_OTHER) return 8; /* prev_pos scrubbed */
            if (tx_pkts[i][10] == HRM_SLOT_F && (tx_pkts[i][13] & HRM_DEC_FLAG_HOLD) != 0u) {
                saw_f_hold = true;
            }
        } else if (mtype == (uint8_t)HRM_MSG_TELEMETRY_REPAIR) {
            if (tx_pkts[i][3] == (uint8_t)HRM_OUTCOME_FALSE_TAP) {
                saw_d_ft = true;
            }
        } else if (mtype == (uint8_t)HRM_MSG_STATS_SLOT_DELTA) {
            if (tx_pkts[i][10u + HRM_SLOT_J] == 1u && tx_pkts[i][10u + HRM_SLOT_D] == 0u) {
                saw_j_delta = true;
            }
        }
    }
    if (!saw_f_hold || !saw_d_ft || !saw_j_delta) return 9;

    /* USB bus reset (USB_DEVICE_STATE_INIT) pauses flush until host re-PINGs */
    tx_len = 0u;
    struct usb_device_state rst = { USB_DEVICE_STATE_INIT };
    notify_usb_device_state_change_user(rst);
    feed_key(HRM_POS_J, true, 14000u);
    feed_key(HRM_POS_J, false, 14050u);
    step_to(19500u);
    if (tx_len != 0u) return 10;
    return 0;
}
EOF
./target/c_driver/stage1_qmk_stats_smoke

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
