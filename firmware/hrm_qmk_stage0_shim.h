#ifndef HRM_QMK_STAGE0_SHIM_H
#define HRM_QMK_STAGE0_SHIM_H

/*
 * Stage-0 Zero-Behavior-Change Passive Switch-Edge Capture Shim for QMK 0.34.6 (Corne rev4.1 RP2040).
 *
 * Exact QMK Integration Contract (verified against QMK 0.34.6 & live corne/keymap.c):
 *   1. Hook `hrm_stage0_record_matrix_edge(...)` inside `pre_process_record_user(keycode, record)`
 *      (runs in `action_exec()` BEFORE `action_tapping_process()`) and ALWAYS return `true`!
 *   2. Encoder guard: MUST check `if (record->event.type != KEY_EVENT) return true;` because
 *      Corne rev4.1 has 4 rotary encoders that arrive with rows 252/253 (out-of-bounds for 8x7).
 *   3. Clock source: MUST pass `timer_read32()` (NOT 16-bit `record->event.time`!).
 *   4. Non-blocking USB Raw HID drain (QMK 0.34.6 ChibiOS RP2040):
 *      `raw_hid_send()` calls `usb_endpoint_in_send(..., TIME_MS2I(100), false)` which blocks
 *      up to 100ms when no host reads, and `TIME_IMMEDIATE` resets a busy queue instead of
 *      returning false. Use `usb_endpoint_in_is_inactive()` as the non-blocking guard:
 *
 *        extern usb_endpoint_in_t usb_endpoints_in[USB_ENDPOINT_IN_COUNT];
 *        static bool hrm_qmk_try_send(const uint8_t *d, uint8_t n) {
 *            usb_endpoint_in_t *ep = &usb_endpoints_in[USB_ENDPOINT_IN_RAW];
 *            if (!usb_endpoint_in_is_inactive(ep)) return false;
 *            return usb_endpoint_in_send(ep, d, n, TIME_IMMEDIATE, false);
 *        }
 *
 *      Requires `RAW_ENABLE = yes` in `rules.mk`. One report in flight, never blocks, safe
 *      with no host daemon attached. `hrm_stage0_drain` ONLY pops the ring when `try_send` is true.
 *   5. Optional 1-byte incumbent logging: inside `process_record_user(keycode, record)`, call
 *      `hrm_stage0_record_incumbent_decision(&log, is_key_event, row, col, record->tap.count == 0, timer_read32())`
 *      on mod-tap presses so the offline hindsight smoother sees QMK's exact action alongside repairs.
 *   6. Persistent `boot_epoch`: store a monotonic `uint16_t` in EEPROM/NV storage incremented in
 *      `keyboard_post_init_user()` so reboots never collide timestamps or `press_id`.
 *   7. Split transport note: right-half edges are timestamped on the master after serial split
 *      transport (~1-3ms one-sided skew); calibrate once with a simultaneous-press jig.
 */

#include <stdint.h>
#include <stdbool.h>
#include "hrm_protocol.h"
#include "hrm_kernel.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HRM_STAGE0_RING_SIZE 32u

/* Non-blocking try-send predicate: MUST return false immediately without blocking if USB IN
 * endpoint is busy or host daemon is absent; returns true ONLY when packet was accepted. */
typedef bool (*hrm_raw_hid_try_send_fn)(const uint8_t *data, uint8_t length);

/*
 * Exact Corne rev4.1 (8x7 split matrix, LAYOUT_split_3x6_3_ex2) `(row, col) -> pos_id` map.
 * Left half: rows 0..3, cols 0..6 (inner extras at [0,6], [1,6]; thumbs at [3,3..5]).
 * Right half: rows 4..7, cols 6..0 mirrored (inner extras at [4,6], [5,6]; thumbs at [7,5..3]).
 * Unwired cells map to HRM_POS_OTHER (45).
 */
static inline uint8_t hrm_corne_matrix_to_pos(uint8_t row, uint8_t col) {
    static const uint8_t LUT[8][7] = {
        /* Row 0 (Left top):  TAB, Q, W, E, R, T, L_INNER_TOP(KC_NO) */
        { HRM_POS_TAB, HRM_POS_Q, HRM_POS_W, HRM_POS_E, HRM_POS_R, HRM_POS_T, HRM_POS_OTHER },
        /* Row 1 (Left home): ESC, A, S, D, F, G, L_MO3 */
        { HRM_POS_ESC, HRM_POS_A, HRM_POS_S, HRM_POS_D, HRM_POS_F, HRM_POS_G, HRM_POS_L_MO3 },
        /* Row 2 (Left bot):  LSFT, Z, X, C, V, B, (unwired) */
        { HRM_POS_LSFT, HRM_POS_Z, HRM_POS_X, HRM_POS_C, HRM_POS_V, HRM_POS_B, HRM_POS_OTHER },
        /* Row 3 (Left thm):  [3]=L_MO2, [4]=L_MO1, [5]=L_ENT */
        { HRM_POS_OTHER, HRM_POS_OTHER, HRM_POS_OTHER, HRM_POS_L_MO2, HRM_POS_L_MO1, HRM_POS_L_ENT, HRM_POS_OTHER },
        /* Row 4 (Right top, mirrored col 0=outer..6=inner): BSPC, P, O, I, U, Y, R_MO3 */
        { HRM_POS_BSPC, HRM_POS_P, HRM_POS_O, HRM_POS_I, HRM_POS_U, HRM_POS_Y, HRM_POS_R_MO3 },
        /* Row 5 (Right home, mirrored): QUOT, SCLN, L, K, J, H, R_MO2_HOME */
        { HRM_POS_QUOT, HRM_POS_SCLN, HRM_POS_L, HRM_POS_K, HRM_POS_J, HRM_POS_H, HRM_POS_R_MO2_HOME },
        /* Row 6 (Right bot, mirrored): R_ENT, SLSH, DOT, COMM, M, N, (unwired) */
        { HRM_POS_R_ENT, HRM_POS_SLSH, HRM_POS_DOT, HRM_POS_COMM, HRM_POS_M, HRM_POS_N, HRM_POS_OTHER },
        /* Row 7 (Right thm, mirrored): [3]=R_MO2_THM, [4]=R_MO1, [5]=SPC */
        { HRM_POS_OTHER, HRM_POS_OTHER, HRM_POS_OTHER, HRM_POS_R_MO2_THM, HRM_POS_R_MO1, HRM_POS_SPC, HRM_POS_OTHER }
    };
    if (row >= 8u || col >= 7u) return HRM_POS_OTHER;
    return LUT[row][col];
}

typedef struct {
    hrm_raw_edge_t ring[HRM_STAGE0_RING_SIZE];
    uint8_t        head;
    uint8_t        tail;
    uint8_t        count;
    uint8_t        overflow_pending;
    uint16_t       boot_epoch;
    uint16_t       next_seq;
    uint32_t       next_press_id;
    uint8_t        host_ctx;
    uint8_t        arm_id;
    uint8_t        enabled;      /* Disarmed (0) at boot; armed only via physical key action */
    uint8_t        host_alive;   /* Set to 1 on Host PING/context; prevents blind USB TX when daemon absent */
    uint32_t       arm_start_ms;
    uint32_t       arm_duration_ms;
} hrm_stage0_logger_t;

static inline void hrm_stage0_init(hrm_stage0_logger_t *log, uint16_t boot_epoch, uint8_t arm_id) {
    log->head = 0u;
    log->tail = 0u;
    log->count = 0u;
    log->overflow_pending = 0u;
    log->boot_epoch = boot_epoch;
    log->next_seq = 1u;
    log->next_press_id = 1u;
    log->host_ctx = 0u;
    log->arm_id = arm_id;
    log->enabled = 0u;
    log->host_alive = 0u;
    log->arm_start_ms = 0u;
    log->arm_duration_ms = 0u;
}

static inline uint16_t hrm_stage0_capture_rem_s(const hrm_stage0_logger_t *log, uint32_t now_ms) {
    if (!log->enabled || log->arm_duration_ms == 0u) return 0u;
    const uint32_t elapsed = (uint32_t)(now_ms - log->arm_start_ms);
    if (elapsed >= log->arm_duration_ms) return 0u;
    const uint32_t rem_s = (log->arm_duration_ms - elapsed + 999u) / 1000u;
    return (rem_s > 65534u) ? (uint16_t)65534u : (uint16_t)rem_s;
}

static inline void hrm_stage0_disarm_capture(hrm_stage0_logger_t *log) {
    log->enabled = 0u;
    log->arm_duration_ms = 0u;
    log->head = 0u;
    log->tail = 0u;
    log->count = 0u;
    log->overflow_pending = 0u;
}

static inline void hrm_stage0_arm_capture(hrm_stage0_logger_t *log,
                                          uint32_t now_ms,
                                          uint32_t duration_ms) {
    if (duration_ms == 0u) {
        hrm_stage0_disarm_capture(log);
        return;
    }
    log->enabled = 1u;
    log->arm_start_ms = now_ms;
    log->arm_duration_ms = duration_ms;
}

static inline bool hrm_stage0_toggle_capture(hrm_stage0_logger_t *log,
                                             uint32_t now_ms,
                                             uint32_t duration_ms) {
    if (hrm_stage0_capture_rem_s(log, now_ms) > 0u) {
        hrm_stage0_disarm_capture(log);
        return false;
    }
    hrm_stage0_arm_capture(log, now_ms, duration_ms);
    return log->enabled != 0u;
}

static inline void hrm_stage0_record_edge(hrm_stage0_logger_t *log,
                                          uint8_t pos_id,
                                          bool pressed,
                                          uint32_t now_ms) {
    if (hrm_stage0_capture_rem_s(log, now_ms) == 0u) {
        log->enabled = 0u;
        return;
    }
    if (log->count >= HRM_STAGE0_RING_SIZE) {
        log->overflow_pending = 1u;
        /* Consume seq_id even on drop so downstream receiver sees BOTH seq gap AND overflow bit! */
        log->next_seq++;
        return;
    }
    hrm_raw_edge_t *e = &log->ring[log->head];
    e->boot_epoch = log->boot_epoch;
    e->seq_id = log->next_seq++;
    e->timestamp_ms = now_ms;
    if (pressed) {
        e->press_id = log->next_press_id++;
        if (log->next_press_id == 0u) log->next_press_id = 1u;
    } else {
        e->press_id = 0u;
    }
    e->pos_id = pos_id;
    e->edge_flags = (uint8_t)((pressed ? HRM_EDGE_FLAG_PRESSED : 0u) |
                              (log->overflow_pending ? HRM_EDGE_FLAG_OVERFLOW : 0u));
    e->host_ctx = log->host_ctx;
    e->arm_id = log->arm_id;
    log->overflow_pending = 0u;
    log->head = (uint8_t)((log->head + 1u) % HRM_STAGE0_RING_SIZE);
    log->count++;
}

/* Safe matrix entry point: filters out encoders (row >= 8 / col >= 7) automatically! */
static inline void hrm_stage0_record_matrix_edge(hrm_stage0_logger_t *log,
                                                 bool is_key_event,
                                                 uint8_t row,
                                                 uint8_t col,
                                                 bool pressed,
                                                 uint32_t now_ms) {
    if (!is_key_event || row >= 8u || col >= 7u) return;
    uint8_t pos = hrm_corne_matrix_to_pos(row, col);
    if (pos == HRM_POS_OTHER) return;
    hrm_stage0_record_edge(log, pos, pressed, now_ms);
}

/* Optional 1-byte incumbent QMK action hook (`process_record_user` on mod-tap press):
 * records whether QMK resolved Hold (`tap.count == 0`) or Tap (`tap.count > 0`) for the
 * offline hindsight smoother without changing any QMK behavior. */
static inline void hrm_stage0_record_incumbent_decision(hrm_stage0_logger_t *log,
                                                        bool is_key_event,
                                                        uint8_t row,
                                                        uint8_t col,
                                                        bool decided_hold,
                                                        uint32_t now_ms) {
    if (hrm_stage0_capture_rem_s(log, now_ms) == 0u) {
        log->enabled = 0u;
        return;
    }
    if (!is_key_event || row >= 8u || col >= 7u) return;
    uint8_t pos = hrm_corne_matrix_to_pos(row, col);
    if (pos == HRM_POS_OTHER) return;
    if (log->count >= HRM_STAGE0_RING_SIZE) {
        log->overflow_pending = 1u;
        log->next_seq++;
        return;
    }
    hrm_raw_edge_t *e = &log->ring[log->head];
    e->boot_epoch = log->boot_epoch;
    e->seq_id = log->next_seq++;
    e->timestamp_ms = now_ms;
    e->press_id = 0u;
    e->pos_id = pos;
    e->edge_flags = (uint8_t)(HRM_EDGE_FLAG_INCUMBENT_DEC |
                              (decided_hold ? HRM_EDGE_FLAG_INCUMBENT_HOLD : 0u) |
                              (log->overflow_pending ? HRM_EDGE_FLAG_OVERFLOW : 0u));
    e->host_ctx = log->host_ctx;
    e->arm_id = log->arm_id;
    log->overflow_pending = 0u;
    log->head = (uint8_t)((log->head + 1u) % HRM_STAGE0_RING_SIZE);
    log->count++;
}

/* Non-blocking drain for QMK `housekeeping_task_user()`:
 *   - Uses non-blocking `try_send_fn` (see `usb_endpoint_in_is_inactive` guard above)
 *   - Sends at most `max_packets` (recommended: 1 per scan)
 *   - Pops `ring[tail]` STRICTLY when `try_send_fn` returns `true`! */
static inline uint8_t hrm_stage0_drain(hrm_stage0_logger_t *log,
                                       hrm_raw_hid_try_send_fn try_send_fn,
                                       uint8_t max_packets) {
    if (try_send_fn == (hrm_raw_hid_try_send_fn)0) return 0u;
    if (!log->enabled) return 0u;
    uint8_t sent = 0u;
    uint8_t pkt[HRM_HID_PACKET_SIZE];
    while (log->count > 0u && sent < max_packets) {
        hrm_encode_raw_edge_packet(pkt, &log->ring[log->tail]);
        if (!try_send_fn(pkt, (uint8_t)HRM_HID_PACKET_SIZE)) {
            break; /* Endpoint busy or no host reading: keep packet in ring, zero blocking! */
        }
        log->tail = (uint8_t)((log->tail + 1u) % HRM_STAGE0_RING_SIZE);
        log->count--;
        sent++;
    }
    return sent;
}

#ifdef __cplusplus
}
#endif

#endif /* HRM_QMK_STAGE0_SHIM_H */
