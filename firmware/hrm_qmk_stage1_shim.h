#ifndef HRM_QMK_STAGE1_SHIM_H
#define HRM_QMK_STAGE1_SHIM_H

/*
 * Stage-1 Active `hrm-kernel` QMK 0.34.6 Adapter for Corne rev4.1 (RP2040).
 *
 * Architecture (zero duplication of QMK features):
 *   1. `pre_process_record_user` intercepts physical `KEY_EVENT`s (encoders pass untouched!),
 *      maps `(row, col) -> pos_id` via `hrm_corne_matrix_to_pos`, feeds `hrm_on_key_event`,
 *      dispatches emitted events through QMK's own `process_record(&synth_rec)` (with
 *      `tap.count = 1` for Tap and `tap.count = 0` for Hold), and returns `false` so QMK's
 *      stock `action_tapping` never competes with `hrm-kernel`.
 *   2. Every QMK subsystem stays 100% native: Layers 1/2/3/4, `A+S` `update_nav_gui()`,
 *      `Shift+Bspc = Delete` key override, `Caps Word`, `Tap Dance`, `UK_*`, `QK_BOOT`,
 *      `RGB Matrix`, and all 4 encoders.
 *   3. `housekeeping_task_user` ticks `hrm_on_tick` (~1ms) and dispatches any settled emits.
 * Drop-in QMK keymap.c usage (zero Raw HID by default):
 *   #include "hrm_corne_calibrated.h"
 *   #define HRM_QMK_STAGE1_IMPLEMENTATION
 *   #include "hrm_qmk_stage1_shim.h"
 *
 * Optional overrides before defining HRM_QMK_STAGE1_IMPLEMENTATION:
 *   - `#define HRM_CUSTOM_MATRIX_MAP` to provide your own `hrm_stage1_matrix_to_pos(row, col)`
 *     and `hrm_stage1_pos_to_matrix(pos_id)` functions for a different switch matrix.
 *   - `#define HRM_STAGE1_NO_USER_HOOKS` if your keymap defines its own `*_user` hooks and
 *     calls `hrm_qmk_post_init()`, `hrm_qmk_pre_process_record(keycode, record)`,
 *     `hrm_qmk_housekeeping_task()`, and `hrm_qmk_suspend_wakeup_init()` directly.
 *   - `#define HRM_STAGE1_RAW_HID` (with `RAW_ENABLE = yes`) to opt in to physical-lease Raw HID.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "hrm_qmk_stage0_shim.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HRM_STAGE1_PKT_RING_SIZE 32u

typedef struct {
    uint8_t row;
    uint8_t col;
} hrm_matrix_pos_t;

/* Exact 1-to-1 inverse of `hrm_corne_matrix_to_pos()` for all 46 Corne rev4.1 switches. */
static inline hrm_matrix_pos_t hrm_corne_pos_to_matrix(uint8_t pos_id) {
    static const hrm_matrix_pos_t INV[HRM_NUM_POS] = {
        /* 0..25: A..Z */
        { 1u, 1u }, /*  0: POS_A */
        { 2u, 5u }, /*  1: POS_B */
        { 2u, 3u }, /*  2: POS_C */
        { 1u, 3u }, /*  3: POS_D */
        { 0u, 3u }, /*  4: POS_E */
        { 1u, 4u }, /*  5: POS_F */
        { 1u, 5u }, /*  6: POS_G */
        { 5u, 5u }, /*  7: POS_H */
        { 4u, 3u }, /*  8: POS_I */
        { 5u, 4u }, /*  9: POS_J */
        { 5u, 3u }, /* 10: POS_K */
        { 5u, 2u }, /* 11: POS_L */
        { 6u, 4u }, /* 12: POS_M */
        { 6u, 5u }, /* 13: POS_N */
        { 4u, 2u }, /* 14: POS_O */
        { 4u, 1u }, /* 15: POS_P */
        { 0u, 1u }, /* 16: POS_Q */
        { 0u, 4u }, /* 17: POS_R */
        { 1u, 2u }, /* 18: POS_S */
        { 0u, 5u }, /* 19: POS_T */
        { 4u, 4u }, /* 20: POS_U */
        { 2u, 4u }, /* 21: POS_V */
        { 0u, 2u }, /* 22: POS_W */
        { 2u, 2u }, /* 23: POS_X */
        { 4u, 5u }, /* 24: POS_Y */
        { 2u, 1u }, /* 25: POS_Z */
        /* 26..37: SPC, L_ENT, BSPC, TAB, ESC, SCLN, QUOT, COMM, DOT, SLSH, LSFT, R_ENT */
        { 7u, 5u }, /* 26: POS_SPC */
        { 3u, 5u }, /* 27: POS_L_ENT */
        { 4u, 0u }, /* 28: POS_BSPC */
        { 0u, 0u }, /* 29: POS_TAB */
        { 1u, 0u }, /* 30: POS_ESC */
        { 5u, 1u }, /* 31: POS_SCLN */
        { 5u, 0u }, /* 32: POS_QUOT */
        { 6u, 3u }, /* 33: POS_COMM */
        { 6u, 2u }, /* 34: POS_DOT */
        { 6u, 1u }, /* 35: POS_SLSH */
        { 2u, 0u }, /* 36: POS_LSFT */
        { 6u, 0u }, /* 37: POS_R_ENT */
        /* 38..45: L_MO1, R_MO1, L_MO2, R_MO2_HOME, R_MO2_THM, L_MO3, R_MO3, OTHER */
        { 3u, 4u }, /* 38: POS_L_MO1 */
        { 7u, 4u }, /* 39: POS_R_MO1 */
        { 3u, 3u }, /* 40: POS_L_MO2 */
        { 5u, 6u }, /* 41: POS_R_MO2_HOME */
        { 7u, 3u }, /* 42: POS_R_MO2_THM */
        { 1u, 6u }, /* 43: POS_L_MO3 */
        { 4u, 6u }, /* 44: POS_R_MO3 */
        { 0u, 6u }  /* 45: POS_OTHER */
    };
    if (pos_id >= HRM_NUM_POS) {
        hrm_matrix_pos_t fallback = { 0u, 6u };
        return fallback;
    }
    return INV[pos_id];
}

#ifdef HRM_STAGE1_RAW_HID
/* Opt-in non-blocking 32-packet Raw HID ring (omitted from default production firmware). */
typedef struct {
    uint8_t  pkts[HRM_STAGE1_PKT_RING_SIZE][HRM_HID_PACKET_SIZE];
    uint8_t  head;
    uint8_t  tail;
    uint8_t  count;
    uint8_t  overflow_pending;
    uint8_t  enabled;
    uint8_t  capture_armed;
    uint32_t arm_start_ms;
    uint32_t arm_duration_ms;
} hrm_hid_ring_t;

static inline void hrm_hid_ring_init(hrm_hid_ring_t *r) {
    r->head = 0u;
    r->tail = 0u;
    r->count = 0u;
    r->overflow_pending = 0u;
    r->enabled = 1u;
    r->capture_armed = 0u;
    r->arm_start_ms = 0u;
    r->arm_duration_ms = 0u;
}

static inline uint16_t hrm_hid_ring_capture_rem_s(const hrm_hid_ring_t *r, uint32_t now_ms) {
    if (!r->enabled || !r->capture_armed || r->arm_duration_ms == 0u) return 0u;
    const uint32_t elapsed = (uint32_t)(now_ms - r->arm_start_ms);
    if (elapsed >= r->arm_duration_ms) return 0u;
    const uint32_t rem_s = (r->arm_duration_ms - elapsed + 999u) / 1000u;
    return (rem_s > 65534u) ? (uint16_t)65534u : (uint16_t)rem_s;
}

static inline void hrm_hid_ring_disarm_capture(hrm_hid_ring_t *r) {
    r->capture_armed = 0u;
    r->arm_duration_ms = 0u;
    r->head = 0u;
    r->tail = 0u;
    r->count = 0u;
    r->overflow_pending = 0u;
}

static inline bool hrm_hid_ring_toggle_capture(hrm_hid_ring_t *r,
                                               uint32_t now_ms,
                                               uint32_t duration_ms) {
    if (hrm_hid_ring_capture_rem_s(r, now_ms) > 0u || duration_ms == 0u) {
        hrm_hid_ring_disarm_capture(r);
        return false;
    }
    r->capture_armed = 1u;
    r->arm_start_ms = now_ms;
    r->arm_duration_ms = duration_ms;
    return true;
}

static inline bool hrm_hid_ring_push(hrm_hid_ring_t *r, const uint8_t pkt[HRM_HID_PACKET_SIZE]) {
    if (!r->enabled) return false;
    if (r->count >= HRM_STAGE1_PKT_RING_SIZE) {
        r->overflow_pending = 1u;
        return false;
    }
    memcpy(r->pkts[r->head], pkt, HRM_HID_PACKET_SIZE);
    r->head = (uint8_t)((r->head + 1u) % HRM_STAGE1_PKT_RING_SIZE);
    r->count++;
    return true;
}

/* Enqueue telemetry outputs ONLY while a physical calibration lease is active. */
static inline void hrm_hid_ring_enqueue_outputs(hrm_hid_ring_t *r,
                                                const hrm_state_t *st,
                                                uint32_t now_ms) {
    if (hrm_hid_ring_capture_rem_s(r, now_ms) == 0u) {
        r->capture_armed = 0u;
        return;
    }
    uint8_t pkt[HRM_HID_PACKET_SIZE];
    for (uint8_t i = 0u; i < st->raw_edge_len; ++i) {
        hrm_raw_edge_t edge = st->raw_edges[i];
        if (r->overflow_pending) {
            edge.edge_flags = (uint8_t)(edge.edge_flags | HRM_EDGE_FLAG_OVERFLOW);
        }
        hrm_encode_raw_edge_packet(pkt, &edge);
        if (hrm_hid_ring_push(r, pkt)) {
            r->overflow_pending = 0u;
        }
    }
    for (uint8_t i = 0u; i < st->decision_len; ++i) {
        hrm_encode_decision_packet(pkt, &st->decisions[i]);
        (void)hrm_hid_ring_push(r, pkt);
    }
    for (uint8_t i = 0u; i < st->repair_len; ++i) {
        hrm_encode_repair_packet(pkt, &st->repairs[i]);
        (void)hrm_hid_ring_push(r, pkt);
    }
}

/* Handle an incoming 32-byte host Raw HID packet (HostContext or Ping only; never arms capture). */
static inline void hrm_stage1_handle_rx(hrm_state_t *st,
                                        hrm_hid_ring_t *ring,
                                        const uint8_t *data,
                                        uint8_t length,
                                        uint32_t now_ms) {
    if (length < HRM_HID_PACKET_SIZE) return;
    if (data[0] != HRM_HID_MAGIC || data[1] != HRM_HID_VERSION) return;
    if (hrm_crc8(data, 31u) != data[31]) return;

    if (data[2] == (uint8_t)HRM_MSG_HOST_CONTEXT) {
        hrm_set_host_context(st, data[3], now_ms);
    } else if (data[2] == (uint8_t)HRM_MSG_PING) {
        uint16_t nonce = (uint16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8u));
        uint16_t rem_s = hrm_hid_ring_capture_rem_s(ring, now_ms);
        if (rem_s == 0u) ring->capture_armed = 0u;
        uint8_t pong[HRM_HID_PACKET_SIZE];
        hrm_encode_pong_packet_ex(pong, nonce, (uint8_t)HRM_HID_VERSION, st->boot_epoch,
                                  st->params ? st->params->param_hash : 0u, rem_s);
        (void)hrm_hid_ring_push(ring, pong);
    }
}

static inline uint8_t hrm_hid_ring_drain(hrm_hid_ring_t *r,
                                         hrm_raw_hid_try_send_fn try_send_fn,
                                         uint8_t max_packets) {
    if (try_send_fn == (hrm_raw_hid_try_send_fn)0 || !r->enabled) return 0u;
    uint8_t sent = 0u;
    while (r->count > 0u && sent < max_packets) {
        if (!try_send_fn(r->pkts[r->tail], (uint8_t)HRM_HID_PACKET_SIZE)) {
            break;
        }
        r->tail = (uint8_t)((r->tail + 1u) % HRM_STAGE1_PKT_RING_SIZE);
        r->count--;
        sent++;
    }
    return sent;
}
#endif /* HRM_STAGE1_RAW_HID */

#ifdef __cplusplus
}
#endif

#endif /* HRM_QMK_STAGE1_SHIM_H */

#if defined(HRM_QMK_STAGE1_IMPLEMENTATION) && !defined(HRM_QMK_STAGE1_IMPL_INCLUDED)
#define HRM_QMK_STAGE1_IMPL_INCLUDED

#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
#include "eeconfig.h"
#include "raw_hid.h"
#include "usb_driver.h"
#include "usb_endpoints.h"
#endif

static hrm_params_t hrm_params;
static hrm_state_t  hrm_st;
static bool         hrm_stage1_ready;
static uint32_t     hrm_last_tick_ms;

#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
static hrm_hid_ring_t hrm_ring;
extern usb_endpoint_in_t usb_endpoints_in[USB_ENDPOINT_IN_COUNT];

static bool hrm_qmk_try_send(const uint8_t *d, uint8_t n) {
    usb_endpoint_in_t *ep = &usb_endpoints_in[USB_ENDPOINT_IN_RAW];
    if (!usb_endpoint_in_is_inactive(ep)) {
        return false;
    }
    return usb_endpoint_in_send(ep, d, n, TIME_IMMEDIATE, false);
}
#endif

#ifndef HRM_CUSTOM_MATRIX_MAP
static inline uint8_t hrm_stage1_matrix_to_pos(uint8_t row, uint8_t col) {
    return hrm_corne_matrix_to_pos(row, col);
}
static inline hrm_matrix_pos_t hrm_stage1_pos_to_matrix(uint8_t pos_id) {
    return hrm_corne_pos_to_matrix(pos_id);
}
#endif

static void hrm_stage1_ensure_init(uint16_t epoch) {
    if (hrm_stage1_ready) {
        return;
    }
    hrm_init_fitted_params(&hrm_params);
    hrm_init(&hrm_st, &hrm_params, epoch, 1u);
#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
    hrm_hid_ring_init(&hrm_ring);
#endif
    hrm_last_tick_ms = timer_read32();
    hrm_stage1_ready = true;
}

static void hrm_flush_stage1(uint32_t now_ms) {
    hrm_emit_t local_emits[HRM_MAX_EMIT_EVENTS];
    uint8_t    n = hrm_st.emit_len;
    if (n > HRM_MAX_EMIT_EVENTS) {
        n = HRM_MAX_EMIT_EVENTS;
    }
    for (uint8_t i = 0u; i < n; ++i) {
        local_emits[i] = hrm_st.emits[i];
    }
#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
    hrm_hid_ring_enqueue_outputs(&hrm_ring, &hrm_st, now_ms);
#else
    (void)now_ms;
#endif
    hrm_clear_outputs(&hrm_st);

    for (uint8_t i = 0u; i < n; ++i) {
        const hrm_emit_t *e        = &local_emits[i];
        bool              is_press = false;
        bool              is_hold  = false;
        switch (e->kind) {
            case HRM_EMIT_TAP_DOWN:
                is_press = true;
                is_hold  = false;
                break;
            case HRM_EMIT_TAP_UP:
                is_press = false;
                is_hold  = false;
                break;
            case HRM_EMIT_HOLD_DOWN:
                is_press = true;
                is_hold  = true;
                break;
            case HRM_EMIT_HOLD_UP:
                is_press = false;
                is_hold  = true;
                break;
            default:
                continue;
        }
        hrm_matrix_pos_t mp = hrm_stage1_pos_to_matrix(e->pos_id);
        keyrecord_t      rec;
        memset(&rec, 0, sizeof(rec));
        rec.event.key.row   = mp.row;
        rec.event.key.col   = mp.col;
        rec.event.pressed   = is_press;
        rec.event.time      = (uint16_t)e->time_ms;
        rec.event.type      = KEY_EVENT;
        rec.tap.count       = (uint8_t)(is_hold ? 0u : 1u);
        rec.tap.interrupted = false;
        if (is_press) {
            clear_weak_mods();
        }
        process_record(&rec);
    }
}

static inline void hrm_qmk_post_init(void) {
#ifdef SPLIT_KEYBOARD
    if (!is_keyboard_master()) {
        return;
    }
#endif
    uint16_t epoch = 1u;
#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
    uint32_t raw_ee = eeconfig_read_user();
    epoch           = (uint16_t)((raw_ee & 0xFFFFu) + 1u);
    if (epoch == 0u) {
        epoch = 1u;
    }
    eeconfig_update_user((raw_ee & 0xFFFF0000u) | (uint32_t)epoch);
#endif
    hrm_stage1_ready = false;
    hrm_stage1_ensure_init(epoch);
}

static inline bool hrm_qmk_pre_process_record(uint16_t keycode, keyrecord_t *record) {
    (void)keycode;
    if (record->event.type != KEY_EVENT) {
        return true;
    }
    hrm_stage1_ensure_init(1u);
    uint8_t pos = hrm_stage1_matrix_to_pos(record->event.key.row, record->event.key.col);
    if (pos == HRM_POS_OTHER) {
        return true;
    }
    uint32_t now = timer_read32();
    hrm_on_key_event(&hrm_st, pos, record->event.pressed, now);
    hrm_flush_stage1(now);
    return false;
}

static inline void hrm_qmk_housekeeping_task(void) {
#ifdef SPLIT_KEYBOARD
    if (!is_keyboard_master()) {
        return;
    }
#endif
    hrm_stage1_ensure_init(1u);
    uint32_t now = timer_read32();
    if (now != hrm_last_tick_ms) {
        hrm_last_tick_ms = now;
        hrm_on_tick(&hrm_st, now);
        hrm_flush_stage1(now);
    }
#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
    hrm_hid_ring_drain(&hrm_ring, hrm_qmk_try_send, 2u);
#endif
}

static inline void hrm_qmk_suspend_wakeup_init(void) {
#ifdef SPLIT_KEYBOARD
    if (!is_keyboard_master()) {
        return;
    }
#endif
    if (hrm_stage1_ready) {
        hrm_on_usb_suspend_resume(&hrm_st);
    }
}

#ifndef HRM_STAGE1_NO_USER_HOOKS
void keyboard_post_init_user(void) {
    hrm_qmk_post_init();
}

bool pre_process_record_user(uint16_t keycode, keyrecord_t *record) {
    return hrm_qmk_pre_process_record(keycode, record);
}

void housekeeping_task_user(void) {
    hrm_qmk_housekeeping_task();
}

void suspend_wakeup_init_user(void) {
    hrm_qmk_suspend_wakeup_init();
}

#if defined(HRM_STAGE1_RAW_HID) && defined(RAW_ENABLE)
void raw_hid_receive(uint8_t *data, uint8_t length) {
#ifdef SPLIT_KEYBOARD
    if (!is_keyboard_master()) {
        return;
    }
#endif
    hrm_stage1_ensure_init(1u);
    hrm_stage1_handle_rx(&hrm_st, &hrm_ring, data, length, timer_read32());
}
#endif
#endif /* HRM_STAGE1_NO_USER_HOOKS */

#endif /* HRM_QMK_STAGE1_IMPLEMENTATION */
