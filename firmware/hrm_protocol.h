#ifndef HRM_PROTOCOL_H
#define HRM_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HRM_HID_PACKET_SIZE 32u
#define HRM_HID_MAGIC       0x48u /* 'H' */
#define HRM_HID_VERSION     0x02u /* v2: physical switch positions + lossless raw edges + boot_epoch */

/* Standard QMK Raw HID USB descriptor usage page & usage */
#define HRM_QMK_RAW_USAGE_PAGE 0xFF60u
#define HRM_QMK_RAW_USAGE      0x0061u

/* Default physical-consent raw-telemetry calibration lease (15 minutes). */
#define HRM_RAW_CAPTURE_LEASE_MS (15u * 60u * 1000u)

typedef enum {
    HRM_MSG_TELEMETRY_DECISION = 0x01u,
    HRM_MSG_TELEMETRY_REPAIR   = 0x02u,
    HRM_MSG_RAW_EDGE           = 0x03u, /* Stage-0 lossless physical switch edge */
    HRM_MSG_STATS_SLOT_DELTA   = 0x04u, /* Idle-flushed aggregate clean-tap & confirmed counters */
    HRM_MSG_HOST_CONTEXT       = 0x10u,
    HRM_MSG_AB_CONFIG          = 0x11u,
    HRM_MSG_PING               = 0x20u,
    HRM_MSG_PONG               = 0x21u
} hrm_msg_type_t;

typedef enum {
    HRM_OUTCOME_PENDING          = 0u,
    HRM_OUTCOME_CONFIRMED        = 1u,
    HRM_OUTCOME_FALSE_TAP        = 2u,
    HRM_OUTCOME_FALSE_HOLD_SHIFT = 3u,
    HRM_OUTCOME_FALSE_HOLD_UNDO  = 4u,
    HRM_OUTCOME_MANUAL_MARK      = 5u,
    HRM_OUTCOME_AMBIGUOUS        = 6u
} hrm_outcome_t;

typedef enum {
    HRM_REGIME_UNKNOWN       = 0u,
    HRM_REGIME_EMPTY_WM      = 1u,
    HRM_REGIME_TERMINAL      = 2u,
    HRM_REGIME_EDITOR_NORMAL = 3u,
    HRM_REGIME_EDITOR_INSERT = 4u,
    HRM_REGIME_BROWSER       = 5u
} hrm_app_regime_t;

/* Host context bitfield (1 byte) */
#define HRM_CTX_TEXT_REVERSIBLE  (1u << 0)
#define HRM_CTX_POINTER_ACTIVE   (1u << 1)
#define HRM_CTX_REGIME_SHIFT     2u
#define HRM_CTX_REGIME_MASK      (0x07u << HRM_CTX_REGIME_SHIFT)

static inline uint8_t hrm_ctx_pack(uint8_t text_rev, uint8_t ptr_active, hrm_app_regime_t regime) {
    return (uint8_t)((text_rev ? HRM_CTX_TEXT_REVERSIBLE : 0u) |
                     (ptr_active ? HRM_CTX_POINTER_ACTIVE : 0u) |
                     (((uint8_t)regime & 0x07u) << HRM_CTX_REGIME_SHIFT));
}

static inline uint8_t hrm_ctx_text_reversible(uint8_t ctx) {
    return (uint8_t)((ctx & HRM_CTX_TEXT_REVERSIBLE) != 0u);
}

static inline uint8_t hrm_ctx_pointer_active(uint8_t ctx) {
    return (uint8_t)((ctx & HRM_CTX_POINTER_ACTIVE) != 0u);
}

static inline hrm_app_regime_t hrm_ctx_regime(uint8_t ctx) {
    return (hrm_app_regime_t)((ctx & HRM_CTX_REGIME_MASK) >> HRM_CTX_REGIME_SHIFT);
}

/* Telemetry decision flags */
#define HRM_DEC_FLAG_HOLD          (1u << 0)
#define HRM_DEC_FLAG_SPECULATED    (1u << 1)
#define HRM_DEC_FLAG_ROLLED_BACK   (1u << 2)
#define HRM_DEC_FLAG_FIFO          (1u << 3)
#define HRM_DEC_FLAG_NESTED        (1u << 4)
#define HRM_DEC_FLAG_MULTIMOD      (1u << 5)
#define HRM_DEC_FLAG_NEAR_BOUNDARY (1u << 6)

/* Raw edge flags (v2 wire-compatible: bits 2..3 carry optional 1-byte QMK incumbent logging) */
#define HRM_EDGE_FLAG_PRESSED        (1u << 0)
#define HRM_EDGE_FLAG_OVERFLOW       (1u << 1)
#define HRM_EDGE_FLAG_INCUMBENT_DEC  (1u << 2) /* 1 = incumbent QMK resolution record (process_record_user) */
#define HRM_EDGE_FLAG_INCUMBENT_HOLD (1u << 3) /* When INCUMBENT_DEC=1: 1=Hold (tap.count==0), 0=Tap */

typedef struct {
    uint32_t press_id;
    uint16_t boot_epoch;
    uint8_t  arm_id;
    uint8_t  hrm_slot;
    uint8_t  partner_pos;
    uint8_t  prev_pos;
    uint8_t  flags;
    uint8_t  host_ctx;
    uint16_t decision_latency_ms;
    uint16_t dwell_ms;
    uint16_t pre_gap_ms;
    uint16_t lag_ms;
    uint16_t overlap_ms;
    int16_t  rel_skew_ms;
    uint16_t ewma_iki_ms;
    int16_t  final_log_odds_q8;
    uint8_t  outcome;
} hrm_telemetry_decision_t;

typedef struct {
    uint32_t press_id;
    uint16_t boot_epoch;
    uint8_t  outcome;
    uint16_t repair_delay_ms;
} hrm_telemetry_repair_t;

/* Lossless Stage-0 physical switch-edge record captured BEFORE tap-hold resolution */
typedef struct {
    uint16_t boot_epoch;
    uint16_t seq_id;
    uint32_t timestamp_ms;
    uint32_t press_id;
    uint8_t  pos_id;
    uint8_t  edge_flags;
    uint8_t  host_ctx;
    uint8_t  arm_id;
} hrm_raw_edge_t;

/* Idle-flushed privacy-safe per-slot aggregate clean-tap and confirmed deltas */
typedef struct {
    uint16_t boot_epoch;
    uint32_t param_hash;
    uint8_t  taps_delta[8];
    uint8_t  confirmed_delta[8];
} hrm_stats_slot_delta_t;

/* CRC-8/SMBUS (poly 0x07, init 0x00) over bytes [0..len-1] */
static inline uint8_t hrm_crc8(const uint8_t *buf, size_t len) {
    uint8_t crc = 0u;
    for (size_t i = 0; i < len; ++i) {
        crc ^= buf[i];
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)((uint8_t)(crc << 1u) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1u);
            }
        }
    }
    return crc;
}

static inline void hrm_write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static inline void hrm_write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

static inline void hrm_encode_decision_packet(uint8_t out[HRM_HID_PACKET_SIZE],
                                              const hrm_telemetry_decision_t *d) {
    for (size_t i = 0; i < HRM_HID_PACKET_SIZE; ++i) out[i] = 0u;
    out[0] = HRM_HID_MAGIC;
    out[1] = HRM_HID_VERSION;
    out[2] = (uint8_t)HRM_MSG_TELEMETRY_DECISION;
    out[3] = d->arm_id;
    hrm_write_u16_le(&out[4], d->boot_epoch);
    hrm_write_u32_le(&out[6], d->press_id);
    out[10] = d->hrm_slot;
    out[11] = d->partner_pos;
    out[12] = d->prev_pos;
    out[13] = d->flags;
    out[14] = d->host_ctx;
    out[15] = d->outcome;
    hrm_write_u16_le(&out[16], d->decision_latency_ms);
    hrm_write_u16_le(&out[18], d->dwell_ms);
    hrm_write_u16_le(&out[20], d->pre_gap_ms);
    hrm_write_u16_le(&out[22], d->lag_ms);
    hrm_write_u16_le(&out[24], d->overlap_ms);
    hrm_write_u16_le(&out[26], (uint16_t)d->rel_skew_ms);
    hrm_write_u16_le(&out[28], (uint16_t)d->final_log_odds_q8);
    out[30] = (uint8_t)(d->ewma_iki_ms > 255u ? 255u : d->ewma_iki_ms);
    out[31] = hrm_crc8(out, 31u);
}

static inline void hrm_encode_repair_packet_ex(uint8_t out[HRM_HID_PACKET_SIZE],
                                               const hrm_telemetry_repair_t *r,
                                               uint8_t partner_pos_plus1) {
    for (size_t i = 0; i < HRM_HID_PACKET_SIZE; ++i) out[i] = 0u;
    out[0] = HRM_HID_MAGIC;
    out[1] = HRM_HID_VERSION;
    out[2] = (uint8_t)HRM_MSG_TELEMETRY_REPAIR;
    out[3] = r->outcome;
    hrm_write_u16_le(&out[4], r->boot_epoch);
    hrm_write_u32_le(&out[6], r->press_id);
    hrm_write_u16_le(&out[10], r->repair_delay_ms);
    out[12] = partner_pos_plus1;
    out[31] = hrm_crc8(out, 31u);
}

static inline void hrm_encode_repair_packet(uint8_t out[HRM_HID_PACKET_SIZE],
                                            const hrm_telemetry_repair_t *r) {
    hrm_encode_repair_packet_ex(out, r, 0u);
}

static inline void hrm_encode_stats_slot_delta_packet(uint8_t out[HRM_HID_PACKET_SIZE],
                                                      const hrm_stats_slot_delta_t *s) {
    for (size_t i = 0; i < HRM_HID_PACKET_SIZE; ++i) out[i] = 0u;
    out[0] = HRM_HID_MAGIC;
    out[1] = HRM_HID_VERSION;
    out[2] = (uint8_t)HRM_MSG_STATS_SLOT_DELTA;
    out[3] = 0u;
    hrm_write_u16_le(&out[4], s->boot_epoch);
    hrm_write_u32_le(&out[6], s->param_hash);
    for (size_t i = 0; i < 8u; ++i) {
        out[10u + i] = s->taps_delta[i];
        out[18u + i] = s->confirmed_delta[i];
    }
    out[31] = hrm_crc8(out, 31u);
}

static inline void hrm_encode_raw_edge_packet(uint8_t out[HRM_HID_PACKET_SIZE],
                                              const hrm_raw_edge_t *e) {
    for (size_t i = 0; i < HRM_HID_PACKET_SIZE; ++i) out[i] = 0u;
    out[0] = HRM_HID_MAGIC;
    out[1] = HRM_HID_VERSION;
    out[2] = (uint8_t)HRM_MSG_RAW_EDGE;
    out[3] = e->arm_id;
    hrm_write_u16_le(&out[4], e->boot_epoch);
    hrm_write_u16_le(&out[6], e->seq_id);
    hrm_write_u32_le(&out[8], e->timestamp_ms);
    hrm_write_u32_le(&out[12], e->press_id);
    out[16] = e->pos_id;
    out[17] = e->edge_flags;
    out[18] = e->host_ctx;
    out[31] = hrm_crc8(out, 31u);
}

static inline void hrm_encode_pong_packet_ex(uint8_t out[HRM_HID_PACKET_SIZE],
                                             uint16_t nonce,
                                             uint8_t abi_version,
                                             uint16_t boot_epoch,
                                             uint32_t param_hash,
                                             uint16_t capture_rem_s) {
    for (size_t i = 0; i < HRM_HID_PACKET_SIZE; ++i) out[i] = 0u;
    out[0] = HRM_HID_MAGIC;
    out[1] = HRM_HID_VERSION;
    out[2] = (uint8_t)HRM_MSG_PONG;
    out[3] = abi_version;
    hrm_write_u16_le(&out[4], nonce);
    hrm_write_u16_le(&out[6], boot_epoch);
    hrm_write_u32_le(&out[8], param_hash);
    hrm_write_u16_le(&out[12], capture_rem_s);
    out[31] = hrm_crc8(out, 31u);
}

static inline void hrm_encode_pong_packet(uint8_t out[HRM_HID_PACKET_SIZE],
                                          uint16_t nonce,
                                          uint8_t abi_version,
                                          uint16_t boot_epoch,
                                          uint32_t param_hash) {
    hrm_encode_pong_packet_ex(out, nonce, abi_version, boot_epoch, param_hash, 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* HRM_PROTOCOL_H */
