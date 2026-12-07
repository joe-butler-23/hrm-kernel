#ifndef HRM_KERNEL_H
#define HRM_KERNEL_H

#include <stdint.h>
#include <stdbool.h>
#include "hrm_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HRM_NUM_SLOTS        8u
#define HRM_NUM_POS          46u  /* Physical switches on Corne rev4.1 (LAYOUT_split_3x6_3_ex2) */
#define HRM_NUM_FINGERS      4u   /* 0=pinky, 1=ring, 2=middle, 3=index */
#define HRM_NUM_FLOW_CLASSES 2u   /* 0=non-shift, 1=shift */
#define HRM_NUM_DP_CLASSES   6u   /* Shift, Nav4/Alt, SuperStd, CtrlStd, SuperHigh, CtrlHigh */
#define HRM_NUM_DP_PHASES    3u   /* 0=Lone, 1=PartnerDown, 2=PartnerReleased */
#define HRM_SURVIVAL_BINS    16u  /* 20ms per bin -> 0..320ms */
#define HRM_NUM_REGIMES      6u
#define HRM_MAX_PENDING      6u   /* Up to 2^6 = 64 joint states */
#define HRM_MAX_PARENTS      8u   /* Bounded by 8 HRM slots */
#define HRM_MAX_DEFERRED_REL 8u   /* Causal release queue for already-resolved held switches */
#define HRM_HISTORY_LEN      8u
#define HRM_MAX_EMIT_EVENTS  24u
#define HRM_MAX_REPAIR_EVENTS (HRM_HISTORY_LEN + HRM_MAX_PENDING)
#define HRM_SLSH_INVERT_MS   40u

/* Layer bitmask flags matching corne/keymap.c */
#define HRM_LAYER_BIT_1      (1u << 1)
#define HRM_LAYER_BIT_2      (1u << 2)
#define HRM_LAYER_BIT_3      (1u << 3)
#define HRM_LAYER_BIT_4      (1u << 4)

/* Q8.8 fixed-point: 256 == 1.0 nat */
#define HRM_Q_ONE            256

typedef enum {
    HRM_HAND_NEUTRAL = 0u,
    HRM_HAND_LEFT    = 1u,
    HRM_HAND_RIGHT   = 2u
} hrm_hand_t;

enum {
    HRM_POS_A = 0u,  HRM_POS_B = 1u,  HRM_POS_C = 2u,  HRM_POS_D = 3u,
    HRM_POS_E = 4u,  HRM_POS_F = 5u,  HRM_POS_G = 6u,  HRM_POS_H = 7u,
    HRM_POS_I = 8u,  HRM_POS_J = 9u,  HRM_POS_K = 10u, HRM_POS_L = 11u,
    HRM_POS_M = 12u, HRM_POS_N = 13u, HRM_POS_O = 14u, HRM_POS_P = 15u,
    HRM_POS_Q = 16u, HRM_POS_R = 17u, HRM_POS_S = 18u, HRM_POS_T = 19u,
    HRM_POS_U = 20u, HRM_POS_V = 21u, HRM_POS_W = 22u, HRM_POS_X = 23u,
    HRM_POS_Y = 24u, HRM_POS_Z = 25u,

    HRM_POS_SPC        = 26u,
    HRM_POS_L_ENT      = 27u,
    HRM_POS_BSPC       = 28u,
    HRM_POS_TAB        = 29u,
    HRM_POS_ESC        = 30u,
    HRM_POS_SCLN       = 31u,
    HRM_POS_QUOT       = 32u,
    HRM_POS_COMM       = 33u,
    HRM_POS_DOT        = 34u,
    HRM_POS_SLSH       = 35u,
    HRM_POS_LSFT       = 36u,
    HRM_POS_R_ENT      = 37u,

    HRM_POS_L_MO1      = 38u,
    HRM_POS_R_MO1      = 39u,
    HRM_POS_L_MO2      = 40u,
    HRM_POS_R_MO2_HOME = 41u,
    HRM_POS_R_MO2_THM  = 42u,
    HRM_POS_L_MO3      = 43u,
    HRM_POS_R_MO3      = 44u,
    HRM_POS_OTHER      = 45u
};

enum {
    HRM_SLOT_A    = 0u,
    HRM_SLOT_S    = 1u,
    HRM_SLOT_D    = 2u,
    HRM_SLOT_F    = 3u,
    HRM_SLOT_J    = 4u,
    HRM_SLOT_K    = 5u,
    HRM_SLOT_L    = 6u,
    HRM_SLOT_SCLN = 7u,
    HRM_SLOT_NONE = 0xFFu
};

typedef enum {
    HRM_ACT_NONE   = 0u,
    HRM_ACT_LAYER4 = 1u,
    HRM_ACT_RGUI   = 2u,
    HRM_ACT_LCTL   = 3u,
    HRM_ACT_LSFT   = 4u,
    HRM_ACT_RSFT   = 5u,
    HRM_ACT_RCTL   = 6u,
    HRM_ACT_LALT   = 7u
} hrm_hold_action_t;

typedef enum {
    HRM_EMIT_TAP_DOWN      = 1u,
    HRM_EMIT_TAP_UP        = 2u,
    HRM_EMIT_HOLD_DOWN     = 3u,
    HRM_EMIT_HOLD_UP       = 4u,
    HRM_EMIT_SPEC_TAP_DOWN = 5u,
    HRM_EMIT_ROLLBACK_BSPC = 6u
} hrm_emit_kind_t;

typedef struct {
    uint8_t  kind;
    uint8_t  pos_id;
    uint8_t  hrm_slot;
    uint8_t  action;
    uint32_t press_id;
    uint32_t time_ms;
} hrm_emit_t;

typedef struct {
    uint32_t param_hash;

    /* Generative log-odds parameters */
    int16_t base_prior_q8[HRM_NUM_SLOTS];
    int8_t  pair_log_lr_q4[HRM_NUM_SLOTS][HRM_NUM_POS];
    int8_t  flow_lut_q4[HRM_NUM_FLOW_CLASSES][HRM_SURVIVAL_BINS];
    int8_t  survival_lut_q4[HRM_NUM_FINGERS][HRM_SURVIVAL_BINS];
    int8_t  release_lut_q4[HRM_NUM_FINGERS][HRM_SURVIVAL_BINS];
    int8_t  regime_bias_q4[HRM_NUM_REGIMES][HRM_NUM_SLOTS];
    int16_t pointer_hold_boost_q8;

    /* Bayes action-cost thresholds: theta* = ln(L_HT / L_TH) */
    int8_t  theta_star_pair_q4[HRM_NUM_SLOTS][HRM_NUM_POS];
    int16_t theta_star_lone_q8[HRM_NUM_SLOTS];

    /* Two-sided finite-horizon Bellman DP stopping margins (Q4.4, 576 bytes) */
    uint8_t dp_hold_margin_lut_q4[HRM_NUM_DP_CLASSES][HRM_NUM_DP_PHASES][HRM_SURVIVAL_BINS];
    uint8_t dp_tap_margin_lut_q4[HRM_NUM_DP_CLASSES][HRM_NUM_DP_PHASES][HRM_SURVIVAL_BINS];

    /* Competing-risks overlap, trailing, and FIFO kinematic LUTs */
    int8_t  ovl_surv_lut_q4[HRM_SURVIVAL_BINS];
    int8_t  trail_surv_lut_q4[HRM_SURVIVAL_BINS];
    int8_t  fifo_lut_q4[HRM_SURVIVAL_BINS];
    int16_t nested_rel_q8;
    int16_t same_hand_ht_pen_q8;
    int16_t multimod_hh_bonus_q8;
    int16_t trailing_cap_ms;

    uint8_t allow_speculative_tap;
} hrm_params_t;

typedef struct {
    uint32_t press_id;
    uint8_t  pos_id;
    uint8_t  hrm_slot;
    uint8_t  prev_pos;
    uint8_t  pressed;
    uint8_t  speculated_tap;
    uint8_t  host_ctx_snap;
    uint8_t  ext_action;
    uint16_t pre_gap_ms;
    uint16_t ewma_snap_ms;
    uint32_t press_ms;
    uint32_t release_ms;
    int16_t  flow_prev_q8;
} hrm_pending_t;

typedef struct {
    uint32_t press_id;
    uint8_t  pos_id;
    uint8_t  hrm_slot;
    uint8_t  decided_hold;
    uint8_t  pressed;
    uint32_t press_ms;
    uint32_t release_ms;
} hrm_parent_t;

typedef struct {
    uint8_t  pos_id;
    uint8_t  hrm_slot;
    uint8_t  is_hold;
    uint32_t press_id;
    uint32_t release_ms;
    uint32_t after_press_id;
} hrm_deferred_rel_t;

typedef struct {
    uint32_t press_id;
    uint32_t target_press_id;
    uint8_t  hrm_slot;
    uint8_t  partner_pos;
    uint8_t  decided_hold;
    uint8_t  outcome;
    uint8_t  clean_after;
    uint8_t  bspc_count;
    uint8_t  saw_retype_k1;
    int8_t   rel_cursor;
    uint32_t press_ms;
    uint32_t release_ms;
    uint32_t resolved_ms;
} hrm_history_entry_t;

typedef struct {
    const hrm_params_t *params;

    hrm_pending_t      pending[HRM_MAX_PENDING];
    uint8_t            pending_len;

    hrm_parent_t       parents[HRM_MAX_PARENTS];
    uint8_t            parent_len;

    hrm_deferred_rel_t deferred_rel[HRM_MAX_DEFERRED_REL];
    uint8_t            deferred_rel_len;

    uint8_t  active_holds_mask;
    uint8_t  active_mo_mask;
    uint8_t  external_nonshift_mod;
    uint8_t  ext_mod_act[4];
    uint32_t ext_mod_pid[4];
    uint32_t active_hold_press_id[HRM_NUM_SLOTS];
    uint8_t  active_tap_down[HRM_NUM_POS];
    uint32_t active_tap_press_id[HRM_NUM_POS];

    uint32_t last_flow_ms;
    uint8_t  has_last_flow;
    uint32_t last_flow_press_ms;
    uint8_t  has_last_flow_press;
    uint8_t  last_resolved_tap_pos;
    uint16_t ewma_iki_ms;

    uint8_t  host_ctx;
    uint32_t pointer_last_ms;

    uint16_t            boot_epoch;
    uint8_t             arm_id;
    uint32_t            next_press_id;
    uint16_t            next_edge_seq;
    uint16_t            overflow_drops;
    hrm_history_entry_t history[HRM_HISTORY_LEN];
    uint8_t             history_head;
    uint8_t             history_len;

    hrm_emit_t               emits[HRM_MAX_EMIT_EVENTS];
    uint8_t                  emit_len;
    hrm_telemetry_decision_t decisions[HRM_MAX_PENDING];
    uint8_t                  decision_len;
    hrm_telemetry_repair_t   repairs[HRM_MAX_REPAIR_EVENTS];
    uint8_t                  repair_len;
    hrm_raw_edge_t           raw_edges[4];
    uint8_t                  raw_edge_len;
} hrm_state_t;

uint8_t           hrm_pos_to_slot(uint8_t pos_id);
uint8_t           hrm_pos_to_slot_on_layer(uint8_t pos_id, uint8_t layer_mask);
uint8_t           hrm_compute_layer_mask(uint8_t active_mo_mask, uint8_t active_holds_mask);
uint8_t           hrm_slot_to_pos(uint8_t slot);
hrm_hand_t        hrm_pos_hand(uint8_t pos_id);
uint8_t           hrm_slot_finger(uint8_t slot);
uint8_t           hrm_dp_class(uint8_t slot, uint8_t partner_pos);
hrm_hold_action_t hrm_slot_action(uint8_t slot);
bool              hrm_is_flow_pos(uint8_t pos_id);
bool              hrm_is_alpha_pos(uint8_t pos_id);
bool              hrm_is_shift_slot(uint8_t slot);

void hrm_init(hrm_state_t *st, const hrm_params_t *params, uint16_t boot_epoch, uint8_t arm_id);
void hrm_bind_params(hrm_state_t *st, const hrm_params_t *params);
void hrm_clear_outputs(hrm_state_t *st);
void hrm_set_host_context(hrm_state_t *st, uint8_t ctx_byte, uint32_t now_ms);
void hrm_set_external_nonshift_mod(hrm_state_t *st, bool active);
void hrm_record_external_raw_edge(hrm_state_t *st, uint8_t pos_id, bool pressed,
                                  uint32_t now_ms, uint32_t pid);
void hrm_mark_annoyance(hrm_state_t *st, uint32_t now_ms);
void hrm_on_key_event(hrm_state_t *st, uint8_t pos_id, bool pressed, uint32_t now_ms);
void hrm_on_key_event_with_pid(hrm_state_t *st, uint8_t pos_id, bool pressed,
                               uint32_t now_ms, uint32_t caller_press_id);
void hrm_on_ext_mod_event_with_pid(hrm_state_t *st, uint8_t pos_id, uint8_t ext_action,
                                   bool pressed, uint32_t now_ms, uint32_t caller_press_id);
uint32_t hrm_history_target_pid(const hrm_state_t *st, uint32_t press_id);
void hrm_on_tick(hrm_state_t *st, uint32_t now_ms);
void hrm_on_usb_suspend_resume(hrm_state_t *st);
void hrm_reset_transient_state(hrm_state_t *st);
bool hrm_has_pending(const hrm_state_t *st);
bool hrm_next_housekeeping_ms_bounded(const hrm_state_t *st, uint32_t now_ms,
                                      uint32_t max_lookahead, uint32_t *out_ms);

int16_t hrm_logsumexp_pair_q8(int16_t a, int16_t b);
bool    hrm_eval_marginals_q8(const hrm_state_t *st, uint32_t now_ms,
                              int16_t marg_out[HRM_MAX_PENDING], uint8_t *nvars_out);
uint8_t hrm_eval_conditional_on_head_q8(const hrm_state_t *st, uint32_t now_ms,
                                        bool assume_hold, int16_t cond_out[HRM_MAX_PENDING]);

/* Opaque FFI helpers for host bindings */
uint32_t hrm_sizeof_params(void);
uint32_t hrm_sizeof_state(void);
void     hrm_ffi_set_output_lens(hrm_state_t *st, uint8_t emit_len, uint8_t dec_len,
                                 uint8_t rep_len, uint8_t edge_len);
void     hrm_ffi_read_status(const hrm_state_t *st, uint8_t *active_holds_mask,
                             uint16_t *ewma_iki_ms, uint16_t *overflow_drops,
                             uint8_t *emit_len, uint8_t *dec_len,
                             uint8_t *rep_len, uint8_t *edge_len);
const hrm_emit_t               *hrm_ffi_emits(const hrm_state_t *st);
const hrm_telemetry_decision_t *hrm_ffi_decisions(const hrm_state_t *st);
const hrm_telemetry_repair_t   *hrm_ffi_repairs(const hrm_state_t *st);
const hrm_raw_edge_t           *hrm_ffi_raw_edges(const hrm_state_t *st);

#ifdef __cplusplus
}
#endif

#endif /* HRM_KERNEL_H */
