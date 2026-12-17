#include "hrm_kernel.h"

#define HRM_Q_MAX  16384
#define HRM_Q_MIN (-16384)

static inline int16_t clamp_q8(int32_t v) {
    if (v > HRM_Q_MAX) return (int16_t)HRM_Q_MAX;
    if (v < HRM_Q_MIN) return (int16_t)HRM_Q_MIN;
    return (int16_t)v;
}

static inline int16_t sat_add_q8(int16_t a, int16_t b) {
    return clamp_q8((int32_t)a + (int32_t)b);
}

static inline int16_t sat_sub_q8(int16_t a, int16_t b) {
    return clamp_q8((int32_t)a - (int32_t)b);
}

static inline uint32_t elapsed_u32(uint32_t later, uint32_t earlier) {
    uint32_t diff = later - earlier;
    return (diff & 0x80000000u) ? 0u : diff;
}

static inline uint32_t sat_sub_u32(uint32_t a, uint32_t b) {
    return (a > b) ? (a - b) : 0u;
}

static inline uint16_t clamp_u16_elapsed(uint32_t later, uint32_t earlier, uint16_t cap) {
    uint32_t d = elapsed_u32(later, earlier);
    return (d > (uint32_t)cap) ? cap : (uint16_t)d;
}

static inline int16_t signed_diff_ms(uint32_t a, uint32_t b) {
    uint32_t fwd = a - b;
    if ((fwd & 0x80000000u) == 0u) {
        return (fwd > 30000u) ? (int16_t)30000 : (int16_t)fwd;
    }
    uint32_t rev = b - a;
    return (rev > 30000u) ? (int16_t)-30000 : (int16_t)(-(int32_t)rev);
}

static inline bool time_le_mod(uint32_t a, uint32_t b) {
    return ((b - a) & 0x80000000u) == 0u;
}

static inline bool time_lt_mod(uint32_t a, uint32_t b) {
    return (a != b) && time_le_mod(a, b);
}

static inline uint32_t time_min_mod(uint32_t a, uint32_t b) {
    return time_le_mod(a, b) ? a : b;
}

static const uint8_t LOG1P_EXP_NEG_Q8[25] = {
    177u, 147u, 121u, 99u, 80u, 64u, 52u, 41u, 32u, 26u, 20u, 16u, 12u,
    10u,  8u,   6u,   5u,  4u,  3u,  2u,  2u,  1u,  1u,  1u,  0u
};

int16_t hrm_logsumexp_pair_q8(int16_t a, int16_t b) {
    int16_t hi = (a >= b) ? a : b;
    int16_t lo = (a >= b) ? b : a;
    int32_t diff = (int32_t)hi - (int32_t)lo;
    if (diff >= 1536) return hi;
    uint32_t idx = (uint32_t)(diff >> 6);
    uint32_t rem = (uint32_t)(diff & 63);
    int32_t v0 = (int32_t)LOG1P_EXP_NEG_Q8[idx];
    int32_t v1 = (int32_t)LOG1P_EXP_NEG_Q8[idx + 1u];
    int32_t corr = v0 - (((v0 - v1) * (int32_t)rem) >> 6);
    return clamp_q8((int32_t)hi + corr);
}

uint8_t hrm_pos_to_slot(uint8_t pos_id) {
    switch (pos_id) {
        case HRM_POS_A:    return HRM_SLOT_A;
        case HRM_POS_S:    return HRM_SLOT_S;
        case HRM_POS_D:    return HRM_SLOT_D;
        case HRM_POS_F:    return HRM_SLOT_F;
        case HRM_POS_J:    return HRM_SLOT_J;
        case HRM_POS_K:    return HRM_SLOT_K;
        case HRM_POS_L:    return HRM_SLOT_L;
        case HRM_POS_SCLN: return HRM_SLOT_SCLN;
        default:           return HRM_SLOT_NONE;
    }
}

uint8_t hrm_pos_to_slot_on_layer(uint8_t pos_id, uint8_t layer_mask) {
    if ((layer_mask & (HRM_LAYER_BIT_1 | HRM_LAYER_BIT_2 | HRM_LAYER_BIT_3)) != 0u) {
        return HRM_SLOT_NONE;
    }
    if ((layer_mask & HRM_LAYER_BIT_4) != 0u) {
        return (pos_id == HRM_POS_S) ? HRM_SLOT_S : HRM_SLOT_NONE;
    }
    return hrm_pos_to_slot(pos_id);
}

static int8_t pos_mo_switch_bit(uint8_t pos_id) {
    switch (pos_id) {
        case HRM_POS_L_MO1:      return 0;
        case HRM_POS_R_MO1:      return 1;
        case HRM_POS_L_MO2:      return 2;
        case HRM_POS_R_MO2_HOME: return 3;
        case HRM_POS_R_MO2_THM:  return 4;
        case HRM_POS_L_MO3:      return 5;
        case HRM_POS_R_MO3:      return 6;
        default:                 return -1;
    }
}

uint8_t hrm_compute_layer_mask(uint8_t active_mo_mask, uint8_t active_holds_mask) {
    uint8_t lm = 0u;
    if ((active_mo_mask & ((1u << 0) | (1u << 1))) != 0u) lm = (uint8_t)(lm | HRM_LAYER_BIT_1);
    if ((active_mo_mask & ((1u << 2) | (1u << 3) | (1u << 4))) != 0u) lm = (uint8_t)(lm | HRM_LAYER_BIT_2);
    if ((active_mo_mask & ((1u << 5) | (1u << 6))) != 0u) lm = (uint8_t)(lm | HRM_LAYER_BIT_3);
    if ((active_holds_mask & (1u << HRM_SLOT_A)) != 0u) lm = (uint8_t)(lm | HRM_LAYER_BIT_4);
    return lm;
}

uint8_t hrm_slot_to_pos(uint8_t slot) {
    static const uint8_t tbl[HRM_NUM_SLOTS] = {
        HRM_POS_A, HRM_POS_S, HRM_POS_D, HRM_POS_F,
        HRM_POS_J, HRM_POS_K, HRM_POS_L, HRM_POS_SCLN
    };
    return (slot < HRM_NUM_SLOTS) ? tbl[slot] : HRM_POS_OTHER;
}

hrm_hand_t hrm_pos_hand(uint8_t pos_id) {
    switch (pos_id) {
        case HRM_POS_Q: case HRM_POS_W: case HRM_POS_E: case HRM_POS_R: case HRM_POS_T:
        case HRM_POS_A: case HRM_POS_S: case HRM_POS_D: case HRM_POS_F: case HRM_POS_G:
        case HRM_POS_Z: case HRM_POS_X: case HRM_POS_C: case HRM_POS_V: case HRM_POS_B:
        case HRM_POS_TAB: case HRM_POS_ESC: case HRM_POS_LSFT: case HRM_POS_L_ENT:
            return HRM_HAND_LEFT;
        case HRM_POS_Y: case HRM_POS_U: case HRM_POS_I: case HRM_POS_O: case HRM_POS_P:
        case HRM_POS_H: case HRM_POS_J: case HRM_POS_K: case HRM_POS_L:
        case HRM_POS_N: case HRM_POS_M:
        case HRM_POS_BSPC: case HRM_POS_SCLN: case HRM_POS_QUOT:
        case HRM_POS_COMM: case HRM_POS_DOT: case HRM_POS_SLSH:
        case HRM_POS_SPC: case HRM_POS_R_ENT:
            return HRM_HAND_RIGHT;
        default:
            return HRM_HAND_NEUTRAL;
    }
}

uint8_t hrm_slot_finger(uint8_t slot) {
    static const uint8_t tbl[HRM_NUM_SLOTS] = { 0u, 1u, 2u, 3u, 3u, 2u, 1u, 0u };
    return (slot < HRM_NUM_SLOTS) ? tbl[slot] : 0u;
}

uint8_t hrm_dp_class(uint8_t slot, uint8_t partner_pos) {
    if (slot == HRM_SLOT_F || slot == HRM_SLOT_J) return 0u;
    if (slot == HRM_SLOT_A || slot == HRM_SLOT_SCLN) return 1u;
    if (slot == HRM_SLOT_S || slot == HRM_SLOT_L) {
        if (partner_pos == HRM_POS_U || partner_pos == HRM_POS_Q || partner_pos == HRM_POS_C) {
            return 4u;
        }
        return 2u;
    }
    if (slot == HRM_SLOT_D || slot == HRM_SLOT_K) {
        if (partner_pos == HRM_POS_W || partner_pos == HRM_POS_Q || partner_pos == HRM_POS_C) {
            return 5u;
        }
        return 3u;
    }
    return 1u;
}

hrm_hold_action_t hrm_slot_action(uint8_t slot) {
    static const uint8_t tbl[HRM_NUM_SLOTS] = {
        HRM_ACT_LAYER4, HRM_ACT_RGUI, HRM_ACT_LCTL, HRM_ACT_LSFT,
        HRM_ACT_RSFT,   HRM_ACT_RCTL, HRM_ACT_RGUI, HRM_ACT_LALT
    };
    return (slot < HRM_NUM_SLOTS) ? (hrm_hold_action_t)tbl[slot] : HRM_ACT_NONE;
}

bool hrm_is_alpha_pos(uint8_t pos_id) {
    return pos_id <= HRM_POS_Z;
}

bool hrm_is_flow_pos(uint8_t pos_id) {
    if (pos_id <= HRM_POS_Z) return true;
    switch (pos_id) {
        case HRM_POS_SPC: case HRM_POS_DOT: case HRM_POS_COMM:
        case HRM_POS_SCLN: case HRM_POS_SLSH: case HRM_POS_QUOT:
            return true;
        default:
            return false;
    }
}

bool hrm_is_shift_slot(uint8_t slot) {
    return (slot == HRM_SLOT_F) || (slot == HRM_SLOT_J);
}

static int16_t eval_signed_lut_realtime_q8(const int8_t lut[HRM_SURVIVAL_BINS], uint16_t ms) {
    uint32_t bin = (uint32_t)ms / 20u;
    uint32_t rem = (uint32_t)ms % 20u;
    if (bin >= HRM_SURVIVAL_BINS - 1u) {
        return (int16_t)((int32_t)lut[HRM_SURVIVAL_BINS - 1u] * 16);
    }
    int32_t v0 = (int32_t)lut[bin] * 16;
    int32_t v1 = (int32_t)lut[bin + 1u] * 16;
    return clamp_q8(v0 + ((v1 - v0) * (int32_t)rem) / 20);
}

static int16_t eval_dp_margin_realtime_q8(const uint8_t lut[HRM_SURVIVAL_BINS], uint16_t dwell_ms) {
    uint32_t max_ms = (uint32_t)(HRM_SURVIVAL_BINS - 1u) * 20u;
    if ((uint32_t)dwell_ms >= max_ms) {
        return (int16_t)((int32_t)lut[HRM_SURVIVAL_BINS - 1u] * 16);
    }
    uint32_t bin = (uint32_t)dwell_ms / 20u;
    uint32_t frac = (uint32_t)dwell_ms % 20u;
    int32_t v0 = (int32_t)lut[bin] * 16;
    int32_t v1 = (int32_t)lut[bin + 1u] * 16;
    return clamp_q8(v0 + ((v1 - v0) * (int32_t)frac) / 20);
}

static void record_resolved_flow_tap(hrm_state_t *st, uint8_t pos_id,
                                     uint8_t mods_before,
                                     uint32_t press_ms, uint32_t flow_event_ms) {
    const uint8_t non_shift_mods = (uint8_t)(mods_before &
        (uint8_t)(~((1u << HRM_SLOT_F) | (1u << HRM_SLOT_J))));
    if (non_shift_mods != 0u || st->external_nonshift_mod != 0u) {
        st->has_last_flow = 0u;
        st->has_last_flow_press = 0u;
        st->last_resolved_tap_pos = pos_id;
        return;
    }
    if (hrm_is_flow_pos(pos_id)) {
        if (st->has_last_flow_press && time_lt_mod(st->last_flow_press_ms, press_ms)) {
            uint16_t iki = clamp_u16_elapsed(press_ms, st->last_flow_press_ms, 2000u);
            if (iki >= 30u && iki <= 350u) {
                uint16_t clamped = iki;
                if (clamped < 55u) clamped = 55u;
                if (clamped > 220u) clamped = 220u;
                st->ewma_iki_ms = (uint16_t)((3u * (uint32_t)st->ewma_iki_ms + (uint32_t)clamped) / 4u);
            }
        }
        st->last_flow_press_ms = press_ms;
        st->has_last_flow_press = 1u;
        st->last_flow_ms = flow_event_ms;
        st->has_last_flow = 1u;
    } else if (pos_id == HRM_POS_L_ENT || pos_id == HRM_POS_R_ENT ||
               pos_id == HRM_POS_BSPC || pos_id == HRM_POS_ESC) {
        st->has_last_flow = 0u;
        st->has_last_flow_press = 0u;
    }
    st->last_resolved_tap_pos = pos_id;
}

static void push_emit(hrm_state_t *st, hrm_emit_kind_t kind, uint8_t pos_id,
                      uint8_t slot, hrm_hold_action_t act, uint32_t press_id, uint32_t now_ms) {
    if (st->emit_len < HRM_MAX_EMIT_EVENTS) {
        hrm_emit_t *e = &st->emits[st->emit_len++];
        e->kind = (uint8_t)kind;
        e->pos_id = pos_id;
        e->hrm_slot = slot;
        e->action = (uint8_t)act;
        e->press_id = press_id;
        e->time_ms = now_ms;
    } else {
        st->overflow_drops++;
    }
}

static void push_raw_edge(hrm_state_t *st, uint8_t pos_id, bool pressed,
                          uint32_t press_id, uint8_t ctx, uint32_t now_ms) {
    if (st->raw_edge_len < 4u) {
        hrm_raw_edge_t *e = &st->raw_edges[st->raw_edge_len++];
        e->boot_epoch = st->boot_epoch;
        e->seq_id = st->next_edge_seq++;
        e->timestamp_ms = now_ms;
        e->press_id = press_id;
        e->pos_id = pos_id;
        e->edge_flags = pressed ? HRM_EDGE_FLAG_PRESSED : 0u;
        e->host_ctx = ctx;
        e->arm_id = st->arm_id;
    } else {
        st->next_edge_seq++;
        st->overflow_drops++;
    }
}

static void push_repair(hrm_state_t *st, uint32_t press_id, hrm_outcome_t outcome, uint16_t delay_ms) {
    if (st->repair_len < HRM_MAX_REPAIR_EVENTS) {
        hrm_telemetry_repair_t *r = &st->repairs[st->repair_len++];
        r->press_id = press_id;
        r->boot_epoch = st->boot_epoch;
        r->outcome = (uint8_t)outcome;
        r->repair_delay_ms = delay_ms;
    } else {
        st->overflow_drops++;
    }
}

static uint8_t effective_host_ctx(const hrm_state_t *st, uint32_t now_ms) {
    uint8_t ctx = st->host_ctx;
    if (hrm_ctx_pointer_active(ctx)) {
        if (elapsed_u32(now_ms, st->pointer_last_ms) > 400u) {
            ctx = (uint8_t)(ctx & (uint8_t)(~HRM_CTX_POINTER_ACTIVE));
        }
    }
    return ctx;
}

static void prune_dead_parents(hrm_state_t *st) {
    if (st->pending_len == 0u) {
        st->parent_len = 0u;
        return;
    }
    const uint32_t oldest_pending_ms = st->pending[0].press_ms;
    uint8_t dst = 0u;
    for (uint8_t i = 0u; i < st->parent_len; ++i) {
        const hrm_parent_t *par = &st->parents[i];
        const bool dead = (!par->pressed) && time_le_mod(par->release_ms, oldest_pending_ms);
        if (!dead) {
            if (dst != i) st->parents[dst] = st->parents[i];
            dst++;
        }
    }
    st->parent_len = dst;
}

static void push_active_parent(hrm_state_t *st, const hrm_pending_t *k, bool decided_hold) {
    prune_dead_parents(st);
    if (st->parent_len >= HRM_MAX_PARENTS) {
        for (uint8_t i = 0u; (uint8_t)(i + 1u) < st->parent_len; ++i) {
            st->parents[i] = st->parents[i + 1u];
        }
        st->parent_len--;
    }
    hrm_parent_t *pr = &st->parents[st->parent_len++];
    pr->press_id = k->press_id;
    pr->pos_id = k->pos_id;
    pr->hrm_slot = k->hrm_slot;
    pr->decided_hold = decided_hold ? 1u : 0u;
    pr->pressed = k->pressed;
    pr->press_ms = k->press_ms;
    pr->release_ms = k->release_ms;
}

static void drain_deferred_releases(hrm_state_t *st, uint32_t now_ms) {
    uint8_t i = 0u;
    while (i < st->deferred_rel_len) {
        const hrm_deferred_rel_t rel = st->deferred_rel[i];
        bool blocked = false;
        for (uint8_t j = 0u; j < st->pending_len; ++j) {
            if (((rel.after_press_id - st->pending[j].press_id) & 0x80000000u) == 0u) {
                blocked = true;
                break;
            }
        }
        if (blocked) {
            ++i;
            continue;
        }
        if (rel.is_hold) {
            if ((st->active_holds_mask & (1u << rel.hrm_slot)) != 0u &&
                st->active_hold_press_id[rel.hrm_slot] == rel.press_id) {
                st->active_holds_mask = (uint8_t)(st->active_holds_mask & (uint8_t)(~(1u << rel.hrm_slot)));
                st->active_hold_press_id[rel.hrm_slot] = 0u;
                push_emit(st, HRM_EMIT_HOLD_UP, rel.pos_id, rel.hrm_slot,
                          hrm_slot_action(rel.hrm_slot), rel.press_id, now_ms);
            }
        } else if (rel.pos_id == HRM_POS_OTHER && rel.press_id != 0u) {
            if (st->active_tap_press_id[HRM_POS_OTHER] == rel.press_id) {
                st->active_tap_down[HRM_POS_OTHER] = 0u;
                st->active_tap_press_id[HRM_POS_OTHER] = 0u;
            }
            push_emit(st, HRM_EMIT_TAP_UP, rel.pos_id, rel.hrm_slot,
                      HRM_ACT_NONE, rel.press_id, now_ms);
        } else {
            if (st->active_tap_down[rel.pos_id] && st->active_tap_press_id[rel.pos_id] == rel.press_id) {
                st->active_tap_down[rel.pos_id] = 0u;
                st->active_tap_press_id[rel.pos_id] = 0u;
                push_emit(st, HRM_EMIT_TAP_UP, rel.pos_id, rel.hrm_slot,
                          HRM_ACT_NONE, rel.press_id, now_ms);
            }
        }
        for (uint8_t k = i; (uint8_t)(k + 1u) < st->deferred_rel_len; ++k) {
            st->deferred_rel[k] = st->deferred_rel[k + 1u];
        }
        st->deferred_rel_len--;
    }
}

static bool actions_equivalent(hrm_hold_action_t a, hrm_hold_action_t b) {
    if (a == HRM_ACT_NONE || b == HRM_ACT_NONE) return false;
    if (a == b) return true;
    if ((a == HRM_ACT_LSFT || a == HRM_ACT_RSFT) && (b == HRM_ACT_LSFT || b == HRM_ACT_RSFT)) {
        return true;
    }
    if ((a == HRM_ACT_LCTL || a == HRM_ACT_RCTL) && (b == HRM_ACT_LCTL || b == HRM_ACT_RCTL)) {
        return true;
    }
    return false;
}

static uint8_t active_ext_action_mask(const hrm_state_t *st) {
    uint8_t m = 0u;
    for (uint8_t i = 0u; i < 4u; ++i) {
        if (st->ext_mod_act[i] != 0u && st->ext_mod_act[i] < 8u) {
            m = (uint8_t)(m | (uint8_t)(1u << st->ext_mod_act[i]));
        }
    }
    return m;
}

static void track_ext_mod_state(hrm_state_t *st, uint8_t pos_id, uint8_t ext_action,
                                bool pressed, uint32_t pid) {
    if (pressed) {
        if (ext_action == (uint8_t)HRM_ACT_NONE || ext_action >= 8u) return;
        for (uint8_t i = 0u; i < 4u; ++i) {
            if (st->ext_mod_act[i] == 0u) {
                st->ext_mod_act[i] = ext_action;
                st->ext_mod_pid[i] = (pid != 0u) ? pid : (uint32_t)(0x80000000u | pos_id);
                return;
            }
        }
        st->ext_mod_act[0] = ext_action;
        st->ext_mod_pid[0] = (pid != 0u) ? pid : (uint32_t)(0x80000000u | pos_id);
    } else {
        const uint32_t key = (pid != 0u) ? pid : (uint32_t)(0x80000000u | pos_id);
        for (uint8_t i = 0u; i < 4u; ++i) {
            if (st->ext_mod_act[i] != 0u &&
                (st->ext_mod_pid[i] == key ||
                 (pid == 0u && ext_action != 0u && st->ext_mod_act[i] == ext_action))) {
                st->ext_mod_act[i] = 0u;
                st->ext_mod_pid[i] = 0u;
                return;
            }
        }
    }
}

static void mark_history_released(hrm_state_t *st, uint32_t pid, uint32_t now_ms) {
    if (pid == 0u) return;
    for (uint8_t i = 0u; i < st->history_len; ++i) {
        if (st->history[i].press_id == pid && st->history[i].release_ms == 0u) {
            st->history[i].release_ms = now_ms;
        }
    }
}

uint32_t hrm_history_target_pid(const hrm_state_t *st, uint32_t press_id) {
    if (press_id == 0u) return 0u;
    for (uint8_t idx = 0u; idx < st->history_len; ++idx) {
        uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u - idx) % HRM_HISTORY_LEN);
        if (st->history[pos].press_id == press_id) {
            return st->history[pos].target_press_id;
        }
    }
    return 0u;
}

static void advance_rel_cursor(hrm_history_entry_t *h) {
    if (h->rel_cursor < 0) {
        h->rel_cursor = 1;
    } else if (h->rel_cursor < 16) {
        h->rel_cursor++;
    }
}

static bool action_held_in_masks(hrm_hold_action_t act, uint8_t active_mods_before, uint8_t ext_mask) {
    switch (act) {
        case HRM_ACT_LAYER4:
            return (active_mods_before & (1u << HRM_SLOT_A)) != 0u;
        case HRM_ACT_RGUI:
            return ((active_mods_before & ((1u << HRM_SLOT_S) | (1u << HRM_SLOT_L))) != 0u) ||
                   ((ext_mask & (1u << HRM_ACT_RGUI)) != 0u);
        case HRM_ACT_LCTL:
        case HRM_ACT_RCTL:
            return ((active_mods_before & ((1u << HRM_SLOT_D) | (1u << HRM_SLOT_K))) != 0u) ||
                   ((ext_mask & ((1u << HRM_ACT_LCTL) | (1u << HRM_ACT_RCTL))) != 0u);
        case HRM_ACT_LALT:
            return ((active_mods_before & (1u << HRM_SLOT_SCLN)) != 0u) ||
                   ((ext_mask & (1u << HRM_ACT_LALT)) != 0u);
        default:
            return false;
    }
}

static void observe_resolved_for_repair(hrm_state_t *st, uint8_t pos_id, uint32_t event_press_id,
                                        bool is_hold, hrm_hold_action_t resolved_act,
                                        uint8_t active_mods_before, uint32_t now_ms) {
    const bool is_mod_event = is_hold || (resolved_act != HRM_ACT_NONE);
    const bool is_char_pos = !is_mod_event && (hrm_is_flow_pos(pos_id) || pos_id == HRM_POS_OTHER);
    const uint8_t ext_mask = active_ext_action_mask(st);
    const uint8_t nonshift_ext = (uint8_t)(ext_mask &
        (uint8_t)(~((1u << HRM_ACT_LSFT) | (1u << HRM_ACT_RSFT))));
    bool consumed_repair = false;
    for (uint8_t idx = 0u; idx < st->history_len; ++idx) {
        uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u - idx) % HRM_HISTORY_LEN);
        hrm_history_entry_t *h = &st->history[pos];
        if (h->outcome != HRM_OUTCOME_PENDING) continue;
        const bool tracks_cursor = (!h->decided_hold) || hrm_is_shift_slot(h->hrm_slot);
        if (event_press_id != 0u && event_press_id == h->target_press_id) {
            if (is_char_pos && tracks_cursor) {
                advance_rel_cursor(h);
            }
            continue;
        }

        uint32_t raw_elapsed = elapsed_u32(now_ms, h->resolved_ms);
        uint16_t elapsed = (raw_elapsed > 5000u) ? 5000u : (uint16_t)raw_elapsed;
        const uint32_t max_window_ms = (h->bspc_count > 0u || h->saw_retype_k1 > 0u) ? 3500u : 2200u;
        if (raw_elapsed > max_window_ms) {
            if (h->clean_after >= 3u) {
                h->outcome = HRM_OUTCOME_CONFIRMED;
                push_repair(st, h->press_id, HRM_OUTCOME_CONFIRMED, elapsed);
            }
            continue;
        }
        const uint8_t k1 = hrm_slot_to_pos(h->hrm_slot);

        /* Early-tap partner attribution: if an HRM resolved Tap before its partner pressed,
         * attribute the overlapping or grazing plain key so repairs report the real partner. */
        if (!h->decided_hold && h->target_press_id == 0u && h->bspc_count == 0u &&
            !is_mod_event && pos_id != HRM_POS_BSPC && pos_mo_switch_bit(pos_id) < 0) {
            const bool still_down = (h->release_ms == 0u);
            const bool grazed_rel = (h->release_ms != 0u) &&
                                    (elapsed_u32(now_ms, h->release_ms) <= 20u) &&
                                    (elapsed_u32(now_ms, h->press_ms) <= 130u);
            if (still_down || grazed_rel) {
                h->target_press_id = event_press_id;
                h->partner_pos = pos_id;
                if (is_char_pos && tracks_cursor) {
                    advance_rel_cursor(h);
                }
                continue;
            }
        }

        if (!is_mod_event && pos_id == HRM_POS_BSPC && active_mods_before == 0u && ext_mask == 0u) {
            if (h->bspc_count < 10u) h->bspc_count++;
            if (h->rel_cursor > -8) h->rel_cursor--;
            h->saw_retype_k1 = 0u;
            h->clean_after = 0u;
            continue;
        }
        if (!consumed_repair && !h->decided_hold && h->bspc_count >= 1u &&
            h->rel_cursor <= 0 && resolved_act != HRM_ACT_NONE &&
            actions_equivalent(resolved_act, hrm_slot_action(h->hrm_slot))) {
            h->outcome = HRM_OUTCOME_FALSE_TAP;
            push_repair(st, h->press_id, HRM_OUTCOME_FALSE_TAP, elapsed);
            consumed_repair = true;
            continue;
        }
        /* Backspace-free shortcut retry (non-Shift): `[slot(tap) + P]` followed with zero
         * intervening plain keys by `[matching Hold + same partner P]` within 2.2s. */
        if (!consumed_repair && !h->decided_hold && !hrm_is_shift_slot(h->hrm_slot) &&
            h->bspc_count == 0u && h->partner_pos != HRM_POS_OTHER) {
            const hrm_hold_action_t slot_act = hrm_slot_action(h->hrm_slot);
            if (is_mod_event && h->clean_after == 0u && resolved_act != HRM_ACT_NONE &&
                actions_equivalent(resolved_act, slot_act)) {
                h->saw_retype_k1 = 1u;
                continue;
            }
            if (h->saw_retype_k1 == 1u && !is_mod_event) {
                if (pos_id == h->partner_pos &&
                    action_held_in_masks(slot_act, active_mods_before, ext_mask)) {
                    h->outcome = HRM_OUTCOME_FALSE_TAP;
                    push_repair(st, h->press_id, HRM_OUTCOME_FALSE_TAP, elapsed);
                    consumed_repair = true;
                    continue;
                }
                h->saw_retype_k1 = 0u;
            }
        }
        if (!consumed_repair && h->decided_hold && hrm_is_shift_slot(h->hrm_slot) &&
            h->bspc_count >= 1u && !is_mod_event && nonshift_ext == 0u) {
            if (h->saw_retype_k1) {
                if (pos_id == h->partner_pos) {
                    h->outcome = HRM_OUTCOME_FALSE_HOLD_SHIFT;
                    push_repair(st, h->press_id, HRM_OUTCOME_FALSE_HOLD_SHIFT, elapsed);
                    consumed_repair = true;
                    continue;
                }
                h->saw_retype_k1 = 0u;
            } else if (h->rel_cursor <= 0 && pos_id == k1) {
                h->saw_retype_k1 = 1u;
                continue;
            }
        }
        if (!consumed_repair && h->decided_hold && !hrm_is_shift_slot(h->hrm_slot) && !is_mod_event) {
            const bool ctrl_held = action_held_in_masks(HRM_ACT_LCTL, active_mods_before, ext_mask);
            const bool gui_held  = action_held_in_masks(HRM_ACT_RGUI, active_mods_before, ext_mask);
            const bool plain_key = (active_mods_before == 0u) && (ext_mask == 0u);
            const bool undo_sig  = (raw_elapsed >= 60u && raw_elapsed <= 2200u) &&
                                   ((ctrl_held && pos_id == HRM_POS_Z) ||
                                    (plain_key && pos_id == HRM_POS_ESC) ||
                                    (gui_held && h->partner_pos != HRM_POS_OTHER && pos_id == h->partner_pos));
            if (undo_sig) {
                h->saw_retype_k1 = 1u;
                h->clean_after = 0u;
                continue;
            }
            if (h->saw_retype_k1 == 1u && plain_key) {
                if (pos_id == k1) {
                    h->saw_retype_k1 = 2u;
                    continue;
                }
                h->saw_retype_k1 = 0u;
            } else if (h->saw_retype_k1 == 2u && plain_key) {
                if (h->partner_pos == HRM_POS_OTHER || pos_id == h->partner_pos) {
                    h->outcome = HRM_OUTCOME_FALSE_HOLD_UNDO;
                    push_repair(st, h->press_id, HRM_OUTCOME_FALSE_HOLD_UNDO, elapsed);
                    consumed_repair = true;
                    continue;
                }
                if (pos_id != k1) {
                    h->saw_retype_k1 = 0u;
                } else {
                    continue;
                }
            }
        }
        if (is_char_pos && tracks_cursor) {
            advance_rel_cursor(h);
        }
        if (!is_mod_event && h->bspc_count == 0u) {
            if (h->clean_after < 10u) h->clean_after++;
            if (h->clean_after >= 3u) {
                h->outcome = HRM_OUTCOME_CONFIRMED;
                push_repair(st, h->press_id, HRM_OUTCOME_CONFIRMED, elapsed);
            }
        }
    }
}

static void record_decision_history(hrm_state_t *st, const hrm_telemetry_decision_t *dec,
                                    uint32_t target_press_id, uint32_t press_ms,
                                    uint32_t release_ms, uint32_t now_ms) {
    if (st->decision_len < HRM_MAX_PENDING) {
        st->decisions[st->decision_len++] = *dec;
    } else {
        st->overflow_drops++;
    }
    hrm_history_entry_t *h = &st->history[st->history_head];
    h->press_id = dec->press_id;
    h->target_press_id = target_press_id;
    h->hrm_slot = dec->hrm_slot;
    h->partner_pos = dec->partner_pos;
    h->decided_hold = (uint8_t)((dec->flags & HRM_DEC_FLAG_HOLD) != 0u);
    h->outcome = HRM_OUTCOME_PENDING;
    h->clean_after = 0u;
    h->bspc_count = 0u;
    h->saw_retype_k1 = 0u;
    h->rel_cursor = h->decided_hold ? (int8_t)0 : (int8_t)1;
    h->press_ms = press_ms;
    h->release_ms = release_ms;
    h->resolved_ms = now_ms;
    st->history_head = (uint8_t)((st->history_head + 1u) % HRM_HISTORY_LEN);
    if (st->history_len < HRM_HISTORY_LEN) st->history_len++;
}

/* Continuous Q6 weight in [0, 64] blending simultaneous cross-hand chord survival
 * (`survival_lut(d_i) - release_lut(d_i)`) with sequential-roll `fifo_lut(skew)`.
 * Ramps smoothly across 16ms margins so 1ms timing jitter never crosses a discontinuous cliff.
 * Opposite-hand alpha targets on Shift slots keep smooth chord survival even when their
 * bigram prior is negative (e.g., Shift+I/O/U vs prose `fi`/`fo`/`fu`).
 * Non-alpha `HRM_POS_OTHER` (laptop number/symbol row) uses wider 2-row reach margins when
 * `pair_log_lr_q4 > 0`; Corne (`pair_log_lr_q4[*][POS_OTHER] == -6`) is unaffected. */
static uint8_t min_u8(uint8_t a, uint8_t b) { return (a < b) ? a : b; }

static uint8_t sim_chord_weight_q6(const hrm_params_t *p,
                                   uint8_t i_pos, uint8_t i_slot,
                                   uint32_t i_press_ms, uint32_t i_end_ms,
                                   uint8_t j_pos, uint32_t j_press_ms) {
    if (i_slot >= HRM_NUM_SLOTS || j_pos >= HRM_NUM_POS) return 0u;
    const hrm_hand_t hi = hrm_pos_hand(i_pos);
    const hrm_hand_t hj = hrm_pos_hand(j_pos);
    const bool is_other = (j_pos == HRM_POS_OTHER);
    if (hi == HRM_HAND_NEUTRAL || (!is_other && (hj == HRM_HAND_NEUTRAL || hi == hj || j_pos == HRM_POS_SPC))) {
        return 0u;
    }
    if ((is_other ? (p->pair_log_lr_q4[i_slot][j_pos] <= 0)
                  : (p->pair_log_lr_q4[i_slot][j_pos] < 0)) &&
        !(hrm_is_shift_slot(i_slot) && !is_other && hrm_is_alpha_pos(j_pos))) {
        return 0u;
    }
    const uint16_t dwell = clamp_u16_elapsed(i_end_ms, i_press_ms, 1000u);
    const uint16_t lag   = clamp_u16_elapsed(j_press_ms, i_press_ms, 1000u);
    const uint16_t ovl   = clamp_u16_elapsed(i_end_ms, j_press_ms, 1000u);
    const uint16_t ovl_min   = is_other ? 34u : 38u;
    const uint16_t ovl_full  = is_other ? 50u : 54u;
    const uint16_t lag_full  = is_other ? 92u : 52u;
    const uint16_t lag_zero  = is_other ? 124u : 68u;
    const uint16_t ovl_slack = is_other ? 48u : 16u;
    if (dwell <= 82u || ovl <= ovl_min || lag >= lag_zero || (uint32_t)ovl + ovl_slack <= (uint32_t)lag) {
        return 0u;
    }
    const uint8_t w_d = (dwell >= 98u) ? 64u : (uint8_t)((dwell - 82u) * 4u);
    const uint8_t w_o = (ovl >= ovl_full) ? 64u : (uint8_t)((ovl - ovl_min) * 4u);
    const uint8_t w_l = (uint8_t)((lag <= lag_full)
        ? 64u
        : (((uint32_t)(lag_zero - lag) * 64u) / (uint32_t)(lag_zero - lag_full)));
    const uint8_t w_r = (uint8_t)(((uint32_t)ovl + ovl_slack - 16u >= (uint32_t)lag)
        ? 64u
        : (((uint32_t)ovl + ovl_slack - (uint32_t)lag) * 4u));
    return min_u8(min_u8(w_d, w_o), min_u8(w_l, w_r));
}

static int16_t eval_ht_raw_q8(const hrm_params_t *p,
                              uint8_t i_pos, uint8_t i_slot, uint8_t i_pressed,
                              uint32_t i_press_ms, uint32_t i_rel_ms,
                              uint8_t j_pos, uint8_t j_pressed,
                              uint32_t j_press_ms, uint32_t j_rel_ms,
                              uint32_t now_ms) {
    if (i_slot >= HRM_NUM_SLOTS || j_pos >= HRM_NUM_POS) return 0;
    const hrm_hand_t hi = hrm_pos_hand(i_pos);
    const hrm_hand_t hj = hrm_pos_hand(j_pos);
    const bool same_hand_non_ent = (hi != HRM_HAND_NEUTRAL && hi == hj &&
                                    j_pos != HRM_POS_L_ENT && j_pos != HRM_POS_R_ENT);
    const uint8_t finger = hrm_slot_finger(i_slot);
    const uint16_t lag = clamp_u16_elapsed(j_press_ms, i_press_ms, 1000u);

    int32_t score = (int32_t)p->pair_log_lr_q4[i_slot][j_pos] * 16;
    if (same_hand_non_ent) {
        score += (int32_t)p->same_hand_ht_pen_q8;
    }

    if (!i_pressed) {
        const uint16_t d_i = clamp_u16_elapsed(i_rel_ms, i_press_ms, 1000u);
        const int32_t rel_i = (int32_t)eval_signed_lut_realtime_q8(p->release_lut_q4[finger], d_i);
        if (!j_pressed) {
            if (time_le_mod(j_rel_ms, i_rel_ms)) {
                uint16_t ovl_rel = clamp_u16_elapsed(j_rel_ms, j_press_ms, 300u);
                uint16_t trail = clamp_u16_elapsed(i_rel_ms, j_rel_ms, 300u);
                if (!same_hand_non_ent && j_pos != HRM_POS_SPC) {
                    uint16_t d_prel = clamp_u16_elapsed(j_rel_ms, i_press_ms, 1000u);
                    score += (int32_t)eval_signed_lut_realtime_q8(p->survival_lut_q4[finger], d_prel) - rel_i;
                }
                score += (int32_t)eval_signed_lut_realtime_q8(p->ovl_surv_lut_q4, ovl_rel);
                score += (int32_t)p->nested_rel_q8;
                score += (int32_t)eval_signed_lut_realtime_q8(p->trail_surv_lut_q4, trail);
            } else {
                uint16_t ovl_rel = clamp_u16_elapsed(i_rel_ms, j_press_ms, 300u);
                uint16_t skew = clamp_u16_elapsed(j_rel_ms, i_rel_ms, 300u);
                score += (int32_t)eval_signed_lut_realtime_q8(p->ovl_surv_lut_q4, ovl_rel);
                const uint8_t w_sim = sim_chord_weight_q6(p, i_pos, i_slot, i_press_ms, i_rel_ms, j_pos, j_press_ms);
                const int32_t fifo_term = (int32_t)eval_signed_lut_realtime_q8(p->fifo_lut_q4, skew);
                if (w_sim > 0u) {
                    const int32_t chord_term = (int32_t)eval_signed_lut_realtime_q8(p->survival_lut_q4[finger], d_i) - rel_i;
                    score += ((int32_t)w_sim * chord_term + (int32_t)(64u - w_sim) * fifo_term) / 64;
                } else {
                    score += fifo_term;
                }
            }
        } else {
            uint16_t ovl_rel = clamp_u16_elapsed(i_rel_ms, j_press_ms, 300u);
            uint16_t skew = clamp_u16_elapsed(now_ms, i_rel_ms, 300u);
            const uint8_t w_sim = sim_chord_weight_q6(p, i_pos, i_slot, i_press_ms, i_rel_ms, j_pos, j_press_ms);
            const int32_t fifo_term = (int32_t)eval_signed_lut_realtime_q8(p->fifo_lut_q4, skew);
            score += (int32_t)eval_signed_lut_realtime_q8(p->ovl_surv_lut_q4, ovl_rel);
            if (w_sim > 0u) {
                const int32_t chord_term = (int32_t)eval_signed_lut_realtime_q8(p->survival_lut_q4[finger], d_i) - rel_i;
                score += ((int32_t)w_sim * chord_term + (int32_t)(64u - w_sim) * fifo_term) / 64;
            } else {
                score += fifo_term;
            }
        }
    } else {
        if (!j_pressed) {
            uint16_t ovl_rel = clamp_u16_elapsed(j_rel_ms, j_press_ms, 300u);
            uint16_t trail = clamp_u16_elapsed(now_ms, j_rel_ms, 300u);
            score += (int32_t)eval_signed_lut_realtime_q8(p->ovl_surv_lut_q4, ovl_rel);
            score += (int32_t)p->nested_rel_q8;
            score += (int32_t)eval_signed_lut_realtime_q8(p->trail_surv_lut_q4, trail);
        } else {
            uint16_t ovl = clamp_u16_elapsed(now_ms, j_press_ms, 300u);
            if (score > 0 && lag > 80u && ovl < 18u) {
                score = (score * (int32_t)ovl) / 18;
            }
            score += (int32_t)eval_signed_lut_realtime_q8(p->ovl_surv_lut_q4, ovl);
        }
    }
    return clamp_q8(score);
}

static void eval_pair_raw_q8(const hrm_state_t *st,
                             uint32_t v_press_id,
                             uint8_t v_pos, uint8_t v_slot, uint8_t v_pressed,
                             uint32_t v_press_ms, uint32_t v_rel_ms,
                             uint8_t idx_w,
                             uint32_t now_ms,
                             int16_t *ht_out, int16_t *th_out, int16_t *hh_out,
                             bool *multimod_hit) {
    const hrm_params_t *p = st->params;
    const hrm_pending_t *kw = &st->pending[idx_w];

    *ht_out = eval_ht_raw_q8(p, v_pos, v_slot, v_pressed, v_press_ms, v_rel_ms,
                             kw->pos_id, kw->pressed, kw->press_ms, kw->release_ms, now_ms);
    *th_out = (!v_pressed && kw->pressed) ? (int16_t)0 : (int16_t)-384;

    const hrm_hand_t hv = hrm_pos_hand(v_pos);
    const hrm_hand_t hw = hrm_pos_hand(kw->pos_id);
    int32_t hh = 0;
    if (hv != HRM_HAND_NEUTRAL && hv == hw) {
        bool opp_nested = false;
        bool opp_down = false;
        if (v_pressed && kw->pressed) {
            for (uint8_t j = 0u; j < st->pending_len; ++j) {
                const hrm_pending_t *kj = &st->pending[j];
                const hrm_hand_t hj = hrm_pos_hand(kj->pos_id);
                if (hj == HRM_HAND_NEUTRAL || hj == hv) continue;
                if (kj->pressed) {
                    opp_down = true;
                } else if (j > idx_w) {
                    opp_nested = true;
                    break;
                }
            }
            if (!opp_nested && !opp_down) {
                for (uint8_t pos = 0u; pos < HRM_NUM_POS; ++pos) {
                    if (st->active_tap_down[pos]) {
                        const hrm_hand_t hj = hrm_pos_hand(pos);
                        const uint32_t diff = st->active_tap_press_id[pos] - v_press_id;
                        if (hj != HRM_HAND_NEUTRAL && hj != hv &&
                            diff != 0u && ((diff & 0x80000000u) == 0u)) {
                            opp_down = true;
                            break;
                        }
                    }
                }
            }
        }
        if (opp_nested) {
            hh = (int32_t)p->multimod_hh_bonus_q8;
            if (multimod_hit) *multimod_hit = true;
        } else if (opp_down) {
            hh = 384;
        } else if (!v_pressed || !kw->pressed) {
            hh = (int32_t)(*ht_out) - 512;
        } else {
            hh = (int32_t)p->pair_log_lr_q4[v_slot][kw->pos_id] * 16 +
                 (int32_t)p->same_hand_ht_pen_q8;
        }
    } else {
        hh = -256;
    }
    *hh_out = clamp_q8(hh);
}

/*
 * Dynamic active-parent factor graph (W <= 6 -> <= 64 states) with Layer-4 constraint:
 * when a pending A node takes z_A = 1, overlapping younger keys other than S are demoted
 * to plain Layer-4 keys (z_w = 0, no pair_th to younger HRMs).
 */
static void build_joint_table_q8(const hrm_state_t *st, uint32_t now_ms,
                                 uint8_t var_idx[HRM_MAX_PENDING],
                                 uint8_t *num_vars_out,
                                 int16_t state_energy[64],
                                 uint8_t state_valid[64],
                                 bool *multimod_active_out) {
    const hrm_params_t *p = st->params;
    uint8_t nvars = 0u;
    uint8_t var_a = 0xFFu;
    for (uint8_t i = 0u; i < st->pending_len && nvars < HRM_MAX_PENDING; ++i) {
        if (st->pending[i].hrm_slot != HRM_SLOT_NONE) {
            if (st->pending[i].hrm_slot == HRM_SLOT_A && var_a == 0xFFu) {
                var_a = nvars;
            }
            var_idx[nvars++] = i;
        }
    }
    *num_vars_out = nvars;
    *multimod_active_out = false;
    if (nvars == 0u) return;

    int16_t unary_h[HRM_MAX_PENDING];
    const uint8_t ctx = effective_host_ctx(st, now_ms);
    const hrm_app_regime_t reg = hrm_ctx_regime(ctx);

    for (uint8_t v = 0u; v < nvars; ++v) {
        const uint8_t p_idx = var_idx[v];
        const hrm_pending_t *k = &st->pending[p_idx];
        const uint8_t s = k->hrm_slot;
        const uint8_t finger = hrm_slot_finger(s);
        int32_t u = (int32_t)p->base_prior_q8[s] + (int32_t)k->flow_prev_q8;

        for (uint8_t pi = 0u; pi < st->parent_len; ++pi) {
            const hrm_parent_t *par = &st->parents[pi];
            const uint32_t pid_diff = k->press_id - par->press_id;
            const bool par_older = (pid_diff != 0u) && ((pid_diff & 0x80000000u) == 0u);
            const bool overlapped = (par->pressed != 0u) || time_lt_mod(k->press_ms, par->release_ms);
            if (par_older && overlapped) {
                int16_t p_ht = 0, p_th = 0, p_hh = 0;
                eval_pair_raw_q8(st, par->press_id, par->pos_id, par->hrm_slot, par->pressed,
                                 par->press_ms, par->release_ms,
                                 p_idx, now_ms, &p_ht, &p_th, &p_hh, multimod_active_out);
                u += par->decided_hold ? ((int32_t)p_hh - (int32_t)p_ht) : (int32_t)p_th;
            }
        }

        if ((uint8_t)reg < HRM_NUM_REGIMES) {
            u += (int32_t)p->regime_bias_q4[reg][s] * 16;
        }
        if (hrm_ctx_pointer_active(ctx)) {
            u += (int32_t)p->pointer_hold_boost_q8;
        }

        if (k->pressed) {
            uint16_t d = clamp_u16_elapsed(now_ms, k->press_ms, 1000u);
            u += (int32_t)eval_signed_lut_realtime_q8(p->survival_lut_q4[finger], d);
        } else {
            uint16_t d = clamp_u16_elapsed(k->release_ms, k->press_ms, 1000u);
            u += (int32_t)eval_signed_lut_realtime_q8(p->release_lut_q4[finger], d);
        }

        for (uint8_t j = (uint8_t)(p_idx + 1u); j < st->pending_len; ++j) {
            if (st->pending[j].hrm_slot == HRM_SLOT_NONE) {
                const hrm_pending_t *kj = &st->pending[j];
                if (pos_mo_switch_bit(kj->pos_id) >= 0 || kj->ext_action != (uint8_t)HRM_ACT_NONE) {
                    continue;
                }
                if (k->pressed || time_lt_mod(kj->press_ms, k->release_ms)) {
                    u += (int32_t)eval_ht_raw_q8(p, k->pos_id, s, k->pressed, k->press_ms, k->release_ms,
                                                 kj->pos_id, kj->pressed, kj->press_ms, kj->release_ms, now_ms);
                    break;
                }
            }
        }
        unary_h[v] = clamp_q8(u);
    }

    int16_t pair_ht[HRM_MAX_PENDING][HRM_MAX_PENDING];
    int16_t pair_th[HRM_MAX_PENDING][HRM_MAX_PENDING];
    int16_t pair_hh[HRM_MAX_PENDING][HRM_MAX_PENDING];
    for (uint8_t v = 0u; v < nvars; ++v) {
        const hrm_pending_t *kv = &st->pending[var_idx[v]];
        for (uint8_t w = (uint8_t)(v + 1u); w < nvars; ++w) {
            const hrm_pending_t *kw = &st->pending[var_idx[w]];
            if (kv->pressed || time_lt_mod(kw->press_ms, kv->release_ms)) {
                eval_pair_raw_q8(st, kv->press_id, kv->pos_id, kv->hrm_slot, kv->pressed, kv->press_ms, kv->release_ms,
                                 var_idx[w], now_ms, &pair_ht[v][w], &pair_th[v][w], &pair_hh[v][w],
                                 multimod_active_out);
            } else {
                pair_ht[v][w] = 0;
                pair_th[v][w] = 0;
                pair_hh[v][w] = 0;
            }
        }
    }

    const uint8_t num_states = (uint8_t)(1u << nvars);
    for (uint8_t mask = 0u; mask < num_states; ++mask) {
        bool valid = true;
        uint8_t demoted_mask = 0u;
        if (var_a != 0xFFu && ((mask & (uint8_t)(1u << var_a)) != 0u)) {
            const hrm_pending_t *ka = &st->pending[var_idx[var_a]];
            for (uint8_t w = (uint8_t)(var_a + 1u); w < nvars; ++w) {
                const hrm_pending_t *kw = &st->pending[var_idx[w]];
                const bool ovl_a = (ka->pressed != 0u) || time_lt_mod(kw->press_ms, ka->release_ms);
                if (ovl_a && kw->hrm_slot != HRM_SLOT_S) {
                    demoted_mask = (uint8_t)(demoted_mask | (uint8_t)(1u << w));
                    if ((mask & (uint8_t)(1u << w)) != 0u) {
                        valid = false;
                        break;
                    }
                }
            }
        }
        state_valid[mask] = valid ? 1u : 0u;
        if (!valid) {
            state_energy[mask] = HRM_Q_MIN;
            continue;
        }
        int32_t e = 0;
        for (uint8_t v = 0u; v < nvars; ++v) {
            if ((mask & (uint8_t)(1u << v)) != 0u) e += (int32_t)unary_h[v];
        }
        for (uint8_t v = 0u; v < nvars; ++v) {
            const uint8_t zv = (uint8_t)(((unsigned)mask >> v) & 1u);
            const bool v_demoted_plain = ((demoted_mask & (uint8_t)(1u << v)) != 0u);
            for (uint8_t w = (uint8_t)(v + 1u); w < nvars; ++w) {
                const uint8_t zw = (uint8_t)(((unsigned)mask >> w) & 1u);
                if (zv == 1u && zw == 0u) e += (int32_t)pair_ht[v][w];
                else if (zv == 0u && zw == 1u && !v_demoted_plain) e += (int32_t)pair_th[v][w];
                else if (zv == 1u && zw == 1u) e += (int32_t)pair_hh[v][w];
            }
        }
        state_energy[mask] = clamp_q8(e);
    }
}

static void eval_factor_graph_full_q8(const hrm_state_t *st, uint32_t now_ms,
                                      uint8_t var_idx[HRM_MAX_PENDING],
                                      uint8_t *num_vars_out,
                                      int16_t marg_q8[HRM_MAX_PENDING],
                                      bool *multimod_active_out) {
    int16_t state_energy[64];
    uint8_t state_valid[64];
    build_joint_table_q8(st, now_ms, var_idx, num_vars_out, state_energy, state_valid, multimod_active_out);
    const uint8_t nvars = *num_vars_out;
    if (nvars == 0u) return;

    const uint8_t num_states = (uint8_t)(1u << nvars);
    for (uint8_t v = 0u; v < nvars; ++v) {
        bool has_hi = false, has_lo = false;
        int16_t lse_hi = HRM_Q_MIN, lse_lo = HRM_Q_MIN;
        for (uint8_t mask = 0u; mask < num_states; ++mask) {
            if (!state_valid[mask]) continue;
            if ((mask & (uint8_t)(1u << v)) != 0u) {
                lse_hi = has_hi ? hrm_logsumexp_pair_q8(lse_hi, state_energy[mask]) : state_energy[mask];
                has_hi = true;
            } else {
                lse_lo = has_lo ? hrm_logsumexp_pair_q8(lse_lo, state_energy[mask]) : state_energy[mask];
                has_lo = true;
            }
        }
        if (!has_hi) {
            marg_q8[v] = HRM_Q_MIN;
        } else if (!has_lo) {
            marg_q8[v] = HRM_Q_MAX;
        } else {
            marg_q8[v] = clamp_q8((int32_t)lse_hi - (int32_t)lse_lo);
        }
    }
}

bool hrm_eval_marginals_q8(const hrm_state_t *st, uint32_t now_ms,
                           int16_t marg_out[HRM_MAX_PENDING], uint8_t *nvars_out) {
    uint8_t var_idx[HRM_MAX_PENDING];
    bool mm = false;
    eval_factor_graph_full_q8(st, now_ms, var_idx, nvars_out, marg_out, &mm);
    return *nvars_out > 0u;
}

uint8_t hrm_eval_conditional_on_head_q8(const hrm_state_t *st, uint32_t now_ms,
                                        bool assume_hold, int16_t cond_out[HRM_MAX_PENDING]) {
    uint8_t var_idx[HRM_MAX_PENDING];
    uint8_t nvars = 0u;
    int16_t state_energy[64];
    uint8_t state_valid[64];
    bool mm = false;
    build_joint_table_q8(st, now_ms, var_idx, &nvars, state_energy, state_valid, &mm);
    if (nvars <= 1u) return 0u;

    const hrm_pending_t *head = &st->pending[0];
    const uint8_t num_states = (uint8_t)(1u << nvars);
    const uint8_t target_z0 = assume_hold ? 1u : 0u;
    uint8_t out_len = 0u;

    for (uint8_t w = 1u; w < nvars; ++w) {
        const hrm_pending_t *kw = &st->pending[var_idx[w]];
        if (assume_hold && head->hrm_slot == HRM_SLOT_A &&
            (head->pressed != 0u || time_lt_mod(kw->press_ms, head->release_ms)) &&
            kw->hrm_slot != HRM_SLOT_S) {
            continue;
        }
        bool has_hi = false, has_lo = false;
        int16_t lse_hi = HRM_Q_MIN, lse_lo = HRM_Q_MIN;
        for (uint8_t mask = 0u; mask < num_states; ++mask) {
            if (!state_valid[mask] || (uint8_t)(mask & 1u) != target_z0) continue;
            if ((mask & (uint8_t)(1u << w)) != 0u) {
                lse_hi = has_hi ? hrm_logsumexp_pair_q8(lse_hi, state_energy[mask]) : state_energy[mask];
                has_hi = true;
            } else {
                lse_lo = has_lo ? hrm_logsumexp_pair_q8(lse_lo, state_energy[mask]) : state_energy[mask];
                has_lo = true;
            }
        }
        if (!has_hi) {
            cond_out[out_len++] = HRM_Q_MIN;
        } else if (!has_lo) {
            cond_out[out_len++] = HRM_Q_MAX;
        } else {
            cond_out[out_len++] = clamp_q8((int32_t)lse_hi - (int32_t)lse_lo);
        }
    }
    return out_len;
}

static void pop_pending_at(hrm_state_t *st, uint8_t idx) {
    for (uint8_t i = idx; (uint8_t)(i + 1u) < st->pending_len; ++i) {
        st->pending[i] = st->pending[i + 1u];
    }
    if (st->pending_len > 0u) st->pending_len--;
}

static int16_t effective_theta_star_q8(const hrm_state_t *st, uint8_t idx) {
    const hrm_params_t *p = st->params;
    const uint8_t s = st->pending[idx].hrm_slot;
    if ((uint8_t)(idx + 1u) < st->pending_len &&
        st->pending[idx + 1u].ext_action == (uint8_t)HRM_ACT_NONE) {
        const uint8_t partner = st->pending[idx + 1u].pos_id;
        return (int16_t)((int16_t)p->theta_star_pair_q4[s][partner] * 16);
    }
    return p->theta_star_lone_q8[s];
}

static void settle_hrm_head(hrm_state_t *st, bool decide_hold, int16_t final_ell_q8,
                            bool multimod, uint32_t now_ms) {
    const hrm_pending_t k = st->pending[0];
    const uint8_t slot = k.hrm_slot;

    uint8_t partner_pos = HRM_POS_OTHER;
    uint32_t target_press_id = 0u;
    uint16_t lag_ms = 0u;
    uint16_t ovl_ms = 0u;
    int16_t rel_skew_ms = 0;
    uint8_t flags = decide_hold ? HRM_DEC_FLAG_HOLD : 0u;
    if (k.speculated_tap) flags = (uint8_t)(flags | HRM_DEC_FLAG_SPECULATED);
    if (multimod) flags = (uint8_t)(flags | HRM_DEC_FLAG_MULTIMOD);

    if (st->pending_len >= 2u && st->pending[1].ext_action == (uint8_t)HRM_ACT_NONE) {
        const hrm_pending_t *p2 = &st->pending[1];
        partner_pos = p2->pos_id;
        target_press_id = p2->press_id;
        lag_ms = clamp_u16_elapsed(p2->press_ms, k.press_ms, 2000u);
        uint32_t k_end = k.pressed ? now_ms : k.release_ms;
        uint32_t p2_end = p2->pressed ? now_ms : p2->release_ms;
        uint32_t ovl_end = time_min_mod(k_end, p2_end);
        ovl_ms = clamp_u16_elapsed(ovl_end, p2->press_ms, 2000u);
        rel_skew_ms = signed_diff_ms(k_end, p2_end);
        if (!p2->pressed && (k.pressed || time_le_mod(p2->release_ms, k.release_ms))) {
            flags = (uint8_t)(flags | HRM_DEC_FLAG_NESTED);
        } else if (!k.pressed && (p2->pressed || time_lt_mod(k.release_ms, p2->release_ms))) {
            flags = (uint8_t)(flags | HRM_DEC_FLAG_FIFO);
        }
    }

    const uint8_t mods_before = st->active_holds_mask;

    if (decide_hold) {
        if (k.speculated_tap) {
            push_emit(st, HRM_EMIT_TAP_UP, k.pos_id, slot, HRM_ACT_NONE, k.press_id, now_ms);
            push_emit(st, HRM_EMIT_ROLLBACK_BSPC, HRM_POS_BSPC, HRM_SLOT_NONE, HRM_ACT_NONE, 0u, now_ms);
            flags = (uint8_t)(flags | HRM_DEC_FLAG_ROLLED_BACK);
        }
        push_emit(st, HRM_EMIT_HOLD_DOWN, k.pos_id, slot, hrm_slot_action(slot), k.press_id, now_ms);
        uint32_t last_ovl_pid = 0u;
        if (!k.pressed) {
            for (uint8_t i = 1u; i < st->pending_len; ++i) {
                if (time_lt_mod(st->pending[i].press_ms, k.release_ms)) {
                    last_ovl_pid = st->pending[i].press_id;
                }
            }
        }
        if (k.pressed || (last_ovl_pid != 0u && st->deferred_rel_len < HRM_MAX_DEFERRED_REL)) {
            if ((st->active_holds_mask & (1u << slot)) != 0u && st->active_hold_press_id[slot] != 0u) {
                push_emit(st, HRM_EMIT_HOLD_UP, k.pos_id, slot, hrm_slot_action(slot),
                          st->active_hold_press_id[slot], now_ms);
            }
            st->active_holds_mask = (uint8_t)(st->active_holds_mask | (uint8_t)(1u << slot));
            st->active_hold_press_id[slot] = k.press_id;
            if (!k.pressed) {
                hrm_deferred_rel_t *dr = &st->deferred_rel[st->deferred_rel_len++];
                dr->pos_id = k.pos_id;
                dr->hrm_slot = slot;
                dr->is_hold = 1u;
                dr->press_id = k.press_id;
                dr->release_ms = k.release_ms;
                dr->after_press_id = last_ovl_pid;
            }
        } else {
            push_emit(st, HRM_EMIT_HOLD_UP, k.pos_id, slot, hrm_slot_action(slot), k.press_id, now_ms);
        }
        if (!hrm_is_shift_slot(slot)) {
            st->has_last_flow = 0u;
            st->has_last_flow_press = 0u;
        }
        if (slot == HRM_SLOT_A) {
            for (uint8_t i = 1u; i < st->pending_len; ++i) {
                hrm_pending_t *pi = &st->pending[i];
                const bool ovl_a = (k.pressed != 0u) || time_lt_mod(pi->press_ms, k.release_ms);
                if (ovl_a && pi->hrm_slot != HRM_SLOT_NONE && pi->hrm_slot != HRM_SLOT_S) {
                    pi->hrm_slot = HRM_SLOT_NONE;
                }
            }
        }
    } else {
        if (!k.speculated_tap) {
            push_emit(st, HRM_EMIT_TAP_DOWN, k.pos_id, slot, HRM_ACT_NONE, k.press_id, now_ms);
        }
        if (k.pressed) {
            st->active_tap_down[k.pos_id] = 1u;
            st->active_tap_press_id[k.pos_id] = k.press_id;
        } else {
            push_emit(st, HRM_EMIT_TAP_UP, k.pos_id, slot, HRM_ACT_NONE, k.press_id, now_ms);
        }
        record_resolved_flow_tap(st, k.pos_id, mods_before, k.press_ms, k.pressed ? k.press_ms : k.release_ms);
    }

    hrm_telemetry_decision_t dec;
    dec.press_id = k.press_id;
    dec.boot_epoch = st->boot_epoch;
    dec.arm_id = st->arm_id;
    dec.hrm_slot = slot;
    dec.partner_pos = partner_pos;
    dec.prev_pos = k.prev_pos;
    dec.flags = flags;
    dec.host_ctx = k.host_ctx_snap;
    dec.decision_latency_ms = (k.speculated_tap && !decide_hold)
        ? 0u
        : clamp_u16_elapsed(now_ms, k.press_ms, 5000u);
    dec.dwell_ms = clamp_u16_elapsed(k.pressed ? now_ms : k.release_ms, k.press_ms, 5000u);
    dec.pre_gap_ms = k.pre_gap_ms;
    dec.lag_ms = lag_ms;
    dec.overlap_ms = ovl_ms;
    dec.rel_skew_ms = rel_skew_ms;
    dec.ewma_iki_ms = k.ewma_snap_ms;
    dec.final_log_odds_q8 = final_ell_q8;
    dec.outcome = HRM_OUTCOME_PENDING;

    observe_resolved_for_repair(st, k.pos_id, k.press_id, decide_hold,
                                decide_hold ? hrm_slot_action(slot) : HRM_ACT_NONE,
                                mods_before, now_ms);
    record_decision_history(st, &dec, target_press_id, k.press_ms,
                            k.pressed ? 0u : k.release_ms, now_ms);

    pop_pending_at(st, 0u);
    if (st->pending_len > 0u) {
        push_active_parent(st, &k, decide_hold);
    }
    drain_deferred_releases(st, now_ms);
    prune_dead_parents(st);
}

static void flush_leading_plain(hrm_state_t *st, uint32_t now_ms) {
    while (st->pending_len > 0u && st->pending[0].hrm_slot == HRM_SLOT_NONE) {
        if (st->pending_len == 1u &&
            st->pending[0].pos_id == HRM_POS_SLSH &&
            st->pending[0].pressed != 0u &&
            elapsed_u32(now_ms, st->pending[0].press_ms) < HRM_SLSH_INVERT_MS) {
            break;
        }
        const hrm_pending_t k = st->pending[0];
        const uint8_t mods_before = st->active_holds_mask;
        push_emit(st, HRM_EMIT_TAP_DOWN, k.pos_id, HRM_SLOT_NONE, HRM_ACT_NONE, k.press_id, now_ms);
        if (k.pressed) {
            st->active_tap_down[k.pos_id] = 1u;
            st->active_tap_press_id[k.pos_id] = k.press_id;
        } else {
            push_emit(st, HRM_EMIT_TAP_UP, k.pos_id, HRM_SLOT_NONE, HRM_ACT_NONE, k.press_id, now_ms);
        }
        observe_resolved_for_repair(st, k.pos_id, k.press_id, false,
                                    (hrm_hold_action_t)k.ext_action, mods_before, now_ms);
        record_resolved_flow_tap(st, k.pos_id, mods_before, k.press_ms, k.pressed ? k.press_ms : k.release_ms);
        pop_pending_at(st, 0u);
        drain_deferred_releases(st, now_ms);
        prune_dead_parents(st);
    }
}

/* Read-only evaluation of whether pending[0] (an HRM candidate) settles at now_ms.
 * Shared by resolve_pending and hrm_next_housekeeping_ms_bounded. */
static bool evaluate_hrm_head(const hrm_state_t *st, uint32_t now_ms,
                              bool *decide_hold_out, int16_t *ell0_out, bool *multimod_out) {
    const hrm_params_t *p = st->params;
    uint8_t var_idx[HRM_MAX_PENDING];
    uint8_t nvars = 0u;
    int16_t marg_q8[HRM_MAX_PENDING];
    bool multimod = false;
    eval_factor_graph_full_q8(st, now_ms, var_idx, &nvars, marg_q8, &multimod);
    if (nvars == 0u) return false;

    const hrm_pending_t *k0 = &st->pending[0];
    const uint8_t s0 = k0->hrm_slot;
    const bool has_partner = (st->pending_len >= 2u) &&
                             (st->pending[1].ext_action == (uint8_t)HRM_ACT_NONE);
    const uint8_t partner0 = has_partner ? st->pending[1].pos_id : HRM_POS_OTHER;
    const uint8_t dp_cls = hrm_dp_class(s0, partner0);
    const uint8_t phase = !has_partner
        ? 0u
        : (st->pending[1].pressed ? 1u : 2u);
    const int16_t ell0 = marg_q8[0];
    const int16_t theta0 = effective_theta_star_q8(st, 0u);
    const uint16_t dwell0 = clamp_u16_elapsed(k0->pressed ? now_ms : k0->release_ms, k0->press_ms, 1000u);

    const int16_t hold_margin = eval_dp_margin_realtime_q8(p->dp_hold_margin_lut_q4[dp_cls][phase], dwell0);
    const int16_t tap_margin  = eval_dp_margin_realtime_q8(p->dp_tap_margin_lut_q4[dp_cls][phase], dwell0);
    const int16_t pair_theta0 = (int16_t)((int16_t)p->theta_star_pair_q4[s0][partner0] * 16);
    const int16_t tap_theta0  = (theta0 < pair_theta0) ? theta0 : pair_theta0;
    const int16_t b_hold0 = sat_add_q8(theta0, hold_margin);
    const int16_t b_tap0  = sat_sub_q8(tap_theta0, tap_margin);

    const hrm_hand_t h0 = hrm_pos_hand(k0->pos_id);
    bool same_hand_comod_down = false;
    if (k0->pressed != 0u && h0 != HRM_HAND_NEUTRAL) {
        for (uint8_t j = 1u; j < st->pending_len; ++j) {
            if (st->pending[j].pressed != 0u &&
                st->pending[j].hrm_slot != HRM_SLOT_NONE &&
                hrm_pos_hand(st->pending[j].pos_id) == h0) {
                same_hand_comod_down = true;
                break;
            }
        }
    }

    if (ell0 >= b_hold0 || (same_hand_comod_down && dwell0 >= 300u)) {
        *decide_hold_out = true;
        *ell0_out = ell0;
        *multimod_out = multimod;
        return true;
    }
    if (!same_hand_comod_down && ell0 <= b_tap0) {
        *decide_hold_out = false;
        *ell0_out = ell0;
        *multimod_out = false;
        return true;
    }
    if (!k0->pressed || dwell0 >= 300u || st->pending_len >= HRM_MAX_PENDING) {
        *decide_hold_out = (ell0 >= theta0);
        *ell0_out = ell0;
        *multimod_out = multimod;
        return true;
    }
    if (st->pending_len >= 2u && !st->pending[1].pressed) {
        uint16_t waited = clamp_u16_elapsed(now_ms, st->pending[1].release_ms, 5000u);
        uint16_t cap = (p->trailing_cap_ms > 0) ? (uint16_t)p->trailing_cap_ms : 0u;
        if (waited >= cap) {
            *decide_hold_out = (ell0 >= theta0);
            *ell0_out = ell0;
            *multimod_out = multimod;
            return true;
        }
    }
    return false;
}

static void resolve_pending(hrm_state_t *st, uint32_t now_ms) {
    for (;;) {
        flush_leading_plain(st, now_ms);
        drain_deferred_releases(st, now_ms);
        prune_dead_parents(st);
        if (st->pending_len == 0u) return;

        bool decide_hold = false;
        int16_t ell0 = 0;
        bool multimod = false;
        if (!evaluate_hrm_head(st, now_ms, &decide_hold, &ell0, &multimod)) {
            return;
        }
        settle_hrm_head(st, decide_hold, ell0, multimod, now_ms);
    }
}

static bool next_pending_settle_ms(const hrm_state_t *st, uint32_t now_ms,
                                   uint32_t max_lookahead, uint32_t *out_ms) {
    if (st->pending_len == 0u) return false;
    const hrm_pending_t *k0 = &st->pending[0];
    if (k0->hrm_slot == HRM_SLOT_NONE) {
        if (st->pending_len == 1u && k0->pos_id == HRM_POS_SLSH && k0->pressed != 0u) {
            uint32_t rem = sat_sub_u32(HRM_SLSH_INVERT_MS, elapsed_u32(now_ms, k0->press_ms));
            if (rem <= max_lookahead) {
                *out_ms = rem;
                return true;
            }
            return false;
        }
        *out_ms = 0u;
        return true;
    }
    if (!k0->pressed || st->pending_len >= HRM_MAX_PENDING) {
        *out_ms = 0u;
        return true;
    }
    uint32_t horizon = sat_sub_u32(300u, elapsed_u32(now_ms, k0->press_ms));
    if (st->pending_len >= 2u && !st->pending[1].pressed) {
        uint32_t cap = (st->params->trailing_cap_ms > 0) ? (uint32_t)st->params->trailing_cap_ms : 0u;
        uint32_t dt_trail = sat_sub_u32(cap, elapsed_u32(now_ms, st->pending[1].release_ms));
        if (dt_trail < horizon) horizon = dt_trail;
    }
    uint32_t scan_end = (horizon < max_lookahead) ? horizon : max_lookahead;
    for (uint32_t dt = 0u; ; ++dt) {
        bool dh = false, mm = false;
        int16_t ell = 0;
        if (evaluate_hrm_head(st, now_ms + dt, &dh, &ell, &mm)) {
            *out_ms = dt;
            return true;
        }
        if (dt == scan_end) break;
    }
    return false;
}

bool hrm_next_housekeeping_ms_bounded(const hrm_state_t *st, uint32_t now_ms,
                                      uint32_t max_lookahead, uint32_t *out_ms) {
    bool has_best = false;
    uint32_t best = 0u;

    if (st->pending_len > 0u) {
        uint32_t rem = 0u;
        if (next_pending_settle_ms(st, now_ms, max_lookahead, &rem)) {
            best = rem;
            has_best = true;
        }
    }
    if (st->has_last_flow) {
        uint32_t rem = sat_sub_u32(2001u, elapsed_u32(now_ms, st->last_flow_ms));
        if (!has_best || rem < best) { best = rem; has_best = true; }
    }
    if (st->has_last_flow_press) {
        uint32_t rem = sat_sub_u32(2001u, elapsed_u32(now_ms, st->last_flow_press_ms));
        if (!has_best || rem < best) { best = rem; has_best = true; }
    }
    if (hrm_ctx_pointer_active(st->host_ctx)) {
        uint32_t rem = sat_sub_u32(401u, elapsed_u32(now_ms, st->pointer_last_ms));
        if (!has_best || rem < best) { best = rem; has_best = true; }
    }
    for (uint8_t idx = 0u; idx < st->history_len; ++idx) {
        uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u - idx) % HRM_HISTORY_LEN);
        const hrm_history_entry_t *h = &st->history[pos];
        if (h->outcome == HRM_OUTCOME_PENDING) {
            uint32_t rem = sat_sub_u32(5001u, elapsed_u32(now_ms, h->resolved_ms));
            if (!has_best || rem < best) { best = rem; has_best = true; }
        }
    }
    if (has_best) *out_ms = best;
    return has_best;
}

void hrm_init(hrm_state_t *st, const hrm_params_t *params, uint16_t boot_epoch, uint8_t arm_id) {
    st->params = params;
    st->pending_len = 0u;
    st->parent_len = 0u;
    st->deferred_rel_len = 0u;
    st->active_holds_mask = 0u;
    st->active_mo_mask = 0u;
    st->external_nonshift_mod = 0u;
    for (uint8_t i = 0u; i < 4u; ++i) {
        st->ext_mod_act[i] = 0u;
        st->ext_mod_pid[i] = 0u;
    }
    for (uint8_t s = 0u; s < HRM_NUM_SLOTS; ++s) st->active_hold_press_id[s] = 0u;
    for (uint8_t k = 0u; k < HRM_NUM_POS; ++k) {
        st->active_tap_down[k] = 0u;
        st->active_tap_press_id[k] = 0u;
    }
    st->last_flow_ms = 0u;
    st->has_last_flow = 0u;
    st->last_flow_press_ms = 0u;
    st->has_last_flow_press = 0u;
    st->last_resolved_tap_pos = HRM_POS_OTHER;
    st->ewma_iki_ms = 115u;
    st->host_ctx = 0u;
    st->pointer_last_ms = 0u;
    st->boot_epoch = boot_epoch;
    st->arm_id = arm_id;
    st->next_press_id = 1u;
    st->next_edge_seq = 1u;
    st->overflow_drops = 0u;
    st->history_head = 0u;
    st->history_len = 0u;
    st->emit_len = 0u;
    st->decision_len = 0u;
    st->repair_len = 0u;
    st->raw_edge_len = 0u;
}

void hrm_bind_params(hrm_state_t *st, const hrm_params_t *params) {
    st->params = params;
}

void hrm_clear_outputs(hrm_state_t *st) {
    st->emit_len = 0u;
    st->decision_len = 0u;
    st->repair_len = 0u;
    st->raw_edge_len = 0u;
}

void hrm_set_host_context(hrm_state_t *st, uint8_t ctx_byte, uint32_t now_ms) {
    st->host_ctx = ctx_byte;
    if (hrm_ctx_pointer_active(ctx_byte)) {
        st->pointer_last_ms = now_ms;
    }
}

void hrm_set_external_nonshift_mod(hrm_state_t *st, bool active) {
    st->external_nonshift_mod = active ? 1u : 0u;
}

void hrm_record_external_raw_edge(hrm_state_t *st, uint8_t pos_id, bool pressed,
                                  uint32_t now_ms, uint32_t pid) {
    const uint8_t ctx_now = effective_host_ctx(st, now_ms);
    push_raw_edge(st, pos_id, pressed, pressed ? pid : 0u, ctx_now, now_ms);
}

bool hrm_has_pending(const hrm_state_t *st) {
    return st->pending_len > 0u;
}

void hrm_mark_annoyance(hrm_state_t *st, uint32_t now_ms) {
    if (st->history_len == 0u) return;
    uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u) % HRM_HISTORY_LEN);
    hrm_history_entry_t *h = &st->history[pos];
    if (h->outcome == HRM_OUTCOME_AMBIGUOUS) return;
    uint32_t raw_elapsed = elapsed_u32(now_ms, h->resolved_ms);
    if (raw_elapsed <= 5000u) {
        h->outcome = HRM_OUTCOME_MANUAL_MARK;
        push_repair(st, h->press_id, HRM_OUTCOME_MANUAL_MARK, (uint16_t)raw_elapsed);
    }
}

void hrm_on_key_event(hrm_state_t *st, uint8_t pos_id, bool pressed, uint32_t now_ms) {
    hrm_on_key_event_with_pid(st, pos_id, pressed, now_ms, 0u);
}

static uint8_t physical_holds_mask(const hrm_state_t *st) {
    uint8_t mask = st->active_holds_mask;
    for (uint8_t i = 0u; i < st->deferred_rel_len; ++i) {
        if (st->deferred_rel[i].is_hold) {
            mask = (uint8_t)(mask & (uint8_t)(~(1u << st->deferred_rel[i].hrm_slot)));
        }
    }
    return mask;
}

void hrm_on_key_event_with_pid(hrm_state_t *st, uint8_t pos_id, bool pressed,
                               uint32_t now_ms, uint32_t caller_press_id) {
    const uint8_t auto_act = (pos_id == HRM_POS_LSFT)
        ? (uint8_t)HRM_ACT_LSFT
        : (uint8_t)HRM_ACT_NONE;
    hrm_on_ext_mod_event_with_pid(st, pos_id, auto_act, pressed, now_ms, caller_press_id);
}

void hrm_on_ext_mod_event_with_pid(hrm_state_t *st, uint8_t pos_id, uint8_t ext_action,
                                   bool pressed, uint32_t now_ms, uint32_t caller_press_id) {
    if (pos_id >= HRM_NUM_POS) pos_id = HRM_POS_OTHER;
    if (ext_action >= 8u) ext_action = (uint8_t)HRM_ACT_NONE;

    const uint8_t phys_holds = physical_holds_mask(st);

    const int8_t mo_bit = pos_mo_switch_bit(pos_id);
    if (mo_bit >= 0) {
        if (pressed) {
            if ((phys_holds & (1u << HRM_SLOT_A)) == 0u) {
                st->active_mo_mask = (uint8_t)(st->active_mo_mask | (uint8_t)(1u << (uint8_t)mo_bit));
            }
        } else {
            st->active_mo_mask = (uint8_t)(st->active_mo_mask & (uint8_t)(~(1u << (uint8_t)mo_bit)));
        }
    }

    const uint8_t layer_mask = hrm_compute_layer_mask(st->active_mo_mask, phys_holds);
    const uint8_t slot = hrm_pos_to_slot_on_layer(pos_id, layer_mask);
    const uint8_t ctx_now = effective_host_ctx(st, now_ms);

    if (pressed) {
        uint32_t pid = caller_press_id;
        if (pid == 0u) {
            pid = st->next_press_id++;
            if (st->next_press_id == 0u) st->next_press_id = 1u;
        }

        push_raw_edge(st, pos_id, true, pid, ctx_now, now_ms);
        track_ext_mod_state(st, pos_id, ext_action, true, pid);

        uint16_t pre_gap = 2000u;
        if (st->has_last_flow) {
            pre_gap = clamp_u16_elapsed(now_ms, st->last_flow_ms, 2000u);
        }

        const bool defer_slsh_for_f = (pos_id == HRM_POS_SLSH) &&
                                      (layer_mask == 0u) &&
                                      (st->active_holds_mask == 0u) &&
                                      (st->external_nonshift_mod == 0u) &&
                                      (st->active_tap_down[HRM_POS_LSFT] == 0u) &&
                                      (st->active_tap_down[HRM_POS_SLSH] == 0u);
        if (st->pending_len == 0u && slot == HRM_SLOT_NONE && !defer_slsh_for_f) {
            const uint8_t mods_before = st->active_holds_mask;
            push_emit(st, HRM_EMIT_TAP_DOWN, pos_id, HRM_SLOT_NONE, HRM_ACT_NONE, pid, now_ms);
            st->active_tap_down[pos_id] = 1u;
            st->active_tap_press_id[pos_id] = pid;
            observe_resolved_for_repair(st, pos_id, pid, false,
                                        (hrm_hold_action_t)ext_action, mods_before, now_ms);
            record_resolved_flow_tap(st, pos_id, mods_before, now_ms, now_ms);
            return;
        }

        if (st->pending_len >= HRM_MAX_PENDING) {
            resolve_pending(st, now_ms);
        }
        hrm_pending_t new_entry;
        new_entry.press_id = pid;
        new_entry.pos_id = pos_id;
        new_entry.hrm_slot = slot;
        new_entry.prev_pos = st->last_resolved_tap_pos;
        new_entry.pressed = 1u;
        new_entry.speculated_tap = 0u;
        new_entry.host_ctx_snap = ctx_now;
        new_entry.ext_action = (slot == HRM_SLOT_NONE) ? ext_action : (uint8_t)HRM_ACT_NONE;
        new_entry.pre_gap_ms = pre_gap;
        new_entry.ewma_snap_ms = st->ewma_iki_ms;
        new_entry.press_ms = now_ms;
        new_entry.release_ms = 0u;

        int16_t flow_prev = 0;
        if (slot != HRM_SLOT_NONE) {
            const uint8_t non_shift_holds = (uint8_t)(st->active_holds_mask &
                (uint8_t)(~((1u << HRM_SLOT_F) | (1u << HRM_SLOT_J))));
            if (non_shift_holds == 0u && st->external_nonshift_mod == 0u) {
                const uint8_t fcls = hrm_is_shift_slot(slot) ? 1u : 0u;
                flow_prev = eval_signed_lut_realtime_q8(st->params->flow_lut_q4[fcls], pre_gap);
            }
        }
        new_entry.flow_prev_q8 = flow_prev;

        if (st->pending_len == 1u &&
            st->pending[0].pos_id == HRM_POS_SLSH &&
            st->pending[0].hrm_slot == HRM_SLOT_NONE &&
            st->pending[0].pressed != 0u &&
            slot == HRM_SLOT_F &&
            elapsed_u32(now_ms, st->pending[0].press_ms) < HRM_SLSH_INVERT_MS) {
            /* Cross-hand `/` + `F` chord inversion when typing `?`. */
            hrm_pending_t slsh = st->pending[0];
            slsh.press_ms = now_ms;
            st->pending[0] = new_entry;
            st->pending[1] = slsh;
            st->pending_len = 2u;
        } else {
            st->pending[st->pending_len++] = new_entry;
        }

        resolve_pending(st, now_ms);

        if (st->params->allow_speculative_tap && st->pending_len == 1u &&
            st->pending[0].press_id == pid && hrm_is_shift_slot(slot) &&
            st->active_holds_mask == 0u && hrm_ctx_text_reversible(st->pending[0].host_ctx_snap)) {
            st->pending[0].speculated_tap = 1u;
            push_emit(st, HRM_EMIT_SPEC_TAP_DOWN, pos_id, slot, HRM_ACT_NONE, pid, now_ms);
        }
    } else {
        push_raw_edge(st, pos_id, false, 0u, ctx_now, now_ms);
        track_ext_mod_state(st, pos_id, ext_action, false, caller_press_id);

        for (uint8_t pi = 0u; pi < st->parent_len; ++pi) {
            if (st->parents[pi].pos_id == pos_id && st->parents[pi].pressed) {
                st->parents[pi].pressed = 0u;
                st->parents[pi].release_ms = now_ms;
            }
        }

        for (uint8_t i = 0u; i < st->pending_len; ++i) {
            const bool matched = (caller_press_id != 0u)
                ? (st->pending[i].press_id == caller_press_id)
                : (st->pending[i].pos_id == pos_id);
            if (matched && st->pending[i].pressed != 0u) {
                st->pending[i].pressed = 0u;
                st->pending[i].release_ms = now_ms;
                resolve_pending(st, now_ms);
                return;
            }
        }

        if (pos_id == HRM_POS_OTHER && caller_press_id != 0u) {
            mark_history_released(st, caller_press_id, now_ms);
            if (st->pending_len > 0u && st->deferred_rel_len < HRM_MAX_DEFERRED_REL) {
                hrm_deferred_rel_t *dr = &st->deferred_rel[st->deferred_rel_len++];
                dr->pos_id = HRM_POS_OTHER;
                dr->hrm_slot = HRM_SLOT_NONE;
                dr->is_hold = 0u;
                dr->press_id = caller_press_id;
                dr->release_ms = now_ms;
                dr->after_press_id = st->pending[st->pending_len - 1u].press_id;
                resolve_pending(st, now_ms);
                return;
            }
            if (st->active_tap_press_id[HRM_POS_OTHER] == caller_press_id) {
                st->active_tap_down[HRM_POS_OTHER] = 0u;
                st->active_tap_press_id[HRM_POS_OTHER] = 0u;
            }
            push_emit(st, HRM_EMIT_TAP_UP, HRM_POS_OTHER, HRM_SLOT_NONE,
                      HRM_ACT_NONE, caller_press_id, now_ms);
            return;
        }

        const uint8_t base_slot = hrm_pos_to_slot(pos_id);
        if (base_slot != HRM_SLOT_NONE && ((st->active_holds_mask & (1u << base_slot)) != 0u)) {
            if (st->pending_len > 0u && st->deferred_rel_len < HRM_MAX_DEFERRED_REL) {
                hrm_deferred_rel_t *dr = &st->deferred_rel[st->deferred_rel_len++];
                dr->pos_id = pos_id;
                dr->hrm_slot = base_slot;
                dr->is_hold = 1u;
                dr->press_id = st->active_hold_press_id[base_slot];
                dr->release_ms = now_ms;
                dr->after_press_id = st->pending[st->pending_len - 1u].press_id;
                resolve_pending(st, now_ms);
                return;
            }
            const uint32_t pid = st->active_hold_press_id[base_slot];
            st->active_holds_mask = (uint8_t)(st->active_holds_mask & (uint8_t)(~(1u << base_slot)));
            st->active_hold_press_id[base_slot] = 0u;
            push_emit(st, HRM_EMIT_HOLD_UP, pos_id, base_slot, hrm_slot_action(base_slot), pid, now_ms);
            return;
        }

        if (st->active_tap_down[pos_id]) {
            const uint32_t tap_pid = (caller_press_id != 0u)
                ? caller_press_id
                : st->active_tap_press_id[pos_id];
            mark_history_released(st, tap_pid, now_ms);
            if (st->pending_len > 0u && st->deferred_rel_len < HRM_MAX_DEFERRED_REL) {
                hrm_deferred_rel_t *dr = &st->deferred_rel[st->deferred_rel_len++];
                dr->pos_id = pos_id;
                dr->hrm_slot = HRM_SLOT_NONE;
                dr->is_hold = 0u;
                dr->press_id = st->active_tap_press_id[pos_id];
                dr->release_ms = now_ms;
                dr->after_press_id = st->pending[st->pending_len - 1u].press_id;
                resolve_pending(st, now_ms);
                return;
            }
            const uint32_t pid = st->active_tap_press_id[pos_id];
            st->active_tap_down[pos_id] = 0u;
            st->active_tap_press_id[pos_id] = 0u;
            push_emit(st, HRM_EMIT_TAP_UP, pos_id, HRM_SLOT_NONE, HRM_ACT_NONE, pid, now_ms);
            const uint8_t non_shift_holds = (uint8_t)(st->active_holds_mask &
                (uint8_t)(~((1u << HRM_SLOT_F) | (1u << HRM_SLOT_J))));
            if (st->has_last_flow != 0u && hrm_is_flow_pos(pos_id) &&
                non_shift_holds == 0u && st->external_nonshift_mod == 0u) {
                st->last_flow_ms = now_ms;
            }
        }
    }
}

void hrm_on_tick(hrm_state_t *st, uint32_t now_ms) {
    if (st->has_last_flow && elapsed_u32(now_ms, st->last_flow_ms) > 2000u) {
        st->has_last_flow = 0u;
    }
    if (st->has_last_flow_press && elapsed_u32(now_ms, st->last_flow_press_ms) > 2000u) {
        st->has_last_flow_press = 0u;
    }
    if (hrm_ctx_pointer_active(st->host_ctx) && elapsed_u32(now_ms, st->pointer_last_ms) > 400u) {
        st->host_ctx = (uint8_t)(st->host_ctx & (uint8_t)(~HRM_CTX_POINTER_ACTIVE));
    }
    for (uint8_t idx = 0u; idx < st->history_len; ++idx) {
        uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u - idx) % HRM_HISTORY_LEN);
        hrm_history_entry_t *h = &st->history[pos];
        if (h->outcome == HRM_OUTCOME_PENDING && elapsed_u32(now_ms, h->resolved_ms) > 5000u) {
            if (h->clean_after >= 3u) {
                h->outcome = HRM_OUTCOME_CONFIRMED;
                push_repair(st, h->press_id, HRM_OUTCOME_CONFIRMED, 5000u);
            } else {
                h->outcome = HRM_OUTCOME_AMBIGUOUS;
            }
        }
    }

    if (st->pending_len > 0u) {
        resolve_pending(st, now_ms);
    }
}

void hrm_on_usb_suspend_resume(hrm_state_t *st) {
    st->has_last_flow = 0u;
    st->has_last_flow_press = 0u;
    st->host_ctx = (uint8_t)(st->host_ctx & (uint8_t)(~HRM_CTX_POINTER_ACTIVE));
    for (uint8_t idx = 0u; idx < st->history_len; ++idx) {
        uint8_t pos = (uint8_t)((st->history_head + HRM_HISTORY_LEN - 1u - idx) % HRM_HISTORY_LEN);
        if (st->history[pos].outcome == HRM_OUTCOME_PENDING) {
            st->history[pos].outcome = HRM_OUTCOME_AMBIGUOUS;
        }
    }
}

void hrm_reset_transient_state(hrm_state_t *st) {
    st->pending_len = 0u;
    st->parent_len = 0u;
    st->deferred_rel_len = 0u;
    st->active_holds_mask = 0u;
    st->active_mo_mask = 0u;
    st->external_nonshift_mod = 0u;
    for (uint8_t i = 0u; i < 4u; ++i) {
        st->ext_mod_act[i] = 0u;
        st->ext_mod_pid[i] = 0u;
    }
    for (uint8_t s = 0u; s < HRM_NUM_SLOTS; ++s) st->active_hold_press_id[s] = 0u;
    for (uint8_t k = 0u; k < HRM_NUM_POS; ++k) {
        st->active_tap_down[k] = 0u;
        st->active_tap_press_id[k] = 0u;
    }
    st->has_last_flow = 0u;
    st->has_last_flow_press = 0u;
    st->emit_len = 0u;
}

uint32_t hrm_sizeof_params(void) {
    return (uint32_t)sizeof(hrm_params_t);
}

uint32_t hrm_sizeof_state(void) {
    return (uint32_t)sizeof(hrm_state_t);
}

void hrm_ffi_set_output_lens(hrm_state_t *st, uint8_t emit_len, uint8_t dec_len,
                             uint8_t rep_len, uint8_t edge_len) {
    st->emit_len = (emit_len <= HRM_MAX_EMIT_EVENTS) ? emit_len : HRM_MAX_EMIT_EVENTS;
    st->decision_len = (dec_len <= HRM_MAX_PENDING) ? dec_len : HRM_MAX_PENDING;
    st->repair_len = (rep_len <= HRM_MAX_REPAIR_EVENTS) ? rep_len : HRM_MAX_REPAIR_EVENTS;
    st->raw_edge_len = (edge_len <= 4u) ? edge_len : 4u;
}

void hrm_ffi_read_status(const hrm_state_t *st, uint8_t *active_holds_mask,
                         uint16_t *ewma_iki_ms, uint16_t *overflow_drops,
                         uint8_t *emit_len, uint8_t *dec_len,
                         uint8_t *rep_len, uint8_t *edge_len) {
    *active_holds_mask = st->active_holds_mask;
    *ewma_iki_ms = st->ewma_iki_ms;
    *overflow_drops = st->overflow_drops;
    *emit_len = st->emit_len;
    *dec_len = st->decision_len;
    *rep_len = st->repair_len;
    *edge_len = st->raw_edge_len;
}

const hrm_emit_t *hrm_ffi_emits(const hrm_state_t *st) {
    return st->emits;
}

const hrm_telemetry_decision_t *hrm_ffi_decisions(const hrm_state_t *st) {
    return st->decisions;
}

const hrm_telemetry_repair_t *hrm_ffi_repairs(const hrm_state_t *st) {
    return st->repairs;
}

const hrm_raw_edge_t *hrm_ffi_raw_edges(const hrm_state_t *st) {
    return st->raw_edges;
}
