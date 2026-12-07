#ifndef HRM_CORNE_DEFAULT_H
#define HRM_CORNE_DEFAULT_H

#include "hrm_kernel.h"

/*
 * Default Corne rev4.1 parameter table.
 *
 *   1. survival_lut_q4 and release_lut_q4 are derived from a normalized 2-component
 *      Log-Normal dwell PMF pair (f_T, f_H) per finger in src/dp_policy.rs.
 *   2. dp_hold_margin_lut_q4[6][3][16] and dp_tap_margin_lut_q4[6][3][16] (576 bytes total) are
 *      compiled from the 3-phase uniform logit-grid Bellman DP solver at the kernel's
 *      6 loss ratios (1.5/1.2, 8/2, 12/2, 14/2, 25/2, 35/2; forward policy regret <= 0.00064).
 *   3. Generative evidence (pair_log_lr_q4) is separated from partner-specific action
 *      thresholds theta_star_pair_q4[slot][partner] = 16 * ln(L_HT / L_TH).
 *   4. Speculative Tap defaults to OFF (0) for generic HID.
 */
static inline uint32_t hrm_fnv1a_mix(uint32_t h, const void *ptr, size_t len) {
    const uint8_t *bytes = (const uint8_t *)ptr;
    for (size_t i = 0; i < len; ++i) {
        h ^= (uint32_t)bytes[i];
        h *= 16777619u;
    }
    return h;
}

static inline uint32_t hrm_fnv1a_mix_i16(uint32_t h, int16_t v) {
    uint16_t u = (uint16_t)v;
    uint8_t b[2] = { (uint8_t)(u & 0xFFu), (uint8_t)((u >> 8u) & 0xFFu) };
    return hrm_fnv1a_mix(h, b, 2u);
}

/* Padding-free field-order FNV-1a hash matching Rust `HrmParams::compute_hash()` bit-for-bit
 * across both x86_64 and RP2040 Cortex-M0+! */
static inline uint32_t hrm_fnv1a_params(const hrm_params_t *p) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < HRM_NUM_SLOTS; ++i) h = hrm_fnv1a_mix_i16(h, p->base_prior_q8[i]);
    h = hrm_fnv1a_mix(h, p->pair_log_lr_q4, sizeof(p->pair_log_lr_q4));
    h = hrm_fnv1a_mix(h, p->flow_lut_q4, sizeof(p->flow_lut_q4));
    h = hrm_fnv1a_mix(h, p->survival_lut_q4, sizeof(p->survival_lut_q4));
    h = hrm_fnv1a_mix(h, p->release_lut_q4, sizeof(p->release_lut_q4));
    h = hrm_fnv1a_mix(h, p->regime_bias_q4, sizeof(p->regime_bias_q4));
    h = hrm_fnv1a_mix_i16(h, p->pointer_hold_boost_q8);
    h = hrm_fnv1a_mix(h, p->theta_star_pair_q4, sizeof(p->theta_star_pair_q4));
    for (size_t i = 0; i < HRM_NUM_SLOTS; ++i) h = hrm_fnv1a_mix_i16(h, p->theta_star_lone_q8[i]);
    h = hrm_fnv1a_mix(h, p->dp_hold_margin_lut_q4, sizeof(p->dp_hold_margin_lut_q4));
    h = hrm_fnv1a_mix(h, p->dp_tap_margin_lut_q4, sizeof(p->dp_tap_margin_lut_q4));
    h = hrm_fnv1a_mix(h, p->ovl_surv_lut_q4, sizeof(p->ovl_surv_lut_q4));
    h = hrm_fnv1a_mix(h, p->trail_surv_lut_q4, sizeof(p->trail_surv_lut_q4));
    h = hrm_fnv1a_mix(h, p->fifo_lut_q4, sizeof(p->fifo_lut_q4));
    h = hrm_fnv1a_mix_i16(h, p->nested_rel_q8);
    h = hrm_fnv1a_mix_i16(h, p->same_hand_ht_pen_q8);
    h = hrm_fnv1a_mix_i16(h, p->multimod_hh_bonus_q8);
    h = hrm_fnv1a_mix_i16(h, p->trailing_cap_ms);
    h = hrm_fnv1a_mix(h, &p->allow_speculative_tap, 1u);
    return h;
}

static inline void hrm_init_corne_default_params(hrm_params_t *p) {
    p->param_hash = 0u;

    /* Calibrated Hold-vs-Tap base priors (Q8.8) */
    p->base_prior_q8[HRM_SLOT_A]    = -416;
    p->base_prior_q8[HRM_SLOT_S]    = -448;
    p->base_prior_q8[HRM_SLOT_D]    = -448;
    p->base_prior_q8[HRM_SLOT_F]    = -320;
    p->base_prior_q8[HRM_SLOT_J]    = -320;
    p->base_prior_q8[HRM_SLOT_K]    = -448;
    p->base_prior_q8[HRM_SLOT_L]    = -448;
    p->base_prior_q8[HRM_SLOT_SCLN] = -416;

    static const int8_t flow_q4[HRM_NUM_FLOW_CLASSES][HRM_SURVIVAL_BINS] = {
        { -80, -80, -80, -80, -80, -80, -72, -48, -24, -14, -8, -4, 0, 0, 0, 0 },
        { -20, -20, -20, -20, -20, -18, -14, -10, -6, -3, 0, 0, 0, 0, 0, 0 }
    };
    for (uint8_t c = 0u; c < HRM_NUM_FLOW_CLASSES; ++c) {
        for (uint8_t b = 0u; b < HRM_SURVIVAL_BINS; ++b) {
            p->flow_lut_q4[c][b] = flow_q4[c][b];
        }
    }

    /* Lone-key risk-adjusted Bayes thresholds theta* = log(L_HT / L_TH) in Q8.8 */
    p->theta_star_lone_q8[HRM_SLOT_A]    = 355; /* ln(8/2)    = 1.386 */
    p->theta_star_lone_q8[HRM_SLOT_S]    = 459; /* ln(12/2)   = 1.792 */
    p->theta_star_lone_q8[HRM_SLOT_D]    = 498; /* ln(14/2)   = 1.946 */
    p->theta_star_lone_q8[HRM_SLOT_F]    = 57;  /* ln(1.5/1.2)= 0.223 */
    p->theta_star_lone_q8[HRM_SLOT_J]    = 57;
    p->theta_star_lone_q8[HRM_SLOT_K]    = 498;
    p->theta_star_lone_q8[HRM_SLOT_L]    = 459;
    p->theta_star_lone_q8[HRM_SLOT_SCLN] = 412; /* ln(10/2)   = 1.609 */

    /* Partner-specific Bayes thresholds theta*(slot, partner) = round(16 * ln(L_HT(s,k)/L_TH(s))) */
    for (uint8_t s = 0u; s < HRM_NUM_SLOTS; ++s) {
        for (uint8_t k = 0u; k < HRM_NUM_POS; ++k) {
            int8_t th = (int8_t)(p->theta_star_lone_q8[s] / 16);
            if (s == HRM_SLOT_S || s == HRM_SLOT_L) {
                if (k == HRM_POS_U || k == HRM_POS_Q || k == HRM_POS_C) th = 40;
                else if (k == HRM_POS_SPC)                              th = 32;
                else if (k == HRM_POS_R && s == HRM_SLOT_L)             th = 18;
            } else if (s == HRM_SLOT_D || s == HRM_SLOT_K) {
                if (k == HRM_POS_W || k == HRM_POS_Q || k == HRM_POS_C) th = 46;
                else if (k == HRM_POS_A || k == HRM_POS_Z || k == HRM_POS_X) th = 35;
            }
            p->theta_star_pair_q4[s][k] = th;
        }
    }

    /* Compiled 6-class x 3-phase x 16-bin two-sided Bellman DP margins (576 bytes total).
     * Derived verbatim from unified competing-risks GenerativeModel (c_lat=0.006) in src/dp_policy.rs. */
    static const uint8_t dp_hold_q4[HRM_NUM_DP_CLASSES][HRM_NUM_DP_PHASES][HRM_SURVIVAL_BINS] = {
        { /* Class 0: Shift (1.5/1.2) */
            { 57u, 60u, 66u, 64u, 51u, 39u, 30u, 27u, 25u, 25u, 24u, 23u, 20u, 20u, 18u, 0u },
            { 56u, 60u, 63u, 63u, 50u, 38u, 29u, 24u, 20u, 17u, 15u, 14u, 12u, 6u, 3u, 0u },
            { 28u, 28u, 32u, 33u, 32u, 28u, 25u, 22u, 20u, 18u, 16u, 15u, 14u, 8u, 5u, 0u }
        },
        { /* Class 1: Nav4/Alt (8.0/2.0) */
            { 61u, 63u, 65u, 68u, 58u, 46u, 37u, 34u, 31u, 31u, 29u, 27u, 23u, 23u, 21u, 0u },
            { 60u, 62u, 63u, 66u, 57u, 44u, 35u, 27u, 23u, 19u, 16u, 14u, 12u, 6u, 3u, 0u },
            { 28u, 28u, 29u, 31u, 31u, 30u, 27u, 24u, 22u, 19u, 18u, 16u, 15u, 9u, 5u, 0u }
        },
        { /* Class 2: Super-Std (12.0/2.0) */
            { 63u, 65u, 68u, 69u, 57u, 44u, 35u, 33u, 31u, 30u, 29u, 27u, 23u, 23u, 20u, 0u },
            { 63u, 63u, 67u, 68u, 56u, 43u, 34u, 27u, 22u, 19u, 16u, 14u, 13u, 6u, 3u, 0u },
            { 28u, 28u, 30u, 32u, 32u, 30u, 27u, 23u, 21u, 19u, 17u, 15u, 15u, 9u, 6u, 0u }
        },
        { /* Class 3: Ctrl-Std (14.0/2.0) */
            { 63u, 66u, 70u, 69u, 54u, 42u, 34u, 32u, 30u, 29u, 28u, 27u, 22u, 22u, 21u, 0u },
            { 63u, 66u, 69u, 68u, 54u, 41u, 31u, 26u, 21u, 18u, 15u, 14u, 13u, 6u, 3u, 0u },
            { 28u, 28u, 31u, 33u, 32u, 30u, 26u, 22u, 20u, 18u, 17u, 15u, 14u, 9u, 6u, 0u }
        },
        { /* Class 4: Super-High (25.0/2.0) */
            { 63u, 64u, 68u, 69u, 57u, 44u, 36u, 33u, 31u, 30u, 29u, 28u, 23u, 23u, 20u, 0u },
            { 62u, 64u, 67u, 68u, 56u, 43u, 33u, 27u, 22u, 19u, 16u, 14u, 12u, 6u, 3u, 0u },
            { 28u, 28u, 30u, 32u, 32u, 30u, 27u, 24u, 21u, 19u, 17u, 16u, 15u, 9u, 5u, 0u }
        },
        { /* Class 5: Ctrl-High (35.0/2.0) */
            { 63u, 65u, 71u, 69u, 55u, 41u, 34u, 32u, 30u, 29u, 29u, 27u, 23u, 22u, 21u, 0u },
            { 63u, 65u, 69u, 69u, 54u, 41u, 32u, 25u, 21u, 18u, 16u, 14u, 13u, 6u, 3u, 0u },
            { 28u, 29u, 31u, 33u, 32u, 29u, 26u, 23u, 21u, 18u, 17u, 16u, 14u, 9u, 5u, 0u }
        }
    };
    static const uint8_t dp_tap_q4[HRM_NUM_DP_CLASSES][HRM_NUM_DP_PHASES][HRM_SURVIVAL_BINS] = {
        { /* Class 0: Shift (1.5/1.2) */
            { 60u, 62u, 65u, 66u, 64u, 62u, 60u, 56u, 54u, 51u, 47u, 43u, 37u, 31u, 28u, 0u },
            { 60u, 60u, 62u, 63u, 62u, 60u, 57u, 55u, 52u, 50u, 47u, 43u, 36u, 29u, 19u, 0u },
            { 64u, 66u, 68u, 68u, 67u, 64u, 61u, 59u, 57u, 56u, 51u, 44u, 39u, 27u, 13u, 0u }
        },
        { /* Class 1: Nav4/Alt (8.0/2.0) */
            { 80u, 81u, 82u, 84u, 83u, 81u, 78u, 74u, 70u, 66u, 61u, 55u, 49u, 41u, 32u, 0u },
            { 81u, 82u, 82u, 82u, 81u, 79u, 77u, 74u, 71u, 66u, 61u, 55u, 47u, 33u, 20u, 0u },
            { 86u, 87u, 87u, 88u, 86u, 85u, 82u, 80u, 74u, 70u, 63u, 56u, 43u, 28u, 13u, 0u }
        },
        { /* Class 2: Super-Std (12.0/2.0) */
            { 86u, 88u, 89u, 90u, 89u, 87u, 84u, 80u, 76u, 71u, 65u, 59u, 52u, 45u, 33u, 0u },
            { 88u, 88u, 88u, 88u, 87u, 85u, 82u, 79u, 76u, 71u, 65u, 59u, 49u, 34u, 20u, 0u },
            { 93u, 93u, 94u, 94u, 93u, 90u, 88u, 85u, 79u, 74u, 67u, 58u, 45u, 29u, 13u, 0u }
        },
        { /* Class 3: Ctrl-Std (14.0/2.0) */
            { 90u, 91u, 93u, 94u, 92u, 89u, 86u, 82u, 78u, 73u, 67u, 61u, 53u, 46u, 33u, 0u },
            { 90u, 91u, 90u, 91u, 90u, 87u, 84u, 81u, 78u, 73u, 66u, 60u, 50u, 34u, 20u, 0u },
            { 95u, 95u, 97u, 97u, 94u, 92u, 90u, 86u, 81u, 76u, 69u, 59u, 45u, 29u, 14u, 0u }
        },
        { /* Class 4: Super-High (25.0/2.0) */
            { 96u, 97u, 99u, 100u, 98u, 96u, 92u, 88u, 83u, 77u, 71u, 64u, 56u, 48u, 33u, 0u },
            { 98u, 98u, 98u, 97u, 96u, 94u, 91u, 88u, 83u, 78u, 70u, 63u, 50u, 35u, 20u, 0u },
            { 102u, 103u, 104u, 104u, 102u, 100u, 96u, 92u, 87u, 79u, 72u, 60u, 45u, 28u, 14u, 0u }
        },
        { /* Class 5: Ctrl-High (35.0/2.0) */
            { 101u, 103u, 104u, 105u, 103u, 99u, 95u, 91u, 87u, 80u, 74u, 67u, 58u, 50u, 33u, 0u },
            { 103u, 103u, 103u, 103u, 101u, 98u, 95u, 91u, 86u, 81u, 73u, 65u, 51u, 35u, 20u, 0u },
            { 107u, 108u, 108u, 108u, 107u, 103u, 100u, 95u, 91u, 82u, 75u, 61u, 46u, 29u, 14u, 0u }
        }
    };
    for (uint8_t c = 0u; c < HRM_NUM_DP_CLASSES; ++c) {
        for (uint8_t ph = 0u; ph < HRM_NUM_DP_PHASES; ++ph) {
            for (uint8_t b = 0u; b < HRM_SURVIVAL_BINS; ++b) {
                p->dp_hold_margin_lut_q4[c][ph][b] = dp_hold_q4[c][ph][b];
                p->dp_tap_margin_lut_q4[c][ph][b]  = dp_tap_q4[c][ph][b];
            }
        }
    }

    /* Self-consistent 2-component Log-Normal dwell log-LR tables (Q4.4, 20ms bins) */
    static const int8_t surv_q4[HRM_NUM_FINGERS][HRM_SURVIVAL_BINS] = {
        { 0, 0, 1, 2, 7, 14, 22, 31, 40, 48, 56, 64, 71, 79, 84, 89 },
        { 0, 0, 1, 3, 10, 18, 27, 37, 47, 56, 64, 73, 81, 89, 95, 100 },
        { 0, 0, 1, 4, 12, 22, 32, 42, 52, 61, 70, 79, 87, 95, 101, 106 },
        { 0, 0, 1, 6, 15, 26, 37, 48, 59, 69, 78, 87, 96, 105, 111, 116 }
    };
    static const int8_t rel_q4[HRM_NUM_FINGERS][HRM_SURVIVAL_BINS] = {
        { -119, -123, -122, -86, -57, -33, -14, 2, 16, 28, 39, 49, 58, 72, 81, 89 },
        { -120, -127, -122, -83, -52, -27, -7, 9, 24, 36, 48, 58, 67, 82, 91, 100 },
        { -120, -127, -120, -78, -46, -21, -1, 16, 30, 42, 54, 64, 74, 89, 98, 106 },
        { -121, -127, -117, -73, -40, -14, 6, 23, 38, 50, 62, 73, 83, 98, 107, 116 }
    };
    for (uint8_t f = 0u; f < HRM_NUM_FINGERS; ++f) {
        for (uint8_t b = 0u; b < HRM_SURVIVAL_BINS; ++b) {
            p->survival_lut_q4[f][b] = surv_q4[f][b];
            p->release_lut_q4[f][b]  = rel_q4[f][b];
        }
    }

    /* Pure generative linguistic-vs-chord pair log-LR (Q4.4, ZERO cost mixing!) */
    for (uint8_t s = 0u; s < HRM_NUM_SLOTS; ++s) {
        const hrm_hand_t sh = hrm_pos_hand(hrm_slot_to_pos(s));
        for (uint8_t k = 0u; k < HRM_NUM_POS; ++k) {
            const hrm_hand_t kh = hrm_pos_hand(k);
            const bool thumb_ent = (k == HRM_POS_L_ENT || k == HRM_POS_R_ENT);
            if (kh != HRM_HAND_NEUTRAL && kh == sh && !thumb_ent) {
                p->pair_log_lr_q4[s][k] = -48;
            } else {
                p->pair_log_lr_q4[s][k] = -6;
            }
        }
        p->pair_log_lr_q4[s][HRM_POS_SPC] = -36;
    }

    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_U] = -28;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_H] = -8;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_O] = -14;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_I] = -14;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_P] = -10;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_J] = 24;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_K] = 20;
    p->pair_log_lr_q4[HRM_SLOT_S][HRM_POS_L] = 18;

    p->pair_log_lr_q4[HRM_SLOT_L][HRM_POS_R] = 36;
    p->pair_log_lr_q4[HRM_SLOT_L][HRM_POS_C] = 24;
    p->pair_log_lr_q4[HRM_SLOT_L][HRM_POS_Q] = 20;
    p->pair_log_lr_q4[HRM_SLOT_A][HRM_POS_H] = 24;
    p->pair_log_lr_q4[HRM_SLOT_A][HRM_POS_J] = 28;
    p->pair_log_lr_q4[HRM_SLOT_A][HRM_POS_K] = 28;
    p->pair_log_lr_q4[HRM_SLOT_A][HRM_POS_L] = 22;
    p->pair_log_lr_q4[HRM_SLOT_D][HRM_POS_U] = 18;
    p->pair_log_lr_q4[HRM_SLOT_D][HRM_POS_K] = 24;
    p->pair_log_lr_q4[HRM_SLOT_D][HRM_POS_P] = 20;
    p->pair_log_lr_q4[HRM_SLOT_K][HRM_POS_C] = 28;
    p->pair_log_lr_q4[HRM_SLOT_K][HRM_POS_W] = 22;
    p->pair_log_lr_q4[HRM_SLOT_K][HRM_POS_D] = 24;

    for (uint8_t k = 0u; k < HRM_NUM_POS; ++k) {
        if (hrm_pos_hand(k) == HRM_HAND_RIGHT && k != HRM_POS_SPC) {
            p->pair_log_lr_q4[HRM_SLOT_F][k] = 18;
        }
        if (hrm_pos_hand(k) == HRM_HAND_LEFT) {
            p->pair_log_lr_q4[HRM_SLOT_J][k] = 18;
        }
    }
    p->pair_log_lr_q4[HRM_SLOT_F][HRM_POS_BSPC] = 28;

    for (uint8_t r = 0u; r < HRM_NUM_REGIMES; ++r) {
        for (uint8_t s = 0u; s < HRM_NUM_SLOTS; ++s) {
            p->regime_bias_q4[r][s] = 0;
        }
    }
    p->regime_bias_q4[HRM_REGIME_EMPTY_WM][HRM_SLOT_S] = 36;
    p->regime_bias_q4[HRM_REGIME_EMPTY_WM][HRM_SLOT_L] = 36;
    p->regime_bias_q4[HRM_REGIME_EMPTY_WM][HRM_SLOT_A] = 20;
    p->regime_bias_q4[HRM_REGIME_EDITOR_INSERT][HRM_SLOT_S] = -12;
    p->regime_bias_q4[HRM_REGIME_EDITOR_INSERT][HRM_SLOT_L] = -12;
    p->regime_bias_q4[HRM_REGIME_EDITOR_INSERT][HRM_SLOT_D] = -8;
    p->regime_bias_q4[HRM_REGIME_EDITOR_INSERT][HRM_SLOT_K] = -8;
    p->regime_bias_q4[HRM_REGIME_EDITOR_NORMAL][HRM_SLOT_D] = 12;
    p->regime_bias_q4[HRM_REGIME_EDITOR_NORMAL][HRM_SLOT_K] = 12;
    p->regime_bias_q4[HRM_REGIME_EDITOR_NORMAL][HRM_SLOT_A] = 12;

    /* Unified competing-risks kinematic LUTs compiled verbatim from GenerativeModel (48 B + 2 B):
     * mathematically identical to the 3-phase Bellman DP transition hazards! */
    static const int8_t ovl_q4[HRM_SURVIVAL_BINS] = {
        0, -6, -11, -17, -22, -28, -33, -39, -45, -45, -45, -45, -45, -45, -45, -45
    };
    static const int8_t trail_q4[HRM_SURVIVAL_BINS] = {
        0, 9, 18, 27, 37, 46, 55, 64, 73, 73, 73, 73, 73, 73, 73, 73
    };
    static const int8_t fifo_q4[HRM_SURVIVAL_BINS] = {
        -45, -55, -65, -74, -84, -94, -103, -113, -122, -122, -122, -122, -122, -122, -122, -122
    };
    for (uint8_t b = 0u; b < HRM_SURVIVAL_BINS; ++b) {
        p->ovl_surv_lut_q4[b]   = ovl_q4[b];
        p->trail_surv_lut_q4[b] = trail_q4[b];
        p->fifo_lut_q4[b]       = fifo_q4[b];
    }
    p->nested_rel_q8         = 251;
    p->pointer_hold_boost_q8 = 1152;
    p->same_hand_ht_pen_q8   = -1152;
    p->multimod_hh_bonus_q8  = 640;
    p->trailing_cap_ms       = 80;
    p->allow_speculative_tap = 0u;

    p->param_hash = hrm_fnv1a_params(p);
}

#endif /* HRM_CORNE_DEFAULT_H */
