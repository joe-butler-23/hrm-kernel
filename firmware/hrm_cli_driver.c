#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hrm_kernel.h"
#include "hrm_corne_default.h"

/*
 * Standalone C99 test harness for UBSan fuzzing and hrm_corne_default.h checks.
 * Commands:
 *   K <time_ms> <pos_id> <pressed:0|1>
 *   T <time_ms>
 *   C <time_ms> <ctx_byte>
 *   M <time_ms>
 *   P <allow_speculative_tap:0|1>
 *   Q <time_ms>
 */
static void flush_outputs(hrm_state_t *st) {
    for (uint8_t i = 0; i < st->emit_len; ++i) {
        const hrm_emit_t *e = &st->emits[i];
        printf("E %u %u %u %u %u %u\n",
               e->time_ms, e->kind, e->pos_id, e->hrm_slot, e->action, e->press_id);
    }
    for (uint8_t i = 0; i < st->decision_len; ++i) {
        const hrm_telemetry_decision_t *d = &st->decisions[i];
        printf("D %u %u %u %u %u %u %d\n",
               d->press_id, d->hrm_slot, d->partner_pos, d->flags,
               d->decision_latency_ms, d->dwell_ms, (int)d->final_log_odds_q8);
    }
    for (uint8_t i = 0; i < st->repair_len; ++i) {
        const hrm_telemetry_repair_t *r = &st->repairs[i];
        printf("R %u %u %u\n", r->press_id, r->outcome, r->repair_delay_ms);
    }
    hrm_clear_outputs(st);
}

int main(void) {
    hrm_params_t params;
    hrm_init_corne_default_params(&params);
    hrm_state_t st;
    hrm_init(&st, &params, 1u, 1u);

    char line[128];
    while (fgets(line, sizeof(line), stdin) != NULL) {
        char cmd = 0;
        unsigned long a = 0, b = 0, c = 0;
        if (sscanf(line, " %c %lu %lu %lu", &cmd, &a, &b, &c) < 1) continue;
        if (cmd == 'K') {
            hrm_on_key_event(&st, (uint8_t)b, c != 0u, (uint32_t)a);
            flush_outputs(&st);
        } else if (cmd == 'T') {
            hrm_on_tick(&st, (uint32_t)a);
            flush_outputs(&st);
        } else if (cmd == 'C') {
            hrm_set_host_context(&st, (uint8_t)b, (uint32_t)a);
        } else if (cmd == 'M') {
            hrm_mark_annoyance(&st, (uint32_t)a);
            flush_outputs(&st);
        } else if (cmd == 'P') {
            params.allow_speculative_tap = (uint8_t)(a != 0u);
        } else if (cmd == 'Q') {
            int16_t marg[HRM_MAX_PENDING];
            uint8_t nv = 0u;
            hrm_eval_marginals_q8(&st, (uint32_t)a, marg, &nv);
            printf("Q %u", (unsigned)nv);
            for (uint8_t i = 0; i < nv; ++i) printf(" %d", (int)marg[i]);
            printf("\n");
        }
    }
    printf("END\n");
    return 0;
}
