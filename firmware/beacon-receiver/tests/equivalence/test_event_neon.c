/* 048 T018 — bit-exact scalar-vs-NEON equivalence for event_diff_tiles (R11). */
#include "bcn_test.h"
#include "event_diff.h"
#include <stdlib.h>
#include <string.h>

static uint32_t rng = 0x5EED0481u;
static uint32_t next_rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

int main(void)
{
#if !defined(__aarch64__)
    printf("not aarch64 — NEON event_diff equivalence skipped\n");
    return 0;
#else
    uint8_t *cur = malloc(EVENT_W * EVENT_H);
    uint8_t *prev = malloc(EVENT_W * EVENT_H);
    EventTileStat sa[EVENT_MAX_TILES], sb[EVENT_MAX_TILES];
    int rep;

    CHECK(cur && prev, "alloc");
    for (rep = 0; rep < 8; rep++) {
        size_t i;
        for (i = 0; i < (size_t)EVENT_W * EVENT_H; i++) {
            prev[i] = (uint8_t)next_rnd();
            cur[i] = (rep == 0) ? prev[i] : (uint8_t)next_rnd();
        }
        /* Inject a sharp tie-breaker peak & saturated spike on rep 2 */
        if (rep == 2) {
            prev[50 * EVENT_W + 77] = 0;
            cur[50 * EVENT_W + 77] = 255;
            prev[140 * EVENT_W + 210] = 255;
            cur[140 * EVENT_W + 210] = 0;
        }
        memset(sa, 0xAA, sizeof sa);
        memset(sb, 0x55, sizeof sb);
        event_diff_tiles_scalar(cur, prev, 16u, 10u, sa);
        event_diff_tiles_neon(cur, prev, 16u, 10u, sb);
        CHECK(memcmp(sa, sb, 160u * sizeof(EventTileStat)) == 0,
              "event_diff_tiles NEON differs from scalar on rep %d", rep);
    }
    free(cur);
    free(prev);
    BCN_TEST_MAIN_END();
#endif
}
