/* event_diff.c — 048 T021 scalar reference + bit-exact aarch64 NEON per-tile event front end. */
#include "event_diff.h"
#include "reduce.h"
#include <string.h>

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

void event_ring_init(EventRing *er, const BcnConfig *cfg)
{
    uint16_t i;
    memset(er, 0, sizeof *er);
    er->tile_cols = cfg->event_tile_cols;
    er->tile_rows = cfg->event_tile_rows;
    if (er->tile_cols == 0u || er->tile_cols > EVENT_MAX_TILE_COLS) er->tile_cols = EVENT_MAX_TILE_COLS;
    if (er->tile_rows == 0u || er->tile_rows > EVENT_MAX_TILE_ROWS) er->tile_rows = EVENT_MAX_TILE_ROWS;
    er->delta_floor   = cfg->event_delta_floor;
    er->floor_mul_q8  = cfg->event_floor_mul_q8;
    er->max_per_frame = cfg->event_max_per_frame;
    if (er->max_per_frame > EVENT_MAX_PER_FRAME) er->max_per_frame = EVENT_MAX_PER_FRAME;
    for (i = 0; i < EVENT_MAX_TILES; i++) er->local_floor_q8[i] = 256u; /* 1.0 ADU initial floor */
}

int event_frame_to_m2(const FrameView *fv, uint8_t dst[EVENT_W * EVENT_H])
{
    uint16_t y, x;
    if (!fv || !fv->data) return -1;
    if (fv->w == EVENT_W && fv->h == EVENT_H) {
        for (y = 0; y < EVENT_H; y++) {
            memcpy(dst + (size_t)y * EVENT_W, fv->data + (size_t)y * fv->stride, EVENT_W);
        }
        return 0;
    }
    if (fv->w == EVENT_W * 2u && fv->h == EVENT_H * 2u) {
        static uint16_t tmp[EVENT_W * EVENT_H];
        uint32_t i;
#if defined(__aarch64__)
        reduce2_neon(fv->data, fv->stride, fv->w, fv->h, tmp);
#else
        reduce2_scalar(fv->data, fv->stride, fv->w, fv->h, tmp);
#endif
        for (i = 0; i < (uint32_t)EVENT_W * EVENT_H; i++) {
            dst[i] = (uint8_t)((tmp[i] + 2u) >> 2);
        }
        return 0;
    }
    /* Generic fallback for test geometries (e.g. 640x200 or tiny unit-test frames): scale/pad */
    memset(dst, 0, (size_t)EVENT_W * EVENT_H);
    {
        uint16_t sx_mul = (fv->w >= EVENT_W * 2u) ? 2u : 1u;
        uint16_t sy_mul = (fv->h >= EVENT_H * 2u) ? 2u : 1u;
        uint16_t dw = (uint16_t)(fv->w / sx_mul);
        uint16_t dh = (uint16_t)(fv->h / sy_mul);
        if (dw > EVENT_W) dw = EVENT_W;
        if (dh > EVENT_H) dh = EVENT_H;
        for (y = 0; y < dh; y++) {
            const uint8_t *row = fv->data + (size_t)(y * sy_mul) * fv->stride;
            uint8_t *out = dst + (size_t)y * EVENT_W;
            for (x = 0; x < dw; x++) out[x] = row[x * sx_mul];
        }
    }
    return 0;
}

void event_diff_tiles_scalar(const uint8_t *cur, const uint8_t *prev,
                             uint8_t tile_cols, uint8_t tile_rows,
                             EventTileStat *stats_out)
{
    uint16_t tw = (uint16_t)(EVENT_W / tile_cols);
    uint16_t th = (uint16_t)(EVENT_H / tile_rows);
    uint8_t tr, tc;

    for (tr = 0; tr < tile_rows; tr++) {
        uint16_t y0 = (uint16_t)(tr * th);
        for (tc = 0; tc < tile_cols; tc++) {
            uint16_t x0 = (uint16_t)(tc * tw);
            uint32_t sum = 0u;
            uint16_t best_abs = 0u, best_x = x0, best_y = y0;
            int16_t  best_delta = 0;
            uint16_t ly, lx;
            for (ly = 0; ly < th; ly++) {
                uint16_t gy = (uint16_t)(y0 + ly);
                const uint8_t *rc = cur  + (size_t)gy * EVENT_W + x0;
                const uint8_t *rp = prev + (size_t)gy * EVENT_W + x0;
                for (lx = 0; lx < tw; lx++) {
                    int16_t d = (int16_t)((int16_t)rc[lx] - (int16_t)rp[lx]);
                    uint16_t ad = (uint16_t)(d < 0 ? -d : d);
                    sum += ad;
                    if (ad > best_abs) {
                        best_abs = ad;
                        best_delta = d;
                        best_x = (uint16_t)(x0 + lx);
                        best_y = gy;
                    }
                }
            }
            {
                EventTileStat *st = &stats_out[(size_t)tr * tile_cols + tc];
                st->abs_sum    = sum;
                st->best_x     = best_x;
                st->best_y     = best_y;
                st->best_delta = best_delta;
                st->best_abs   = best_abs;
            }
        }
    }
}

#if defined(__aarch64__)
void event_diff_tiles_neon(const uint8_t *cur, const uint8_t *prev,
                           uint8_t tile_cols, uint8_t tile_rows,
                           EventTileStat *stats_out)
{
    uint16_t tw = (uint16_t)(EVENT_W / tile_cols);
    uint16_t th = (uint16_t)(EVENT_H / tile_rows);
    uint8_t tr, tc;

    for (tr = 0; tr < tile_rows; tr++) {
        uint16_t y0 = (uint16_t)(tr * th);
        for (tc = 0; tc < tile_cols; tc++) {
            uint16_t x0 = (uint16_t)(tc * tw);
            uint32_t sum = 0u;
            uint16_t best_abs = 0u, best_x = x0, best_y = y0;
            int16_t  best_delta = 0;
            uint16_t ly, lx;

            for (ly = 0; ly < th; ly++) {
                uint16_t gy = (uint16_t)(y0 + ly);
                const uint8_t *rc = cur  + (size_t)gy * EVENT_W + x0;
                const uint8_t *rp = prev + (size_t)gy * EVENT_W + x0;
                uint8_t row_max = 0u;
                lx = 0u;
                for (; lx + 16u <= tw; lx += 16u) {
                    uint8x16_t vc = vld1q_u8(rc + lx);
                    uint8x16_t vp = vld1q_u8(rp + lx);
                    uint8x16_t vd = vabdq_u8(vc, vp);
                    uint8_t vmax = vmaxvq_u8(vd);
                    sum += vaddlvq_u8(vd);
                    if (vmax > row_max) row_max = vmax;
                }
                for (; lx < tw; lx++) {
                    int16_t d = (int16_t)((int16_t)rc[lx] - (int16_t)rp[lx]);
                    uint8_t ad = (uint8_t)(d < 0 ? -d : d);
                    sum += ad;
                    if (ad > row_max) row_max = ad;
                }
                /* Only scan pixels in this row if it strictly beats current tile best_abs
                 * (preserves exact row-major first-maximum tie-breaking of scalar!). */
                if ((uint16_t)row_max > best_abs) {
                    for (lx = 0u; lx < tw; lx++) {
                        int16_t d = (int16_t)((int16_t)rc[lx] - (int16_t)rp[lx]);
                        uint16_t ad = (uint16_t)(d < 0 ? -d : d);
                        if (ad > best_abs) {
                            best_abs = ad;
                            best_delta = d;
                            best_x = (uint16_t)(x0 + lx);
                            best_y = gy;
                        }
                    }
                }
            }
            {
                EventTileStat *st = &stats_out[(size_t)tr * tile_cols + tc];
                st->abs_sum    = sum;
                st->best_x     = best_x;
                st->best_y     = best_y;
                st->best_delta = best_delta;
                st->best_abs   = best_abs;
            }
        }
    }
}
#endif

uint16_t event_ring_push(EventRing *er, const uint8_t cur_m2[EVENT_W * EVENT_H], uint64_t t_us)
{
    EventTileStat stats[EVENT_MAX_TILES];
    DiffEvent cands[EVENT_MAX_TILES];
    uint16_t n_cands = 0u;
    uint16_t n_tiles = (uint16_t)((uint16_t)er->tile_cols * (uint16_t)er->tile_rows);
    uint32_t tile_area = ((uint32_t)EVENT_W / er->tile_cols) * ((uint32_t)EVENT_H / er->tile_rows);
    uint16_t idx = er->head;
    uint16_t i, j, keep;

    er->t_us[idx] = t_us;
    er->n_events[idx] = 0u;

    if (!er->prev_valid) {
        memcpy(er->prev_frame, cur_m2, (size_t)EVENT_W * EVENT_H);
        er->prev_valid = 1u;
        er->head = (uint16_t)((er->head + 1u) % EVENT_RING_FRAMES);
        if (er->count < EVENT_RING_FRAMES) er->count++;
        return 0u;
    }

#if defined(__aarch64__)
    event_diff_tiles_neon(cur_m2, er->prev_frame, er->tile_cols, er->tile_rows, stats);
#else
    event_diff_tiles_scalar(cur_m2, er->prev_frame, er->tile_cols, er->tile_rows, stats);
#endif
    memcpy(er->prev_frame, cur_m2, (size_t)EVENT_W * EVENT_H);

    for (i = 0; i < n_tiles; i++) {
        uint32_t mean_q8 = tile_area ? (stats[i].abs_sum * 256u) / tile_area : 256u;
        uint32_t fl = er->local_floor_q8[i];
        uint32_t new_fl = (fl * 7u + mean_q8 + 4u) >> 3; /* EWMA alpha=1/8 */
        uint32_t thresh_adu;
        if (new_fl > 65535u) new_fl = 65535u;
        er->local_floor_q8[i] = (uint16_t)new_fl;

        thresh_adu = ((uint32_t)new_fl * er->floor_mul_q8) >> 16;
        if (thresh_adu < er->delta_floor) thresh_adu = er->delta_floor;

        if (stats[i].best_abs >= thresh_adu && stats[i].best_abs > 0u) {
            uint32_t denom = new_fl > 256u ? new_fl : 256u;
            uint32_t snr_q8 = ((uint32_t)stats[i].best_abs * 65536u) / denom;
            cands[n_cands].x      = stats[i].best_x;
            cands[n_cands].y      = stats[i].best_y;
            cands[n_cands].delta  = stats[i].best_delta;
            cands[n_cands].snr_q8 = snr_q8 > 65535u ? 65535u : (uint16_t)snr_q8;
            n_cands++;
        }
    }

    /* Insertion-sort top max_per_frame candidates descending by local snr_q8 (deterministic) */
    keep = n_cands < er->max_per_frame ? n_cands : er->max_per_frame;
    for (i = 0; i < keep; i++) {
        uint16_t best = i;
        for (j = (uint16_t)(i + 1u); j < n_cands; j++) {
            if (cands[j].snr_q8 > cands[best].snr_q8) best = j;
        }
        if (best != i) {
            DiffEvent tmp = cands[i];
            cands[i] = cands[best];
            cands[best] = tmp;
        }
        er->events[idx][i] = cands[i];
    }
    er->n_events[idx] = keep;
    er->head = (uint16_t)((er->head + 1u) % EVENT_RING_FRAMES);
    if (er->count < EVENT_RING_FRAMES) er->count++;
    return keep;
}
