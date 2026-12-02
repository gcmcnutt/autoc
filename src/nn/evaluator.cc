#include "autoc/nn/evaluator.h"
#include "autoc/nn/topology.h"
#include "autoc/nn/nn_input_computation.h"
#include "autoc/nn/nn_inputs.h"        // 030 M11.preA.2 — kCruiseSpeed_mps, kDistToBoundaryScale_m
#include "autoc/eval/arena.h"          // 030 M7a — FlightArena + distanceToBoundary
#include "autoc/eval/derived_features.h"  // 032 phase 1 — compute_tilt
#include "autoc/eval/sensor_math.h"
#include "autoc/util/rng.h"
#include <cmath>
#include <array>
#include <algorithm>
#if defined(__ARM_NEON) && defined(__aarch64__)
#include <arm_neon.h>
#endif


// ============================================================
// T036: Weight count
// ============================================================

int nn_weight_count(const std::vector<int>& topology) {
    int count = 0;
    for (size_t i = 0; i + 1 < topology.size(); i++) {
        count += topology[i] * topology[i + 1] + topology[i + 1];
    }
    return count;
}

int nn_weight_count(const std::vector<int>& topology,
                    const std::vector<uint8_t>& recurrent) {
    int count = nn_weight_count(topology);
    // W_hh blocks appended for each recurrent layer: size × size (no bias).
    for (size_t l = 0; l < topology.size() && l < recurrent.size(); l++) {
        if (recurrent[l]) {
            count += topology[l] * topology[l];
        }
    }
    return count;
}

int nn_hidden_state_count(const std::vector<int>& topology,
                          const std::vector<uint8_t>& recurrent) {
    int count = 0;
    for (size_t l = 0; l < topology.size() && l < recurrent.size(); l++) {
        if (recurrent[l]) count += topology[l];
    }
    return count;
}

// ============================================================
// T035 / 045 perf #4: branchless fast_tanh LUT — 512 intervals, domain [-5, 5]
// ============================================================

namespace {
constexpr int TANH_LUT_SIZE = 512;
constexpr gp_scalar TANH_DOMAIN = static_cast<gp_scalar>(5.0f);
// 512 / (2 * 5) = 51.2f — replaces fdiv #10.0 with a single multiply-add.
constexpr gp_scalar kTanhLutScale =
    static_cast<gp_scalar>(TANH_LUT_SIZE) / (static_cast<gp_scalar>(2.0f) * TANH_DOMAIN);
constexpr gp_scalar kTanhLutHalf =
    static_cast<gp_scalar>(TANH_LUT_SIZE) * static_cast<gp_scalar>(0.5f);

struct TanhLutTable {
    // +2 entries: knots [0..TANH_LUT_SIZE] plus duplicate guard [TANH_LUT_SIZE+1]
    // so scaled == TANH_LUT_SIZE (i0 == 512, frac == 0) interpolates in-bounds
    // with zero branches.
    std::array<gp_scalar, TANH_LUT_SIZE + 2> val{};

    TanhLutTable() {
        for (int i = 0; i <= TANH_LUT_SIZE; ++i) {
            const double x = -static_cast<double>(TANH_DOMAIN) +
                             (2.0 * static_cast<double>(TANH_DOMAIN) * static_cast<double>(i)) /
                             static_cast<double>(TANH_LUT_SIZE);
            val[i] = static_cast<gp_scalar>(std::tanh(x));
        }
        val[TANH_LUT_SIZE / 2] = static_cast<gp_scalar>(0.0f);  // exact 0 at x = 0
        val[TANH_LUT_SIZE + 1] = val[TANH_LUT_SIZE];            // guard for i0 == TANH_LUT_SIZE
    }
};

const TanhLutTable kTanhLut{};

inline gp_scalar fast_tanh_inline(gp_scalar x) {
    // Map [-5, 5] -> [0, 512] via multiply-add, branchless clamp via fmin/fmax.
    // Clamping scaled to [0, 512] handles +/-domain, +/-inf, and NaN with zero branches.
    const gp_scalar scaled = std::fmin(
        static_cast<gp_scalar>(TANH_LUT_SIZE),
        std::fmax(static_cast<gp_scalar>(0.0f), x * kTanhLutScale + kTanhLutHalf));
    const int i0 = static_cast<int>(scaled);
    const gp_scalar frac = scaled - static_cast<gp_scalar>(i0);
    const gp_scalar y0 = kTanhLut.val[i0];
    const gp_scalar y1 = kTanhLut.val[i0 + 1];
    return y0 + (y1 - y0) * frac;
}

#if defined(__ARM_NEON) && defined(__aarch64__)
// 045 perf #4: 4-neuron-wide AArch64 NEON column-broadcast GEMV preserving exact
// i = 0..in_size-1 accumulation order per neuron (lanes 0..3 = rows 0..3).
// Uses vaddq_f32(acc, vmulq_laneq_f32(...)) so -O1 emits separate fmul+fadd
// (bit-exact with nn2cpp unrolled scalar code) while -O3 contracts to 4-wide fmla.
inline float32x4_t gemv_4rows_neon(const float* W_rows,
                                   int in_size,
                                   const float* x,
                                   float32x4_t acc) {
    const float* w0 = W_rows;
    const float* w1 = W_rows + in_size;
    const float* w2 = W_rows + 2 * in_size;
    const float* w3 = W_rows + 3 * in_size;

    int i = 0;
    for (; i + 4 <= in_size; i += 4) {
        const float32x4_t r0 = vld1q_f32(w0 + i);
        const float32x4_t r1 = vld1q_f32(w1 + i);
        const float32x4_t r2 = vld1q_f32(w2 + i);
        const float32x4_t r3 = vld1q_f32(w3 + i);
        const float32x4_t xv = vld1q_f32(x + i);

        // 4x4 in-register transpose: c_k = [w0[i+k], w1[i+k], w2[i+k], w3[i+k]]
        const float32x4_t t0 = vtrn1q_f32(r0, r1);
        const float32x4_t t1 = vtrn2q_f32(r0, r1);
        const float32x4_t t2 = vtrn1q_f32(r2, r3);
        const float32x4_t t3 = vtrn2q_f32(r2, r3);
        const float32x4_t c0 = vcombine_f32(vget_low_f32(t0), vget_low_f32(t2));
        const float32x4_t c1 = vcombine_f32(vget_low_f32(t1), vget_low_f32(t3));
        const float32x4_t c2 = vcombine_f32(vget_high_f32(t0), vget_high_f32(t2));
        const float32x4_t c3 = vcombine_f32(vget_high_f32(t1), vget_high_f32(t3));

        acc = vaddq_f32(acc, vmulq_laneq_f32(c0, xv, 0));
        acc = vaddq_f32(acc, vmulq_laneq_f32(c1, xv, 1));
        acc = vaddq_f32(acc, vmulq_laneq_f32(c2, xv, 2));
        acc = vaddq_f32(acc, vmulq_laneq_f32(c3, xv, 3));
    }
    for (; i < in_size; ++i) {
        const float col_arr[4] = {w0[i], w1[i], w2[i], w3[i]};
        const float32x4_t col = vld1q_f32(col_arr);
        acc = vaddq_f32(acc, vmulq_n_f32(col, x[i]));
    }
    return acc;
}

inline float32x4_t fast_tanh_neon4(float32x4_t x) {
    const float32x4_t vscale = vdupq_n_f32(static_cast<float>(kTanhLutScale));
    const float32x4_t vhalf  = vdupq_n_f32(static_cast<float>(kTanhLutHalf));
    const float32x4_t vzero  = vdupq_n_f32(0.0f);
    const float32x4_t vmax   = vdupq_n_f32(static_cast<float>(TANH_LUT_SIZE));
    float32x4_t scaled = vaddq_f32(vmulq_f32(x, vscale), vhalf);
    scaled = vminnmq_f32(vmax, vmaxnmq_f32(vzero, scaled));
    const int32x4_t idx = vcvtq_s32_f32(scaled);
    const float32x4_t frac = vsubq_f32(scaled, vcvtq_f32_s32(idx));

    const int i0 = vgetq_lane_s32(idx, 0);
    const int i1 = vgetq_lane_s32(idx, 1);
    const int i2 = vgetq_lane_s32(idx, 2);
    const int i3 = vgetq_lane_s32(idx, 3);
    const float y0_arr[4] = {kTanhLut.val[i0],     kTanhLut.val[i1],
                             kTanhLut.val[i2],     kTanhLut.val[i3]};
    const float y1_arr[4] = {kTanhLut.val[i0 + 1], kTanhLut.val[i1 + 1],
                             kTanhLut.val[i2 + 1], kTanhLut.val[i3 + 1]};
    const float32x4_t y0 = vld1q_f32(y0_arr);
    const float32x4_t y1 = vld1q_f32(y1_arr);
    return vaddq_f32(y0, vmulq_f32(vsubq_f32(y1, y0), frac));
}
#endif

#ifdef ARDUINO
constexpr int kNNStackBufCap = 64;
#else
constexpr int kNNStackBufCap = 128;
#endif
} // namespace

gp_scalar fast_tanh(gp_scalar x) {
    return fast_tanh_inline(x);
}

// ============================================================
// T034: Forward pass — feedforward with tanh activation
// Weight layout: row-major, layer-sequential [W1, B1, W2, B2, ...]
// For layer l: W has shape [out_size x in_size], B has shape [out_size]
// output[j] = tanh(sum_i(W[j*in_size + i] * input[i]) + B[j])
// ============================================================

void nn_forward(const float* weights, const std::vector<int>& topology,
                const float* inputs, float* outputs) {
    if (topology.size() < 2) return;

    // Double-buffer: alternate between buf_a and buf_b for layer I/O
    int max_layer = *std::max_element(topology.begin(), topology.end());
    // Use stack allocation for typical sizes, heap for unusual
    float buf_a_stack[kNNStackBufCap], buf_b_stack[kNNStackBufCap];
    float* buf_a = (max_layer <= kNNStackBufCap) ? buf_a_stack : new float[max_layer];
    float* buf_b = (max_layer <= kNNStackBufCap) ? buf_b_stack : new float[max_layer];

    // Copy inputs to buf_a
    for (int i = 0; i < topology[0]; i++) {
        buf_a[i] = inputs[i];
    }

    const float* w_ptr = weights;
    float* current_in = buf_a;
    float* current_out = buf_b;

    for (size_t layer = 0; layer + 1 < topology.size(); layer++) {
        int in_size = topology[layer];
        int out_size = topology[layer + 1];

        // Compute: current_out[j] = tanh(sum(W[j*in_size+i] * current_in[i]) + B[j])
        const float* W = w_ptr;
        const float* B = w_ptr + in_size * out_size;

        int j = 0;
#if defined(__ARM_NEON) && defined(__aarch64__)
        for (; j + 4 <= out_size; j += 4) {
            const float32x4_t acc = gemv_4rows_neon(W + j * in_size, in_size,
                                                    current_in, vld1q_f32(B + j));
            vst1q_f32(current_out + j, fast_tanh_neon4(acc));
        }
#endif
        for (; j < out_size; j++) {
            float sum = B[j];
            const float* w_row = W + j * in_size;
            for (int i = 0; i < in_size; i++) {
                sum += w_row[i] * current_in[i];
            }
            current_out[j] = static_cast<float>(fast_tanh_inline(static_cast<gp_scalar>(sum)));
        }

        w_ptr += in_size * out_size + out_size;

        // Swap buffers
        float* tmp = current_in;
        current_in = current_out;
        current_out = tmp;
    }

    // Copy final output (current_in points to last layer's output after swap)
    int out_size = topology.back();
    for (int i = 0; i < out_size; i++) {
        outputs[i] = current_in[i];
    }

    // Clean up heap allocations if used
    if (max_layer > kNNStackBufCap) {
        delete[] buf_a;
        delete[] buf_b;
    }
}

// ============================================================
// Recurrent forward pass (spec 027, D-simple)
// ============================================================
// Same as nn_forward but with a persistent hidden state for any layer
// flagged recurrent. W_hh blocks are appended at the end of the weights
// vector, in layer-index order, after all feedforward [W, B] pairs.
//
// For a recurrent layer l with size N:
//     h_t[j] = tanh(W_xh[j] · x_t + W_hh[j] · h_{t-1}[j] + B[j])
// i.e., we add the dot product of the row j of W_hh (size N) with the
// previous h_{t-1} (also size N) to the usual pre-activation sum.

void nn_forward_recurrent(const float* weights,
                          const std::vector<int>& topology,
                          const std::vector<uint8_t>& recurrent,
                          const float* inputs, float* outputs,
                          float* hidden_state,
                          RecurrentTelemetry* telemetry) {
    if (topology.size() < 2) return;

    int max_layer = *std::max_element(topology.begin(), topology.end());
    float buf_a_stack[kNNStackBufCap], buf_b_stack[kNNStackBufCap];
    float* buf_a = (max_layer <= kNNStackBufCap) ? buf_a_stack : new float[max_layer];
    float* buf_b = (max_layer <= kNNStackBufCap) ? buf_b_stack : new float[max_layer];

    for (int i = 0; i < topology[0]; i++) buf_a[i] = inputs[i];

    // Pre-compute W_hh offsets: feedforward block total first, then
    // W_hh blocks in layer-index order for each recurrent layer.
    int ff_total = 0;
    for (size_t i = 0; i + 1 < topology.size(); i++) {
        ff_total += topology[i] * topology[i + 1] + topology[i + 1];
    }
    const float* whh_base = weights + ff_total;

    // Compute a per-recurrent-layer starting offset into `hidden_state` and
    // into the W_hh blob, iterating in order.
    int hs_offset = 0;
    int whh_offset = 0;

    const float* w_ptr = weights;
    float* current_in = buf_a;
    float* current_out = buf_b;

    for (size_t layer = 0; layer + 1 < topology.size(); layer++) {
        int in_size = topology[layer];
        int out_size = topology[layer + 1];
        const bool out_is_recurrent = (layer + 1 < recurrent.size())
                                      && recurrent[layer + 1];

        const float* W = w_ptr;
        const float* B = w_ptr + in_size * out_size;

        int j = 0;
#if defined(__ARM_NEON) && defined(__aarch64__)
        for (; j + 4 <= out_size; j += 4) {
            const float32x4_t xh = gemv_4rows_neon(W + j * in_size, in_size,
                                                   current_in, vld1q_f32(B + j));
            if (out_is_recurrent) {
                const float* Whh_rows = whh_base + whh_offset + j * out_size;
                const float* h_prev = hidden_state + hs_offset;
                const float32x4_t hh = gemv_4rows_neon(Whh_rows, out_size,
                                                       h_prev, vdupq_n_f32(0.0f));
                const float32x4_t sum = vaddq_f32(xh, hh);
                vst1q_f32(current_out + j, fast_tanh_neon4(sum));
                if (telemetry) {
                    float xh_a[4], hh_a[4];
                    vst1q_f32(xh_a, xh);
                    vst1q_f32(hh_a, hh);
                    for (int k = 0; k < 4; ++k) {
                        telemetry->xh_mag_sum += static_cast<double>(std::fabs(xh_a[k]));
                        telemetry->hh_mag_sum += static_cast<double>(std::fabs(hh_a[k]));
                    }
                    telemetry->sample_count += 4;
                }
            } else {
                vst1q_f32(current_out + j, fast_tanh_neon4(xh));
            }
        }
#endif
        for (; j < out_size; j++) {
            float xh_part = B[j];
            const float* w_row = W + j * in_size;
            for (int i = 0; i < in_size; i++) {
                xh_part += w_row[i] * current_in[i];
            }
            float hh_part = 0.0f;
            if (out_is_recurrent) {
                // Add W_hh row j · h_{t-1}
                const float* Whh_row = whh_base + whh_offset + j * out_size;
                const float* h_prev = hidden_state + hs_offset;
                for (int i = 0; i < out_size; i++) {
                    hh_part += Whh_row[i] * h_prev[i];
                }
            }
            const float sum = xh_part + hh_part;
            current_out[j] = static_cast<float>(fast_tanh_inline(static_cast<gp_scalar>(sum)));

            // 028 telemetry: accumulate per-recurrent-neuron magnitudes when capture is on.
            // Skipped for non-recurrent neurons (out_is_recurrent==false) — the ratio
            // metric is only defined where W_hh exists.
            if (telemetry && out_is_recurrent) {
                telemetry->xh_mag_sum += static_cast<double>(std::fabs(xh_part));
                telemetry->hh_mag_sum += static_cast<double>(std::fabs(hh_part));
                telemetry->sample_count++;
            }
        }

        if (out_is_recurrent) {
            // Write h_t back to hidden_state (overwrites h_{t-1}).
            for (int k = 0; k < out_size; k++) {
                hidden_state[hs_offset + k] = current_out[k];
            }
            hs_offset += out_size;
            whh_offset += out_size * out_size;
        }

        w_ptr += in_size * out_size + out_size;

        float* tmp = current_in;
        current_in = current_out;
        current_out = tmp;
    }

    int out_size = topology.back();
    for (int i = 0; i < out_size; i++) outputs[i] = current_in[i];

    if (max_layer > kNNStackBufCap) {
        delete[] buf_a;
        delete[] buf_b;
    }
}

// ============================================================
// T037: Xavier/Glorot initialization
// ============================================================

void nn_xavier_init(NNGenome& genome) {
    const int total = nn_weight_count(genome.topology, genome.recurrent);
    genome.weights.resize(total);

    int idx = 0;
    // Feedforward [W, B] pairs for each layer transition
    for (size_t layer = 0; layer + 1 < genome.topology.size(); layer++) {
        int fan_in = genome.topology[layer];
        int fan_out = genome.topology[layer + 1];
        double stddev = std::sqrt(1.0 / fan_in);

        int num_weights = fan_in * fan_out;
        for (int i = 0; i < num_weights; i++) {
            genome.weights[idx++] = static_cast<float>(rng::randGaussian(stddev));
        }
        for (int i = 0; i < fan_out; i++) genome.weights[idx++] = 0.0f;
    }
    // W_hh blocks for each recurrent layer, appended in layer-index order.
    // Xavier fan-in for the recurrent block uses the layer's own size +
    // its incoming size (it "sees" both x_t and h_{t-1}).
    for (size_t layer = 0; layer < genome.topology.size() && layer < genome.recurrent.size(); layer++) {
        if (!genome.recurrent[layer]) continue;
        int size = genome.topology[layer];
        int in_size = (layer > 0) ? genome.topology[layer - 1] : size;
        double stddev = std::sqrt(1.0 / (in_size + size));
        int num_weights = size * size;
        for (int i = 0; i < num_weights; i++) {
            genome.weights[idx++] = static_cast<float>(rng::randGaussian(stddev));
        }
    }
}

// ============================================================
// T040: Gather NN_INPUT_COUNT sensor inputs — raw, no normalization
// ============================================================
// Layout (33 inputs — 023 direction cosines, 029 US1 past-only redistribution):
//  0- 5: target_x [-0.8s,-0.4s,-0.2s,-0.1s,-0.05s,now]  body-frame unit-vec x
//  6-11: target_y [-0.8s,-0.4s,-0.2s,-0.1s,-0.05s,now]  body-frame unit-vec y
// 12-17: target_z [-0.8s,-0.4s,-0.2s,-0.1s,-0.05s,now]  body-frame unit-vec z
// 18-23: dist     [-0.8s,-0.4s,-0.2s,-0.1s,-0.05s,now]  raw metres
//    24: dDist/dt closing rate (m/s, positive = approaching)
// 25-28: quaternion (w, x, y, z)                         [-1,1]
//    29: airspeed (m/s)
// 30-32: gyro rates (p, q, r) in rad/s                   standard aerospace RHR
//
// 029 US1 past-only redistribution: all 6 slots use recorded aircraft history
// (no future lookahead — tracker mode, the eventual consumer of this layout,
// has no parametric path to look ahead on). 037 R5: slot lag offsets now come
// from the ms-based log-spaced table kNNHistoryLagsMsec (see HIST_PAST below),
// replacing the former uniform one-tick offsets [5..0]. PathProvider parameter
// is retained on the signature for API stability across nn2cpp / xiao callers
// but is unused here.

// History slot tick-offsets — derived from the ms-based log-spaced lag table
// (kNNHistoryLagsMsec = {800,400,200,100,50,0} ms, t10 0.8 s window), oldest
// first. At 50 ms ticks: {16,8,4,2,1,0} = [-0.8s,-0.4s,-0.2s,-0.1s,-0.05s,now].
static constexpr int HIST_PAST[] = {
    historyLagTicks(0), historyLagTicks(1), historyLagTicks(2),
    historyLagTicks(3), historyLagTicks(4), historyLagTicks(5)};

// 041 T037-T039 — the five new slots, written identically in both modes.
//
// 041 P2-1 — ONE function for ONE struct. `CraftCommonInputs` is a single
// definition shared by `NNInputs` and `TrackerInputs`, so the twenty craft
// slots are also written in exactly one place — no template over two unrelated
// types with coincidentally-matching member names, and no second copy to drift.
//
// Everything here is a COPY. The producer (the crrcsim bridge for M1, the
// tracker stepper for M2) computed each quantity before the NN ran and stored
// it on the state; nothing is derived in the gather. That is deliberate
// (spec.md § Clarifications 2026-08-10): on hardware these values arrive
// finished over MSP and the xiao's gather likewise only copies, so a
// sim-side transformation here would be the one code path with no hardware
// counterpart — exactly how sim and flight diverge without either looking wrong.
//
// The single exception is NORMALIZATION, which is applied only at the slot
// write. Every other consumer — dmp-dump, the analytics load column, the Ps
// objective axis, the flight log — therefore reads the plain physical unit
// (g, metres, m/s), and there is one place where NN units are entered.
static void writeCraftCommonInputs(const AircraftState& state,
                                   const autoc::eval::FlightArena& arena,
                                   CraftCommonInputs& out) {
    {
        const gp_quat q = state.getOrientation();
        out.quat_w = static_cast<float>(q.w());  // raw-ok: NN-byte-format slot write
        out.quat_x = static_cast<float>(q.x());  // raw-ok: NN-byte-format slot write
        out.quat_y = static_cast<float>(q.y());  // raw-ok: NN-byte-format slot write
        out.quat_z = static_cast<float>(q.z());  // raw-ok: NN-byte-format slot write
    }

    // 041 P2-8 — CRUISE-NORMALIZED, both modes. Chase at cruise ⇒ 1.0.
    // ⛔ This REVERSES P2-2's "unify on raw". P2-2 resolved the M1(raw)/M2(cruise)
    // split by taking the M1 side, which quietly discarded the normalization 030
    // M11.preA.2 had given tracker mode on purpose. Raw m/s put this slot at
    // stdev 3.16 against SPECIFIC_ENERGY's 0.090 — 35× louder — so the energy
    // channel never got selected on. Same slot, same both-modes unification,
    // scaled side instead of raw side.
    out.airspeed = static_cast<float>(state.getRelVel()) / kCruiseSpeed_mps;  // raw-ok: NN-byte-format slot write

    // 041 P2-8 — body rates scaled by kGyroScale_radps (p95 |x| = 6.17 rad/s over
    // the t5 tick set). Raw rad/s ran stdev 2.24 with 51-91% of ticks outside
    // [-1,1] per axis, which both drowned the quiet slots and pushed the first
    // layer toward tanh saturation.
    {
        const gp_vec3 gyro = state.getGyroRates();
        out.gyro_p = static_cast<float>(gyro.x()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_q = static_cast<float>(gyro.y()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_r = static_cast<float>(gyro.z()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
    }

    // 044 FR-001/002 — craft-sensor HISTORY from the craft ring (what the gather
    // read on those ticks), same scales as the current values above. Lag ticks
    // from the one definition, kNNCraftHistoryLagsMsec.
    {
        constexpr int kLagTm2 = kNNCraftHistoryLagsMsec[0] / SIM_TIME_STEP_MSEC;  // 100 ms
        constexpr int kLagTm1 = kNNCraftHistoryLagsMsec[1] / SIM_TIME_STEP_MSEC;  // 50 ms
        const AircraftState::CraftSample c2 = state.getHistoricalCraft(kLagTm2);
        const AircraftState::CraftSample c1 = state.getHistoricalCraft(kLagTm1);
        out.gyro_p_tm2 = static_cast<float>(c2.gyroRadS.x()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_p_tm1 = static_cast<float>(c1.gyroRadS.x()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_q_tm2 = static_cast<float>(c2.gyroRadS.y()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_q_tm1 = static_cast<float>(c1.gyroRadS.y()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_r_tm2 = static_cast<float>(c2.gyroRadS.z()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.gyro_r_tm1 = static_cast<float>(c1.gyroRadS.z()) / kGyroScale_radps;  // raw-ok: NN-byte-format slot write
        out.accel_z_tm2 = static_cast<float>(c2.accelZ_g) / kAccelScale_g;        // raw-ok: NN-byte-format slot write
        out.accel_z_tm1 = static_cast<float>(c1.accelZ_g) / kAccelScale_g;        // raw-ok: NN-byte-format slot write
    }

    // Body-frame specific force, g → NN units.
    {
        const gp_vec3 sf = state.getSpecificForceG();
        out.accel_x = static_cast<float>(sf.x()) / kAccelScale_g;  // raw-ok: NN-byte-format slot write
        out.accel_y = static_cast<float>(sf.y()) / kAccelScale_g;  // raw-ok: NN-byte-format slot write
        out.accel_z = static_cast<float>(sf.z()) / kAccelScale_g;  // raw-ok: NN-byte-format slot write
    }

    // Es, metres of energy height above the hard deck → NN units.
    out.specific_energy =                                          // raw-ok: NN-byte-format slot write
        static_cast<float>(state.getSpecificEnergy()) / kEnergyScale_m;

    // Outward radial closure on the wall, m/s → cruise-normalized.
    out.boundary_closure_rate =                                    // raw-ok: NN-byte-format slot write
        static_cast<float>(state.getBoundaryClosureRate()) / kCruiseSpeed_mps;

    // ⚠️ The two arena-derived slots below are the ONE place the gather still
    // computes rather than copies, and it is justified differently: they are
    // pure functions of (position, velocity, orientation, arena), all of which
    // the xiao has, and `nnActiveArena()` is exactly how the generated firmware
    // supplies the engage-resolved arena to this same code. Same code, same
    // arena, both sides — which is the property that matters.
    {
        const float dist_raw = static_cast<float>(   // raw-ok: NN-byte-format primitive
            autoc::eval::distanceToBoundary(state.getPosition(),
                                            state.getVelocity(), arena));
        out.dist_to_boundary = std::tanh(dist_raw / kDistToBoundaryScale_m);  // raw-ok: NN-byte-format slot write
    }
    {
        const gp_vec3 inward = autoc::eval::inwardBodyDirection(
            state.getPosition(), state.getOrientation());
        out.inward_body_x = static_cast<float>(inward.x());  // raw-ok: NN-byte-format slot write
        out.inward_body_y = static_cast<float>(inward.y());  // raw-ok: NN-byte-format slot write
        out.inward_body_z = static_cast<float>(inward.z());  // raw-ok: NN-byte-format slot write
    }

    // ∂score/∂position (body, × streak multiplier) → bounded NN units.
    //
    // ⚠️ tanh of the NORM, direction preserved. Per-component tanh would bound
    // the slot while ROTATING the vector, and the direction is the whole
    // content of this input. Unbounded input: |∇θ| = 1/d diverges near the
    // rabbit — see kScoreGradScale for the measured basis.
    {
        const gp_vec3 g = state.getScoreGradBody();
        const gp_scalar norm = g.norm();
        if (norm > static_cast<gp_scalar>(1e-9)) {
            const float bounded = std::tanh(static_cast<float>(norm) / kScoreGradScale);  // raw-ok: NN-byte-format primitive
            out.score_grad_x = static_cast<float>(g.x() / norm) * bounded;  // raw-ok: NN-byte-format slot write
            out.score_grad_y = static_cast<float>(g.y() / norm) * bounded;  // raw-ok: NN-byte-format slot write
            out.score_grad_z = static_cast<float>(g.z() / norm) * bounded;  // raw-ok: NN-byte-format slot write
        } else {
            // At the score maximum there is no uphill direction. Zero is the
            // honest answer, and a test pins it.
            out.score_grad_x = 0.0f;  // raw-ok: NN-byte-format slot write
            out.score_grad_y = 0.0f;  // raw-ok: NN-byte-format slot write
            out.score_grad_z = 0.0f;  // raw-ok: NN-byte-format slot write
        }
    }
}

void gather_pathgen_inputs([[maybe_unused]] PathProvider& pathProvider,
                           AircraftState& aircraftState,
                           const autoc::eval::FlightArena& arena,
                           NNInputs& inputs) {
    // target_x/y/z[0-5]: past history (direction cosines from recorded history)
    for (int i = 0; i < 6; i++) {
        gp_vec3 dir = aircraftState.getHistoricalTargetDir(HIST_PAST[i]);
        inputs.target_x[i] = static_cast<float>(dir.x());
        inputs.target_y[i] = static_cast<float>(dir.y());
        inputs.target_z[i] = static_cast<float>(dir.z());
    }

    // dist[0-5]: past history, scaled by kTargetDistScale_m (041 P2-8; p95 |x| =
    // 25.87 m over the t5 tick set). Was RAW metres at stdev 7.17 — the second
    // loudest input in the vector. Linear (not tanh) so the ratio structure the
    // tracking cone depends on survives at every range.
    for (int i = 0; i < 6; i++)
        inputs.dist[i] = static_cast<float>(aircraftState.getHistoricalDist(HIST_PAST[i]))
                         / kTargetDistScale_m;

    // closing_rate: dDist/dt (m/s, positive = approaching). 037 T019: the
    // rate spans the NOW↔TM1 lag gap (100 ms at EVERY cadence by the R5
    // table) and divides by that actual gap — the former /0.1f literal was
    // an implicit one-tick assumption that only held at 10 Hz.
    {
        // 041 P2-8 — computed from RAW metres, then scaled by
        // kClosingRateScale_mps (p95 |x| = 15.93 m/s). ⚠️ Deliberately NOT
        // derived from the now-scaled inputs.dist[] above: that would divide by
        // kTargetDistScale_m and silently change this channel's units.
        float dist_now  = static_cast<float>(aircraftState.getHistoricalDist(HIST_PAST[5]));
        float dist_prev = static_cast<float>(aircraftState.getHistoricalDist(HIST_PAST[4]));
        inputs.closing_rate = ((dist_prev - dist_now) / kNNHistoryRecentGapSec)
                              / kClosingRateScale_mps;
    }

    // ----- CRAFT STATE (25..44) — the shared block, written once -----
    writeCraftCommonInputs(aircraftState, arena, inputs.common);
}

// ============================================================
// T039: NNControllerBackend
// ============================================================
//
// 041 P2-6 — DESKTOP ONLY. The xiao cherry-picks this .cc for the gather and
// the forward pass; it does not use the backend, because the firmware runs the
// nn2cpp-GENERATED unrolled program instead (which calls gather_pathgen_inputs
// directly). The backend also throws — `setInputMask` fails loud on a
// wrong-length ablation mask — and the embedded toolchain builds with
// -fno-exceptions, so it cannot compile there at all.
//
// ⚠️ The throw is NOT the thing to remove. A mask one slot short would ablate
// the wrong columns and produce a clean-looking number answering a different
// question; there is no defensible truncate-or-pad. Ablation is a desktop
// instrument, so the right fence is around the instrument, not around its
// safety check.
#ifndef ARDUINO

NNControllerBackend::NNControllerBackend(const NNGenome& genome,
                                         const autoc::eval::FlightArena& arena)
    : genome_(genome), arena_(arena) {
    // Allocate hidden-state buffer if any layer is recurrent. Zeros on construct.
    const int hs = nn_hidden_state_count(genome_.topology, genome_.recurrent);
    if (hs > 0) hidden_state_.assign(static_cast<size_t>(hs), 0.0f);
}

void NNControllerBackend::reset() {
    std::fill(hidden_state_.begin(), hidden_state_.end(), 0.0f);
}

// 041 T049 — fail loud on a wrong-length mask (Constitution VII).
//
// A mask one slot short would silently ablate the wrong columns from that point
// on, and the run would produce a clean-looking number that answers a different
// question. There is no defensible truncate-or-pad, so there isn't one.
void NNControllerBackend::setInputMask(const std::vector<uint8_t>& mask,
                                       int expectedCount) {
    if (mask.empty()) { input_mask_.clear(); return; }
    if (static_cast<int>(mask.size()) != expectedCount) {
        throw std::runtime_error(
            "NNControllerBackend::setInputMask: mask has " +
            std::to_string(mask.size()) + " entries but this mode has " +
            std::to_string(expectedCount) + " input slots. A mask must cover "
            "every slot exactly — a short mask would ablate the wrong columns "
            "and the result would look like a finding.");
    }
    input_mask_ = mask;
}

void NNControllerBackend::enableTelemetryCapture() {
    telemetry_capture_enabled_ = true;
}

void NNControllerBackend::disableTelemetryCapture() {
    telemetry_capture_enabled_ = false;
}

void NNControllerBackend::resetTelemetry() {
    telemetry_.reset();
}

double NNControllerBackend::telemetryActivationRatio() const {
    return telemetry_.activation_ratio();
}

long long NNControllerBackend::telemetrySampleCount() const {
    return telemetry_.sample_count;
}

void NNControllerBackend::evaluate(AircraftState& aircraftState, PathProvider& pathProvider) {
    NNInputs inputs = {};
    gather_pathgen_inputs(pathProvider, aircraftState, arena_, inputs);

    // 041 T049 — ablation mask, after the gather and before the forward pass.
    // setNNData below therefore records the MASKED vector: the dmp describes the
    // network that actually ran, not the one that would have run unablated.
    applyInputMask(inputs);

    float outputs[NN_OUTPUT_COUNT];  // raw-ok: NN-byte-format buffer (output of nn_forward, fp32 contract)
    if (hidden_state_.empty()) {
        nn_forward(genome_.weights.data(), genome_.topology,
                   reinterpret_cast<const float*>(&inputs), outputs);
    } else {
        RecurrentTelemetry* tlm = telemetry_capture_enabled_ ? &telemetry_ : nullptr;
        nn_forward_recurrent(genome_.weights.data(), genome_.topology,
                             genome_.recurrent,
                             reinterpret_cast<const float*>(&inputs), outputs,
                             hidden_state_.data(),
                             tlm);
    }

    // Set control commands: pitch, roll, throttle (already in [-1, 1] via tanh)
    aircraftState.setPitchCommand(static_cast<gp_scalar>(outputs[0]));
    aircraftState.setRollCommand(static_cast<gp_scalar>(outputs[1]));
    aircraftState.setThrottleCommand(static_cast<gp_scalar>(outputs[2]));

    // Capture actual NN I/O for diagnostics
    aircraftState.setNNData(inputs, outputs, NN_OUTPUT_COUNT);
}

// ============================================================
// 030 M6d — Tracker mode (FR-006 + FR-016 + FR-019)
// ============================================================
// Wrapped in #ifndef ARDUINO because xiao firmware cherry-picks this
// .cc but doesn't need tracker-mode dispatch (xiao = pathgen-only per
// FR-019 compile-time mode select). gather_tracker_inputs uses arena.h
// which keeps things cereal-free but transitively pulls in the
// FlightArena type definition; bodies are desktop-only.
void gather_tracker_inputs(const AircraftState& chase,
                           const TrackerHistoryWindow& history,
                           const autoc::eval::FlightArena& arena,
                           float cep_gate_threshold,
                           const SituationalAwarenessState& sa,
                           TrackerInputs& out) {
    // Beacon history: 6 slots per channel, copied as-is. Caller (TrackerStepper)
    // owns the ordering — index 0 = oldest (-0.5s), index 5 = "now".
    for (int i = 0; i < 6; ++i) {
        out.beacon_l_x[i]   = history.left_x[i];     // raw-ok: NN-byte-format primitive
        out.beacon_l_y[i]   = history.left_y[i];     // raw-ok: NN-byte-format primitive
        out.beacon_l_cep[i] = history.left_cep[i];   // raw-ok: NN-byte-format primitive
        out.beacon_r_x[i]   = history.right_x[i];    // raw-ok: NN-byte-format primitive
        out.beacon_r_y[i]   = history.right_y[i];    // raw-ok: NN-byte-format primitive
        out.beacon_r_cep[i] = history.right_cep[i];  // raw-ok: NN-byte-format primitive
    }

    // ====================================================================
    // 032 PHASE 1 — Derived perceptual features (slots 36..44)
    // ====================================================================

    // (1) beacon_pair_span[6] — copy cached values from history.span.
    // Span was computed + CEP-gated upstream in projectAndShiftHistory; we
    // just forward it here. Single computation site avoids divergent gating
    // semantics between the autoc reference and crrcsim helper paths.
    for (int i = 0; i < 6; ++i) {
        out.beacon_pair_span[i] = history.span[i];  // raw-ok: NN-byte-format primitive
    }

    // (2) span_rate — signed RATE (rad/s, 040 T031) over the NOW↔TM1 lag gap
    // (100 ms at every cadence; 037 T022 — was a raw one-tick diff). No own
    // CEP-gate; mechanically derives from history.span. Per spec Q3 + R3 +
    // data-model.md §3.1: visibility transitions produce signed step
    // artifacts (acquired-then-lost → negative, lost-then-acquired →
    // positive). Documented as intentional.
    out.span_rate = (history.span[5] - history.span[4]) / kNNHistoryRecentGapSec;  // raw-ok: NN-byte-format primitive

    // (3) target_tilt — (sin θ, cos θ) over the port→starboard bearing line.
    // CEP-gate at "now": if EITHER beacon is untrusted, substitute neutral
    // (0, 1) = "wings level relative, no roll pressure". Degenerate-pair
    // guard inside compute_tilt handles the geometric edge case.
    const bool cep_gated_now =
        history.left_cep[5] >= cep_gate_threshold ||
        history.right_cep[5] >= cep_gate_threshold;
    if (cep_gated_now) {
        out.target_tilt_sin = 0.0f;     // raw-ok: NN-byte-format primitive
        out.target_tilt_cos = 1.0f;     // raw-ok: NN-byte-format primitive
    } else {
        // Intermediates use gp_scalar per Constitution VI (eval-pipeline
        // scalars). NN-byte-format conversion happens at the slot writes.
        const autoc::eval::TiltSinCos tilt = autoc::eval::compute_tilt(
            static_cast<gp_scalar>(history.left_x[5]),
            static_cast<gp_scalar>(history.left_y[5]),
            static_cast<gp_scalar>(history.right_x[5]),
            static_cast<gp_scalar>(history.right_y[5]));
        out.target_tilt_sin = static_cast<float>(tilt.sin);  // raw-ok: NN-byte-format slot write
        out.target_tilt_cos = static_cast<float>(tilt.cos);  // raw-ok: NN-byte-format slot write
    }

    // ====================================================================
    // 038 P0-D FR-P0H (A) — target-lost cue (slot 45), tracker-only
    // ====================================================================
    // Written from the caller-owned, per-scenario-reset situational-awareness
    // state. The stateful update is single-sourced in the stepper (shared rule
    // between TrackerStepper and CrrcsimTrackerHelper).
    //
    // ⚠️ 041 P2-1 moved INWARD_BODY_* out of here — it is craft state, not
    // target state, and now lives in the shared block below with everything
    // else the two modes have in common.
    sa.writeInputs(out);

    // ----- CRAFT STATE (46..65) — the shared block, written once -----
    // Byte-for-byte the same writes M1 gets, from the same function over the
    // same struct. The modes differ in their target representation and in
    // nothing else: where a shared channel has a mode-specific SOURCE (the
    // score gradient at M2 phase 2, say) that difference is upstream, in the
    // producer, never here.
    writeCraftCommonInputs(chase, arena, out.common);
}

void NNControllerBackend::evaluateTracker(AircraftState& aircraftState,
                                          const TrackerInputs& inputs_in) {
    // 041 T049 — the tracker gather happens in the stepper, so the mask is
    // applied to a local copy here. Same ordering guarantee as pathgen: masked
    // before the forward pass, and the masked copy is what gets recorded.
    TrackerInputs inputs = inputs_in;
    applyInputMask(inputs);
    // 038 US3 — tracker output head is 7: outputs[0..2] control (actuated),
    // outputs[3..6] = span/closure predictor (aux, NOT actuated; scored on the
    // prediction_score lexicase axis and recorded for honest capture).
    float outputs[TRACKER_NN_OUTPUT_COUNT];  // raw-ok: NN-byte-format buffer (output of nn_forward, fp32 contract)
    if (hidden_state_.empty()) {
        nn_forward(genome_.weights.data(), genome_.topology,
                   reinterpret_cast<const float*>(&inputs), outputs);
    } else {
        RecurrentTelemetry* tlm = telemetry_capture_enabled_ ? &telemetry_ : nullptr;
        nn_forward_recurrent(genome_.weights.data(), genome_.topology,
                             genome_.recurrent,
                             reinterpret_cast<const float*>(&inputs), outputs,
                             hidden_state_.data(),
                             tlm);
    }

    // Only the first 3 outputs are actuated; the aux span-predictor outputs
    // [3..6] are consumed post-hoc by the prediction_score fitness axis.
    aircraftState.setPitchCommand(static_cast<gp_scalar>(outputs[0]));
    aircraftState.setRollCommand(static_cast<gp_scalar>(outputs[1]));
    aircraftState.setThrottleCommand(static_cast<gp_scalar>(outputs[2]));

    // Capture TrackerInputs + all 7 outputs into AircraftState for honest dmp
    // recording (control [0..2] via the pathgen output block, span-aux [3..6]
    // via the tracker block — see AircraftState::serialize).
    aircraftState.setNNData(inputs, outputs, TRACKER_NN_OUTPUT_COUNT);
}

#endif  // ARDUINO — end of the desktop-only block (NNControllerBackend + M6d/M7a tracker mode)

// ============================================================
// Test helpers
// ============================================================

gp_scalar testFastTanh(gp_scalar x) {
    return fast_tanh(x);
}
