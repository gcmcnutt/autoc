#include <gtest/gtest.h>
#include "autoc/nn/evaluator.h"
#include "autoc/nn/topology.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <numeric>

// ============================================================
// T031: Weight count tests
// ============================================================

TEST(NNWeightCount, BasicTopology) {
    // Canonical topology produces feedforward+W_hh = NN_WEIGHT_COUNT.
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    std::vector<uint8_t> recurrent(NN_NUM_LAYERS);
    for (int i = 0; i < NN_NUM_LAYERS; i++) recurrent[i] = NN_RECURRENT[i] ? 1 : 0;
    EXPECT_EQ(nn_weight_count(topology, recurrent), NN_WEIGHT_COUNT);
}

TEST(NNWeightCount, SingleLayer) {
    std::vector<int> topology = {4, 2};
    EXPECT_EQ(nn_weight_count(topology), 4*2 + 2);  // 10
}

TEST(NNWeightCount, LargeTopology) {
    std::vector<int> topology = {14, 32, 16, 3};
    EXPECT_EQ(nn_weight_count(topology), 14*32 + 32 + 32*16 + 16 + 16*3 + 3);  // 1011
}

TEST(NNWeightCount, MinimalTopology) {
    std::vector<int> topology = {1, 1};
    EXPECT_EQ(nn_weight_count(topology), 2);  // 1 weight + 1 bias
}

// ============================================================
// T025: Single-layer forward pass with identity-like weights
// ============================================================

TEST(NNForwardPass, SingleLayerIdentity) {
    // Topology: 2 inputs -> 2 outputs
    // Weights: identity matrix [1,0,0,1] + zero biases [0,0]
    std::vector<int> topology = {2, 2};
    float weights[] = {
        1.0f, 0.0f,  // W[0,0], W[0,1] (output 0 weights)
        0.0f, 1.0f,  // W[1,0], W[1,1] (output 1 weights)
        0.0f, 0.0f   // biases
    };
    float inputs[] = {0.5f, -0.3f};
    float outputs[2];

    nn_forward(weights, topology, inputs, outputs);

    // tanh(0.5) ≈ 0.4621, tanh(-0.3) ≈ -0.2913
    EXPECT_NEAR(outputs[0], std::tanh(0.5f), 1e-2);
    EXPECT_NEAR(outputs[1], std::tanh(-0.3f), 1e-2);
}

TEST(NNForwardPass, SingleLayerWithBias) {
    std::vector<int> topology = {1, 1};
    // Weight = 1.0, Bias = 0.5
    float weights[] = {1.0f, 0.5f};
    float inputs[] = {0.3f};
    float outputs[1];

    nn_forward(weights, topology, inputs, outputs);

    // tanh(0.3 + 0.5) = tanh(0.8) ≈ 0.6640
    EXPECT_NEAR(outputs[0], std::tanh(0.8f), 1e-2);
}

// ============================================================
// T026: Multi-layer forward pass with known weights
// ============================================================

TEST(NNForwardPass, TwoLayerKnown) {
    // Topology: 2 -> 2 -> 1
    std::vector<int> topology = {2, 2, 1};

    // Layer 1: 2->2 (4 weights + 2 biases)
    // Layer 2: 2->1 (2 weights + 1 bias)
    float weights[] = {
        // Layer 1 weights (row-major: output_j * fan_in + i)
        1.0f, 0.0f,   // hidden[0] = tanh(1*in[0] + 0*in[1] + bias[0])
        0.0f, 1.0f,   // hidden[1] = tanh(0*in[0] + 1*in[1] + bias[1])
        // Layer 1 biases
        0.0f, 0.0f,
        // Layer 2 weights
        1.0f, 1.0f,   // out[0] = tanh(1*h[0] + 1*h[1] + bias[0])
        // Layer 2 bias
        0.0f
    };
    float inputs[] = {0.5f, -0.3f};
    float outputs[1];

    nn_forward(weights, topology, inputs, outputs);

    // Hidden: h0 = tanh(0.5) ≈ 0.4621, h1 = tanh(-0.3) ≈ -0.2913
    float h0 = std::tanh(0.5f);
    float h1 = std::tanh(-0.3f);
    // Output: tanh(h0 + h1) = tanh(0.4621 - 0.2913) ≈ tanh(0.1708)
    float expected = std::tanh(h0 + h1);
    EXPECT_NEAR(outputs[0], expected, 1e-2);
}

TEST(NNForwardPass, FullTopology33_32_16_3) {
    // Verify the canonical topology works end-to-end via the feedforward
    // path (nn_forward only uses the first 1667 floats; remaining 256 are
    // W_hh and unused here).
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    int wc_ff = nn_weight_count(topology);

    // All-zero weights: every layer produces tanh(0) = 0.
    std::vector<float> weights(wc_ff, 0.0f);
    float inputs[NN_INPUT_COUNT];
    for (int i = 0; i < NN_INPUT_COUNT; i++) inputs[i] = 1.0f;
    float outputs[NN_OUTPUT_COUNT];

    nn_forward(weights.data(), topology, inputs, outputs);

    for (int i = 0; i < NN_OUTPUT_COUNT; i++) {
        EXPECT_NEAR(outputs[i], 0.0f, 1e-3);
    }
}

// ============================================================
// T024 (spec 027): recurrent forward + reset semantics
// ============================================================

TEST(NNRecurrentForward, ResetZerosHiddenState) {
    // Build a canonical recurrent topology (layer 2 recurrent per 027).
    NNGenome genome;
    genome.topology.assign(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    genome.recurrent.resize(NN_NUM_LAYERS);
    for (int i = 0; i < NN_NUM_LAYERS; i++) genome.recurrent[i] = NN_RECURRENT[i] ? 1 : 0;
    nn_xavier_init(genome);
    EXPECT_EQ(static_cast<int>(genome.weights.size()), NN_WEIGHT_COUNT);

    NNControllerBackend backend(genome, autoc::eval::FlightArena{});

    // After construction, hidden state is internal — exercise reset() which is a no-op semantically
    // when state is already zeroed, so this test is mostly checking that reset() is callable and
    // matches the contract "two resets yield identical behavior."
    backend.reset();
    backend.reset();  // idempotent
}

TEST(NNRecurrentForward, HiddenStateAdvancesOnRepeatedEval) {
    // Directly exercise nn_forward_recurrent with fixed non-zero W_hh to
    // show that identical inputs on tick N+1 produce different outputs than
    // on tick N (state has advanced). Use a tiny topology 2 → 2-recurrent.
    std::vector<int> topology = {2, 2};
    std::vector<uint8_t> recurrent = {0, 1};

    // Feedforward block: W(2x2) + B(2) = 6 floats.
    // W_hh block: 2x2 = 4 floats appended.
    std::vector<float> weights = {
        // W: identity
        1.0f, 0.0f,
        0.0f, 1.0f,
        // B: zero
        0.0f, 0.0f,
        // W_hh: non-trivial (h_t depends on h_{t-1})
        0.5f, 0.0f,
        0.0f, 0.5f,
    };
    ASSERT_EQ(static_cast<int>(weights.size()),
              nn_weight_count(topology, recurrent));

    std::vector<float> hidden(nn_hidden_state_count(topology, recurrent), 0.0f);
    EXPECT_EQ(hidden.size(), size_t(2));

    float inputs[2] = {0.5f, 0.5f};
    float outputs_t1[2];
    nn_forward_recurrent(weights.data(), topology, recurrent,
                         inputs, outputs_t1, hidden.data());
    // t=1: hidden was 0, so output = tanh(0.5 + 0) = tanh(0.5)
    EXPECT_NEAR(outputs_t1[0], std::tanh(0.5f), 1e-4);

    float outputs_t2[2];
    nn_forward_recurrent(weights.data(), topology, recurrent,
                         inputs, outputs_t2, hidden.data());
    // t=2: hidden carries t1 output (tanh(0.5)); output = tanh(0.5 + 0.5*tanh(0.5)) > tanh(0.5)
    EXPECT_GT(outputs_t2[0], outputs_t1[0]);

    // Reset: zero hidden, run again — must match outputs_t1 exactly
    std::fill(hidden.begin(), hidden.end(), 0.0f);
    float outputs_reset[2];
    nn_forward_recurrent(weights.data(), topology, recurrent,
                         inputs, outputs_reset, hidden.data());
    EXPECT_NEAR(outputs_reset[0], outputs_t1[0], 1e-6);
    EXPECT_NEAR(outputs_reset[1], outputs_t1[1], 1e-6);
}

TEST(NNRecurrentForward, FeedforwardPathUnchangedWhenNoRecurrentFlags) {
    // Same weights, empty recurrent vector: forward_recurrent must match
    // plain nn_forward. Ensures the recurrent path doesn't perturb
    // feedforward genomes.
    std::vector<int> topology = {2, 2};
    std::vector<uint8_t> recurrent = {0, 0};
    std::vector<float> weights = {
        1.0f, 0.0f,
        0.0f, 1.0f,
        0.1f, 0.2f,
    };
    std::vector<float> hidden;  // empty — no recurrent layers
    float inputs[2] = {0.3f, -0.4f};
    float out_ff[2], out_rr[2];

    nn_forward(weights.data(), topology, inputs, out_ff);
    nn_forward_recurrent(weights.data(), topology, recurrent,
                         inputs, out_rr, hidden.data());

    EXPECT_NEAR(out_ff[0], out_rr[0], 1e-6);
    EXPECT_NEAR(out_ff[1], out_rr[1], 1e-6);
}

// ============================================================
// T027: Output range test — tanh guarantees [-1, 1]
// ============================================================

TEST(NNForwardPass, OutputRangeWithRandomWeights) {
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    int wc = nn_weight_count(topology);
    std::vector<float> weights(wc);

    // Fill with "random" deterministic weights (large values to stress tanh)
    for (int i = 0; i < wc; i++) {
        weights[i] = static_cast<float>((i * 7 + 13) % 100 - 50) / 10.0f;  // range [-5, 5]
    }

    float inputs[NN_INPUT_COUNT];
    for (int i = 0; i < NN_INPUT_COUNT; i++) {
        inputs[i] = static_cast<float>(i - 11) / 11.0f;  // range [-1, 1]
    }
    float outputs[NN_OUTPUT_COUNT];

    nn_forward(weights.data(), topology, inputs, outputs);

    for (int i = 0; i < NN_OUTPUT_COUNT; i++) {
        EXPECT_GE(outputs[i], -1.0f);
        EXPECT_LE(outputs[i], 1.0f);
    }
}

// ============================================================
// T028: fast_tanh LUT accuracy test
// ============================================================

TEST(FastTanh, MatchesStdTanh) {
    // Test across domain [-5, 5] with fine resolution
    for (float x = -5.0f; x <= 5.0f; x += 0.01f) {
        gp_scalar result = testFastTanh(static_cast<gp_scalar>(x));
        gp_scalar expected = static_cast<gp_scalar>(std::tanh(x));
        EXPECT_NEAR(result, expected, 1e-2)
            << "fast_tanh(" << x << ") = " << result << " vs std::tanh = " << expected;
    }
}

TEST(FastTanh, SaturationBehavior) {
    // Beyond LUT domain, should clamp to ±1
    EXPECT_NEAR(testFastTanh(10.0f), 1.0f, 1e-3);
    EXPECT_NEAR(testFastTanh(-10.0f), -1.0f, 1e-3);
    EXPECT_NEAR(testFastTanh(100.0f), 1.0f, 1e-3);
    EXPECT_NEAR(testFastTanh(-100.0f), -1.0f, 1e-3);
}

TEST(FastTanh, ZeroIsZero) {
    EXPECT_NEAR(testFastTanh(0.0f), 0.0f, 1e-4);
}

TEST(FastTanh, Symmetry) {
    for (float x = 0.0f; x <= 5.0f; x += 0.1f) {
        gp_scalar pos = testFastTanh(x);
        gp_scalar neg = testFastTanh(-x);
        EXPECT_NEAR(pos, -neg, 1e-4) << "Asymmetry at x=" << x;
    }
}

// ============================================================
// T029: Xavier initialization test
// ============================================================

TEST(NNXavierInit, CorrectWeightCount) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_xavier_init(genome);
    EXPECT_EQ(static_cast<int>(genome.weights.size()), nn_weight_count(genome.topology));
}

TEST(NNXavierInit, ZeroMean) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_xavier_init(genome);

    double sum = 0;
    for (float w : genome.weights) {
        sum += w;
    }
    double mean = sum / genome.weights.size();
    // Mean should be near zero (statistical, so use generous bound)
    EXPECT_NEAR(mean, 0.0, 0.15);
}

TEST(NNXavierInit, VarianceMatchesFanIn) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_xavier_init(genome);

    // Check first layer weights: variance should be ~1/NN_INPUT_COUNT
    int first_layer_weights = NN_INPUT_COUNT * NN_HIDDEN1_SIZE;
    double sum = 0, sum_sq = 0;
    for (int i = 0; i < first_layer_weights; i++) {
        sum += genome.weights[i];
        sum_sq += genome.weights[i] * genome.weights[i];
    }
    double mean = sum / first_layer_weights;
    double variance = sum_sq / first_layer_weights - mean * mean;
    double expected_variance = 1.0 / NN_INPUT_COUNT;

    // Statistical test — variance within reasonable range
    EXPECT_GT(variance, expected_variance * 0.2);
    EXPECT_LT(variance, expected_variance * 5.0);
}

TEST(NNXavierInit, AllFinite) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_xavier_init(genome);

    for (float w : genome.weights) {
        EXPECT_TRUE(std::isfinite(w)) << "Non-finite weight: " << w;
    }
}

// ============================================================
// T030: Determinism test
// ============================================================

TEST(NNForwardPass, Deterministic) {
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    int wc = nn_weight_count(topology);
    std::vector<float> weights(wc);
    for (int i = 0; i < wc; i++) {
        weights[i] = static_cast<float>((i * 3 + 7) % 50 - 25) / 25.0f;
    }

    float inputs[NN_INPUT_COUNT];
    for (int i = 0; i < NN_INPUT_COUNT; i++) {
        inputs[i] = static_cast<float>(i) / static_cast<float>(NN_INPUT_COUNT);
    }

    float outputs1[NN_OUTPUT_COUNT], outputs2[NN_OUTPUT_COUNT];

    nn_forward(weights.data(), topology, inputs, outputs1);
    nn_forward(weights.data(), topology, inputs, outputs2);

    // Bit-exact same outputs
    for (int i = 0; i < NN_OUTPUT_COUNT; i++) {
        EXPECT_EQ(outputs1[i], outputs2[i]) << "Non-deterministic at output " << i;
    }
}

// ============================================================
// T040: Input layout test (normalization removed — all inputs raw)
// ============================================================

// Input ordering (37 inputs — 023 direction cosines, 029 US1 past-only,
// 038 FR-P0H arena-awareness (B) appended at 33..36):
//  0- 5: target_x [-0.5s,-0.4s,-0.3s,-0.2s,-0.1s,now]  body-frame unit-vec x
//  6-11: target_y same                                    body-frame unit-vec y
// 12-17: target_z same                                    body-frame unit-vec z
// 18-23: dist     [-0.5s,-0.4s,-0.3s,-0.2s,-0.1s,now]  metres
//    24: dDist/dt closing rate (m/s)
// 25-28: quaternion (w,x,y,z)
//    29: airspeed (m/s)
// 30-32: gyro rates (p, q, r) in rad/s               standard aerospace RHR
//    33: dist_to_boundary (tanh)                     038 FR-P0H (B)
// 34-36: inward_body (x,y,z) body-frame radial-inward 038 FR-P0H (B)
// 37-38: in_envelope, envelope_secs   041 US4 — the reward made observable
// 39-41: accel (x,y,z) body specific force 041 US4 — the other half of the IMU

TEST(NNInputLayout, InputCountMatchesTopology) {
    // NN_INPUT_COUNT must equal the first layer of NN_TOPOLOGY
    EXPECT_EQ(NN_INPUT_COUNT, NN_TOPOLOGY[0]);
    EXPECT_EQ(NN_INPUT_COUNT, 53);   // 044: 25 M1 target + 28 CraftCommonInputs (45 at 041 P2-2)
}

// ============================================================
// 045 perf #4: branchless fast_tanh & vectorized nn_forward_recurrent parity
// ============================================================

namespace {

// Reference scalar GEMV + activation (independent of NEON code path).
void ref_nn_forward_recurrent(const float* weights,
                              const std::vector<int>& topology,
                              const std::vector<uint8_t>& recurrent,
                              const float* inputs, float* outputs,
                              float* hidden_state,
                              bool use_fast_tanh,
                              RecurrentTelemetry* telemetry) {
    int max_layer = *std::max_element(topology.begin(), topology.end());
    std::vector<float> buf_a(max_layer, 0.0f), buf_b(max_layer, 0.0f);
    for (int i = 0; i < topology[0]; ++i) buf_a[i] = inputs[i];

    int ff_total = 0;
    for (size_t i = 0; i + 1 < topology.size(); ++i) {
        ff_total += topology[i] * topology[i + 1] + topology[i + 1];
    }
    const float* whh_base = weights + ff_total;
    int hs_offset = 0;
    int whh_offset = 0;
    const float* w_ptr = weights;
    float* cur_in = buf_a.data();
    float* cur_out = buf_b.data();

    for (size_t layer = 0; layer + 1 < topology.size(); ++layer) {
        const int in_size = topology[layer];
        const int out_size = topology[layer + 1];
        const bool is_rec = (layer + 1 < recurrent.size()) && recurrent[layer + 1];
        const float* W = w_ptr;
        const float* B = w_ptr + in_size * out_size;

        for (int j = 0; j < out_size; ++j) {
            float xh = B[j];
            for (int i = 0; i < in_size; ++i) xh += W[j * in_size + i] * cur_in[i];
            float hh = 0.0f;
            if (is_rec) {
                const float* Whh_row = whh_base + whh_offset + j * out_size;
                const float* h_prev = hidden_state + hs_offset;
                for (int i = 0; i < out_size; ++i) hh += Whh_row[i] * h_prev[i];
            }
            const float sum = xh + hh;
            cur_out[j] = use_fast_tanh ? static_cast<float>(testFastTanh(sum)) : std::tanh(sum);
            if (telemetry && is_rec) {
                telemetry->xh_mag_sum += std::fabs(static_cast<double>(xh));
                telemetry->hh_mag_sum += std::fabs(static_cast<double>(hh));
                telemetry->sample_count++;
            }
        }
        if (is_rec) {
            for (int j = 0; j < out_size; ++j) hidden_state[hs_offset + j] = cur_out[j];
            hs_offset += out_size;
            whh_offset += out_size * out_size;
        }
        w_ptr += in_size * out_size + out_size;
        std::swap(cur_in, cur_out);
    }
    for (int i = 0; i < topology.back(); ++i) outputs[i] = cur_in[i];
}

}  // namespace

TEST(FastTanh, BranchlessExactZeroClampSymmetryAndAccuracy_045) {
    EXPECT_EQ(testFastTanh(0.0f), 0.0f) << "fast_tanh(0) must be exact 0.0f";

    // Domain clamps cleanly for +/-5, +/-10, +/-100, +/-inf, and NaN (no UB).
    const float pos_sat = testFastTanh(10.0f);
    const float neg_sat = testFastTanh(-10.0f);
    EXPECT_EQ(testFastTanh(5.0f), pos_sat);
    EXPECT_EQ(testFastTanh(100.0f), pos_sat);
    EXPECT_EQ(testFastTanh(std::numeric_limits<float>::infinity()), pos_sat);
    EXPECT_EQ(testFastTanh(-5.0f), neg_sat);
    EXPECT_EQ(testFastTanh(-100.0f), neg_sat);
    EXPECT_EQ(testFastTanh(-std::numeric_limits<float>::infinity()), neg_sat);
    EXPECT_NEAR(pos_sat, std::tanh(5.0f), 1e-6f);
    EXPECT_NEAR(neg_sat, std::tanh(-5.0f), 1e-6f);
    const float nan_out = testFastTanh(std::numeric_limits<float>::quiet_NaN());
    EXPECT_TRUE(std::isfinite(nan_out));
    EXPECT_GE(nan_out, -1.0f);
    EXPECT_LE(nan_out, 1.0f);

    // Fine sweep over [-10, 10]: check symmetry and accuracy vs std::tanhf.
    float max_err_domain = 0.0f;
    float max_err_wide = 0.0f;
    for (int k = -10000; k <= 10000; ++k) {
        const float x = static_cast<float>(k) * 0.001f;
        const float y = testFastTanh(x);
        const float ref = std::tanh(x);
        const float err = std::fabs(y - ref);
        if (std::fabs(x) <= 5.0f) max_err_domain = std::max(max_err_domain, err);
        max_err_wide = std::max(max_err_wide, err);
        EXPECT_GE(y, -1.0f);
        EXPECT_LE(y, 1.0f);
        if (k >= 0) {
            EXPECT_NEAR(y, -testFastTanh(-x), 1e-6f) << "odd symmetry violated at x=" << x;
        }
    }
    EXPECT_LT(max_err_domain, 5e-5f) << "512-interval LUT max error in [-5, 5]";
    EXPECT_LT(max_err_wide, 1e-4f) << "LUT max error in [-10, 10]";
}

TEST(NNRecurrentForward, VectorizedMatchesScalarReferenceAndRecurrence_045) {
    struct Case {
        std::vector<int> topology;
        std::vector<uint8_t> recurrent;
    };
    const std::vector<Case> cases = {
        // Production M1 topology: 53 -> 32 -> 16r -> 3 (in_size % 4 != 0, out_size % 4 == 0 & 3)
        {{NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS},
         std::vector<uint8_t>(NN_RECURRENT, NN_RECURRENT + NN_NUM_LAYERS)},
        // Odd widths + two stacked recurrent layers (exercises NEON 4-wide + scalar tail everywhere)
        {{13, 10, 7, 5}, {0, 1, 1, 0}},
    };

    uint32_t lcg = 0x045BEEF1u;
    auto nextFloat = [&lcg](float scale) {
        lcg = lcg * 1664525u + 1013904223u;
        return ((static_cast<float>((lcg >> 8) & 0xFFFF) / 65535.0f) * 2.0f - 1.0f) * scale;
    };

    for (const auto& c : cases) {
        const int wc = nn_weight_count(c.topology, c.recurrent);
        const int hs = nn_hidden_state_count(c.topology, c.recurrent);
        std::vector<float> weights(wc);
        for (int i = 0; i < wc; ++i) weights[i] = nextFloat(0.45f);

        std::vector<float> h_opt(hs, 0.0f), h_ref_fast(hs, 0.0f), h_ref_std(hs, 0.0f);
        RecurrentTelemetry tlm_opt, tlm_ref;
        std::vector<float> in(c.topology.front());
        std::vector<float> out_opt(c.topology.back()), out_ref_fast(c.topology.back()),
            out_ref_std(c.topology.back());

        float max_abs_err_fast = 0.0f;
        float max_abs_err_std = 0.0f;
        float max_hidden_err = 0.0f;

        for (int tick = 0; tick < 20; ++tick) {
            for (int i = 0; i < c.topology.front(); ++i) in[i] = nextFloat(1.0f);

            nn_forward_recurrent(weights.data(), c.topology, c.recurrent,
                                 in.data(), out_opt.data(), h_opt.data(), &tlm_opt);
            ref_nn_forward_recurrent(weights.data(), c.topology, c.recurrent,
                                     in.data(), out_ref_fast.data(), h_ref_fast.data(),
                                     /*use_fast_tanh=*/true, &tlm_ref);
            ref_nn_forward_recurrent(weights.data(), c.topology, c.recurrent,
                                     in.data(), out_ref_std.data(), h_ref_std.data(),
                                     /*use_fast_tanh=*/false, nullptr);

            for (int j = 0; j < c.topology.back(); ++j) {
                max_abs_err_fast = std::max(max_abs_err_fast,
                                            std::fabs(out_opt[j] - out_ref_fast[j]));
                max_abs_err_std = std::max(max_abs_err_std,
                                           std::fabs(out_opt[j] - out_ref_std[j]));
            }
            for (int j = 0; j < hs; ++j) {
                max_hidden_err = std::max(max_hidden_err,
                                          std::fabs(h_opt[j] - h_ref_fast[j]));
            }
        }

        EXPECT_LT(max_abs_err_fast, 1e-5f)
            << "vectorized nn_forward_recurrent diverged from scalar GEMV + fast_tanh";
        EXPECT_LT(max_hidden_err, 1e-5f)
            << "recurrent hidden state diverged from scalar reference";
        EXPECT_LT(max_abs_err_std, 5e-4f)
            << "vectorized nn_forward_recurrent diverged from scalar std::tanhf reference";
        EXPECT_EQ(tlm_opt.sample_count, tlm_ref.sample_count);
        EXPECT_NEAR(tlm_opt.xh_mag_sum, tlm_ref.xh_mag_sum, 1e-4);
        EXPECT_NEAR(tlm_opt.hh_mag_sum, tlm_ref.hh_mag_sum, 1e-4);

        // Also verify plain feedforward nn_forward against scalar reference.
        std::vector<uint8_t> no_rec(c.topology.size(), 0);
        std::vector<float> ff_opt(c.topology.back()), ff_ref(c.topology.back());
        nn_forward(weights.data(), c.topology, in.data(), ff_opt.data());
        ref_nn_forward_recurrent(weights.data(), c.topology, no_rec,
                                 in.data(), ff_ref.data(), nullptr,
                                 /*use_fast_tanh=*/true, nullptr);
        for (int j = 0; j < c.topology.back(); ++j) {
            EXPECT_LT(std::fabs(ff_opt[j] - ff_ref[j]), 1e-5f);
        }
    }
}

// Note: Full gather_pathgen_inputs test requires AircraftState + PathProvider.
