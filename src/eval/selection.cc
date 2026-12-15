#include "autoc/eval/selection.h"
#include "autoc/util/rng.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cassert>
#include <stdexcept>

// Selection is called serially from the main autoc thread only (see
// population.cc::breed_population — single for-loop, no threading).
// Use the main seeded PRNG so training is bitwise reproducible given
// autoc.ini's Seed. Prior implementation used a thread_local mt19937
// seeded from std::random_device, which bypassed the user's Seed and
// made gen 2+ populations drift between reruns of the same config.

SelectionMode parseSelectionMode(const std::string& str) {
    if (str == "minimax") return SelectionMode::MINIMAX;
    if (str == "lexicase") return SelectionMode::LEXICASE;
    return SelectionMode::SUM;
}

const char* selectionModeToString(SelectionMode mode) {
    switch (mode) {
        case SelectionMode::MINIMAX: return "minimax";
        case SelectionMode::LEXICASE: return "lexicase";
        default: return "sum";
    }
}

// 045 Phase 0d — telemetry counters (selection runs serially on the main thread).
static LexicaseStats gLexStats;
LexicaseStats drainLexicaseStats() {
    LexicaseStats out = gLexStats;
    gLexStats = LexicaseStats{};
    return out;
}

// Epsilon-lexicase selection.
//
// 022: single dimension per scenario = tracking score (lower is better).
// 027 C2 v4: three dimensions per scenario — tracking, stability, energy.
// All three are per-tick-additive across the scenario with comparable
// magnitudes (tracking: -100s to -10000s; stability: 0 to -2*N_ticks;
// energy: 0 to -N_ticks). Same 0.5 absolute epsilon floor applies.
// Pool size = 3 × num_scenarios. Random shuffle mixes all three
// dimensions, so an individual must be balanced across all three to
// survive many rounds — pure tracking-saturated, pure-do-nothing, or
// pinned-deflection strategies each fail one of the dimensions.
//
// Score extractor: member pointer lets us pick which ScenarioScore field
// each test case scores against.
namespace {
    using ScoreField = gp_fitness ScenarioScore::*;

    // Median of fitness values (sorts in place). Empty → 0.
    gp_fitness median_inplace(std::vector<gp_fitness>& v) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return (n & 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }
    // 035 FR-003/R2 — MAD = median(|x − median(x)|), the per-axis epsilon in mad mode.
    gp_fitness computeMAD(std::vector<gp_fitness> vals) {
        const gp_fitness med = median_inplace(vals);
        for (gp_fitness& x : vals) x = std::abs(x - med);
        return median_inplace(vals);
    }
}

int lexicase_select(const std::vector<std::vector<ScenarioScore>>& all_scores,
                    int pop_size, bool use_mad_epsilon, double epsilon,
                    bool control_effort_tiebreak,
                    bool standalone_energy,
                    double score_eps_scale) {
    if (pop_size <= 0) return 0;
    int num_scenarios = all_scores.empty() ? 0 : static_cast<int>(all_scores[0].size());
    if (num_scenarios == 0) {
        return std::uniform_int_distribution<int>(0, pop_size - 1)(rng::engine());
    }
    const double eff_score_eps_scale = (std::isfinite(score_eps_scale) && score_eps_scale > 0.0)
                                           ? score_eps_scale
                                           : 1.0;

    // Build the combined test-case pool: (scenario_idx, field, abs_epsilon_floor,
    // optional primary & secondary conditional tie-break fields applied INSIDE the case).
    struct TestCase {
        int scenario;
        ScoreField field;
        double epsilon_floor;
        double eps_scale;
        ScoreField tiebreak;   // nullptr = none
        ScoreField tiebreak2;  // nullptr = none (used when standalone_energy == false)
    };
    std::vector<TestCase> pool;
    pool.reserve(static_cast<size_t>(num_scenarios) * (standalone_energy ? 2u : 1u));
    for (int s = 0; s < num_scenarios; s++) {
        // 045 Phase 0d + 046 M2: conditional composite control-effort tie-break inside
        // every tracking score case — only candidates surviving on tracking enter.
        // When standalone_energy == false, energy_score also runs conditionally after
        // control_effort (or alone if control_effort_tiebreak is off), so zero-tracking
        // passive gliders can never win a parent slot.
        ScoreField tb1 = control_effort_tiebreak ? &ScenarioScore::control_effort
                                                 : (standalone_energy ? nullptr : &ScenarioScore::energy_score);
        ScoreField tb2 = (!standalone_energy && control_effort_tiebreak) ? &ScenarioScore::energy_score : nullptr;
        pool.push_back({s, &ScenarioScore::score, 0.5, eff_score_eps_scale, tb1, tb2});
        if (standalone_energy) {
            // 035 FR-001 + 045 E1a: standalone crash-safe convex throttle energy axis.
            pool.push_back({s, &ScenarioScore::energy_score, 0.5, 1.0, nullptr, nullptr});
        }
    }

    // Start with all candidates
    std::vector<int> candidates(pop_size);
    std::iota(candidates.begin(), candidates.end(), 0);

    // Shuffled test-case order
    std::shuffle(pool.begin(), pool.end(), rng::engine());

    // One epsilon-lexicase filter on (scenario, field): the candidates within
    // epsilon of the best (lowest) value. Constant mode: |best|·relative floored
    // at the absolute 0.5 (bit-identical to prior runs). MAD mode (035 FR-003):
    // per-axis MAD of the field over the alive candidate set, recomputed per
    // call. Consumes no PRNG, so Off/Independent pools select bit-identically to
    // the pre-t5 loop (the shuffle and the final draw are the only PRNG users).
    auto filter = [&](const std::vector<int>& cands, int scenario, ScoreField field,
                      double epsilon_floor, double eps_scale) {
        double best_score = 1e30;
        for (int idx : cands) {
            if (idx < static_cast<int>(all_scores.size()) &&
                scenario < static_cast<int>(all_scores[idx].size())) {
                best_score = std::min(best_score, all_scores[idx][scenario].*field);
            }
        }
        gp_fitness score_epsilon;
        if (use_mad_epsilon) {
            std::vector<gp_fitness> vals;
            vals.reserve(cands.size());
            for (int idx : cands) {
                if (idx < static_cast<int>(all_scores.size()) &&
                    scenario < static_cast<int>(all_scores[idx].size())) {
                    vals.push_back(all_scores[idx][scenario].*field);
                }
            }
            score_epsilon = computeMAD(std::move(vals)) * eps_scale;
        } else {
            score_epsilon = std::max(epsilon_floor, std::abs(best_score) * epsilon) * eps_scale;
        }
        std::vector<int> survivors;
        for (int idx : cands) {
            if (idx < static_cast<int>(all_scores.size()) &&
                scenario < static_cast<int>(all_scores[idx].size())) {
                if (all_scores[idx][scenario].*field <= best_score + score_epsilon) {
                    survivors.push_back(idx);
                }
            }
        }
        return survivors;
    };

    gLexStats.selections++;
    for (const auto& tc : pool) {
        if (candidates.size() <= 1) break;
        gLexStats.cases_applied++;

        std::vector<int> survivors = filter(candidates, tc.scenario, tc.field, tc.epsilon_floor, tc.eps_scale);
        if (!survivors.empty()) {
            candidates = survivors;
        }
        // 045 Phase 0d: conditional control-effort tie-break runs INSIDE this
        // score case, on the same scenario, over the score-survivors only. Its
        // MAD is the spread of control_effort among genomes that track this
        // scenario equally well — a passive flyer was already removed above.
        if (tc.tiebreak != nullptr && candidates.size() > 1) {
            const size_t in = candidates.size();
            std::vector<int> tb = filter(candidates, tc.scenario, tc.tiebreak, tc.epsilon_floor, 1.0);
            if (!tb.empty()) {
                candidates = tb;
            }
            gLexStats.tiebreaks_applied++;
            gLexStats.tiebreak_in += static_cast<long>(in);
            gLexStats.tiebreak_out += static_cast<long>(candidates.size());
            if (candidates.size() < in) gLexStats.tiebreaks_bit++;
        }
        // 046 M2: optional secondary conditional energy tie-break (when standalone_energy == false).
        if (tc.tiebreak2 != nullptr && candidates.size() > 1) {
            std::vector<int> tb2 = filter(candidates, tc.scenario, tc.tiebreak2, tc.epsilon_floor, 1.0);
            if (!tb2.empty()) {
                candidates = tb2;
            }
        }
    }

    // Pick randomly among remaining candidates
    if (candidates.empty()) return 0;
    return candidates[std::uniform_int_distribution<int>(0, static_cast<int>(candidates.size()) - 1)(rng::engine())];
}

// Minimax: worst-case scenario score (most positive = worst for negated scores)
double minimax_fitness(const std::vector<ScenarioScore>& scores) {
    double worst = -1e30;
    for (const auto& s : scores) {
        worst = std::max(worst, s.score);
    }
    return worst;
}
