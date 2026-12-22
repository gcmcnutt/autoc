#pragma once

#include <vector>
#include <string>
#include "autoc/eval/fitness_decomposition.h"

enum class SelectionMode {
    SUM,        // Legacy: tournament on scalar fitness (lower is better)
    MINIMAX,    // Tournament on worst-scenario fitness (lower is better)
    LEXICASE    // Epsilon-lexicase: single dimension per scenario (score, lower is better)
};

SelectionMode parseSelectionMode(const std::string& str);
const char* selectionModeToString(SelectionMode mode);

// 045 Phase 0d — conditional composite control-effort tie-break telemetry.
// Pure counters (no PRNG, no effect on the pick), accumulated across the
// lexicase_select calls of one breeding pass and drained by the trainer for
// the per-gen `#GenSel` line. Answers early whether the conditional tie-break
// on ScenarioScore::control_effort actually BITES (removes candidates) and
// over how many score-survivors it chooses.
struct LexicaseStats {
    long selections = 0;         // lexicase_select calls
    long cases_applied = 0;      // test cases evaluated (all fields)
    long tiebreaks_applied = 0;  // tie-breaks evaluated (>1 candidate going in)
    long tiebreaks_bit = 0;      // tie-breaks that removed >= 1 candidate
    long tiebreak_in = 0;        // Σ candidates entering a tie-break
    long tiebreak_out = 0;       // Σ candidates leaving it
};
LexicaseStats drainLexicaseStats();  // returns the accumulated counters and zeroes them

// Lexicase selection (022; 027/035 multi-axis; 045 Phase 0d control-effort tie-break).
// Each selection event shuffles the (scenario × field) test-case pool and, per
// test case, keeps candidates within epsilon of the best. Returns an index into
// the population.
//
// Epsilon mode (035 FR-003):
//   use_mad_epsilon == false (constant): eps = max(0.5 floor, |best|·`epsilon`)
//   use_mad_epsilon == true  (mad):      eps = per-axis MAD (median abs deviation)
//                                        of the field over the surviving candidates.
//
// Conditional tie-break (045 Phase 0d + 046 M2 tuning):
//   When `control_effort_tiebreak == true`, inside every tracking `score` case,
//   after filtering S1 on `score` (with `score_eps_scale` multiplying the score
//   epsilon so sparse-reward M2 lets near-tied trackers enter tie-breaking),
//   filter S2 on `ScenarioScore::control_effort` (lower is better).
//   When `standalone_energy == false` (046 M2 glider-free mode), standalone
//   `energy_score` cases are omitted from the shuffled pool so zero-tracking
//   passive gliders can never win a parent pick; instead, `energy_score` runs
//   as a second conditional tie-break after `control_effort` inside `score`
//   cases (strictly among surviving trackers).
int lexicase_select(const std::vector<std::vector<ScenarioScore>>& all_scores,
                    int pop_size, bool use_mad_epsilon, double epsilon = 0.05,
                    bool control_effort_tiebreak = false,   // 045 Phase 0d — conditional effort tie-break
                    bool standalone_energy = true,          // 046 M2 — false moves energy to conditional tie-break
                    double score_eps_scale = 1.0);          // 046 M2 — multiplier on tracking score epsilon

// Minimax fitness: worst-case scenario drives selection.
double minimax_fitness(const std::vector<ScenarioScore>& scores);
