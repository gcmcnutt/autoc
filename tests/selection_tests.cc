#include <gtest/gtest.h>
#include <vector>
#include <map>
#include "autoc/eval/selection.h"
#include "autoc/nn/population.h"

// Helper: build scenario scores for N individuals with M scenarios
// scores[individual][scenario] = negated score (lower = better)
static std::vector<std::vector<ScenarioScore>> makeScores(
    int pop_size, int num_scenarios,
    const std::vector<std::vector<double>>& score_values  // [individual][scenario], already negated
) {
    std::vector<std::vector<ScenarioScore>> all_scores(pop_size);
    for (int i = 0; i < pop_size; i++) {
        all_scores[i].resize(num_scenarios);
        for (int s = 0; s < num_scenarios; s++) {
            all_scores[i][s].score = score_values[i][s];
        }
    }
    return all_scores;
}

// T018: lexicase selects individual with best (most negative) score
TEST(Selection022, LexicaseBestScore) {
    // 3 individuals, 2 scenarios
    // Individual 0: score (-100, -100) — best
    // Individual 1: score (-50, -50) — medium
    // Individual 2: score (-10, -10) — worst
    auto scores = makeScores(3, 2,
        {{-100.0, -100.0}, {-50.0, -50.0}, {-10.0, -10.0}}
    );

    std::map<int, int> counts;
    for (int i = 0; i < 1000; i++) {
        int selected = lexicase_select(scores, 3, false);
        counts[selected]++;
    }

    // Individual 0 (best score) should dominate
    EXPECT_GT(counts[0], counts[1]);
    EXPECT_GT(counts[0], counts[2]);
}

// T018: tie-breaking — equal scores should select roughly uniformly
TEST(Selection022, LexicaseTieBreaking) {
    // 2 individuals with identical scores
    auto scores = makeScores(2, 2,
        {{-50.0, -50.0}, {-50.0, -50.0}}
    );

    std::map<int, int> counts;
    for (int i = 0; i < 1000; i++) {
        int selected = lexicase_select(scores, 2, false);
        counts[selected]++;
    }

    // Both should be selected roughly equally (within margin)
    EXPECT_GT(counts[0], 300);
    EXPECT_GT(counts[1], 300);
}

// T018: per-scenario differentiation — individual excels on different scenarios
TEST(Selection022, LexicasePerScenarioDifferentiation) {
    // Individual 0: great on scenario 0, bad on scenario 1
    // Individual 1: bad on scenario 0, great on scenario 1
    auto scores = makeScores(2, 2,
        {{-100.0, -10.0}, {-10.0, -100.0}}
    );

    std::map<int, int> counts;
    for (int i = 0; i < 1000; i++) {
        int selected = lexicase_select(scores, 2, false);
        counts[selected]++;
    }

    // Both should be selected roughly equally (each wins on one scenario)
    EXPECT_GT(counts[0], 300);
    EXPECT_GT(counts[1], 300);
}

// Minimax: worst-case scenario (most positive score = worst)
TEST(Selection022, MinimaxWorstScenario) {
    std::vector<ScenarioScore> scores(3);
    scores[0].score = -100.0;  // good
    scores[1].score = -10.0;   // bad (closest to zero = worst)
    scores[2].score = -50.0;   // medium

    double mm = minimax_fitness(scores);
    // Should return the most positive (worst) score: -10
    EXPECT_DOUBLE_EQ(mm, -10.0);
}

// parseSelectionMode
TEST(Selection022, ParseMode) {
    EXPECT_EQ(parseSelectionMode("sum"), SelectionMode::SUM);
    EXPECT_EQ(parseSelectionMode("minimax"), SelectionMode::MINIMAX);
    EXPECT_EQ(parseSelectionMode("lexicase"), SelectionMode::LEXICASE);
    EXPECT_EQ(parseSelectionMode("unknown"), SelectionMode::SUM);
}

// selectionModeToString
TEST(Selection022, ModeToString) {
    EXPECT_STREQ(selectionModeToString(SelectionMode::SUM), "sum");
    EXPECT_STREQ(selectionModeToString(SelectionMode::MINIMAX), "minimax");
    EXPECT_STREQ(selectionModeToString(SelectionMode::LEXICASE), "lexicase");
}

// ============================================================
// T043 (spec 027 C2 v3): energy test cases in lexicase pool
// energy_score = Σ (out_th - 1) / 2 per tick across scenario;
// values are in [-N, 0] with lower (more negative) = less energy used.
// ============================================================

// Helper: build scores with tracking + energy (and optional stability)
// per individual/scenario. Existing tests keep stability=0 (neutral).
static std::vector<std::vector<ScenarioScore>> makeScoresWithEnergy(
    int pop_size, int num_scenarios,
    const std::vector<std::vector<double>>& tracking,
    const std::vector<std::vector<double>>& energy
) {
    std::vector<std::vector<ScenarioScore>> all(pop_size);
    for (int i = 0; i < pop_size; i++) {
        all[i].resize(num_scenarios);
        for (int s = 0; s < num_scenarios; s++) {
            all[i][s].score = tracking[i][s];
            all[i][s].energy_score = energy[i][s];
            // stability_score defaults to 0 — equal across individuals,
            // so the stability lexicase round will be a pass-through.
        }
    }
    return all;
}

// ============================================================
// 035 FR-003 — MAD-relative epsilon (T031)
// ============================================================

// Same scores, different survivor sets per mode. Constant epsilon is the
// RELATIVE term max(0.5, |best|·0.05); at |best|=100 that's 5 (wide). MAD over
// a tight cluster is much smaller, so MAD filters where constant does not.
// (energy_score defaults 0 → energy axis is a universal tie; tracking drives it.)
TEST(Selection035MadEpsilon, MadNarrowsVsConstantRelative) {
    auto scores = makeScores(3, 1, {{-100.0}, {-98.0}, {-97.0}});

    // Constant: eps=max(0.5,|−100|·0.05)=5 → all within best+5=-95 → ~uniform.
    std::map<int, int> c;
    for (int i = 0; i < 3000; i++) c[lexicase_select(scores, 3, /*mad=*/false)]++;
    EXPECT_GT(c[0], 300); EXPECT_GT(c[1], 300); EXPECT_GT(c[2], 300)
        << "constant relative eps (5) keeps all three";

    // MAD: values {-100,-98,-97}, median -98, |dev| {2,0,1}, MAD=1 → survivors
    // ≤ best+1 = -99 → ONLY ind0.
    std::map<int, int> m;
    for (int i = 0; i < 3000; i++) m[lexicase_select(scores, 3, /*mad=*/true)]++;
    EXPECT_GT(m[0], 2700) << "mad: tight MAD=1 keeps only the best";
    EXPECT_EQ(m[1], 0); EXPECT_EQ(m[2], 0);
}

// Constant mode pins the historical fixed-0.5 floor (SC-003: bit-reproducible
// path; the rebuild-perf replay gate is the full guarantee). Small magnitudes so
// |best|·0.05 < 0.5 and the floor governs.
TEST(Selection035MadEpsilon, ConstantFloorIsHalf) {
    auto scores = makeScores(3, 1, {{-5.0}, {-4.6}, {-4.0}});
    // best=-5, eps=max(0.5, 0.25)=0.5 → survivors ≤ -4.5: ind0,ind1 in; ind2 out.
    std::map<int, int> c;
    for (int i = 0; i < 3000; i++) c[lexicase_select(scores, 3, /*mad=*/false)]++;
    EXPECT_GT(c[0], 100) << "ind0 best";
    EXPECT_GT(c[1], 100) << "ind1(-4.6) within the 0.5 floor";
    EXPECT_EQ(c[2], 0) << "ind2(-4.0) outside the 0.5 floor";
}

// ---------------------------------------------------------------------------
// 045 Phase 0d (T119) — Conditional control_effort tie-break, E1a crash-safe
// energy_score, all-attitude safety, and lexicographic elitism.
// ---------------------------------------------------------------------------
static std::vector<std::vector<ScenarioScore>> makeScoresWithEffort(
    int pop_size, int num_scenarios,
    const std::vector<std::vector<double>>& tracking,
    const std::vector<std::vector<double>>& effort,
    const std::vector<std::vector<double>>& energy = {}) {
    std::vector<std::vector<ScenarioScore>> all(pop_size);
    for (int i = 0; i < pop_size; i++) {
        all[i].resize(num_scenarios);
        for (int s = 0; s < num_scenarios; s++) {
            all[i][s].score = tracking[i][s];
            all[i][s].control_effort = effort[i][s];
            all[i][s].energy_score = energy.empty() ? 0.0 : energy[i][s];
        }
    }
    return all;
}

TEST(Selection027, EnergyBreaksTrackingTie) {
    auto scores = makeScoresWithEnergy(2, 2,
        /*tracking*/ {{-50.0, -50.0}, {-50.0, -50.0}},
        /*energy*/   {{ 10.0,  10.0}, { 90.0,  90.0}}
    );
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) counts[lexicase_select(scores, 2, false)]++;
    EXPECT_GT(counts[0], counts[1] * 3)
        << "efficient=" << counts[0] << " wasteful=" << counts[1];
}

TEST(Selection027, TradeoffBothSurvive) {
    auto scores = makeScoresWithEnergy(2, 2,
        /*tracking*/ {{-100.0, -100.0}, { -30.0,  -30.0}},
        /*energy*/   {{  90.0,   90.0}, {  10.0,   10.0}}
    );
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) counts[lexicase_select(scores, 2, false)]++;
    EXPECT_GT(counts[0], 200) << "A (tracks-better) wins = " << counts[0];
    EXPECT_GT(counts[1], 200) << "B (efficient) wins = " << counts[1];
}

TEST(Selection027, EqualEnergyFallsThroughToTracking) {
    auto scores = makeScoresWithEnergy(3, 2,
        /*tracking*/ {{-100.0, -100.0}, {-50.0, -50.0}, {-10.0, -10.0}},
        /*energy*/   {{  50.0,   50.0}, { 50.0,  50.0}, { 50.0,  50.0}}
    );
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) counts[lexicase_select(scores, 3, false)]++;
    EXPECT_GT(counts[0], counts[1]);
    EXPECT_GT(counts[0], counts[2]);
}

TEST(Selection045ControlEffort, TiebreakOffIsIgnored) {
    auto scores = makeScoresWithEffort(2, 2,
        /*tracking*/ {{-50.0, -50.0}, {-50.0, -50.0}},
        /*effort*/   {{ 10.0,  10.0}, {5000.0, 5000.0}});
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) {
        counts[lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/false)]++;
    }
    EXPECT_GT(counts[0], 600);
    EXPECT_GT(counts[1], 600);
}

TEST(Selection045ControlEffort, TiebreakKillsNyquistDitherAndThrottlePumping) {
    // Equal trackers: ind 0 flies calm (effort=15), ind 1 slams pitch/roll rails
    // or pumps throttle (effort=5000). Conditional tie-break kills ind 1 every time.
    auto scores = makeScoresWithEffort(2, 2,
        /*tracking*/ {{-500.0, -500.0}, {-500.0, -500.0}},
        /*effort*/   {{  15.0,   15.0}, {5000.0, 5000.0}});
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) {
        counts[lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/true)]++;
    }
    EXPECT_EQ(counts[0], 2000) << "calm tracker must beat rail-slammer/throttle-pumper 100%";
    EXPECT_EQ(counts[1], 0);
}

TEST(Selection045ControlEffort, AllAttitudeSafetySmoothSplitSBeatsPassiveFlyer) {
    // Ind 0 executes a smooth Split-S/loop (tracking=-1000, effort=25);
    // Ind 1 flies passive straight/inverted (tracking=-10, effort=0.0).
    // Tracking filters ind 1 out BEFORE control_effort tie-break runs.
    auto scores = makeScoresWithEffort(2, 4,
        /*tracking*/ {{-1000.0, -1000.0, -1000.0, -1000.0}, {-10.0, -10.0, -10.0, -10.0}},
        /*effort*/   {{   25.0,    25.0,    25.0,    25.0}, {  0.0,   0.0,   0.0,   0.0}});
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) {
        counts[lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/true)]++;
    }
    EXPECT_EQ(counts[0], 2000) << "smooth Split-S/loop tracker must beat passive zero-effort flyer 100%";
    EXPECT_EQ(counts[1], 0);
}

TEST(Selection045ControlEffort, EarlyCrasherCannotWinEnergyCase1) {
    // E1a end-to-end: 10-tick idle crasher (padded energy = 290 * 0.5 = 145.0,
    // padded effort = 290 * 50 * 0.5 = 7250.0) vs full-horizon 300-tick calm flyer
    // (energy = 300 * 0.5^2.5 * 0.5 ≈ 26.5, effort = 15.0).
    // Even when energy_score shuffles as Case #1, the crasher is eliminated immediately!
    const double calmEnergy = 300.0 * throttleEnergyStep(0.0) * kCadenceTickScale;
    const double crashEnergy = 290.0 * throttleEnergyStep(1.0) * kCadenceTickScale;
    const double crashEffort = 290.0 * controlEffortWorstPerTick(2.0) * kCadenceTickScale;
    auto scores = makeScoresWithEffort(2, 4,
        /*tracking*/ {{-1000.0, -1000.0, -1000.0, -1000.0}, {  -20.0,   -20.0,   -20.0,   -20.0}},
        /*effort*/   {{   15.0,    15.0,    15.0,    15.0}, {crashEffort, crashEffort, crashEffort, crashEffort}},
        /*energy*/   {{calmEnergy, calmEnergy, calmEnergy, calmEnergy},
                      {crashEnergy, crashEnergy, crashEnergy, crashEnergy}});
    std::map<int, int> counts;
    for (int i = 0; i < 2000; i++) {
        counts[lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/true)]++;
    }
    EXPECT_EQ(counts[0], 2000) << "full-horizon calm flyer must dominate crash-padded early crasher on all cases";
    EXPECT_EQ(counts[1], 0);
}

TEST(Selection045ControlEffort, TelemetryCountsTiebreakBites) {
    auto scores = makeScoresWithEffort(2, 2,
        /*tracking*/ {{-50.0, -50.0}, {-50.0, -50.0}},
        /*effort*/   {{ 10.0,  10.0}, { 90.0,  90.0}});
    (void)drainLexicaseStats();
    for (int i = 0; i < 100; i++) {
        (void)lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/false);
    }
    LexicaseStats off = drainLexicaseStats();
    EXPECT_EQ(off.selections, 100);
    EXPECT_EQ(off.tiebreaks_applied, 0) << "disabled tie-break must never run";
    for (int i = 0; i < 100; i++) {
        (void)lexicase_select(scores, 2, /*mad=*/true, 0.05, /*tiebreak=*/true);
    }
    LexicaseStats on = drainLexicaseStats();
    EXPECT_EQ(on.selections, 100);
    EXPECT_EQ(on.tiebreaks_applied, 100);
    EXPECT_EQ(on.tiebreaks_bit, 100);
    EXPECT_EQ(on.tiebreak_in, 200);
    EXPECT_EQ(on.tiebreak_out, 100);
    EXPECT_EQ(drainLexicaseStats().selections, 0) << "drain must reset";
}

TEST(Selection045LexicographicElitism, PicksCalmerFlyerInsideHalfPercentBand) {
    NNPopulation pop;
    pop.population_size = 3;
    pop.individuals.resize(3);

    auto attach = [](NNGenome& g, double score, double effort, bool crashed = false) {
        g.fitness = score;
        ScenarioScore s;
        s.score = score;
        s.control_effort = effort;
        s.crashed = crashed;
        g.scenario_scores = {s};
    };

    // Ind 0: violent raw-score leader (-10000.0, effort=50000)
    // Ind 1: calm flyer inside 0.5% band (-9960.0 <= -10000 + 50 = -9950, effort=2000)
    // Ind 2: lazy flyer outside 0.5% band (-9800.0 > -9950, effort=50)
    attach(pop.individuals[0], -10000.0, 50000.0);
    attach(pop.individuals[1],  -9960.0,  2000.0);
    attach(pop.individuals[2],  -9800.0,    50.0);

    const auto ranked = nn_rank_elites(pop, /*elitism_band=*/0.005);
    ASSERT_EQ(ranked.size(), 3u);
    EXPECT_EQ(ranked[0], 1) << "calm flyer inside 0.5% band must beat violent raw-score outlier";
    EXPECT_EQ(ranked[1], 0) << "violent leader inside band must still outrank lazy flyer outside band";
    EXPECT_EQ(ranked[2], 2);

    // If a clearly better tracker arrives outside 0.5% (-10200 -> band limit -10149),
    // neither -10000 nor -9960 is inside its band, so the clearly better tracker wins!
    pop.individuals.resize(4);
    pop.population_size = 4;
    attach(pop.individuals[3], -10200.0, 8000.0);
    const auto ranked2 = nn_rank_elites(pop, /*elitism_band=*/0.005);
    EXPECT_EQ(ranked2[0], 3) << "clearly superior tracker outside 0.5% band must still win";
}

TEST(Selection045LexicographicElitism, PrefersZeroCrashOverCrasherInsideBand) {
    NNPopulation pop;
    pop.population_size = 2;
    pop.individuals.resize(2);

    // Ind 0: 1 crash, best raw fitness -10000.0 (0.5% band extends to -9950.0)
    ScenarioScore s0; s0.score = -10000.0; s0.control_effort = 100.0; s0.crashed = true;
    pop.individuals[0].fitness = -10000.0;
    pop.individuals[0].scenario_scores = {s0};

    // Ind 1: 0 crashes, -9960.0 (inside 0.5% band), even with higher effort
    ScenarioScore s1; s1.score = -9960.0; s1.control_effort = 1000.0; s1.crashed = false;
    pop.individuals[1].fitness = -9960.0;
    pop.individuals[1].scenario_scores = {s1};

    const auto ranked = nn_rank_elites(pop, /*elitism_band=*/0.005);
    ASSERT_EQ(ranked.size(), 2u);
    EXPECT_EQ(ranked[0], 1) << "zero-crash individual inside 0.5% band must outrank crashing individual";
}

// 045 Phase 0d Bug #1 regression: global any_zero_crash pre-filter must NOT let a
// passive zero-crash glider hijack the elite from a real 1-crash tracker outside the band.
TEST(Selection045LexicographicElitism, LexicographicElitismDoesNotHijackToPassiveZeroCrashGlider_045) {
    auto makeInd = [](double fitness, int crashes, double effort) {
        NNGenome g;
        g.fitness = fitness;
        const int numScenarios = std::max(1, crashes);
        g.scenario_scores.resize(numScenarios);
        for (int i = 0; i < numScenarios; ++i) {
            g.scenario_scores[i].crashed = (i < crashes);
            g.scenario_scores[i].control_effort = (i == 0) ? effort : 0.0;
        }
        return g;
    };

    // Case 1: 0-crash passive glider (-1200, crashes=0, effort=1) vs
    //         1-crash real tracker (-34528, crashes=1, effort=500).
    // Band is [-34528, -34355.36]; glider is far outside -> tracker MUST be elite #0!
    {
        NNPopulation pop;
        pop.individuals = {
            makeInd(-1200.0,  /*crashes=*/0, /*effort=*/1.0),
            makeInd(-34528.0, /*crashes=*/1, /*effort=*/500.0),
        };
        pop.population_size = static_cast<int>(pop.individuals.size());

        const auto ranked = nn_rank_elites(pop, /*elitism_band=*/0.005);
        ASSERT_EQ(ranked.size(), 2u);
        EXPECT_EQ(ranked[0], 1)
            << "1-crash real tracker (-34528) MUST beat 0-crash passive glider (-1200)";
        EXPECT_EQ(ranked[1], 0);
    }

    // Case 2: add a 0-crash real tracker (-34400, crashes=0, effort=600) which IS inside
    // the 0.5% band of -34528 (-34528 + 0.005*34528 = -34355.36). Inside the band,
    // 0-crash beats 1-crash (even with slightly higher effort/score), while glider stays last.
    {
        NNPopulation pop;
        pop.individuals = {
            makeInd(-1200.0,  /*crashes=*/0, /*effort=*/1.0),
            makeInd(-34528.0, /*crashes=*/1, /*effort=*/500.0),
            makeInd(-34400.0, /*crashes=*/0, /*effort=*/600.0),
        };
        pop.population_size = static_cast<int>(pop.individuals.size());

        const auto ranked = nn_rank_elites(pop, /*elitism_band=*/0.005);
        ASSERT_EQ(ranked.size(), 3u);
        EXPECT_EQ(ranked[0], 2)
            << "0-crash tracker (-34400) inside 0.5% band must beat 1-crash tracker (-34528)";
        EXPECT_EQ(ranked[1], 1)
            << "1-crash tracker (-34528) inside band must still beat passive glider (-1200)";
        EXPECT_EQ(ranked[2], 0);
    }

    // Case 3: non-negative best_raw_score (>= 0, e.g. heavy crash penalty early gen)
    // band = best_raw_score + 0.005 * |best_raw_score| = 100.0 + 0.5 = 100.5.
    {
        NNPopulation pop;
        pop.individuals = {
            makeInd(100.0, /*crashes=*/1, /*effort=*/500.0),
            makeInd(100.4, /*crashes=*/1, /*effort=*/100.0),  // inside band, calmer
            makeInd(150.0, /*crashes=*/0, /*effort=*/1.0),    // outside band
        };
        pop.population_size = static_cast<int>(pop.individuals.size());

        const auto ranked = nn_rank_elites(pop, /*elitism_band=*/0.005);
        ASSERT_EQ(ranked.size(), 3u);
        EXPECT_EQ(ranked[0], 1) << "calmer flyer inside positive-fitness band wins";
        EXPECT_EQ(ranked[1], 0);
        EXPECT_EQ(ranked[2], 2);
    }
}

// 046 t6: standalone_energy=false prevents passive zero-tracking gliders from
// winning lexicase parent picks, while still preferring lower energy among
// equal-tracking candidates; score_eps_scale widens sparse score MAD entry into
// the conditional control_effort tie-break.
TEST(Selection, GliderFreeConditionalEnergyAndScoreEpsScale_046) {
    rng::seed(20261215);
    auto makeSc = [](double score, double energy, double effort) {
        ScenarioScore s;
        s.score = score;
        s.energy_score = energy;
        s.control_effort = effort;
        return s;
    };

    // Individual 0: passive glider (terrible tracking -5, ultra-low energy 1, tiny effort 1)
    // Individual 1: noisy tracker (good tracking -500, high energy 60, high effort 200)
    // Individual 2: calm efficient tracker (slightly behind -495, medium energy 40, low effort 50)
    // Individual 3: calm less-efficient tracker (tied -495, higher energy 55, same low effort 50)
    std::vector<std::vector<ScenarioScore>> pop = {
        { makeSc(  -5.0,  1.0,   1.0), makeSc(  -5.0,  1.0,   1.0) },
        { makeSc(-500.0, 60.0, 200.0), makeSc(-500.0, 60.0, 200.0) },
        { makeSc(-495.0, 40.0,  50.0), makeSc(-495.0, 40.0,  50.0) },
        { makeSc(-495.0, 55.0,  50.0), makeSc(-495.0, 55.0,  50.0) },
    };

    // With standalone_energy=true (legacy), the passive glider (0) wins ~50% of picks.
    int gliderLegacy = 0;
    for (int i = 0; i < 400; ++i) {
        if (lexicase_select(pop, 4, /*use_mad_epsilon=*/false, 0.05,
                            /*control_effort_tiebreak=*/true,
                            /*standalone_energy=*/true, /*score_eps_scale=*/1.0) == 0) {
            ++gliderLegacy;
        }
    }
    EXPECT_GT(gliderLegacy, 120) << "legacy standalone_energy=true should select low-energy glider frequently";

    // With standalone_energy=false, passive glider (0) NEVER wins; calm+efficient tracker (2) wins.
    int counts[4] = {0, 0, 0, 0};
    for (int i = 0; i < 400; ++i) {
        int pick = lexicase_select(pop, 4, /*use_mad_epsilon=*/false, 0.05,
                                   /*control_effort_tiebreak=*/true,
                                   /*standalone_energy=*/false, /*score_eps_scale=*/1.0);
        ASSERT_GE(pick, 0);
        ASSERT_LT(pick, 4);
        counts[pick]++;
    }
    EXPECT_EQ(counts[0], 0) << "standalone_energy=false MUST never select passive zero-tracking glider";
    EXPECT_EQ(counts[1], 0) << "high-effort noisy tracker must lose control_effort tie-break";
    EXPECT_EQ(counts[2], 400) << "calm AND energy-efficient tracker must win secondary conditional energy tie-break";

    // Verify score_eps_scale widens MAD entry: with sparse scores (-500, -470, -10, -10, -10),
    // median=-10, MAD=0! Wait: use non-zero MAD: (-500, -460, -400, -350, -300) -> median=-400,
    // abs devs=(100, 60, 0, 50, 100) -> MAD=60. Best=-500:
    //   at scale=0.5 (eps=30): only ind 0 (-500) survives -> noisy ind 0 wins 100%.
    //   at scale=1.0 (eps=60): ind 0 (-500, eff=200) and ind 1 (-460, eff=40) both survive -> calm ind 1 wins!
    std::vector<std::vector<ScenarioScore>> sparse = {
        { makeSc(-500.0, 50.0, 200.0) },
        { makeSc(-460.0, 50.0,  40.0) },
        { makeSc(-400.0, 50.0,  40.0) },
        { makeSc(-350.0, 50.0,  40.0) },
        { makeSc(-300.0, 50.0,  40.0) },
    };
    int pickTight = lexicase_select(sparse, 5, /*use_mad_epsilon=*/true, 0.05,
                                    /*control_effort_tiebreak=*/true,
                                    /*standalone_energy=*/false, /*score_eps_scale=*/0.5);
    int pickWide  = lexicase_select(sparse, 5, /*use_mad_epsilon=*/true, 0.05,
                                    /*control_effort_tiebreak=*/true,
                                    /*standalone_energy=*/false, /*score_eps_scale=*/1.0);
    EXPECT_EQ(pickTight, 0);
    EXPECT_EQ(pickWide, 1) << "widened score_eps_scale must bring calm near-tie into control_effort tie-break";
}
