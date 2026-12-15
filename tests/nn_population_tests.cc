#include <gtest/gtest.h>
#include "autoc/nn/population.h"
#include "autoc/nn/topology.h"
#include <cmath>
#include <map>
#include <algorithm>

// ============================================================
// T058: Population initialization tests
// ============================================================

TEST(NNPopulation, DefaultConstruction) {
    NNPopulation pop;
    EXPECT_EQ(pop.population_size, 0);
    EXPECT_EQ(pop.generation, 0u);
}

TEST(NNPopulation, InitPopulationCreatesCorrectSize) {
    NNPopulation pop;
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_init_population(pop, topology, 50);

    EXPECT_EQ(pop.population_size, 50);
    EXPECT_EQ(static_cast<int>(pop.individuals.size()), 50);
    EXPECT_EQ(pop.topology, topology);
    EXPECT_EQ(pop.generation, 0u);
}

TEST(NNPopulation, InitPopulationCorrectWeightCount) {
    NNPopulation pop;
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_init_population(pop, topology, 10);

    int expected_weights = nn_weight_count(topology);
    for (const auto& ind : pop.individuals) {
        EXPECT_EQ(static_cast<int>(ind.weights.size()), expected_weights);
        EXPECT_EQ(ind.topology, topology);
    }
}

TEST(NNPopulation, InitPopulationAllFinite) {
    NNPopulation pop;
    std::vector<int> topology(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    nn_init_population(pop, topology, 20);

    for (const auto& ind : pop.individuals) {
        for (float w : ind.weights) {
            EXPECT_TRUE(std::isfinite(w)) << "Non-finite weight found";
        }
    }
}

// ============================================================
// T055: Arithmetic crossover tests
// ============================================================

TEST(NNCrossover, ArithmeticBlend) {
    NNGenome parent1, parent2;
    parent1.topology = {2, 1};
    parent2.topology = {2, 1};
    parent1.weights = {1.0f, 0.0f, 0.0f};
    parent2.weights = {0.0f, 1.0f, 1.0f};

    // alpha = 0.5 -> uniform blend: child = 0.5 * p1 + 0.5 * p2
    NNGenome child = nn_arithmetic_crossover(parent1, parent2, 0.5f);

    ASSERT_EQ(child.weights.size(), 3u);
    EXPECT_NEAR(child.weights[0], 0.5f, 1e-5);
    EXPECT_NEAR(child.weights[1], 0.5f, 1e-5);
    EXPECT_NEAR(child.weights[2], 0.5f, 1e-5);
}

TEST(NNCrossover, ArithmeticBlendAlpha0) {
    NNGenome parent1, parent2;
    parent1.topology = {2, 1};
    parent2.topology = {2, 1};
    parent1.weights = {1.0f, 2.0f, 3.0f};
    parent2.weights = {4.0f, 5.0f, 6.0f};

    // alpha = 0 -> child = parent1 (no blending)
    NNGenome child = nn_arithmetic_crossover(parent1, parent2, 0.0f);

    EXPECT_NEAR(child.weights[0], 1.0f, 1e-5);
    EXPECT_NEAR(child.weights[1], 2.0f, 1e-5);
    EXPECT_NEAR(child.weights[2], 3.0f, 1e-5);
}

TEST(NNCrossover, ArithmeticBlendAlpha1) {
    NNGenome parent1, parent2;
    parent1.topology = {2, 1};
    parent2.topology = {2, 1};
    parent1.weights = {1.0f, 2.0f, 3.0f};
    parent2.weights = {4.0f, 5.0f, 6.0f};

    // alpha = 1 -> child = parent2
    NNGenome child = nn_arithmetic_crossover(parent1, parent2, 1.0f);

    EXPECT_NEAR(child.weights[0], 4.0f, 1e-5);
    EXPECT_NEAR(child.weights[1], 5.0f, 1e-5);
    EXPECT_NEAR(child.weights[2], 6.0f, 1e-5);
}

TEST(NNCrossover, PreservesTopology) {
    NNGenome parent1, parent2;
    parent1.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    parent2.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    int wc = nn_weight_count(parent1.topology);
    parent1.weights.resize(wc, 0.0f);
    parent2.weights.resize(wc, 1.0f);

    NNGenome child = nn_arithmetic_crossover(parent1, parent2, 0.5f);
    EXPECT_EQ(child.topology, parent1.topology);
    EXPECT_EQ(static_cast<int>(child.weights.size()), wc);
}

// ============================================================
// T056: Gaussian mutation tests
// ============================================================

TEST(NNMutation, ChangesWeights) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    genome.weights.resize(nn_weight_count(genome.topology), 0.0f);
    genome.mutation_sigma = 0.1f;

    // Save original weights
    std::vector<float> original = genome.weights;

    nn_gaussian_mutation(genome);

    // At least some weights should have changed
    bool any_changed = false;
    for (size_t i = 0; i < genome.weights.size(); i++) {
        if (genome.weights[i] != original[i]) {
            any_changed = true;
            break;
        }
    }
    EXPECT_TRUE(any_changed) << "Mutation didn't change any weights";
}

TEST(NNMutation, MeanChangeNearZero) {
    NNGenome genome;
    genome.topology = std::vector<int>(NN_TOPOLOGY, NN_TOPOLOGY + NN_NUM_LAYERS);
    genome.weights.resize(nn_weight_count(genome.topology), 0.0f);
    genome.mutation_sigma = 0.1f;

    nn_gaussian_mutation(genome);

    // Mean of mutated weights (from zero) should be near zero
    double sum = 0;
    for (float w : genome.weights) {
        sum += w;
    }
    double mean = sum / genome.weights.size();
    EXPECT_NEAR(mean, 0.0, 0.05) << "Mean mutation offset too large";
}

// ============================================================
// T057: Self-adaptive sigma test
// ============================================================

TEST(NNMutation, SigmaStaysPositive) {
    NNGenome genome;
    genome.topology = {2, 1};
    genome.weights.resize(nn_weight_count(genome.topology), 0.0f);
    genome.mutation_sigma = 0.01f;  // very small sigma

    for (int i = 0; i < 100; i++) {
        nn_gaussian_mutation(genome);
        EXPECT_GT(genome.mutation_sigma, 0.0f) << "Sigma went non-positive at iteration " << i;
    }
}

TEST(NNMutation, SigmaMutates) {
    NNGenome genome;
    genome.topology = {2, 1};
    genome.weights.resize(nn_weight_count(genome.topology), 0.0f);
    float original_sigma = 0.1f;
    genome.mutation_sigma = original_sigma;

    // After many mutations, sigma should have changed
    bool sigma_changed = false;
    for (int i = 0; i < 50; i++) {
        nn_gaussian_mutation(genome);
        if (std::abs(genome.mutation_sigma - original_sigma) > 1e-6f) {
            sigma_changed = true;
            break;
        }
    }
    EXPECT_TRUE(sigma_changed) << "Sigma didn't self-adapt after 50 mutations";
}

// ============================================================
// T059: Tournament selection test
// ============================================================

TEST(NNTournamentSelection, SelectsHigherFitness) {
    NNPopulation pop;
    pop.topology = {2, 1};
    pop.population_size = 10;
    pop.individuals.resize(10);

    // Lower fitness = better (this is a minimization problem)
    // Set up individuals with known fitness values
    for (int i = 0; i < 10; i++) {
        pop.individuals[i].topology = pop.topology;
        pop.individuals[i].weights.resize(nn_weight_count(pop.topology), 0.0f);
        pop.individuals[i].fitness = static_cast<double>(i) * 100.0;  // 0, 100, 200, ...
    }

    // Over many tournaments, the best individuals should be selected more often
    std::map<int, int> selection_counts;
    int trials = 1000;
    for (int i = 0; i < trials; i++) {
        int selected = nn_tournament_select(pop, 3);
        selection_counts[selected]++;
    }

    // The best individual (fitness=0, index=0) should be selected more than average
    EXPECT_GT(selection_counts[0], trials / 10)
        << "Best individual not selected frequently enough";
}

// ============================================================
// 045 Phase 0d (T119) — Mild L2 weight decay & w_rms diagnostic
// ============================================================

TEST(NNMutation, WeightRmsMatchesFormula_045) {
    NNGenome g;
    g.weights = {3.0f, -4.0f};  // rms = sqrt((9+16)/2) = sqrt(12.5)
    EXPECT_NEAR(nn_weight_rms(g), std::sqrt(12.5), 1e-6);

    NNGenome empty;
    EXPECT_DOUBLE_EQ(nn_weight_rms(empty), 0.0);
}

TEST(NNMutation, WeightDecayKeepsRmsBoundedWithoutZeroing_045) {
    // Compare two large-weight-vector genomes under 400 generations of mutation:
    //   - zero decay: random walk grows RMS ~ sigma * sqrt(400) (~2.0+)
    //   - weight_decay = 0.003: shrinks large initial weights (RMS=4.0) toward
    //     equilibrium ~ sigma / sqrt(2*lambda) (~0.65-1.3), strictly > 0 and finite.
    NNGenome decayed;
    decayed.topology = {32, 32};
    decayed.weights.assign(nn_weight_count(decayed.topology), 4.0f);  // inflated initial weights
    decayed.mutation_sigma = 0.08f;

    NNGenome undecayed = decayed;

    for (int gen = 0; gen < 400; ++gen) {
        decayed.mutation_sigma = 0.08f;
        undecayed.mutation_sigma = 0.08f;
        nn_gaussian_mutation(decayed, /*weight_decay=*/0.003);
        nn_gaussian_mutation(undecayed, /*weight_decay=*/0.0);
    }

    const double rms_decayed = nn_weight_rms(decayed);
    const double rms_undecayed = nn_weight_rms(undecayed);
    EXPECT_TRUE(std::isfinite(rms_decayed));
    EXPECT_GT(rms_decayed, 0.3) << "weight decay must NOT collapse weights to zero";
    EXPECT_LT(rms_decayed, 2.0) << "weight decay must pull inflated RMS=4.0 back toward equilibrium";
    EXPECT_LT(rms_decayed, rms_undecayed * 0.5)
        << "decayed RMS (" << rms_decayed << ") must be far below undecayed (" << rms_undecayed << ")";
}

TEST(NNMutation, WeightDecayNeverMutatesEliteClones_045) {
    NNPopulation pop;
    std::vector<int> topology = {4, 4, 2};
    nn_init_population(pop, topology, 10);

    // Pin individual 3 as the unique elite with distinctive weights.
    for (int i = 0; i < pop.population_size; ++i) {
        pop.individuals[i].fitness = (i == 3) ? -1000.0 : -100.0;
        ScenarioScore sc;
        sc.score = pop.individuals[i].fitness;
        sc.control_effort = 10.0;
        pop.individuals[i].scenario_scores = {sc};
    }
    const std::vector<float> eliteWeightsBefore = pop.individuals[3].weights;

    NNEvolveParams params;
    params.tournament_size = 3;
    params.crossover_prob = 50.0;
    params.creation_prob = 0.0;
    params.mutation_prob = 50.0;
    params.crossover_alpha = 0.5f;
    params.elitism_count = 1;
    params.elitism_band = 0.005;
    params.weight_decay = 0.05;  // aggressive decay to make any elite leak obvious

    nn_evolve_generation(pop, params);

    ASSERT_EQ(pop.individuals[0].weights.size(), eliteWeightsBefore.size());
    EXPECT_EQ(pop.individuals[0].weights, eliteWeightsBefore)
        << "elite clone must be preserved bit-identically with zero weight decay";
}

// 046 t6: multi-scale mutation produces both fine local refinements and coarse jumps
// while honoring sigma_floor and never disturbing elite clones.
TEST(NNMutation, MultiScaleMutationProducesFineAndCoarseSteps_046) {
    rng::seed(46202612);
    nn_sigma_floor = 0.05f;

    NNPopulation pop;
    std::vector<int> topology = {16, 16, 3};
    nn_init_population(pop, topology, 200);

    // Zero all weights and pin uniform sigma = 0.12 so delta RMS directly measures applied sigma.
    for (auto& ind : pop.individuals) {
        std::fill(ind.weights.begin(), ind.weights.end(), 0.0f);
        ind.mutation_sigma = 0.12f;
        ind.fitness = -10.0;
    }
    pop.individuals[0].fitness = -100.0;

    NNEvolveParams params;
    params.tournament_size = 2;
    params.crossover_prob = 0.0;
    params.creation_prob = 0.0;
    params.mutation_prob = 100.0;
    params.crossover_alpha = 0.5f;
    params.elitism_count = 5;
    params.weight_decay = 0.0;
    params.multi_scale_mutation = true;

    nn_evolve_generation(pop, params);

    // Top 5 elites untouched
    for (int i = 0; i < 5; ++i) {
        EXPECT_DOUBLE_EQ(nn_weight_rms(pop.individuals[i]), 0.0);
        EXPECT_FLOAT_EQ(pop.individuals[i].mutation_sigma, 0.12f);
    }

    int fineCount = 0, coarseCount = 0;
    for (int i = 5; i < pop.population_size; ++i) {
        EXPECT_GE(pop.individuals[i].mutation_sigma, nn_sigma_floor);
        const double rms = nn_weight_rms(pop.individuals[i]);
        // Fine 0.35x: stored sigma ~0.12*0.77=0.092, applied ~0.032; nominal ~0.12; jump ~0.20
        if (rms < 0.06) ++fineCount;
        if (rms > 0.16) ++coarseCount;
    }
    EXPECT_GT(fineCount, 40) << "expected ~35% fine local-refinement offspring (~68 of 195)";
    EXPECT_GT(coarseCount, 10) << "expected ~15% coarse jump offspring (~29 of 195)";
    nn_sigma_floor = 0.0f;
}
