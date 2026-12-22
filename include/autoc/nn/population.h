#ifndef NN_POPULATION_H
#define NN_POPULATION_H

#include <vector>
#include <cstdint>
#include <functional>
#include "autoc/nn/evaluator.h"

// Collection of NNGenome individuals with shared topology
struct NNPopulation {
    std::vector<NNGenome> individuals;
    std::vector<int> topology;        // Shared topology (all same shape)
    std::vector<uint8_t> recurrent;   // Per-layer recurrent flag, same size as topology (spec 027)
    int population_size;
    uint32_t generation;
    double best_fitness;
    int best_index;

    NNPopulation() : population_size(0), generation(0), best_fitness(0.0), best_index(0) {}
};

// Initialize population with Xavier-initialized individuals. `recurrent`
// is a per-layer flag vector parallel to `topology` (spec 027); pass an
// empty vector for fully feedforward networks.
void nn_init_population(NNPopulation& pop,
                        const std::vector<int>& topology,
                        const std::vector<uint8_t>& recurrent,
                        int size);

// Feedforward-only overload (legacy). Equivalent to passing an empty
// recurrent vector. Kept so tests and other callers don't need to thread
// the flag vector through when the network is pure feedforward.
inline void nn_init_population(NNPopulation& pop,
                               const std::vector<int>& topology,
                               int size) {
    nn_init_population(pop, topology, std::vector<uint8_t>{}, size);
}

// Arithmetic crossover (BLX-alpha blend)
NNGenome nn_arithmetic_crossover(const NNGenome& parent1, const NNGenome& parent2, float alpha);

// Gaussian mutation with self-adaptive sigma, optional mild L2 weight decay,
// and optional multi-scale step multiplier (1.0 = legacy bit-identical).
// w_i <- (1 - weight_decay) * w_i + N(0, (sigma * sigma_scale)^2). Applied to
// mutated offspring ONLY (never on elite clones).
void nn_gaussian_mutation(NNGenome& genome, double weight_decay = 0.0, double sigma_scale = 1.0);

// 045 Phase 0d — RMS of all genome weights (logged as w_rms in #NNGen).
double nn_weight_rms(const NNGenome& genome);

// 045 Phase 0d — lexicographic elitism ranking.
// Returns population indices sorted best-elite-first:
//   - Prefers zero-crash individuals if any exist (when scenario_scores are populated).
//   - Finds best_raw_score (most negative = best) in the top crash tier.
//   - Forms candidate band: fitness <= best_raw_score + elitism_band * |best_raw_score|.
//   - Ranks candidates inside the band by minimum aggregate ScenarioScore::control_effort
//     (tie-breaking on lower fitness, then index).
// When elitism_band <= 0.0 or all scenario_scores are empty, reduces to pure fitness sort.
std::vector<int> nn_rank_elites(const NNPopulation& pop, double elitism_band = 0.0);

// Sigma floor: minimum mutation sigma (0 = disabled). Set from config.
extern float nn_sigma_floor;

// Tournament selection
int nn_tournament_select(const NNPopulation& pop, int tournament_size);

// Selection function type: given population, return index of selected parent
using SelectionFn = std::function<int(const NNPopulation&)>;

// Evolution parameters (shared with GP config where noted)
struct NNEvolveParams {
    int tournament_size;         // GP & NN: TournamentSize
    double crossover_prob;       // GP & NN: CrossoverProbability (0-100)
    double creation_prob;        // GP & NN: CreationProbability (0-100)
    double mutation_prob;        // GP & NN: SwapMutationProbability (0-100)
    float crossover_alpha;       // NN only: NNCrossoverAlpha (-1 = random blend)
    int elitism_count = 1;       // GP & NN: AddBestToNewPopulation
    double elitism_band = 0.0;   // 045 Phase 0d: LexicographicElitismBand (e.g. 0.005 = 0.5%)
    double weight_decay = 0.0;   // 045 Phase 0d: NNWeightDecay (e.g. 0.003; mutated offspring only)
    bool multi_scale_mutation = false; // 046 M2: multi-scale sigma on mutation-only offspring
    SelectionFn select;          // Selection function (default: tournament on scalar fitness)
};

// Evolve one generation using config-driven parameters
void nn_evolve_generation(NNPopulation& pop, const NNEvolveParams& params);

#endif
