#include "autoc/nn/population.h"
#include "autoc/util/rng.h"
#include <cmath>
#include <algorithm>
#include <limits>

// Sigma floor: set from config, 0 = disabled (use hardcoded 1e-6 minimum)
float nn_sigma_floor = 0.0f;

namespace {
inline double randDouble() { return rng::randDouble(); }
inline double randGaussian(double sigma) { return rng::randGaussian(sigma); }
inline int randInt(int max_exclusive) { return rng::randInt(max_exclusive); }
} // namespace

// ============================================================
// T064: Population initialization
// ============================================================

void nn_init_population(NNPopulation& pop,
                        const std::vector<int>& topology,
                        const std::vector<uint8_t>& recurrent,
                        int size) {
    pop.topology = topology;
    pop.recurrent = recurrent;
    pop.population_size = size;
    pop.generation = 0;
    pop.best_fitness = std::numeric_limits<double>::max();
    pop.best_index = 0;

    pop.individuals.resize(size);
    for (int i = 0; i < size; i++) {
        pop.individuals[i].topology = topology;
        pop.individuals[i].recurrent = recurrent;
        pop.individuals[i].generation = 0;
        pop.individuals[i].mutation_sigma = 0.1f;
        pop.individuals[i].fitness = 0.0;
        nn_xavier_init(pop.individuals[i]);
    }
}

// ============================================================
// T061: Arithmetic crossover (BLX-alpha blend)
// ============================================================

NNGenome nn_arithmetic_crossover(const NNGenome& parent1, const NNGenome& parent2, float alpha) {
    NNGenome child;
    child.topology = parent1.topology;
    child.recurrent = parent1.recurrent;
    child.generation = parent1.generation;
    child.mutation_sigma = (parent1.mutation_sigma + parent2.mutation_sigma) * 0.5f;
    child.fitness = 0.0;

    size_t n = parent1.weights.size();
    child.weights.resize(n);

    if (alpha < 0) {
        // Random alpha per weight (BLX-α with α=-1 means uniform random blend)
        for (size_t i = 0; i < n; i++) {
            float a = static_cast<float>(randDouble());
            child.weights[i] = (1.0f - a) * parent1.weights[i] + a * parent2.weights[i];
        }
    } else {
        // Fixed alpha blend: child = (1-alpha)*p1 + alpha*p2
        for (size_t i = 0; i < n; i++) {
            child.weights[i] = (1.0f - alpha) * parent1.weights[i] + alpha * parent2.weights[i];
        }
    }

    return child;
}

// ============================================================
// T062: Gaussian mutation with self-adaptive sigma
// ============================================================

void nn_gaussian_mutation(NNGenome& genome, double weight_decay, double sigma_scale) {
    // Self-adapt sigma: sigma' = sigma * exp(tau * N(0,1))
    // tau = 1 / sqrt(2 * n) per Schwefel (1981)
    double n = static_cast<double>(genome.weights.size());
    double tau = 1.0 / std::sqrt(2.0 * n);
    double sigma_perturbation = std::exp(tau * randGaussian(1.0));
    if (sigma_scale != 1.0 && sigma_scale > 0.0) {
        // Gently pull stored sigma toward the chosen multi-scale regime so winning
        // fine/coarse offspring adapt sigma faster than tau ≈ 0.013 alone.
        sigma_perturbation *= std::pow(sigma_scale, 0.25);
    }
    genome.mutation_sigma = static_cast<float>(genome.mutation_sigma * sigma_perturbation);

    // Clamp sigma to reasonable range (sigma floor from config if set)
    float sigma_min = nn_sigma_floor > 0.0f ? nn_sigma_floor : 1e-6f;
    constexpr float SIGMA_MAX = 5.0f;
    if (genome.mutation_sigma < sigma_min) genome.mutation_sigma = sigma_min;
    if (genome.mutation_sigma > SIGMA_MAX) genome.mutation_sigma = SIGMA_MAX;

    const double applied_sigma = (sigma_scale > 0.0)
        ? (static_cast<double>(genome.mutation_sigma) * sigma_scale)
        : static_cast<double>(genome.mutation_sigma);

    // Mutate weights with mild L2 weight decay: w <- (1 - lambda) * w + N(0, applied_sigma^2)
    const double decay_factor = 1.0 - std::clamp(weight_decay, 0.0, 1.0);
    for (size_t i = 0; i < genome.weights.size(); i++) {
        const double decayed = decay_factor * static_cast<double>(genome.weights[i]);
        genome.weights[i] = static_cast<float>(decayed + randGaussian(applied_sigma));
    }
}

double nn_weight_rms(const NNGenome& genome) {
    if (genome.weights.empty()) return 0.0;
    double sum_sq = 0.0;
    for (float w : genome.weights) {
        const double d = static_cast<double>(w);
        sum_sq += d * d;
    }
    return std::sqrt(sum_sq / static_cast<double>(genome.weights.size()));
}

std::vector<int> nn_rank_elites(const NNPopulation& pop, double elitism_band) {
    const int n = static_cast<int>(pop.individuals.size());
    std::vector<int> sorted_idx(n);
    for (int i = 0; i < n; i++) sorted_idx[i] = i;
    if (n <= 1) return sorted_idx;

    bool any_scores = false;
    std::vector<int> crashes(n, 0);
    std::vector<double> effort(n, 0.0);
    for (int i = 0; i < n; i++) {
        const auto& sc = pop.individuals[i].scenario_scores;
        if (!sc.empty()) {
            any_scores = true;
            int c = 0;
            double e = 0.0;
            for (const auto& s : sc) {
                if (s.crashed) ++c;
                e += s.control_effort;
            }
            crashes[i] = c;
            effort[i] = e;
        }
    }

    // Legacy / fitness-only fallback when band disabled or no scenario_scores attached.
    if (elitism_band <= 0.0 || !any_scores) {
        std::sort(sorted_idx.begin(), sorted_idx.end(), [&](int a, int b) {
            if (pop.individuals[a].fitness != pop.individuals[b].fitness) {
                return pop.individuals[a].fitness < pop.individuals[b].fitness;
            }
            return a < b;
        });
        return sorted_idx;
    }

    // Find best_raw_score (most negative = best) globally across ALL individuals.
    // Fitness already includes OobCrashPenaltyWeight; never pre-filter by zero-crash
    // globally, or a passive zero-crash glider can hijack the elite from a real tracker.
    double best_raw_score = std::numeric_limits<double>::infinity();
    for (int i = 0; i < n; i++) {
        if (pop.individuals[i].fitness < best_raw_score) {
            best_raw_score = pop.individuals[i].fitness;
        }
    }
    const double band_limit = std::isfinite(best_raw_score)
        ? (best_raw_score + elitism_band * std::abs(best_raw_score))
        : best_raw_score;

    std::vector<uint8_t> in_band(n, 0);
    for (int i = 0; i < n; i++) {
        in_band[i] = (std::isfinite(band_limit) && (pop.individuals[i].fitness <= band_limit)) ? 1 : 0;
    }

    std::sort(sorted_idx.begin(), sorted_idx.end(), [&](int a, int b) -> bool {
        if (in_band[a] != in_band[b]) return in_band[a] != 0;
        if (in_band[a]) {
            // ONLY inside the score band: prefer fewer crashes (0 crashes first),
            // then calmest (lowest control_effort), then best fitness.
            if (crashes[a] != crashes[b]) return crashes[a] < crashes[b];
            if (effort[a] != effort[b]) return effort[a] < effort[b];
            if (pop.individuals[a].fitness != pop.individuals[b].fitness) {
                return pop.individuals[a].fitness < pop.individuals[b].fitness;
            }
            return a < b;
        }
        // Outside the band: rank by best fitness as usual.
        if (pop.individuals[a].fitness != pop.individuals[b].fitness) {
            return pop.individuals[a].fitness < pop.individuals[b].fitness;
        }
        if (crashes[a] != crashes[b]) return crashes[a] < crashes[b];
        if (effort[a] != effort[b]) return effort[a] < effort[b];
        return a < b;
    });

    return sorted_idx;
}

// ============================================================
// T063: Tournament selection (minimization — lower fitness is better)
// ============================================================

int nn_tournament_select(const NNPopulation& pop, int tournament_size) {
    int best_idx = randInt(pop.population_size);
    double best_fitness = pop.individuals[best_idx].fitness;

    for (int i = 1; i < tournament_size; i++) {
        int candidate = randInt(pop.population_size);
        if (pop.individuals[candidate].fitness < best_fitness) {
            best_idx = candidate;
            best_fitness = pop.individuals[candidate].fitness;
        }
    }

    return best_idx;
}

// ============================================================
// T065: Evolve one generation
// ============================================================

void nn_evolve_generation(NNPopulation& pop, const NNEvolveParams& params) {
    int n = pop.population_size;
    if (n < 2) return;

    // Find elites via lexicographic elitism (score band -> minimum control_effort).
    // When params.elitism_band <= 0 or scenario_scores are absent, reduces to pure fitness sort.
    std::vector<int> sorted_idx = nn_rank_elites(pop, params.elitism_band);

    int elitism_count = std::max(0, std::min(params.elitism_count, n - 1));

    // Create next generation
    std::vector<NNGenome> next_gen;
    next_gen.reserve(n);

    // Elitism: keep top individuals unchanged (GP & NN: AddBestToNewPopulation)
    for (int i = 0; i < elitism_count; i++) {
        next_gen.push_back(pop.individuals[sorted_idx[i]]);
    }

    // Probability buckets (GP & NN: CrossoverProbability, CreationProbability, SwapMutationProbability)
    // crossover_prob: crossover + mutation
    // mutation_prob: mutation only (no crossover)
    // creation_prob: fresh random individual
    // remainder: crossover only (no mutation)
    double total = params.crossover_prob + params.creation_prob + params.mutation_prob;
    double cross_thresh = params.crossover_prob / total;
    double create_thresh = cross_thresh + params.creation_prob / total;
    double mutate_thresh = create_thresh + params.mutation_prob / total;

    int tournament_size = std::max(2, params.tournament_size); // GP & NN: TournamentSize

    // Selection function: use custom if provided, else default tournament
    SelectionFn selectParent = params.select
        ? params.select
        : SelectionFn([&](const NNPopulation& p) { return nn_tournament_select(p, tournament_size); });

    // Fill remaining slots
    for (int i = elitism_count; i < n; i++) {
        double r = randDouble();

        if (r < cross_thresh) {
            // Crossover + mutation
            int p1 = selectParent(pop);
            int p2 = selectParent(pop);
            NNGenome child = nn_arithmetic_crossover(
                pop.individuals[p1], pop.individuals[p2],
                params.crossover_alpha);  // NN only: NNCrossoverAlpha
            child.generation = pop.generation + 1;
            nn_gaussian_mutation(child, params.weight_decay);
            next_gen.push_back(std::move(child));
        } else if (r < create_thresh) {
            // Fresh random individual (CreationProbability)
            NNGenome fresh;
            fresh.topology = pop.topology;
            fresh.recurrent = pop.recurrent;
            fresh.generation = pop.generation + 1;
            fresh.mutation_sigma = pop.individuals[0].mutation_sigma;
            fresh.fitness = 0.0;
            nn_xavier_init(fresh);
            next_gen.push_back(std::move(fresh));
        } else if (r < mutate_thresh) {
            // Mutation only, no crossover (SwapMutationProbability)
            int p = selectParent(pop);
            NNGenome child = pop.individuals[p]; // copy
            child.generation = pop.generation + 1;
            double sigma_scale = 1.0;
            if (params.multi_scale_mutation) {
                // 046 M2: multi-scale local refinement (35% fine 0.35x, 50% nominal 1.0x, 15% jump 1.5x)
                const double ms = randDouble();
                if (ms < 0.35) sigma_scale = 0.35;
                else if (ms >= 0.85) sigma_scale = 1.5;
            }
            nn_gaussian_mutation(child, params.weight_decay, sigma_scale);
            next_gen.push_back(std::move(child));
        } else {
            // Crossover only, no mutation (remainder)
            int p1 = selectParent(pop);
            int p2 = selectParent(pop);
            NNGenome child = nn_arithmetic_crossover(
                pop.individuals[p1], pop.individuals[p2],
                params.crossover_alpha);
            child.generation = pop.generation + 1;
            next_gen.push_back(std::move(child));
        }
    }

    pop.individuals = std::move(next_gen);
    pop.generation++;
    pop.best_fitness = pop.individuals[0].fitness;
    pop.best_index = 0;
}
