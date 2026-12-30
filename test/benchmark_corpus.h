#ifndef TROCHOIDS_BENCHMARK_CORPUS_H
#define TROCHOIDS_BENCHMARK_CORPUS_H

#include <cmath>
#include <random>
#include <vector>

#include "trochoids/trochoids.h"

// Random problems, shared by the tests and benchmarks/paper_benchmarks.cpp
namespace trochoid_bench
{

// Ranges the problems are drawn from: airspeed in m/s, wind as a fraction of it, max_kappa in 1/m
// (turn radius 50 m to 200 m), and start and goal positions within +/-box m
struct CorpusBounds
{
    double speed = 20.0;
    double wind_ratio_lo = 0.05;
    double wind_ratio_hi = 0.95;
    double kappa_lo = 0.005;
    double kappa_hi = 0.02;
    double box = 1500.0;
};

inline const CorpusBounds &corpus_bounds()
{
    static const CorpusBounds bounds;
    return bounds;
}

// Seed used for the paper's results
static const unsigned kCorpusSeed = 20260920;

// Sets up a solver for one configuration. Configurations differ only in these three options.
inline void apply_arm(trochoids::Trochoid &trochoid,
                      bool classification,
                      bool tight_long_path,
                      bool switching_functions)
{
    trochoid.use_dubins_if_low_wind = false;  // every problem has wind
    trochoid.include_BBB = true;
    trochoid.use_trochoid_classification = classification;
    trochoid.use_tight_long_path = tight_long_path;
    trochoid.use_switching_functions = switching_functions;
}

// Draws n random problems, skipping any with no path when every type is solved.
// A smaller box than the default gives more BBB paths, which are only best at short range.
inline std::vector<trochoids::Trochoid::Problem> make_benchmark_problems(
    int n, unsigned seed = kCorpusSeed, double box = 0.0)
{
    const CorpusBounds &b = corpus_bounds();
    if (box <= 0.0) box = b.box;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    std::vector<trochoids::Trochoid::Problem> problems;
    problems.reserve(n);
    while (static_cast<int>(problems.size()) < n)
    {
        const double wind_speed =
            (b.wind_ratio_lo + (b.wind_ratio_hi - b.wind_ratio_lo)*unit(rng))*b.speed;
        const double wind_bearing = 2*M_PI*unit(rng);

        trochoids::Trochoid::Problem problem;
        problem.v = b.speed;
        problem.max_kappa = b.kappa_lo + (b.kappa_hi - b.kappa_lo)*unit(rng);
        problem.wind = {wind_speed*std::cos(wind_bearing), wind_speed*std::sin(wind_bearing)};
        problem.X0 = {-box + 2*box*unit(rng), -box + 2*box*unit(rng), 2*M_PI*unit(rng)};
        problem.Xf = {-box + 2*box*unit(rng), -box + 2*box*unit(rng), 2*M_PI*unit(rng)};

        trochoids::Trochoid gate;
        gate.problem = problem;
        apply_arm(gate, false, false, false);
        if (gate.getTrochoid().empty())
        {
            continue;
        }
        problems.push_back(problem);
    }
    return problems;
}

// Distance from start to goal, in turn radii
inline double distance_in_radii(const trochoids::Trochoid::Problem &problem)
{
    const double dx = problem.Xf[0] - problem.X0[0];
    const double dy = problem.Xf[1] - problem.X0[1];
    return std::sqrt(dx*dx + dy*dy)*problem.max_kappa;
}

}  // namespace trochoid_bench

#endif  // TROCHOIDS_BENCHMARK_CORPUS_H
