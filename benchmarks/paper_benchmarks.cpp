// Measures the solve times and root solves in the paper, and checks the answers.
// README.md says how to build and run it, and what each section is for.

#include "benchmark_corpus.h"
#include "newton_grid_baseline.h"
#include "trochoids/trochoids.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

// From src/trochoids.cpp, not in its header. Used below to count the path types a solve tried.
using Cases = std::vector<std::tuple<double, double, double>>;
namespace trochoids
{
Cases get_trochoid_cases(bool include_BBB);
Cases del_picker(int init_quadrant, int final_quadrant);
Cases switching_cell(int a1, int a2, int t_rsr, int q_rsr, int t_lsl, int q_lsl);
void switching_signs(double radius, double x0, double y0, double yf, double psi_s,
                     double psi_g, double gx_lo, double gx_hi, int &t_rsr, int &q_rsr,
                     int &t_lsl, int &q_lsl);
}

namespace {

// ---- Timing and statistics ----

// Time for one problem in microseconds: the fastest of the runs, since noise only ever adds time
double time_solve(trochoids::Trochoid trochoid, int repeats, double waypoint_distance)
{
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < repeats; ++i)
    {
        const auto t0 = std::chrono::high_resolution_clock::now();
        const trochoids::Path path = trochoid.getTrochoid(waypoint_distance);
        const auto t1 = std::chrono::high_resolution_clock::now();
        if (path.empty())
        {
            return std::numeric_limits<double>::quiet_NaN();
        }
        best = std::min(best, std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    return best;
}

struct Stats
{
    long n = 0;
    double mean = 0.0, median = 0.0;
};

// Nearest-rank percentile: the smallest sample with at least a share p of them at or below it
double nearest_rank(const std::vector<double> &sorted, double p, long *rank_out)
{
    const long n = static_cast<long>(sorted.size());
    long rank = static_cast<long>(std::ceil(p*n));
    rank = std::max<long>(1, std::min(n, rank));
    if (rank_out != nullptr)
    {
        *rank_out = n - rank + 1;  // reported as "the kth largest"
    }
    return sorted[rank - 1];
}

Stats summarize(std::vector<double> samples)
{
    Stats stats;
    samples.erase(std::remove_if(samples.begin(), samples.end(),
                                 [](double x) { return !std::isfinite(x); }),
                  samples.end());
    if (samples.empty())
    {
        return stats;
    }
    std::sort(samples.begin(), samples.end());
    stats.n = static_cast<long>(samples.size());
    double total = 0.0;
    for (double x : samples) total += x;
    stats.mean = total/stats.n;
    stats.median = nearest_rank(samples, 0.50, nullptr);
    return stats;
}

double percent_change(double value, double reference)
{
    if (reference == 0.0) return std::numeric_limits<double>::quiet_NaN();
    return 100.0*(value/reference - 1.0);
}

// ---- Options ----

struct Options
{
    int n = 6000;
    int repeats = 7;
    unsigned seed = trochoid_bench::kCorpusSeed;
    int known_n = 100000;  // goals built from known paths; counted, not timed
    std::string csv;  // per-problem rows from the ablation, when set
    std::string section = "all";
    bool wants(const char *name) const { return section == "all" || section == name; }
};

// Waypoint distances in m. A large one for the timed runs, so that building the path adds little.
// 0 gives the default, one degree of turn per point.
const double kSolveOnly = 1000.0;
const double kDefaultWaypoints = 0.0;

// Half-width in m of a smaller square for start and goal, where BBB paths are best more often
const double kShortRangeBox = 200.0;

// ---- Configurations, counts, and replay ----

const double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Arm
{
    const char *label;
    const char *key;  // name in the CSV file
    bool classification;
    bool tight_long_path;
    bool switching;
    bool include_BBB;
};

// The five configurations of the paper's Table I, then the last one without BBB paths
const Arm kArms[] = {
    {"exhaustive",         "exhaustive",     false, false, false, true},
    {"classification, 4R", "classification", true,  false, false, true},
    {"+ switching",        "switching",      true,  false, true,  true},
    {"+ tighter test",     "tighter_test",   true,  true,  false, true},
    {"both refinements",   "both",           true,  true,  true,  true},
    {"both, without BBB",  "both_no_bbb",    true,  true,  true,  false},
};
const int kArmCount = 6;
const int kSelectionArms = 5;  // the first five: Table I
const int kExhaustive = 0;
const int kClassification = 1;
const int kBoth = 4;
const int kNoBBB = 5;

void configure(trochoids::Trochoid &trochoid, const Arm &arm)
{
    trochoid_bench::apply_arm(trochoid, arm.classification, arm.tight_long_path,
                              arm.switching);
    trochoid.include_BBB = arm.include_BBB;
}

// Path types solved that need root finding: RSL, LSR, RLR, and LRL.
// expected_roots is how many root solves they take, 6 for RSL or LSR and 2 for RLR or LRL.
struct TypeCount
{
    int numerical = 0;
    int expected_roots = 0;
};

Cases selected_candidates(const trochoids::Trochoid &t)
{
    const auto &interval = t.last_classification;
    if (!interval.applied) return trochoids::get_trochoid_cases(t.include_BBB);
    if (!t.use_switching_functions)
        return trochoids::del_picker(interval.a1, interval.a2);

    // same trochoidal frame as in trochoid_classification()
    const double psi_w =
        trochoids::WrapTo2Pi(std::atan2(t.problem.wind[1], t.problem.wind[0]));
    const double x0 = t.problem.X0[0]*std::cos(psi_w) + t.problem.X0[1]*std::sin(psi_w);
    const double y0 = -t.problem.X0[0]*std::sin(psi_w) + t.problem.X0[1]*std::cos(psi_w);
    const double yf = -t.problem.Xf[0]*std::sin(psi_w) + t.problem.Xf[1]*std::cos(psi_w);
    const double psi_s =
        trochoids::WrapTo2Pi(trochoids::WrapTo2Pi(t.problem.X0[2]) - psi_w);
    const double psi_g =
        trochoids::WrapTo2Pi(trochoids::WrapTo2Pi(t.problem.Xf[2]) - psi_w);
    int t_rsr, q_rsr, t_lsl, q_lsl;
    trochoids::switching_signs(1.0/t.problem.max_kappa, x0, y0, yf, psi_s, psi_g, interval.gx_lo,
                               interval.gx_hi, t_rsr, q_rsr, t_lsl, q_lsl);
    return trochoids::switching_cell(interval.a1, interval.a2, t_rsr, q_rsr, t_lsl, q_lsl);
}

TypeCount count_numerical_types(const trochoids::Trochoid &t)
{
    TypeCount count;
    std::set<std::string> seen;
    for (const auto &candidate : selected_candidates(t))
    {
        const std::string type = trochoids::Trochoid::case_name(candidate);
        if (!seen.insert(type).second)
        {
            std::fprintf(stderr, "duplicate candidate type %s\n", type.c_str());
            std::exit(2);
        }
        if (type == "RSL" || type == "LSR")
        {
            count.numerical++;
            count.expected_roots += 6;
        }
        else if (type == "RLR" || type == "LRL")
        {
            count.numerical++;
            count.expected_roots += 2;
        }
    }
    return count;
}

// Waypoint distance so large that the path only has the start of each segment, and the goal
const double kEndpointsOnly = 1e9;

struct State
{
    double x, y, psi;
};

// Flies turns (1 left, -1 right) and straights (0) in steady wind, without using the solver
State fly(State s, double v, double omega, const std::vector<double> &wind,
          const std::vector<std::pair<int, double>> &segments)
{
    for (const auto &segment : segments)
    {
        const int turn = segment.first;
        const double dt = segment.second;
        if (turn == 0)
        {
            s.x += (v*std::cos(s.psi) + wind[0])*dt;
            s.y += (v*std::sin(s.psi) + wind[1])*dt;
            continue;
        }
        const double psi_end = s.psi + turn*omega*dt;
        s.x += (v/(turn*omega))*(std::sin(psi_end) - std::sin(s.psi)) + wind[0]*dt;
        s.y += -(v/(turn*omega))*(std::cos(psi_end) - std::cos(s.psi)) + wind[1]*dt;
        s.psi = psi_end;
    }
    return s;
}

// Time to turn from heading a to b. A difference that is only rounding counts as 0, not 2*pi.
double turn_duration(int turn, double a, double b, double omega)
{
    double d = std::fmod(turn*(b - a), 2*M_PI);
    if (d < 0.0) d += 2*M_PI;
    if (d > 2*M_PI - 1e-9) d -= 2*M_PI;
    return std::max(0.0, d)/omega;
}

struct ReplayResult
{
    bool decomposed = false;
    double position_error = std::numeric_limits<double>::infinity();  // m, at the goal
    double heading_error = std::numeric_limits<double>::infinity();   // rad, at the goal
    double time_error = std::numeric_limits<double>::infinity();      // s
    // largest error at the two switches
    double switch_position_error = std::numeric_limits<double>::infinity();  // m
    double switch_heading_error = std::numeric_limits<double>::infinity();   // rad
};

// Flies a returned path again, and compares it with the solver at both switches and at the goal.
// The last point of a path is always the goal itself, so checking only that would prove nothing.
// A segment of zero length has no point, and a turn can include a full loop, so this tries every
// way that fits and keeps the closest.
ReplayResult replay(trochoids::Trochoid trochoid)
{
    ReplayResult result;
    const trochoids::Path path = trochoid.getTrochoid(kEndpointsOnly);
    const int boundaries = static_cast<int>(path.size()) - 1;
    if (boundaries < 1 || boundaries > 3 || !std::isfinite(trochoid.best_time)) return result;

    const trochoids::Trochoid::Problem &p = trochoid.problem;
    const double omega = p.v*p.max_kappa;
    const double t_2pi = 2*M_PI/omega;
    auto sign = [](double d) { return d > 0.0 ? 1 : (d < 0.0 ? -1 : 0); };
    const int turn[3] = {sign(std::get<0>(trochoid.best_case)),
                         sign(std::get<1>(trochoid.best_case)),
                         sign(std::get<2>(trochoid.best_case))};
    const State start = {p.X0[0], p.X0[1], p.X0[2]};
    const State goal = {p.Xf[0], p.Xf[1], p.Xf[2]};
    double best_score = std::numeric_limits<double>::infinity();

    for (int slots = 0; slots < 8; ++slots)
    {
        if (__builtin_popcount(slots) != boundaries) continue;
        State boundary[4];
        boundary[3] = goal;
        int next = boundaries - 1;
        for (int j = 2; j >= 0; --j)
        {
            if (slots & (1 << j))
            {
                const auto &q = path[next--];
                boundary[j] = {std::get<0>(q), std::get<1>(q), std::get<2>(q)};
            }
            else
            {
                boundary[j] = boundary[j + 1];  // this segment has zero length
            }
        }
        boundary[0] = start;  // known exactly

        double duration[3];
        double total = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            const State &a = boundary[k];
            const State &b = boundary[k + 1];
            if (turn[k] != 0)
            {
                duration[k] = turn_duration(turn[k], a.psi, b.psi, omega);
            }
            else
            {
                const double gx = p.v*std::cos(a.psi) + p.wind[0];
                const double gy = p.v*std::sin(a.psi) + p.wind[1];
                duration[k] = std::hypot(b.x - a.x, b.y - a.y)/std::hypot(gx, gy);
            }
            total += duration[k];
        }

        const long loops = std::lround((trochoid.best_time - total)/t_2pi);
        std::vector<std::array<long, 3>> placements;
        if (loops > 0 && loops <= 3)
        {
            for (long a = 0; a <= loops; ++a)
            {
                for (long b = 0; a + b <= loops; ++b)
                {
                    const std::array<long, 3> place = {a, b, loops - a - b};
                    bool on_turns = true;
                    for (int k = 0; k < 3; ++k) on_turns = on_turns && (place[k] == 0 || turn[k] != 0);
                    if (on_turns) placements.push_back(place);
                }
            }
        }
        if (placements.empty()) placements.push_back({0, 0, 0});

        for (const std::array<long, 3> &place : placements)
        {
            State s = start;
            double flown = 0.0, switch_position = 0.0, switch_heading = 0.0;
            for (int k = 0; k < 3; ++k)
            {
                const double dt = duration[k] + place[k]*t_2pi;
                s = fly(s, p.v, omega, p.wind, {{turn[k], dt}});
                flown += dt;
                if (k < 2)
                {
                    const State &b = boundary[k + 1];
                    switch_position = std::max(switch_position, std::hypot(s.x - b.x, s.y - b.y));
                    switch_heading = std::max(switch_heading,
                                              std::fabs(std::remainder(s.psi - b.psi, 2*M_PI)));
                }
            }
            const double position_error = std::hypot(s.x - goal.x, s.y - goal.y);
            const double score = std::max(position_error, switch_position);
            if (!result.decomposed || score < best_score)
            {
                best_score = score;
                result.decomposed = true;
                result.position_error = position_error;
                result.heading_error = std::fabs(std::remainder(s.psi - goal.psi, 2*M_PI));
                result.time_error = std::fabs(flown - trochoid.best_time);
                result.switch_position_error = switch_position;
                result.switch_heading_error = switch_heading;
            }
        }
    }
    return result;
}

// Limits: 1e-6 of the path's length, 1e-6 rad in heading, and 1e-6 of its time
bool replay_passes(const ReplayResult &r, double v, double best_time)
{
    const double length = 1e-6*std::max(1.0, v*best_time);
    return r.decomposed && r.position_error <= length && r.switch_position_error <= length &&
           r.heading_error <= 1e-6 && r.switch_heading_error <= 1e-6 &&
           r.time_error <= 1e-6*std::max(1.0, best_time);
}

// ---- Section ablation: Table I and the numbers in the abstract ----

// Solves each problem in every configuration, and checks that the arrival time never changes.
// Half of the problems are from the full square (standard), half from the smaller (short-range).
// With --repeats 0 nothing is timed.

struct Record
{
    size_t index = 0;  // number of the problem
    int corpus = 0;    // 0 standard, 1 short range
    double d_over_r = 0.0;
    double wind_ratio = 0.0;
    double best_time[kArmCount];
    int root_solves[kArmCount];
    int types[kArmCount];
    bool applied[kArmCount];
    bool bbb_won[kArmCount];
    bool replay_ok[kArmCount];
    double micros[kArmCount];
    double waypoints_extra = kNaN;  // time added by the default waypoints, for both refinements
};

const int kRegimeCount = 7;
const int kBandCount = 5;
const int kAtLeast8 = 6;
const char *const kRegimeLabels[kRegimeCount] = {"[0, 2)",   "[2, 4)",   "[4, 8)",  "[8, 16)",
                                                 "[16, inf)", "d/R >= 4", "d/R >= 8"};

bool in_regime(int regime, double d_over_r)
{
    static const double edges[] = {0.0, 2.0, 4.0, 8.0, 16.0,
                                   std::numeric_limits<double>::infinity()};
    if (regime < kBandCount) return d_over_r >= edges[regime] && d_over_r < edges[regime + 1];
    return d_over_r >= (regime == 5 ? 4.0 : 8.0);
}

int band_of(double d_over_r)
{
    for (int b = 0; b < kBandCount - 1; ++b)
        if (in_regime(b, d_over_r)) return b;
    return kBandCount - 1;
}

long regime_count(const std::vector<Record> &records, int regime)
{
    long n = 0;
    for (const Record &r : records) n += in_regime(regime, r.d_over_r) ? 1 : 0;
    return n;
}

template <typename Metric>
double regime_mean(const std::vector<Record> &records, int regime, int arm, Metric metric)
{
    double total = 0.0;
    long n = 0;
    for (const Record &r : records)
    {
        if (!in_regime(regime, r.d_over_r)) continue;
        const double x = metric(r, arm);
        if (!std::isfinite(x)) continue;
        total += x;
        n++;
    }
    return n > 0 ? total/n : kNaN;
}

template <typename Metric>
void print_regime_table(const char *title, const std::vector<Record> &records, Metric metric,
                        const char *format)
{
    std::printf("-- %s --\n", title);
    std::printf("  %-10s %6s", "d/R", "n");
    for (int a = 0; a < kSelectionArms; ++a) std::printf(" %18s", kArms[a].label);
    std::printf(" %12s %12s\n", "both vs exh", "both vs cls");
    for (int g = 0; g < kRegimeCount; ++g)
    {
        const long n = regime_count(records, g);
        if (n == 0) continue;
        std::printf("  %-10s %6ld", kRegimeLabels[g], n);
        double mean[kSelectionArms];
        for (int a = 0; a < kSelectionArms; ++a)
        {
            mean[a] = regime_mean(records, g, a, metric);
            std::printf(format, mean[a]);
        }
        std::printf(" %11.1f%% %11.1f%%\n", percent_change(mean[kBoth], mean[kExhaustive]),
                    percent_change(mean[kBoth], mean[kClassification]));
    }
    std::printf("\n");
}

void section_ablation(const Options &options)
{
    std::vector<trochoids::Trochoid::Problem> problems =
        trochoid_bench::make_benchmark_problems(options.n, options.seed);
    const size_t standard_count = problems.size();
    const std::vector<trochoids::Trochoid::Problem> close =
        trochoid_bench::make_benchmark_problems(options.n, options.seed, kShortRangeBox);
    problems.insert(problems.end(), close.begin(), close.end());
    const bool timed = options.repeats > 0;

    std::printf("=== ablation: Table I's five configurations, and the last without BBB =====\n");
    std::printf("n=%d per corpus, %zu pooled  repeats=%d (min)  seed=%u\n", options.n,
                problems.size(), options.repeats, options.seed);
    std::printf("pooled from the standard (+/-%.0f m) and short-range (+/-%.0f m) corpora; "
                "reported by d/R band\n",
                trochoid_bench::corpus_bounds().box, kShortRangeBox);
    std::printf("timed with few waypoints (waypoint_distance = %.0f)\n\n", kSolveOnly);

    std::vector<Record> records;
    records.reserve(problems.size());
    long excluded = 0;
    long replay_failed[kArmCount] = {};
    long count_mismatch[kArmCount] = {};
    double worst_position = 0.0, worst_heading = 0.0, worst_time = 0.0;
    double worst_switch_position = 0.0, worst_switch_heading = 0.0;

    for (size_t i = 0; i < problems.size(); ++i)
    {
        const trochoids::Trochoid::Problem &problem = problems[i];
        Record r;
        r.index = i;
        r.corpus = i < standard_count ? 0 : 1;
        r.d_over_r = trochoid_bench::distance_in_radii(problem);
        r.wind_ratio = std::hypot(problem.wind[0], problem.wind[1])/problem.v;

        std::vector<trochoids::Trochoid> solved(kArmCount);
        bool all_solved = true;
        for (int a = 0; a < kArmCount; ++a)
        {
            r.best_time[a] = kNaN;
            r.root_solves[a] = 0;
            r.types[a] = 0;
            r.applied[a] = false;
            r.bbb_won[a] = false;
            r.replay_ok[a] = false;
            r.micros[a] = kNaN;

            trochoids::Trochoid &t = solved[a];
            t.problem = problem;
            configure(t, kArms[a]);
            if (t.getTrochoid(kSolveOnly).empty() || !std::isfinite(t.best_time))
            {
                if (a < kSelectionArms) all_solved = false;
                continue;
            }
            const TypeCount count = count_numerical_types(t);
            r.best_time[a] = t.best_time;
            r.root_solves[a] = t.root_solves;
            r.types[a] = count.numerical;
            r.applied[a] = t.last_classification.applied;
            r.bbb_won[a] = std::get<1>(t.best_case) != 0.0;
            if (count.expected_roots != t.root_solves) count_mismatch[a]++;
        }
        if (!all_solved)
        {
            excluded++;
            continue;
        }

        // Time all configurations on one problem before the next, so that conditions are the same.
        if (timed)
        {
            for (int a = 0; a < kArmCount; ++a)
            {
                if (std::isfinite(r.best_time[a]))
                    r.micros[a] = time_solve(solved[a], options.repeats, kSolveOnly);
            }
            r.waypoints_extra = time_solve(solved[kBoth], options.repeats, kDefaultWaypoints) -
                                r.micros[kBoth];
        }

        for (int a = 0; a < kArmCount; ++a)
        {
            if (!std::isfinite(r.best_time[a])) continue;
            const ReplayResult replayed = replay(solved[a]);
            r.replay_ok[a] = replay_passes(replayed, problem.v, r.best_time[a]);
            if (!r.replay_ok[a]) replay_failed[a]++;
            if (replayed.decomposed)
            {
                worst_position = std::max(worst_position, replayed.position_error);
                worst_heading = std::max(worst_heading, replayed.heading_error);
                worst_time = std::max(worst_time, replayed.time_error);
                worst_switch_position = std::max(worst_switch_position, replayed.switch_position_error);
                worst_switch_heading = std::max(worst_switch_heading, replayed.switch_heading_error);
            }
        }
        records.push_back(r);
    }

    auto types = [](const Record &r, int a) {
        return std::isfinite(r.best_time[a]) ? static_cast<double>(r.types[a]) : kNaN;
    };
    auto roots = [](const Record &r, int a) {
        return std::isfinite(r.best_time[a]) ? static_cast<double>(r.root_solves[a]) : kNaN;
    };
    auto micros = [](const Record &r, int a) { return r.micros[a]; };
    auto applied = [](const Record &r, int a) { return r.applied[a] ? 1.0 : 0.0; };

    print_regime_table("types that need root finding, mean (RSL, LSR, RLR, and LRL)",
                       records, types, " %18.3f");
    print_regime_table("root solves, mean (machine independent)", records, roots, " %18.3f");
    if (timed)
        print_regime_table("solve time, us (mean of each problem's minimum over repeats)",
                           records, micros, " %18.2f");
    else
        std::printf("-- solve time: not measured, --repeats 0 --\n\n");

    std::printf("-- classification applied, %% of problems (the rest solve all six types) --\n");
    std::printf("  %-10s %6s", "d/R", "n");
    for (int a = kClassification; a < kSelectionArms; ++a) std::printf(" %18s", kArms[a].label);
    std::printf("\n");
    for (int g = 0; g < kRegimeCount; ++g)
    {
        const long n = regime_count(records, g);
        if (n == 0) continue;
        std::printf("  %-10s %6ld", kRegimeLabels[g], n);
        for (int a = kClassification; a < kSelectionArms; ++a)
            std::printf(" %17.1f%%", 100.0*regime_mean(records, g, a, applied));
        std::printf("\n");
    }
    std::printf("\n");

    const double wind_edges[] = {0.05, 0.35, 0.65, 0.95};
    std::printf("-- by wind ratio |w|/V, d/R >= 8 --\n");
    std::printf("  %-12s %6s %9s %9s %10s", "|w|/V", "n", "types exh", "types cls", "types both");
    if (timed)
        std::printf(" %9s %9s %9s %12s %12s", "us exh", "us cls", "us both", "both vs exh",
                    "both vs cls");
    std::printf("\n");
    for (int w = 0; w < 3; ++w)
    {
        std::vector<Record> subset;
        for (const Record &r : records)
        {
            const bool last = w == 2;
            if (r.d_over_r >= 8.0 && r.wind_ratio >= wind_edges[w] &&
                (r.wind_ratio < wind_edges[w + 1] || (last && r.wind_ratio <= wind_edges[w + 1])))
                subset.push_back(r);
        }
        char label[32];
        std::snprintf(label, sizeof label, "[%.2f, %.2f%s", wind_edges[w], wind_edges[w + 1],
                      w == 2 ? "]" : ")");
        std::printf("  %-12s %6zu %9.3f %9.3f %10.3f", label, subset.size(),
                    regime_mean(subset, kAtLeast8, kExhaustive, types),
                    regime_mean(subset, kAtLeast8, kClassification, types),
                    regime_mean(subset, kAtLeast8, kBoth, types));
        if (timed)
        {
            const double e = regime_mean(subset, kAtLeast8, kExhaustive, micros);
            const double c = regime_mean(subset, kAtLeast8, kClassification, micros);
            const double b = regime_mean(subset, kAtLeast8, kBoth, micros);
            std::printf(" %9.2f %9.2f %9.2f %11.1f%% %11.1f%%", e, c, b, percent_change(b, e),
                        percent_change(b, c));
        }
        std::printf("\n");
    }
    std::printf("\n");

    long changed[kSelectionArms] = {};
    double worst_relative[kSelectionArms] = {};
    for (const Record &r : records)
    {
        const double reference = r.best_time[kExhaustive];
        for (int a = 1; a < kSelectionArms; ++a)
        {
            const double relative = std::fabs(r.best_time[a] - reference)/reference;
            if (relative > 1e-9)
            {
                changed[a]++;
                worst_relative[a] = std::max(worst_relative[a], relative);
            }
        }
    }
    std::printf("-- correctness --\n");
    std::printf("  %-18s %15s %10s %14s %15s\n", "configuration", "answer changed", "worst", "replay failed",
                "count mismatch");
    for (int a = 0; a < kArmCount; ++a)
    {
        if (a == kExhaustive || a == kNoBBB)
            std::printf("  %-18s %15s %10s", kArms[a].label, "--", "--");
        else
            std::printf("  %-18s %15ld %10.2e", kArms[a].label, changed[a], worst_relative[a]);
        std::printf(" %14ld %15ld\n", replay_failed[a], count_mismatch[a]);
    }
    std::printf("  answer changed: arrival time differs from exhaustive search by more than 1e-9 of it\n");
    std::printf("  replay: the path is flown again without the solver, and must pass both switches and "
                "the goal within 1e-6 of its length, 1e-6 rad, and 1e-6 of its time\n");
    std::printf("  replay, worst of all: position %.2e m, heading %.2e rad, time %.2e s\n",
                worst_position, worst_heading, worst_time);
    std::printf("  replay at the switches, worst of all: position %.2e m, heading %.2e rad\n",
                worst_switch_position, worst_switch_heading);
    std::printf("  count mismatch: the solver's root solves are not what its types need\n");
    std::printf("  left out, because some configuration found no path: %ld of %zu problems\n\n", excluded,
                problems.size());

    std::printf("-- both refinements, with and without BBB --\n");
    for (int c = 0; c < 2; ++c)
    {
        long n = 0, won = 0, unsolved_without = 0, timed_n = 0, both = 0;
        double d_total = 0.0, with_us = 0.0, without_us = 0.0;
        double with_roots = 0.0, without_roots = 0.0, with_types = 0.0, without_types = 0.0;
        std::vector<double> extra_seconds, extra_relative;
        for (const Record &r : records)
        {
            if (r.corpus != c) continue;
            n++;
            d_total += r.d_over_r;
            won += r.bbb_won[kBoth] ? 1 : 0;
            if (!std::isfinite(r.best_time[kNoBBB]))
            {
                unsolved_without++;
                continue;
            }
            both++;
            with_roots += r.root_solves[kBoth];
            without_roots += r.root_solves[kNoBBB];
            with_types += r.types[kBoth];
            without_types += r.types[kNoBBB];
            if (std::isfinite(r.micros[kBoth]) && std::isfinite(r.micros[kNoBBB]))
            {
                with_us += r.micros[kBoth];
                without_us += r.micros[kNoBBB];
                timed_n++;
            }
            const double extra = r.best_time[kNoBBB] - r.best_time[kBoth];
            if (extra > 1e-9*r.best_time[kBoth])
            {
                extra_seconds.push_back(extra);
                extra_relative.push_back(extra/r.best_time[kBoth]);
            }
        }
        if (n == 0) continue;
        std::printf("  %s corpus: n=%ld, mean d/R %.1f\n", c == 0 ? "standard" : "short-range", n,
                    d_total/n);
        std::printf("    BBB optimal                      %7.1f%%\n", 100.0*won/n);
        std::printf("    cost of searching BBB            types %+.1f%%  root solves %+.1f%%",
                    percent_change(with_types, without_types),
                    percent_change(with_roots, without_roots));
        if (timed_n > 0) std::printf("  time %+.1f%%", percent_change(with_us, without_us));
        std::printf("\n");
        std::printf("    dropping BBB: longer arrival on  %ld of %ld; unsolved without it %ld\n",
                    static_cast<long>(extra_seconds.size()), both, unsolved_without);
        if (!extra_seconds.empty())
        {
            std::sort(extra_seconds.begin(), extra_seconds.end());
            std::sort(extra_relative.begin(), extra_relative.end());
            long rank_s = 0, rank_r = 0;
            const double p95_s = nearest_rank(extra_seconds, 0.95, &rank_s);
            const double p95_r = nearest_rank(extra_relative, 0.95, &rank_r);
            std::printf("    extra time when longer           median %.2f s  p95 %.2f s (rank %ld)"
                        "  max %.2f s\n",
                        nearest_rank(extra_seconds, 0.50, nullptr), p95_s, rank_s,
                        extra_seconds.back());
            std::printf("    extra time when longer, relative median %.1f%%  p95 %.1f%% (rank %ld)"
                        "  max %.1f%%\n",
                        100.0*nearest_rank(extra_relative, 0.50, nullptr), 100.0*p95_r, rank_r,
                        100.0*extra_relative.back());
        }
    }
    std::printf("\n");

    {
        long changed_8 = 0, replay_failed_8 = 0;
        double worst_8 = 0.0;
        for (const Record &r : records)
        {
            if (r.d_over_r < 8.0) continue;
            const double relative =
                std::fabs(r.best_time[kBoth] - r.best_time[kExhaustive])/r.best_time[kExhaustive];
            if (relative > 1e-9) changed_8++;
            worst_8 = std::max(worst_8, relative);
            if (!r.replay_ok[kBoth]) replay_failed_8++;
        }
        std::printf("-- d/R >= 8, the numbers in the abstract (n=%ld) --\n",
                    regime_count(records, kAtLeast8));
        for (int reference : {kExhaustive, kClassification})
        {
            std::printf("  both vs %-18s types %6.1f%%  root solves %6.1f%%",
                        kArms[reference].label,
                        percent_change(regime_mean(records, kAtLeast8, kBoth, types),
                                       regime_mean(records, kAtLeast8, reference, types)),
                        percent_change(regime_mean(records, kAtLeast8, kBoth, roots),
                                       regime_mean(records, kAtLeast8, reference, roots)));
            if (timed)
                std::printf("  time %6.1f%%",
                            percent_change(regime_mean(records, kAtLeast8, kBoth, micros),
                                           regime_mean(records, kAtLeast8, reference, micros)));
            std::printf("\n");
        }
        std::printf("  answers changed %ld (worst %.2e), replays failed %ld\n\n",
                    changed_8, worst_8, replay_failed_8);
    }

    if (timed)
    {
        double extra = 0.0;
        long n = 0;
        for (const Record &r : records)
        {
            if (!std::isfinite(r.waypoints_extra)) continue;
            extra += r.waypoints_extra;
            n++;
        }
        std::printf("-- building the path with the default waypoints (waypoint_distance = %.0f) adds "
                    "%.2f us a solve, in every configuration --\n\n",
                    kDefaultWaypoints, n > 0 ? extra/n : kNaN);
    }

    if (!options.csv.empty())
    {
        FILE *out = std::fopen(options.csv.c_str(), "w");
        if (out == nullptr)
        {
            std::printf("could not write %s\n\n", options.csv.c_str());
            return;
        }
        std::fprintf(out, "problem,corpus,d_over_R,wind_ratio,configuration,best_time,root_solves,types,"
                          "applied,bbb_won,replay_ok,micros\n");
        for (const Record &r : records)
        {
            for (int a = 0; a < kArmCount; ++a)
            {
                std::fprintf(out, "%zu,%s,%.6f,%.6f,%s,%.12g,%d,%d,%d,%d,%d,%.4f\n", r.index,
                             r.corpus == 0 ? "standard" : "short", r.d_over_r, r.wind_ratio,
                             kArms[a].key, r.best_time[a], r.root_solves[a], r.types[a],
                             r.applied[a] ? 1 : 0, r.bbb_won[a] ? 1 : 0, r.replay_ok[a] ? 1 : 0,
                             r.micros[a]);
            }
        }
        std::fclose(out);
        std::printf("per-problem rows written to %s\n\n", options.csv.c_str());
    }
}

// ---- Section newton: the solve times in the paper's Section V-C ----

// Solves short-range problems with the released solver, and again with its BBB step replaced by the
// original one in newton_grid_baseline.h, with ten guesses per variable.
// With --repeats 0 only the answers are compared.
void section_newton(const Options &options)
{
    const int kGuesses = 10;
    const std::vector<trochoids::Trochoid::Problem> problems =
        trochoid_bench::make_benchmark_problems(options.n, options.seed, kShortRangeBox);

    std::vector<double> released_us, newton_us;
    long three_turn = 0, missed = 0, earlier = 0;
    for (const trochoids::Trochoid::Problem &problem : problems)
    {
        trochoids::Trochoid released;
        released.problem = problem;
        configure(released, kArms[kExhaustive]);
        released.getTrochoid(kSolveOnly);
        if (std::get<1>(released.best_case) != 0.0) three_turn++;
        released_us.push_back(time_solve(released, options.repeats, kSolveOnly));

        trochoids::Trochoid others = released;  // the BSB types, solved as released
        others.include_BBB = false;
        double arrival = std::numeric_limits<double>::infinity();
        double fastest = std::numeric_limits<double>::infinity();
        for (int i = 0; i < std::max(1, options.repeats); ++i)
        {
            const auto t0 = std::chrono::high_resolution_clock::now();
            others.getTrochoid(kSolveOnly);
            arrival = std::min(arrival, others.best_time);
            for (double del1 : {1.0, -1.0})  // LRL, RLR
                arrival = std::min(arrival, NewtonGridBBB(problem, del1).solve(kGuesses));
            const auto t1 = std::chrono::high_resolution_clock::now();
            fastest = std::min(fastest, std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        newton_us.push_back(fastest);
        if (arrival > released.best_time*(1 + 1e-6)) missed++;
        if (arrival < released.best_time*(1 - 1e-6)) earlier++;
    }

    std::printf("=== newton: the released three-turn solver against the original one =======\n");
    std::printf("n=%d  repeats=%d (min)  seed=%u  short-range problems, exhaustive configuration\n\n",
                options.n, options.repeats, options.seed);
    if (options.repeats > 0)
    {
        const Stats released = summarize(released_us), newton = summarize(newton_us);
        std::printf("  %-34s %10s %10s\n", "three-turn step", "mean us", "median");
        std::printf("  %-34s %10.2f %10.2f\n", "released solver", released.mean, released.median);
        std::printf("  %-34s %10.2f %10.2f\n\n", "Newton, ten guesses per variable", newton.mean,
                    newton.median);
    }
    std::printf("  a three-turn path is best on %ld of %zu problems\n", three_turn,
                problems.size());
    std::printf("  best paths missed: by Newton %ld, by the released solver %ld\n\n", missed,
                earlier);
}

// ---- Section known: the paper's check on goals built from known paths (Section V-A) ----

// Each goal is where a random path ends, so the solver must not return a slower path than that one.
// Unlike the ablation, this also finds mistakes that every configuration makes.
// Segments of zero length are common on purpose, since that is where two types meet.

struct BuiltType
{
    const char *name;
    int turn[3];  // +1 left, -1 right, 0 the straight
};
const BuiltType kBuiltTypes[] = {
    {"LSL", {1, 0, 1}},  {"RSR", {-1, 0, -1}}, {"LSR", {1, 0, -1}},
    {"RSL", {-1, 0, 1}}, {"LRL", {1, -1, 1}},  {"RLR", {-1, 1, -1}},
};
const int kBuiltTypeCount = 6;

struct KnownTally
{
    long built = 0, tight = 0, unsolved = 0, replay_failed = 0;
    long slower[kSelectionArms] = {};
    double worst[kSelectionArms];
    KnownTally()
    {
        for (double &w : worst) w = -std::numeric_limits<double>::infinity();
    }
};

void section_known_answer(const Options &options)
{
    const trochoid_bench::CorpusBounds &bounds = trochoid_bench::corpus_bounds();
    const unsigned seed = options.seed + 1;  // not the same random numbers as the other sections
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const double kZeroTurn = 0.10;       // share of turns built with zero length
    const double kZeroStraight = 0.05;   // share of BSB straights built with zero length
    const double kStraightRadii = 40.0;  // longest straight, in turn radii through the air
    const double kTolerance = 1e-6;      // relative, as in the unit tests

    std::printf("=== known answer: goals built from paths of known duration ================\n");
    std::printf("n=%d  seed=%u  over the corpus bounds; the six types equally likely\n",
                options.known_n, seed);
    std::printf("turns U[0, t_2pi) with %.0f%% at zero length; BSB straights U[0, %.0f R/V) with "
                "%.0f%% at zero; BBB totals <= 2 t_2pi\n",
                100*kZeroTurn, kStraightRadii, 100*kZeroStraight);
    std::printf("a path of the built duration exists, so the solver may return a shorter one, "
                "never a longer one\n\n");

    std::vector<KnownTally> tally(kBuiltTypeCount + 1);  // the last one is the total
    // the first few failures, printed in full
    const size_t kShown = 8;
    std::vector<std::string> shown;
    auto describe = [](const trochoids::Trochoid::Problem &p, const BuiltType &type,
                       const double *dt, const trochoids::Trochoid &solver, const char *what) {
        char line[512];
        std::snprintf(line, sizeof line,
                      "  %s: built %s (%.17g, %.17g, %.17g) s = %.17g s; returned %s %.17g s\n"
                      "    X0 {%.17g, %.17g, %.17g}  Xf {%.17g, %.17g, %.17g}  wind {%.17g, %.17g}  "
                      "max_kappa %.17g  v %.17g\n",
                      what, type.name, dt[0], dt[1], dt[2], dt[0] + dt[1] + dt[2],
                      trochoids::Trochoid::case_name(solver.best_case).c_str(), solver.best_time,
                      p.X0[0], p.X0[1], p.X0[2], p.Xf[0], p.Xf[1], p.Xf[2], p.wind[0], p.wind[1],
                      p.max_kappa, p.v);
        return std::string(line);
    };
    long band_count[kBandCount] = {};
    double worst_position = 0.0, worst_heading = 0.0, worst_time = 0.0;
    double worst_switch_position = 0.0, worst_switch_heading = 0.0;
    // segments built with zero length: bit 0 is the first, 1 the middle, 2 the last
    long by_zero_built[8] = {}, by_zero_longer[8] = {};

    for (int i = 0; i < options.known_n; ++i)
    {
        trochoids::Trochoid::Problem p;
        p.v = bounds.speed;
        p.max_kappa = bounds.kappa_lo + (bounds.kappa_hi - bounds.kappa_lo)*unit(rng);
        const double omega = p.v*p.max_kappa;
        const double t_2pi = 2*M_PI/omega;
        const double wind_speed =
            (bounds.wind_ratio_lo + (bounds.wind_ratio_hi - bounds.wind_ratio_lo)*unit(rng))*p.v;
        const double wind_bearing = 2*M_PI*unit(rng);
        p.wind = {wind_speed*std::cos(wind_bearing), wind_speed*std::sin(wind_bearing)};
        p.X0 = {-bounds.box + 2*bounds.box*unit(rng), -bounds.box + 2*bounds.box*unit(rng),
                2*M_PI*unit(rng)};
        const int f =
            std::min(kBuiltTypeCount - 1, static_cast<int>(kBuiltTypeCount*unit(rng)));
        const BuiltType &type = kBuiltTypes[f];

        double dt[3];
        for (;;)
        {
            dt[0] = unit(rng) < kZeroTurn ? 0.0 : t_2pi*unit(rng);
            dt[2] = unit(rng) < kZeroTurn ? 0.0 : t_2pi*unit(rng);
            if (type.turn[1] == 0)
                dt[1] = unit(rng) < kZeroStraight ? 0.0 : (kStraightRadii/omega)*unit(rng);
            else
                dt[1] = t_2pi*unit(rng);
            const double total = dt[0] + dt[1] + dt[2];
            if (total > 1e-9 && (type.turn[1] == 0 || total <= 2*t_2pi)) break;
        }
        const double built_time = dt[0] + dt[1] + dt[2];
        const State end = fly({p.X0[0], p.X0[1], p.X0[2]}, p.v, omega, p.wind,
                              {{type.turn[0], dt[0]}, {type.turn[1], dt[1]},
                               {type.turn[2], dt[2]}});
        p.Xf = {end.x, end.y, trochoids::WrapTo2Pi(end.psi)};
        band_count[band_of(trochoid_bench::distance_in_radii(p))]++;

        KnownTally *tallies[2] = {&tally[f], &tally[kBuiltTypeCount]};
        for (KnownTally *t : tallies) t->built++;
        const int zeros = (dt[0] == 0.0 ? 1 : 0) | (dt[1] == 0.0 ? 2 : 0) | (dt[2] == 0.0 ? 4 : 0);
        by_zero_built[zeros]++;
        for (int a = 0; a < kSelectionArms; ++a)
        {
            trochoids::Trochoid solver;
            solver.problem = p;
            configure(solver, kArms[a]);
            if (solver.getTrochoid(kSolveOnly).empty() || !std::isfinite(solver.best_time))
            {
                for (KnownTally *t : tallies) t->unsolved++;
                continue;
            }
            const double excess = (solver.best_time - built_time)/built_time;
            if (a == kExhaustive && excess > kTolerance)
            {
                by_zero_longer[zeros]++;
                if (shown.size() < kShown)
                    shown.push_back(describe(p, type, dt, solver, "longer than built"));
            }
            for (KnownTally *t : tallies)
            {
                if (excess > kTolerance) t->slower[a]++;
                t->worst[a] = std::max(t->worst[a], excess);
                if (a == kBoth && std::fabs(excess) <= kTolerance) t->tight++;
            }
            if (a == kBoth)
            {
                const ReplayResult replayed = replay(solver);
                if (!replay_passes(replayed, p.v, solver.best_time))
                {
                    for (KnownTally *t : tallies) t->replay_failed++;
                    if (shown.size() < kShown)
                        shown.push_back(describe(p, type, dt, solver, "replay failed"));
                }
                if (replayed.decomposed)
                {
                    worst_position = std::max(worst_position, replayed.position_error);
                    worst_heading = std::max(worst_heading, replayed.heading_error);
                    worst_time = std::max(worst_time, replayed.time_error);
                    worst_switch_position =
                        std::max(worst_switch_position, replayed.switch_position_error);
                    worst_switch_heading =
                        std::max(worst_switch_heading, replayed.switch_heading_error);
                }
            }
        }
    }

    std::printf("  %-6s %8s %8s", "built", "n", "tight");
    for (int a = 0; a < kSelectionArms; ++a) std::printf(" %18s", kArms[a].label);
    std::printf(" %9s %8s\n", "unsolved", "replay");
    for (int f = 0; f <= kBuiltTypeCount; ++f)
    {
        const KnownTally &t = tally[f];
        std::printf("  %-6s %8ld %7.1f%%", f < kBuiltTypeCount ? kBuiltTypes[f].name : "all",
                    t.built, t.built > 0 ? 100.0*t.tight/t.built : 0.0);
        for (int a = 0; a < kSelectionArms; ++a) std::printf(" %18ld", t.slower[a]);
        std::printf(" %9ld %8ld\n", t.unsolved, t.replay_failed);
    }
    const KnownTally &all = tally[kBuiltTypeCount];
    std::printf("\n  per configuration: goals where the returned path was longer than the built one by more "
                "than 1e-6 relative\n");
    std::printf("  tight: both refinements returned the built duration, so the built path was "
                "optimal or tied and the check had no slack there\n");
    std::printf("  replay: with both refinements, by the ablation's limits\n");
    std::printf("  worst (returned - built)/built:");
    for (int a = 0; a < kSelectionArms; ++a) std::printf("  %s %.1e", kArms[a].key, all.worst[a]);
    std::printf("\n  replay, worst: position %.2e m, heading %.2e rad, time %.2e s\n", worst_position,
                worst_heading, worst_time);
    std::printf("  replay at the switches, worst: position %.2e m, heading %.2e rad\n",
                worst_switch_position, worst_switch_heading);
    std::printf("  exhaustive search, longer than built / built, by which segments have zero length:\n   ");
    const char *const zero_labels[8] = {"none", "first", "middle", "first+middle",
                                        "last", "first+last", "middle+last", "all"};
    for (int z = 0; z < 8; ++z)
        if (by_zero_built[z] > 0)
            std::printf("  %s %ld/%ld", zero_labels[z], by_zero_longer[z], by_zero_built[z]);
    std::printf("\n");
    std::printf("  goals by d/R:");
    for (int b = 0; b < kBandCount; ++b) std::printf("  %s %ld", kRegimeLabels[b], band_count[b]);
    std::printf("\n\n");
    if (!shown.empty())
    {
        std::printf("  first failures (exhaustive search for longer than built, both refinements for replay):\n");
        for (const std::string &s : shown) std::printf("%s", s.c_str());
        std::printf("\n");
    }
}

void usage(const char *program)
{
    std::printf("usage: %s [--section ablation|known|newton|all]\n"
                "          [--n N] [--repeats R] [--seed S] [--csv FILE] [--known-n N]\n",
                program);
}

}  // namespace

int main(int argc, char **argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool has_value = i + 1 < argc;
        if (arg == "--n" && has_value) options.n = std::atoi(argv[++i]);
        else if (arg == "--known-n" && has_value) options.known_n = std::atoi(argv[++i]);
        else if (arg == "--csv" && has_value) options.csv = argv[++i];
        else if (arg == "--repeats" && has_value) options.repeats = std::atoi(argv[++i]);
        else if (arg == "--seed" && has_value)
            options.seed = static_cast<unsigned>(std::strtoul(argv[++i], nullptr, 10));
        else if (arg == "--section" && has_value) options.section = argv[++i];
        else
        {
            usage(argv[0]);
            return 1;
        }
    }

    const char *const sections[] = {"all", "ablation", "known", "newton"};
    if (std::find(std::begin(sections), std::end(sections), options.section) ==
        std::end(sections))
    {
        usage(argv[0]);
        return 1;
    }

    const trochoid_bench::CorpusBounds &bounds = trochoid_bench::corpus_bounds();
    std::printf("trochoids, the paper's benchmarks\n");
    std::printf("compiler %s\n", __VERSION__);
    std::printf("problems: v=%.0f m/s  wind [%.2f, %.2f] x v  max_kappa [%.4f, %.4f]  box +/-%.0f m\n",
                bounds.speed, bounds.wind_ratio_lo, bounds.wind_ratio_hi, bounds.kappa_lo,
                bounds.kappa_hi, bounds.box);
    std::printf("times depend on the machine, the counts of types and root solves do not\n\n");

    if (options.wants("ablation"))    section_ablation(options);
    if (options.wants("known"))       section_known_answer(options);
    if (options.wants("newton"))      section_newton(options);
    return 0;
}
