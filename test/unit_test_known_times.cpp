/*********************************************************************
    The Clear BSD License

    Copyright (c) 2026, Brigham Young University
    All rights reserved.
*********************************************************************/

// Goals whose arrival time is known without asking the solver

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <tuple>
#include <vector>

#include "benchmark_corpus.h"
#include "test_utils.h"
#include "trochoids/trochoid_utils.h"
#include "trochoids/trochoids.h"

namespace
{
struct StoredGoal
{
    const char *name;
    std::vector<double> start, goal;  // x, y, heading
    std::vector<double> wind;
    double max_kappa, airspeed;
    bool include_BBB;  // false where a BBB path would be faster than the BSB path being tested
    double time;       // s
};

// Goals from past bugs and solver comparisons. Six other root finders gave the same times.
const StoredGoal kStoredGoals[] = {
    // Random goals, from about 2 to 90 turn radii away
    {"classification 1", {-319.815, -750.816, -2.36801}, {-143.296, 398.456, -0.445093},
     {8.83431, 19.2025}, 0.0562675, 50, true, 17.3189703236},
    {"classification 2", {663.51, -793.769, -2.15149}, {-780.297, -536.396, 1.78873},
     {6.27431, -13.9293}, 0.0626979, 50, true, 37.115634397},
    {"classification 3", {555.573, 655.098, -2.92817}, {-260.486, -382.695, -2.49624},
     {3.69043, 7.17727}, 0.0672958, 50, true, 31.4169463994},
    {"classification 4", {559.691, -923.666, 2.10367}, {222.806, 471.913, -2.88327},
     {20.424, -20.0901}, 0.0333166, 50, true, 61.9759153234},
    {"classification 5", {957.782, -202.044, 2.389}, {402.109, 650.92, -0.91143},
     {21.4002, -8.15052}, 0.0491396, 50, true, 36.3226489283},
    {"classification 6", {533.007, 269.39, 0.416201}, {-113.278, 160.766, 2.8187},
     {-9.49159, -21.9547}, 0.0662227, 50, true, 11.6733482365},
    {"classification 7", {980.632, -49.9126, 2.35961}, {240.781, -160.296, 2.83716},
     {30.4434, -27.7792}, 0.0935017, 50, true, 60.1614325061},
    {"classification 8", {506.645, 681.799, -2.91607}, {807.936, -680.674, -1.60349},
     {-23.2288, 4.51207}, 0.0232594, 50, true, 40.8074628279},
    {"classification 9", {-693.799, -685.417, 3.02215}, {936.204, 222.328, 2.21198},
     {26.531424, -31.086912}, 0.0329675, 50, true, 50.0274163415},
    {"classification 10", {434.384, 604.645, -2.43885}, {661.368, 590.385, 0.568076},
     {-15.1501, -33.6004}, 0.0620349, 50, true, 12.8446557209},
    {"classification 11", {-619.979, 454.972, 0.178383}, {176.546, 668.405, 2.58302},
     {-27.0432, 31.0691}, 0.0300606, 50, true, 63.2604759572},
    {"classification 12", {639.565, 192.115, 2.89124}, {-84.0098, 965.034, 2.38807},
     {-33.9482, 33.8088}, 0.00358801, 50, true, 10.9627567566},
    {"classification 13", {126.355, -218.411, 0.768467}, {462.019, 139.714, 1.04642},
     {32.4644, 32.8011}, 0.00822863, 50, true, 5.1086391877},
    {"classification 14", {-461.475, 33.0206, -2.15338}, {-737.541, -189.144, -2.88763},
     {-22.6279, -29.5127}, 0.00507459, 50, true, 4.23255386489},

    // No wind, but solved as trochoids
    {"still air 1", {-521.029, 364.036, 0}, {-407, -340, 0}, {0, 0}, 0.0033911, 50, true,
     51.3211266869},
    {"still air 2", {773.62942234084744, -699.73428747120681, 0},
     {90.80313332531523, 656.94323838141622, 0}, {0, 0}, 0.025151422343509689, 50, true,
     32.2873684268},
    {"still air 3", {0, 0, 0.7}, {80, -45, 2.3}, {0, 0}, 0.05, 20, true, 8.3718890685},

    // Goals where root finders have disagreed
    {"root finders 1", {933.617, -965.429, 0.810681}, {950.664, -971.378, 3.27622},
     {11.4881, 10.9678}, 0.0770868, 50, false, 2.19093690318},
    {"root finders 2", {-395.692, -707.249, 2.00815}, {804.381, 18.0105, 0.261994},
     {-1.13017, 24.8283}, 0.00215523, 50, true, 62.6637681471},
    {"root finders 3", {971.444, -980.626, 0.896657}, {291.643, 761.934, 0.481008},
     {-7.27171, -9.64916}, 0.00146197, 50, true, 55.2860174999},
    {"root finders 4", {-941.678, 707.667, 0.296634}, {-575.211, -226.426, 0.328045},
     {-19.4511, -10.5802}, 0.00302947, 50, true, 25.5718993317},
    {"root finders 5", {-844.459, -552.431, 1.41651}, {-553.007, 274.343, 3.1377},
     {10.4918, 31.7216}, 0.00352732, 50, true, 32.982936484},
    {"root finders 6", {-563.835, 873.437, 0.0634033}, {-561.61, 306.445, 3.99108},
     {18.505, 4.89311}, 0.00222055, 50, true, 50.0150198726},
    {"root finders 7", {-959.848, 527.061, 1.31217}, {-811.3, 670.211, 3.86527},
     {19.8186, 34.7972}, 0.0153616, 50, false, 9.49276846817},

    // One goal in three winds, at three turn radii.
    {"three winds 1", {0, 0, 0.7}, {80, -45, 2.3}, {2, 1}, 0.01, 20, false, 51.5113391622},
    {"three winds 2", {0, 0, 0.7}, {80, -45, 2.3}, {-3, 2.5}, 0.05, 20, true, 10.1186858287},
    {"three winds 3", {0, 0, 0.7}, {80, -45, 2.3}, {0.5, -4}, 0.2, 20, true, 4.71713644557},

    // The goal is much closer than the turn radius
    {"goal near the start 1", {-5.16336, -6.71881, 3.35799}, {0.276878, -3.97018, 6.16493},
     {-7.94541, -10.1513}, 0.0168464, 50, false, 9.74327607403},
    {"goal near the start 2", {1.00575, 4.6204, 0.473108}, {8.33836, 8.9622, 2.53484},
     {8.67433, 2.76588}, 0.00709565, 50, false, 16.6965056193},
    {"goal near the start 3", {-0.954153, 8.51437, 1.75389}, {-9.76824, -8.77098, 3.37108},
     {6.02455, -2.134241}, 0.0105766, 50, false, 13.5825428861},

    // Two roots lie so close together that a coarse scan steps over both
    {"close roots 1", {0, 0, 0}, {2.114, 8.557, 0}, {0.3, 0.026}, 0.4, 1, true, 20.3083632357},
    {"close roots 2", {0, 0, 0}, {2.315, -7.953, 0}, {0.3, 0.026}, 0.4, 1, true, 19.7331614973},

    // The best path is one straight, so its root is the first point of the search range
    {"straight run 1", {0, 0, 0}, {9.24, 0.84, 0}, {5, 5}, 0.5, 50, true, 0.168},
    {"straight run 2", {0, 0, 0}, {13.2, 1.2, 0}, {5, 5}, 0.5, 50, true, 0.24},
    // Headings that differ only by rounding, or by a full turn
    {"straight ahead, goal heading typed", {0, 0, M_PI/2}, {200, 1200, 1.5707963268}, {5, 10}, 0.02, 20, true, 40},
    {"straight ahead, goal heading 2 pi higher", {0, 0, 3*M_PI/4}, {-50, 300, 11*M_PI/4}, {10, -5}, 0.02, 20, true, 27.0081412022},
    {"start heading almost along the wind", {0, 0, -3.14159265359}, {-150, -50, -1.57079632679}, {5, 0}, 0.02, 20, true, 11.9026544227},
    // Two wide turns of a slow vehicle, with no straight between them
    {"slow and wide", {0, 0, -0.37097825978055171}, {159.85440024863655, 137.63247464622444, 0.35967238540197},
     {-2.2922865455223072, 4.2404593374335828}, 1/207.44218254813234, 5.3891817443727126, true, 107.874702478},
};

typedef std::vector<std::tuple<double, double, double>> Path;

// True if flying from waypoint to waypoint reaches each one, and the goal in the reported time.
// Waypoints have to be less than half a turn apart.
bool path_flies(const trochoids::Trochoid &t, const Path &path)
{
    const double v = t.problem.v, w = v * t.problem.max_kappa;
    std::vector<double> state = t.problem.X0;
    double flown = 0.0;
    for (const auto &waypoint : path)
    {
        const double x = std::get<0>(waypoint), y = std::get<1>(waypoint);
        const double turn = trochoids::WrapToPi(std::get<2>(waypoint) - state[2]);
        double direction = 0.0, dt = 0.0;
        if (std::abs(turn) > 1e-9)
        {
            direction = turn > 0.0 ? 1.0 : -1.0;
            dt = std::abs(turn) / w;
        }
        else
        {
            dt = std::hypot(x - state[0], y - state[1])
                 / std::hypot(v * cos(state[2]) + t.problem.wind[0],
                              v * sin(state[2]) + t.problem.wind[1]);
        }
        const auto end = trochoids_test::integrate_arcs(state, t.problem.wind, v, w,
                                                        {{direction, dt}});
        state = {std::get<0>(end), std::get<1>(end), std::get<2>(end)};
        flown += dt;
        if (std::hypot(state[0] - x, state[1] - y) > 1e-6 * std::max(1.0, v * t.best_time))
        {
            return false;
        }
    }
    return !path.empty() && std::abs(flown - t.best_time) <= 1e-6 * std::max(1.0, t.best_time);
}
}  // namespace

TEST(KnownTimes, stored_goals_keep_their_arrival_times)
{
    for (const StoredGoal &row : kStoredGoals)
    {
        for (const bool classified : {true, false})
        {
            trochoids::Trochoid t;
            t.problem = {row.start, row.goal, row.wind, row.max_kappa, row.airspeed};
            t.include_BBB = row.include_BBB;
            t.use_dubins_if_low_wind = false;
            t.use_trochoid_classification = classified;
            EXPECT_FALSE(t.getTrochoid().empty()) << row.name;
            EXPECT_NEAR(t.best_time, row.time, 1e-6 * row.time)
                << row.name << (classified ? ", classified" : ", every path type");
        }
    }
}

// The check in the paper's Section V-A. Each goal is where a random path ends, so the solver must
// not return a slower path than that one.
TEST(KnownTimes, never_slower_than_the_path_a_goal_was_built_from)
{
    // the paper's Table I: classification, tighter long-path test, switching functions
    const bool kConfigurations[5][3] = {{false, false, false}, {true, false, false},
                                        {true, true, false}, {true, false, true},
                                        {true, true, true}};
    const double kTypes[6][3] = {{1, 0, 1}, {-1, 0, -1}, {1, 0, -1},
                                 {-1, 0, 1}, {1, -1, 1}, {-1, 1, -1}};
    const int kGoals = 20000;
    const trochoid_bench::CorpusBounds &bounds = trochoid_bench::corpus_bounds();
    std::mt19937 rng(20260921);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int slower = 0, not_flown = 0, equal = 0;
    for (int i = 0; i < kGoals; ++i)
    {
        trochoids::Trochoid::Problem p;
        p.v = bounds.speed;
        p.max_kappa = bounds.kappa_lo + (bounds.kappa_hi - bounds.kappa_lo) * unit(rng);
        const double w = p.v * p.max_kappa, t_2pi = 2 * M_PI / w;
        const double wind_speed = p.v * (bounds.wind_ratio_lo
            + (bounds.wind_ratio_hi - bounds.wind_ratio_lo) * unit(rng));
        const double wind_bearing = 2 * M_PI * unit(rng);
        p.wind = {wind_speed * cos(wind_bearing), wind_speed * sin(wind_bearing)};
        p.X0 = {-bounds.box + 2 * bounds.box * unit(rng), -bounds.box + 2 * bounds.box * unit(rng),
                2 * M_PI * unit(rng)};

        // Segments of zero length are common on purpose, since they are the hard cases.
        // A BBB path stays within two full turns, the range the solver searches.
        const double *type = kTypes[std::min(5, static_cast<int>(6 * unit(rng)))];
        double t1, t2, t3, built;
        do
        {
            t1 = unit(rng) < 0.10 ? 0.0 : t_2pi * unit(rng);
            t3 = unit(rng) < 0.10 ? 0.0 : t_2pi * unit(rng);
            t2 = type[1] != 0 ? t_2pi * unit(rng)
                              : (unit(rng) < 0.05 ? 0.0 : 40.0 / w * unit(rng));
            built = t1 + t2 + t3;
        } while (built <= 1e-9 || (type[1] != 0 && built > 2 * t_2pi));
        const auto end = trochoids_test::integrate_arcs(
            p.X0, p.wind, p.v, w, {{type[0], t1}, {type[1], t2}, {type[2], t3}});
        p.Xf = {std::get<0>(end), std::get<1>(end), trochoids::WrapTo2Pi(std::get<2>(end))};

        for (int c = 0; c < 5; ++c)
        {
            trochoids::Trochoid t;
            t.problem = p;
            trochoid_bench::apply_arm(t, kConfigurations[c][0], kConfigurations[c][1],
                                      kConfigurations[c][2]);
            const Path path = t.getTrochoid(1.0 / p.max_kappa);  // a waypoint per radian of turn
            if (t.best_time > built * (1 + 1e-6) && slower++ < 3)
            {
                ADD_FAILURE() << "goal " << i << ", configuration " << c << ": " << t.best_time
                              << " s, but a " << built << " s path exists";
            }
            if (!path_flies(t, path) && not_flown++ < 3)
            {
                ADD_FAILURE() << "goal " << i << ", configuration " << c
                              << ": the returned path does not fly to the goal";
            }
            equal += c == 4 && std::abs(t.best_time - built) <= 1e-6 * built;
        }
    }
    EXPECT_EQ(slower, 0);
    EXPECT_EQ(not_flown, 0);
    // make sure that the built path is often the best one, so that the check has no slack
    EXPECT_GT(equal, kGoals / 5);
}

// Without wind the best path is the Dubins path. The shortcut to the Dubins solver is off here.
TEST(KnownTimes, still_air_matches_dubins)
{
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> position(-100.0, 100.0), curvature(0.005, 0.1),
        heading(0.0, 2 * M_PI);
    for (int i = 0; i < 20000; ++i)
    {
        trochoids::Trochoid t;
        t.problem.v = 28.0;
        t.problem.max_kappa = curvature(rng);
        t.problem.wind = {0.0, 0.0};
        t.problem.X0 = {position(rng), position(rng), heading(rng)};
        t.problem.Xf = {position(rng), position(rng), heading(rng)};
        t.use_dubins_if_low_wind = false;
        t.getTrochoid();

        const std::vector<double> &a = t.problem.X0, &b = t.problem.Xf;
        const double radius = 1.0 / t.problem.max_kappa;
        const Dubins::DubinsStateSpace dubins(radius);
        const double expected =
            dubins.dubins({a[0], a[1], a[2]}, {b[0], b[1], b[2]}).length() * radius / t.problem.v;
        ASSERT_NEAR(t.best_time, expected, 1e-9 * std::max(1.0, expected)) << "goal " << i;
    }
}
