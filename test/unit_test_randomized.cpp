/*********************************************************************
    The Clear BSD License

    Copyright (c) 2026, Brigham Young University
    All rights reserved.
*********************************************************************/

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <tuple>
#include <vector>

#include "test_utils.h"
#include "trochoids/trochoid_utils.h"
#include "trochoids/trochoids.h"

namespace
{
constexpr int kPathComparisonCases = 500;
constexpr int kDubinsMatrixCases = 100000;
constexpr int kBbbGroundTruthCases = 300;
constexpr int kThreeDimensionalCases = 120;

double wrap_pi(double angle)
{
    while (angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }
    return angle;
}

double path_time_estimate(const std::vector<trochoids::XYZPsiState> &path,
                          const double wind[3],
                          double v)
{
    double total = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i)
    {
        const auto &a = path[i];
        const auto &b = path[i + 1];
        const double distance = std::hypot(b.x - a.x, b.y - a.y);
        if (distance < 1e-9)
        {
            continue;
        }
        const double heading = wrap_pi(0.5 * (a.psi + b.psi));
        const double ground_speed = std::max(
            std::hypot(v * std::cos(heading) + wind[0],
                       v * std::sin(heading) + wind[1]),
            1e-9);
        total += distance / ground_speed;
    }
    return total;
}

double max_segment_length_3d(
    const std::vector<trochoids::XYZPsiState> &path)
{
    double max_length = 0.0;
    for (size_t i = 0; i + 1 < path.size(); ++i)
    {
        const auto &a = path[i];
        const auto &b = path[i + 1];
        max_length = std::max(
            max_length,
            std::sqrt((b.x - a.x) * (b.x - a.x) +
                      (b.y - a.y) * (b.y - a.y) +
                      (b.z - a.z) * (b.z - a.z)));
    }
    return max_length;
}
}  // namespace

TEST(RandomizedDiscovery, compare_path_methods_without_wind)
{
    std::mt19937 generator(42);
    std::uniform_real_distribution<> position(-1000.0, 1000.0);
    std::uniform_real_distribution<> curvature(0.001, 0.1);
    std::uniform_real_distribution<> heading(0.0, 2.0 * M_PI);
    double wind[3] = {0.0, 0.0, 0.0};

    for (int i = 0; i < kPathComparisonCases; ++i)
    {
        const double max_kappa = curvature(generator);
        const Dubins::DubinsStateSpace::DubinsState start = {
            position(generator), position(generator), heading(generator)};
        const Dubins::DubinsStateSpace::DubinsState goal = {
            position(generator), position(generator), heading(generator)};

        Dubins::DubinsStateSpace dubins_solver(1.0 / max_kappa);
        const auto dubins = dubins_solver.dubins(start, goal);
        if (dubins.type_[1] ==
                Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_LEFT ||
            dubins.type_[1] ==
                Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_RIGHT)
        {
            continue;
        }

        const trochoids::XYZPsiState start_state = {
            start.x, start.y, 0.0, start.theta};
        const trochoids::XYZPsiState goal_state = {
            goal.x, goal.y, 0.0, goal.theta};
        std::vector<trochoids::XYZPsiState> path;
        ASSERT_TRUE(trochoids::get_trochoid_path(
            start_state, goal_state, path, wind, 28.0, max_kappa));
        EXPECT_TRUE(trochoids_test::ratio_within(
            trochoids::get_length(path), dubins.length() / max_kappa, 0.05))
            << "case " << i;
    }
}

TEST(RandomizedDiscovery, compare_dubins_matrix_implementation)
{
    std::mt19937 generator(42);
    std::uniform_real_distribution<> position(-1000.0, 1000.0);
    std::uniform_real_distribution<> curvature(0.005, 0.01);
    std::uniform_real_distribution<> heading(0.0, 2.0 * M_PI);

    for (int i = 0; i < kDubinsMatrixCases; ++i)
    {
        const double max_kappa = curvature(generator);
        const Dubins::DubinsStateSpace::DubinsState start = {
            position(generator), position(generator), heading(generator)};
        const Dubins::DubinsStateSpace::DubinsState goal = {
            position(generator), position(generator), heading(generator)};
        Dubins::DubinsStateSpace solver(1.0 / max_kappa);

        const auto matrix_path = solver.dubins_matrix(start, goal);
        const auto reference_path = solver.dubins(start, goal);
        EXPECT_NEAR(matrix_path.length(), reference_path.length(), 1e-5);
    }
}

// Each goal is where a BBB path ends, so the solver must not return a slower path than that one.
TEST(RandomizedDiscovery, bbb_solver_against_forward_integration)
{
    std::mt19937 generator(11);
    std::uniform_real_distribution<> position(-800.0, 800.0);
    std::uniform_real_distribution<> heading(0.0, 2.0 * M_PI);
    std::uniform_real_distribution<> wind_component(-25.0, 25.0);
    std::uniform_real_distribution<> curvature(0.004, 0.02);
    std::uniform_real_distribution<> unit(0.0, 1.0);

    int checked = 0;
    for (int i = 0; i < kBbbGroundTruthCases; ++i)
    {
        const double v = 50.0;
        const double max_kappa = curvature(generator);
        const double w = v * max_kappa;
        const double t_2pi = 2 * M_PI / w;
        const std::vector<double> wind = {
            wind_component(generator), wind_component(generator), 0.0};
        const std::vector<double> start = {
            position(generator), position(generator), heading(generator)};
        const double d1 = unit(generator) < 0.5 ? 1.0 : -1.0;

        // three turns, two full turns or less in all: the range the solver searches
        const double t1 = 0.05 + 0.6 * t_2pi * unit(generator);
        const double t2 = 0.05 + 0.6 * t_2pi * unit(generator);
        const double t3 = 0.05 + 0.6 * t_2pi * unit(generator);
        const double total = t1 + t2 + t3;
        if (total > 2 * t_2pi)
        {
            continue;
        }
        const auto goal =
            trochoids_test::integrate_arcs(start, wind, v, w, {{d1, t1}, {-d1, t2}, {d1, t3}});

        ++checked;
        SCOPED_TRACE("case " + std::to_string(i));
        trochoids::Trochoid trochoid;
        trochoid.problem.v = v;
        trochoid.problem.max_kappa = max_kappa;
        trochoid.problem.wind = wind;
        trochoid.problem.X0 = start;
        trochoid.problem.Xf = {std::get<0>(goal), std::get<1>(goal),
                               trochoids::WrapTo2Pi(std::get<2>(goal))};
        trochoid.include_BBB = true;
        trochoid.use_dubins_if_low_wind = false;
        trochoid.use_trochoid_classification = false;

        ASSERT_FALSE(trochoid.getTrochoid().empty());
        EXPECT_LE(trochoid.best_time, total * (1 + 1e-6))
            << "a path of duration " << total
            << " was constructed but the solver returned " << trochoid.best_time;
    }
    EXPECT_GT(checked, kBbbGroundTruthCases / 2);
}

TEST(RandomizedDiscovery, verify_3d_terminal_state_and_continuity)
{
    std::mt19937 generator(42);
    std::uniform_real_distribution<> position(-250.0, 250.0);
    std::uniform_real_distribution<> wind_component(-8.0, 8.0);
    std::uniform_real_distribution<> heading(-M_PI, M_PI);
    std::uniform_real_distribution<> speed(15.0, 35.0);
    std::uniform_real_distribution<> curvature(0.05, 0.2);
    std::uniform_real_distribution<> altitude_delta(-70.0, 70.0);

    int checked = 0;
    for (int i = 0; i < kThreeDimensionalCases; ++i)
    {
        double wind[3] = {
            wind_component(generator), wind_component(generator), 0.0};
        const double desired_speed = speed(generator);
        const double max_kappa = curvature(generator);
        const trochoids::XYZPsiState start = {
            position(generator), position(generator), 100.0,
            heading(generator)};
        const trochoids::XYZPsiState goal = {
            position(generator), position(generator),
            100.0 + altitude_delta(generator), heading(generator)};

        trochoids::VerticalConstraints constraints;
        constraints.max_climb_rate = 2.5;
        constraints.max_descent_rate = 2.5;
        constraints.allow_full_loop_extension = true;
        constraints.max_full_loops = 10;

        std::vector<trochoids::XYZPsiState> path;
        trochoids::VerticalPlanInfo info;
        const bool valid = trochoids::get_trochoid_path_3d(
            start, goal, path, wind, desired_speed, max_kappa,
            constraints, 1.0, &info);

        if (!valid)
        {
            EXPECT_FALSE(info.valid);
            continue;
        }
        ++checked;

        trochoids_test::expect_path_endpoints_match(
            path, start, goal, 1e-6, 1e-6);
        EXPECT_TRUE(std::isfinite(max_segment_length_3d(path)));
        EXPECT_LT(max_segment_length_3d(path), 2.0);
        EXPECT_GE(
            path_time_estimate(path, wind, desired_speed) + 1e-6,
            info.required_vertical_time_sec);
    }
    EXPECT_GT(checked, kThreeDimensionalCases / 2);
}
