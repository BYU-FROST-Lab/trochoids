/*********************************************************************
    The Clear BSD License

    Copyright (c) 2023, AirLab
    Copyright (c) 2026, Brigham Young University
    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted (subject to the limitations in the disclaimer
    below) provided that the following conditions are met:

        * Redistributions of source code must retain the above copyright notice,
        this list of conditions and the following disclaimer.

        * Redistributions in binary form must reproduce the above copyright
        notice, this list of conditions and the following disclaimer in the
        documentation and/or other materials provided with the distribution.

        * Neither the name of the copyright holder nor the names of its
        contributors may be used to endorse or promote products derived from this
        software without specific prior written permission.

    NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY
    THIS LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
    CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
    PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
    CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
    EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
    PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
    BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
    IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
    ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/* Authors: Sagar Sachdev, Brady Moon*/

#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include <iostream>

#include "trochoids/trochoid_utils.h"
#include "trochoids/trochoids.h"
#include "test_utils.h"

// Straight Line test
TEST(TestTrochoids, trochoid_analytical_straight)
{
    double wind[3] = {0, 0, 0};
    double desired_speed = 50;
    double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 110, 0};
    trochoids::XYZPsiState goal_state = {1000, 0, 110, 0};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 1000) < 11);
}

TEST(TestTrochoids, trochoid_analytical_straight_y)
{
    double wind[3] = {0, 0, 0};
    double desired_speed = 50;
    double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 110, 0};
    trochoids::XYZPsiState goal_state = {0, 1000, 110, 0};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);
    
    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 1085) < 11);
}

// // Large radius Test
TEST(TestTrochoids, trochoid_large_radius_analytical)
{
    double wind[3] = {0, 0, 0};
    double desired_speed = 50;
    double max_kappa = .001;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(abs(dist - 6352) < 11);
    EXPECT_TRUE(valid);
}
TEST(TestTrochoids, trochoid_test_max_kappa_limit_analytical)
{
    
    double wind[3] = {0, 0, 0};
    double desired_speed = 100;
    double max_kappa = .07;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(abs(dist - 118) < 11);
    EXPECT_TRUE(valid);
}

TEST(TestTrochoids, trochoid_large_radius_slow_analytical)
{
    double wind[3] = {0, 0, 0};
    double desired_speed = 1;
    double max_kappa = .001;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 6353) < 11);
}

TEST(TestTrochoids, trochoid_analytical_rsr)
{
    
    double wind[3] = {0, 0, 0};
    double desired_speed = 50;
    double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 0, 1.5707};
    trochoids::XYZPsiState goal_state = {1000, 1000, 0, 0};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 1425) < 11);
}

TEST(TestTrochoids, trochoid_test_ccc_analytical)
{
    
    double wind[3] = {0, 0, 0};
    double desired_speed = 28;
    double max_kappa = 0.00576283;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {-236.114, 541.739, 0, 1.29849};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
}

TEST(TestTrochoids, trochoid_analytical_rsl)
{
    
    double wind[3] = {0, 0, 0};
    double desired_speed = 50;
    double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 0, 1.5707};
    trochoids::XYZPsiState goal_state = {1000, 1000, 0, 1.5707};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 1425) < 11);
}

// /*---------------------------------- Adding tests for different wind speeds ------------------------------------------------------------------*/

// // Check if wind speeds are lower than the desired speed
TEST(TestTrochoids, trochoid_large_radius_analytical_wind)
{
    
    double wind[3] = {10, 20, 0};
    double desired_speed = 50;
    double max_kappa = .001;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(abs(dist - 7394) < 11);
    EXPECT_TRUE(valid);
}
TEST(TestTrochoids, trochoid_test_max_kappa_limit_analytical_wind)
{
    
    double wind[3] = {10, 20, 0};
    double desired_speed = 100;
    double max_kappa = .07;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 116) < 11);
}

TEST(TestTrochoids, trochoid_large_radius_slow_analytical_wind)
{
    
    double wind[3] = {0.5, 0.75, 0};
    double desired_speed = 1;
    double max_kappa = .001;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {50, 100, 0, 0.2};

    std::vector<trochoids::XYZPsiState> trochoid_path;

    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(abs(dist - 8473) < 11);
}

TEST(TestTrochoidsAltitude, analytical_straight_path_preserves_altitude_endpoints)
{
    double wind[3] = {0, 0, 0};
    const double desired_speed = 50;
    const double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {1000, 0, 50, 0};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    const bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);

    ASSERT_TRUE(valid);
    trochoids_test::expect_path_endpoints_match(trochoid_path, start_state, goal_state);
    trochoids_test::expect_monotonic_altitude(trochoid_path, true);

    const double expected_3d_length = std::hypot(1000.0, 50.0);
    const double path_length = trochoids::get_length(trochoid_path);
    const double api_length = trochoids::get_length(start_state, goal_state, wind, desired_speed, max_kappa);
    EXPECT_NEAR(path_length, expected_3d_length, 1.0);
    EXPECT_NEAR(api_length, path_length, 1.0);
}

TEST(TestTrochoidsAltitude, analytical_turning_path_descends_to_goal_altitude)
{
    double wind[3] = {0, 0, 0};
    const double desired_speed = 50;
    const double max_kappa = .015;

    trochoids::XYZPsiState start_state = {0, 0, 80, 1.5707};
    trochoids::XYZPsiState goal_state = {1000, 1000, 20, 0};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    const bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);

    ASSERT_TRUE(valid);
    trochoids_test::expect_path_endpoints_match(trochoid_path, start_state, goal_state, 1e-6, 1e-3);
    trochoids_test::expect_monotonic_altitude(trochoid_path, false);
    EXPECT_GT(trochoids::get_length(trochoid_path), 1425.0);
}

// Any wind too weak to count, -0.0 included, must give the same path as no wind.
TEST(TestTrochoids, still_air_path_does_not_depend_on_the_wind_vector)
{
    const trochoids::XYZPsiState start = {100, 50, 0, 0.4}, goal = {700, 350, 0, 1.9};
    const double calm[3] = {0, 0, 0};
    const double winds[][3] = {
        {-0.0, 0, 0}, {-0.0, -0.0, 0}, {0, 5e-8, 0}, {-5e-8, 0, 0}, {3e-8, -4e-8, 0}};
    std::vector<trochoids::XYZPsiState> expected;
    ASSERT_TRUE(trochoids::get_trochoid_path(start, goal, expected, calm, 20, 0.01, 5));
    for (const double *wind : winds)
    {
        std::vector<trochoids::XYZPsiState> path;
        ASSERT_TRUE(trochoids::get_trochoid_path(start, goal, path, wind, 20, 0.01, 5));
        ASSERT_EQ(path.size(), expected.size()) << "wind " << wind[0] << ", " << wind[1];
        for (size_t i = 0; i < expected.size(); ++i)
        {
            EXPECT_NEAR(path[i].x, expected[i].x, 1e-9);
            EXPECT_NEAR(path[i].y, expected[i].y, 1e-9);
            EXPECT_NEAR(path[i].psi, expected[i].psi, 1e-9);
        }
    }
}

TEST(TestTrochoidsValidation, rejects_zero_speed_for_2d_paths)
{
    double wind[3] = {0, 0, 0};
    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {100, 0, 20, 0};
    std::vector<trochoids::XYZPsiState> trochoid_path;

    EXPECT_FALSE(trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, 0.0, 0.015));
    EXPECT_TRUE(std::isinf(trochoids::get_length(start_state, goal_state, wind, 0.0, 0.015)));
}

TEST(TestTrochoidsValidation, rejects_non_positive_curvature_for_2d_paths)
{
    double wind[3] = {0, 0, 0};
    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {100, 0, 20, 0};
    std::vector<trochoids::XYZPsiState> trochoid_path;

    EXPECT_FALSE(trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, 50.0, 0.0));
    EXPECT_FALSE(trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, 50.0, -0.01));
    EXPECT_TRUE(std::isinf(trochoids::get_length(start_state, goal_state, wind, 50.0, 0.0)));
}

TEST(TestTrochoidsValidation, rejects_negative_waypoint_distance_for_2d_paths)
{
    double wind[3] = {0, 0, 0};
    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {100, 0, 20, 0};
    std::vector<trochoids::XYZPsiState> trochoid_path;

    EXPECT_FALSE(trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, 50.0, 0.015, -1.0));
}

// The method needs wind slower than the airspeed. In faster wind, the solver alone would still return
// paths, and most of them can't be flown.
TEST(TestTrochoidsValidation, rejects_wind_as_fast_as_the_aircraft)
{
    const trochoids::XYZPsiState start = {0, 0, 0, 0}, goal = {-500, 200, 0, 1};
    for (double wind_speed : {20.0, 20.001, 30.0})
    {
        const double wind[3] = {wind_speed * cos(0.7), wind_speed * sin(0.7), 0};
        std::vector<trochoids::XYZPsiState> path;
        EXPECT_FALSE(trochoids::get_trochoid_path(start, goal, path, wind, 20, 0.01)) << wind_speed;
        EXPECT_TRUE(path.empty());
        EXPECT_TRUE(std::isinf(trochoids::get_length(start, goal, wind, 20, 0.01)));
    }
    const double wind[3] = {19.9 * cos(0.7), 19.9 * sin(0.7), 0};
    std::vector<trochoids::XYZPsiState> path;
    EXPECT_TRUE(trochoids::get_trochoid_path(start, goal, path, wind, 20, 0.01));
}

TEST(TestTrochoidsValidation, a_rejected_problem_leaves_no_old_results)
{
    trochoids::Trochoid trochoid;
    trochoid.problem = {{0, 0, 0}, {500, 200, 1}, {5, 0}, 0.01, 20};
    ASSERT_FALSE(trochoid.getTrochoid().empty());
    ASSERT_TRUE(std::isfinite(trochoid.runner_up_time));

    trochoid.problem.wind = {25, 0};
    EXPECT_TRUE(trochoid.getTrochoid().empty());
    EXPECT_TRUE(std::isinf(trochoid.best_time));
    EXPECT_TRUE(std::isinf(trochoid.runner_up_time));
    EXPECT_EQ(trochoids::Trochoid::case_name(trochoid.best_case), "NONE");
    EXPECT_EQ(trochoids::Trochoid::case_name(trochoid.runner_up_case), "NONE");
    EXPECT_EQ(trochoid.root_solves, 0);
}

// Only x and y of the wind count, so a caller may pass two values.
TEST(TestTrochoidsValidation, third_wind_value_is_not_read)
{
    const trochoids::XYZPsiState start = {0, 0, 0, 0}, goal = {500, 200, 0, 1};
    const double wind[3] = {3, 4, std::numeric_limits<double>::quiet_NaN()};
    std::vector<trochoids::XYZPsiState> path;
    EXPECT_TRUE(trochoids::get_trochoid_path(start, goal, path, wind, 20, 0.01));
    EXPECT_TRUE(std::isfinite(trochoids::get_length(start, goal, wind, 20, 0.01)));
}

TEST(TestTrochoids, path_info_has_the_arrival_time_and_type)
{
    const trochoids::XYZPsiState start = {0, 0, 0, 0.3}, goal = {500, 200, 0, 1};
    for (double wind_x : {0.0, 5.0})
    {
        const double wind[2] = {wind_x, 0};
        trochoids::Trochoid trochoid;
        trochoid.problem = {{0, 0, 0.3}, {500, 200, 1}, {wind_x, 0}, 0.01, 20};
        trochoid.getTrochoid();

        std::vector<trochoids::XYZPsiState> path;
        trochoids::PathInfo info;
        ASSERT_TRUE(trochoids::get_trochoid_path(start, goal, path, wind, 20, 0.01, 0, &info));
        EXPECT_EQ(info.arrival_time, trochoid.best_time);
        EXPECT_EQ(info.type, trochoids::Trochoid::case_name(trochoid.best_case));

        EXPECT_FALSE(trochoids::get_trochoid_path(start, goal, path, wind, 0, 0.01, 0, &info));
        EXPECT_TRUE(std::isinf(info.arrival_time));
        EXPECT_EQ(info.type, "NONE");
    }
}

// The start may be a waypoint of the vector that the path is added to, which moves while it grows.
TEST(TestTrochoids, a_route_can_go_on_from_the_last_waypoint)
{
    const double wind[2] = {3, 4};
    std::vector<trochoids::XYZPsiState> path = {{0, 0, 100, 0}};
    for (int leg = 1; leg <= 20; ++leg)
    {
        const trochoids::XYZPsiState goal = {400.0 * leg, leg % 2 ? 300.0 : 0.0, 100, 0};
        ASSERT_TRUE(trochoids::get_trochoid_path(path.back(), goal, path, wind, 15, 0.02));
        ASSERT_TRUE(trochoids::get_trochoid_path_3d(path.back(), goal, path, wind, 15, 0.02, {}));
    }
    int off = 0;
    for (const trochoids::XYZPsiState &state : path)
    {
        off += std::abs(state.z - 100) > 1e-9;
    }
    EXPECT_EQ(off, 0) << "of " << path.size() << " waypoints left the altitude of the route";
}

// Without wind, a turn of zero length must not round to a full turn.
TEST(TestTrochoids, planning_to_a_waypoint_of_a_path_is_not_slower_than_the_path)
{
    const double wind[2] = {0, 0}, v = 20, max_kappa = 0.02;
    std::vector<trochoids::XYZPsiState> path;
    ASSERT_TRUE(trochoids::get_trochoid_path({0, 0, 0, 0}, {-500, 300, 0, 1}, path, wind, v, max_kappa));
    double flown = 0;
    for (size_t i = 1; i < path.size(); ++i)
    {
        const double turned = std::abs(trochoids::WrapToPi(path[i].psi - path[i - 1].psi));
        flown += turned > 1e-6 ? turned / (v * max_kappa)
                               : std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y) / v;
        std::vector<trochoids::XYZPsiState> to_waypoint;
        trochoids::PathInfo info;
        ASSERT_TRUE(trochoids::get_trochoid_path(path[0], path[i], to_waypoint, wind, v, max_kappa, 0, &info));
        EXPECT_LT(info.arrival_time, flown + 1e-3) << "waypoint " << i;
    }
}

// Shortly before the goal, the best path often has a straight of zero length.
TEST(TestTrochoids, a_straight_without_length_gets_one_waypoint)
{
    for (double wind_x : {0.0, 5.0})
    {
        const double wind[2] = {wind_x, 0};
        std::vector<trochoids::XYZPsiState> path, end;
        ASSERT_TRUE(trochoids::get_trochoid_path({0, 0, 0, 0}, {-500, 300, 0, 1}, path, wind, 20, 0.02));
        ASSERT_TRUE(trochoids::get_trochoid_path(path[path.size() - 6], path.back(), end, wind, 20, 0.02));
        EXPECT_LT(end.size(), 12) << "wind " << wind_x;
    }
}

typedef std::vector<std::tuple<double, double, double>> Path;

// Both headings point away from the direct route. Other solvers gave the same time.
TEST(TestTrochoids, start_facing_away_from_the_goal_takes_the_stored_time)
{
    trochoids::Trochoid trochoid;
    trochoid.problem.X0 = {0, 0, 2};
    trochoid.problem.Xf = {1000, 0, -1};
    trochoid.problem.wind = {10, 20};
    trochoid.problem.max_kappa = 0.1;
    trochoid.problem.v = 50;

    EXPECT_FALSE(trochoid.getTrochoid().empty());
    EXPECT_NEAR(trochoid.best_time, 18.266573425, 1e-6 * 18.266573425);
}

TEST(TestTrochoids, trochoid_analytical_failure_case1)
{
    
    double wind[3] = {-13.3915, 24.8759, 0};
    double desired_speed = 50;
    double max_kappa = 0.0500199;

    trochoids::XYZPsiState start_state = {-344.497, 221.32, 0, 0.404871};
    trochoids::XYZPsiState goal_state = {-852.201, -2.55509, 0, 2.24239};

    std::vector<trochoids::XYZPsiState> trochoid_path;
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    double dist = trochoids::get_length(trochoid_path);
    
    EXPECT_TRUE(valid);
    EXPECT_NEAR(dist, 615.606, 1.0);  // a numerical solver gave the same length
}


TEST(TestTrochoidsDecimation, test_decimation_by_distance)
{
    
    double wind[3] = {0, 0, 0};
    double desired_speed = 28;
    double max_kappa = 0.0075;

    std::mt19937 gen(42);
    std::uniform_real_distribution<> disRange(-1000, 1000);
    std::uniform_real_distribution<> kappaRange(0.001, 0.1);
    std::uniform_real_distribution<> disPhi(0.0, 2.0 * M_PI);
    double distance_thresh = 10;

    auto euclidean_distance = [](trochoids::XYZPsiState state1, trochoids::XYZPsiState state2)
    {
        std::vector<double> diff = {state1.x - state2.x, state1.y - state2.y, state1.z - state2.z};
        return sqrt(diff[0]*diff[0] + diff[1]*diff[1] + diff[2]*diff[2]);
    };

    
    for (int i = 0; i < 1000; i++)
    {   
        max_kappa = kappaRange(gen);
        
        trochoids::XYZPsiState start_state = {disRange(gen), disRange(gen), 0, disPhi(gen)};
        trochoids::XYZPsiState goal_state = {disRange(gen), disRange(gen), 0, disPhi(gen)};
        
        
        std::vector<trochoids::XYZPsiState> trochoid_path;
        std::vector<trochoids::XYZPsiState> trochoid_path2;
        // Test without wind
        wind[0] = 0;
        bool valid1 = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa, distance_thresh);
        double value = trochoids::get_length(trochoid_path);

        EXPECT_TRUE(valid1);
        for (int i = 0; i < trochoid_path.size() - 1; i++)
        {
            double dist = euclidean_distance(trochoid_path[i], 
                                             trochoid_path[i+1]);
            EXPECT_TRUE(dist <= distance_thresh + 0.001);
            if (dist > distance_thresh + 0.001)
            {
                std::cout << "Distance: " << dist << std::endl;
                std::cout << "Max kappa: " << max_kappa << std::endl;
                std::cout << "Start psi: " << start_state.psi << std::endl;
                std::cout << "Goal psi: " << goal_state.psi << std::endl;
            }
        }
        // Test the final point is the goal
        EXPECT_TRUE(euclidean_distance(trochoid_path[trochoid_path.size() - 1], goal_state) < 0.001);
        double final_dist =euclidean_distance(trochoid_path[trochoid_path.size() - 1], goal_state);
        EXPECT_TRUE(final_dist < 0.001);
        if (final_dist >= 0.001)
        {
            std::cout << "Max kappa: " << max_kappa << std::endl;
            std::cout << "Start: " << start_state.x << ", " << start_state.y << ", " << start_state.z << std::endl;
            std::cout << "Start psi: " << start_state.psi << std::endl;
            std::cout << "Goal: " << goal_state.x << ", " << goal_state.y << ", " << goal_state.z << std::endl;
            std::cout << "Goal psi: " << goal_state.psi << std::endl;
            std::cout << "Final dist: " << final_dist << std::endl;
            std::cout << "Final: " << trochoid_path[trochoid_path.size() - 1].x << ", " << trochoid_path[trochoid_path.size() - 1].y << ", " << trochoid_path[trochoid_path.size() - 1].z << ", " << trochoid_path[trochoid_path.size() - 1].psi << std::endl;
        }
        
        
        
        // Test with wind
        wind[0] = 0.001;
        valid1 = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path2, wind, desired_speed, max_kappa, distance_thresh);
        value = trochoids::get_length(trochoid_path2);
        EXPECT_TRUE(valid1);
        for (int i = 0; i < trochoid_path2.size() - 1; i++)
        {
            double dist = euclidean_distance(trochoid_path2[i], 
                                             trochoid_path2[i+1]);
            EXPECT_TRUE(dist <= distance_thresh + 0.001);
            if (dist > distance_thresh + 0.001)
            {
                std::cout << "Distance: " << dist << std::endl;
                std::cout << "Max kappa: " << max_kappa << std::endl;
                std::cout << "Start: " << start_state.x << ", " << start_state.y << ", " << start_state.z << std::endl;
                std::cout << "Start psi: " << start_state.psi << std::endl;
                std::cout << "Goal: " << goal_state.x << ", " << goal_state.y << ", " << goal_state.z << std::endl;
                std::cout << "Goal psi: " << goal_state.psi << std::endl;
            }
        }
        // Test the final point is the goal
        double final_dist2 =(euclidean_distance(trochoid_path2[trochoid_path2.size() - 1], goal_state));
        EXPECT_TRUE(final_dist2 < 0.001);
        if (final_dist2 >= 0.001)
        {
                std::cout << "Max kappa: " << max_kappa << std::endl;
                std::cout << "Start: " << start_state.x << ", " << start_state.y << ", " << start_state.z << std::endl;
                std::cout << "Start psi: " << start_state.psi << std::endl;
                std::cout << "Goal: " << goal_state.x << ", " << goal_state.y << ", " << goal_state.z << std::endl;
                std::cout << "Goal psi: " << goal_state.psi << std::endl;
            
            std::cout << "Final dist: " << final_dist2 << std::endl;
            std::cout << "Final: " << trochoid_path2[trochoid_path2.size() - 1].x << ", " << trochoid_path2[trochoid_path2.size() - 1].y << ", " << trochoid_path2[trochoid_path2.size() - 1].z << ", " <<  trochoid_path2[trochoid_path2.size() - 1].psi << std::endl;
        }

    }
}

TEST(TestTrochoids, trochoid_path_matches_reported_best_case)
{
    // The path is built after the best type is picked. If the two did not match, it would jump.
    const std::vector<std::vector<double>> goals = {
        {12.0, 0.5, 0.4},
        {-9.0, 1.2, 2.1},
        {2.114, 8.557, 0.0},
        {5.6, -2.07, 4.9}
    };

    for (size_t i = 0; i < goals.size(); ++i)
    {
        SCOPED_TRACE("goal " + std::to_string(i));

        trochoids::Trochoid trochoid;
        trochoid.problem.X0 = {0.0, 0.0, 0.0};
        trochoid.problem.Xf = goals[i];
        trochoid.problem.wind = {0.3, 0.026};
        trochoid.problem.max_kappa = 0.4;
        trochoid.problem.v = 1.0;
        trochoid.use_dubins_if_low_wind = false;

        Path path = trochoid.getTrochoid();
        ASSERT_GT(path.size(), 2u);
        EXPECT_TRUE(std::isfinite(trochoid.best_time));
        EXPECT_NE(trochoids::Trochoid::case_name(trochoid.best_case), "NONE");

        EXPECT_NEAR(std::get<0>(path.front()), trochoid.problem.X0[0], 1e-6);
        EXPECT_NEAR(std::get<1>(path.front()), trochoid.problem.X0[1], 1e-6);
        EXPECT_NEAR(std::get<0>(path.back()), trochoid.problem.Xf[0], 1e-6);
        EXPECT_NEAR(std::get<1>(path.back()), trochoid.problem.Xf[1], 1e-6);

        double longest_step = 0.0;
        for (size_t j = 1; j < path.size(); ++j)
        {
            const double dx = std::get<0>(path[j]) - std::get<0>(path[j - 1]);
            const double dy = std::get<1>(path[j]) - std::get<1>(path[j - 1]);
            longest_step = std::max(longest_step, std::sqrt(dx * dx + dy * dy));
        }
        EXPECT_LT(longest_step, 0.05 * trochoids::Trochoid::get_length(path));
    }
}

TEST(TestTrochoids, trochoid_time_is_rotation_invariant)
{
    // Rotating the whole problem, wind included, must not change the arrival time.
    const std::vector<double> rotations = {0.0, 0.3, 0.9, 1.7, 2.6, 4.2};

    for (int include_BBB = 0; include_BBB < 2; ++include_BBB)
    {
        SCOPED_TRACE(include_BBB ? "include_BBB = true" : "include_BBB = false");
        double reference = 0.0;

        for (size_t i = 0; i < rotations.size(); ++i)
        {
            const double c = cos(rotations[i]);
            const double s = sin(rotations[i]);

            trochoids::Trochoid trochoid;
            trochoid.problem.X0 = {0.0, 0.0, rotations[i]};
            trochoid.problem.Xf = {-1.0*s, 1.0*c, 2.5 + rotations[i]};
            trochoid.problem.wind = {0.3*c, 0.3*s};
            trochoid.problem.max_kappa = 0.8;
            trochoid.problem.v = 1.0;
            trochoid.use_dubins_if_low_wind = false;
            trochoid.include_BBB = (include_BBB != 0);

            ASSERT_FALSE(trochoid.getTrochoid().empty());
            ASSERT_TRUE(std::isfinite(trochoid.best_time));
            // make sure that a BBB path is best here, or include_BBB is not tested
            if (i == 0 && include_BBB)
            {
                ASSERT_EQ(trochoids::Trochoid::case_name(trochoid.best_case), "RLR");
            }

            if (i == 0)
            {
                reference = trochoid.best_time;
            }
            else
            {
                EXPECT_NEAR(trochoid.best_time, reference, 1e-9 * reference);
            }
        }
    }
}

TEST(TestTrochoids, bbb_solutions_match_stored_newton_times)
{
    // Goals where a BBB path is best. The times are from Newton's method in two variables.
    const std::vector<std::vector<double>> goals = {
        {0.0, 1.0, 2.5},
        {0.0, 2.0, 2.5},
        {1.0, -2.0, 2.5},
        {2.0, 0.0, 1.5},
        {1.0, -1.0, 1.5},
        {0.0, 3.0, 1.5}
    };
    const std::vector<double> newton_time = {8.41095683193, 7.05947798153, 5.44696711523,
                                             7.72697456384, 6.42773103247, 8.52946737329};
    const std::vector<std::string> newton_case = {"RLR", "RLR", "LRL", "LRL", "LRL", "RLR"};

    for (size_t i = 0; i < goals.size(); ++i)
    {
        SCOPED_TRACE("goal " + std::to_string(i));

        trochoids::Trochoid trochoid;
        trochoid.problem.X0 = {0.0, 0.0, 0.0};
        trochoid.problem.Xf = goals[i];
        trochoid.problem.wind = {0.3, 0.0};
        trochoid.problem.max_kappa = 0.8;
        trochoid.problem.v = 1.0;
        trochoid.use_dubins_if_low_wind = false;
        trochoid.include_BBB = true;

        ASSERT_FALSE(trochoid.getTrochoid().empty());
        EXPECT_NEAR(trochoid.best_time, newton_time[i], 1e-6 * newton_time[i]);
        EXPECT_EQ(trochoids::Trochoid::case_name(trochoid.best_case), newton_case[i]);
    }
}

TEST(TestTrochoids, bbb_matches_dubins_without_wind)
{
    trochoids::Trochoid trochoid;
    trochoid.problem.X0 = {0.0, 0.0, 0.0};
    trochoid.problem.Xf = {0.0, 1.0, 2.5};
    trochoid.problem.wind = {0.0, 0.0, 0.0};
    trochoid.problem.max_kappa = 0.8;
    trochoid.problem.v = 1.0;
    trochoid.use_dubins_if_low_wind = false;
    trochoid.include_BBB = true;

    ASSERT_FALSE(trochoid.getTrochoid().empty());
    const std::string best = trochoids::Trochoid::case_name(trochoid.best_case);
    EXPECT_TRUE(best == "RLR" || best == "LRL") << best;

    // Dubins lengths are in turn radii
    const Dubins::DubinsStateSpace dubins(1.0 / 0.8);
    const double length = dubins.dubins({0.0, 0.0, 0.0}, {0.0, 1.0, 2.5}).length() / 0.8;
    EXPECT_NEAR(trochoid.best_time, length, 1e-8 * length);
}

// get_path_BBB() always adds the goal itself at the end, so checking the last point proves nothing.
// Check every step against the equations of motion instead.
TEST(TestTrochoids, bbb_path_is_a_trajectory)
{
    // goals where the wrong t_b would make the path jump
    const std::vector<std::vector<double>> fixed_starts = {
        {0.0, 0.0, 2.219584}, {0.0, 0.0, 5.881869}, {0.0, 0.0, 1.121640}};
    const std::vector<std::vector<double>> fixed_goals = {
        {0.033768, -0.411182, 6.257590},
        {5.412061, -8.142955, 0.691523},
        {-0.558819, 1.670431, 4.758586}};
    const std::vector<std::vector<double>> fixed_winds = {
        {-0.130073, -0.688366}, {0.007382, 0.419174}, {-0.547638, 0.323068}};
    const std::vector<double> fixed_kappas = {1.289599, 0.112254, 1.925239};

    std::mt19937 rng(20260918);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int bbb_wins = 0;
    for (int trial = 0; trial < 3000; ++trial)
    {
        trochoids::Trochoid trochoid;
        if (trial < static_cast<int>(fixed_kappas.size()))
        {
            trochoid.problem.X0 = fixed_starts[trial];
            trochoid.problem.Xf = fixed_goals[trial];
            trochoid.problem.wind = fixed_winds[trial];
            trochoid.problem.max_kappa = fixed_kappas[trial];
            trochoid.problem.v = 1.0;
        }
        else
        {
            const double v = 0.5 + 2.5 * unit(rng);
            const double speed = (0.05 + 0.85 * unit(rng)) * v;
            const double bearing = 2 * M_PI * unit(rng);
            trochoid.problem.v = v;
            trochoid.problem.max_kappa = 0.2 + 1.8 * unit(rng);
            trochoid.problem.wind = {speed * cos(bearing), speed * sin(bearing)};
            trochoid.problem.X0 = {-3 + 6 * unit(rng), -3 + 6 * unit(rng), 2 * M_PI * unit(rng)};
            trochoid.problem.Xf = {-3 + 6 * unit(rng), -3 + 6 * unit(rng), 2 * M_PI * unit(rng)};
        }
        trochoid.include_BBB = true;
        trochoid.use_dubins_if_low_wind = false;
        trochoid.use_trochoid_classification = false;

        const Path path = trochoid.getTrochoid();
        if (path.empty() || std::get<1>(trochoid.best_case) == 0)
        {
            continue;
        }
        ++bbb_wins;
        SCOPED_TRACE("trial " + std::to_string(trial));

        const double v = trochoid.problem.v;
        const double w = v * trochoid.problem.max_kappa;
        const double wx = trochoid.problem.wind[0], wy = trochoid.problem.wind[1];
        const double speed = std::hypot(wx, wy);
        const double dt = M_PI / (180 * w);  // time step in get_path_BBB()

        for (size_t k = 1; k < path.size(); ++k)
        {
            const double dx = std::get<0>(path[k]) - std::get<0>(path[k-1]);
            const double dy = std::get<1>(path[k]) - std::get<1>(path[k-1]);
            const double dpsi =
                trochoids::WrapToPi(std::get<2>(path[k]) - std::get<2>(path[k-1]));

            // no step can be longer than airspeed plus wind allows, or turn faster than the vehicle
            ASSERT_LE(std::hypot(dx, dy), (v + speed) * dt * 1.000001 + 1e-9)
                << "waypoint " << k << " of " << path.size() << " jumps";
            ASSERT_LE(std::abs(dpsi), w * dt * 1.000001 + 1e-9)
                << "waypoint " << k << " of " << path.size() << " over-turns";

            // A full time step stays within one turn, so it can be checked exactly.
            // Shorter ones are at a switch or at the goal.
            if (std::abs(std::abs(dpsi) - w * dt) > 1e-9 * w * dt)
            {
                continue;
            }
            const double d = dpsi > 0 ? 1.0 : -1.0;
            const double psi0 = std::get<2>(path[k-1]);
            const double ex = (v / (d * w)) * (sin(psi0 + dpsi) - sin(psi0)) + wx * dt;
            const double ey = -(v / (d * w)) * (cos(psi0 + dpsi) - cos(psi0)) + wy * dt;
            const double scale = std::max(1.0, v * dt);
            ASSERT_NEAR(dx, ex, 1e-9 * scale) << "waypoint " << k << " violates the dynamics";
            ASSERT_NEAR(dy, ey, 1e-9 * scale) << "waypoint " << k << " violates the dynamics";
        }
    }
    EXPECT_GT(bbb_wins, 100) << "BBB almost never won; the sweep is not exercising BBB";
}

// Each goal is where a BBB path ends, so the solver must not return a slower path than that one.
TEST(TestTrochoids, bbb_finds_constructed_paths)
{
    std::mt19937 rng(424242);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int checked = 0;
    for (int trial = 0; trial < 2000; ++trial)
    {
        const double v = 0.5 + 2.5 * unit(rng);
        const double max_kappa = 0.2 + 1.8 * unit(rng);
        const double w = v * max_kappa;
        const double t_2pi = 2 * M_PI / w;
        const double speed = (0.05 + 0.85 * unit(rng)) * v;
        const double bearing = 2 * M_PI * unit(rng);
        const std::vector<double> wind = {speed * cos(bearing), speed * sin(bearing)};
        const std::vector<double> X0 = {-3 + 6 * unit(rng), -3 + 6 * unit(rng),
                                        2 * M_PI * unit(rng)};
        const double d1 = unit(rng) < 0.5 ? 1.0 : -1.0;

        // three turns, two full turns or less in all: the range the solver searches
        const double t1 = 0.05 + 0.6 * t_2pi * unit(rng);
        const double t2 = 0.05 + 0.6 * t_2pi * unit(rng);
        const double t3 = 0.05 + 0.6 * t_2pi * unit(rng);
        const double T = t1 + t2 + t3;
        if (T > 2 * t_2pi)
        {
            continue;
        }
        const auto goal = trochoids_test::integrate_arcs(X0, wind, v, w, {{d1, t1}, {-d1, t2}, {d1, t3}});

        trochoids::Trochoid trochoid;
        trochoid.problem.v = v;
        trochoid.problem.max_kappa = max_kappa;
        trochoid.problem.wind = wind;
        trochoid.problem.X0 = X0;
        trochoid.problem.Xf = {std::get<0>(goal), std::get<1>(goal),
                               trochoids::WrapTo2Pi(std::get<2>(goal))};
        trochoid.include_BBB = true;
        trochoid.use_dubins_if_low_wind = false;
        trochoid.use_trochoid_classification = false;

        const Path path = trochoid.getTrochoid();
        ASSERT_FALSE(path.empty()) << "trial " << trial;
        ++checked;
        EXPECT_LE(trochoid.best_time, T * (1 + 1e-6))
            << "trial " << trial << ": a path of duration " << T
            << " was constructed but the solver returned " << trochoid.best_time;
    }
    EXPECT_GT(checked, 500);
}

// The middle turn is a full loop, so the first and last turning circles are the same.
// A BSB path takes the same time T0, so unless something is faster, the answer is a tie at T0.
TEST(TestTrochoids, bbb_degenerate_goals_tie_at_the_constructed_time)
{
    std::mt19937 rng(20261205);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int ties = 0;
    for (double radius : {1.0, 3.0, 10.0, 50.0})
    {
        for (double ratio : {0.05, 0.35, 0.65, 0.95})
        {
            for (int trial = 0; trial < 16; ++trial)
            {
                const double v = 5 + 25 * unit(rng);
                const double w = v / radius;
                const double t_2pi = 2 * M_PI / w;
                const double bearing = 2 * M_PI * unit(rng);
                const std::vector<double> wind = {ratio * v * cos(bearing),
                                                  ratio * v * sin(bearing)};
                const std::vector<double> X0 = {0.0, 0.0, 2 * M_PI * unit(rng)};
                const double d1 = trial % 2 ? 1.0 : -1.0;
                const double s = (0.1 + 0.8 * unit(rng)) * t_2pi;
                const double t1 = s * unit(rng);
                const double T0 = s + t_2pi;
                const auto goal = trochoids_test::integrate_arcs(
                    X0, wind, v, w, {{d1, t1}, {-d1, t_2pi}, {d1, s - t1}});
                SCOPED_TRACE("R " + std::to_string(radius) + ", wind ratio " +
                             std::to_string(ratio) + ", trial " + std::to_string(trial));

                trochoids::Trochoid trochoid;
                trochoid.problem.v = v;
                trochoid.problem.max_kappa = 1.0 / radius;
                trochoid.problem.wind = wind;
                trochoid.problem.X0 = X0;
                trochoid.problem.Xf = {std::get<0>(goal), std::get<1>(goal),
                                       trochoids::WrapTo2Pi(std::get<2>(goal))};
                trochoid.include_BBB = true;
                trochoid.use_dubins_if_low_wind = false;
                trochoid.use_trochoid_classification = false;
                const double tolerance = trochoid.tie_tolerance * T0;

                ASSERT_FALSE(trochoid.getTrochoid().empty());
                EXPECT_LE(trochoid.best_time, T0 + tolerance);
                if (trochoid.best_time < T0 * (1 - 1e-6))
                {
                    continue;  // something else is faster
                }
                ++ties;
                EXPECT_NEAR(trochoid.best_time, T0, tolerance)
                    << trochoids::Trochoid::case_name(trochoid.best_case);
                EXPECT_TRUE(trochoid.best_case_tied)
                    << trochoids::Trochoid::case_name(trochoid.best_case);
            }
        }
    }
    EXPECT_GT(ties, 20);
}

// The search range for k is from Techy and Woolsey (2009).
// Trying four more values on each side must not find a faster path.
TEST(TestTrochoids, bsb_winding_range_is_sufficient)
{
    std::mt19937 rng(31337);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int compared = 0;
    for (int trial = 0; trial < 4000; ++trial)
    {
        const double v = 0.5 + 2.5 * unit(rng);
        const double speed = (0.05 + 0.9 * unit(rng)) * v;
        const double bearing = 2 * M_PI * unit(rng);

        trochoids::Trochoid base;
        base.problem.v = v;
        base.problem.max_kappa = 0.05 + 1.95 * unit(rng);
        base.problem.wind = {speed * cos(bearing), speed * sin(bearing)};
        base.problem.X0 = {-8 + 16 * unit(rng), -8 + 16 * unit(rng), 2 * M_PI * unit(rng)};
        base.problem.Xf = {-8 + 16 * unit(rng), -8 + 16 * unit(rng), 2 * M_PI * unit(rng)};
        base.include_BBB = true;
        base.use_dubins_if_low_wind = false;
        base.use_trochoid_classification = false;

        trochoids::Trochoid shipped = base;
        trochoids::Trochoid widened = base;
        widened.bsb_winding_margin = 4;

        const Path shipped_path = shipped.getTrochoid();
        const Path widened_path = widened.getTrochoid();
        ASSERT_EQ(shipped_path.empty(), widened_path.empty()) << "trial " << trial;
        if (shipped_path.empty())
        {
            continue;
        }
        ++compared;
        EXPECT_GE(shipped.best_time, widened.best_time * (1 - 1e-9)) << "trial " << trial;
        EXPECT_NEAR(shipped.best_time, widened.best_time, 1e-9 * widened.best_time)
            << "trial " << trial << ": widening the winding range changed the answer from "
            << shipped.best_time << " to " << widened.best_time;
    }
    EXPECT_GT(compared, 3000);
}

// arc_exceeds_pi() may only return a sign that holds over the whole interval.
// Check that in long double and without atan2, which rounds to pi far upwind and flips the answer.
namespace trochoids
{
int arc_exceeds_pi(double a, double b, double psi, double sense, double gx_lo, double gx_hi);
}

TEST(TestTrochoids, arc_exceeds_pi_never_claims_a_sign_it_does_not_have)
{
    auto truth = [](double a, double b, double psi, double sense, double gx) {
        // sin(M_PI) and cos(M_PI_2) are not quite 0, so set them to 0
        long double s = sinl(psi), c = cosl(psi);
        if (std::fabs(s) < 1e-15L) s = 0.0L;
        if (std::fabs(c) < 1e-15L) c = 0.0L;
        const long double side = (static_cast<long double>(gx) + a) * s
                                 - static_cast<long double>(b) * c;
        return sense * side < 0.0L;
    };

    std::mt19937 rng(31337);
    std::uniform_real_distribution<double> sym(-1.0, 1.0);
    const double AXIS[4] = {0.0, M_PI_2, M_PI, -M_PI_2};

    int decided = 0;
    for (int trial = 0; trial < 40000; ++trial)
    {
        const double a = 20.0 * sym(rng);
        const double sense = sym(rng) < 0 ? -1.0 : 1.0;
        const int kind = trial % 4;
        // Include level circle centers (b = 0) and headings exactly along or across the wind.
        // Random numbers never give those.
        const double b = kind == 0 ? 0.0 : 20.0 * sym(rng);
        const double psi = kind == 1 ? AXIS[(trial / 4) % 4] : M_PI * sym(rng);
        double lo = 30.0 * sym(rng);
        // decision points can be extremely far away, so make some intervals just as long
        double hi = lo + std::pow(10.0, 1.0 + 15.0 * std::abs(sym(rng)));
        if (trial % 7 == 0)
        {
            lo = -std::numeric_limits<double>::infinity();
        }

        const int verdict = trochoids::arc_exceeds_pi(a, b, psi, sense, lo, hi);
        if (verdict == 0)
        {
            continue;  // undecided is always allowed
        }
        ++decided;

        bool seen_true = false, seen_false = false;
        const int samples = 256;
        for (int i = 0; i <= samples; ++i)
        {
            const double t = static_cast<double>(i) / samples;
            const double gx = std::isinf(lo) ? hi - std::pow(10.0, 16.0 * t) + 1.0
                                             : lo + (hi - lo) * t;
            if (gx < lo || gx > hi)
            {
                continue;
            }
            (truth(a, b, psi, sense, gx) ? seen_true : seen_false) = true;
        }
        if (-a >= lo && -a <= hi)
        {
            (truth(a, b, psi, sense, -a) ? seen_true : seen_false) = true;
        }

        ASSERT_FALSE(seen_true && seen_false)
            << "trial " << trial << ": claimed sign " << verdict << " but it changes."
            << " a=" << a << " b=" << b << " psi=" << psi << " sense=" << sense
            << " lo=" << lo << " hi=" << hi;
        EXPECT_EQ(verdict > 0, seen_true) << "trial " << trial << ": claimed the wrong sign";
    }
    EXPECT_GT(decided, 10000);
}

// Headings exactly along or across the wind, which random goals never have
TEST(TestTrochoids, switching_functions_match_on_wind_aligned_headings)
{
    const double AXIS[4] = {0.0, M_PI_2, M_PI, 3.0 * M_PI_2};
    int compared = 0, narrowed = 0;
    for (int which = 0; which < 4; ++which)
    for (int axis_index = 0; axis_index < 4; ++axis_index)
    for (int other_step = 0; other_step < 24; ++other_step)
    for (int gx_step = 0; gx_step < 13; ++gx_step)
    for (int gy_step = 0; gy_step < 5; ++gy_step)
    {
        const double other = other_step * M_PI / 12.0;
        const double axis = AXIS[axis_index];
        const double psi_s = (which % 2 == 0) ? axis : other;
        const double psi_g = (which % 2 == 0) ? other : axis;

        trochoids::Trochoid base;
        base.problem.v = 1.0;
        base.problem.max_kappa = 0.4 + 0.3 * (which / 2);
        // wind along x, so that the headings stay exact in the trochoidal frame
        base.problem.wind = {0.8, 0.0};
        base.problem.X0 = {0.0, 0.0, psi_s};
        base.problem.Xf = {-20.0 + gx_step * 3.3, -8.0 + gy_step * 4.0, psi_g};
        base.include_BBB = true;
        base.use_dubins_if_low_wind = false;

        trochoids::Trochoid narrow = base;
        trochoids::Trochoid whole = base;
        whole.use_switching_functions = false;

        const Path narrow_path = narrow.getTrochoid();
        const Path whole_path = whole.getTrochoid();
        ASSERT_EQ(narrow_path.empty(), whole_path.empty());
        if (narrow_path.empty())
        {
            continue;
        }
        ++compared;
        EXPECT_NEAR(narrow.best_time, whole.best_time, 1e-9 * whole.best_time)
            << "psi_s=" << psi_s << " psi_g=" << psi_g
            << " goal=(" << base.problem.Xf[0] << "," << base.problem.Xf[1] << ")"
            << " kappa=" << base.problem.max_kappa;
        EXPECT_LE(narrow.root_solves, whole.root_solves);
        if (narrow.root_solves < whole.root_solves)
        {
            ++narrowed;
        }
    }
    EXPECT_GT(compared, 2000);
    EXPECT_GT(narrowed, 200);
}

// The switching functions must not change the arrival time, or add root solves.
TEST(TestTrochoids, switching_functions_match_the_full_cell)
{
    std::mt19937 rng(4242);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int compared = 0;
    int narrowed = 0;
    for (int trial = 0; trial < 4000; ++trial)
    {
        const double v = 0.5 + 2.5 * unit(rng);
        const double speed = (0.05 + 0.9 * unit(rng)) * v;
        const double bearing = 2 * M_PI * unit(rng);

        trochoids::Trochoid base;
        base.problem.v = v;
        base.problem.max_kappa = 0.05 + 1.95 * unit(rng);
        base.problem.wind = {speed * cos(bearing), speed * sin(bearing)};
        base.problem.X0 = {-20 + 40 * unit(rng), -20 + 40 * unit(rng), 2 * M_PI * unit(rng)};
        base.problem.Xf = {-20 + 40 * unit(rng), -20 + 40 * unit(rng), 2 * M_PI * unit(rng)};
        base.include_BBB = true;
        base.use_dubins_if_low_wind = false;

        trochoids::Trochoid narrow = base;
        trochoids::Trochoid whole = base;
        whole.use_switching_functions = false;

        const Path narrow_path = narrow.getTrochoid();
        const Path whole_path = whole.getTrochoid();
        ASSERT_EQ(narrow_path.empty(), whole_path.empty()) << "trial " << trial;
        if (narrow_path.empty())
        {
            continue;
        }
        ++compared;
        EXPECT_NEAR(narrow.best_time, whole.best_time, 1e-9 * whole.best_time)
            << "trial " << trial << ": the switching functions changed the answer from "
            << whole.best_time << " to " << narrow.best_time;
        EXPECT_LE(narrow.root_solves, whole.root_solves) << "trial " << trial;
        if (narrow.root_solves < whole.root_solves)
        {
            ++narrowed;
        }
    }
    EXPECT_GT(compared, 3000);
    EXPECT_GT(narrowed, 500);
}

// The tighter long-path test must not change the arrival time, or add root solves.
TEST(TestTrochoids, tight_long_path_test_matches_four_r)
{
    std::mt19937 rng(8675309);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    int compared = 0;
    for (int trial = 0; trial < 4000; ++trial)
    {
        const double v = 0.5 + 2.5 * unit(rng);
        const double speed = (0.05 + 0.9 * unit(rng)) * v;
        const double bearing = 2 * M_PI * unit(rng);

        trochoids::Trochoid base;
        base.problem.v = v;
        base.problem.max_kappa = 0.05 + 1.95 * unit(rng);
        base.problem.wind = {speed * cos(bearing), speed * sin(bearing)};
        base.problem.X0 = {-8 + 16 * unit(rng), -8 + 16 * unit(rng), 2 * M_PI * unit(rng)};
        base.problem.Xf = {-8 + 16 * unit(rng), -8 + 16 * unit(rng), 2 * M_PI * unit(rng)};
        base.include_BBB = true;
        base.use_dubins_if_low_wind = false;

        trochoids::Trochoid tight = base;
        trochoids::Trochoid conservative = base;
        conservative.use_tight_long_path = false;

        const Path tight_path = tight.getTrochoid();
        const Path conservative_path = conservative.getTrochoid();
        ASSERT_EQ(tight_path.empty(), conservative_path.empty()) << "trial " << trial;
        if (tight_path.empty())
        {
            continue;
        }
        ++compared;
        EXPECT_NEAR(tight.best_time, conservative.best_time, 1e-9 * conservative.best_time)
            << "trial " << trial << ": tightening the long-path test changed the answer from "
            << conservative.best_time << " to " << tight.best_time;
        EXPECT_LE(tight.root_solves, conservative.root_solves) << "trial " << trial;
    }
    EXPECT_GT(compared, 3000);
}
