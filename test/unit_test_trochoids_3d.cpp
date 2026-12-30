/*********************************************************************
    The Clear BSD License

    Copyright (c) 2026, Brigham Young University
    All rights reserved.
*********************************************************************/

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

#include "trochoids/trochoid_utils.h"
#include "test_utils.h"

TEST(TestTrochoids3D, constrained_vertical_profile_feasible)
{
    double wind[3] = {4.0, -2.0, 0.0};
    const double desired_speed = 40.0;
    const double max_kappa = 0.02;

    trochoids::XYZPsiState start_state = {0.0, 0.0, 100.0, 0.2};
    trochoids::XYZPsiState goal_state = {2200.0, 400.0, 180.0, 0.2};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 2.0;
    constraints.max_descent_rate = 2.0;

    std::vector<trochoids::XYZPsiState> trochoid_path;
    trochoids::VerticalPlanInfo plan_info;
    const bool valid = trochoids::get_trochoid_path_3d(start_state, goal_state, trochoid_path, wind,
                                                        desired_speed, max_kappa, constraints, 0, &plan_info);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(plan_info.valid);
    EXPECT_TRUE(plan_info.vertical_feasible);
    EXPECT_EQ(plan_info.case_used, trochoids::VerticalPlanningCase::DIRECT_PROFILE);
    ASSERT_FALSE(trochoid_path.empty());
    EXPECT_NEAR(trochoid_path.front().z, start_state.z, 1e-6);
    EXPECT_NEAR(trochoid_path.back().z, goal_state.z, 1e-6);
    EXPECT_NEAR(trochoid_path.back().x, goal_state.x, 1e-3);
    EXPECT_NEAR(trochoid_path.back().y, goal_state.y, 1e-3);
}

TEST(TestTrochoids3D, constrained_vertical_profile_infeasible_reports_loop_estimate)
{
    double wind[3] = {0.0, 0.0, 0.0};
    const double desired_speed = 30.0;
    const double max_kappa = 0.02;

    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.0};
    trochoids::XYZPsiState goal_state = {100.0, 0.0, 300.0, 0.0};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 0.5;
    constraints.max_descent_rate = 0.5;

    std::vector<trochoids::XYZPsiState> trochoid_path;
    trochoids::VerticalPlanInfo plan_info;
    const bool valid = trochoids::get_trochoid_path_3d(start_state, goal_state, trochoid_path, wind,
                                                        desired_speed, max_kappa, constraints, 0, &plan_info);

    EXPECT_FALSE(valid);
    EXPECT_FALSE(plan_info.valid);
    EXPECT_FALSE(plan_info.vertical_feasible);
    EXPECT_TRUE(plan_info.required_vertical_time_sec > plan_info.xy_time_sec);
    EXPECT_TRUE(plan_info.estimated_full_loops_needed > 0);
}

TEST(TestTrochoids3D, constrained_vertical_profile_with_full_loop_extension)
{
    double wind[3] = {5.0, 1.0, 0.0};
    const double desired_speed = 20.0;
    const double max_kappa = 0.2;

    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.0};
    trochoids::XYZPsiState goal_state = {20.0, 0.0, 25.0, 0.0};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 5.0;
    constraints.max_descent_rate = 5.0;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 6;

    std::vector<trochoids::XYZPsiState> trochoid_path;
    trochoids::VerticalPlanInfo plan_info;
    const bool valid = trochoids::get_trochoid_path_3d(start_state, goal_state, trochoid_path, wind,
                                                        desired_speed, max_kappa, constraints, 0, &plan_info);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(plan_info.valid);
    EXPECT_TRUE(plan_info.vertical_feasible);
    EXPECT_EQ(plan_info.case_used, trochoids::VerticalPlanningCase::FULL_LOOP_EXTENSION);
    EXPECT_TRUE(plan_info.loops_added_start + plan_info.loops_added_end > 0);
    EXPECT_TRUE(plan_info.added_extension_time_sec > 0.0);

    ASSERT_FALSE(trochoid_path.empty());
    EXPECT_NEAR(trochoid_path.back().x, goal_state.x, 1e-3);
    EXPECT_NEAR(trochoid_path.back().y, goal_state.y, 1e-3);
    EXPECT_NEAR(trochoid_path.back().z, goal_state.z, 1e-6);
    EXPECT_NEAR(trochoid_path.back().psi, goal_state.psi, 1e-6);
}

TEST(TestTrochoids3D, wind_loop_extension_preserves_terminal_state_regression)
{
    double wind[3] = {6.0, -3.0, 0.0};
    const double desired_speed = 18.0;
    const double max_kappa = 0.2;

    trochoids::XYZPsiState start_state = {10.0, -20.0, 0.0, 0.4};
    trochoids::XYZPsiState goal_state = {60.0, 30.0, 30.0, 0.4};

    // First confirm direct-only mode is infeasible.
    trochoids::VerticalConstraints no_extension;
    no_extension.max_climb_rate = 3.0;
    no_extension.max_descent_rate = 3.0;

    std::vector<trochoids::XYZPsiState> no_extension_path;
    trochoids::VerticalPlanInfo no_extension_info;
    const bool no_extension_valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, no_extension_path, wind, desired_speed, max_kappa, no_extension, 0, &no_extension_info);
    EXPECT_FALSE(no_extension_valid);
    EXPECT_FALSE(no_extension_info.valid);
    EXPECT_FALSE(no_extension_info.vertical_feasible);

    // Then enable loop extension and verify exact terminal state recovery.
    trochoids::VerticalConstraints with_extension = no_extension;
    with_extension.allow_full_loop_extension = true;
    with_extension.max_full_loops = 8;

    std::vector<trochoids::XYZPsiState> extension_path;
    trochoids::VerticalPlanInfo extension_info;
    const bool extension_valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, extension_path, wind, desired_speed, max_kappa, with_extension, 0, &extension_info);

    EXPECT_TRUE(extension_valid);
    EXPECT_TRUE(extension_info.valid);
    EXPECT_TRUE(extension_info.vertical_feasible);
    EXPECT_EQ(extension_info.case_used, trochoids::VerticalPlanningCase::FULL_LOOP_EXTENSION);
    EXPECT_TRUE(extension_info.loops_added_start + extension_info.loops_added_end > 0);
    ASSERT_FALSE(extension_path.empty());
    EXPECT_NEAR(extension_path.back().x, goal_state.x, 1e-6);
    EXPECT_NEAR(extension_path.back().y, goal_state.y, 1e-6);
    EXPECT_NEAR(extension_path.back().z, goal_state.z, 1e-6);
    EXPECT_NEAR(extension_path.back().psi, goal_state.psi, 1e-6);
}

TEST(TestTrochoids3D, direct_profile_preferred_when_feasible_even_if_loops_enabled)
{
    double wind[3] = {2.0, 1.0, 0.0};
    const double desired_speed = 30.0;
    const double max_kappa = 0.08;
    trochoids::XYZPsiState start_state = {0.0, 0.0, 100.0, 0.1};
    trochoids::XYZPsiState goal_state = {3000.0, 800.0, 130.0, 0.2};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 4.0;
    constraints.max_descent_rate = 4.0;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 10;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    const bool valid = trochoids::get_trochoid_path_3d(start_state, goal_state, path, wind,
                                                        desired_speed, max_kappa, constraints, 0, &info);
    EXPECT_TRUE(valid);
    EXPECT_TRUE(info.valid);
    EXPECT_EQ(info.case_used, trochoids::VerticalPlanningCase::DIRECT_PROFILE);
    EXPECT_EQ(info.loops_added_start + info.loops_added_end, 0);
}

TEST(TestTrochoids3D, fails_when_full_loop_budget_insufficient)
{
    double wind[3] = {4.0, -1.0, 0.0};
    const double desired_speed = 20.0;
    const double max_kappa = 0.15;
    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.0};
    trochoids::XYZPsiState goal_state = {20.0, 0.0, 120.0, 0.0};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 2.0;
    constraints.max_descent_rate = 2.0;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 1;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    const bool valid = trochoids::get_trochoid_path_3d(start_state, goal_state, path, wind,
                                                        desired_speed, max_kappa, constraints, 0, &info);
    EXPECT_FALSE(valid);
    EXPECT_FALSE(info.valid);
    EXPECT_TRUE(info.estimated_full_loops_needed > constraints.max_full_loops);
}

TEST(TestTrochoids3D, flight_path_angle_limit_can_block_otherwise_feasible_profile)
{
    double wind[3] = {0.0, 0.0, 0.0};
    const double desired_speed = 20.0;
    const double max_kappa = 0.05;
    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.0};
    trochoids::XYZPsiState goal_state = {200.0, 0.0, 80.0, 0.0};

    trochoids::VerticalConstraints unconstrained;
    unconstrained.max_climb_rate = 100.0;
    unconstrained.max_descent_rate = 100.0;

    std::vector<trochoids::XYZPsiState> direct_path;
    trochoids::VerticalPlanInfo direct_info;
    const bool direct_valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, direct_path, wind, desired_speed, max_kappa, unconstrained, 0, &direct_info);
    EXPECT_TRUE(direct_valid);
    EXPECT_TRUE(direct_info.valid);

    trochoids::VerticalConstraints constrained = unconstrained;
    constrained.enforce_flight_path_angle = true;
    constrained.max_flight_path_angle_rad = 10.0 * M_PI / 180.0;

    std::vector<trochoids::XYZPsiState> constrained_path;
    trochoids::VerticalPlanInfo constrained_info;
    const bool constrained_valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, constrained_path, wind, desired_speed, max_kappa, constrained, 0, &constrained_info);

    EXPECT_FALSE(constrained_valid);
    EXPECT_FALSE(constrained_info.valid);
    EXPECT_FALSE(constrained_info.vertical_feasible);
    EXPECT_GT(constrained_info.required_vertical_time_sec, constrained_info.xy_time_sec);
    EXPECT_NEAR(constrained_info.required_vertical_time_sec,
                (goal_state.z - start_state.z) /
                    (desired_speed * std::tan(constrained.max_flight_path_angle_rad)),
                1e-6);
}

TEST(TestTrochoids3D, flight_path_angle_limit_can_be_satisfied_with_loop_extension)
{
    double wind[3] = {0.0, 0.0, 0.0};
    const double desired_speed = 20.0;
    const double max_kappa = 0.2;
    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.0};
    trochoids::XYZPsiState goal_state = {20.0, 0.0, 30.0, 0.0};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 100.0;
    constraints.max_descent_rate = 100.0;
    constraints.enforce_flight_path_angle = true;
    constraints.max_flight_path_angle_rad = 5.0 * M_PI / 180.0;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 20;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    const bool valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, path, wind, desired_speed, max_kappa, constraints, 0, &info);

    EXPECT_TRUE(valid);
    EXPECT_TRUE(info.valid);
    EXPECT_TRUE(info.vertical_feasible);
    EXPECT_EQ(info.case_used, trochoids::VerticalPlanningCase::FULL_LOOP_EXTENSION);
    EXPECT_GT(info.loops_added_start + info.loops_added_end, 0);
    trochoids_test::expect_path_endpoints_match(path, start_state, goal_state, 1e-6, 1e-6);
    trochoids_test::expect_monotonic_altitude(path, true);
}

TEST(TestTrochoids3D, flight_path_angle_limit_uses_more_restrictive_climb_rate)
{
    double wind[3] = {0.0, 0.0, 0.0};
    const double desired_speed = 25.0;
    const double max_kappa = 0.08;
    trochoids::XYZPsiState start_state = {0.0, 0.0, 0.0, 0.1};
    trochoids::XYZPsiState goal_state = {300.0, 100.0, 60.0, 0.1};

    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 1.0;
    constraints.max_descent_rate = 100.0;
    constraints.enforce_flight_path_angle = true;
    constraints.max_flight_path_angle_rad = 25.0 * M_PI / 180.0;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    const bool valid = trochoids::get_trochoid_path_3d(
        start_state, goal_state, path, wind, desired_speed, max_kappa, constraints, 0, &info);

    EXPECT_FALSE(valid);
    EXPECT_FALSE(info.valid);
    EXPECT_NEAR(info.required_vertical_time_sec, 60.0, 1e-6);
}

// The goal is 200 m upwind and 100 m up. One added turn drifts the aircraft downwind, and flying back
// takes long enough for the climb. Two turns would take 83 s.
TEST(TestTrochoids3D, adds_only_as_many_full_turns_as_the_climb_needs)
{
    const double wind[3] = {-10, 0, 0}, v = 20, max_kappa = 0.02, dt = 5 / v;
    const trochoids::XYZPsiState start = {0, 0, 0, 0}, goal = {200, 0, 100, 0};
    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 2.5;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 5;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    ASSERT_TRUE(trochoids::get_trochoid_path_3d(start, goal, path, wind, v, max_kappa, constraints, 5, &info));
    EXPECT_EQ(info.loops_added_start, 0);
    EXPECT_EQ(info.loops_added_end, 1);
    EXPECT_NEAR(info.xy_time_sec, 20 + 2 * (2 * M_PI / (v * max_kappa)), 1e-6);

    // the waypoints of the added turn are where the aircraft is at that time
    const double w = v * max_kappa, t_loop = 2 * M_PI / w;
    const int n = static_cast<int>(std::ceil(t_loop / dt));  // waypoints in the turn, without its end
    for (int i = 0; i < n; ++i)
    {
        const double t = i * dt - t_loop;  // time until the goal, negative
        const trochoids::XYZPsiState &p = path[path.size() - 1 - n + i];
        EXPECT_NEAR(p.x, goal.x + v / w * sin(w * t) + wind[0] * t, 1e-6);
        EXPECT_NEAR(p.y, goal.y + v / w * (1 - cos(w * t)) + wind[1] * t, 1e-6);
    }
}

// Turns at the start or at the end take the same time, so rounding must not choose where they go.
TEST(TestTrochoids3D, added_full_turns_all_go_at_the_end)
{
    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 2.5;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 10;
    for (int i = 0; i < 36; ++i)
    {
        const double wind[3] = {8 * cos(i * M_PI / 18), 8 * sin(i * M_PI / 18), 0};
        const trochoids::XYZPsiState start = {0, 0, 0, 0.3}, goal = {200, 0, 200, 1.0};
        std::vector<trochoids::XYZPsiState> path;
        trochoids::VerticalPlanInfo info;
        ASSERT_TRUE(trochoids::get_trochoid_path_3d(start, goal, path, wind, 20, 0.02, constraints, 0, &info));
        EXPECT_EQ(info.loops_added_start, 0) << i;
        EXPECT_GT(info.loops_added_end, 0) << i;
    }
}

// However far apart the waypoints are asked to be, their headings have to show every turn, or the
// altitudes are wrong. This path has an added full turn.
TEST(TestTrochoids3D, far_apart_waypoints_keep_the_climb_limit)
{
    const double wind[2] = {3, 4}, v = 20, max_kappa = 0.02;
    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 2.5;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = 5;
    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    ASSERT_TRUE(trochoids::get_trochoid_path_3d({0, 0, 0, 0}, {200, 0, 100, 0}, path, wind, v, max_kappa,
                                                constraints, 1e6, &info));
    double flown = 0;
    for (size_t i = 1; i < path.size(); ++i)
    {
        const double turned = std::abs(trochoids::WrapToPi(path[i].psi - path[i - 1].psi));
        const double time = turned > 1e-6
            ? turned / (v * max_kappa)
            : std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y)
              / std::hypot(v * cos(path[i].psi) + wind[0], v * sin(path[i].psi) + wind[1]);
        EXPECT_LT(path[i].z - path[i - 1].z, constraints.max_climb_rate * time + 1e-6) << "waypoint " << i;
        flown += time;
    }
    EXPECT_NEAR(flown, info.xy_time_sec, 1e-6);
}

TEST(TestTrochoids3D, a_climb_that_is_not_allowed_needs_infinite_time)
{
    const double wind[2] = {5, 0};
    trochoids::VerticalConstraints constraints;
    constraints.max_climb_rate = 0;
    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    EXPECT_FALSE(trochoids::get_trochoid_path_3d({0, 0, 0, 0}, {500, 0, 10, 0}, path, wind, 20, 0.02, constraints, 0, &info));
    EXPECT_TRUE(std::isinf(info.required_vertical_time_sec));
    EXPECT_TRUE(trochoids::get_trochoid_path_3d({0, 0, 10, 0}, {500, 0, 0, 0}, path, wind, 20, 0.02, constraints, 0, &info));
}

TEST(TestTrochoids3D, an_angle_in_degrees_is_refused)
{
    const double wind[2] = {5, 0};
    trochoids::VerticalConstraints constraints;
    constraints.enforce_flight_path_angle = true;
    std::vector<trochoids::XYZPsiState> path;
    constraints.max_flight_path_angle_rad = 10 * M_PI / 180;
    EXPECT_TRUE(trochoids::get_trochoid_path_3d({0, 0, 0, 0}, {500, 0, 10, 0}, path, wind, 20, 0.02, constraints));
    constraints.max_flight_path_angle_rad = 10;
    EXPECT_FALSE(trochoids::get_trochoid_path_3d({0, 0, 0, 0}, {500, 0, 10, 0}, path, wind, 20, 0.02, constraints));
}

// Such wind has no path at all, so there is no arrival time either.
TEST(TestTrochoids3D, wind_as_fast_as_the_aircraft_gives_an_infinite_time)
{
    const double wind[2] = {20, 0};
    const trochoids::XYZPsiState start = {0, 0, 0, 0}, goal = {500, 200, 0, 1};
    std::vector<trochoids::XYZPsiState> path;
    trochoids::VerticalPlanInfo info;
    trochoids::VerticalConstraints constraints;
    constraints.allow_full_loop_extension = true;
    constraints.max_full_loops = std::numeric_limits<int>::max();  // it must not try them all
    EXPECT_FALSE(trochoids::get_trochoid_path_3d(start, goal, path, wind, 20, 0.02, constraints, 0, &info));
    EXPECT_FALSE(info.valid);
    EXPECT_TRUE(std::isinf(info.xy_time_sec));
}

// The climb is checked against the arrival time, not against an estimate from the waypoints.
TEST(TestTrochoids3D, climb_limit_does_not_depend_on_the_waypoint_distance)
{
    const double wind[3] = {4, -2, 0};
    const trochoids::XYZPsiState start = {0, 0, 0, 0.2}, goal = {150, 60, 30, 2.5};
    double xy_time = 0;
    for (double waypoint_distance : {0.0, 5.0, 30.0})
    {
        trochoids::VerticalConstraints constraints;
        std::vector<trochoids::XYZPsiState> path;
        trochoids::VerticalPlanInfo info;
        ASSERT_TRUE(trochoids::get_trochoid_path_3d(start, goal, path, wind, 20, 0.02, constraints,
                                                    waypoint_distance, &info));
        if (waypoint_distance == 0.0)
        {
            xy_time = info.xy_time_sec;
        }
        EXPECT_EQ(info.xy_time_sec, xy_time) << "waypoint distance " << waypoint_distance;

        constraints.max_climb_rate = 30 / xy_time * 1.0001;
        EXPECT_TRUE(trochoids::get_trochoid_path_3d(start, goal, path, wind, 20, 0.02, constraints,
                                                    waypoint_distance, &info)) << waypoint_distance;
        constraints.max_climb_rate = 30 / xy_time * 0.9999;
        EXPECT_FALSE(trochoids::get_trochoid_path_3d(start, goal, path, wind, 20, 0.02, constraints,
                                                     waypoint_distance, &info)) << waypoint_distance;
    }
}

// Altitude follows time, so the climb rate has to be the same all along the path.
// The headings jump by 2*pi twice: where the turn crosses 0, and at the goal, which is given as -1.
TEST(TestTrochoids3D, climb_rate_is_steady_where_the_heading_jumps_by_2pi)
{
    const double wind[3] = {8, 0, 0}, v = 20, max_kappa = 0.02;
    const trochoids::XYZPsiState start = {0, 0, 0, 1}, goal = {300, 50, 20, -1};
    trochoids::VerticalConstraints constraints;
    for (double waypoint_distance : {5.0, 100.0})  // 100 m is two turn radii
    {
        std::vector<trochoids::XYZPsiState> path;
        trochoids::VerticalPlanInfo info;
        ASSERT_TRUE(trochoids::get_trochoid_path_3d(start, goal, path, wind, v, max_kappa, constraints,
                                                    waypoint_distance, &info));
        const double climb_rate = goal.z / info.xy_time_sec;

        int jumps = 0;
        for (size_t i = 1; i < path.size(); ++i)
        {
            const double turned = path[i].psi - path[i - 1].psi;
            jumps += std::abs(turned) > M_PI;

            // on a turn, the change of heading gives the time
            const double time = std::abs(trochoids::WrapToPi(turned)) / (v * max_kappa);
            if (time > 1e-6)
            {
                EXPECT_NEAR(path[i].z - path[i - 1].z, climb_rate * time, 1e-6) << "waypoint " << i;
            }
        }
        if (waypoint_distance == 5.0)
        {
            EXPECT_EQ(jumps, 2);
        }
    }
}
