#ifndef TROCHOIDS_TEST_UTILS_H
#define TROCHOIDS_TEST_UTILS_H

#include <cmath>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "trochoids/trochoid_utils.h"

namespace trochoids_test
{
// Where a sequence of turns and straights ends in steady wind, computed without the solver
inline std::tuple<double, double, double> integrate_arcs(
    const std::vector<double> &X0,
    const std::vector<double> &wind,
    double v, double w,
    const std::vector<std::pair<double, double>> &arcs)  // (1 left, -1 right, or 0 straight, time)
{
    double x = X0[0], y = X0[1], psi = X0[2];
    for (const auto &arc : arcs)
    {
        const double d = arc.first, dt = arc.second;
        if (d == 0.0)
        {
            x += (v * cos(psi) + wind[0]) * dt;
            y += (v * sin(psi) + wind[1]) * dt;
            continue;
        }
        const double psi_end = psi + d * w * dt;
        x += (v / (d * w)) * (sin(psi_end) - sin(psi)) + wind[0] * dt;
        y += -(v / (d * w)) * (cos(psi_end) - cos(psi)) + wind[1] * dt;
        psi = psi_end;
    }
    return std::make_tuple(x, y, psi);
}

inline bool ratio_within(double lhs, double rhs, double tolerance)
{
    if (!std::isfinite(lhs) || !std::isfinite(rhs) || rhs == 0.0)
    {
        return false;
    }
    return std::abs(lhs / rhs - 1.0) < tolerance;
}

// Compares headings modulo 2*pi, so that 0 and 2*pi count as equal
inline void expect_heading_near(double actual,
                                double expected,
                                double heading_tolerance,
                                const char *label)
{
    EXPECT_NEAR(trochoids::WrapToPi(actual - expected), 0.0, heading_tolerance)
        << label << ": got " << actual << " rad, expected " << expected
        << " rad (compared modulo 2*pi)";
}

inline void expect_path_endpoints_match(const std::vector<trochoids::XYZPsiState> &path,
                                        const trochoids::XYZPsiState &start_state,
                                        const trochoids::XYZPsiState &goal_state,
                                        double position_tolerance = 1e-6,
                                        double heading_tolerance = 1e-6)
{
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(path.front().x, start_state.x, position_tolerance);
    EXPECT_NEAR(path.front().y, start_state.y, position_tolerance);
    EXPECT_NEAR(path.front().z, start_state.z, position_tolerance);
    expect_heading_near(path.front().psi, start_state.psi, heading_tolerance, "start psi");

    EXPECT_NEAR(path.back().x, goal_state.x, position_tolerance);
    EXPECT_NEAR(path.back().y, goal_state.y, position_tolerance);
    EXPECT_NEAR(path.back().z, goal_state.z, position_tolerance);
    expect_heading_near(path.back().psi, goal_state.psi, heading_tolerance, "goal psi");
}

inline void expect_monotonic_altitude(const std::vector<trochoids::XYZPsiState> &path,
                                      bool climbing)
{
    ASSERT_FALSE(path.empty());
    for (size_t i = 1; i < path.size(); ++i)
    {
        if (climbing)
        {
            EXPECT_LE(path[i - 1].z, path[i].z + 1e-9);
        }
        else
        {
            EXPECT_GE(path[i - 1].z, path[i].z - 1e-9);
        }
    }
}
}  // namespace trochoids_test

#endif  // TROCHOIDS_TEST_UTILS_H
