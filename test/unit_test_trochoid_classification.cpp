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
#include "trochoids/trochoid_utils.h"
#include <iostream>
#include <random>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <algorithm>

#include "test_utils.h"

class TrochoidTestFixture: public ::testing::Test { 
protected:
    double wind[3];
    Dubins::DubinsStateSpace::DubinsPath dubins_path;
    Dubins::DubinsStateSpace::DubinsPath dubins_path_matrix;
    double desired_speed;
    double max_kappa;
    double big_epsilon = 0.5;

public: 
   TrochoidTestFixture( ) { 
        // initialization code here
        wind[0] = 0;
        wind[1] = 0;
        wind[2] = 0;

        desired_speed = 50;
        max_kappa = 0.1;
   } 
};

class DubinsTestFixture: public ::testing::Test { 
protected:
    double wind[3];
    Dubins::DubinsStateSpace::DubinsPath dubins_path;
    Dubins::DubinsStateSpace::DubinsPath dubins_path_matrix;
    double desired_speed;
    double max_kappa;
    double big_epsilon = 0.5;

public: 
   DubinsTestFixture( ) { 
        // initialization code here
        wind[0] = 0;
        wind[1] = 0;
        wind[2] = 0;

        desired_speed = 50;
        max_kappa = 0.1;
   } 
};

namespace
{
// Compares dubins_matrix() with solving every type, for positions within +/-range
void run_dubins_matrix_random_comparison(int num_cases, int seed, double range = 1000.0)
{
    std::mt19937 gen(seed);
    std::uniform_real_distribution<> disRange(-range, range);
    std::uniform_real_distribution<> kappaRange(0.005, 0.01);
    std::uniform_real_distribution<> disPhi(0.0, 2.0 * M_PI);

    for (int i = 0; i < num_cases; i++)
    {
        const double max_kappa = kappaRange(gen);

        Dubins::DubinsStateSpace::DubinsState start_state = {disRange(gen), disRange(gen), disPhi(gen)};
        Dubins::DubinsStateSpace::DubinsState goal_state = {disRange(gen), disRange(gen), disPhi(gen)};

        Dubins::DubinsStateSpace dubins_path_object(1 / max_kappa);
        Dubins::DubinsStateSpace::DubinsPath dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
        Dubins::DubinsStateSpace::DubinsPath dubins_path = dubins_path_object.dubins(start_state, goal_state);

        const double dubins_matrix_path_length = dubins_path_matrix.length();
        const double dubins_path_length = dubins_path.length();

        if (std::abs(dubins_matrix_path_length - dubins_path_length) > 1e-5)
        {
            std::cout << "Dubins Matrix Path Length: " << dubins_matrix_path_length << std::endl;
            std::cout << "Dubins Path Length: " << dubins_path_length << std::endl;
            std::cout << "Max_Kappa: " << max_kappa << std::endl;
            std::cout << "Start State: " << start_state.x << ", " << start_state.y << ", " << start_state.theta << std::endl;
            std::cout << "Goal State: " << goal_state.x << ", " << goal_state.y << ", " << goal_state.theta << std::endl;
            std::cout << "Dubins Matrix Path Type: "
                      << dubins_path_matrix.type_[0] << ", "
                      << dubins_path_matrix.type_[1] << ", "
                      << dubins_path_matrix.type_[2] << std::endl;
            std::cout << "Dubins Path Type: "
                      << dubins_path.type_[0] << ", "
                      << dubins_path.type_[1] << ", "
                      << dubins_path.type_[2] << std::endl;
        }

        EXPECT_TRUE(std::abs(dubins_matrix_path_length - dubins_path_length) <= 1e-5);
    }
}
}  // namespace


TEST_F(TrochoidTestFixture, wind_trochoid_single)
{

    trochoids::XYZPsiState start_state = {0, 0, 0, 0};
    trochoids::XYZPsiState goal_state = {100, 100, 0, M_PI/6};
    std::vector<trochoids::XYZPsiState> trochoid_path;
    
    double wind[3] = {30, 0, 0};
    
    trochoid_path.clear();
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    EXPECT_TRUE(valid); 
}

// Start and goal are drawn close together, near the limit for a long path.
// A mistake in the table is most likely to show there.
TEST_F(DubinsTestFixture, dubins_matrix_test_random_near_long_path_boundary)
{
    run_dubins_matrix_random_comparison(50000, 1337, 250.0);
}

// Checks switching_signs() against turning circles built from the geometry: the right-turn center
// is a radius to the right of the pose, the left-turn center a radius to the left.
// Don't compare with turn angles: along and across the wind, they round to the wrong side of pi.
namespace trochoids
{
void switching_signs(double radius, double x0, double y0, double yf,
                     double psi_s, double psi_g, double gx_lo, double gx_hi,
                     int &t_rsr, int &q_rsr, int &t_lsl, int &q_lsl);
}

TEST_F(DubinsTestFixture, arc_signs_match_the_turning_circle_geometry)
{
    // side of the line through (cx, cy) at angle psi that (px, py) is on
    auto side = [](double cx, double cy, double px, double py, double psi, double sense) {
        const long double dx = static_cast<long double>(px) - cx;
        const long double dy = static_cast<long double>(py) - cy;
        const long double f = sense * (dx * sinl(psi) - dy * cosl(psi));
        return f < 0.0L ? 1 : (f > 0.0L ? -1 : 0);
    };

    std::mt19937 gen(8088);
    std::uniform_real_distribution<> pos(-15.0, 15.0);
    std::uniform_real_distribution<> kappa(0.05, 2.0);
    std::uniform_real_distribution<> phi(0.0, 2.0 * M_PI);
    const double AXIS[4] = {0.0, M_PI_2, M_PI, 3.0 * M_PI_2};

    int decided = 0, undecided = 0;
    for (int trial = 0; trial < 40000; ++trial)
    {
        const double R = 1.0 / kappa(gen);
        const double x0 = pos(gen), y0 = pos(gen), yf = pos(gen);
        // some headings are exactly along or across the wind
        const double psi_s = (trial % 4 == 0) ? AXIS[(trial / 4) % 4] : phi(gen);
        const double psi_g = (trial % 4 == 1) ? AXIS[(trial / 4) % 4] : phi(gen);
        const double gx_lo = pos(gen) - 40.0;
        const double gx_hi = gx_lo + std::pow(10.0, 3.0 * std::abs(pos(gen)) / 15.0);

        int t_rsr, q_rsr, t_lsl, q_lsl;
        trochoids::switching_signs(R, x0, y0, yf, psi_s, psi_g, gx_lo, gx_hi, t_rsr, q_rsr, t_lsl, q_lsl);

        // the start's right-turn and left-turn centers
        const double rsx = x0 + R * sin(psi_s), rsy = y0 - R * cos(psi_s);
        const double lsx = x0 - R * sin(psi_s), lsy = y0 + R * cos(psi_s);

        const int samples = 64;
        for (int i = 0; i <= samples; ++i)
        {
            const double gx = gx_lo + (gx_hi - gx_lo) * i / samples;
            const double rgx = gx + R * sin(psi_g), rgy = yf - R * cos(psi_g);
            const double lgx = gx - R * sin(psi_g), lgy = yf + R * cos(psi_g);

            const int want_t_rsr = side(rsx, rsy, rgx, rgy, psi_s,  1.0);
            const int want_q_rsr = side(rsx, rsy, rgx, rgy, psi_g, -1.0);
            const int want_t_lsl = side(lsx, lsy, lgx, lgy, psi_s, -1.0);
            const int want_q_lsl = side(lsx, lsy, lgx, lgy, psi_g,  1.0);

            // a sign has to hold at every point of the interval, and 0 is always allowed
            ASSERT_TRUE(t_rsr == 0 || want_t_rsr == 0 || t_rsr == want_t_rsr)
                << "t_rsr trial " << trial << " gx=" << gx << " R=" << R;
            ASSERT_TRUE(q_rsr == 0 || want_q_rsr == 0 || q_rsr == want_q_rsr)
                << "q_rsr trial " << trial << " gx=" << gx << " R=" << R;
            ASSERT_TRUE(t_lsl == 0 || want_t_lsl == 0 || t_lsl == want_t_lsl)
                << "t_lsl trial " << trial << " gx=" << gx << " R=" << R;
            ASSERT_TRUE(q_lsl == 0 || want_q_lsl == 0 || q_lsl == want_q_lsl)
                << "q_lsl trial " << trial << " gx=" << gx << " R=" << R;
        }
        for (int sign : {t_rsr, q_rsr, t_lsl, q_lsl})
        {
            (sign == 0 ? undecided : decided)++;
        }
    }
    // returning 0 everywhere would pass too, so make sure that most signs are decided
    EXPECT_GT(decided, 80000) << "decided " << decided << ", undecided " << undecided;
}

// The quadrants have to be the same over the whole interval they are used for.
// They change right at its ends, so only check in between.
TEST_F(DubinsTestFixture, switching_interval_matches_its_quadrant_pair)
{
    std::mt19937 gen(606060);
    std::uniform_real_distribution<> unit(0.0, 1.0);

    int checked = 0, tail = 0;
    for (int trial = 0; trial < 20000; ++trial)
    {
        const double v = 0.5 + 2.5 * unit(gen);
        const double wind_speed = (0.05 + 0.9 * unit(gen)) * v;
        // some problems have wind along x and the goal exactly level with the start, so yf == y0
        const bool axis = (trial % 4 == 0);
        const double wind_bearing = axis ? 0.0 : 2 * M_PI * unit(gen);
        const double y = -20 + 40 * unit(gen);

        trochoids::Trochoid trochoid;
        trochoid.problem.v = v;
        trochoid.problem.max_kappa = 0.05 + 1.95 * unit(gen);
        trochoid.problem.wind = {wind_speed * cos(wind_bearing), wind_speed * sin(wind_bearing)};
        trochoid.problem.X0 = {-20 + 40 * unit(gen), y, 2 * M_PI * unit(gen)};
        trochoid.problem.Xf = {-20 + 40 * unit(gen), axis ? y : -20 + 40 * unit(gen),
                               2 * M_PI * unit(gen)};
        trochoid.include_BBB = true;
        trochoid.use_dubins_if_low_wind = false;

        if (trochoid.getTrochoid().empty() || !trochoid.last_classification.applied)
        {
            continue;
        }
        const auto &c = trochoid.last_classification;
        ++checked;

        // same trochoidal frame as in getTrochoid()
        const double psi_w = trochoids::WrapTo2Pi(atan2(trochoid.problem.wind[1],
                                                        trochoid.problem.wind[0]));
        const double x0 = trochoid.problem.X0[0] * cos(psi_w) + trochoid.problem.X0[1] * sin(psi_w);
        const double y0 = -trochoid.problem.X0[0] * sin(psi_w) + trochoid.problem.X0[1] * cos(psi_w);
        const double yf = -trochoid.problem.Xf[0] * sin(psi_w) + trochoid.problem.Xf[1] * cos(psi_w);
        const double psi_s = trochoids::WrapTo2Pi(trochoids::WrapTo2Pi(trochoid.problem.X0[2]) - psi_w);
        const double psi_g = trochoids::WrapTo2Pi(trochoids::WrapTo2Pi(trochoid.problem.Xf[2]) - psi_w);

        const bool unbounded = !std::isfinite(c.gx_lo);
        if (unbounded)
        {
            ++tail;
        }

        const int samples = 64;
        for (int i = 1; i < samples; ++i)  // not the ends
        {
            const double t = static_cast<double>(i) / samples;
            // the last interval goes to -infinity, so take steps that keep growing
            const double gx = unbounded ? c.gx_hi - std::pow(10.0, 6.0 * t)
                                        : c.gx_lo + (c.gx_hi - c.gx_lo) * t;
            const double theta = atan2(yf - y0, gx - x0);
            ASSERT_EQ(Dubins::find_quadrant(psi_s - theta), c.a1)
                << "trial " << trial << (unbounded ? " (tail)" : "") << " gx=" << gx
                << " interval=[" << c.gx_lo << ", " << c.gx_hi << "]";
            ASSERT_EQ(Dubins::find_quadrant(psi_g - theta), c.a2)
                << "trial " << trial << (unbounded ? " (tail)" : "") << " gx=" << gx
                << " interval=[" << c.gx_lo << ", " << c.gx_hi << "]";
        }
    }
    EXPECT_GT(checked, 5000);
    EXPECT_GT(tail, 100) << "tail branch never reached; the assertion above proves nothing about it";
}

// switching_cell() and dubins_matrix() hold the same table twice.
// The type that dubins_matrix() picks must be one that switching_cell() keeps.
namespace trochoids
{
std::vector<std::tuple<double, double, double>> switching_cell(int a1, int a2,
                                                               int t_rsr, int q_rsr,
                                                               int t_lsl, int q_lsl);
}

TEST_F(DubinsTestFixture, switching_picker_agrees_with_dubins_matrix)
{
    std::mt19937 gen(24601);
    std::uniform_real_distribution<> pos(-12.0, 12.0);
    std::uniform_real_distribution<> kappa(0.2, 2.0);
    std::uniform_real_distribution<> phi(0.0, 2.0 * M_PI);

    int checked = 0;
    std::map<int, int> cells;
    for (int i = 0; i < 50000; ++i)
    {
        const double max_kappa = kappa(gen);
        const double x0 = pos(gen), y0 = pos(gen);
        const double gx = pos(gen), yf = pos(gen);
        const double psi_s = phi(gen), psi_g = phi(gen);

        const double dist = std::hypot(gx - x0, yf - y0);
        if (dist < 1e-9)
        {
            continue;
        }
        const double th = atan2(yf - y0, gx - x0);
        const double d = dist * max_kappa;
        const double alpha = trochoids::WrapTo2Pi(psi_s - th);
        const double beta = trochoids::WrapTo2Pi(psi_g - th);

        // the table only holds for long paths
        const double ca = cos(alpha), sa = sin(alpha), cb = cos(beta), sb = sin(beta);
        if (d <= std::abs(sa) + std::abs(sb) + std::sqrt(std::max(4.0 - std::pow(ca + cb, 2), 0.0)))
        {
            continue;
        }

        // is each turn longer than pi, from the Dubins formulas
        const double theta_rsr = atan2(ca - cb, d - sa + sb);
        const double theta_lsl = atan2(cb - ca, d + sa - sb);
        const int t_rsr = trochoids::WrapTo2Pi(alpha - theta_rsr) > M_PI ? 1 : -1;
        const int q_rsr = trochoids::WrapTo2Pi(-beta + theta_rsr) > M_PI ? 1 : -1;
        const int t_lsl = trochoids::WrapTo2Pi(-alpha + theta_lsl) > M_PI ? 1 : -1;
        const int q_lsl = trochoids::WrapTo2Pi(beta - theta_lsl) > M_PI ? 1 : -1;

        const int a1 = Dubins::find_quadrant(alpha);
        const int a2 = Dubins::find_quadrant(beta);

        Dubins::DubinsStateSpace space(1.0 / max_kappa);
        const Dubins::DubinsStateSpace::DubinsPath chosen =
            space.dubins_matrix({x0, y0, psi_s}, {gx, yf, psi_g});
        // type_ is 0 for left, 1 for straight, and 2 for right, while del is 1, 0, and -1
        const std::tuple<double, double, double> want(1.0 - chosen.type_[0],
                                                      1.0 - chosen.type_[1],
                                                      1.0 - chosen.type_[2]);

        const std::vector<std::tuple<double, double, double>> del =
            trochoids::switching_cell(a1, a2, t_rsr, q_rsr, t_lsl, q_lsl);

        ASSERT_FALSE(del.empty()) << "cell (" << a1 << "," << a2 << ")";
        EXPECT_NE(std::find(del.begin(), del.end(), want), del.end())
            << "cell (" << a1 << "," << a2 << "): dubins_matrix chose ("
            << std::get<0>(want) << "," << std::get<1>(want) << "," << std::get<2>(want)
            << ") but switching_cell kept " << del.size() << " candidate(s) without it."
            << " d=" << d << " alpha=" << alpha << " beta=" << beta;
        ++checked;
        cells[10 * a1 + a2]++;
    }
    EXPECT_GT(checked, 20000);
    // all 16 cells have to come up
    EXPECT_EQ(cells.size(), 16u);
}

// A sign of 0 is undecided and keeps both choices. Cells (1,4) and (4,1) use two signs in turn:
//   (1,4): LSR if t_rsr is longer than pi, else RSL if q_rsr is, else RSR
//   (4,1): RSL if t_lsl is longer than pi, else LSR if q_lsl is, else LSL
// The other two signs must not matter.
TEST(TrochoidClassification, switching_cell_walks_on_below_an_undecided_test_in_cells_14_and_41)
{
    typedef std::tuple<double, double, double> Type;
    const Type lsl(1, 0, 1), rsl(-1, 0, 1), lsr(1, 0, -1), rsr(-1, 0, -1);
    struct Row
    {
        int first, second;  // signs of the first and second turn
        std::set<Type> kept;
    };
    const Row cell14[] = {
        { 1,  1, {lsr}},       { 1,  0, {lsr}},            { 1, -1, {lsr}},
        {-1,  1, {rsl}},       {-1,  0, {rsl, rsr}},       {-1, -1, {rsr}},
        { 0,  1, {lsr, rsl}},  { 0,  0, {lsr, rsl, rsr}},  { 0, -1, {lsr, rsr}},
    };
    const Row cell41[] = {
        { 1,  1, {rsl}},       { 1,  0, {rsl}},            { 1, -1, {rsl}},
        {-1,  1, {lsr}},       {-1,  0, {lsr, lsl}},       {-1, -1, {lsl}},
        { 0,  1, {rsl, lsr}},  { 0,  0, {rsl, lsr, lsl}},  { 0, -1, {rsl, lsl}},
    };

    for (int other_t = -1; other_t <= 1; ++other_t)
    for (int other_q = -1; other_q <= 1; ++other_q)
    {
        for (const Row &r : cell14)
        {
            const auto kept = trochoids::switching_cell(1, 4, r.first, r.second, other_t, other_q);
            const std::set<Type> got(kept.begin(), kept.end());
            EXPECT_EQ(got, r.kept)
                << "cell 14, t_rsr=" << r.first << " q_rsr=" << r.second
                << " t_lsl=" << other_t << " q_lsl=" << other_q;
            EXPECT_EQ(kept.size(), got.size()) << "cell 14 listed a type twice";
        }
        for (const Row &r : cell41)
        {
            const auto kept = trochoids::switching_cell(4, 1, other_t, other_q, r.first, r.second);
            const std::set<Type> got(kept.begin(), kept.end());
            EXPECT_EQ(got, r.kept)
                << "cell 41, t_lsl=" << r.first << " q_lsl=" << r.second
                << " t_rsr=" << other_t << " q_rsr=" << other_q;
            EXPECT_EQ(kept.size(), got.size()) << "cell 41 listed a type twice";
        }
    }
}

// With an undecided sign, every cell must keep what it keeps for 1 and for -1, taken together.
TEST(TrochoidClassification, switching_cell_keeps_both_branches_of_an_undecided_test)
{
    typedef std::tuple<double, double, double> Type;
    for (int a1 = 1; a1 <= 4; ++a1)
    for (int a2 = 1; a2 <= 4; ++a2)
    for (int code = 0; code < 81; ++code)
    {
        // signs -1, 0, or 1 for t_rsr, q_rsr, t_lsl, q_lsl
        int sign[4];
        for (int k = 0, c = code; k < 4; ++k, c /= 3)
        {
            sign[k] = c % 3 - 1;
        }
        const auto kept = trochoids::switching_cell(a1, a2, sign[0], sign[1], sign[2], sign[3]);
        const std::set<Type> got(kept.begin(), kept.end());
        EXPECT_EQ(got.size(), kept.size()) << "cell " << a1 << a2 << " listed a type twice";

        std::set<Type> want;
        for (int bits = 0; bits < 16; ++bits)
        {
            int decided[4];
            bool consistent = true;
            for (int k = 0; k < 4; ++k)
            {
                decided[k] = ((bits >> k) & 1) ? 1 : -1;
                consistent = consistent && (sign[k] == 0 || sign[k] == decided[k]);
            }
            if (consistent)
            {
                const auto branch = trochoids::switching_cell(a1, a2, decided[0], decided[1],
                                                              decided[2], decided[3]);
                want.insert(branch.begin(), branch.end());
            }
        }
        EXPECT_EQ(got, want) << "cell " << a1 << a2 << ", t_rsr=" << sign[0]
                             << " q_rsr=" << sign[1] << " t_lsl=" << sign[2] << " q_lsl=" << sign[3];
    }
}

TEST_F(DubinsTestFixture, failure_case_dubins_matrix)
{
    // d = 5.5483172346109235
    // alpha = 0.27289972912311261
    // beta = 3.1388400363026987
    // a_1_2
    // LSR best

    trochoids::XYZPsiState start_state = {-661.176239, 236.542484, 0, 0.330952};
    trochoids::XYZPsiState goal_state = {-67.757473, 271.030542, 0, -3.086293};

    Dubins::DubinsStateSpace::DubinsState start_n = {start_state.x, start_state.y, start_state.psi};
    Dubins::DubinsStateSpace::DubinsState goal_n = {goal_state.x, goal_state.y, goal_state.psi};

    desired_speed = 50;
    max_kappa = 0.009334; // RADIUS = 107.14

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_n, goal_n);
    dubins_path = dubins_path_object.dubins(start_n, goal_n);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
}

TEST_F(DubinsTestFixture, failure_case_dubins_matrix2)
{
    // d = 4.3796238531375771
    // alpha = 3.1557258885631878
    // beta = 5.8465128885631881
    // a_3_4
    // RSL

    Dubins::DubinsStateSpace::DubinsState start_n = {707.809344, -865.235911, -0.194369};
    Dubins::DubinsStateSpace::DubinsState goal_n = {209.058309, -759.711596, 2.496418};
    
    desired_speed = 50;
    max_kappa = 0.008591; // RADIUS = 116.40

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_n, goal_n);
    dubins_path = dubins_path_object.dubins(start_n, goal_n);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
}

TEST_F(DubinsTestFixture, failure_case_dubins_matrix3)
{
    double d = 283.768; 
    double alpha = 0;
    double beta = 0.0100429;

    max_kappa = 0.068106897435311786; // 14.68

    Dubins::DubinsStateSpace::DubinsState start_state = {0,0, alpha};
    Dubins::DubinsStateSpace::DubinsState goal_state = {d*(1/max_kappa), 0, beta};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);
    
    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
}   

TEST_F(DubinsTestFixture, failure_case_dubins_matrix4)
{
    double d = 146.718732682216; 
    double alpha = 0;
    double beta = 0.0060383633327356634;

    max_kappa = 0.068106897435311786;

    Dubins::DubinsStateSpace::DubinsState start_state = {528.31640768858404,-229.49382213258539, 2.3532546119395792};
    Dubins::DubinsStateSpace::DubinsState goal_state = {-990.47782251535614, 1298.2569051412538, 2.3592929752723149};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
}   

TEST_F(DubinsTestFixture, failure_case_dubins_four_r1_1)
{
    /*
    Dubins Matrix Path Length: 8.26153
    Dubins Path Length: 8.07563
    Max_Kappa: 0.00572078
    Start State: -51.074, -287.227, 0.888931
    Goal State: -607.936, -471.39, 1.94105
    Dubins Matrix Path Type: 2, 1, 2
    Dubins Path Type: 2, 0, 2
    */
    max_kappa = 0.00572078;

    Dubins::DubinsStateSpace::DubinsState start_state = {-51.074, -287.227, 0.888931};
    Dubins::DubinsStateSpace::DubinsState goal_state = {-607.936, -471.39, 1.94105};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
} 

TEST_F(DubinsTestFixture, failure_case_dubins_four_r1_2)
{
    /*
    Dubins Matrix Path Length: 1.79769e+308
    Dubins Path Length: 6.60756
    Max_Kappa: 0.00982667
    Start State: -347.852, 202.189, 3.46437
    Goal State: -505.575, 148.801, 0.333584
    Dubins Matrix Path Type: 0, 1, 0
    Dubins Path Type: 2, 0, 2
    */
    max_kappa = 0.00982667;

    Dubins::DubinsStateSpace::DubinsState start_state = {-347.852, 202.189, 3.46437};
    Dubins::DubinsStateSpace::DubinsState goal_state = {-505.575, 148.801, 0.333584};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
} 

TEST_F(DubinsTestFixture, dubins_a12)
{
    max_kappa = 0.01;

    Dubins::DubinsStateSpace::DubinsState start_state = {0, 0, 0.5};
    Dubins::DubinsStateSpace::DubinsState goal_state = {800, 0, 2.4};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
} 

TEST_F(DubinsTestFixture, dubins_a22)
{
    max_kappa = 0.01;

    Dubins::DubinsStateSpace::DubinsState start_state = {0, 0, 2.8};
    Dubins::DubinsStateSpace::DubinsState goal_state = {800, 0, 2.4};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
} 

TEST_F(DubinsTestFixture, dubins_a22_equal_alpha_beta)
{
    max_kappa = 0.01;

    Dubins::DubinsStateSpace::DubinsState start_state = {0, 0, 2.4};
    Dubins::DubinsStateSpace::DubinsState goal_state = {800, 0, 2.4};

    Dubins::DubinsStateSpace dubins_path_object(1/max_kappa);

    dubins_path_matrix = dubins_path_object.dubins_matrix(start_state, goal_state);
    dubins_path = dubins_path_object.dubins(start_state, goal_state);

    double dubins_matrix_path_length = dubins_path_matrix.length();
    double dubins_path_length = dubins_path.length();

    EXPECT_TRUE(abs(dubins_matrix_path_length - dubins_path_length) < 1e-5);
} 

TEST_F(TrochoidTestFixture, failure_case1)
{
    trochoids::XYZPsiState start_state = {-196.653, 837.578, 0, 1.06121};
    trochoids::XYZPsiState goal_state = {-19.2448, -424.688, 0, -2.01684};
    std::vector<trochoids::XYZPsiState> trochoid_path;
    
    wind[0] = -2.77071;
    wind[1] = -23.9548;
    
    desired_speed = 50;
    max_kappa = 0.0746302;

    trochoid_path.clear();
    bool valid = trochoids::get_trochoid_path(start_state, goal_state, trochoid_path, wind, desired_speed, max_kappa);
    EXPECT_TRUE(valid); 
}


// With equal start and goal headings, LSL and RSR take the same time.
// Rounding must not decide which one is returned.

namespace
{
trochoids::Trochoid tie_problem(double x, double y)
{
    trochoids::Trochoid t;
    t.problem.wind = {5.0, 5.0};
    t.problem.max_kappa = 0.5;
    t.problem.v = 50.0;
    t.problem.X0 = {0.0, 0.0, 0.0};
    t.problem.Xf = {x, y, 0.0};
    t.use_trochoid_classification = true;
    t.include_BBB = false;
    return t;
}
}  // namespace

TEST(TrochoidTypeTies, equal_headings_tie_is_reported_not_silently_resolved)
{
    // a goal where LSL and RSR are the two best types
    trochoids::Trochoid t = tie_problem(-8.0, 2.0);
    trochoids::Path path = t.getTrochoid();

    ASSERT_FALSE(path.empty());
    ASSERT_TRUE(std::isfinite(t.best_time));
    EXPECT_TRUE(t.best_case_tied)
        << "best=" << trochoids::Trochoid::case_name(t.best_case)
        << " runner_up=" << trochoids::Trochoid::case_name(t.runner_up_case);

    ASSERT_TRUE(std::isfinite(t.runner_up_time));
    const double margin = (t.runner_up_time - t.best_time) / t.best_time;
    EXPECT_LT(std::abs(margin), 1e-12) << "margin was " << margin;

    const std::string best = trochoids::Trochoid::case_name(t.best_case);
    const std::string runner = trochoids::Trochoid::case_name(t.runner_up_case);
    EXPECT_TRUE((best == "LSL" && runner == "RSR") || (best == "RSR" && runner == "LSL"))
        << best << " / " << runner;
}

TEST(TrochoidTypeTies, tied_winner_does_not_depend_on_candidate_order)
{
    // Classification changes the order of the types. A tie must go to the same type in any order.
    int ties = 0;
    for (double y = -6.0; y <= 6.0; y += 1.5)
    {
        trochoids::Trochoid classified = tie_problem(-8.0, y);
        classified.use_trochoid_classification = true;
        classified.getTrochoid();

        trochoids::Trochoid exhaustive = tie_problem(-8.0, y);
        exhaustive.use_trochoid_classification = false;
        exhaustive.getTrochoid();

        if (!classified.best_case_tied)
            continue;
        ++ties;
        EXPECT_EQ(trochoids::Trochoid::case_name(classified.best_case),
                  trochoids::Trochoid::case_name(exhaustive.best_case))
            << "at y=" << y << " the tie resolved differently for the two candidate orders";
    }
    EXPECT_EQ(ties, 6);
}

TEST(TrochoidTypeTies, equal_heading_type_map_has_no_speckle)
{
    // A point whose best type differs from all four neighbors is a tie decided by rounding.
    // Only a few can be real, where two regions meet.
    const int n = 80;
    const double lo = -15.0, hi = 15.0;
    std::vector<std::string> type(n * n);
    int solved = 0;

    for (int a = 0; a < n; ++a)
    {
        for (int b = 0; b < n; ++b)
        {
            const double x = lo + (hi - lo) * a / (n - 1);
            const double y = lo + (hi - lo) * b / (n - 1);
            trochoids::Trochoid t = tie_problem(x, y);
            solved += !t.getTrochoid().empty();
            type[a * n + b] = trochoids::Trochoid::case_name(t.best_case);
        }
    }

    EXPECT_EQ(solved, n * n);

    long isolated = 0;
    const long interior = static_cast<long>(n - 2) * (n - 2);
    for (int a = 1; a < n - 1; ++a)
    {
        for (int b = 1; b < n - 1; ++b)
        {
            const std::string &here = type[a * n + b];
            const int nb[4] = {(a - 1) * n + b, (a + 1) * n + b, a * n + b - 1, a * n + b + 1};
            bool alone = true;
            for (int k = 0; k < 4; ++k)
                if (type[nb[k]] == here) alone = false;
            if (alone) ++isolated;
        }
    }
    const double rate = static_cast<double>(isolated) / interior;
    EXPECT_LT(rate, 1e-3) << isolated << " of " << interior
                          << " interior points disagree with all four neighbors";
}


// A sample of the derivative can land exactly on a turning point, and then shows no sign change.
// The roots on either side of it must still be found.
TEST(TrochoidMonotoneBracket, turning_point_on_a_sample_does_not_lose_the_root_pair)
{
    // At both goals, a sample lands on a turning point of LSR.
    // Other root finders gave the same times.
    const double goals[][3] = {{4.666666666666667, 8.666666666666667, 0.199367179099},  // x, y, s
                               {9.0, 13.0, 0.291367044247}};
    for (const auto &goal : goals)
    {
        trochoids::Trochoid t;
        t.problem.wind = {5.0, 5.0};
        t.problem.max_kappa = 0.5;
        t.problem.v = 50.0;
        t.problem.X0 = {0.0, 0.0, 0.0};
        t.problem.Xf = {goal[0], goal[1], 0.0};
        t.use_trochoid_classification = false;
        t.include_BBB = false;
        EXPECT_FALSE(t.getTrochoid().empty());
        EXPECT_NEAR(t.best_time, goal[2], 1e-9 * goal[2]) << goal[0] << ", " << goal[1];
    }
}


// Both headings point along the line to the goal, so the path is straight.
// Rounding in the Dubins formulas must not add two full turns.
TEST(DubinsDegenerate, straight_line_configuration_does_not_gain_full_turns)
{
    const double rho = 2.0;
    Dubins::DubinsStateSpace space(rho);

    int checked = 0;
    for (double psi = 0.0; psi < 2.0 * M_PI; psi += M_PI / 8.0)
    {
        for (int i = 1; i <= 2000; ++i)
        {
            const double d = 0.004 * i;   // d*d is exact for some of these, and rounded for others
            Dubins::DubinsStateSpace::DubinsState start = {0.0, 0.0, psi};
            Dubins::DubinsStateSpace::DubinsState goal = {d * cos(psi), d * sin(psi), psi};

            const double matrix = space.dubins_matrix(start, goal).length();
            const double exhaustive = space.dubins(start, goal).length();
            ASSERT_TRUE(std::isfinite(matrix)) << "psi=" << psi << " d=" << d;
            ++checked;

            // length() is in turn radii
            EXPECT_NEAR(matrix, d / rho, 1e-9)
                << "psi=" << psi << " d=" << d << " gained "
                << (matrix - d / rho) / (2.0 * M_PI) << " full turns";
            EXPECT_NEAR(matrix, exhaustive, 1e-9 * std::max(1.0, exhaustive))
                << "psi=" << psi << " d=" << d;
        }
    }
    EXPECT_GT(checked, 30000);
}

TEST(TrochoidClassification, classified_never_returns_a_longer_path_than_exhaustive)
{
    // Classification must never drop the best type.
    // Keep the grid at 151 points: the hard goals lie on thin lines that most other grids miss.
    const int n = 151;
    const double lo = -15.0, hi = 15.0;

    long compared = 0, worse = 0;
    double worst = 0.0, worst_x = 0.0, worst_y = 0.0;
    for (int a = 0; a < n; ++a)
    {
        for (int b = 0; b < n; ++b)
        {
            const double x = lo + (hi - lo) * a / (n - 1);
            const double y = lo + (hi - lo) * b / (n - 1);

            double duration[2];
            for (int c = 0; c < 2; ++c)
            {
                trochoids::Trochoid t;
                t.problem.wind = {5.0, 5.0};
                t.problem.max_kappa = 0.5;
                t.problem.v = 50.0;
                t.problem.X0 = {0.0, 0.0, 0.0};
                t.problem.Xf = {x, y, 0.0};
                t.use_trochoid_classification = (c == 0);
                t.include_BBB = false;
                t.getTrochoid();
                duration[c] = t.best_time;
            }
            if (!std::isfinite(duration[0]) || !std::isfinite(duration[1]) || duration[1] <= 0.0)
                continue;
            ++compared;

            const double excess = (duration[0] - duration[1]) / duration[1];
            if (excess > 1e-9)
            {
                ++worse;
                if (excess > worst) { worst = excess; worst_x = x; worst_y = y; }
            }
        }
    }
    EXPECT_EQ(compared, n * n);
    EXPECT_EQ(worse, 0) << "worst excess " << worst << " at (" << worst_x << ", " << worst_y << ")";
}

// A heading along the wind, with the start and goal turning circles level. Two path types are then
// the same path, so the switching function has no sign and both types have to stay. Rounding must
// not pick one of them.
TEST(TrochoidClassification, level_center_track_on_a_wind_aligned_heading_is_undecided)
{
    const double inf = std::numeric_limits<double>::infinity();
    // headings along the wind, exactly and one rounding step away, and the exact cosine of each
    struct Axis { double psi; double cos_axis; };
    const Axis AXES[] = {
        {0.0, 1.0},
        {M_PI, -1.0},
        {std::nextafter(M_PI, 0.0), -1.0},
        {std::nextafter(M_PI, 7.0), -1.0},
        {std::nextafter(2.0 * M_PI, 0.0), 1.0},
    };
    struct Frame { double R, x0, y0; };
    const Frame FRAMES[] = {{70.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.5, 13.7, -420.3},
                            {111.11, -3.0e3, 2.9e4}};

    // the switching line is horizontal here, so only the heights of the two centers count
    auto side = [](double start_center_y, double goal_center_y, double cos_axis, double sense) {
        const long double f = -sense * (static_cast<long double>(goal_center_y) - start_center_y)
                              * cos_axis;
        return f < 0.0L ? 1 : -1;
    };

    int on_track = 0, off_track = 0;
    for (const Frame &frame : FRAMES)
    for (const Axis &axis : AXES)
    for (int which = 0; which < 2; ++which)       // 0: the goal heading is along the wind
    for (int step = 0; step < 48; ++step)         // the other heading, every 7.5 degrees
    for (int level = 0; level < 2; ++level)       // 0: left-turn centers level, 1: right
    {
        const double R = frame.R, x0 = frame.x0, y0 = frame.y0;
        const double other = step * M_PI / 24.0;
        const double psi_s = which == 0 ? other : axis.psi;
        const double psi_g = which == 0 ? axis.psi : other;
        const double turn = level == 0 ? 1.0 : -1.0;
        const double track = y0 + turn * R * cos(psi_s) - turn * R * cos(psi_g);

        const double INTERVALS[][2] = {
            {-inf, x0 - 4.0 * R}, {-inf, x0 + 3.0 * R}, {x0 - 12.0 * R, x0 - 5.0 * R},
            {x0 + 5.0 * R, x0 + 9.0 * R}, {-1.2e17, x0 - 5.0 * R},
        };
        // the first five keep the centers level within the solver's tolerance, the others don't
        const double LIFTS[] = {0.0, 1e-13, -1e-13, 1e-9, -1e-9,
                                1e-5, -1e-5, 0.25 * R, -0.25 * R};
        for (const auto &interval : INTERVALS)
        for (double lift : LIFTS)
        {
            const double yf = track + lift;
            int t_rsr, q_rsr, t_lsl, q_lsl;
            trochoids::switching_signs(R, x0, y0, yf, psi_s, psi_g, interval[0], interval[1],
                                       t_rsr, q_rsr, t_lsl, q_lsl);
            // the sign that uses the heading along the wind
            const int verdict = which == 0 ? (level == 0 ? q_lsl : q_rsr)
                                           : (level == 0 ? t_lsl : t_rsr);
            const double sense = which == 0 ? (level == 0 ? 1.0 : -1.0)
                                            : (level == 0 ? -1.0 : 1.0);
            const std::string where = std::string(which == 0 ? "q_" : "t_")
                + (level == 0 ? "lsl" : "rsr") + " psi_s=" + std::to_string(psi_s)
                + " psi_g=" + std::to_string(psi_g) + " R=" + std::to_string(R)
                + " interval=[" + std::to_string(interval[0]) + ", "
                + std::to_string(interval[1]) + "] lift=" + std::to_string(lift);

            if (std::abs(lift) < 1e-7)
            {
                ++on_track;
                EXPECT_EQ(verdict, 0) << where << ": the goal center is on the switching line";
                continue;
            }
            // if the centers are not level, the sign is the same everywhere and has to be decided
            ++off_track;
            const double start_center_y = y0 + turn * R * cos(psi_s);
            const double goal_center_y = yf + turn * R * cos(psi_g);
            EXPECT_EQ(verdict, side(start_center_y, goal_center_y, axis.cos_axis, sense)) << where;
        }
    }
    EXPECT_EQ(on_track, 4 * 5 * 2 * 48 * 2 * 5 * 5);
    EXPECT_EQ(off_track, 4 * 5 * 2 * 48 * 2 * 5 * 4);
}

namespace
{
struct LevelTrackOutcome
{
    double shipped, whole_cell, exhaustive;
    std::string shipped_case, exhaustive_case;
};

// Arrival times with the default options, without the switching functions, and solving every type.
// The goal and headings are given for wind along x, then everything is rotated to wind_bearing.
LevelTrackOutcome solve_level_track_case(double psi_s, double psi_g, double gx, double gy,
                                         double wind_bearing)
{
    trochoids::Trochoid base;
    base.problem.v = 20.0;
    base.problem.max_kappa = 1.0 / 70.0;
    base.problem.wind = {12.0 * cos(wind_bearing), 12.0 * sin(wind_bearing)};
    base.problem.X0 = {0.0, 0.0, psi_s + wind_bearing};
    base.problem.Xf = {gx * cos(wind_bearing) - gy * sin(wind_bearing),
                       gx * sin(wind_bearing) + gy * cos(wind_bearing), psi_g + wind_bearing};
    base.include_BBB = true;
    base.use_dubins_if_low_wind = false;

    trochoids::Trochoid shipped = base;
    trochoids::Trochoid whole_cell = base;
    whole_cell.use_switching_functions = false;
    trochoids::Trochoid exhaustive = base;
    exhaustive.use_trochoid_classification = false;
    shipped.getTrochoid();
    whole_cell.getTrochoid();
    exhaustive.getTrochoid();
    return {shipped.best_time, whole_cell.best_time, exhaustive.best_time,
            trochoids::Trochoid::case_name(shipped.best_case),
            trochoids::Trochoid::case_name(exhaustive.best_case)};
}
}  // namespace

// Start heading downwind, goal heading upwind, and the goal 4R upwind and 2R across.
// The best path is half a turn and a straight, which is LSL with a last turn of zero length.
TEST(TrochoidClassification, switching_functions_keep_lsl_on_the_level_center_track)
{
    const double R = 70.0;
    const LevelTrackOutcome aligned = solve_level_track_case(0.0, M_PI, -4.0 * R, 2.0 * R, 0.0);
    EXPECT_NEAR(aligned.exhaustive, 62.4889, 1e-3);
    EXPECT_EQ(aligned.exhaustive_case, "LSL");
    EXPECT_NEAR(aligned.shipped, aligned.exhaustive, 1e-7 * aligned.exhaustive)
        << "shipped " << aligned.shipped_case << ", exhaustive " << aligned.exhaustive_case;

    const LevelTrackOutcome rotated = solve_level_track_case(0.0, M_PI, -4.0 * R, 2.0 * R, M_PI / 6.0);
    EXPECT_NEAR(rotated.shipped, rotated.whole_cell, 1e-9 * rotated.whole_cell)
        << "shipped " << rotated.shipped_case;
}

// More goals with the turning circles level, for a start or a goal heading straight upwind
TEST(TrochoidClassification, switching_functions_match_exhaustive_along_level_center_tracks)
{
    const double R = 70.0;
    const double OTHER_DEG[] = {0.0, 60.0, 90.0, 120.0, 300.0, 240.0, 270.0, 37.0};

    int compared = 0;
    for (int mirror = 0; mirror < 2; ++mirror)     // 1: the start heading is upwind
    for (double other_deg : OTHER_DEG)
    for (double turn : {1.0, -1.0})                // left-turn, then right-turn centers level
    for (int ix = -48; ix <= -16; ++ix)            // goal 12R to 4R upwind, every R/4
    {
        const double other = other_deg * M_PI / 180.0;
        const double psi_s = mirror ? M_PI : other;
        const double psi_g = mirror ? other : M_PI;
        const double gy = turn * R * cos(psi_s) - turn * R * cos(psi_g);
        const LevelTrackOutcome r = solve_level_track_case(psi_s, psi_g, 0.25 * R * ix, gy, 0.0);
        ASSERT_TRUE(std::isfinite(r.shipped) && std::isfinite(r.whole_cell)
                    && std::isfinite(r.exhaustive));
        ++compared;
        const std::string where = "psi_s " + std::to_string(psi_s) + " psi_g "
            + std::to_string(psi_g) + " goal (" + std::to_string(0.25 * ix) + "R, "
            + std::to_string(gy / R) + "R): shipped " + r.shipped_case + ", exhaustive "
            + r.exhaustive_case;

        EXPECT_NEAR(r.shipped, r.whole_cell, 1e-9 * r.whole_cell) << where;
        EXPECT_NEAR(r.whole_cell, r.exhaustive, 1e-7 * r.exhaustive) << where;
    }
    EXPECT_EQ(compared, 2 * 8 * 2 * 33);
}

// The same with the goal moved by less than the solver's tolerance, in four wind directions
TEST(TrochoidClassification, switching_functions_match_whole_cell_on_and_near_level_tracks)
{
    const double R = 70.0;
    const double OTHER_DEG[] = {0.0, 60.0, 90.0, 120.0, 300.0, 240.0, 270.0, 37.0};
    const double BEARING_DEG[] = {0.0, 30.0, 77.0, 215.0};
    const double LIFTS[] = {0.0, 1e-13, -1e-13, 1e-11, -1e-11, 1e-9, -1e-9};

    for (double bearing_deg : BEARING_DEG)
    for (int mirror = 0; mirror < 2; ++mirror)
    for (double other_deg : OTHER_DEG)
    for (double turn : {1.0, -1.0})
    for (double lift : LIFTS)
    for (int ix = -48; ix <= -16; ix += 2)
    {
        const double other = other_deg * M_PI / 180.0;
        const double psi_s = mirror ? M_PI : other;
        const double psi_g = mirror ? other : M_PI;
        const double gy = turn * R * cos(psi_s) - turn * R * cos(psi_g) + lift;
        const LevelTrackOutcome r = solve_level_track_case(psi_s, psi_g, 0.25 * R * ix, gy,
                                                           bearing_deg * M_PI / 180.0);
        ASSERT_TRUE(std::isfinite(r.shipped) && std::isfinite(r.whole_cell)
                    && std::isfinite(r.exhaustive));
        EXPECT_NEAR(r.shipped, r.whole_cell, 1e-9 * r.whole_cell)
            << "wind bearing " << bearing_deg << " psi_s " << psi_s << " psi_g " << psi_g
            << " goal (" << 0.25 * ix << "R, " << gy / R << "R) lift " << lift
            << ": shipped " << r.shipped_case;
        EXPECT_NEAR(r.whole_cell, r.exhaustive, 1e-7 * r.exhaustive)
            << "wind bearing " << bearing_deg << " psi_s " << psi_s << " psi_g " << psi_g
            << " goal (" << 0.25 * ix << "R, " << gy / R << "R) lift " << lift
            << ": shipped " << r.shipped_case << ", exhaustive " << r.exhaustive_case;
    }
}

// Tests with the goal straight ahead when the first turn ends, so the last turn has zero length.
// Rounding must not drop that path and leave one with a full extra turn.

namespace
{
struct ThreeLists
{
    double time[3];
    std::string type[3];
};

// Solves one problem with the default options, without the switching functions, and with every type
ThreeLists solve_three_lists(const std::vector<double> &start, const std::vector<double> &goal)
{
    ThreeLists out;
    for (int list = 0; list < 3; ++list)
    {
        trochoids::Trochoid t;
        t.problem.v = 20.0;
        t.problem.max_kappa = 1.0 / 70.0;
        t.problem.wind = {12.0, 0.0};
        t.problem.X0 = start;
        t.problem.Xf = goal;
        t.include_BBB = true;
        t.use_dubins_if_low_wind = false;
        t.use_switching_functions = (list == 0);
        t.use_trochoid_classification = (list < 2);
        t.getTrochoid();
        out.time[list] = t.best_time;
        out.type[list] = trochoids::Trochoid::case_name(t.best_case);
    }
    return out;
}
const char *const LIST_NAME[3] = {"shipped", "whole cell", "exhaustive"};
}  // namespace

// The best path is one turn to face upwind and a straight, so its time is known exactly.
TEST(TrochoidZeroLengthTurn, level_center_reproductions_return_the_optimum)
{
    const double R = 70.0, v = 20.0, vw = 12.0, w = v / R;

    // start downwind, goal upwind: half a turn left ends 2R across
    {
        const double turn = M_PI / w;
        const double optimum = turn + (4.0 * R + vw * turn) / (v - vw);
        EXPECT_NEAR(optimum, 62.4889, 1e-4);
        for (double offset : {0.0, -1e-12, 1e-12, -1e-9, 1e-9})
        {
            const ThreeLists r = solve_three_lists({0.0, 0.0, 0.0},
                                                   {-4.0 * R, 2.0 * R + offset, M_PI});
            for (int list = 0; list < 3; ++list)
            {
                EXPECT_NEAR(r.time[list], optimum, 1e-6)
                    << LIST_NAME[list] << " returned " << r.type[list] << " at offset " << offset;
            }
        }
    }

    // Start at 300 degrees, goal upwind: a third of a turn right ends 1.5R lower.
    // Rounding in cos() differs between machines, so also try the doubles next to it.
    {
        const double psi_s = 300.0 * M_PI / 180.0;
        const double turn = (2.0 * M_PI / 3.0) / w;
        const double x_after_turn = R * sin(psi_s) + vw * turn;
        const double optimum = turn + (12.0 * R + x_after_turn) / (v - vw);
        EXPECT_NEAR(optimum, 115.7482, 1e-4);

        std::vector<double> goal_y = {-(1.0 + cos(psi_s)) * R};
        double below = -1.5 * R, above = -1.5 * R;
        for (int ulp = 0; ulp < 4; ++ulp)
        {
            goal_y.push_back(below);
            goal_y.push_back(above);
            below = std::nextafter(below, -2.0 * R);
            above = std::nextafter(above, 0.0);
        }
        for (double gy : goal_y)
        {
            const ThreeLists r = solve_three_lists({0.0, 0.0, psi_s}, {-12.0 * R, gy, M_PI});
            for (int list = 0; list < 3; ++list)
            {
                EXPECT_NEAR(r.time[list], optimum, 1e-6)
                    << LIST_NAME[list] << " returned " << r.type[list] << " at goal y + 1.5R = "
                    << gy + 1.5 * R;
            }
        }
    }
}

// Each goal is where a built path ends: turn and straight, straight and turn, or only a straight.
// The solver must not return a slower path than the built one.
TEST(TrochoidZeroLengthTurn, a_path_built_with_a_zero_length_turn_is_never_beaten_by_its_own_goal)
{
    const double R = 70.0, v = 20.0, vw = 12.0, w = v / R, t_2pi = 2.0 * M_PI / w;
    const char *const KIND[3] = {"turn then straight", "straight then turn", "straight"};
    const char *const SOLVE[3] = {"shipped", "whole cell", "exhaustive"};

    int built = 0;
    for (double wind_deg : {0.0, 30.0, 77.0, 215.0})
    for (int heading = 0; heading < 36; heading += 3)
    for (int offset = 0; offset < 2; ++offset)     // a round heading, then one that is not
    for (int kind = 0; kind < 3; ++kind)
    for (double sense : {1.0, -1.0})
    for (int it : {1, 3, 5, 7, 9})                 // the turn, in tenths of a full turn
    for (int is : {1, 3, 5, 8, 12})                // the straight, in turn radii at airspeed
    {
        if (kind == 2 && (it != 1 || sense < 0.0))
            continue;
        const double wind_bearing = wind_deg * M_PI / 180.0;
        const double wx = vw * cos(wind_bearing), wy = vw * sin(wind_bearing);
        const double psi_0 = heading * M_PI / 18.0 + (offset ? 0.3137 : 0.0);
        const double turn = kind == 2 ? 0.0 : 0.1 * it * t_2pi;
        const double straight = is * R / v;

        double x = 0.0, y = 0.0, psi = psi_0;
        auto fly_turn = [&](double t) {
            x += (v / (sense * w)) * (sin(psi + sense * w * t) - sin(psi)) + wx * t;
            y += -(v / (sense * w)) * (cos(psi + sense * w * t) - cos(psi)) + wy * t;
            psi += sense * w * t;
        };
        auto fly_straight = [&](double t) {
            x += (v * cos(psi) + wx) * t;
            y += (v * sin(psi) + wy) * t;
        };
        if (kind == 0) { fly_turn(turn); fly_straight(straight); }
        else if (kind == 1) { fly_straight(straight); fly_turn(turn); }
        else { fly_straight(straight); }
        ++built;

        for (int solve = 0; solve < 3; ++solve)
        {
            trochoids::Trochoid t;
            t.problem.v = v;
            t.problem.max_kappa = 1.0 / R;
            t.problem.wind = {wx, wy};
            t.problem.X0 = {0.0, 0.0, psi_0};
            t.problem.Xf = {x, y, psi};
            t.include_BBB = true;
            t.use_dubins_if_low_wind = false;
            t.use_switching_functions = (solve == 0);
            t.use_trochoid_classification = (solve < 2);
            t.getTrochoid();
            EXPECT_LE(t.best_time, turn + straight + 1e-6)
                << KIND[kind] << ", " << SOLVE[solve] << " returned "
                << trochoids::Trochoid::case_name(t.best_case) << ": wind bearing " << wind_deg
                << " start heading " << psi_0 << " sense " << sense << " turn " << turn
                << " s, straight " << straight << " s";
        }
    }
    EXPECT_EQ(built, 4 * 12 * 2 * (2 * 2 * 25 + 5));
}

// A heading almost exactly along the wind has a decision point extremely far away.
// Rounding there must not put the heading in the wrong quadrant.
// Heading 210 degrees in wind at 30 degrees is straight upwind, but 210 - 30 rounds to above pi.
TEST(TrochoidClassification, start_heading_an_ulp_off_the_wind_axis_keeps_the_optimal_type)
{
    const double R = 70.0, v = 20.0, vw = 12.0, w = v / R;
    const double wind_bearing = M_PI / 6.0, psi_0 = 21.0 * M_PI / 18.0;
    const double wx = vw * cos(wind_bearing), wy = vw * sin(wind_bearing);
    const double turn = 0.1 * 2.0 * M_PI / w, straight = 5.0 * R / v;
    const double psi = psi_0 + w * turn;
    const double x = (v / w) * (sin(psi) - sin(psi_0)) + wx * turn + (v * cos(psi) + wx) * straight;
    const double y = -(v / w) * (cos(psi) - cos(psi_0)) + wy * turn + (v * sin(psi) + wy) * straight;

    // a heading 1e-9 away has no such rounding, and must give the same quadrants
    int a1_clear = 0, a2_clear = 0;
    for (double nudge : {-1e-9, 0.0})
    {
        trochoids::Trochoid t;
        t.problem.v = v;
        t.problem.max_kappa = 1.0 / R;
        t.problem.wind = {wx, wy};
        t.problem.X0 = {0.0, 0.0, psi_0 + nudge};
        t.problem.Xf = {x, y, psi};
        t.include_BBB = true;
        t.use_dubins_if_low_wind = false;
        t.getTrochoid();
        ASSERT_TRUE(t.last_classification.applied);
        if (nudge != 0.0)
        {
            a1_clear = t.last_classification.a1;
            a2_clear = t.last_classification.a2;
            continue;
        }
        EXPECT_LE(t.best_time, turn + straight + 1e-6)
            << "returned " << trochoids::Trochoid::case_name(t.best_case);
        EXPECT_EQ(t.last_classification.a1, a1_clear);
        EXPECT_EQ(t.last_classification.a2, a2_clear);
    }
    EXPECT_EQ(a1_clear, 4);
}

namespace
{
struct GridVerdict
{
    long goals = 0, classified = 0, slower = 0;   // goals: solved both ways
    double worst = 1.0;
    std::map<std::pair<int, int>, long> cells;   // quadrant pairs of the slower ones

    std::string describe() const
    {
        std::ostringstream out;
        out << slower << " of " << goals << " goals slower than the exhaustive list, worst ratio "
            << worst << "; cells";
        for (const auto &b : cells)
            out << " (" << b.first.first << "," << b.first.second << ") x" << b.second;
        return out.str();
    }
};

// Compares the default options with solving every type, over a grid of goals out to 12R. heading is
// the start's or the goal's, and the other one takes ten values at each goal.
GridVerdict shipped_against_exhaustive_on_goal_grid(double wind_bearing, double heading,
                                                    bool heading_is_the_goals, int stride)
{
    const double R = 70.0, v = 20.0, vw = 12.0;
    const double c = cos(wind_bearing), s = sin(wind_bearing);
    GridVerdict verdict;
    for (int ix = -24; ix <= 24; ix += stride)
    for (int iy = -24; iy <= 24; iy += stride)
    for (int ih = 0; ih < 10; ++ih)
    {
        const double gx = 0.5 * R * ix + 3.1, gy = 0.5 * R * iy + 1.7;
        const double other = ih * 37.0 * M_PI / 180.0 + 0.2 + wind_bearing;
        double time[2];
        trochoids::Trochoid::ClassificationInterval chosen;
        for (int list = 0; list < 2; ++list)
        {
            trochoids::Trochoid t;
            t.problem.v = v;
            t.problem.max_kappa = 1.0 / R;
            t.problem.wind = {vw * c, vw * s};
            t.problem.X0 = {0.0, 0.0, heading_is_the_goals ? other : heading};
            t.problem.Xf = {gx * c - gy * s, gx * s + gy * c, heading_is_the_goals ? heading : other};
            t.include_BBB = true;
            t.use_dubins_if_low_wind = false;
            t.use_trochoid_classification = (list == 0);
            t.getTrochoid();
            time[list] = t.best_time;
            if (list == 0)
                chosen = t.last_classification;
        }
        if (!std::isfinite(time[0]) || !std::isfinite(time[1]))
            continue;
        ++verdict.goals;
        if (chosen.applied)
            ++verdict.classified;
        if (time[0] > time[1] * (1.0 + 1e-7))
        {
            ++verdict.slower;
            verdict.worst = std::max(verdict.worst, time[0] / time[1]);
            ++verdict.cells[{chosen.a1, chosen.a2}];
        }
    }
    return verdict;
}
}  // namespace

TEST(TrochoidClassification, start_heading_straight_upwind_matches_exhaustive_on_a_goal_grid)
{
    for (double wind_deg : {0.0, 30.0, 77.0, 215.0})
    {
        const GridVerdict verdict = shipped_against_exhaustive_on_goal_grid(
            wind_deg * M_PI / 180.0, (wind_deg + 180.0) * M_PI / 180.0, false, 3);
        EXPECT_EQ(verdict.goals, 2890);
        EXPECT_GT(verdict.classified, 1800) << "the grid no longer exercises classification";
        EXPECT_EQ(verdict.slower, 0) << "wind bearing " << wind_deg << ": " << verdict.describe();
    }
}

// Either heading, at each quarter turn from the wind and the doubles on both sides of it
TEST(TrochoidClassification, heading_within_rounding_of_a_quarter_turn_from_the_wind_matches_exhaustive)
{
    long slower = 0;
    for (double wind_deg : {30.0, 215.0})
    for (int quarter = 0; quarter < 4; ++quarter)
    for (int heading_is_the_goals = 0; heading_is_the_goals < 2; ++heading_is_the_goals)
    for (int ulps = -1; ulps <= 1; ++ulps)
    {
        const double wind_bearing = wind_deg * M_PI / 180.0;
        double heading = wind_bearing + quarter * M_PI_2;
        if (ulps != 0)
            heading = std::nextafter(heading, ulps > 0 ? 100.0 : -100.0);
        const GridVerdict verdict = shipped_against_exhaustive_on_goal_grid(
            wind_bearing, heading, heading_is_the_goals != 0, 6);
        EXPECT_EQ(verdict.goals, 810);
        EXPECT_GT(verdict.classified, 500) << "the grid no longer exercises classification";
        EXPECT_EQ(verdict.slower, 0)
            << "wind bearing " << wind_deg << ", " << (heading_is_the_goals ? "goal" : "start")
            << " heading " << quarter << " quarter turns from the wind " << std::showpos << ulps
            << " ulp: " << verdict.describe();
        slower += verdict.slower;
    }
    EXPECT_EQ(slower, 0);
}


// Goal straight downwind and both headings along the wind: the best path is a straight run
TEST(TrochoidDownwind, straight_run_takes_the_theoretical_time)
{
    const double wind_speed = 5.0;
    const double v = 50.0;
    const double ground_speed = v + wind_speed;   // wind directly behind

    int checked = 0;
    for (double bearing : {0.0, 0.3, M_PI_4, 1.0, 2.0, M_PI})
    {
        for (int i = 1; i <= 200; ++i)
        {
            const double d = 0.05 * i;
            const double wx = wind_speed * cos(bearing);
            const double wy = wind_speed * sin(bearing);
            const double psi = atan2(wy, wx);   // heading along the wind

            trochoids::Trochoid t;
            t.problem.wind = {wx, wy};
            t.problem.max_kappa = 0.5;
            t.problem.v = v;
            t.problem.X0 = {0.0, 0.0, psi};
            t.problem.Xf = {d * cos(psi), d * sin(psi), psi};
            t.use_trochoid_classification = false;
            t.include_BBB = false;
            t.getTrochoid();
            ++checked;

            const double expected = d / ground_speed;
            EXPECT_NEAR(t.best_time, expected, 1e-9 * std::max(1.0, expected))
                << "bearing " << bearing << " d=" << d;
        }
    }
    EXPECT_GT(checked, 1000);
}


TEST(TrochoidDecisionPoints, goal_on_the_start_row_gives_finite_sorted_points)
{
    // the goal is level with the start and straight ahead, which gives 0/tan(0)
    const std::vector<double> dp = trochoids::Trochoid::decision_pts(0, 0, 5, 0, 0.0, 1.0);
    ASSERT_FALSE(dp.empty());
    for (size_t i = 0; i < dp.size(); ++i)
    {
        EXPECT_TRUE(std::isfinite(dp[i])) << "index " << i;
        if (i > 0)
            EXPECT_LT(dp[i - 1], dp[i]) << "not sorted and unique at index " << i;
    }
}

TEST(TrochoidUtils, length_of_an_empty_path_is_zero)
{
    std::vector<trochoids::XYZPsiState> empty;
    EXPECT_EQ(trochoids::get_length(empty), 0.0);
}

// The long-path test in src/trochoids.cpp
namespace trochoids
{
double margin_lipschitz_on_gap(double radius, double x0, double dy, double g_lo, double g_hi);
bool passes_long_path_test(double radius, double gx_lo, double gx_hi,
                           double x0, double y0, double yf, double psi_s, double psi_g);
}

namespace
{
// Distance minus the limit for a long path, as Lim et al. (2023) write it, in long double
long double long_path_margin_oracle(long double radius, long double x0, long double dy,
                                    long double psi_s, long double psi_g, long double gx)
{
    const long double theta = std::atan2(dy, gx - x0);
    const long double alpha = psi_s - theta;
    const long double beta = psi_g - theta;
    const long double c = std::cos(alpha) + std::cos(beta);
    const long double threshold = std::fabs(std::sin(alpha)) + std::fabs(std::sin(beta))
                                  + std::sqrt(std::max(0.0L, 4.0L - c*c));
    return std::hypot(gx - x0, dy)/radius - threshold;
}
}  // namespace

TEST(LongPathTest, gap_bound_holds_on_the_gap_containing_the_closest_approach)
{
    // the goal passes close to the start in this gap, so the margin changes fast
    {
        const double dy = 0.01, psi_s = 90*M_PI/180, psi_g = 80*M_PI/180;
        const double bound = trochoids::margin_lipschitz_on_gap(1.0, 0.0, dy, -0.3, 0.2);
        const long double at_0 = long_path_margin_oracle(1, 0, dy, psi_s, psi_g, 0.0L);
        const long double at_hi = long_path_margin_oracle(1, 0, dy, psi_s, psi_g, 0.2L);
        EXPECT_GE(bound, static_cast<double>(std::fabs(at_hi - at_0)/0.2L));
    }

    // random gaps, about half of them passing the start
    std::mt19937 rng(20261116);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int straddling = 0;
    for (int trial = 0; trial < 20000; ++trial)
    {
        const double radius = std::pow(10.0, -0.5 + 2.5*unit(rng));
        const double x0 = radius*(-5 + 10*unit(rng));
        const double dy = radius*(unit(rng) < 0.3 ? 1e-3 + 0.1*unit(rng) : 4*unit(rng))
                          *(unit(rng) < 0.5 ? -1 : 1);
        const double psi_s = 2*M_PI*unit(rng), psi_g = 2*M_PI*unit(rng);
        const double length = radius*(0.01 + unit(rng));
        const double g_lo = unit(rng) < 0.5 ? x0 - length*unit(rng)
                                            : x0 + radius*(-5 + 10*unit(rng));
        const double g_hi = g_lo + length;
        straddling += (g_lo < x0 && x0 < g_hi);

        const double bound = trochoids::margin_lipschitz_on_gap(radius, x0, dy, g_lo, g_hi);
        const long double m_lo = long_path_margin_oracle(radius, x0, dy, psi_s, psi_g, g_lo);
        const long double m_hi = long_path_margin_oracle(radius, x0, dy, psi_s, psi_g, g_hi);
        for (int k = 1; k < 64; ++k)
        {
            const long double g = g_lo + (g_hi - g_lo)*k/64.0L;
            const long double m = long_path_margin_oracle(radius, x0, dy, psi_s, psi_g, g);
            const long double slack = 1e-9L*(1 + std::fabs(m));
            ASSERT_LE(std::fabs(m - m_lo), bound*(g - g_lo) + slack)
                << "trial " << trial << ": radius " << radius << " x0 " << x0 << " dy " << dy
                << " gap [" << g_lo << ", " << g_hi << "] at " << static_cast<double>(g);
            ASSERT_LE(std::fabs(m_hi - m), bound*(g_hi - g) + slack)
                << "trial " << trial << ": radius " << radius << " x0 " << x0 << " dy " << dy
                << " gap [" << g_lo << ", " << g_hi << "] at " << static_cast<double>(g);
        }
    }
    EXPECT_GT(straddling, 8000);

    // there is no limit if the goal passes through the start
    EXPECT_TRUE(std::isinf(trochoids::margin_lipschitz_on_gap(1.0, 0.0, 0.0, -0.5, 0.5)));
}

TEST(LongPathTest, never_passes_an_interval_the_dense_oracle_rejects)
{
    std::mt19937 rng(20261117);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int passed = 0, passed_inside_disc = 0;
    for (int trial = 0; trial < 20000; ++trial)
    {
        const double radius = std::pow(10.0, -0.5 + 2.5*unit(rng));
        const double x0 = radius*(-5 + 10*unit(rng));
        const double y0 = radius*(-5 + 10*unit(rng));
        const double dy = radius*4*unit(rng)*(unit(rng) < 0.5 ? -1 : 1);
        const double psi_s = 2*M_PI*unit(rng), psi_g = 2*M_PI*unit(rng);
        double gx_lo = x0 + radius*(-6 + 8*unit(rng));
        const double gx_hi = gx_lo + radius*(0.1 + 10*unit(rng));
        if (unit(rng) < 0.3)
        {
            gx_lo = -std::numeric_limits<double>::infinity();
        }
        if (!trochoids::passes_long_path_test(radius, gx_lo, gx_hi, x0, y0, y0 + dy, psi_s, psi_g))
        {
            continue;
        }
        ++passed;

        // outside 4R every path is long, so only check the part inside
        const double half_chord = std::sqrt(16*radius*radius - dy*dy);
        const double lo = std::max(gx_lo, x0 - half_chord);
        const double hi = std::min(gx_hi, x0 + half_chord);
        if (!(lo < hi))
        {
            continue;
        }
        ++passed_inside_disc;
        std::vector<long double> points;
        for (int k = 0; k <= 2000; ++k)
        {
            points.push_back(lo + (hi - lo)*k/2000.0L);
        }
        if (lo < x0 && x0 < hi)
        {
            points.push_back(x0);
        }
        for (long double g : points)
        {
            ASSERT_GT(long_path_margin_oracle(radius, x0, dy, psi_s, psi_g, g), 0.0L)
                << "trial " << trial << ": passed, but the condition fails at gx = "
                << static_cast<double>(g) << " (radius " << radius << ", dy " << dy
                << ", psi " << psi_s << " / " << psi_g << ")";
        }
    }
    EXPECT_GT(passed_inside_disc, 1000);
    EXPECT_GT(passed, passed_inside_disc);
}


// Goals reached by two turns with no straight between them, or a very short one.
// The roots are then at a turning point or right next to it, where they are easy to miss.

namespace
{
const double kTwoArcAirspeed = 20.0;

// Flies one segment: a turn (sense 1 left, -1 right) or a straight (sense 0)
void fly_segment(double &x, double &y, double &psi, double w, double wx, double wy,
                 double sense, double t)
{
    if (sense == 0.0)
    {
        x += (kTwoArcAirspeed*cos(psi) + wx)*t;
        y += (kTwoArcAirspeed*sin(psi) + wy)*t;
        return;
    }
    x += (kTwoArcAirspeed/(sense*w))*(sin(psi + sense*w*t) - sin(psi)) + wx*t;
    y += -(kTwoArcAirspeed/(sense*w))*(cos(psi + sense*w*t) - cos(psi)) + wy*t;
    psi += sense*w*t;
}
}  // namespace

TEST(TrochoidTwoArc, reproductions_are_not_beaten_by_their_built_paths)
{
    // built is the time of a path that is known to exist
    struct Case
    {
        const char *what;
        std::vector<double> X0, Xf, wind;
        double max_kappa, built, before;
    };
    const Case cases[] = {
        {"RSL with a zero-length straight",
         {148.50848378413951, -691.77395237160374, 0.69901111414164563},
         {580.60723083394487, -575.45717967305234, 0.92748470486751777},
         {15.762649846712431, 4.9925575253936874}, 0.0093635613257088621,
         12.680403192810044, 51.466492580365312},
        {"LSR with a 0.36 s straight, wind 0.94 of airspeed",
         {0.0, 0.0, 4.2669076648796489},
         {7.3686720737240847, 3.5425568995913581, 4.8241944279267557},
         {-5.7655850344956425, 17.804236401386976}, 0.013919078098769444,
         8.12686218, 346.430347},
        {"RLR with a zero-length first arc, wind 0.94 of airspeed",
         {1276.465443393829, -1186.0080061377698, 0.29947003306863595},
         {1788.706847875389, -826.87400969060093, 5.1962309801545139},
         {18.129514286606575, 5.007211693637112}, 0.013758412719347178,
         23.44772193218472, 28.008746448669722},
        {"LSR with a zero-length straight, wind 0.95 of airspeed",
         {112.34300138579445, 1389.4951883898293, 0.75318519342209123},
         {362.70295841651546, 1324.9767730777871, 0.1295520010645288},
         {3.2548890071734013, -18.699786080110741}, 0.006145129331428632,
         17.674697163006513, 26.309688424616137},
    };
    for (const Case &c : cases)
    {
        for (int classified = 0; classified < 2; ++classified)
        {
            trochoids::Trochoid t;
            t.problem.v = kTwoArcAirspeed;
            t.problem.max_kappa = c.max_kappa;
            t.problem.wind = c.wind;
            t.problem.X0 = c.X0;
            t.problem.Xf = c.Xf;
            t.include_BBB = true;
            t.use_dubins_if_low_wind = false;
            t.use_trochoid_classification = classified == 1;
            t.getTrochoid();
            EXPECT_LE(t.best_time, c.built*(1 + 1e-6))
                << c.what << (classified ? ", classified" : ", exhaustive") << ": returned "
                << trochoids::Trochoid::case_name(t.best_case) << " " << t.best_time
                << " s where a " << c.built << " s path exists (before the fix: " << c.before
                << " s)";
        }
    }
}

TEST(TrochoidTwoArc, a_path_built_with_a_short_or_zero_straight_is_never_beaten_by_its_own_goal)
{
    const char *const kList[2] = {"exhaustive", "classified"};
    int built = 0, slower = 0;
    for (double radius : {50.0, 120.0})
    for (double wind_ratio : {0.3, 0.6, 0.9})
    for (double wind_deg : {0.0, 77.0, 215.0})
    for (int heading = 0; heading < 12; ++heading)
    for (double first : {1.0, -1.0})
    for (double last : {1.0, -1.0})
    for (double straight_radii : {0.0, 1e-9, 1e-6, 1e-4})
    {
        const double w = kTwoArcAirspeed/radius;
        const double t_2pi = 2*M_PI/w;
        const double wx = wind_ratio*kTwoArcAirspeed*cos(wind_deg*M_PI/180.0);
        const double wy = wind_ratio*kTwoArcAirspeed*sin(wind_deg*M_PI/180.0);
        const double psi_0 = heading*M_PI/6.0 + 0.1;  // not a round angle
        const double t1 = 0.35*t_2pi, t3 = 0.6*t_2pi;
        const double straight = straight_radii*radius/kTwoArcAirspeed;

        double x = 0.0, y = 0.0, psi = psi_0;
        fly_segment(x, y, psi, w, wx, wy, first, t1);
        fly_segment(x, y, psi, w, wx, wy, 0.0, straight);
        fly_segment(x, y, psi, w, wx, wy, last, t3);
        const double built_time = t1 + straight + t3;
        ++built;

        for (int classified = 0; classified < 2; ++classified)
        {
            trochoids::Trochoid t;
            t.problem.v = kTwoArcAirspeed;
            t.problem.max_kappa = 1.0/radius;
            t.problem.wind = {wx, wy};
            t.problem.X0 = {0.0, 0.0, psi_0};
            t.problem.Xf = {x, y, trochoids::WrapTo2Pi(psi)};
            t.include_BBB = true;
            t.use_dubins_if_low_wind = false;
            t.use_trochoid_classification = classified == 1;
            t.getTrochoid();
            if (t.best_time > built_time*(1 + 1e-6) && slower++ < 5)
            {
                ADD_FAILURE() << kList[classified] << " returned "
                              << trochoids::Trochoid::case_name(t.best_case) << " "
                              << t.best_time << " s where " << built_time
                              << " s was built: radius " << radius << ", wind " << wind_ratio
                              << " at " << wind_deg << " deg, heading " << psi_0 << ", turns "
                              << first << "/" << last << ", straight " << straight_radii
                              << " R";
            }
        }
    }
    EXPECT_EQ(slower, 0) << "of " << 2*built << " solves";
    EXPECT_EQ(built, 2*3*3*12*2*2*4);
}

// The tighter test has to classify some goals that the 4R test does not.
// Every goal here starts inside 4R, where the 4R test never passes.
// The limits at the end are half of what it classifies now.
TEST(LongPathTest, admits_goals_inside_four_r_that_the_conservative_test_refuses)
{
    const double v = 20.0, radius = 70.0;
    int goals = 0, admitted = 0, admitted_at_2_5 = 0;
    for (double wind_ratio : {0.3, 0.7})
    for (int start_heading = 0; start_heading < 8; ++start_heading)
    for (int goal_heading = 0; goal_heading < 8; ++goal_heading)
    for (double distance_radii : {2.5, 3.5})
    for (int bearing = 0; bearing < 8; ++bearing)
    {
        const double angle = bearing*M_PI/4.0 + 0.19;  // no round angles
        trochoids::Trochoid tight;
        tight.problem.v = v;
        tight.problem.max_kappa = 1.0/radius;
        tight.problem.wind = {wind_ratio*v*cos(0.37), wind_ratio*v*sin(0.37)};
        tight.problem.X0 = {0.0, 0.0, start_heading*M_PI/4.0 + 0.11};
        tight.problem.Xf = {distance_radii*radius*cos(angle), distance_radii*radius*sin(angle),
                            goal_heading*M_PI/4.0 + 0.23};
        tight.include_BBB = true;
        tight.use_dubins_if_low_wind = false;
        trochoids::Trochoid conservative = tight;
        conservative.use_tight_long_path = false;

        const bool tight_solved = !tight.getTrochoid().empty();
        const bool conservative_solved = !conservative.getTrochoid().empty();
        ASSERT_EQ(tight_solved, conservative_solved);
        if (!tight_solved)
        {
            continue;
        }
        ++goals;
        EXPECT_FALSE(conservative.last_classification.applied)
            << "the 4R test classified a goal that starts inside 4R";
        EXPECT_NEAR(tight.best_time, conservative.best_time, 1e-9*conservative.best_time)
            << "the tighter test changed an arrival time";
        if (tight.last_classification.applied)
        {
            ++admitted;
            if (distance_radii == 2.5)
            {
                ++admitted_at_2_5;
            }
        }
    }
    EXPECT_EQ(goals, 2048);
    EXPECT_GE(admitted, 246) << "of " << goals << " goals inside 4R";
    EXPECT_GE(admitted_at_2_5, 48) << "of the goals at 2.5R";
}
