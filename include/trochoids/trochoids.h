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

/* Authors: Sagar Sachdev, Brady Moon, Jay Patrikar, Oswaldo Ramirez */

#ifndef TROCHOIDS_TROCHOIDS_H
#define TROCHOIDS_TROCHOIDS_H

#include <math.h>
#include <vector>
#include <array>
#include <limits>
#include <tuple>
#include <utility>
#include <algorithm>
#include <string>
#include <trochoids/DubinsStateSpace.h>
#include "trochoids/trochoid_utils.h"

namespace trochoids
{
typedef std::vector<std::tuple<double, double, double>> Path;

// BSB types have a straight between two turns (LSL, RSR, LSR, RSL), and BBB types are three turns
// (LRL, RLR). 4R is four times the minimum turn radius.
class Trochoid
{
    double del1, del2, del3, v, w, vw, phi1, phi2, psi_w, psif_trochoidal;
    double xt10, yt10, xt20, yt20, E, G;
    double waypoint_distance = 0;

    // The best BSB solution so far. The path is built from it once, at the end.
    struct BSBSolution
    {
        double t1, t2, del1, del2, phi1, phi2, xt10, yt10, xt20, yt20;
    };
    BSBSolution best_bsb;

    // One result for each path type solved. select_best_type() picks the winner at the end.
    struct TypeResult
    {
        std::tuple<double, double, double> del = {0, 0, 0};
        double time = std::numeric_limits<double>::infinity();
        BSBSolution bsb;    // set for a BSB type
        Path bbb_path;      // set for a BBB type
        bool is_bbb = false;
    };
    std::vector<TypeResult> type_results;

public:
    // SI units. The tolerances are absolute, so keep airspeed times distance below about 1e8 m^2/s.
    // The wind must be slower than the airspeed, or no path is returned.
    struct Problem
    {
        std::vector<double> X0;  // x, y, psi
        std::vector<double> Xf;  // x, y, psi
        std::vector<double> wind;  // x, y
        double max_kappa;
        double v;  // m/s
    };
    Problem problem;

    // Optimization options
    // Use the Dubins set classification to rule out path types. False solves every type.
    bool use_trochoid_classification = true;
    // Include the BBB types (LRL and RLR)
    bool include_BBB = true;
    // Solve as Dubins if the wind is below 1e-7 m/s
    bool use_dubins_if_low_wind = true;
    // Use the tighter long-path test. False uses the 4R test. The answer never changes.
    bool use_tight_long_path = true;

    // Use the switching functions to rule out more path types. The answer never changes.
    bool use_switching_functions = true;

    // Extra numbers of full turns (k) to try for the BSB types. Only for testing that 0 is enough.
    int bsb_winding_margin = 0;

    // Set by getTrochoid(): the arrival time in seconds, and the path type as (del1, del2, del3).
    // 1 is left, -1 is right, and 0 is straight. Infinity and all zeros if no path was found.
    double best_time = std::numeric_limits<double>::infinity();
    std::tuple<double, double, double> best_case = {0, 0, 0};

    // Types are tied if their times agree to this, relative to the best time (at least 1 s).
    // With equal start and goal headings, LSL and RSR always tie.
    double tie_tolerance = 1e-9;

    // The second-best of the types that were solved, its time, and whether it tied. The classification
    // can rule out the second-best of all six. Not set if solved as Dubins.
    std::tuple<double, double, double> runner_up_case = {0, 0, 0};
    double runner_up_time = std::numeric_limits<double>::infinity();
    bool best_case_tied = false;

    // Breaks ties between types: the lowest rank wins
    static int case_rank(const std::tuple<double, double, double> &del);

    // Number of root solves: 6 for each LSR or RSL, 2 for each LRL or RLR, none for LSL and RSR
    int root_solves = 0;

    // Set when the classification was used: the goal's x interval, with x along the wind, and the
    // quadrants of the start and goal headings (a1, a2), measured from the direction to the goal.
    struct ClassificationInterval
    {
        bool applied = false;
        double gx_lo = 0.0;
        double gx_hi = 0.0;
        int a1 = 0;
        int a2 = 0;
    };
    ClassificationInterval last_classification;

    Trochoid() {}

    // Solves the problem and returns the path as (x, y, psi) points, empty if there is none.
    // psi is the heading through the air, not the direction over the ground.
    // Points are about waypoint_distance meters apart. 0 to 0.01 gives the default spacing.
    Path getTrochoid(double waypoint_distance = 0);

    static double get_length(Path path);

    static std::string case_name(const std::tuple<double, double, double> &del);

    static std::vector<double> decision_pts(double x0, double y0,
                                            double xf, double yf,
                                            double psi1_trochoidal,
                                            double psi2_trochoidal);

private:
    Path get_path(double t1, double t2);

    Path get_path_BBB(double t_a, double t_b, double T);

    double func(double t, double k);

    double derivfunc(double t, double k);

    // 32, because with wind near airspeed two turning points can share one of 16 intervals.
    // With 32 that is rare, but still possible.
    std::vector<double> find_roots_1d_monotone(double k, double t_min, double t_max, int num_intervals = 32);

    Path build_best_bsb_path();

    void select_best_type(Path &final_path);

    double brent_root(double k, double left, double right, int idx_max = 100);

    std::vector<std::array<double, 3>> find_bbb_solutions();

    void add_bbb_candidates(std::vector<std::array<double, 3>> &out,
                            double t_a, double T, int parity);

    std::pair<double, double> bbb_residual(double t_a, double t_b, double T);

    double bbb_heading_error(double t_a, double t_b, double T);

    void exhaustive_numerical_solve(double &del1, double &del2,
                                    double &phi1, double &phi2,
                                    double &vw,
                                    double &xt10, double &xt20,
                                    double &yt10, double &yt20,
                                    double &best_time);

    void BBB_solve(double &best_time, Path &final_path);

    void dubins_solve(double &phi1, double &phi2,
                        double &x0, double &xf,
                        double &y0, double &yf,
                        Path &final_path);

    std::vector<std::tuple<double, double, double>> trochoid_classification(double x0,
                                                                    double y0,
                                                                    double xf,
                                                                    double yf);

    bool check_within_four_r(double d2, double d1, double x0, double y0, double xf, double yf);

    bool interval_passes_long_path_test(double gx_lo, double gx_hi, double x0, double y0, double yf,
                                        double psi_s, double psi_g);

    std::vector<std::tuple<double, double, double>> switching_picker(int a1, int a2,
                                                                     double gx_lo, double gx_hi,
                                                                     double x0, double y0, double yf,
                                                                     double psi_s, double psi_g);

    bool check_within_four_r(double d, double x0, double y0, double xf, double yf);
};
}  // namespace trochoids

#endif  // TROCHOIDS_TROCHOIDS_H
