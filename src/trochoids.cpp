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

#include "trochoids/trochoids.h"
#include <cmath>
#include <limits>

namespace trochoids
{
const double EPSILON = 1e-7;
const double M_2PI = 2.0*M_PI;

double del_from_dubins(Dubins::DubinsStateSpace::DubinsPathSegmentType segment)
{
    if (segment == Dubins::DubinsStateSpace::DUBINS_LEFT)
        return 1;
    if (segment == Dubins::DubinsStateSpace::DUBINS_RIGHT)
        return -1;
    return 0;
}

std::vector<std::tuple<double, double, double>> get_trochoid_cases(bool include_BBB) {
    std::vector<std::tuple<double, double, double>> del;
    del.push_back(std::tuple<double, double, double>(1, 0, 1));   // LSL
    del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
    del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
    del.push_back(std::tuple<double, double, double>(-1, 0, -1)); // RSR
    if (include_BBB){
        del.push_back(std::tuple<double, double, double>(-1, 1, -1)); // RLR
        del.push_back(std::tuple<double, double, double>(1, -1, 1));  // LRL
    }
    return del;
}

// The Dubins classification table: the types that can be best for each pair of quadrants
std::vector<std::tuple<double, double, double>> del_picker(int init_quadrant, int final_quadrant)
{
        std::vector<std::tuple<double, double, double>> del;

        if (init_quadrant == 1 && final_quadrant == 1)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 2 && final_quadrant == 3)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            return del;
        }
        else if (init_quadrant == 3 && final_quadrant == 2)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            return del;
        }
        else if (init_quadrant == 4 && final_quadrant == 4)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        // Checking for cells with 2 or 3 cases
        else if (init_quadrant == 1 && final_quadrant == 2)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        else if (init_quadrant == 1 && final_quadrant == 3)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        else if (init_quadrant == 2 && final_quadrant == 1)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        else if (init_quadrant == 2 && final_quadrant == 4)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 3 && final_quadrant == 1)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        else if (init_quadrant == 3 && final_quadrant == 4)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 4 && final_quadrant == 2)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 4 && final_quadrant == 3)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 1 && final_quadrant == 4)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            return del;
        }
        else if (init_quadrant == 2 && final_quadrant == 2)
        {
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            return del;
        }
        else if (init_quadrant == 3 && final_quadrant == 3)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            del.push_back(std::tuple<double, double, double>(-1, 0, -1));  // RSR
            return del;
        }
        else if (init_quadrant == 4 && final_quadrant == 1)
        {
            del.push_back(std::tuple<double, double, double>(1, 0, 1));  // LSL
            del.push_back(std::tuple<double, double, double>(-1, 0, 1));  // RSL
            del.push_back(std::tuple<double, double, double>(1, 0, -1));  // LSR
            return del;
        }
        return del;
}

// Seen from the air, the goal moves along x at the speed of the wind. gx is its x along the way.
// Some cells are decided by whether one turn is longer than pi. The functions below check that
// for every gx in an interval.

// Side of the line f = slope*(gx + a) + offset at one end of the interval: 1 if f is negative (the
// turn is longer than pi), -1 if it is positive, 0 if it is too close to zero to tell.
int side_of_switching_line(double slope, double offset, double a, double gx)
{
    if (!std::isfinite(gx))
    {
        // at infinity only the slope counts, unless it is zero
        const double limit = gx < 0.0 ? -slope : slope;
        if (limit != 0.0)
        {
            return limit < 0.0 ? 1 : -1;
        }
        return offset < 0.0 ? 1 : (offset > 0.0 ? -1 : 0);
    }
    const double term = slope*(gx + a);
    const double f = term + offset;
    // f is a distance in meters. Below EPSILON, or below the rounding error of its two terms,
    // its sign means nothing.
    const double tolerance = std::max(EPSILON, 8.0*std::numeric_limits<double>::epsilon()
                                               *(std::abs(term) + std::abs(offset)));
    if (!(std::abs(f) > tolerance))
    {
        return 0;
    }
    return f < 0.0 ? 1 : -1;
}

// 1 if a turn is longer than pi for every gx in the interval, -1 if for none, 0 if undecided.
// That depends on which side of a line the goal's turning circle center is on.
// The line goes through the start's turning circle center, along the heading psi.
// Don't use atan2 here: far upwind it rounds to pi and the answer flips.
int arc_exceeds_pi(double a, double b, double psi, double sense, double gx_lo, double gx_hi)
{
    if (gx_hi < gx_lo)
    {
        std::swap(gx_lo, gx_hi);
    }
    // sin(M_PI) is 1.2e-16, not 0. With a heading along the wind, that alone would decide the sign.
    double slope = sense*sin(psi);
    if (std::abs(slope) <= 8.0*std::numeric_limits<double>::epsilon())
    {
        slope = 0.0;
    }
    const double offset = -sense*b*cos(psi);
    const int at_lo = side_of_switching_line(slope, offset, a, gx_lo);
    const int at_hi = side_of_switching_line(slope, offset, a, gx_hi);
    // f is linear in gx, so if both ends have the same sign, everything in between does too
    return at_lo == at_hi ? at_lo : 0;
}

// Types left in the cell (a1, a2) once the signs are known. With a sign of 0, both choices stay.
// This is the same table as in Dubins::DubinsStateSpace::dubins_matrix(), so change them together.
std::vector<std::tuple<double, double, double>> switching_cell(int a1, int a2,
                                                               int t_rsr, int q_rsr,
                                                               int t_lsl, int q_lsl)
{
    typedef std::vector<std::tuple<double, double, double>> Cases;
    const std::tuple<double, double, double> lsl(1, 0, 1), rsl(-1, 0, 1),
                                             lsr(1, 0, -1), rsr(-1, 0, -1);
    Cases del;

    // Cells where the sign leaves one type
    if (a1 == 1 && a2 == 3 && t_rsr != 0)
        del = Cases{t_rsr > 0 ? lsr : rsr};
    else if (a1 == 2 && a2 == 4 && q_rsr != 0)
        del = Cases{q_rsr > 0 ? rsl : rsr};
    else if (a1 == 3 && a2 == 1 && q_lsl != 0)
        del = Cases{q_lsl > 0 ? lsr : lsl};
    else if (a1 == 4 && a2 == 2 && t_lsl != 0)
        del = Cases{t_lsl > 0 ? rsl : lsl};
    // Cells with two signs in turn. If the first is 0, its type stays and the second still counts.
    else if (a1 == 1 && a2 == 4)
    {
        if (t_rsr <= 0 && q_rsr <= 0) del.push_back(rsr);
        if (t_rsr >= 0)               del.push_back(lsr);
        if (t_rsr <= 0 && q_rsr >= 0) del.push_back(rsl);
    }
    else if (a1 == 4 && a2 == 1)
    {
        if (t_lsl <= 0 && q_lsl <= 0) del.push_back(lsl);
        if (t_lsl >= 0)               del.push_back(rsl);
        if (t_lsl <= 0 && q_lsl >= 0) del.push_back(lsr);
    }
    // Cells where the sign removes one of three types.
    // The choice between the other two depends on lengths, so both stay.
    else if (a1 == 1 && a2 == 2 && t_rsr != 0)
        del = t_rsr > 0 ? Cases{rsl, lsr} : Cases{rsr, rsl};
    else if (a1 == 2 && a2 == 1 && q_lsl != 0)
        del = q_lsl > 0 ? Cases{rsl, lsr} : Cases{rsl, lsl};
    else if (a1 == 3 && a2 == 4 && q_rsr != 0)
        del = q_rsr > 0 ? Cases{rsl, lsr} : Cases{lsr, rsr};
    else if (a1 == 4 && a2 == 3 && t_lsl != 0)
        del = t_lsl > 0 ? Cases{rsl, lsr} : Cases{lsr, lsl};

    if (del.empty())
    {
        return del_picker(a1, a2);
    }
    return del;
}

// Signs for the first and last turns (t and q) of RSR and LSL over the interval.
// The goal only moves in x, so the vector between the turning circle centers is (gx + a, b).
void switching_signs(double radius, double x0, double y0, double yf,
                     double psi_s, double psi_g, double gx_lo, double gx_hi,
                     int &t_rsr, int &q_rsr, int &t_lsl, int &q_lsl)
{
    const double a_r = radius*(sin(psi_g) - sin(psi_s)) - x0;
    double b_r = (yf - radius*cos(psi_g)) - (y0 - radius*cos(psi_s));
    const double a_l = radius*(sin(psi_s) - sin(psi_g)) - x0;
    double b_l = (yf + radius*cos(psi_g)) - (y0 + radius*cos(psi_s));

    // With a heading along the wind and the circle centers level, two types are the same path.
    // Leave it undecided: set b to 0 if it is within EPSILON, or within rounding of the positions.
    double extent = std::abs(x0) + std::abs(y0) + std::abs(yf) + 2.0*radius;
    const double near_end = std::max(gx_lo, gx_hi);
    if (std::isfinite(near_end))
    {
        extent += std::abs(near_end);
    }
    const double level = std::max(EPSILON, 8.0*std::numeric_limits<double>::epsilon()*extent);
    if (std::abs(b_r) <= level)
    {
        b_r = 0.0;
    }
    if (std::abs(b_l) <= level)
    {
        b_l = 0.0;
    }

    t_rsr = arc_exceeds_pi(a_r, b_r, psi_s,  1.0, gx_lo, gx_hi);
    q_rsr = arc_exceeds_pi(a_r, b_r, psi_g, -1.0, gx_lo, gx_hi);
    t_lsl = arc_exceeds_pi(a_l, b_l, psi_s, -1.0, gx_lo, gx_hi);
    q_lsl = arc_exceeds_pi(a_l, b_l, psi_g,  1.0, gx_lo, gx_hi);
}

std::vector<std::tuple<double, double, double>> trochoids::Trochoid::switching_picker(
        int a1, int a2, double gx_lo, double gx_hi,
        double x0, double y0, double yf, double psi_s, double psi_g)
{
    int t_rsr, q_rsr, t_lsl, q_lsl;
    switching_signs(1.0/this->problem.max_kappa, x0, y0, yf, psi_s, psi_g, gx_lo, gx_hi,
                    t_rsr, q_rsr, t_lsl, q_lsl);
    return switching_cell(a1, a2, t_rsr, q_rsr, t_lsl, q_lsl);
}

// Adds the decision points of one heading: how far the goal has moved when the heading, measured
// from the direction to the goal, enters a new quadrant.
void decision_pts_one_angle(std::vector<double> &decision_pts,
                            double angle,
                            double del_theta,
                            bool is_goal_above_start,
                            double x_diff,
                            double y_diff)
{
    angle = trochoids::WrapToPi(angle);
    angle += del_theta;

    if ((is_goal_above_start && angle < M_PI) || (!is_goal_above_start && angle > -M_PI))
    {
        double r = y_diff/tan(angle);
        double d = x_diff - r;
        decision_pts.push_back(d);
    }
    else
    {
        return;
    }

    if (is_goal_above_start)
        angle += M_PI_2;
    else
        angle -= M_PI_2;

    // Add 90 degrees and check if new decision point
    if ((is_goal_above_start && angle < M_PI) || (!is_goal_above_start && angle > -M_PI))
    {
        double r = y_diff/tan(angle);
        double d = x_diff - r;
        decision_pts.push_back(d);
    }
}

namespace
{
// Shortest distance, in turn radii, that counts as a long path. It is never above 4.
// From Lim et al., "Circling Back: Dubins Set Classification Revisited" (2023), written with the
// mean and half the difference of the two headings.
double long_path_threshold(double psi_s, double psi_g, double theta)
{
    const double half_diff = 0.5*(psi_s - psi_g);
    const double phi = 0.5*(psi_s + psi_g) - theta;
    const double c = cos(half_diff);
    const double under = 1.0 - c*c*cos(phi)*cos(phi);
    return std::abs(sin(phi + half_diff)) + std::abs(sin(phi - half_diff))
           + 2.0*std::sqrt(std::max(0.0, under));
}
}  // namespace

// Limit on how fast the margin of the long-path test can change between two samples g_lo and g_hi.
// It depends on the nearest point to the start.
// That is one of the two samples, or |dy| away if the start is between them.
double margin_lipschitz_on_gap(double radius, double x0, double dy, double g_lo, double g_hi)
{
    const double nearest = (g_lo - x0)*(g_hi - x0) <= 0.0
        ? std::abs(dy)
        : std::min(std::hypot(g_lo - x0, dy), std::hypot(g_hi - x0, dy));
    if (nearest == 0.0)
    {
        // The goal passes through the start, so there is no limit.
        // 0/0 would give NaN, and the test would pass.
        return std::numeric_limits<double>::infinity();
    }
    return 1.0/radius + 4.0*std::abs(dy)/(nearest*nearest);
}

// Long-path test: true if every goal position in the interval is far enough for a long path.
// The classification only holds then. If it is false, every type is solved.
// Checking only the two ends is not enough: the goal can pass close to the start in between.
bool passes_long_path_test(double radius, double gx_lo, double gx_hi,
                           double x0, double y0, double yf, double psi_s, double psi_g)
{
    const double four_r = 4.0*radius;
    const double dy = yf - y0;
    if (std::abs(dy) > four_r)
    {
        return true;
    }
    // outside 4R every path is long, so only check the part inside
    const double half_chord = std::sqrt(four_r*four_r - dy*dy);
    const double lo = std::max(gx_lo, x0 - half_chord);
    const double hi = std::min(gx_hi, x0 + half_chord);
    if (lo > hi)
    {
        return true;  // never within 4R of the start
    }

    const int samples = 9;
    const double step = (hi - lo)/(samples - 1);
    double previous_margin = 0.0;
    double previous_gx = lo;
    for (int i = 0; i < samples; ++i)
    {
        const double gx = lo + i*step;
        const double dx = gx - x0;
        const double distance = std::hypot(dx, dy);
        if (distance == 0.0)
        {
            return false;
        }
        const double margin = distance/radius
                              - long_path_threshold(psi_s, psi_g, atan2(dy, dx));
        if (margin <= 0.0)
        {
            return false;
        }
        if (i > 0)
        {
            // every point between two samples is within half a step of one of them
            const double lipschitz = margin_lipschitz_on_gap(radius, x0, dy, previous_gx, gx);
            if (std::min(margin, previous_margin) <= lipschitz*0.5*step)
            {
                return false;  // the margin could reach 0 in between
            }
        }
        previous_margin = margin;
        previous_gx = gx;
    }
    return true;
}

bool trochoids::Trochoid::interval_passes_long_path_test(double gx_lo, double gx_hi,
                                                         double x0, double y0, double yf,
                                                         double psi_s, double psi_g)
{
    return passes_long_path_test(1.0/this->problem.max_kappa, gx_lo, gx_hi,
                                 x0, y0, yf, psi_s, psi_g);
}

bool trochoids::Trochoid::check_within_four_r(double d2, double d1, double x0, double y0, double xf, double yf)
{
    // Check that segment isn't ever closer than 4R to starting point
    double four_R = 4.0/this->problem.max_kappa;
    if (abs(yf-y0) > four_R)
    {
        return false;
    }
    // then check if lowest d x 4r away from left side
    else if ((xf - d1) < (x0 - four_R))
    {
        return false;
    }
    // then check if highest d x 4r away from right side
    else if ((xf - d2) > (x0 + four_R))
    {
        return false;
    }
    // then check if within the two points bounding 4R (or could check angle)
    double delta_x = sqrt(four_R*four_R - (yf-y0)*(yf-y0));
    double x_upper = x0 + delta_x;
    double x_lower = x0 - delta_x;
    double d_upper = (xf - d1);
    double d_lower = (xf - d2);
    if (d_upper < x_lower || d_lower > x_upper ||
       (d_upper > x_upper && d_lower > x_upper) ||
       (d_upper < x_lower && d_lower < x_lower))
    {
        return false;
    }

    return true;
}

bool trochoids::Trochoid::check_within_four_r(double d, double x0, double y0, double xf, double yf)
{
    // Check that segment isn't ever closer than 4R to starting point
    double four_R = 4.0/this->problem.max_kappa;
    if (abs(yf-y0) > four_R)
    {
        return false;
    }
    // then check if x 4r away
    else if ((xf - d) < (x0 - four_R))
    {
        return false;
    }
    // then check if within the two points bounding 4R
    double delta_x = sqrt(four_R*four_R - (yf-y0)*(yf-y0));
    if ((xf - d) < x0 - delta_x)
    {
        return false;
    }

    return true;
}

std::vector<double> trochoids::Trochoid::decision_pts(double x0,
                                                      double y0,
                                                      double xf,
                                                      double yf,
                                                      double psi1_trochoidal,
                                                      double psi2_trochoidal)
{
    bool is_goal_above_start = yf > y0;
    std::vector<double> decision_pts;
    decision_pts.push_back(0);

    double theta = atan2(yf-y0, xf-x0);
    double del_theta1;
    double del_theta2;

    if (is_goal_above_start)
    {
        del_theta1 = fmod(trochoids::WrapTo2Pi(psi1_trochoidal - theta), M_PI_2);
        del_theta2 = fmod(trochoids::WrapTo2Pi(psi2_trochoidal - theta), M_PI_2);
    }
    else
    {
        del_theta1 = fmod(trochoids::WrapTo2Pi(psi1_trochoidal - theta)-M_2PI , -M_PI_2);
        del_theta2 = fmod(trochoids::WrapTo2Pi(psi2_trochoidal - theta)-M_2PI , -M_PI_2);
    }

    double y_diff = yf - y0;
    double x_diff = xf - x0;

    decision_pts_one_angle(decision_pts, theta, del_theta1, is_goal_above_start, x_diff, y_diff);
    decision_pts_one_angle(decision_pts, theta, del_theta2, is_goal_above_start, x_diff, y_diff);

    // drop NaN (0/tan(0), when the goal is level with the start) and distances already passed
    decision_pts.erase(std::remove_if(decision_pts.begin(), decision_pts.end(),
                                      [](double d) { return !std::isfinite(d) || d < 0.0; }),
                       decision_pts.end());
    std::sort(decision_pts.begin(), decision_pts.end());
    auto last = std::unique(decision_pts.begin(), decision_pts.end(), [](double l, double r)
                            { return std::abs(l - r) < EPSILON; });
    decision_pts.erase(last, decision_pts.end());

    return decision_pts;
}

/*
x0, y0, xf, yf are the initial and final positions in the trochoidal frame
*/
std::vector<std::tuple<double, double, double>> trochoids::Trochoid::trochoid_classification(double x0,
                                                                                    double y0,
                                                                                    double xf,
                                                                                    double yf)
{
    if (this->use_trochoid_classification)
    {
        // First compute the psi angles in the trochoidal frame
        double psi1_trochoidal = trochoids::WrapTo2Pi(this->phi1 - this->psi_w);
        double psi2_trochoidal = trochoids::WrapTo2Pi(this->phi2 - this->psi_w);

        double time_to_decision_point_goal = 0;
        double time_to_decision_point_start = 0;  // Solve this with dubins

        std::vector<double> decision_points = decision_pts(x0, y0, xf, yf, psi1_trochoidal, psi2_trochoidal);


        Dubins::DubinsStateSpace::DubinsState start = {x0, y0, psi1_trochoidal};

        Dubins::DubinsStateSpace::DubinsPath dubins_path;
        Dubins::DubinsStateSpace dubins_path_obj(1/problem.max_kappa);

        double turn_radius = (1.0/problem.max_kappa);
        double d_between_angle = NAN;
        // the goal's x interval that the quadrants are chosen for
        double gx_lo = NAN;
        double gx_hi = NAN;
        for (int i = 1; i < decision_points.size(); ++i)
        {
            // the goal moves from xf - decision_points[i-1] to xf - decision_points[i]
            bool within_four_r = this->use_tight_long_path
                ? !interval_passes_long_path_test(xf - decision_points[i], xf - decision_points[i-1],
                                                  x0, y0, yf, psi1_trochoidal, psi2_trochoidal)
                : check_within_four_r(decision_points[i], decision_points[i-1],
                                      x0, y0, xf, yf);
            if (within_four_r)
            {
                // can't be sure of a long path, so solve every type
                return get_trochoid_cases(this->include_BBB);
            }

            double xd = xf - decision_points[i];

            // solve for the time to reach the decision point
            Dubins::DubinsStateSpace::DubinsState goal = {xd, yf, psi2_trochoidal};

            dubins_path = dubins_path_obj.dubins_matrix(start, goal);

            double length = dubins_path.length()*turn_radius;

            // calculate time for the goal point movement (moves at the speed of wind)
            time_to_decision_point_goal = decision_points[i]/this->vw;
            // calculate time for the start point movement (moves at the speed of the vehicle)
            time_to_decision_point_start = length/this->v;

            // It meets the goal right at the decision point, where rounding would pick the interval
            if (std::abs(time_to_decision_point_start - time_to_decision_point_goal)
                <= 1e-7*time_to_decision_point_goal)
            {
                return get_trochoid_cases(this->include_BBB);
            }

            if (time_to_decision_point_start < time_to_decision_point_goal)
            {
                // Use the middle bearing, not the middle distance: with a heading almost along the
                // wind, the middle point rounds into the wrong quadrant.
                d_between_angle = 0.5*(atan2(yf-y0, xf-decision_points[i]-x0)
                                       + atan2(yf-y0, xf-decision_points[i-1]-x0));
                gx_lo = xf - decision_points[i];
                gx_hi = xf - decision_points[i-1];
                break;
            }
        }
        // Compute the quadrant between the decision points
        if (std::isnan(d_between_angle))  // No decision points or at last decision point
        {
            // after the last decision point the goal keeps moving, to x = -infinity
            bool within_four_r = this->use_tight_long_path
                ? !interval_passes_long_path_test(-std::numeric_limits<double>::infinity(),
                                                  xf - decision_points[decision_points.size()-1],
                                                  x0, y0, yf, psi1_trochoidal, psi2_trochoidal)
                : check_within_four_r(decision_points[decision_points.size()-1],
                                      x0, y0, xf, yf);
            if (within_four_r)
            {
                return get_trochoid_cases(this->include_BBB);
            }
            gx_lo = -std::numeric_limits<double>::infinity();
            gx_hi = xf - decision_points[decision_points.size()-1];
            double d_0_angle = atan2(yf-y0, xf-decision_points[decision_points.size()-1]-x0);
            if (d_0_angle > 0)
            {
                d_between_angle = (d_0_angle + M_PI)/2;
            }
            else
            {
                d_between_angle = (d_0_angle - M_PI)/2;
            }
        }

        int a1 = Dubins::find_quadrant(psi1_trochoidal - d_between_angle);
        int a2 = Dubins::find_quadrant(psi2_trochoidal - d_between_angle);

        this->last_classification = {true, gx_lo, gx_hi, a1, a2};

        if (this->use_switching_functions)
        {
            return switching_picker(a1, a2, gx_lo, gx_hi, x0, y0, yf,
                                    psi1_trochoidal, psi2_trochoidal);
        }
        return del_picker(a1, a2);
    }
    return get_trochoid_cases(this->include_BBB);
}

Path trochoids::Trochoid::getTrochoid(double waypoint_distance)
{
    this->waypoint_distance = waypoint_distance;
    // Establishing some variables
    best_time = std::numeric_limits<double>::infinity();
    best_case = {0, 0, 0};
    runner_up_case = {0, 0, 0};
    runner_up_time = std::numeric_limits<double>::infinity();
    best_case_tied = false;
    root_solves = 0;
    last_classification = {};
    Path final_path;
    psi_w = trochoids::WrapTo2Pi(atan2(problem.wind[1], problem.wind[0]));
    // Transform to trochoidal frame
    double x0 = problem.X0[0] * cos(psi_w) + problem.X0[1] * sin(psi_w);
    double y0 = -problem.X0[0] * sin(psi_w) + problem.X0[1] * cos(psi_w);
    double xf = problem.Xf[0] * cos(psi_w) + problem.Xf[1] * sin(psi_w);
    double yf = -problem.Xf[0] * sin(psi_w) + problem.Xf[1] * cos(psi_w);
    v = problem.v;
    w = v / (1 / problem.max_kappa);
    vw = sqrt(pow(problem.wind[1], 2) + pow(problem.wind[0], 2));
    phi1 = trochoids::WrapTo2Pi(problem.X0[2]);
    phi2 = trochoids::WrapTo2Pi(problem.Xf[2]);

    // no path if the wind is as fast as the aircraft, the method needs it to be slower
    if (v - vw < EPSILON)
    {
        return final_path;
    }

    if (this->use_dubins_if_low_wind && abs(vw) < EPSILON)
    {
        // use the positions as given: x0 to yf are rotated into the wind, phi1 and phi2 are not
        dubins_solve(phi1, phi2,
                    problem.X0[0], problem.Xf[0],
                    problem.X0[1], problem.Xf[1], final_path);

        return final_path;
    }

    std::vector<std::tuple<double, double, double>> del = trochoid_classification(x0, y0, xf, yf);
    type_results.clear();
    type_results.reserve(del.size());
    for (int g = 0; g < del.size(); g++)
    {
        // solve each type on its own, the best one is picked at the end
        TypeResult result;
        result.del = del[g];
        best_time = std::numeric_limits<double>::infinity();
        del1 = std::get<0>(del[g]);
        del2 = std::get<1>(del[g]);
        del3 = std::get<2>(del[g]);
        double t_2pi = 2 * M_PI / w;
        // try BBB
        if (del2 != 0) {
            phi1 = trochoids::WrapTo2Pi(problem.X0[2] - psi_w);
            psif_trochoidal = trochoids::WrapTo2Pi(problem.Xf[2] - psi_w);
            xt10 = x0 - (v / (del1 * w)) * sin(phi1);
            yt10 = y0 + (v / (del1 * w)) * cos(phi1);
            BBB_solve(best_time, result.bbb_path);
            result.is_bbb = true;
            result.time = best_time;
            type_results.push_back(std::move(result));
            continue;
        }
        // Otherwise, try BSB:
        del2 = del3;
        phi1 = fmod(problem.X0[2] - psi_w, M_2PI);
        phi2 = fmod(problem.Xf[2] - psi_w - del2 * 2 * M_PI, M_2PI);
        xt10 = x0 - (v / (del1 * w)) * sin(phi1);
        yt10 = y0 + (v / (del1 * w)) * cos(phi1);
        xt20 = xf - (v / (del2 * w)) * sin(phi2 + del2 * 2 * M_PI) - vw * t_2pi;
        yt20 = yf + (v / (del2 * w)) * cos(phi2 + del2 * 2 * M_PI);


        E = v * (((vw * (del1 - del2)) / (del1 * del2 * w)) - (yt20 - yt10));
        G = vw * (yt20 - yt10) + ((v * v * (del2 - del1)) / (del1 * del2 * w));

        if (abs(del1 - del2) < EPSILON)  // LSL or RSR condition
        {
            // rough bounds on k: [-3,3)
            double start = -3;
            double end = 3;
            // more refined bounds 
            // RSR: [-2,3)
            if (del2 == -1) {
                start = -2;
                end = 3;
            }
            // LSL: [-3,2)
            else {
                start = -3;
                end = 2;
            }
            start -= this->bsb_winding_margin;
            end += this->bsb_winding_margin;
            for (double k = start; k < end; k++)
            {
                double alpha = atan2((yt20 - yt10),
                                     (xt20 - xt10 + vw * (fmod(phi1 - phi2, M_2PI) + 2 * k * M_PI) /
                                     (del2 * w)));

                double t1_ = (t_2pi / (del1 * 2 * M_PI)) * (asin((vw / v) * sin(alpha)) + alpha - phi1);
                if (t1_ < 0 || t1_ > t_2pi)
                {
                    t1_ = t1_ - t_2pi*floor(t1_/t_2pi);
                }
                        double t2 = (t1_ + (fmod(phi1 - phi2, M_2PI) + 2 * k * M_PI)/(del2*w));
                        if (t2 > t_2pi)
                        {
                            // A last turn of zero length can round to just past t_2pi, so move
                            // it back and check it there.
                            // Keep the limit at EPSILON: a bigger move would accept a straight
                            // flown backwards.
                            const double t1_edge = t1_ - (t2 - t_2pi);
                            const double F = v*((xt20 - xt10) + vw*(t2 - t1_));
                            const double theta = del1*w*t1_edge + phi1;
                            if (t2 - t_2pi > EPSILON || t1_edge < 0 ||
                                abs(E*cos(theta) + F*sin(theta) - G) > EPSILON)
                            {
                                continue;
                            }
                            t1_ = t1_edge;
                            t2 = t_2pi;
                        }
                        if (t2 <= -t_2pi)
                        {
                            continue;
                        }

                        double x1t2 = (v / (del1 * w)) * sin(del1 * w * t1_ + phi1) + vw * t1_ + xt10;
                        double y1t2 = -(v / (del1 * w)) * cos(del1 * w * t1_ + phi1) + yt10;
                        double x2t2 = (v / (del2 * w)) * sin(del2 * w * t2 + phi2) + vw * t2 + xt20;
                        double y2t2 = -(v / (del2 * w)) * cos(del2 * w * t2 + phi2) + yt20;

                        // Wrap the difference, not each angle: equal angles around 0 would differ
                        // by 2*pi.
                        // A straight with no length has no direction, so it skips this test.
                        if (std::hypot(x2t2 - x1t2, y2t2 - y1t2) > EPSILON &&
                            abs(trochoids::WrapToPi(atan2(y2t2 - y1t2, x2t2 - x1t2) - alpha)) > M_PI/2.0)
                        {
                            continue;
                        }

                        double xt2dot = v*cos(del2*w*t2 + phi2) + vw;
                        double yt2dot = v*sin(del2*w*t2 + phi2);

                        double tBeta = t1_ + sqrt((x2t2-x1t2)*(x2t2-x1t2) + (y2t2-y1t2)*(y2t2-y1t2)) /
                                             sqrt((xt2dot*xt2dot + yt2dot*yt2dot));
                        double T = tBeta + (t_2pi - t2);


                        if (T < best_time)
                        {
                            best_time = T;
                            best_bsb = {t1_, t2, del1, del2, phi1, phi2, xt10, yt10, xt20, yt20};
                        }
            }
        }
        else
        {
            exhaustive_numerical_solve(del1, del2, phi1, phi2,
                                        vw, xt10, xt20,
                                        yt10, yt20, best_time);
        }
        result.time = best_time;
        result.bsb = best_bsb;
        type_results.push_back(std::move(result));
    }
    select_best_type(final_path);
    return final_path;
}





Path trochoids::Trochoid::get_path(double t1, double t2)
{
    Path path;
    double turn_step_size = M_PI/(180*w);
    assert(waypoint_distance >= 0.0);
    if (waypoint_distance > 0.01)
    {
        turn_step_size = waypoint_distance/v;
    }
    // First curve
    for (double t = 0.0; t < t1 ; t += turn_step_size)
    {
        double x = (v/(del1*w))*sin(del1*w*t+phi1) + vw*t + xt10;
        double y = -(v/(del1*w))*cos(del1*w*t+phi1) + yt10;
        double psi = trochoids::WrapTo2Pi(del1*w*t+phi1);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);
        path.push_back(std::make_tuple(xt, yt, psi));
    }

    // Straight (100 points if no waypoint distance is given)
    double x1t2 = (v / (del1 * w)) * sin(del1 * w * t1 + phi1) + vw * t1 + xt10;
    double y1t2 = -(v / (del1 * w)) * cos(del1 * w * t1 + phi1) + yt10;
    double x2t2 = (v / (del2 * w)) * sin(del2 * w * t2 + phi2) + vw * t2 + xt20;
    double y2t2 = -(v / (del2 * w)) * cos(del2 * w * t2 + phi2) + yt20;
    double straight_step_size = 0.01;
    if (waypoint_distance > 0.01)
    {
        double straight_distance = sqrt(pow(x1t2 - x2t2, 2) + pow(y1t2 - y2t2, 2));
        straight_step_size = 1/(straight_distance/waypoint_distance);
    }
    else if (std::hypot(x1t2 - x2t2, y1t2 - y2t2) < 1e-6)
    {
        straight_step_size = 1;  // no straight, so one point is enough
    }
    for (double t = 0; t < 1 ; t += straight_step_size)
    {
        double x = x1t2 - t*(x1t2 - x2t2);
        double y = y1t2 - t*(y1t2 - y2t2);
        double psi = trochoids::WrapTo2Pi(del1*w*t1+phi1);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);

        path.push_back(std::make_tuple(xt, yt, psi));
    }
    // Second curve
    for (double t = t2; t < (2*M_PI/w) ; t += turn_step_size)
    {
        double x = (v/(del2*w))*sin(del2*w*t+phi2) + vw*t + xt20;
        double y = -(v/(del2*w))*cos(del2*w*t+phi2) + yt20;
        double psi = trochoids::WrapTo2Pi(del2*w*t+phi2);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);

        path.push_back(std::make_tuple(xt, yt, psi));
    }
    path.push_back(std::make_tuple(problem.Xf[0], problem.Xf[1], problem.Xf[2]));
    return path;
}
int trochoids::Trochoid::case_rank(const std::tuple<double, double, double> &del)
{
    // same order as get_trochoid_cases(), with unknown types last
    static const std::tuple<double, double, double> canonical[] = {
        std::tuple<double, double, double>(1, 0, 1),     // LSL
        std::tuple<double, double, double>(-1, 0, 1),    // RSL
        std::tuple<double, double, double>(1, 0, -1),    // LSR
        std::tuple<double, double, double>(-1, 0, -1),   // RSR
        std::tuple<double, double, double>(-1, 1, -1),   // RLR
        std::tuple<double, double, double>(1, -1, 1),    // LRL
    };
    for (int i = 0; i < 6; i++)
    {
        if (del == canonical[i])
            return i;
    }
    return 6;
}

void trochoids::Trochoid::select_best_type(Path &final_path)
{
    best_time = std::numeric_limits<double>::infinity();
    best_case = {0, 0, 0};

    // Find the best time first, then pick among the types tied with it.
    // In a single pass, the winner of a tie would depend on the order of the types.
    double t_min = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < type_results.size(); i++)
    {
        if (type_results[i].time < t_min)
            t_min = type_results[i].time;
    }
    if (!std::isfinite(t_min))
        return;

    const double tol = tie_tolerance * std::max(1.0, std::abs(t_min));
    TypeResult *winner = nullptr;
    for (size_t i = 0; i < type_results.size(); i++)
    {
        TypeResult &r = type_results[i];
        if (!std::isfinite(r.time) || r.time > t_min + tol)
            continue;
        if (winner == nullptr || case_rank(r.del) < case_rank(winner->del))
            winner = &r;
    }
    if (winner == nullptr)
        return;

    // second-best type
    for (size_t i = 0; i < type_results.size(); i++)
    {
        const TypeResult &r = type_results[i];
        if (r.del == winner->del || !std::isfinite(r.time))
            continue;
        if (r.time < runner_up_time)
        {
            runner_up_time = r.time;
            runner_up_case = r.del;
        }
    }
    best_case_tied = std::isfinite(runner_up_time) && runner_up_time <= t_min + tol;

    best_time = winner->time;
    best_case = winner->del;
    if (winner->is_bbb)
    {
        final_path = std::move(winner->bbb_path);
    }
    else
    {
        best_bsb = winner->bsb;
        final_path = build_best_bsb_path();
    }
}

Path trochoids::Trochoid::build_best_bsb_path()
{
    del1 = best_bsb.del1;
    del2 = best_bsb.del2;
    phi1 = best_bsb.phi1;
    phi2 = best_bsb.phi2;
    xt10 = best_bsb.xt10;
    yt10 = best_bsb.yt10;
    xt20 = best_bsb.xt20;
    yt20 = best_bsb.yt20;
    return get_path(best_bsb.t1, best_bsb.t2);
}

Path trochoids::Trochoid::get_path_BBB(double t_a, double t_b, double T)
{
    Path path;
    double turn_step_size = M_PI/(180*w);
    assert(waypoint_distance >= 0.0);
    if (waypoint_distance > 0.01)
    {
        turn_step_size = waypoint_distance/v;
    }
    // First curve
    for (double t = 0.0; t < t_a ; t += turn_step_size)
    {
        double x = (v/(del1*w))*sin(del1*w*t+phi1) + vw*t + xt10;
        double y = -(v/(del1*w))*cos(del1*w*t+phi1) + yt10;
        double psi = trochoids::WrapTo2Pi(del1*w*t+phi1);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);
        path.push_back(std::make_tuple(xt, yt, psi));
    }
    phi2 = trochoids::WrapTo2Pi(2 * del1 * w * t_a + phi1);
    double xf = problem.Xf[0]*cos(psi_w) + problem.Xf[1]*sin(psi_w);
    double yf = -problem.Xf[0]*sin(psi_w) + problem.Xf[1]*cos(psi_w);
    double xt30 = xf - (v/(del1 * w)) * sin(psif_trochoidal) - vw * T;
    double yt30 = yf + (v/(del1 * w)) * cos(psif_trochoidal);
    xt20 = xt30 - 2 * (v/(del2 * w))*sin(del2 * w * t_b + phi2);
    yt20 = yt30 + 2 * (v/(del2 * w))*cos(del2 * w * t_b + phi2);


    // Second curve
    for (double t = t_a; t < t_b; t += turn_step_size)
    {
        double x = (v/(del2*w))*sin(del2*w*t+phi2) + vw*t + xt20;
        double y = -(v/(del2*w))*cos(del2*w*t+phi2) + yt20;
        double psi = trochoids::WrapTo2Pi(del2*w*t+phi2);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);

        path.push_back(std::make_tuple(xt, yt, psi));
    }

    double phi3 = trochoids::WrapTo2Pi(psif_trochoidal - del1 * w * T);
    // Third curve
    for (double t = t_b; t < T ; t += turn_step_size)
    {
        double x = (v/(del1*w))*sin(del1*w*t+phi3) + vw*t + xt30;
        double y = -(v/(del1*w))*cos(del1*w*t+phi3) + yt30;
        double psi = trochoids::WrapTo2Pi(del1*w*t+phi3);
        double xt = x*cos(psi_w) - y*sin(psi_w);
        double yt = x*sin(psi_w) + y*cos(psi_w);
        psi = trochoids::WrapTo2Pi(psi + psi_w);

        path.push_back(std::make_tuple(xt, yt, psi));
    }

    path.push_back(std::make_tuple(problem.Xf[0], problem.Xf[1], problem.Xf[2]));
    return path;
}
std::string trochoids::Trochoid::case_name(const std::tuple<double, double, double> &del)
{
    double d1 = std::get<0>(del), d2 = std::get<1>(del), d3 = std::get<2>(del);
    if (d1 == 0 && d2 == 0 && d3 == 0)
        return "NONE";
    std::string name;
    name += (d1 > 0) ? 'L' : 'R';
    name += (d2 == 0) ? 'S' : ((d2 > 0) ? 'L' : 'R');
    name += (d3 > 0) ? 'L' : 'R';
    return name;
}

double trochoids::Trochoid::get_length(Path path)
{
    if (path.size() < 2)
    {
        return 0.0;
    }

    double length(0.0);
    for (size_t i = 0; i + 1 < path.size(); ++i)
    {
        // Compute the euclidean distance between two points
        double dx = std::get<0>(path[i + 1]) - std::get<0>(path[i]);
        double dy = std::get<1>(path[i + 1]) - std::get<1>(path[i]);
        length += sqrt(dx*dx + dy*dy);
    }
    return length;
}

void trochoids::Trochoid::exhaustive_numerical_solve(double &del1, double &del2,
                                                    double &phi1, double &phi2,
                                                    double &vw,
                                                    double &xt10, double &xt20,
                                                    double &yt10, double &yt20,
                                                    double &best_time)
{
    for (double k = -3 - this->bsb_winding_margin; k < 3 + this->bsb_winding_margin; k++)
    {
        root_solves++;
        double t_2pi = (2 * M_PI / w);

        std::vector<double> t1;
        std::vector<double>::iterator last;
        t1 = find_roots_1d_monotone(k, 0.0, 2 * t_2pi);
        std::sort(t1.begin(), t1.end());
        last = std::unique(t1.begin(), t1.end(), [](double l, double r)
                                { return std::abs(l - r) < EPSILON; });

        t1.erase(last, t1.end());

        for (size_t i = 0; i < t1.size(); i++)
        {
            if (t1[i] < 0.0 || t1[i] >= 2 * t_2pi)
            {
                continue;
            }
            double var = func(t1[i], k);
            if (std::abs(var) > EPSILON)
            {
                continue;
            }
            double t2 = (del1 / del2) * t1[i] + ((trochoids::WrapTo2Pi(phi1 - phi2) + 2 * k * M_PI) / (del2 * w));
            if (t2 > t_2pi)
            {
                // A last turn of zero length can round past t_2pi, so move it back and check it.
                const double t1_edge = t1[i] - (del2 / del1) * (t2 - t_2pi);
                if (t1_edge < 0.0 || t1_edge >= 2 * t_2pi || std::abs(func(t1_edge, k)) > EPSILON)
                {
                    continue;
                }
                t1[i] = t1_edge;
                t2 = t_2pi;
            }
            if (t2 <= -t_2pi) {
                continue;
            }

            double x1t2 = (v / (del1 * w)) * sin(del1 * w * t1[i] + phi1) + vw * t1[i] + xt10;
            double y1t2 = -(v / (del1 * w)) * cos(del1 * w * t1[i] + phi1) + yt10;
            double x2t2 = (v / (del2 * w)) * sin(del2 * w * t2 + phi2) + vw * t2 + xt20;
            double y2t2 = -(v / (del2 * w)) * cos(del2 * w * t2 + phi2) + yt20;

            double alpha = atan2(v * sin(del1 * w * t1[i] + phi1), v * cos(del1 * w * t1[i] + phi1) + vw);
            // Wrap the difference, not each angle: equal angles around 0 would differ by 2*pi.
            // A straight with no length has no direction, so it skips this test.
            // With wind near airspeed, or slow and wide turns, it can come out longer than EPSILON.
            if (std::hypot(x2t2 - x1t2, y2t2 - y1t2) > 1e-5 &&
                abs(trochoids::WrapToPi(atan2(y2t2 - y1t2, x2t2 - x1t2) - alpha)) > M_PI_2)
            {
                continue;
            }
            double xt2dot = v*cos(del2*w*t2 + phi2) + vw;
            double yt2dot = v*sin(del2*w*t2 + phi2);

            double tBeta = t1[i] + sqrt((x2t2-x1t2)*(x2t2-x1t2) + (y2t2-y1t2)*(y2t2-y1t2)) /
                                   sqrt((xt2dot*xt2dot + yt2dot*yt2dot));
            double T = tBeta + (t_2pi - t2);
            if (T < best_time)
            {
                best_time = T;
                best_bsb = {t1[i], t2, del1, del2, phi1, phi2, xt10, yt10, xt20, yt20};
            }
        }
    }
}
void trochoids::Trochoid::BBB_solve(double &best_time, Path &final_path)
{
    double t_2pi = (2 * M_PI / w);
    // each candidate is (t_a, t_b, T): the ends of the first two turns, and the arrival time
    std::array<double, 3> best = {0.0, 0.0, std::numeric_limits<double>::infinity()};
    const std::vector<std::array<double, 3>> candidates = find_bbb_solutions();

    for (const auto &c : candidates)
    {
        const double t_a = c[0], t_b = c[1], T = c[2];
        if (!(0 <= t_a && t_a < 2 * t_2pi && t_a < t_b &&
              0 <= T && T <= 2 * t_2pi && t_b < T && T < best[2]))
        {
            continue;
        }
        // check that the path ends at the goal, in position and in heading
        const std::pair<double, double> val = bbb_residual(t_a, t_b, T);
        if (abs(val.first) <= EPSILON && abs(val.second) <= EPSILON &&
            bbb_heading_error(t_a, t_b, T) <= EPSILON)
        {
            best = c;
        }
    }

    // if we found a better time than the best time
    // we'll need to give the new best path
    if (best[2] < best_time) {
        final_path = get_path_BBB(best[0], best[1], best[2]);
        best_time = best[2];
    }
}
void trochoids::Trochoid::dubins_solve(double &phi1, double &phi2,
                                        double &x0, double &xf,
                                        double &y0, double &yf,
                                        Path &final_path)
{
    Path temp_path;
    Dubins::DubinsStateSpace::DubinsState start = {x0, y0, phi1};
    Dubins::DubinsStateSpace::DubinsState goal = {xf, yf, phi2};

    double turn_radius = (1.0/problem.max_kappa);

    Dubins::DubinsStateSpace::DubinsPath dubins_path;
    Dubins::DubinsStateSpace dubins_path_obj(1/problem.max_kappa);

    dubins_path = dubins_path_obj.dubins_matrix(start, goal);
    best_time = dubins_path.length()*turn_radius/v;
    best_case = {del_from_dubins(dubins_path.type_[0]),
                 del_from_dubins(dubins_path.type_[1]),
                 del_from_dubins(dubins_path.type_[2])};
    Dubins::DubinsStateSpace::DubinsState s_state;
    s_state.x = 0;
    s_state.y = 0;
    s_state.theta = start.theta;

    std::vector<double> arr1;
    arr1.push_back(dubins_path.length_[0]);
    arr1.push_back(dubins_path.length_[1]);
    arr1.push_back(dubins_path.length_[2]);


    for (unsigned int i = 0; i < 3; ++i)
    {
        double seg_length_in_radians = arr1[i];
        double step_size_in_rad = M_PI/180.0;

        assert(waypoint_distance >= 0.0);
        if (waypoint_distance > 0.01)
        {
            step_size_in_rad = waypoint_distance/turn_radius;
        }

        double num_points = seg_length_in_radians/step_size_in_rad;

        switch (dubins_path.type_[i])
        {
            case Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_LEFT:
            {
                for (int j = 0; j < num_points; ++j)
                {
                    temp_path.push_back(std::make_tuple(s_state.x*turn_radius + x0,
                                                        s_state.y*turn_radius + y0,
                                                        s_state.theta));
                    double phi = s_state.theta;

                    s_state.x = s_state.x + sin(phi + step_size_in_rad) - sin(phi);
                    s_state.y = s_state.y - cos(phi + step_size_in_rad) + cos(phi);
                    s_state.theta = phi + step_size_in_rad;
                }
                break;
            }
            case Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_RIGHT:
            {
                for (int k = 0; k < num_points; ++k)
                {
                    temp_path.push_back(std::make_tuple(s_state.x*turn_radius + x0,
                                                        s_state.y*turn_radius + y0,
                                                        s_state.theta));
                    double phi = s_state.theta;

                    s_state.x = s_state.x - sin(phi - step_size_in_rad) + sin(phi);
                    s_state.y = s_state.y + cos(phi - step_size_in_rad) - cos(phi);
                    s_state.theta = phi - step_size_in_rad;
                }
                break;
            }
            case Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_STRAIGHT:
            {
                double phi = s_state.theta;

                if (waypoint_distance <= 0.01)
                {
                    num_points = seg_length_in_radians*turn_radius < 1e-6 ? 1 : 100;
                    step_size_in_rad = seg_length_in_radians/num_points;
                }

                for (int n = 0; n < num_points; ++n)
                {
                    temp_path.push_back(std::make_tuple(s_state.x*turn_radius + x0,
                                                        s_state.y*turn_radius + y0,
                                                        s_state.theta));

                    s_state.x = s_state.x + step_size_in_rad*cos(phi);
                    s_state.y = s_state.y + step_size_in_rad*sin(phi);
                }
                break;
            }
        }
        // set for next point and add goal point for the last one.
        if (i == 0)
        {
            if (dubins_path.type_[i] == Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_RIGHT)
            {
                s_state.x = -sin(phi1 - arr1[i]) + sin(phi1);
                s_state.y = cos(phi1 - arr1[i]) - cos(phi1);
                s_state.theta = phi1 - arr1[i];
            }
            else if (dubins_path.type_[i] == Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_LEFT)
            {
                s_state.x = sin(phi1 + arr1[i]) - sin(phi1);
                s_state.y = -cos(phi1 + arr1[i]) + cos(phi1);
                s_state.theta = phi1 + arr1[i];
            }
        }
        else if (i == 1)
        {
            if (dubins_path.type_[2] == Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_RIGHT)
            {
                s_state.x = -sin(phi2 + arr1[2]) + sin(phi2) + (xf-x0)/turn_radius;
                s_state.y = cos(phi2 + arr1[2]) - cos(phi2) + (yf-y0)/turn_radius;
                s_state.theta = phi2 + arr1[2];
            }
            else if (dubins_path.type_[2] == Dubins::DubinsStateSpace::DubinsPathSegmentType::DUBINS_LEFT)
            {
                s_state.x = sin(phi2 - arr1[2]) - sin(phi2) + (xf-x0)/turn_radius;
                s_state.y = -cos(phi2 - arr1[2]) + cos(phi2) + (yf-y0)/turn_radius;
                s_state.theta = phi2 - arr1[2];
            }
        }
        else if (i == 2)
        {
            temp_path.push_back(std::make_tuple(xf, yf, phi2));
        }
    }

    final_path = temp_path;
}

// Zero when the straight is parallel to the ground velocity at t, the end of the first turn.
// k is the number of full turns added to the change in heading.
double trochoids::Trochoid::func(double t, double k)
{
    double F = v*((xt20-xt10)+vw*(t*((del1/del2)-1)+(((trochoids::WrapTo2Pi(phi1-phi2)+2*k*M_PI)/(del2*w)))));
    double val = E*cos(del1*w*t+phi1) + F*sin(del1*w*t+phi1)-G;
    return val;
}

double trochoids::Trochoid::derivfunc(double t, double k)
{
    double F = v*((xt20-xt10)+vw*(t*((del1/del2)-1)+(((trochoids::WrapTo2Pi(phi1-phi2)+2*k*M_PI)/(del2*w)))));
    double sin_val = sin(del1*w*t+phi1);

    return -E*del1*w*sin_val+F*del1*w*cos(del1*w*t + phi1)+ v*vw*((del1/del2)-1)*sin_val;
}

// Brent's method for a root of f between left and right. NaN if f has the same sign at both ends.
template <class F>
static double brent_root_of(F f, double left, double right, int idx_max)
{
    double a = left;
    double b = right;
    double fa = f(a);
    double fb = f(b);

    if (std::abs(fa) < EPSILON)
    {
        return a;
    }
    if (std::abs(fb) < EPSILON)
    {
        return b;
    }
    if (fa * fb > 0.0)
    {
        return std::numeric_limits<double>::quiet_NaN();
    }

    double c = a;
    double fc = fa;
    double d = b - a;
    double e = d;

    for (int iter = 0; iter < idx_max; ++iter)
    {
        if (fb * fc > 0.0)
        {
            c = a;
            fc = fa;
            d = b - a;
            e = d;
        }

        if (std::abs(fc) < std::abs(fb))
        {
            const double b_old = b;
            const double fb_old = fb;
            a = b;
            fa = fb;
            b = c;
            fb = fc;
            c = b_old;
            fc = fb_old;
        }

        const double tol = 2.0 * std::numeric_limits<double>::epsilon() *
                           std::max(1.0, std::abs(b));
        const double m = 0.5 * (c - b);
        if (std::abs(fb) < EPSILON || std::abs(m) <= tol)
        {
            return b;
        }

        if (std::abs(e) >= tol && std::abs(fa) > std::abs(fb))
        {
            double s = fb / fa;
            double p = 0.0;
            double q = 1.0;
            if (a == c)
            {
                p = 2.0 * m * s;
                q = 1.0 - s;
            }
            else
            {
                const double q1 = fa / fc;
                const double r = fb / fc;
                p = s * (2.0 * m * q1 * (q1 - r) - (b - a) * (r - 1.0));
                q = (q1 - 1.0) * (r - 1.0) * (s - 1.0);
            }

            if (p > 0.0)
            {
                q = -q;
            }
            else
            {
                p = -p;
            }

            if (2.0 * p < std::min(3.0 * m * q - std::abs(tol * q), std::abs(e * q)))
            {
                e = d;
                d = p / q;
            }
            else
            {
                d = m;
                e = m;
            }
        }
        else
        {
            d = m;
            e = m;
        }

        a = b;
        fa = fb;
        if (std::abs(d) > tol)
        {
            b += d;
        }
        else
        {
            b += (m > 0.0 ? tol : -tol);
        }
        fb = f(b);
    }
    return b;
}

double trochoids::Trochoid::brent_root(double k, double left, double right, int idx_max)
{
    return brent_root_of([this, k](double t) { return func(t, k); }, left, right, idx_max);
}

std::vector<double> trochoids::Trochoid::find_roots_1d_monotone(double k, double t_min, double t_max, int num_intervals)
{
    // func is monotone between turning points, so there is at most one root between two of them.
    // A zero-length straight puts a root on a turning point, so find those as precisely as roots.

    std::vector<double> breaks;
    breaks.push_back(t_min);
    double step = (t_max - t_min) / num_intervals;
    double d_left = derivfunc(t_min, k);
    for (int i = 1; i <= num_intervals; ++i)
    {
        double right = (i == num_intervals) ? t_max : t_min + i * step;
        double d_right = derivfunc(right, k);
        if (d_right == 0.0)
        {
            // A sample right on a turning point shows no sign change, so add it here.
            // More samples don't help: doubling them lands on the same angles again.
            if (right < t_max)
            {
                breaks.push_back(right);
            }
        }
        else if (d_left * d_right < 0.0)
        {
            double turning_point = brent_root_of([this, k](double t) { return derivfunc(t, k); },
                                                 t_min + (i - 1) * step, right, 100);
            if (!std::isnan(turning_point))
            {
                breaks.push_back(turning_point);
            }
        }
        d_left = d_right;
    }
    breaks.push_back(t_max);

    std::vector<double> roots;
    // A root right on a break shows no sign change, so check the breaks too.
    // func is only close to zero there, so compare with EPSILON, not 0.
    double f_left = func(breaks[0], k);
    for (size_t i = 1; i < breaks.size(); ++i)
    {
        double f_right = func(breaks[i], k);
        if (std::abs(f_left) < EPSILON)
        {
            roots.push_back(breaks[i - 1]);
        }
        else if (f_left * f_right < 0.0)
        {
            roots.push_back(brent_root(k, breaks[i - 1], breaks[i]));
        }
        f_left = f_right;
    }
    if (std::abs(f_left) < EPSILON)
    {
        roots.push_back(breaks.back());
    }
    return roots;
}

// Bisection for the root of f between left and right, where f is monotone.
// Stops when there is no double left between the two.
template <class F>
static double bisect_monotone(F f, double left, double right, double f_left)
{
    for (int i = 0; i < 100; ++i)
    {
        double mid = 0.5*(left + right);
        if (mid == left || mid == right)
        {
            break;
        }
        double f_mid = f(mid);
        if (f_mid == 0.0)
        {
            return mid;
        }
        if (f_left*f_mid < 0.0)
        {
            right = mid;
        }
        else
        {
            left = mid;
            f_left = f_mid;
        }
    }
    return 0.5*(left + right);
}

// Solves a BBB type as one equation g(u) = 0, where u is the angle of the middle turn.
// The method is from McGee et al. (2005) and Wu and Chen (2025).
// acos gives the turning points of g', those bracket its roots, and they bracket the roots of g.
std::vector<std::array<double, 3>> trochoids::Trochoid::find_bbb_solutions()
{
    double xf = problem.Xf[0]*cos(psi_w) + problem.Xf[1]*sin(psi_w);
    double yf = -problem.Xf[0]*sin(psi_w) + problem.Xf[1]*cos(psi_w);
    double amplitude = 2*v/(del1*w);
    const double period = 2*M_PI/w;

    double slope = 2*vw/(del2*w);
    double base = xt10 - xf + (v/(del1*w))*sin(psif_trochoidal);
    double K2 = yt10 - yf - (v/(del1*w))*cos(psif_trochoidal);

    std::vector<std::array<double, 3>> solutions;

    // The heading at the second switch is only known up to a half turn, so solve both cases.
    for (int parity = 0; parity < 2; ++parity)
    {
        root_solves++;
        double u_start = (psif_trochoidal - phi1)/2.0 + M_PI*parity;
        double offset = base - slope*u_start;

        auto g = [&](double u)
        {
            double K1 = offset + slope*u;
            return 2*amplitude*amplitude*(1 - cos(u)) - K1*K1 - K2*K2;
        };
        // g'(u) = 0 reduces to sin(u) = a*u + b, which has its turning points at cos(u) = a
        double a = slope*slope/(amplitude*amplitude);
        double b = slope*offset/(amplitude*amplitude);
        auto dg = [&](double u) { return sin(u) - a*u - b; };

        double u_min = std::min(u_start, u_start + del2*M_2PI);
        double u_max = std::max(u_start, u_start + del2*M_2PI);

        std::vector<double> turns = {u_min};
        if (std::abs(a) <= 1.0)
        {
            double acos_a = acos(a);
            for (double zero : {acos_a, -acos_a})
            {
                double u = zero - M_2PI*std::floor((zero - u_min)/M_2PI);
                if (u > u_min && u < u_max)
                {
                    turns.push_back(u);
                }
            }
        }
        turns.push_back(u_max);
        std::sort(turns.begin(), turns.end());

        std::vector<double> breaks = {u_min};
        for (size_t i = 1; i < turns.size(); ++i)
        {
            double dg_left = dg(turns[i-1]);
            if (dg_left*dg(turns[i]) < 0.0)
            {
                breaks.push_back(bisect_monotone(dg, turns[i-1], turns[i], dg_left));
            }
        }
        breaks.push_back(u_max);

        double g_scale = 2*amplitude*amplitude + K2*K2;
        std::vector<double> roots;
        for (size_t i = 1; i < breaks.size(); ++i)
        {
            double g_left = g(breaks[i-1]);
            if (g_left*g(breaks[i]) < 0.0)
            {
                roots.push_back(bisect_monotone(g, breaks[i-1], breaks[i], g_left));
            }
            else if (std::abs(g_left) < EPSILON*g_scale)
            {
                // g can touch zero without crossing it, so check the breaks too
                roots.push_back(breaks[i-1]);
            }
        }
        if (std::abs(g(breaks.back())) < EPSILON*g_scale)
        {
            roots.push_back(breaks.back());
        }

        // u gives T, and the heading theta at the first switch gives t_a up to a full period
        for (double u : roots)
        {
            // At a multiple of 2*pi, g only touches zero and bisection stops just beside it.
            // Use the exact value if the path closes there.
            const double u_turn = M_2PI*std::round(u/M_2PI);
            if (std::abs(u - u_turn) < EPSILON && std::abs(offset + slope*u_turn) <= EPSILON
                && std::abs(K2) <= EPSILON)
            {
                u = u_turn;
            }
            double T = (u - u_start)*2.0/(del2*w);
            if (T < 0.0 || T > 2*period)
            {
                continue;
            }
            double magnitude = -2*amplitude*sin(u/2.0);
            if (std::abs(magnitude) < EPSILON*std::abs(amplitude))
            {
                // The first and last turning circles are the same, so any t_a gives the same T.
                // Use one t_a for each k. theta would be 0/0 here.
                for (int k = -4; k <= 4; ++k)
                {
                    double gap = T/2 + (psif_trochoidal - phi1 + M_2PI*(parity + 2*k))/(2*del2*w);
                    if (gap < 0.0 || gap > T)
                    {
                        continue;
                    }
                    solutions.push_back({0.5*(T - gap), 0.5*(T - gap) + gap, T});
                }
                continue;
            }
            double theta = atan2(-K2/magnitude, -(offset + slope*u)/magnitude) - u/2.0;
            double t_a = (theta - phi1)/(del1*w);
            t_a -= period*std::floor(t_a/period);
            add_bbb_candidates(solutions, t_a, T, parity);
            add_bbb_candidates(solutions, t_a + period, T, parity);
        }
    }
    return solutions;
}

// t_a and T don't fix t_b, so keep every t_b that fits inside the path.
void trochoids::Trochoid::add_bbb_candidates(std::vector<std::array<double, 3>> &out,
                                             double t_a, double T, int parity)
{
    const double t_2pi = 2*M_PI/w;
    if (t_a < 0.0 || t_a > 2*t_2pi || T < 0.0 || T > 2*t_2pi)
    {
        return;
    }
    for (int k = -4; k <= 4; ++k)
    {
        const double t_b = t_a + T/2 + (psif_trochoidal - phi1 + M_2PI*(parity + 2*k))/(2*del2*w);
        if (t_b < t_a || t_b > T)
        {
            continue;
        }
        out.push_back({t_a, t_b, T});
    }
}

// How far the BBB path (t_a, t_b, T) ends from the goal, in x and y
std::pair<double, double> trochoids::Trochoid::bbb_residual(double t_a, double t_b, double T)
{
    double xf = problem.Xf[0]*cos(psi_w) + problem.Xf[1]*sin(psi_w);
    double yf = -problem.Xf[0]*sin(psi_w) + problem.Xf[1]*cos(psi_w);
    double amplitude = 2*v/(del1*w);
    double th_a = del1*w*t_a + phi1;
    double th_b = del2*w*t_b + 2*del1*w*t_a + phi1;
    double xt30 = xf - (v/(del1*w))*sin(psif_trochoidal) - vw*T;
    double yt30 = yf + (v/(del1*w))*cos(psif_trochoidal);
    return std::make_pair(amplitude*sin(th_a) - amplitude*sin(th_b) + xt10 - xt30,
                          -amplitude*cos(th_a) + amplitude*cos(th_b) + yt10 - yt30);
}

// How far the last heading of the BBB path (t_a, t_b, T) is from the goal heading
double trochoids::Trochoid::bbb_heading_error(double t_a, double t_b, double T)
{
    double th_b = del2*w*t_b + 2*del1*w*t_a + phi1;
    return std::abs(trochoids::WrapToPi(th_b - (psif_trochoidal - del1*w*(T - t_b))));
}
}  // namespace trochoids
