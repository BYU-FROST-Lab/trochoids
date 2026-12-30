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

/* Authors: Sagar Sachdev, Brady Moon, Jay Patrikar */

#ifndef TROCHOIDS_TROCHOID_UTILS_H
#define TROCHOIDS_TROCHOID_UTILS_H

#include "trochoids/trochoids.h"
#include <limits>
#include <string>
#include <vector>

namespace trochoids
{
struct XYZPsiState
{
    double x;
    double y;
    double z;  // up
    // Heading in radians, in any range. Compare two headings with WrapToPi(a - b).
    double psi;
};

enum class VerticalPlanningCase
{
    NONE = 0,  // the limits can't be met
    DIRECT_PROFILE = 1,  // the fastest path is long enough
    FULL_LOOP_EXTENSION = 2  // full turns were added
};

struct VerticalConstraints
{
    // in m/s, 0 or more
    double max_climb_rate = std::numeric_limits<double>::infinity();
    double max_descent_rate = std::numeric_limits<double>::infinity();
    // The angle limits both rates to v*tan(angle), but only if this is on
    bool enforce_flight_path_angle = false;
    double max_flight_path_angle_rad = 0.0;
    // Adds up to max_full_loops full turns if the path is too short for the climb
    bool allow_full_loop_extension = false;
    int max_full_loops = 0;
};

struct VerticalPlanInfo
{
    // Both are false if the limits can't be met
    bool valid = false;
    bool vertical_feasible = false;
    VerticalPlanningCase case_used = VerticalPlanningCase::NONE;
    // The arrival time, added turns included. If the limits can't be met, that of the fastest path
    // without limits, or infinity.
    double xy_time_sec = std::numeric_limits<double>::infinity();
    // The least time that the climb needs, infinity if it isn't allowed
    double required_vertical_time_sec = 0.0;
    // The added turns. They all go at the end, so loops_added_start is 0.
    double added_extension_time_sec = 0.0;
    int loops_added_start = 0;
    int loops_added_end = 0;
    // About how many turns the climb needs. With wind it can take fewer, or up to about twice as
    // many.
    int estimated_full_loops_needed = 0;
};

// The arrival time in seconds, and the path type, such as "LSR".
// Infinity and "NONE" if there is no path.
struct PathInfo
{
    double arrival_time = std::numeric_limits<double>::infinity();
    std::string type = "NONE";
};

// Wraps an angle to between 0 and 2*pi
double WrapTo2Pi(double a1);

// Wraps an angle to between -pi and pi. Use it on the difference of two headings.
double WrapToPi(double a1);

// Length over the ground of the fastest path from s1 to s2. Infinity if there is none.
// To compare goals, use the arrival time: in wind, the shortest path is not always the fastest.
double get_length(const XYZPsiState &s1,
                    const XYZPsiState &s2,
                    const double wind[],
                    double v,
                    double max_kappa);

double get_length(std::vector<XYZPsiState> &path);

// Adds the fastest path from s1 to s2 to the end of path. Returns false if it finds none.
// wind is (x, y). A third value is allowed and not used.
// waypoint_distance is about how far apart the waypoints are. 0 to 0.01 gives the default.
// path_info, if given, gets the arrival time and the path type.
bool get_trochoid_path(XYZPsiState s1,
                        XYZPsiState s2,
                        std::vector<XYZPsiState> &path,
                        const double wind[],
                        double v,
                        double max_kappa,
                        double waypoint_distance = 0,
                        PathInfo *path_info = nullptr);

// Like get_trochoid_path(), but it climbs or descends at a steady rate, within the limits.
// Returns false and leaves path as it was if they can't be met. plan_info, if given, says why.
// The last state is exactly s2, with its heading as given.
bool get_trochoid_path_3d(XYZPsiState s1,
                            XYZPsiState s2,
                            std::vector<XYZPsiState> &path,
                            const double wind[],
                            double v,
                            double max_kappa,
                            const VerticalConstraints &vertical_constraints,
                            double waypoint_distance = 0,
                            VerticalPlanInfo *plan_info = nullptr);
}  // namespace trochoids

#endif  // TROCHOIDS_TROCHOID_UTILS_H
