// The compiled half of the Python module. The functions that users call are in trochoids/__init__.py.
#include "trochoids/trochoid_utils.h"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <string>
#include <vector>

namespace py = pybind11;

typedef std::array<double, 4> State;  // x, y, z, psi
typedef std::array<double, 2> Wind;   // x, y

trochoids::XYZPsiState to_state(const State &s)
{
    return {s[0], s[1], s[2], s[3]};
}

// One row (x, y, z, psi) for each waypoint
py::array_t<double> to_array(const std::vector<trochoids::XYZPsiState> &path)
{
    py::array_t<double> array({path.size(), size_t(4)});
    auto rows = array.mutable_unchecked<2>();
    for (size_t i = 0; i < path.size(); i++)
    {
        rows(i, 0) = path[i].x;
        rows(i, 1) = path[i].y;
        rows(i, 2) = path[i].z;
        rows(i, 3) = path[i].psi;
    }
    return array;
}

std::string to_string(trochoids::VerticalPlanningCase case_used)
{
    if (case_used == trochoids::VerticalPlanningCase::DIRECT_PROFILE)
        return "DIRECT_PROFILE";
    if (case_used == trochoids::VerticalPlanningCase::FULL_LOOP_EXTENSION)
        return "FULL_LOOP_EXTENSION";
    return "NONE";
}

PYBIND11_MODULE(_trochoids, m)
{
    m.def("get_trochoid_path", [](const State &start, const State &goal, const Wind &wind, double v,
                                  double max_kappa, double waypoint_distance)
    {
        std::vector<trochoids::XYZPsiState> path;
        trochoids::PathInfo info;
        trochoids::get_trochoid_path(to_state(start), to_state(goal), path, wind.data(), v, max_kappa,
                                     waypoint_distance, &info);
        return py::make_tuple(to_array(path), info.arrival_time, info.type);
    });

    // An angle of 0 is no limit
    m.def("get_trochoid_path_3d", [](const State &start, const State &goal, const Wind &wind, double v,
                                     double max_kappa, double waypoint_distance, double max_climb_rate,
                                     double max_descent_rate, double max_flight_path_angle_rad, int max_full_loops)
    {
        trochoids::VerticalConstraints limits;
        limits.max_climb_rate = max_climb_rate;
        limits.max_descent_rate = max_descent_rate;
        limits.enforce_flight_path_angle = max_flight_path_angle_rad > 0;
        limits.max_flight_path_angle_rad = max_flight_path_angle_rad;
        limits.allow_full_loop_extension = max_full_loops > 0;
        limits.max_full_loops = max_full_loops;

        std::vector<trochoids::XYZPsiState> path;
        trochoids::VerticalPlanInfo info;
        trochoids::get_trochoid_path_3d(to_state(start), to_state(goal), path, wind.data(), v, max_kappa,
                                        limits, waypoint_distance, &info);
        return py::make_tuple(to_array(path), info.valid, info.vertical_feasible, to_string(info.case_used),
                              info.xy_time_sec, info.required_vertical_time_sec, info.added_extension_time_sec,
                              info.loops_added_start, info.loops_added_end, info.estimated_full_loops_needed);
    });

    m.def("get_length", [](const State &start, const State &goal, const Wind &wind, double v, double max_kappa)
    {
        return trochoids::get_length(to_state(start), to_state(goal), wind.data(), v, max_kappa);
    });
}
