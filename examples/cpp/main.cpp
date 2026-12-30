// Prints the fastest path between two poses in wind.
// Install the library first, then: cmake -B build && cmake --build build && ./build/example
#include <trochoids/trochoid_utils.h>

#include <cstdio>
#include <vector>

int main()
{
    trochoids::XYZPsiState start = {0, 0, 110, 0};  // x, y, z, heading
    trochoids::XYZPsiState goal = {500, 0, 110, 0};
    double wind[2] = {0.3, 0.5};
    double airspeed = 15;
    double max_kappa = 0.02;  // 1 / the minimum turn radius
    double waypoint_distance = 50;

    std::vector<trochoids::XYZPsiState> path;
    trochoids::PathInfo info;
    if (!trochoids::get_trochoid_path(start, goal, path, wind, airspeed, max_kappa, waypoint_distance, &info))
    {
        std::printf("no path\n");
        return 1;
    }

    std::printf("%s, %.1f s\n", info.type.c_str(), info.arrival_time);
    for (const trochoids::XYZPsiState &p : path)
    {
        std::printf("%8.2f %8.2f %8.2f %8.4f\n", p.x, p.y, p.z, p.psi);
    }
    return 0;
}
