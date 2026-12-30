# Trochoids

[![CI](https://github.com/BYU-FROST-Lab/trochoids/actions/workflows/ci.yml/badge.svg)](https://github.com/BYU-FROST-Lab/trochoids/actions/workflows/ci.yml)

This library finds the fastest path from one pose to another in steady wind. It is for vehicles that fly at a constant
airspeed and have a minimum turn radius, such as fixed-wing aircraft. Without wind, the result is a Dubins path. With wind,
its turns are trochoids over the ground.

It is the code for this paper:

<h3 align="center">
  Linear Switching Inequalities for Time-Optimal<br>
  Dubins Path Planning in Steady Wind
</h3>

<p align="center">
  <a href="https://oramirez2025.github.io/">Oswaldo Ramirez</a>,
  <a href="https://github.com/jaronmiller5">Jaron Miller</a>,
  <a href="https://www.ri.cmu.edu/directory/sebastian-scherer">Sebastian Scherer</a>,
  <a href="https://bradymoon.com">Brady Moon</a>
  <br>
  <a href="https://frostlab.byu.edu/trochoids/">Project page</a> ·
  <a href="https://youtu.be/-8vZQPLiLB8">Video</a> ·
  <a href="#papers">How to cite it</a>
</p>

<p align="center">
  <img src="img/candidate_types.png" width="560" alt="Six candidate paths between a start and a goal in wind. Two tests rule out all but one of them.">
</p>

The fastest path has one of six types, each made of left turns, right turns, and at most one straight. Solving all six and
keeping the best is slow, so this solver first rules out types that can't be the fastest. The arrival time is the same as
when all six are solved.

- **Fast:** a path takes 9.4 µs on average when the goal is more than eight turn radii away, 62% less than solving all six
  types. Computing the default waypoints adds about 7 µs. (One core of an Intel Core Ultra 9 285.)
- **No dependencies:** it needs only a C++17 compiler and CMake 3.16 or later. It is not tested on Windows.
- **C++, Python, ROS 1, and ROS 2** all build from this one repository.

If you are coming from version 1, the [changelog](CHANGELOG.md) says what is different.

## Install

On Ubuntu, `sudo apt install build-essential cmake git python3-dev python3-venv` gets what the C++ and Python steps need.

### C++

```bash
git clone --single-branch https://github.com/BYU-FROST-Lab/trochoids.git
cd trochoids
cmake -B build
cmake --build build
sudo cmake --install build
```

`--single-branch` skips the branch that holds the project page.

Then, in your own `CMakeLists.txt`:

```cmake
find_package(trochoids REQUIRED)
target_link_libraries(my_planner trochoids::trochoids)
```

Or let CMake fetch it, without installing anything:

```cmake
include(FetchContent)
FetchContent_Declare(trochoids
  URL https://github.com/BYU-FROST-Lab/trochoids/archive/refs/tags/v2.0.0.tar.gz)
FetchContent_MakeAvailable(trochoids)
target_link_libraries(my_planner trochoids::trochoids)
```

Then configure your project with `-DCMAKE_BUILD_TYPE=Release`, or CMake compiles the library without optimization.

### Python

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install git+https://github.com/BYU-FROST-Lab/trochoids.git
```

It needs Python 3.8 or later, and a C++ compiler to build it.

### ROS 1 and ROS 2

Clone this repository into the `src` folder of your workspace with the same `git clone` line, then run `catkin build` or
`colcon build`. In a package that uses it, add `<depend>trochoids</depend>` to `package.xml`, and this to `CMakeLists.txt`:

```cmake
# ROS 1
find_package(catkin REQUIRED COMPONENTS roscpp trochoids)
include_directories(${catkin_INCLUDE_DIRS})
target_link_libraries(my_node ${catkin_LIBRARIES})

# ROS 2
find_package(trochoids REQUIRED)
target_link_libraries(my_node trochoids::trochoids)
```

- Plain `catkin_make` can't build it. Use `catkin build` or `catkin_make_isolated`.
- If the workspace already has version 1, delete its `build` and `devel` folders once before you build. If you used
  `catkin build`, then `catkin clean` does that.
- This builds only the C++ library. ROS runs Python nodes with the system's Python, which doesn't see a virtual
  environment, so install the module there:

  ```bash
  sudo apt install python3-pip python3-dev
  pip install --break-system-packages git+https://github.com/BYU-FROST-Lab/trochoids.git
  ```

  Ubuntu 24.04 and later need `--break-system-packages`. Leave it out on older ones, which don't know it.

## Use

### C++

```cpp
#include <trochoids/trochoid_utils.h>

trochoids::XYZPsiState start = {0, 0, 110, 0};  // x, y, z, heading
trochoids::XYZPsiState goal = {500, 0, 110, 0};
double wind[2] = {0.3, 0.5};
double airspeed = 15;
double max_kappa = 0.02;       // 1 / the minimum turn radius
double waypoint_distance = 0;  // 0 gives the default

std::vector<trochoids::XYZPsiState> path;  // new waypoints go at the end
trochoids::PathInfo info;                  // optional
bool found = trochoids::get_trochoid_path(start, goal, path, wind, airspeed, max_kappa,
                                          waypoint_distance, &info);
// info.arrival_time is 32.7 s and info.type is "RSL"
```

[`examples/cpp`](examples/cpp) is a complete project. The other functions are in
[`trochoid_utils.h`](include/trochoids/trochoid_utils.h).

### Python

```python
import trochoids

path, info = trochoids.get_trochoid_path(
    start=(0, 0, 110, 0),  # x, y, z, heading
    goal=(500, 0, 110, 0),
    wind=(0.3, 0.5),
    v=15,                  # airspeed
    max_kappa=0.02)        # 1 / the minimum turn radius

path                       # an array with a row (x, y, z, heading) for each waypoint
info.arrival_time          # 32.7 seconds
info.type                  # "RSL"
```

`help(trochoids)` lists everything.

To compare many goals, use the arrival time and not the length, because in wind the shortest path is not always the
fastest. A large `waypoint_distance`, such as 1e6, saves the time of computing waypoints that you don't need.

### Inputs and results

| | Meaning |
|---|---|
| Units | meters, seconds, and radians |
| Axes | z points up, and a left turn goes from x toward y. If your z points down, as in PX4, change the sign of z, and read left as right |
| Heading | where the vehicle points, which in wind is not where it is going. 0 is along x, and it grows toward y. Along a path it can jump by 2π |
| Wind | the velocity of the air, so `(5, 0)` blows toward +x, not from it |
| `max_kappa` | 1 / the minimum turn radius without wind |
| `waypoint_distance` | about how far apart the waypoints are. 0 to 0.01 gives the default, one per degree of turn and 100 per straight |
| Path type | the order of the left turns, right turns, and straight, such as `RSL` |

### Climbs and descents

`get_trochoid_path` spreads a change in altitude evenly over the waypoints, however steep that is. The default waypoints
are closest together in the turns, so the climb is steepest there. `get_trochoid_path_3d` climbs at a steady rate, and
stays within a climb rate, a descent rate, or a flight path angle. When the path is too short for the climb, it can add
full turns at the end:

```python
path, info = trochoids.get_trochoid_path_3d(
    start=(0, 0, 0, 0), goal=(200, 0, 100, 0), wind=(-10, 0), v=20, max_kappa=0.02,
    max_climb_rate=2.5, max_full_loops=5)

info.xy_time_sec           # the arrival time, 51.4 seconds
info.loops_added_end       # 1
```

If the limits can't be met, `info.valid` is false. Only full turns are added, so a path with added turns is not always the
fastest one possible.

In C++, the limits go in a `VerticalConstraints`. The flight path angle only counts with `enforce_flight_path_angle` on.
To add turns, turn on `allow_full_loop_extension` and set `max_full_loops`.

### Limits

- The wind has to be the same along the whole path, and slower than the airspeed. If it is as fast or faster, no path is
  returned, even where there is one: `get_trochoid_path` returns false in C++ and an empty path in Python, and
  `get_length` returns infinity.
- It is tested with airspeeds of 3 to 50 m/s and wind up to 0.95 of the airspeed. Outside that, it can in rare cases
  return a path that is not the fastest.
- Large coordinates lose precision, and the solver can then miss the fastest path. With map coordinates such as UTM,
  subtract the start position first. Airspeed times the distance to the goal should stay below about 1e8 m²/s, which is
  5,000 km at 20 m/s.

## How it works

The method is Algorithm 1 in the paper. This is where its steps are in [`src/trochoids.cpp`](src/trochoids.cpp):

| Algorithm 1 | Code |
|---|---|
| The loop over the intervals | `trochoid_classification()` |
| SolveDubins | `dubins_solve()` |
| MovingGoalFrame | the start of `getTrochoid()` |
| QuadrantTransitions | `decision_pts()` |
| LongPathTest | `passes_long_path_test()` |
| DubinsLength | `dubins_matrix()` in [`src/DubinsStateSpace.cpp`](src/DubinsStateSpace.cpp) |
| QuadrantPair | `find_quadrant()` in the same file |
| DecisionTable | `del_picker()` |
| LinearSwitchingPrune | `switching_signs()` and `switching_cell()` |
| SolveTypes | `getTrochoid()` for LSL and RSR, `exhaustive_numerical_solve()` for LSR and RSL, `BBB_solve()` for LRL and RLR |

For comparisons, the class `Trochoid` has options that turn parts of the method off. `use_trochoid_classification`,
`use_tight_long_path`, and `use_switching_functions` change only the computation time. Without `include_BBB`, the paths of
three turns are left out, and some paths arrive later.

## Tests and benchmarks

```bash
sudo apt install libgtest-dev
cmake -B build -DTROCHOIDS_BUILD_TESTS=ON
cmake --build build -j4
(cd build && ctest -j4)
```

On macOS, get GoogleTest with `brew install googletest`. For the Python module, run `pip install pytest` and
`pytest python`.

[`benchmarks`](benchmarks) has the program behind the computation times in the paper, and how to run it.

## Papers

If you use this in your work, please cite the paper on this method:

```bibtex
@misc{ramirez2026linear,
  title  = {Linear Switching Inequalities for Time-Optimal {Dubins} Path Planning
            in Steady Wind},
  author = {Ramirez, Oswaldo and Miller, Jaron and Scherer, Sebastian and Moon, Brady},
  year   = {2026}
}
```

It builds on [our earlier paper](https://doi.org/10.1109/LRA.2023.3333167)
([arXiv](https://arxiv.org/abs/2306.11845)), whose code was version 1:

```bibtex
@article{moon2023timeoptimal,
  title   = {Time-Optimal Path Planning in a Constant Wind for Uncrewed Aerial Vehicles
             Using {Dubins} Set Classification},
  author  = {Moon, Brady and Sachdev, Sagar and Yuan, Junbin and Scherer, Sebastian},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2024},
  volume  = {9},
  number  = {3},
  pages   = {2176--2183},
  doi     = {10.1109/LRA.2023.3333167}
}
```

The code also builds on:

- [Techy and Woolsey (2009)](https://doi.org/10.2514/1.44580): the equations of a trochoidal path
- [McGee et al. (2005)](https://doi.org/10.2514/6.2005-6186) and
  [Wu and Chen (2025)](https://doi.org/10.2514/1.G008932): solving paths of three turns
- [Shkel and Lumelsky (2001)](https://doi.org/10.1016/S0921-8890(00)00127-5) and
  [Lim et al. (2023)](https://www.research-collection.ethz.ch/handle/20.500.11850/615185): the classification of Dubins
  paths and the long-path condition
- [OMPL](https://ompl.kavrakilab.org): the code of the Dubins solver

## License

[BSD 3-Clause Clear](LICENSE). `DubinsStateSpace` is based on OMPL and has the [BSD 3-Clause license](NOTICE-OMPL).
