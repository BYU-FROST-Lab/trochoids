# Changelog

## 2.0.0 (2026-12-30)

### Upgrading from 1.12.1

Calls to `get_trochoid_path()` don't need to change. What is different:

- **Some paths arrive earlier.** The solver now also tries paths of three turns. On the paper's 12,000 test problems, they
  arrive earlier in 10%, nearly all with the goal within four turn radii. The other 90% get the same path as before.
- **ROS 1:** in a workspace that has version 1, delete the `build` and `devel` folders once, or run `catkin clean`. If
  you forget, the build stops and says so. Use `catkin build` or `catkin_make_isolated`, because plain `catkin_make`
  can't build it anymore.
- **No path is returned when the wind is as fast as the airspeed, or faster.** 1.12.1 returned paths there, but most of
  them can't be flown.
- **`get_length(start, goal, ...)` is infinity when there is no path.** It was 0.

Other code may need a small change to compile:

- The headers no longer include `<iostream>` or define the macros `EPSILON` and `M_2PI`.
- `Trochoid::Path` is now `trochoids::Path`.
- `get_trochoid_path_numerical()` and `getTrochoidNumerical()` are gone. To solve every type, set
  `use_trochoid_classification = false` in a `Trochoid`.
- `Trochoid::get_path()` is private, and `DubinsStateSpace` no longer has `distance()` or its symmetric option.

It needs CMake 3.16, so Ubuntu 18.04 and ROS Melodic are no longer supported. The tests now run with `ctest`, as the
[README](README.md#tests-and-benchmarks) says, and not with `roslaunch`.

### New

- About 25 times faster: 20 µs a path on average over the 12,000 problems, where 1.12.1 takes 500 (one core of an Apple
  M4 Pro).
- Linear switching inequalities rule out more types. A tighter long-path test also rules out types with the goal within
  four turn radii.
- `get_trochoid_path()` can also return the arrival time and the path type.
- `get_trochoid_path_3d()` stays within climb limits, and can add full turns.
- A Python module.
- It builds without ROS and in ROS 2, and needs no other library.

### Fixed

- The last waypoint has the goal's altitude. In 1.12.1 the climb stopped one step short.
- 1.12.1 could add full turns when the goal was straight ahead or at the end of a single turn. This also happened when
  planning again from a waypoint of a path.
- Planning the next leg from `path.back()` could crash, or give wrong altitudes.
- With wind that is not zero but slower than 1e-5 m/s, 1.12.1 returned a path between the wrong points.

## 1.12.1

The code of [the first paper](https://doi.org/10.1109/LRA.2023.3333167).
