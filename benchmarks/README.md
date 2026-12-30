# Benchmarks

This program measures the computation times in the paper and checks the answers. Run it from the root of the repository:

```bash
cmake -B build -DTROCHOIDS_BUILD_BENCHMARKS=ON
cmake --build build

# Table I, and the reductions in the abstract
./build/paper_benchmarks --section ablation --n 6000 --repeats 7

# the same checks on a million problems, without times
./build/paper_benchmarks --section ablation --n 500000 --repeats 0

# a million goals that a path of known duration reaches
./build/paper_benchmarks --section known --known-n 1000000

# the three-turn solver against the original method
./build/paper_benchmarks --section newton --n 5000 --repeats 7
```

The first run takes about 15 seconds and the others a few minutes each. With `--csv FILE`, `ablation` also writes a row
for each problem and configuration. The figure of the time saved, and how often three-turn paths are best at each distance,
come from those rows.

The map of path types (Fig. 3), the analysis of the tests that fall back to all six types, the planning mission, and the
flight experiment are not in this repository.

## What you should get

For goals more than eight turn radii away:

| Configuration | Root solves | Time in the paper |
|---|---:|---:|
| Exhaustive | 16.00 | 25.0 µs |
| Classification, 4R | 7.90 | 15.0 µs |
| + switching | 4.92 | 9.6 µs |
| + tighter test | 7.80 | 14.8 µs |
| Both refinements | 4.80 | 9.4 µs |

No configuration changes an arrival time, and every path passes when it is flown again. In `newton`, the paper has 31 µs
for the released solver and 9.6 ms for the original method.

The root solves are the same on every machine, but the times are not. The paper's are from one core of an Intel Core Ultra 9
285 with Ubuntu 24.04 and GCC 13.3. Each is the fastest of seven runs, averaged over the problems. For steady times, keep
the machine idle and stay on one core, on Linux with `taskset -c 2 ./build/paper_benchmarks ...`.

## How the answers are checked

- **`ablation`** compares the arrival times of every configuration with exhaustive search. It also flies each path again
  with its own equations, not the solver's, and checks the position and heading at both switches and at the goal, and the
  total time.
- **`known`** flies a random path first and takes its end as the goal. The solver may find a faster path, but it must never
  return a slower one. This also catches mistakes that every configuration makes.
- **`newton`** solves short-range problems with the released solver, and again with the original method for paths of
  three turns: Newton's method from a grid of guesses, as in Techy's dissertation (Virginia Tech, 2009). Our
  implementation of it is in [`newton_grid_baseline.h`](newton_grid_baseline.h).
