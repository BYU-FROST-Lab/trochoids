// The install steps and the example, as in the code's README. Keep the two in sync.
import { repoUrl } from '../config';

export const cppInstall = `git clone --single-branch ${repoUrl}.git
cd trochoids
cmake -B build
cmake --build build
sudo cmake --install build`;

export const cppUse = `find_package(trochoids REQUIRED)
target_link_libraries(my_planner trochoids::trochoids)`;

export const pythonInstall = `python3 -m venv .venv
source .venv/bin/activate
pip install git+${repoUrl}.git`;

/** Run in the `src` folder of a workspace. */
export const rosInstall = `git clone --single-branch ${repoUrl}.git`;

export const pythonExample = `import trochoids

path, info = trochoids.get_trochoid_path(
    start=(0, 0, 110, 0),  # x, y, z, heading
    goal=(500, 0, 110, 0),
    wind=(0.3, 0.5),
    v=15,                  # airspeed
    max_kappa=0.02)        # 1 / the minimum turn radius

path                       # an array with a row (x, y, z, heading) for each waypoint
info.arrival_time          # 32.7 seconds
info.type                  # "RSL"`;
