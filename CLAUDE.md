# CLAUDE.md

Guidance for working in this repository.

## What it is

Code for *Greedy Perspectives: Multi-Drone View Planning for Collaborative
Perception in Cluttered Environments* (Suresh, Rauniyar, Corah, Scherer,
IROS 2024). A C++20 planner that chooses camera poses for a team of drones
filming a group of moving actors (boxes) in a 2.5D occupancy map with
obstacles. Coverage ("pixels per area" of every actor face, with a square-root
diminishing return across views) is evaluated by rendering the scene with
OpenGL from each drone's camera. Two planners are implemented:

- `formation`: baseline; each actor gets a fixed ring of drones that is rotated
  greedily at every step.
- `sequential`: the paper's method; agents plan one after another
  (sequential greedy, submodular maximisation). Each single-agent problem is a
  finite-horizon MDP over (x, y, heading, t) solved with value iteration from
  AI-Toolbox; the reward is the marginal coverage given the agents already
  planned. Options: `iterations` (> 1 = round-robin) and
  `inter_robot_collision_constraints` (`seq` vs `nocol` configs).

## Build

Dependencies come from vcpkg (`vcpkg.json`, baseline pinned) plus apt
packages for AI-Toolbox (boost, lp_solve, eigen). `libs/AI-Toolbox` is a git
submodule (commit 9314b92) and must be checked out.

```bash
git submodule update --init
cmake -B build -S . -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
make -C build -j3
```

`res/` is copied into `build/` at configure time, so run from `build/`.

## Run

```bash
cd build
./coverage-planner experiments/merge/form.yaml        # formation baseline
./coverage-planner experiments/merge/seq.yaml         # sequential greedy
./coverage-planner experiments/merge/seq.yaml -v      # + interactive GLFW viewer
ctest --verbose                                       # 4 GoogleTest binaries
```

Each run logs `Time, PPA: t, value` per step and `Average Coverage: X`, and
writes `<prefix>_<timestamp>.csv` plus BEV images next to the config.
Experiments: `res/experiments/{corridor,forest,large,merge,split}/{form,seq,nocol,rr}.yaml`
(`starts.csv` = random start poses used by `scripts/run_exps.py`).

A GL context is always needed (hidden GLFW window), so headless runs need
Xvfb + Mesa (llvmpipe works, GL 3.3 core shaders).

## Architecture

- `src/main.cpp` - CLI: load YAML, `Planner::plan()`, print/save coverage.
- `src/planner/CoveragePlanner.cpp` - formation and sequential planners, reward.
- `src/solver/` - state/action spaces (`Space`), MDP construction (`Model`),
  sequential / round-robin solver (`Solver`, AI-Toolbox value iteration).
- `src/renderer/` - `CoverageRenderer` (offscreen GL rendering to per-face PPA),
  `BEVRenderer` (bird's-eye images).
- `src/world/` - map loading (`.npy` via cnpy), actors, agents, world.
- `src/utils/Config.cpp` - YAML config parsing; `Visualizer.cpp` - viewer.
- `scripts/` - experiment batch runner and plotting.

## Docker (replication)

`docker/my.dockerfile` is the upstream CI image (vcpkg at HEAD, needs the
submodule already checked out, runs `ctest`). The replication image is
`docker/Dockerfile.demo` (see its header): Ubuntu 22.04, vcpkg pinned to the
manifest baseline, AI-Toolbox fetched at the submodule commit if missing,
Xvfb + Mesa llvmpipe for the hidden GL window. Default command
`docker/run_demo.sh` runs ctest and the formation and sequential planners on
the `merge` scenario and prints `[demo] RESULT: PASS|FAIL`.
