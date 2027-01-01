---
venue: IROS
year: 2022
repo: robotics-upo__Heuristic_path_planners
url: https://github.com/robotics-upo/Heuristic_path_planners
commit: 768b50e
paper: Fast Cost-aware Lazy-Theta over Euclidean distance functions for 3D planning of aerial robots in building-like environments
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.py, docker/demo/driver.cpp, docker/demo/btmap.py, docker/demo/node_run.py, docker/demo/build_driver.sh
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (OctoMaps of a maze and of a building)
demo: "README 3D example without RViz, driver against node, then the planners on 20 random pairs in the maze and 20 around the building, with own path checks and the ratios of the authors' later Table 1"
run_command: "docker build -f docker/Dockerfile.demo -t osrr/robotics-upo__heuristic_path_planners:demo . && docker run --init --rm --cpus=2 --memory=6g osrr/robotics-upo__heuristic_path_planners:demo"
result: partial
result_detail: "6 of 7 claims hold: all 15 ratios to A* agree with the authors' later preprint on 3 scenarios, and paths are safer and smoother; the shorter computation time of the IROS abstract does not appear (2.0 to 3.8 times slower than A* with the same cost); 780 of 780 paths valid"
fixes: "none to the authors' code; own driver, since the preprint's test points are not published"
image_size: 4.22 GB
build_minutes: 5
work_minutes: 165
date: "2026-12-31"
---

## Summary

The package builds and runs unchanged. The planner of the paper, Lazy Theta* with cost M1, gives valid paths that keep more distance to obstacles than plain A* and turn less than A* with the same cost. Its ratios to A* agree with the figures the authors published later, on all three scenarios we could rebuild. It is not faster: it takes 2.0 to 3.8 times as long as A* with the same cost.

**Label.** The rule written before the first build gives `partial` when the software checks hold and at least four of seven claims do. Six hold. The one that fails is the computation time stated in the IROS abstract.

**Source of the numbers.** The IROS paper is closed access; we read only its abstract. The reference numbers are **not from the IROS paper**. They come from Table 1 of the authors' later preprint (arXiv 2505.24024), which tests the IROS planner again under the name CALT*+M1.

**The sources disagree on time.** The IROS abstract says the approach "considerably reduces the computation time" against other planners with the same distance cost. The preprint says the IROS paper showed times similar to A*. The preprint's own table has the planner 2.6 to 3.7 times slower than A*. Our runs agree with that table.

## Repository

- A*, Theta* and Lazy Theta*, each plain and with two costs (M1, M2), and a variant `LazyThetaStarM1Mod`. ROS node with services; the libraries also build without ROS.
- The launch default `costlazythetastar` is a valid name and selects Lazy Theta* M1. An unknown name falls back to A* with a warning.
- Maps: `maze` looks like the preprint's S4, `mbzirc_challenge3` (a building with windows) like S5 and S6. S1 to S3 are not on this branch as maps and were not tested.
- The shipped cost is not the distance itself but `100*exp(-2*|d - 0.4|)`, with weight 4 and a line-of-sight limit of 2 m.
- The branch `edf_properties` (8356d4a) ships the preprint's settings: weight 500, limit 1 m, cost 1/distance.

## Steps

1. Read the code, the preprint and the maps, then wrote the criterion before the first build.
2. Built the package with catkin, unchanged and with the default options. `BUILD_DEBUG` is OFF by default in `CMakeLists.txt`; the README says ON.
3. Built the same sources without ROS and linked a driver that fills the grid as the node does. The first link failed (see Defects).
4. Compared driver and node on the README example: same path and same explored nodes for all 10 planners.
5. Drew 20 random start and goal pairs per scenario (fixed seed), because the authors' points are not published. S4: maze, at least 10 m apart. S5: from one facade to an adjacent one. S6: from outside to a room behind the windows.
6. Ran three settings: **A**, this commit as shipped; **B**, this commit with weight 500, limit 1 m and cost 1/distance; **C**, the authors' branch `edf_properties`. A pilot with 3 pairs came first. After it the repetitions were fixed: C 20 (S6: 5), A 5, B 3.

## Result

Lazy Theta* M1 divided by A* M1, mean of 20 pairs. The claims K1 to K5 are judged on C. Heading change uses the authors' formula.

| Ratio | | S4 maze | S5 facades | S6 window | |
| --- | --- | --- | --- | --- | --- |
| Time | preprint | 3.57 | 2.58 | 2.81 | |
| | C | 3.91 | 2.39 | 2.16 | K1, factor 1.5: HOLDS |
| | B | 4.37 | 3.01 | 2.70 | |
| | A | 3.75 | 2.00 | 2.29 | |
| Length | preprint | 0.988 | 0.969 | 0.972 | |
| | C | 0.988 | 0.955 | 0.963 | K2, ±0.05: HOLDS |
| | B | 0.992 | 0.957 | 0.986 | |
| | A | 0.961 | 0.933 | 0.956 | |
| Explored nodes | preprint | 1.004 | 0.997 | 0.999 | |
| | C | 0.998 | 0.988 | 0.991 | K3, ±0.05: HOLDS |
| | B | 0.997 | 0.989 | 0.988 | |
| | A | 0.913 | 0.490 | 0.639 | |
| Distance to obstacles | preprint | 0.991 | 0.989 | 0.987 | |
| | C | 1.002 | 0.979 | 0.977 | K4, ±0.05: HOLDS |
| | B | 0.987 | 0.970 | 0.991 | |
| | A | 0.970 | 1.013 | 1.023 | |
| Heading change | preprint | 0.588 | 0.430 | 0.670 | |
| | C | 0.533 | 0.452 | 0.584 | K5, ±0.15: HOLDS |
| | B | 0.518 | 0.447 | 0.574 | |
| | A | 0.437 | 0.443 | 0.488 | |

All planners with the shipped settings (A), means of 20 pairs. Distance is the mean along the path; heading is the mean change in degrees.

| Planner | S4 ms | S5 ms | S6 ms | Distance S4 / S5 / S6, m | Heading S4 / S5 / S6 |
| --- | --- | --- | --- | --- | --- |
| A* | 191 | 8.0 | 36 | 0.87 / 1.17 / 2.50 | 44 / 48 / 45 |
| A* M1 | 240 | 21 | 347 | 1.72 / 1.88 / 2.78 | 45 / 44 / 47 |
| A* M2 | 241 | 22 | 338 | 1.72 / 1.88 / 2.79 | 46 / 44 / 47 |
| Theta* | 761 | 8.4 | 39 | 0.99 / 1.31 / 2.56 | 29 / 20 / 19 |
| Theta* M1 | 592 | 33 | 551 | 1.34 / 1.71 / 2.73 | 38 / 41 / 30 |
| Theta* M2 | 1087 | 64 | 2089 | 1.68 / 1.92 / 2.76 | 30 / 33 / 35 |
| Lazy Theta* | 313 | 4.1 | 14 | 1.01 / 1.31 / 2.56 | 30 / 20 / 19 |
| **Lazy Theta* M1** | 911 | 50 | 768 | 1.67 / 1.91 / 2.84 | 20 / 19 / 23 |
| Lazy Theta* M1Mod | 394 | 16 | 127 | 1.49 / 1.72 / 2.72 | 18 / 18 / 19 |
| Lazy Theta* M2 | 847 | 51 | 1580 | 1.66 / 1.88 / 2.82 | 20 / 20 / 21 |

| Criterion | Observed | |
| --- | --- | --- |
| K6 M1 faster than A* M1, A* M2, Theta* M1, Theta* M2 and Lazy Theta* M2 in every scenario | faster than Theta* M2 in all three; level with Lazy Theta* M2 (faster in S6 only); slower than both cost-aware A* and Theta* M1 | FAILS |
| K7 more distance than plain A* and Lazy Theta*, smaller heading change than A* M1 | in all three scenarios | HOLDS |
| K8 paths solved, connected, free of collision (own checker) | 780 of 780 | HOLDS |
| K9 README example; driver equals node | 10 of 10 planners | HOLDS |

`LazyThetaStarM1Mod`, which skips the line-of-sight count in the cost, is faster than A* M1 around the building (mean ratios 0.60 and 0.34) but not in the maze (1.52). It keeps less distance than M1. We do not know which variant the IROS paper timed.

Times: Intel i7-7700T, 2 CPUs per container, load about 2 with another job beside ours. Only ratios are compared.

Demo output (158 s, excerpt; exit code 1 because of K6):

```
[demo] PASS driver and node give the same path and explored nodes: 3 of 3
[demo] PASS K1 time ratio within a factor 1.5 of Table 1: S4 S5 = yes yes
[demo] PASS K5 heading change ratio within 0.15: S4 S5 = yes yes
[demo] FAIL K6 Lazy Theta* M1 faster than the other cost-aware planners tested: [False, False]
[demo] PASS K8 paths solved, connected, free of collision: 160 of 160
[demo] RESULT: FAIL (9/10 checks, 158 s)
```

## Defects

Seen in a run:

- `LazyThetaStarM1.cpp`, `SetVertex`: `G_max` is never updated, so the last closed neighbour becomes the parent, not the cheapest. This happened in 87 to 93 % of the parent searches. A corrected copy changes 116 of 120 paths, but path cost only by -1.1 to +0.3 % on average, and time by -7 to +2 %. The authors corrected it in `edf_properties`.
- `LazyThetaStarM1.cpp`, `ComputeCost`: the open-list key `gplush` is not refreshed after a better cost is found. Correcting this too keeps the mean cost within 0.8 % of the original. Also corrected in `edf_properties`.
- `grid3d.hpp`, `computeGrid`: the squared distance is used as the distance. The cost peaks at 0.63 m instead of `robot_radius` = 0.4 m, and falls from 100 there to 57 at 0.35 m, so cells nearer to the wall are cheaper. The authors note and correct it in `edf_properties`.
- Line-of-sight limit: 1.0 m becomes 4 cells and 2.0 m becomes 9, because 0.2 is stored as a float and the division is rounded down. The comparison is also strict, so 1.0 m means less than 0.8 m.
- The libraries built without ROS do not link into a program: `angleBetweenThreePoints` is compiled only with ROS. Our driver tells the linker to ignore it and never calls it.

Found by reading only (the second was checked in our copy of the formula):

- `LazyThetaStarM2.cpp`, `SetVertex`: the same missing `G_max` update; the cost weight is also left out there.
- `Vec3i::toEigen` returns (x, y, y), so the heading metric ignores z: a 45° climb counts as no turn. With true 3D angles the ratios in C are 0.55, 0.53 and 0.57, so the conclusion stays.

No memory leak was found: the source node created for each query is deleted, and memory stays nearly constant.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robotics-upo__Heuristic_path_planners.git
cd robotics-upo__Heuristic_path_planners
docker build -f docker/Dockerfile.demo -t osrr/robotics-upo__heuristic_path_planners:demo .
docker run --init --rm --cpus=2 --memory=6g osrr/robotics-upo__heuristic_path_planners:demo
```

All tables (about 2 h 20 min in total; `<out>` writable by uid 1000). Run once per line:

```
docker run --init --rm --cpus=2 --memory=6g -v <out>:/out osrr/robotics-upo__heuristic_path_planners:demo \
  python3 /ws/demo/run_demo.py --full --out /out <options>
# --steps C --scens S4,S5 --reps 20
# --steps C --scens S6 --reps 5
# --steps node,A --reps 5
# --steps B --reps 3
```

## Limitations / notes

- The start and goal points are ours, and S5 and S6 follow the preprint's one-line descriptions. The agreement is between means over different random points.
- K1 to K5 rest on the branch `edf_properties`, not on the assigned commit. B, the assigned commit with the same settings, would pass the same limits.
- S6 has 5 repetitions in C, not 20: the full number would take more than an hour. Paths and node counts do not depend on it.
- In B and C the world ends at the map border, because the distance is not defined beyond it.
- Distances come from an own nearest-neighbour search over the map cells. It agrees with the authors' grid in 98.6 % of 20000 cells; we did not trace the rest.
- The 2D planners and the Python test scripts were not run.

## Reviewer note (2026-12-31)

The time, length, explored-node and heading ratios of all nine setting/scenario pairs were recomputed from the raw paths with separate code and agree with the table (heading within 0.01). A separate collision test on the raw maps finds 0 hits in all 780 paths of setting A and in the 420 paths of B and C, and all paths join their start and goal. The missing `G_max` update and the squared distance were confirmed in the source.

## Test of this branch (2027-01-01)

Repeated on a second computer (shared, 2 CPUs for the container, load 1.5 to 3 with another job beside ours).

- Upstream `master` is still 768b50e. Image built with `docker/Dockerfile.demo`; the demo gives the same result as before: 9 of 10 checks, K6 fails, exit code 1.
- Settings A and C were repeated on S4, S5 and S6 with the repetitions of the log (A 5; C 20, S6: 5). B was not repeated. Here the planners took turns: in every round each planner solved all pairs once, in reversed order in every second round.
- All ratios were computed again from the raw output with a separate script: clearance from the authors' own grid, heading also with the authors' compiled function (the same values), and a separate collision test (0 of 960 paths with a collision; all paths join their start and goal).

Lazy Theta* M1 divided by A* M1, mean of 20 pairs:

| Ratio | Setting | S4 | S5 | S6 |
| --- | --- | --- | --- | --- |
| Time (range over the rounds) | C | 3.69 (2.5 to 5.0) | 2.21 (2.0 to 2.6) | 2.24 (2.1 to 2.4) |
| | A | 3.75 (3.5 to 4.2) | 1.91 (1.6 to 2.4) | 2.51 (2.1 to 3.0) |
| Length | C | 0.988 | 0.955 | 0.963 |
| | A | 0.961 | 0.933 | 0.956 |
| Explored nodes | C | 0.998 | 0.988 | 0.991 |
| | A | 0.913 | 0.490 | 0.639 |
| Distance to obstacles | C | 0.999 | 0.979 | 0.977 |
| | A | 0.971 | 1.014 | 1.023 |
| Heading change, as in the code | C | 0.533 | 0.452 | 0.584 |
| | A | 0.437 | 0.443 | 0.488 |
| Heading change, with z | C | 0.552 | 0.525 | 0.569 |
| | A | 0.456 | 0.384 | 0.527 |

- K1 to K5, K7 and K8 hold again and K6 fails again. In setting A, Lazy Theta* M1 is faster than Theta* M2 in all three scenarios and than Lazy Theta* M2 in S5 and S6; it is slower than A* M1, A* M2 and Theta* M1 in all three. `LazyThetaStarM1Mod` against A* M1: 1.72, 0.61 and 0.35.
- `G_max` corrected: 56 of 60 paths change, and the path cost by -0.3, -0.2 and -1.1 % on average (single paths -5.9 to +4.3 %). With `gplush` refreshed too: -0.5, -0.5 and +0.1 % (single paths -4.6 to +7.3 %).
- Squared distance: in the stored grid, cells at 0.63 m have cost 100 and cells at 0.40 m have cost 62. The formula with the distance itself gives 100 at 0.40 m.
- `Vec3i::toEigen`: the authors' function gives 0° for a 45° climb after level flight, and 45° with `(x, y, z)`. The line is the same in `edf_properties`, `ros2` and `sdf_local`.
- Link without ROS: a small program with `AStar` fails because of `angleBetweenThreePoints`. It links and finds a path when the `#endif` in `src/utils/metrics.cpp` is moved behind `calculatePathAnglesMetrics`.
- Addition to the log: the branches `neighbours` and `semantic` have a file `src/Planners/LazyThetaStarM1_IROS.cpp` (not built there; with comments on edits after the paper). It takes the mean cost of both ends of a segment. We built `master` with this file, and with the A* M1 cost marked "IROS" in `AStarM1.cpp` of these branches. With the shipped settings the time ratios are 3.91, 2.02 and 2.19, so the result does not change. No tag or branch is named for the IROS paper.
- Changes to the files since the replication: image name and comments in `docker/Dockerfile.demo`, and one empty line removed there.
- Final test from a fresh clone of this branch: image built without cache in 5 min 40 s, demo 152 s, 9 of 10 checks (K6 fails), exit code 1, time ratios in C 3.61 (S4) and 2.16 (S5).
