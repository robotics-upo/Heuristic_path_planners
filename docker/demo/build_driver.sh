#!/bin/bash
# Link the driver against the authors' unchanged libraries: once for master, once for branch edf_properties.
set -e
# Without ROS, libAStar.so misses angleBetweenThreePoints (compiled only with ROS). The driver never calls it.
skip="-Wl,--unresolved-symbols=ignore-in-shared-libs"
oct="-I/opt/ros/noetic/include -L/opt/ros/noetic/lib -loctomap -loctomath -Wl,-rpath,/opt/ros/noetic/lib"
g++ -std=c++17 -O2 -DCOMPUTE_STATISTICS -I/ws/src/heuristic_planners/include /ws/demo/driver.cpp -o /ws/driver \
  -L/ws/plain -Wl,-rpath,/ws/plain -Wl,--no-as-needed \
  -lLazyThetaStarM1Mod -lLazyThetaStarM1 -lLazyThetaStarM2 -lLazyThetaStar -lThetaStarM1 -lThetaStarM2 -lThetaStar \
  -lAStarM1 -lAStarM2 -lAStar -lAlgorithmBase $oct $skip
g++ -std=c++17 -O2 -DCOMPUTE_STATISTICS -DEDF_BRANCH -I/ws/edf/include /ws/demo/driver.cpp -o /ws/driver_edf \
  -L/ws/edf_plain -Wl,-rpath,/ws/edf_plain -Wl,--no-as-needed \
  -lLazyThetaStarM1 -lLazyThetaStar -lThetaStar -lAStarM1 -lAStar -lAlgorithmBase $oct $skip
