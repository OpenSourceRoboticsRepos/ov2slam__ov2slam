# CLAUDE.md

## What this is

OV²SLAM (Ferrera et al., RA-L 2021): a real-time visual SLAM for stereo and monocular cameras.
Tracking uses Lucas-Kanade optical flow (keyframe-to-frame with a constant-velocity prior), mapping
triangulates new points at keyframe rate and tracks the local map with BRIEF descriptors, local
bundle adjustment uses an anchored inverse-depth parametrization (Ceres), and loop closing uses the
online bag-of-words iBoW-LCD (no pre-trained vocabulary). It is a ROS 1 catkin package: images come
from ROS topics (rosbag play), results are written as trajectory text files at the end of the sequence.

## Build

Dependencies: ROS (Kinetic/Melodic tested, Noetic works), OpenCV 3/4 (+ contrib for BRIEF; the
CMakeLists sets `WITH_OPENCV_CONTRIB ON`), Eigen >= 3.3, pcl_ros, Ceres deps (glog, gflags,
SuiteSparse, BLAS), Boost, OpenMP; optional OpenGV (used for the paper's results).

```
./build_thirdparty.sh        # Thirdparty/obindex2, ibow_lcd, Sophus, ceres-solver (2.0, -march=native)
catkin_make --pkg ov2slam    # or catkin build; CMakeLists forces Release and -march=native
```

The loop closer is compiled in only if `Thirdparty/ibow_lcd/build/liblcdetector.so` exists.
Ceres and OpenGV must be built with the same `-march=native` as OV²SLAM (otherwise Eigen alignment
crashes).

## Run

```
rosrun ov2slam ov2slam_node parameters_files/accurate/euroc/euroc_stereo.yaml
rosbag play MH_01_easy.bag          # topics /cam0/image_raw, /cam1/image_raw
```

The node detects the end of the sequence itself (no image for 100x the frame period), writes
`ov2slam_traj.txt` (per-frame `t x y z qx qy qz qw`, left camera, world = first frame),
`ov2slam_traj_kitti.txt`, `ov2slam_kfs_traj.txt`, and with loop closing
`ov2slam_full_traj_wlc.txt` / `ov2slam_full_traj_wlc_opt.txt` (frame index instead of time,
after a final pose-graph optimization) in the current directory, then shuts down ROS.
`benchmark_scripts/euroc_bench.sh` is the authors' (hard-coded paths) EuRoC loop.

Parameter presets: `parameters_files/{accurate,average,fast}/{euroc,kitti,tartanair}`; `accurate` =
paper's full method (stereo with LC), `fast` = OV²SLAM-Fast. Parameters are documented in README.md.

## Architecture

- `src/ov2slam_node.cpp`: ROS node; subscribes to the camera topics, syncs stereo pairs, feeds `SlamManager`.
- `src/ov2slam.cpp` (`SlamManager`): main loop, end-of-sequence detection, result writing.
- `src/visual_front_end.cpp`, `feature_tracker.cpp`, `feature_extractor.cpp`: KLT tracking, keypoint detection, keyframe decision.
- `src/mapper.cpp`, `map_manager.cpp`, `map_point.cpp`, `frame.cpp`: keyframes, triangulation, local map tracking.
- `src/estimator.cpp`, `optimizer.cpp`, `ceres_parametrization.cpp`: local BA (anchored inverse depth), pose graph.
- `src/loop_closer.cpp`: iBoW-LCD loop detection, P3P/PnP verification, pose-graph + loose BA.
- `src/multi_view_geometry.cpp`: P3P/5-point RANSAC (OpenGV or OpenCV fallback).
- `Thirdparty/`: bundled Ceres 2.0, Sophus, obindex2, ibow_lcd (modified to a shared lib), backward-cpp.

## Docker (replication)

- `Dockerfile` (ROS Noetic, Ubuntu 20.04, OpenCV 4.2 + contrib from apt, OpenGV pinned, bundled
  Thirdparty built as in `build_thirdparty.sh` with `JOBS` parallel jobs). Usage in its header.
- `docker/fetch_euroc.sh` + `docker/remote_zip.py`: fetch EuRoC sequences in ASL format from the
  ETH Research Collection (range requests, only the needed inner zip).
- `docker/run_demo.sh` (entrypoint): ASL -> rosbag (`docker/asl_to_bag.py`), roscore + node + real-time
  `rosbag play`, wait for the node's own shutdown, then `docker/eval_ate.py` (ATE RMSE, SE3 alignment,
  poses moved to the body frame with `body_T_cam0`) and `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain --build-arg JOBS=3 -t osrr/ov2slam__ov2slam:demo .
docker/fetch_euroc.sh <data> V1_01_easy
docker run --rm --name osrr_ov2slam --user $(id -u):$(id -g) -v <data>:/data osrr/ov2slam__ov2slam:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ov2slam__ov2slam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ov2slam__ov2slam:demo osrr/ov2slam__ov2slam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
