---
venue: RAL
year: 2024
repo: SYSU-STAR__STAR-Searcher
url: https://github.com/SYSU-STAR/STAR-Searcher
commit: 6656b1f
paper: "Star-Searcher: A Complete and Efficient Aerial System for Autonomous Target Search in Complex Unknown Environments"
languages: C++, C
ros: ROS 1 Noetic (Gazebo 11)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/demo.launch, docker/demo_monitor.py, docker/make_small_box.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "yes"
data: "downloaded Gazebo models (osrf/gazebo_models subset + Fuel Euro pallet, ~90 MB); worlds bundled"
demo: Headless Gazebo MAP1 world, UAV with VLP-16 + camera, Star-Searcher triggered automatically and run until the FSM reports FINISH (no frontier left) or DEMO_DURATION
run_command: docker build -t osrr/sysu-star__star-searcher:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/sysu-star__star-searcher:demo
result: partial
result_detail: "MAP1: search finished (no frontier) after 130 s sim / 171 m, 132 planning cycles, explored-voxel ratio 0.019 -> 0.066, 19351/19351 occupied voxels inspected within 3.5 m, all 8 AprilTags on inspected surfaces; CPU-only run fails (sensors 2-3 Hz)"
fixes: Gazebo models missing from the dead/incomplete online database baked in (osrf/gazebo_models pinned, Fuel Euro pallet renamed, stand-in small_box mesh); VirtualGL EGL for GPU rendering of the GPU lidar/camera under Xvfb; headless launch with gui false; automatic start trigger instead of RViz 2D Nav Goal
image_size: 5.0 GB
build_minutes: 10
work_minutes: 65
date: "2026-12-13"
---

## Summary

Star-Searcher builds as-is with `catkin_make` on ROS Noetic. Its Gazebo simulation runs headless in Docker once two things are in place: the world models it loads are provided locally, and Gazebo's sensors are rendered on the NVIDIA GPU through VirtualGL. On MAP1 the planner explored the environment until no frontier remained. That took 130 s of simulated time and 171 m of flight, with every occupied surface voxel observed within the 3.5 m belief distance. The demo prints `[demo] RESULT: PASS`.

## Repository

- Catkin workspace `Star-Searcher/` with about 40 packages. The search planner is a FUEL derivative (`exploration_manager`, `plan_env`, `active_perception`, `bspline_opt`, LKH TSP). Also included are vendored RotorS, mav_comm, the velodyne simulator, the realsense Gazebo plugin, the `apriltag` model and the worlds MAP1/MAP2.
- The upstream workflow uses 4 roslaunch commands with the Gazebo GUI and RViz, and starts the search with a "2D Nav Goal" click.
- The drone is teleported along the planned trajectory by `gazebo_control`. Sensors are a VLP-16 GPU lidar (30 Hz) and a D435 colour camera. The map fuses camera and lidar and keeps, for each voxel, the minimum distance from which it was observed. `random_obstacle` places 8 AprilTag targets and 5 boxes at random.
- No upstream Dockerfile.

## Steps

1. Wrote the `Dockerfile` (osrf/ros:noetic-desktop-full + nlopt, armadillo, glog, protobuf, octomap, Xvfb). `catkin_make` built every package on the first try, in about 2 min.
2. Wrote `docker/demo.launch`. It includes `env_simulator.xml` with `gui:=false`, `uav_simulation.launch` and `search_map1.launch`/`search_map2.launch`. I also wrote `docker/demo_monitor.py`: it waits for odometry, publishes `/move_base_simple/goal` as the trigger, and reports the results from `/result/voxel_ratio`, `/cam_lidar/min_observed_dist`, `/start_flag` and `/gazebo/model_states`.
3. First run: about 115 s passed before odometry arrived, and then `explored 0.0000`, `PLAN_TRAJ -> FINISH`. gzserver was stalled while fetching `model://` resources from the online model database. Two of them, `europallet` and `small_box`, return 404 there (`http://models.gazebosim.org/small_box/model.tar.gz 404`). Fix: bake the models into the image. Eight models come from osrf/gazebo_models at pinned commit 8163eb4. `europallet` comes from Fuel "OpenRobotics/Euro pallet" v3, with the mesh renamed to `europallet.dae`. For `small_box`, a 0.4 x 0.23 x 0.18 m box (the size of its collision geometry in the world) is written by `docker/make_small_box.py`. Also set `GAZEBO_MODEL_DATABASE_URI=""`. Gazebo now starts in about 7 s.
4. Second run: the map was still empty and the FSM reached FINISH immediately. `rostopic hz`: `/velodyne_points` at 2.2 Hz and `/camera/color/image_raw` at 3.1 Hz, because `glxinfo` reported Mesa llvmpipe on Xvfb. Fix: VirtualGL 3.1.1 with `VGL_DISPLAY=egl`, which sends GLX rendering to the RTX 3090 (`OpenGL renderer string: NVIDIA GeForce RTX 3090`). Lidar then ran at 30 Hz and the camera at 51 Hz, gzserver used about 650 MB of GPU memory, and the search ran.
5. Set the PASS rule: explored ratio at least doubled and up by more than 0.02, more than 20 m flown, and at least 3 planning cycles. Added a non-root user. Checked the scripts with pyflakes (clean).
6. CPU-only check (`-e NVIDIA_VISIBLE_DEVICES=void`): `explored 0.0000 -> 0.0000`, 1 planning cycle, then FINISH, `RESULT: FAIL`. A GPU is therefore required in practice.

## Result

```
[demo] rendering on the NVIDIA GPU via VirtualGL/EGL
[demo] initial explored-voxel ratio 0.0186, sending start trigger
[demo] t=   10s state=EXEC_TRAJ explored=0.0349 flown=11.7m
[demo] t=   60s state=PUB_TRAJ explored=0.0478 flown=78.1m
[demo] t=  120s state=EXEC_TRAJ explored=0.0655 flown=157.7m
[demo] FSM: 132 planning cycles, states seen ['EXEC_TRAJ', 'FINISH', 'INIT', 'PLAN_TRAJ', 'PUB_TRAJ', 'WAIT_TRIGGER'], last state FINISH
[demo] search time 130.0 s (sim), flight distance 171.4 m
[demo] explored-voxel ratio 0.0186 -> 0.0660
[demo] occupied voxels inspected within 3.5 m: 19351 / 19351 (100.0 %)
[demo] AprilTag targets on inspected surface: 8 / 8 [...]
[demo] RESULT: PASS
```

The whole `docker run` took 2.5 min of wall time. For scale, the paper's Table I gives Star-Searcher 153 s / 192 m on SubT (68 x 18 x 2 m) and 217 s / 282 m on Maze I, both at 100 % completeness. Those scenes are not the MAP1 world bundled in the repo, so the numbers cannot be compared directly. The run here does reach the same kind of outcome: a complete search that finishes on its own, with all surfaces inspected.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SYSU-STAR__STAR-Searcher.git
cd SYSU-STAR__STAR-Searcher
docker build -t osrr/sysu-star__star-searcher:demo .
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/sysu-star__star-searcher:demo
# other world / longer run / keep the JSON summary:
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e DEMO_WORLD=MAP2 -e DEMO_DURATION=300 \
    -e DEMO_OUTPUT_DIR=/out -v <outdir>:/out osrr/sysu-star__star-searcher:demo
```

You need an NVIDIA GPU with the NVIDIA Container Toolkit, and `NVIDIA_DRIVER_CAPABILITIES` must include graphics so that the EGL libraries are injected into the container.

## Limitations / notes

- The release contains no AprilTag detector. "Targets found" is a proxy: a tag counts when an inspected occupied voxel lies within 0.3 m of the tag's model pose. Also, the 100 % inspected share counts only voxels the lidar has mapped.
- The explored-voxel ratio is small (0.066) because the search box in `search_map1.launch` (60 x 65 x 1.4 m) is much larger than the reachable part of MAP1.
- `small_box` is a stand-in mesh, because the original model is not public. `europallet` uses the Fuel model, which may differ from the authors' copy.
- Each run randomises the obstacles and tags. Only MAP1 was run here; MAP2 is wired up but was not tested. The paper's benchmark scenes (SubT, Maze I/II, Relic) and the baselines (FUEL, Semantic) are not part of the release, so Table I was not reproduced.
- ROS 1 does not use `ROS_DOMAIN_ID`. Each container runs its own ROS master on its own network namespace.

**Result note (reviewer):** recorded as *partial*, not *success*: the search runs to completion on the bundled MAP1 (130 s, 171 m, all occupied surfaces inspected within 3.5 m), but the paper's Table I scenes (SubT, Maze I/II, Relic) and baselines are not released, so none of the paper's numbers were reproduced, and "targets found" is a proxy (all 8 AprilTags lie on inspected surfaces) because the release has no tag detector. GPU use was rendering only (about 650 MB, Gazebo sensors through VirtualGL); the GPU was idle and at 32 °C afterwards.
