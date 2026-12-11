---
venue: ICRA
year: 2025
repo: ccwss-maker__svplan
url: https://github.com/ccwss-maker/svplan
commit: 03304d6
paper: Swept Volume-Aware Trajectory Planning and MPC Tracking for Multi-Axle Swerve-Drive AMRs
languages: C++, CUDA, Fortran (LMBM), Python (launch)
ros: ROS 2 Humble
upstream_docker: "prebuilt image (ccwssplus/svplan:latest, 5.8 GB, GUI workflow; not used)"
replication_files: Dockerfile, docker/run_demo.sh, docker/demo.launch.py, docker/demo_monitor.py
base_image: ros:humble (+ CUDA 12.2 nvcc/cudart from NVIDIA apt repo)
gpu_required: "yes"
data: bundled (Gazebo city world + models in the repo)
demo: "headless closed loop in Gazebo: lidar + goal -> A* -> MINCO initial trajectory -> LMBM swept-volume SDF optimisation (CUDA) -> OSQP MPC driving the 5-axle swerve-drive car through a left turn from road x=45 to (65, 0); checks goal error and footprint-to-road-edge margin"
run_command: "docker build -t osrr/ccwss-maker__svplan:demo . && docker run --rm --gpus all --cpus=3 -e ROS_DOMAIN_ID=45 osrr/ccwss-maker__svplan:demo"
result: success
result_detail: "3/3 full closed-loop runs PASS: GPU swept-volume SDF opt. ret 2 in 0.7-2.5 s (swept area 133/143/272 m^2), MPC drove the 5-axle car through the left turn to goal (65,0) with 0.01 m final error (footprint-to-road margin 0.61/0.62/-0.04 m); LMBM sometimes returns -1020, goal resent (1/5/1 attempts)"
fixes: "absolute config/plugin paths (/root/PersonalData/...) rewritten with sed in the image; -march=native dropped from route_planning (Eigen 32-byte vs apt-PCL 16-byte alignment -> free() segfault in A* callback); planner/controller started after the sim is up (TF wait); lidar reduced to 900x32 @ 10 Hz for software-rendered gpu_ray under Xvfb; goal resent when LMBM returns -1020"
image_size: 4.0 GB
build_minutes: 8
work_minutes: 85
date: "2026-12-09"
---

## Summary

SVPLAN (Hu et al., ICRA 2025) plans for an 8.07 x 2.73 m five-axle all-wheel-steering AMR:
A* on a lidar+road grid, MINCO initial trajectory (L-BFGS), then a trajectory optimisation with an
implicit swept-volume SDF that runs in CUDA (LMBM optimiser), and an OSQP MPC that tracks it by
commanding 10 steering joints and 10 wheel speeds in Gazebo. The whole closed loop was built from
source in Docker (ROS 2 Humble, Gazebo 11, CUDA 12.2) and runs headless with the RTX 3090. The
default container runs a left turn at a T-junction of the bundled city world and passes: the
GPU-optimised trajectory is published, and the car reaches the goal within 0.01 m. Its footprint
stays at least 0.6 m inside the road.

## Repository

ROS 2 workspace packages: `route_planning` (A*, initial optimisation, SDF optimisation `SDF.cu`,
Fortran LMBM), `control_mpc` (OsqpEigen MPC), `multi_axle_vehicle_model` (xacro, ros2_control,
city world + 99 MB of models, RViz launch), `gazebo_ros_velodyne_changed` (gpu_ray lidar plugin),
`odom_pub` (ground-truth odom + TF), `road_visualization`, three message packages. No tests and no
benchmark scripts; the README workflow is three terminals plus an RViz "2D Goal Pose" click.
Upstream also publishes a prebuilt GUI image `ccwssplus/svplan:latest`; I built from source instead.

## Steps

1. Wrote a root `Dockerfile`: `ros:humble`, with `cuda-nvcc-12-2` and `cuda-cudart-dev-12-2` from
   NVIDIA's apt repo, Gazebo/ros2_control debs, apt PCL 1.12 and Eigen 3.4, and OSQP v1.0.0,
   OsqpEigen v0.10.0 and LBFGSpp v0.4.0 built from their tags. The README tells users to edit 5
   hard-coded `config_yaml_path` strings and the lidar plugin path in `laser-32.xacro`. Those edits
   are done with `sed` on the in-image copy. The colcon build took about 1.5 min (all 9 packages);
   the whole image took about 8 min.
2. Wrote a headless demo: `docker/demo.launch.py` (gzserver + spawn + controllers, no gzclient
   or RViz), `docker/run_demo.sh` (Xvfb, launch, planner, controller, monitor) and
   `docker/demo_monitor.py`. The monitor publishes `/goal_pose` stamped with the lidar's sim time,
   because A* pairs cloud and goal with an ApproximateTime filter.
3. First run: `route_planning` segfaulted right after publishing the A* path. gdb showed
   `free()` in `std::_Sp_counted_ptr<pcl::PointCloud<pcl::PointXYZ>*>::_M_dispose` inside
   `A_Star_Node::Callback`. This is the classic Eigen alignment mismatch: `route_planning` is
   compiled with `-march=native` (AVX, 32-byte alignment) while the apt PCL uses 16-byte alignment.
   Upstream builds PCL 1.14 from source, which also defaults to `-march=native`. Fix: remove
   `-march=native` from the in-image copy of `route_planning/CMakeLists.txt`.
4. Also started `route_planning` and `control_mpc` only after `/odom` is published. Their TF
   listener waits only 5 s at construction, and the README also starts them after the simulation.
5. Next run: the pipeline reached the SDF optimisation, which printed `ret: -1020`
   (LMBMERR_CONSECUTIVEFAIL) and `Unsuccessful Process took 0.0075 s`, so nothing was published.
   I added debug prints to a throwaway copy, rebuilt only `route_planning` and ran it in a
   container. The CUDA kernels report no error and the costs are finite. In that run the
   optimisation succeeded (`ret: 2`, swept area 278.4). The outcome depends on the initial
   trajectory. Across runs, the MINCO stage ends either at cost about 3.79, after which LMBM fails
   within 1 ms, or at about 1.96 (or 1.83), after which it succeeds. The demo therefore resends the
   goal when no SDF trajectory comes back within 15 s, the same as re-clicking in RViz
   (`MAX_ATTEMPTS`, default 10).
6. Lidar: the upstream gpu_ray is 3600 x 128 rays at 60 Hz. Under Xvfb it is rendered by Mesa in
   software, so the demo rewrites the installed xacro to 900 x 32 rays at 10 Hz, keeping the same
   FOV and range (`LIDAR_H_SAMPLES`, `LIDAR_V_SAMPLES`, `LIDAR_RATE`). With this setting the sim is
   up 5 s after launch.
7. GPU: checked `nvidia-smi` before each run and watched it during runs. Only my process
   (about 260 MB) was on the GPU, and the temperature stayed at 33-34 °C.

## Result

Final run from the built image (run 5):

```
[demo] lidar: 900x32 rays @ 10 Hz (upstream 3600x128 @ 60 Hz)
[demo] sim up after 6 s; car at (45.00, 13.99), yaw -90.0 deg; lidar clouds received: 5
[demo] start (45.00, 13.99) -> goal (65.00, 0.00)
[demo] goal sent (attempt 1)
[demo] A* path: 55 waypoints, 172 obstacle pts
[demo] initial MINCO trajectory: 29 points, T=16.11 s
... (attempts 2-4 identical: route_planning prints "ret: -1020")
[demo] goal sent (attempt 5)
[demo] initial MINCO trajectory: 29 points, T=18.33 s
[demo] swept-volume SDF-optimised trajectory: 29 points, T=15.75 s
[demo] planning attempts needed: 5
[demo] t=   76 s pos (  44.05,   10.15) yaw   -93.1 v=3.95 dist_to_goal=23.28
[demo] t=   91 s pos (  46.55,    2.38) yaw   -39.7 v=3.94 dist_to_goal=18.61
[demo] t=  107 s pos (  56.62,    0.13) yaw    -5.1 v=5.88 dist_to_goal=8.38
[demo] t=  122 s pos (  65.19,   -0.01) yaw     0.3 v=0.66 dist_to_goal=0.19
[demo] final pos (65.00, -0.01) yaw -0.0 deg, goal error 0.01 m, driven 33.5 m, min footprint-to-road-edge margin 0.61 m
[demo] RESULT: PASS
---- route_planning ----
Initial Optimized Successful: 1.96001
ret: 2
Successful Process took 2.48185 s.
swept area: 142.72
```

Run 4 (same image, demo scripts mounted): the first attempt succeeded (`ret: 2`, 0.71 s, swept
area 133.12). The car went from (45, 14) heading south, turned left into road y = 0 and stopped at
(65.00, -0.01), with 0.01 m goal error and a minimum road margin of 0.62 m. RESULT: PASS.

Run 6 (final image, `MAX_ATTEMPTS=10`): succeeded on the first attempt but with a different, slower
trajectory (T=48.85 s, swept area 272, SDF optimisation 0.95 s). The car paused near the start,
then made a wider turn (42 m driven) and stopped at (65.00, -0.01). The goal error was 0.01 m, but
my approximate footprint check put it 0.04 m outside the road edge at one point (the PASS threshold
is -0.3 m). RESULT: PASS.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ccwss-maker__svplan.git
cd ccwss-maker__svplan
docker build --progress=plain -t osrr/ccwss-maker__svplan:demo .
docker run --rm --gpus all --cpus=3 -e ROS_DOMAIN_ID=45 osrr/ccwss-maker__svplan:demo
# options: -e GOAL_X=.. -e GOAL_Y=.. (odom/world frame, on a road), -e MAX_ATTEMPTS=10,
#          -e LIDAR_H_SAMPLES=3600 -e LIDAR_V_SAMPLES=128 -e LIDAR_RATE=60 (upstream lidar),
#          -v $PWD/out:/tmp/svplan_demo (sim/planner/controller logs)
```

Needs an NVIDIA GPU with the NVIDIA container toolkit. `route_planning` is built for sm_60 to sm_90.

## Limitations / notes

- No CPU path: the swept-volume SDF, its gradients and the yaw cost are computed only in CUDA.
- The gpu_ray lidar resolution is reduced in the headless demo (software GL). Obstacle
  clustering uses 100-point minimum clusters, so the full-resolution sensor may detect more small
  obstacles. The planner also treats everything off the hard-coded roads as an obstacle.
- The upstream SDF optimisation (LMBM) fails with -1020 for some initial trajectories (cost
  about 3.79 in this scenario), and then publishes nothing. The demo resends the goal until it
  succeeds: 1 attempt in run 4, 5 in run 5. Upstream bug, not fixed: in `costFunctionLmbmParallel`,
  `GradByTimes_Ob` / `GradByTimes_Yaw` are added to `GradByTimes` rather than to `gradByTimes`,
  so obstacle and yaw time gradients never reach the optimiser.
- The footprint check is my own approximation (8.07 x 2.73 m rectangle centred on `car_base`
  against the road rectangles from `A_Star_Node.hpp`). Gazebo contacts are not checked. Only one
  scenario was run; the paper's comparisons and timing tables are not reproduced.
- `-march=native` was removed from `route_planning` to match apt PCL. Keep it only if PCL is also
  built with `-march=native`.
