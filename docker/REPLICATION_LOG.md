---
venue: RAL
year: 2025
repo: ZJU-FAST-Lab__FACT-Coordinate-Initialization
url: https://github.com/ZJU-FAST-Lab/FACT-Coordinate-Initialization
commit: 2647262
paper: "FACT: Fast and Active Coordinate Initialization for Vision-Based Drone Swarms"
languages: C++, CUDA, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash
base_image: nvidia/cuda:11.1.1-devel-ubuntu20.04
gpu_required: "yes"
data: synthetic
demo: headless 6-drone swarmtakeoff.launch simulation (active rotations, noisy bearing exchange over UDP bridge, relative-rotation solve, Hungarian translation), then results/process_data.py
run_command: docker build -t osrr/zju-fast-lab__fact-coordinate-initialization:demo . && docker run --rm --gpus all osrr/zju-fast-lab__fact-coordinate-initialization:demo
result: partial
result_detail: "6-drone sim runs end to end on GPU; baselines only: LM MAE 1.60/1.73 rad, Gauss-Newton 1.59 rad (paper 6 drones: LM 1.03, GN 1.12 mean); paper's SDP method not run (MOSEK licence)"
fixes: ROS Noetic installed on CUDA 11.1 base; MOSEK 10.1.22 binaries downloaded and fusion_cxx built (no licence); CUDA gencode sm_75 -> sm_86 on the image copy; results_path passed as launch arg; demo script with timeout and evaluation
image_size: 10.7 GB
build_minutes: 8
work_minutes: 75
date: "2026-12-14"
---

## Summary

FACT initializes the relative frames of a vision-based drone swarm. Drones make active yaw/position
motions and exchange noisy bearing observations of one another. Relative rotations are then estimated
by an SDP (MOSEK), with Levenberg-Marquardt and Gauss-Newton (Ceres) as the local-optimization baselines,
and relative translations by Hungarian assignment. The ROS Noetic workspace builds in Docker, including
the CUDA depth renderer and linking against the real MOSEK 10.1 libraries. The full 6-drone simulation runs headless on the RTX 3090,
and the repository's `process_data.py` evaluates its output. The run is **partial** because the paper's own
method (SDP) needs a MOSEK licence, which we did not obtain. Only the LM and Gauss-Newton baselines were run.
Their errors (about 1.6 rad MAE with 6 drones) are above the paper's 6-drone means for these baselines (about 1.0 to 1.1 rad), but inside its per-trial ranges (0.11 to 1.85 rad).

## Repository

- catkin workspace `src/`: `Utils/coordinate_init` (FACT state machine and solvers, ~2.7 kLOC), plus the
  EGO-Planner-v2 planner, swarm bridge and UAV simulator (fake drone, CUDA depth render, random forest map).
- `results/process_data.py`: computes the MAE of relative rotations and the solve time from `result.txt`.
- `The data of Simulated Experiments.xlsx`: the paper's per-experiment MAE tables (2 to 8 drones; proposed / GN / LM).
- README: Ubuntu 20.04, ROS Noetic, NVIDIA GPU with CUDA, MOSEK 10.1 with an academic licence.

## Steps

1. Read the README, the CMake files and the launch files. `coordinate_init` links `libmosek64`/`libfusion64` unconditionally.
   MOSEK is only called when `solver_type == SDP`. LM and GaussNewton use Ceres. `local_sensing` is CUDA-only
   in practice (`set(ENABLE_CUDA true)`), compiled for `sm_75`.
2. Wrote `Dockerfile`: `nvidia/cuda:11.1.1-devel-ubuntu20.04`, with ROS Noetic desktop from packages.ros.org (keyring
   fetched from rosdistro), PCL/OpenCV/Ceres/Armadillo. Added the MOSEK 10.1.22 tarball from download.mosek.com.
   The download is free, only solving needs a licence. Ran `make install` in `fusion_cxx`. The Dockerfile seds the
   image's copy of the `local_sensing` CMakeLists to `sm_86`. The workspace is built with `catkin_make -j3`
   (`--build-arg JOBS=3`). The image runs as the non-root user `fact`. The first build succeeded without compile errors (apt about 4 min, MOSEK about 1 min, catkin about 2 min).
3. Wrote `docker/run_demo.bash`. Its first run failed at once because of `set -u` and
   `/opt/ros/noetic/etc/catkin/profile.d/10.roslaunch.sh: line 3: ROS_MASTER_URI: unbound variable`, so I dropped `set -u`.
4. First LM run: the script waited for "Translation solving time", which fires only when a drone's own
   convergence check passes (error vs. ground truth < 0.03). No LM drone ever reaches that. Instead, each drone appends
   its estimate to `result.txt` after `drone_num+10` = 16 observation rounds ("finish!"). The script now counts a drone as
   done when it has solved or finished, and runs `process_data.py` on the result file.
5. The Gauss-Newton run hit the 300 s timeout seconds before all drones finished. The counts are now taken again after shutdown,
   and the default timeout is 480 s.
6. SDP without a licence: see Limitations.

All runs used `--cpus=3`, `--gpus all`, `-e ROS_DOMAIN_ID=70`, and builds used 3 parallel jobs.

## Result

Default run (LM), 294 s:

```
[INFO] ...: Drone_3_:observe_counter_16:mean_error:4.006054
[INFO] ...: Drone_3: finish!
[INFO] ...: Drone_4: finish!
[demo] ---- results/process_data.py on /out/result.txt ----
LM: 6 drones with noise rate 0.15, mean error: 1.5980189716752367, time: 0.10522150000000001
[demo] drones solved (convergence check passed): 0/6; drones that logged an estimate: 6/6; elapsed 294s
[demo] RESULT: PASS
```

Other runs: LM `mean error: 1.7327` (215 s, PASS). Gauss-Newton `mean error: 1.5919, time: 0.0569`
(6/6 estimates logged; that run was before the timeout fix).

Paper (`The data of Simulated Experiments.xlsx`, 6 drones, 20 experiments, MAE in rad):
proposed SDP mean 0.127 (0.077 to 0.183), Gauss-Newton mean 1.116 (0.112 to 1.782), LM mean 1.032 (0.111 to 1.854).
Our baseline errors are within the paper's baseline ranges. This confirms the paper's point that the local solvers
often fail with 6 drones. The paper's own (SDP) numbers could not be checked.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__FACT-Coordinate-Initialization.git
cd ZJU-FAST-Lab__FACT-Coordinate-Initialization
docker build --build-arg JOBS=3 -t fact .            # add --build-arg CUDA_ARCH=75 etc. for other GPUs
docker run --rm --gpus all fact                       # LM baseline, ~5 min, ends with [demo] RESULT: PASS
docker run --rm --gpus all fact /ws/docker/run_demo.bash GaussNewton
# FACT's SDP solver, with your own MOSEK licence:
docker run --rm --gpus all -v <mosek.lic>:/licenses/mosek.lic:ro -e MOSEKLM_LICENSE_FILE=/licenses/mosek.lic \
    fact /ws/docker/run_demo.bash SDP
# keep outputs (sim.log, result.txt, ROS logs):  -v $PWD/out:/out -e FACT_RESULTS_DIR=/out
```

## Limitations / notes

- The paper's method (SDP via MOSEK Fusion) was not run, because it needs a MOSEK licence (academic or trial) and we did not obtain one.
  We tried `run_demo.bash SDP` without a licence. The drones fly and observe normally, but at the first SDP solve (observation round 6) all six
  `coordinate_init` nodes stop producing output. No estimate is logged, and the run ends with `RESULT: FAIL` at the timeout. A minimal Fusion program
  built in the image shows the cause: `MSK_RES_ERR_MISSING_LICENSE_FILE(1008): License cannot be located`. Linking and loading MOSEK works, and only the licence is missing.
- The simulation is stochastic (noise rate 0.15, timing-dependent observations), so MAE varies from run to run, as in the paper's tables.
- The flood of `Ptest is not equal to 0` ERROR lines comes from upstream code and is harmless.
- The demo's PASS means that the pipeline ran and every drone logged an estimate that `process_data.py` could evaluate. It does not mean the estimate is accurate:
  the LM/GN baselines are expected to be inaccurate with 6 drones.
- Only the 6-drone configuration in `swarmtakeoff.launch` was run. Other drone counts require editing the launch file.
- The image is 10.7 GB (CUDA devel plus ROS desktop).

## Reviewer note (main session, 2026-12-14)

Partial is right. The paper's own method (SDP) needs a MOSEK licence, and none was obtained, so only the two baselines ran. Their mean errors (LM 1.60 and 1.73 rad, GN 1.59 rad) are well above the paper's 6-drone means (LM 1.03, GN 1.12), although they fall inside the per-trial ranges in the repo's spreadsheet. The demo script's timeout and recount were changed after the Gauss-Newton run; GN was not rerun with the final script.
