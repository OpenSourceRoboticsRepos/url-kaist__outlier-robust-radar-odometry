# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

ORORA (ICRA 2023): scan-to-scan radar odometry for spinning Navtech radars. ROS 1 catkin package `orora`,
C++17. The nodes read polar PNG files from disk (no radar topic is subscribed) and publish odometry and clouds.

## Build

Catkin workspace on Ubuntu 20.04 / ROS Noetic: `catkin_make -DCMAKE_BUILD_TYPE=Release` (or `catkin build orora`).
CMake downloads PMC (maximum clique) and TBB as external projects, so the build needs the network.

## Run

1. `rosrun orora mulran_generate_gt <MulRan dir> KAIST03` writes `KAIST03/gt/` (it deletes an existing `gt/`).
2. `roslaunch orora run_orora.launch seq_dir:=<MulRan dir>/KAIST03` writes `KAIST03/outputs/`.
3. `scripts/evaluate_odometry.py -f .../outputs/mulran_ORORA_cen2018_eval_odom.txt` prints t_rel / r_rel and ATE.

## Architecture

- `src/odometry.cpp`: main loop; `algorithm` = `ORORA`, `RANSAC`, `mdRANSAC`, `mdRANSACDoppler`.
- `include/radar_loader.hpp`: Cen2018/Cen2019 extraction, voxel sampling, ORB description, ratio-test matching.
- `include/ORORA.hpp`: Doppler compensation, stop-motion check, call of the solver.
- `include/solver/nonminimal_solver.hpp`, `src/graph.cc`: max-clique pruning (PMC), GNC rotation, A-COTE translation.
- `src/association.cpp`: the RANSAC baselines, from yeti_radar_odometry.
- `include/SE2posemanager.hpp`: ground truth loading and output files.
- `config/orora_params.yaml`: ORORA parameters. Set `check_stop_motion: false` for quantitative evaluation.

## Docker

- `Dockerfile`: ROS Noetic, CPU only, non-root user, runs `docker/run_demo.sh`.
- `docker/run_demo.sh`: `DATASET=parkinglot` (public MulRan sample), `boreas`, or `mulran` with `SEQ_DIR`; runs the
  four methods with both extractors through `docker/orora_headless.launch`.
- `docker/prepare_mulran_rays.py`, `docker/prepare_boreas.py`, `docker/fetch_boreas.py`: input conversion and download.
- `docker/keypoint_border_fix.patch`: optional (`BORDER_FIX=true`); keeps points and ORB descriptors aligned.
- `docker/summarize.py`: runs `scripts/evaluate_odometry.py` on every output and prints `[demo] RESULT`.
