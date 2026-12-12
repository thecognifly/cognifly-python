---
venue: ICRA
year: 2022
repo: thecognifly__cognifly-python
url: https://github.com/thecognifly/cognifly-python
commit: 52648e5
paper: "When Being Soft Makes You Tough: A Collision-Resilient Quadcopter Inspired by Arthropods' Exoskeletons"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo/sim_board.py, docker/demo/sim_controller.py, docker/demo/run_demo.py
base_image: python:3.8-slim-bullseye
gpu_required: "no"
data: synthetic
demo: unmodified onboard CogniflyController + remote Cognifly API over UDP, with the iNAV flight controller replaced by a simulated MSP board; flies the README pro-API example and the school API
run_command: docker build -t osrr/thecognifly__cognifly-python:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/thecognifly__cognifly-python:demo
result: partial
result_detail: "SIL flight (60 s): 14/14 checks passed (takeoff 0.50 m, velocity cmds, 3 position targets reached with DON in 4.5-6.5 s, pos err 3-5 cm, school forward/cw(90)/left/land); real drone, GUI, camera and the paper's collision-resilience experiments not reproducible"
fixes: no upstream Docker; drone hardware replaced by SimMSPy (subclass of yamspy.MSPy, serial I/O swapped for a kinematic model); install with --no-deps (setup.py appends nested GUI dep lists); opencv-python-headless instead of opencv-contrib-python + PySimpleGUI (gui=False)
image_size: 339 MB
build_minutes: 1.5
work_minutes: 45
date: "2026-12-11"
---

## Summary

`cognifly-python` is the Python software of the CogniFly drone (onboard controller running on a Raspberry Pi
and talking MSP to an iNAV flight controller, plus a remote UDP API for the user's PC). The paper's contribution
is mostly the soft exoskeleton frame and its collision experiments, which need the physical drone. The
replication runs the **unmodified onboard controller and remote API** end to end in one container, with only the
serial flight controller replaced by a small kinematic simulator (a subclass of the real `yamspy.MSPy`). The
README "pro" API example and the "school" API fly correctly against it: 14/14 checks passed. Result is
`partial` because the hardware-side results of the paper cannot be reproduced.

## Repository

- Python package `cognifly` 0.3.3; 17 Python files; no tests, no Dockerfile, no ROS.
- `cognifly/cognifly_controller/cognifly_controller.py`: `CogniflyController` (MSP via `yamspy`, Python
  velocity PIDs -> RC sticks in iNAV NAV_POSHOLD, UDP server, PS4 gamepad, curses keyboard, Pi camera streaming).
- `cognifly/cognifly_remote/cognifly_remote.py`: `Cognifly` remote API (pro + school API, PySimpleGUI window).
- `dummy_controller.py`: network-only dummy with a static pose (not used: it would not test the control loop).

## Steps

1. Read README, `setup.py`, controller and remote code. The controller needs `/dev/ttyS0|1` to an iNAV FC
   running the CogniFly fork (pose in MSP_DEBUG). No simulator in the repo.
2. Wrote `docker/demo/sim_board.py`: `SimMSPy(yamspy.MSPy)` overriding `connect`, `send_RAW_msg`, `send_RAW_RC`,
   `receive_msg`, `process_recv_data`, `fast_read_altitude`, `fast_read_attitude`. A 200 Hz physics thread
   integrates a toy model: throttle -> target altitude ((thr-1050)/500 m, so TAKEOFF=1300 -> 0.5 m), pitch/roll ->
   body velocity (+-1 m/s), yaw stick -> yaw rate (+-1 rad/s), first-order lags; 2 mm measurement noise.
3. `docker/demo/sim_controller.py` patches `yamspy.MSPy` before importing the controller and runs
   `CogniflyController(drone_hostname="127.0.0.1", print_screen=False)` (headless mode of upstream).
4. `docker/demo/run_demo.py` launches it and drives it with `Cognifly("127.0.0.1", local_hostname="127.0.0.1", gui=False)`.
5. `Dockerfile`: python:3.8-slim-bullseye, pinned numpy 1.22.4, Pillow, psutil, yamspy 0.3.3, pyserial,
   opencv-python-headless (imported by `tcp_video_interface`); `pip install --no-deps -e .` because `setup.py`
   pulls the GUI deps (opencv-contrib-python, pysimplegui) on non-RPi hosts.
6. Build succeeded first time (~1.5 min, 339 MB); demo passed on the first run (one expectation in my own demo
   script for `left(30)` after `cw(90)` was corrected before running: in the cognifly frame, left of +y heading is +x).

## Result

```
[sim] CogniflyController listening on 127.0.0.1:8988
[sim] simulated iNAV flight controller connected (no serial port used)
[demo] OK   connect/reset: first observation ((-0.0034999999999999996, 0.0014, -0.0, -0.0, 0.0, 0.0, -0.0018826749922257516, 0.0), False, 3.95, [])
[demo] --- pro API ---
[demo] OK   takeoff: x=-0.000 y=+0.001 z=0.500 yaw=-0.0deg
[demo] OK   velocity 0.2 m/s fwd for 1 s: dx=+0.151 dy=+0.003
[demo] OK   velocity right+up+yaw for 1 s: dz=+0.150 dyaw=30.0deg
[demo] telemetry: ((0.09980000000000001, 0.1489, 0.65, 0.5235987755982988, -0.0018, 0.0032, 0.01677449793633966, 0.008832105695663998), False, 3.95, [])
[demo] OK   position (-0.5,-0.5,0.5) world frame: x=-0.508 y=-0.496 z=0.550 yaw=-0.0deg | pos err 0.051 m, yaw err 0.0 deg, done in 6.5 s
[demo] OK   position +0.5 m forward (drone frame): x=-0.042 y=-0.497 z=0.520 yaw=-0.0deg | pos err 0.047 m, yaw err 0.0 deg, done in 4.6 s
[demo] OK   go home (0,0,0.5): x=-0.007 y=-0.031 z=0.500 yaw=-0.0deg | pos err 0.032 m, yaw err 0.0 deg, done in 4.5 s
[demo] OK   land: x=-0.003 y=-0.024 z=0.010 yaw=-0.0deg
[demo] --- school API ---
[demo] OK   school takeoff: x=+0.001 y=+0.006 z=0.500 yaw=-0.0deg
[demo] OK   school forward(50): x=+0.448 y=+0.004 z=0.500 yaw=-0.0deg
[demo] OK   school cw(90): x=+0.457 y=+0.010 z=0.500 yaw=+88.0deg
[demo] OK   school forward(30) after cw(90): x=+0.459 y=+0.255 z=0.500 yaw=+89.0deg
[demo] OK   school left(30): x=+0.707 y=+0.271 z=0.490 yaw=+89.0deg
[demo] OK   school land: x=+0.718 y=+0.269 z=0.010 yaw=+89.0deg
[demo] flight script time: 60.1 s
[demo] 14/14 checks passed
[demo] RESULT: PASS
```

Ground truth printed by the simulator at the end: `true pose x=+0.716 y=+0.246 z=0.087 yaw=1.548` (landing).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/thecognifly__cognifly-python.git
cd thecognifly__cognifly-python
docker build --progress=plain -t osrr/thecognifly__cognifly-python:demo .
docker run --rm --name osrr_cognifly osrr/thecognifly__cognifly-python:demo
# expect "[demo] 14/14 checks passed" and "[demo] RESULT: PASS" after ~65 s
```

(On hosts whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used.)

## Limitations / notes

- The paper's experiments (exoskeleton frame, collision resilience, drop/crash tests) require the physical
  drone and are not reproducible in software.
- The flight dynamics are a hand-made kinematic stand-in for iNAV NAV_POSHOLD/ALTHOLD, not identified from the
  real drone; the demo validates the software stack (MSP command flow, Python PIDs, frame conversions, UDP
  protocol, acknowledgement/resend, DON signalling, pro and school APIs), not flight performance.
- Not exercised: PySimpleGUI window, PS4 gamepad, curses keyboard screen mode, Pi camera TCP streaming,
  custom `PoseEstimator`.
- `setup.py` appends lists to `install_requires` (nested lists); avoided with `--no-deps`.
