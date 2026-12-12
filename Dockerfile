#### cognifly-python (ICRA 2022, "When Being Soft Makes You Tough: A Collision-Resilient Quadcopter
#### Inspired by Arthropods' Exoskeletons") - headless software-in-the-loop demo image.
####
#### The repository is the Python control stack of the CogniFly drone: the onboard controller
#### (`cognifly-controller`, runs on the drone's Raspberry Pi and talks MSP to an iNAV flight controller
#### over a UART) and the remote UDP API (`from cognifly import Cognifly`). The drone hardware is not
#### available, so the demo replaces only the serial flight controller by a small kinematic model
#### (docker/demo/sim_board.py, a subclass of the real yamspy.MSPy); the onboard controller, its PIDs,
#### the UDP protocol and the remote API are the unmodified upstream code. CPU only.
####
#### Build (from the repository root):
####   docker build --progress=plain -t osrr/thecognifly__cognifly-python:demo .
####
#### Run the demo (~1.5 min; README "pro" API example + "school" API against the simulated drone;
#### prints "[demo] RESULT: PASS|FAIL" and exits 0|1):
####   docker run --rm --name osrr_cognifly -e NVIDIA_VISIBLE_DEVICES=void osrr/thecognifly__cognifly-python:demo
####
#### Only the simulated onboard controller (UDP port 8988 on 127.0.0.1):
####   docker run --rm -it --name osrr_cognifly_ctrl osrr/thecognifly__cognifly-python:demo \
####     python3 docker/demo/sim_controller.py
####
#### With the real drone, follow readme/DRONE_SETUP.md instead (pip install cognifly on both sides).

FROM python:3.8-slim-bullseye

ENV PYTHONDONTWRITEBYTECODE=1 PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1

# Remote-side dependencies of setup.py (numpy, Pillow, psutil, opencv) + yamspy==0.3.3 (drone side).
# opencv-contrib-python / PySimpleGUI (GUI only) are replaced by opencv-python-headless and gui=False.
RUN pip install numpy==1.22.4 Pillow==9.1.1 psutil==5.9.1 yamspy==0.3.3 pyserial==3.5 \
        opencv-python-headless==4.5.5.64

WORKDIR /opt/cognifly-python
COPY . .
# --no-deps: setup.py appends nested lists of GUI deps for non-RPi hosts; they are installed above.
RUN pip install --no-deps -e .

WORKDIR /opt/cognifly-python
CMD ["python3", "-u", "docker/demo/run_demo.py"]
