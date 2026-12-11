"""
Runs the unmodified onboard `CogniflyController` (cognifly/cognifly_controller/cognifly_controller.py)
headless, with the serial flight controller replaced by the simulated iNAV board of sim_board.py.
It listens for the remote API on UDP <host>:8988 exactly like `cognifly-controller headless`
does on the drone's Raspberry Pi.

usage: python3 sim_controller.py [--host 127.0.0.1] [--port 8988] [--duration 300]
"""
import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import yamspy  # noqa: E402
from sim_board import SimMSPy  # noqa: E402

boards = []


class _RecordingSimMSPy(SimMSPy):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        boards.append(self)


yamspy.MSPy = _RecordingSimMSPy  # must happen before cognifly_controller does `from yamspy import MSPy`

from cognifly.cognifly_controller import cognifly_controller as cc  # noqa: E402

assert cc.MSPy is _RecordingSimMSPy


def _truth_printer(period):
    while True:
        time.sleep(period)
        if boards:
            b = boards[0]
            x, y, z, yaw = b.true_state()
            print(f"[sim] t={time.time() - t0:6.1f}s true pose x={x:+.3f} y={y:+.3f} z={z:.3f} yaw={yaw:.3f} "
                  f"rc={b.rc} rc_msgs={b.n_rc_msgs}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8988)
    ap.add_argument("--truth-period", type=float, default=2.0)
    args = ap.parse_args()
    t0 = time.time()
    threading.Thread(target=_truth_printer, args=(args.truth_period,), daemon=True).start()
    ctrl = cc.CogniflyController(drone_hostname=args.host, drone_port=args.port, print_screen=False)
    print(f"[sim] CogniflyController listening on {args.host}:{args.port}", flush=True)
    ctrl.run_curses()
