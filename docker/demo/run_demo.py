"""
Headless software-in-the-loop demo of cognifly-python.

Starts docker/demo/sim_controller.py (the real onboard CogniflyController + simulated iNAV board)
in a subprocess, then drives it over UDP with the real remote API (`cognifly.Cognifly`, gui=False):
  1. the "pro" API example of the README (arm, takeoff, velocity commands, world/drone-frame
     position targets, go home, land, disarm),
  2. the "school" API (blocking takeoff/forward/right/cw/land).
Each step checks the telemetry streamed back by the drone. Prints "[demo] RESULT: PASS|FAIL".
"""
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.environ.get("DEMO_HOST", "127.0.0.1")
POS_TOL = float(os.environ.get("DEMO_POS_TOL", "0.10"))  # m

results = []


def check(name, ok, detail):
    results.append((name, bool(ok)))
    print(f"[demo] {'OK  ' if ok else 'FAIL'} {name}: {detail}", flush=True)


def pose(cf):
    tel = cf.get_telemetry()[0]
    return tel[0], tel[1], tel[2], tel[3]


def fmt(p):
    return f"x={p[0]:+.3f} y={p[1]:+.3f} z={p[2]:.3f} yaw={math.degrees(p[3]):+.1f}deg"


def ang_err(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def main():
    ctrl = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "sim_controller.py"), "--host", HOST])
    try:
        time.sleep(2.0)
        from cognifly import Cognifly
        t0 = time.time()
        cf = Cognifly(drone_hostname=HOST, local_hostname=HOST, gui=False)
        check("connect/reset", cf.get_telemetry() is not None, f"first observation {cf.get_telemetry()}")

        # ------------------------------------------------------------- pro API (README example)
        print("[demo] --- pro API ---", flush=True)
        cf.arm()
        time.sleep(1.0)
        cf.takeoff_nonblocking()
        time.sleep(5.0)
        p = pose(cf)
        check("takeoff", 0.4 <= p[2] <= 0.6, fmt(p))

        p0 = pose(cf)
        cf.set_velocity_nonblocking(v_x=0.2, v_y=0.0, v_z=0.0, w=0.0, duration=1.0, drone_frame=True)
        time.sleep(2.0)
        p = pose(cf)
        check("velocity 0.2 m/s fwd for 1 s", 0.1 <= p[0] - p0[0] <= 0.35 and abs(p[1] - p0[1]) < 0.05,
              f"dx={p[0] - p0[0]:+.3f} dy={p[1] - p0[1]:+.3f}")

        p0 = pose(cf)
        cf.set_velocity_nonblocking(v_x=0.0, v_y=0.2, v_z=0.1, w=0.5, duration=1.0, drone_frame=True)
        time.sleep(2.0)
        p = pose(cf)
        check("velocity right+up+yaw for 1 s", p[2] > p0[2] + 0.03 and ang_err(p[3], p0[3]) > 0.2,
              f"dz={p[2] - p0[2]:+.3f} dyaw={math.degrees(ang_err(p[3], p0[3])):.1f}deg")
        print(f"[demo] telemetry: {cf.get_telemetry()}", flush=True)

        def goto(name, target, **kw):
            ts = time.time()
            cf.set_position_nonblocking(max_velocity=0.25, max_yaw_rate=0.5, max_duration=15.0, **kw)
            cf.sleep_until_done(15.0)
            dt = time.time() - ts
            time.sleep(0.5)
            p = pose(cf)
            err = math.dist(p[:3], target[:3])
            yerr = ang_err(p[3], target[3])
            check(name, err <= POS_TOL and yerr <= math.radians(5) and dt < 14.9,
                  f"{fmt(p)} | pos err {err:.3f} m, yaw err {math.degrees(yerr):.1f} deg, done in {dt:.1f} s")

        goto("position (-0.5,-0.5,0.5) world frame", (-0.5, -0.5, 0.5, 0.0),
             x=-0.5, y=-0.5, z=0.5, yaw=0.0, relative=False)
        goto("position +0.5 m forward (drone frame)", (0.0, -0.5, 0.5, 0.0),
             x=0.5, y=0.0, z=0.5, yaw=0.0, relative=True)
        goto("go home (0,0,0.5)", (0.0, 0.0, 0.5, 0.0),
             x=0.0, y=0.0, z=0.5, yaw=0.0, relative=False)

        cf.land_nonblocking()
        time.sleep(3.0)
        p = pose(cf)
        check("land", p[2] < 0.05, fmt(p))
        cf.disarm()
        time.sleep(0.5)
        cf.reset()

        # ------------------------------------------------------------- school API
        print("[demo] --- school API ---", flush=True)
        cf.takeoff(wait_before_control=4.0)   # reset + arm + takeoff + go to z=0.5
        p = pose(cf)
        check("school takeoff", abs(p[2] - 0.5) < POS_TOL and math.hypot(p[0], p[1]) < POS_TOL, fmt(p))
        cf.forward(50)
        p = pose(cf)
        check("school forward(50)", math.dist(p[:3], (0.5, 0.0, 0.5)) < POS_TOL, fmt(p))
        cf.cw(90)
        p = pose(cf)
        check("school cw(90)", ang_err(p[3], math.pi / 2) < math.radians(5), fmt(p))
        cf.forward(30)  # now heading +y (right)
        p = pose(cf)
        check("school forward(30) after cw(90)", math.dist(p[:3], (0.5, 0.3, 0.5)) < POS_TOL, fmt(p))
        cf.left(30)  # heading +y, so drone-frame left = world +x
        p = pose(cf)
        check("school left(30)", math.dist(p[:3], (0.8, 0.3, 0.5)) < POS_TOL, fmt(p))
        cf.land(sleep_duration=3.0)
        p = pose(cf)
        check("school land", p[2] < 0.05, fmt(p))
        print(f"[demo] flight script time: {time.time() - t0:.1f} s", flush=True)
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        check("exception", False, repr(e))
    finally:
        ctrl.terminate()
        try:
            ctrl.wait(5)
        except subprocess.TimeoutExpired:
            ctrl.kill()

    n_ok = sum(ok for _, ok in results)
    passed = n_ok == len(results) and len(results) > 0
    print(f"[demo] {n_ok}/{len(results)} checks passed", flush=True)
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}", flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
