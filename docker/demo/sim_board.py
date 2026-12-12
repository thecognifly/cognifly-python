"""
Software-in-the-loop stand-in for the CogniFly flight controller (iNAV over MSP serial).

`SimMSPy` subclasses the real `yamspy.MSPy` (v0.3.3, the version pinned by cognifly) and replaces
only the serial I/O: every MSP request issued by `CogniflyController` is answered from a small
kinematic quadcopter model instead of a UART. Everything above the serial link (the cognifly
onboard controller, its velocity PIDs, filters, the UDP protocol and the remote API) is the
unmodified upstream code.

Toy model of the iNAV NAV_POSHOLD behaviour that the CogniFly controller relies on
(not identified from the real drone; only meant to close the loop):
  - aux1 >= 1700 -> armed.
  - throttle (althold) -> target altitude  z* = clip((thr - 1050) / 500, 0, 1.2) m
    (TAKEOFF=1300 -> 0.5 m, LAND=900 -> 0 m), first-order response, tau = 0.6 s.
  - pitch / roll stick deviation -> body-frame velocity target (+-1 m/s at +-500 us),
    first-order response, tau = 0.25 s (only when airborne).
  - yaw stick deviation -> yaw rate (+-1 rad/s at +-100 us), tau = 0.1 s.
Conventions follow cognifly: x forward, y right, z up, yaw clockwise seen from above (heading).
The pose is reported the way the CogniFly iNAV fork does it: MSP_DEBUG[0..3] = x, y, vx, vy (1e-4 m),
MSP_ALTITUDE (cm) and MSP_ATTITUDE heading (integer degrees, 0..359).
"""
import math
import random
import threading
import time

from yamspy import MSPy


def _clip(x, lo, hi):
    return max(lo, min(hi, x))


class SimMSPy(MSPy):
    PHYS_DT = 0.005

    def __init__(self, device, baudrate=115200, trials=1, logfilename='MSPy.log', logfilemode='a', loglevel='DEBUG'):
        super().__init__(device=device, baudrate=baudrate, trials=trials,
                         logfilename=logfilename, logfilemode=logfilemode, loglevel=loglevel)
        self._lock_sim = threading.Lock()
        self._rng = random.Random(0)
        # state (world frame)
        self.x = self.y = self.z = 0.0
        self.yaw = 0.0           # rad, heading
        self.vxb = self.vyb = 0.0  # body-frame velocity
        self.vx = self.vy = 0.0  # world-frame velocity
        self.w = 0.0
        # rc channels in cognifly order: roll, pitch, throttle, yaw, aux1, aux2
        self.rc = [1500, 1500, 900, 1500, 1000, 1800]
        self._last_code = 0
        self._running = True
        self.n_rc_msgs = 0
        self.max_z = 0.0

    # ---------------------------------------------------------------- connection
    def connect(self, trials=100, delay=0.5):
        self.INAV = True
        self.CONFIG.update({'apiVersion': '2.4.0', 'flightControllerIdentifier': 'INAV',
                            'flightControllerVersion': '3.0.0 (sim)', 'boardIdentifier': 'SIM0',
                            'boardName': 'cognifly-sim', 'name': 'cognifly-sim',
                            'cpuload': 5, 'cycleTime': 1000})
        self.BATTERY_STATE['cellCount'] = 1
        self.BATTERY_CONFIG.update({'vbatmincellvoltage': 3.3, 'vbatwarningcellvoltage': 3.5,
                                    'vbatmaxcellvoltage': 4.3})
        self.ANALOG['voltage'] = 3.95
        self._thread = threading.Thread(target=self._physics_loop, daemon=True)
        self._thread.start()
        print("[sim] simulated iNAV flight controller connected (no serial port used)", flush=True)
        return 0

    def __exit__(self, exc_type, exc_value, traceback):
        self._running = False

    # ---------------------------------------------------------------- physics
    def _physics_loop(self):
        last = time.time()
        while self._running:
            time.sleep(self.PHYS_DT)
            now = time.time()
            dt = now - last
            last = now
            with self._lock_sim:
                self._step(dt)

    def _step(self, dt):
        roll, pitch, thr, yaw_c, aux1, _ = self.rc
        armed = aux1 >= 1700
        z_t = _clip((thr - 1050) / 500.0, 0.0, 1.2) if armed else 0.0
        self.z += (z_t - self.z) * min(1.0, dt / 0.6)
        self.max_z = max(self.max_z, self.z)
        airborne = armed and self.z > 0.03
        if airborne:
            vxb_t = _clip((pitch - 1500) / 500.0, -1.0, 1.0)
            vyb_t = _clip((roll - 1500) / 500.0, -1.0, 1.0)
            w_t = _clip((yaw_c - 1500) / 100.0, -1.0, 1.0)
        else:
            vxb_t = vyb_t = w_t = 0.0
        self.vxb += (vxb_t - self.vxb) * min(1.0, dt / 0.25)
        self.vyb += (vyb_t - self.vyb) * min(1.0, dt / 0.25)
        self.w += (w_t - self.w) * min(1.0, dt / 0.1)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.vx = self.vxb * c - self.vyb * s
        self.vy = self.vxb * s + self.vyb * c
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.yaw = (self.yaw + self.w * dt) % (2 * math.pi)

    def true_state(self):
        with self._lock_sim:
            return self.x, self.y, self.z, self.yaw

    # ---------------------------------------------------------------- MSP I/O
    def send_RAW_RC(self, data=[]):
        with self._lock_sim:
            self.rc = [int(v) for v in data[:6]]
        self.n_rc_msgs += 1
        self.RC['channels'] = list(self.rc) + [0] * 26
        self.RC['active_channels'] = 6
        self._last_code = MSPy.MSPCodes['MSP_SET_RAW_RC']
        return True

    def send_RAW_msg(self, code, data=[], blocking=True, timeout=-1):
        self._last_code = code
        return True

    def receive_msg(self):
        return {'code': self._last_code}

    def process_recv_data(self, dataHandler):
        name = MSPy.MSPCodes2Str.get(dataHandler['code'], '')
        noise = self._rng.gauss
        with self._lock_sim:
            if name == 'MSP_DEBUG':
                vals = [self.x + noise(0, 0.002), self.y + noise(0, 0.002), self.vx, self.vy]
                self.SENSOR_DATA['debug'][:4] = [int(_clip(round(v * 1e4), -32768, 32767)) for v in vals]
            elif name in ('MSP_ANALOG', 'MSPV2_INAV_ANALOG'):
                self.ANALOG['voltage'] = 3.95
            elif name == 'MSP_STATUS_EX':
                self.CONFIG['mode'] = 1 if self.rc[4] >= 1700 else 0
                self.CONFIG['armingDisableFlags'] = 0
            elif name == 'MSP_MOTOR':
                self.MOTOR_DATA = [1000 + int(self.z * 500)] * 4 + [0] * 4
        return 0

    def fast_read_altitude(self):
        with self._lock_sim:
            self.SENSOR_DATA['altitude'] = round(self.z + self._rng.gauss(0, 0.002), 2)

    def fast_read_attitude(self):
        with self._lock_sim:
            self.SENSOR_DATA['kinematics'][0] = 0.0
            self.SENSOR_DATA['kinematics'][1] = 0.0
            self.SENSOR_DATA['kinematics'][2] = int(round(math.degrees(self.yaw))) % 360

    def reboot(self):
        pass
