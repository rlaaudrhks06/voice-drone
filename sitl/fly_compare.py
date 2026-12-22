# Fly the same GUIDED profile on the 4S and 6S SITL instances at the same time and compare.
# takeoff 10 m -> hover 20 s -> climb request 8 m/s for 6 s -> hold 5 s -> forward 12 m/s for 8 s -> LAND
import threading, time, math, statistics
from pymavlink import mavutil
M = mavutil.mavlink
CAP_MAH = {'4S': 2200, '6S': 10000}
results = {}

class Vehicle:
    def __init__(self, name, url):
        self.name = name
        self.m = mavutil.mavlink_connection(url, source_system=255)
        self.m.wait_heartbeat(timeout=120)
        self.s = {'armed': False, 'alt': 0.0}
        self.request_streams()

    def request_streams(self):  # must be (re)sent after boot, early requests get lost
        for mid, us in ((74, 2e5), (147, 2e5), (33, 2e5), (30, 2e5), (1, 5e5)):
            self.m.mav.command_long_send(1, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, us, 0, 0, 0, 0, 0)

    def log(self, msg):
        print('[%s] %s' % (self.name, msg), flush=True)

    def pump(self, sec, rec=None, vel=None):
        end, nxt = time.time() + sec, 0
        while time.time() < end:
            if vel is not None and time.time() >= nxt:
                self.m.mav.set_position_target_local_ned_send(0, 1, 1, M.MAV_FRAME_LOCAL_NED, 0b0000111111000111,
                                                               0, 0, 0, vel[0], vel[1], vel[2], 0, 0, 0, 0, 0)
                nxt = time.time() + 0.2
            x = self.m.recv_match(blocking=True, timeout=0.2)
            if x is None: continue
            t = x.get_type()
            if t == 'HEARTBEAT' and x.get_srcComponent() == 1:
                self.s['armed'] = bool(x.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == 'VFR_HUD':
                self.s.update(thr=x.throttle, climb=x.climb, gspd=x.groundspeed)
                if rec is not None: rec.setdefault('thr', []).append(x.throttle); rec.setdefault('climb', []).append(x.climb); rec.setdefault('gspd', []).append(x.groundspeed)
            elif t == 'GLOBAL_POSITION_INT':
                self.s['alt'] = x.relative_alt / 1000
            elif t == 'ATTITUDE' and rec is not None:
                rec.setdefault('pitch', []).append(abs(math.degrees(x.pitch)))
            elif t == 'BATTERY_STATUS' and x.id == 0:
                self.s.update(amps=x.current_battery / 100, volt=x.voltages[0] / 1000)
                if rec is not None: rec.setdefault('amps', []).append(x.current_battery / 100); rec.setdefault('volt', []).append(x.voltages[0] / 1000)
            elif t == 'STATUSTEXT' and not x.text.startswith(('PreArm', 'EKF3 IMU', 'AHRS')):
                self.log('  msg: ' + x.text)

    def fly(self):
        r = {}
        self.m.set_mode('GUIDED')
        t0 = time.time()
        while not self.s['armed'] and time.time() - t0 < 180:  # retry until EKF/GPS ready
            self.request_streams(); self.m.set_mode('GUIDED'); self.m.arducopter_arm(); self.pump(3)
        if not self.s['armed']:
            self.log('could not arm'); results[self.name] = None; return
        self.log('armed after %.0f s, takeoff 10 m' % (time.time() - t0))
        self.request_streams()
        self.m.mav.command_long_send(1, 1, M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10)
        ack = self.m.recv_match(type='COMMAND_ACK', condition='COMMAND_ACK.command==22', blocking=True, timeout=3)
        self.log('takeoff ACK %s' % (ack and M.enums['MAV_RESULT'][ack.result].name))
        t0 = time.time()
        while self.s['alt'] < 9.5 and time.time() - t0 < 40: self.pump(0.5)
        r['takeoff_s'] = time.time() - t0
        self.log('at %.1f m after %.1f s' % (self.s['alt'], r['takeoff_s']))
        self.pump(3)
        self.log('hover 20 s'); r['hover'] = {}; self.pump(20, r['hover'])
        self.log('climb request 8 m/s'); r['climb'] = {}; self.pump(6, r['climb'], vel=(0, 0, -8))
        self.pump(5, vel=(0, 0, 0))
        self.log('forward 12 m/s'); r['fwd'] = {}; self.pump(8, r['fwd'], vel=(12, 0, 0))
        self.pump(4, vel=(0, 0, 0))
        self.log('LAND'); self.m.set_mode('LAND')
        t0 = time.time()
        while self.s['armed'] and time.time() - t0 < 120: self.pump(1)
        self.log('landed, disarmed=%s' % (not self.s['armed']))
        results[self.name] = r

def mean(a): return statistics.mean(a) if a else float('nan')
def pct_sat(a): return 100 * sum(1 for v in a if v >= 90) / len(a) if a else float('nan')

vs = [Vehicle('4S', 'tcp:127.0.0.1:5760'), Vehicle('6S', 'tcp:127.0.0.1:5770')]
print('connected to both SITL instances', flush=True)
ts = [threading.Thread(target=v.fly) for v in vs]
for t in ts: t.start()
for t in ts: t.join()

print('\n==================== 4S vs 6S (SITL, estimated airframe model) ====================')
row = '%-34s %12s %12s'
print(row % ('', '4S 2200mAh', '6S 10000mAh'))
def fmt(name, f):
    vals = []
    for k in ('4S', '6S'):
        r = results.get(k)
        try: vals.append(f(r, k))
        except Exception: vals.append('-')
    print(row % (name, *vals))
fmt('takeoff to 10 m (s)', lambda r, k: '%.1f' % r['takeoff_s'])
fmt('hover throttle (%)', lambda r, k: '%.0f' % mean(r['hover']['thr']))
fmt('hover current (A)', lambda r, k: '%.1f' % mean(r['hover']['amps']))
fmt('hover voltage (V)', lambda r, k: '%.2f' % mean(r['hover']['volt']))
fmt('est. hover time to 80% used (min)', lambda r, k: '%.1f' % (0.8 * CAP_MAH[k] / 1000 / mean(r['hover']['amps']) * 60))
fmt('max climb rate (m/s, asked 8)', lambda r, k: '%.1f' % max(r['climb']['climb']))
fmt('throttle >=90% during climb (%)', lambda r, k: '%.0f' % pct_sat(r['climb']['thr']))
fmt('max current in climb (A)', lambda r, k: '%.0f' % max(r['climb']['amps']))
fmt('max ground speed fwd (m/s, asked 12)', lambda r, k: '%.1f' % max(r['fwd']['gspd']))
fmt('max tilt fwd (deg)', lambda r, k: '%.0f' % max(r['fwd']['pitch']))
fmt('throttle >=90% during fwd (%)', lambda r, k: '%.0f' % pct_sat(r['fwd']['thr']))
