"""Drone tool API over MAVLink (ArduCopter, GUIDED mode).

The same code drives SITL and the real Pixhawk; only the connection URL changes:
  SITL 6S: tcp:127.0.0.1:5770   SITL 4S: tcp:127.0.0.1:5760   USB: /dev/cu.usbmodem101   WiFi: udpin:0.0.0.0:14550
Every tool returns {"ok": bool, "msg": str, ...} so an LLM can read the outcome.
"""
import math, time
from pymavlink import mavutil

M = mavutil.mavlink
# body-relative directions (deg from nose) and compass bearings, Korean + English
DIRS = {'앞': 0, '앞으로': 0, 'forward': 0, '뒤': 180, '뒤로': 180, 'back': 180, 'backward': 180,
        '오른쪽': 90, 'right': 90, '왼쪽': -90, 'left': -90, '위': 'up', 'up': 'up', '아래': 'down', 'down': 'down'}
BEARINGS = {'북': 0, '북쪽': 0, 'north': 0, 'n': 0, '북동': 45, '북동쪽': 45, 'northeast': 45, 'ne': 45,
            '동': 90, '동쪽': 90, 'east': 90, 'e': 90, '남동': 135, '남동쪽': 135, 'southeast': 135, 'se': 135,
            '남': 180, '남쪽': 180, 'south': 180, 's': 180, '남서': 225, '남서쪽': 225, 'southwest': 225, 'sw': 225,
            '서': 270, '서쪽': 270, 'west': 270, 'w': 270, '북서': 315, '북서쪽': 315, 'northwest': 315, 'nw': 315}
STREAMS = {33: 5, 32: 5, 30: 5, 1: 2, 147: 2, 74: 5, 24: 1, 242: 0.5}  # msg id -> Hz


def bearing_deg(b):
    if isinstance(b, (int, float)):
        return float(b) % 360
    k = str(b).strip().lower()
    if k in BEARINGS:
        return float(BEARINGS[k])
    return float(k) % 360  # "45" etc; raises ValueError if unknown


def ok(msg, **kw):
    return {'ok': True, 'msg': msg, **kw}


def fail(msg, **kw):
    return {'ok': False, 'msg': msg, **kw}


class Drone:
    def __init__(self, url='tcp:127.0.0.1:5770', log=print):
        self.log = log
        self.m = mavutil.mavlink_connection(url, source_system=255)
        if self.m.wait_heartbeat(timeout=60) is None:
            raise ConnectionError('no heartbeat from ' + url)
        self.s = {'armed': False, 'mode': '?', 'n': 0.0, 'e': 0.0, 'alt': 0.0, 'hdg': 0.0,
                  'batt_pct': None, 'volt': None, 'amps': None, 'fix': 0, 'sats': 0, 'home': None}
        self._hb = self._req = 0
        self.speed = None
        self.pump(1.0)

    # ---------- link ----------
    def _streams(self):
        for mid, hz in STREAMS.items():
            self.m.mav.command_long_send(1, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 1e6 / hz, 0, 0, 0, 0, 0)

    def pump(self, sec=0.2):
        """Read messages for sec seconds, keep state fresh, send GCS heartbeat, re-request streams every 10 s."""
        end = time.time() + sec
        while True:
            now = time.time()
            if now - self._hb > 1:
                self.m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0); self._hb = now
            if now - self._req > 10:
                self._streams(); self._req = now
            x = self.m.recv_match(blocking=True, timeout=max(0.01, min(0.1, end - now)))
            if x is not None:
                self._on(x)
            if time.time() >= end:
                break

    def _on(self, x):
        t, s = x.get_type(), self.s
        if t == 'HEARTBEAT' and x.get_srcComponent() == 1 and x.type != M.MAV_TYPE_GCS:
            s['armed'] = bool(x.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED); s['mode'] = mavutil.mode_string_v10(x)
        elif t == 'LOCAL_POSITION_NED':
            s['n'], s['e'] = x.x, x.y
        elif t == 'GLOBAL_POSITION_INT':
            s['alt'] = x.relative_alt / 1000; s['hdg'] = x.hdg / 100 if x.hdg != 65535 else s['hdg']
        elif t == 'BATTERY_STATUS' and x.id == 0:
            s['batt_pct'] = x.battery_remaining if x.battery_remaining >= 0 else None
            s['volt'] = x.voltages[0] / 1000; s['amps'] = x.current_battery / 100 if x.current_battery >= 0 else None
        elif t == 'GPS_RAW_INT':
            s['fix'], s['sats'] = x.fix_type, x.satellites_visible
        elif t == 'HOME_POSITION':
            s['home'] = (x.latitude / 1e7, x.longitude / 1e7)
        elif t == 'STATUSTEXT':
            self.log('  [FC] ' + x.text)

    def _cmd(self, cmd, *p, wait=True):
        p = list(p) + [0] * (7 - len(p))
        self.m.mav.command_long_send(1, 1, cmd, 0, *p)
        if not wait:
            return True
        end = time.time() + 3
        while time.time() < end:
            x = self.m.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.3)
            if x is None:
                self.pump(0.05); continue
            if x.command == cmd:
                return x.result == M.MAV_RESULT_ACCEPTED
        return False

    def _mode(self, name):
        self.m.set_mode(name)
        end = time.time() + 5
        while time.time() < end:
            self.pump(0.2)
            if self.s['mode'] == name:
                return True
        return False

    @property
    def airborne(self):
        return self.s['armed'] and self.s['alt'] > 0.8

    def _goto(self, n, e, alt, tol=1.0, label=''):
        """Fly to local NED (n, e) at alt (m above home) and wait until there."""
        if self.s['mode'] != 'GUIDED' and not self._mode('GUIDED'):
            return fail('could not switch to GUIDED')
        d0 = math.hypot(n - self.s['n'], e - self.s['e']) + abs(alt - self.s['alt'])
        timeout = 20 + d0 / max(self.speed or 2.0, 1.0) * 2.5
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.m.mav.set_position_target_local_ned_send(0, 1, 1, M.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
                                                          n, e, -alt, 0, 0, 0, 0, 0, 0, 0, 0)
            self.pump(0.5)
            if not self.s['armed']:
                return fail('disarmed while moving' + label)
            if math.hypot(n - self.s['n'], e - self.s['e']) < tol and abs(alt - self.s['alt']) < 0.8:
                return ok('reached' + label, n=round(self.s['n'], 1), e=round(self.s['e'], 1), alt=round(self.s['alt'], 1))
        return fail('timeout' + label)

    # ---------- tools (what the LLM can call) ----------
    def status(self):
        self.pump(0.3)
        s = self.s
        return ok('status', armed=s['armed'], mode=s['mode'], alt_m=round(s['alt'], 1), north_m=round(s['n'], 1),
                  east_m=round(s['e'], 1), heading_deg=round(s['hdg']), dist_home_m=round(math.hypot(s['n'], s['e']), 1),
                  battery_pct=s['batt_pct'], battery_v=s['volt'], gps_fix=s['fix'], gps_sats=s['sats'])

    def takeoff(self, alt_m=10):
        if self.airborne:
            return self.set_alt(alt_m)
        t0 = time.time()
        while not (self.s['armed'] and self.s['mode'] == 'GUIDED'):
            # GUIDED needs a position estimate (GPS + EKF); a freshly booted vehicle needs ~30-60 s
            if time.time() - t0 > 120:
                return fail('not ready to fly: GUIDED/arming refused (GPS, EKF or PreArm checks)')
            if self.s['mode'] != 'GUIDED':
                self.m.set_mode('GUIDED')
            elif not self.s['armed']:
                self.m.arducopter_arm()
            self.pump(2)
        if not self._cmd(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m):
            return fail('takeoff command rejected')
        t0 = time.time()
        while self.s['alt'] < alt_m * 0.95:
            if time.time() - t0 > 30 + alt_m * 2 or not self.s['armed']:
                return fail('did not reach takeoff altitude', alt=round(self.s['alt'], 1))
            self.pump(0.5)
        return ok(f'took off to {alt_m} m', alt=round(self.s['alt'], 1))

    def set_alt(self, alt_m):
        return self._goto(self.s['n'], self.s['e'], alt_m, label=f' (alt {alt_m} m)')

    def move(self, direction, dist_m):
        key = str(direction).strip().lower()
        if key in BEARINGS:  # LLMs often say move("동") — treat compass words as a bearing move
            return self.goto_bearing(key, dist_m)
        d = DIRS.get(key)
        if d is None:
            return fail(f'unknown direction "{direction}"')
        if d == 'up':
            return self.set_alt(self.s['alt'] + dist_m)
        if d == 'down':
            return self.set_alt(max(self.s['alt'] - dist_m, 1.0))
        a = math.radians(self.s['hdg'] + d)
        return self._goto(self.s['n'] + dist_m * math.cos(a), self.s['e'] + dist_m * math.sin(a), self.s['alt'],
                          label=f' ({direction} {dist_m} m)')

    def goto_bearing(self, bearing, dist_m):
        a = math.radians(bearing_deg(bearing))
        return self._goto(self.s['n'] + dist_m * math.cos(a), self.s['e'] + dist_m * math.sin(a), self.s['alt'],
                          label=f' ({bearing} {dist_m} m)')

    def orbit(self, radius_m, turns=1, direction='cw'):
        """Circle around the current position, then return to the centre."""
        cn, ce, alt = self.s['n'], self.s['e'], self.s['alt']
        sign = -1 if str(direction).lower() in ('ccw', '반시계', '반시계방향', 'counterclockwise') else 1
        steps = max(12, int(24 * turns))
        r = self._goto(cn + radius_m, ce, alt, tol=1.5, label=' (orbit start)')
        if not r['ok']:
            return r
        for i in range(1, steps + 1):
            a = sign * 2 * math.pi * turns * i / steps
            r = self._goto(cn + radius_m * math.cos(a), ce + radius_m * math.sin(a), alt, tol=2.0, label=' (orbit)')
            if not r['ok']:
                return r
        r = self._goto(cn, ce, alt, label=' (orbit centre)')
        return ok(f'orbited r={radius_m} m x{turns}') if r['ok'] else r

    def yaw(self, heading):
        h = bearing_deg(heading)
        self._cmd(M.MAV_CMD_CONDITION_YAW, h, 30, 0, 0)
        t0 = time.time()
        while time.time() - t0 < 15:
            self.pump(0.3)
            if abs((self.s['hdg'] - h + 180) % 360 - 180) < 5:
                return ok(f'heading {h:.0f}')
        return fail('yaw timeout')

    def set_speed(self, mps):
        self.speed = mps
        return ok(f'speed {mps} m/s') if self._cmd(M.MAV_CMD_DO_CHANGE_SPEED, 1, mps, -1, 0) else fail('speed rejected')

    def hover(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            self.pump(0.5)
            if not self.s['armed']:
                return fail('disarmed while hovering')
        return ok(f'hovered {sec} s')

    def _until_disarmed(self, mode, timeout):
        if not self._mode(mode):
            return fail(f'could not switch to {mode}')
        t0 = time.time()
        while self.s['armed'] and time.time() - t0 < timeout:
            self.pump(1)
        return ok(f'{mode} complete, landed') if not self.s['armed'] else fail(f'{mode} timeout')

    def land(self):
        return self._until_disarmed('LAND', 120)

    def rtl(self):
        return self._until_disarmed('RTL', 240)

    def brake(self):  # emergency stop in place (no LLM involved)
        return ok('BRAKE: holding position') if self._mode('BRAKE') else fail('could not BRAKE')

    TOOLS = ('status', 'takeoff', 'set_alt', 'move', 'goto_bearing', 'orbit', 'yaw', 'set_speed', 'hover', 'land', 'rtl')

    def call(self, name, args):
        if name not in self.TOOLS:
            return fail(f'unknown tool "{name}"')
        try:
            return getattr(self, name)(**(args or {}))
        except (TypeError, ValueError) as e:
            return fail(f'bad arguments for {name}: {e}')
