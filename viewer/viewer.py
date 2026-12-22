# Drone state over MAVLink -> 3D flight view in the browser.
# Read-only: it only asks the vehicle to stream messages and never sends flight commands.
import json, os, threading, time
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from pymavlink import mavutil

# Default: 6S simulator from sitl/start.sh. USB: PIXHAWK=/dev/cu.usbmodem101
PORT_DEV = os.environ.get('PIXHAWK', 'udpin:0.0.0.0:14160')
BAUD = int(os.environ.get('BAUD', 115200))
HTTP_PORT = int(os.environ.get('PORT', 8002))
state = {'connected': False}
lock = threading.Lock()

def reader():
    while True:
        try:
            m = mavutil.mavlink_connection(PORT_DEV, baud=BAUD, source_system=255)
            if m.wait_heartbeat(timeout=10) is None:
                raise IOError('no heartbeat')
            M = mavutil.mavlink
            # ATTITUDE, SYS_STATUS, VFR_HUD, GLOBAL_POSITION_INT, LOCAL_POSITION_NED
            for msg_id, hz in ((30, 30), (1, 2), (74, 5), (33, 10), (32, 10)):
                m.mav.command_long_send(1, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)
            hb = 0
            while True:
                if time.time() - hb > 1:
                    m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0); hb = time.time()
                x = m.recv_match(type=['HEARTBEAT', 'ATTITUDE', 'SYS_STATUS', 'VFR_HUD', 'GLOBAL_POSITION_INT', 'LOCAL_POSITION_NED'], blocking=True, timeout=2)
                if x is None:
                    raise IOError('timeout')
                with lock:
                    state['connected'] = True
                    t = x.get_type()
                    if t == 'HEARTBEAT':
                        if x.get_srcComponent() == 1:
                            state.update(mode=mavutil.mode_string_v10(x), armed=bool(x.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED))
                    elif t == 'ATTITUDE':
                        state.update(roll=x.roll, pitch=x.pitch, yaw=x.yaw)
                    elif t == 'LOCAL_POSITION_NED':
                        state.update(n=x.x, e=x.y)
                    elif t == 'VFR_HUD':
                        state.update(thr=x.throttle, speed=x.groundspeed)
                    elif t == 'GLOBAL_POSITION_INT':
                        state['alt'] = x.relative_alt / 1000
                    else:
                        state.update(batt=x.battery_remaining if x.battery_remaining >= 0 else None)
        except Exception as e:  # unplugged / rebooted: retry
            with lock:
                state.update(connected=False, error=str(e))
            time.sleep(2)

class H(SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=os.path.dirname(os.path.abspath(__file__)), **k)

    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == '/':
            self.path = '/viewer.html'
        if self.path != '/events':
            return super().do_GET()
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        try:
            while True:
                with lock:
                    data = json.dumps(state)
                self.wfile.write(b'data: ' + data.encode() + b'\n\n'); self.wfile.flush()
                time.sleep(1 / 30)
        except (BrokenPipeError, ConnectionResetError):
            pass

if __name__ == '__main__':
    threading.Thread(target=reader, daemon=True).start()
    print('open http://localhost:%d  (Ctrl+C to stop)' % HTTP_PORT)
    ThreadingHTTPServer(('127.0.0.1', HTTP_PORT), H).serve_forever()
