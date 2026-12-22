"""Run a plan (JSON list of tool calls) on a drone after the safety check.

usage:
  run_plan.py '<json plan>' [--url tcp:127.0.0.1:5770] [--dry-run]
  run_plan.py plan.json
example plan:
  [{"takeoff": {"alt_m": 10}}, {"move": {"direction": "앞", "dist_m": 20}}, {"orbit": {"radius_m": 10}}, {"rtl": {}}]
"""
import argparse, json, os, sys, time
from drone import Drone
from safety import check_plan, normalize


def execute(drone, plan, log=print):
    st = drone.status()
    ok, why, summary = check_plan(plan, st)
    log(f'safety: {"OK" if ok else "REJECTED"}  {summary}')
    for w in why:
        log('  - ' + w)
    if not ok:
        return {'ok': False, 'msg': 'rejected by safety layer', 'reasons': why}
    results = []
    for tool, args in normalize(plan):
        t0 = time.time()
        r = drone.call(tool, args)
        log(f'{tool}({args}) -> {r["msg"]}  [{time.time() - t0:.1f}s]')
        results.append({'tool': tool, **r})
        if not r['ok']:
            log('step failed: holding position (BRAKE)')
            drone.brake()
            return {'ok': False, 'msg': f'{tool} failed: {r["msg"]}', 'results': results}
    return {'ok': True, 'msg': 'plan complete', 'results': results}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('plan')
    ap.add_argument('--url', default=os.environ.get('DRONE_URL', 'tcp:127.0.0.1:5770'))
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    plan = json.load(open(a.plan)) if os.path.exists(a.plan) else json.loads(a.plan)
    d = Drone(a.url)
    if a.dry_run:
        ok, why, summary = check_plan(plan, d.status())
        print('safety:', 'OK' if ok else 'REJECTED', summary, *why, sep='\n  ')
        sys.exit(0 if ok else 1)
    res = execute(d, plan)
    print(json.dumps({k: v for k, v in res.items() if k != 'results'}, ensure_ascii=False))
    sys.exit(0 if res['ok'] else 1)
