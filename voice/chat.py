"""Type Korean commands -> local LLM plan -> safety check -> confirm -> fly (SITL or real Pixhawk).

usage: chat.py [--url tcp:127.0.0.1:5770]          interactive
       chat.py --once "앞으로 10미터" --yes          one command, auto-confirm (tests)
Emergency words skip the LLM entirely: 정지/멈춰/스톱 -> BRAKE, 착륙해 -> LAND, 복귀/돌아와 -> RTL.
"""
import argparse, json, os, sys
from drone import Drone
from run_plan import execute
from safety import check_plan
import planner

EMERGENCY = {'정지': 'brake', '멈춰': 'brake', '스톱': 'brake', 'stop': 'brake',
             '착륙': 'land', '착륙해': 'land', '복귀': 'rtl', '돌아와': 'rtl'}
YES = {'', 'y', 'yes', '응', '네', '예', 'ㅇ', 'ㅇㅇ', '실행', '그래'}


def handle(drone, text, ask=input, log=print):
    """One command end to end. Returns a short result dict (also used by the voice front end)."""
    t = text.strip()
    if t.rstrip('!. ') in EMERGENCY:  # no LLM, no confirmation
        tool = EMERGENCY[t.rstrip('!. ')]
        log(f'[비상] {tool}')
        r = getattr(drone, tool)()
        log(r['msg'])
        return {'kind': 'emergency', **r}
    st = drone.status()
    out, raw, dt = planner.plan(t, st)
    log(f'[LLM {dt:.1f}s] {json.dumps(out, ensure_ascii=False)}')
    if 'clarify' in out:
        return {'kind': 'clarify', 'ok': False, 'msg': out['clarify']}
    if 'refuse' in out:
        return {'kind': 'refuse', 'ok': False, 'msg': out['refuse']}
    ok, why, summary = check_plan(out['plan'], st)
    if not ok:
        return {'kind': 'unsafe', 'ok': False, 'msg': '실행하지 않습니다. ' + '. '.join(why)}
    log(f'[계획] {out.get("say", "")}  ({summary["distance_m"]} m, 약 {summary["est_time_min"]}분)')
    if ask(f'{out.get("say", "")} 실행할까요? [Enter=예 / n=취소] ').strip().lower() not in YES:
        return {'kind': 'cancelled', 'ok': False, 'msg': '취소했습니다.'}
    if out['plan'] == [{'tool': 'status', 'args': {}}]:
        s = drone.status()
        return {'kind': 'status', 'ok': True,
                'msg': f'고도 {s["alt_m"]}m, 배터리 {s["battery_pct"]}%, 출발점에서 {s["dist_home_m"]}m, 모드 {s["mode"]}'}
    res = execute(drone, out['plan'], log=log)
    return {'kind': 'executed', **res}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--url', default=os.environ.get('DRONE_URL', 'tcp:127.0.0.1:5770'))
    ap.add_argument('--once')
    ap.add_argument('--yes', action='store_true')
    a = ap.parse_args()
    print('LLM 준비 중...'); planner._prefix_cache()
    print('드론 연결 중...', a.url); d = Drone(a.url, log=lambda s: None)
    ask = (lambda _: '') if a.yes else input
    if a.once:
        r = handle(d, a.once, ask=ask)
        print('=>', r['msg']); sys.exit(0 if r['ok'] else 1)
    print('명령을 입력하세요 (종료: q). 비상: 정지 / 착륙 / 복귀')
    while True:
        try:
            t = input('\n> ')
        except (EOFError, KeyboardInterrupt):
            break
        if t.strip().lower() in ('q', 'quit', 'exit', '종료'):
            break
        if t.strip():
            print('=>', handle(d, t, ask=ask)['msg'])
