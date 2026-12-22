"""Safety layer: dry-run a plan (list of tool calls) from the current state and reject it before any motor spins.

Always applied, independent of the LLM. Limits are conservative defaults for testing; edit LIMITS to change.
"""
import math
from drone import BEARINGS, DIRS, bearing_deg

LIMITS = {
    'max_alt_m': 50,          # legal ceiling is 150 m in Korea; keep low for tests
    'min_alt_m': 2,           # don't fly horizontally below this
    'max_radius_m': 150,      # horizontal distance from home
    'max_speed_mps': 10,
    'max_orbit_radius_m': 50,
    'max_hover_s': 120,
    'min_batt_pct': 30,       # below this only land / rtl are allowed
    'cruise_mps': 5,          # for time estimates
    'flight_min_full': 12,    # 6S 10 Ah estimate (SITL comparison); used for the battery budget
}
ENDING = ('land', 'rtl')


def normalize(plan):
    """Accept [{"tool": "move", "args": {...}}] or [{"move": {...}}]."""
    out = []
    for step in plan:
        if 'tool' in step:
            out.append((step['tool'], step.get('args') or {}))
        elif len(step) == 1:
            (k, a), = step.items(); out.append((k, a or {}))
        else:
            raise ValueError(f'bad step {step}')
    return out


def check_plan(plan, st, limits=LIMITS):
    """st = drone.status() dict. Returns (ok, reasons, summary)."""
    L, why = limits, []
    try:
        steps = normalize(plan)
    except ValueError as e:
        return False, [str(e)], {}
    n, e, alt = st['north_m'], st['east_m'], st['alt_m']
    hdg, air = st['heading_deg'], st['armed'] and st['alt_m'] > 0.8
    dist = time_s = 0.0
    batt = st.get('battery_pct')

    def at(i, x):
        why.append(f'{i + 1}번째 동작: {x}')

    for i, (tool, a) in enumerate(steps):
        try:
            if tool == 'takeoff':
                h = float(a.get('alt_m', 10))
                if h > L['max_alt_m']: at(i, f'이륙 고도 {h:g} m가 한도 {L["max_alt_m"]} m를 넘습니다')
                if h < L['min_alt_m']: at(i, f'이륙 고도 {h:g} m가 최저 {L["min_alt_m"]} m보다 낮습니다')
                time_s += abs(h - alt) / 2.5; alt, air = h, True
            elif tool in ('land', 'rtl'):
                if not air: at(i, '드론이 땅에 있어 착륙이나 복귀를 할 수 없습니다')
                if tool == 'rtl': dist += math.hypot(n, e); time_s += math.hypot(n, e) / L['cruise_mps']
                time_s += alt / 1.0; n, e, alt, air = (0, 0, 0, False) if tool == 'rtl' else (n, e, 0, False)
            elif tool in ('status',):
                pass
            elif not air:
                at(i, '이륙하기 전에는 할 수 없는 동작입니다')
            elif tool == 'set_alt':
                h = float(a['alt_m'])
                if h > L['max_alt_m']: at(i, f'고도 {h:g} m가 한도 {L["max_alt_m"]} m를 넘습니다')
                if h < L['min_alt_m']: at(i, f'고도 {h:g} m가 최저 {L["min_alt_m"]} m보다 낮습니다. 내려오려면 착륙이라고 말하세요')
                time_s += abs(h - alt) / 2.5; alt = h
            elif tool in ('move', 'goto_bearing'):
                d = float(a['dist_m'])
                if d <= 0: at(i, '거리는 0보다 커야 합니다')
                if tool == 'move' and str(a['direction']).strip().lower() in BEARINGS:  # same rule as drone.move
                    tool, a = 'goto_bearing', {'bearing': a['direction'], 'dist_m': d}
                if tool == 'move':
                    k = DIRS.get(str(a['direction']).strip().lower())
                    if k is None: at(i, f'알 수 없는 방향입니다: {a["direction"]}'); continue
                    if k in ('up', 'down'):
                        alt += d if k == 'up' else -d
                        if alt > L['max_alt_m']: at(i, f'고도가 {alt:.0f} m가 되어 한도 {L["max_alt_m"]} m를 넘습니다')
                        if alt < L['min_alt_m']: at(i, f'고도가 {alt:.0f} m가 되어 최저 {L["min_alt_m"]} m보다 낮습니다')
                        time_s += d / 2.5; continue
                    ang = math.radians(hdg + k)
                else:
                    ang = math.radians(bearing_deg(a['bearing']))
                n += d * math.cos(ang); e += d * math.sin(ang); dist += d; time_s += d / L['cruise_mps']
                if math.hypot(n, e) > L['max_radius_m']:
                    at(i, f'출발점에서 {math.hypot(n, e):.0f} m 떨어져 한도 {L["max_radius_m"]} m를 넘습니다')
            elif tool == 'orbit':
                r, t = float(a['radius_m']), float(a.get('turns', 1))
                if r > L['max_orbit_radius_m']: at(i, f'선회 반경 {r:g} m가 한도 {L["max_orbit_radius_m"]} m를 넘습니다')
                if not 0 < t <= 5: at(i, f'선회는 5바퀴까지만 할 수 있습니다 (요청 {t:g}바퀴)')
                if math.hypot(n, e) + r > L['max_radius_m']: at(i, '선회하면 허용 거리를 벗어납니다')
                dd = 2 * math.pi * r * t + 2 * r; dist += dd; time_s += dd / L['cruise_mps']
            elif tool == 'yaw':
                hdg = bearing_deg(a['heading']); time_s += 5
            elif tool == 'set_speed':
                v = float(a['mps'])
                if not 0.5 <= v <= L['max_speed_mps']: at(i, f'속도 {v:g} m/s가 허용 범위 0.5~{L["max_speed_mps"]} m/s를 벗어납니다')
                L = {**L, 'cruise_mps': v}
            elif tool == 'hover':
                s = float(a['sec'])
                if not 0 < s <= L['max_hover_s']: at(i, f'대기 시간 {s:g}초가 한도 {L["max_hover_s"]}초를 넘습니다')
                time_s += s
            else:
                at(i, f'알 수 없는 동작입니다: {tool}')
        except (KeyError, ValueError, TypeError) as ex:
            at(i, f'{tool}의 값이 잘못됐습니다: {ex}')

    mission = any(t not in ENDING + ('status',) for t, _ in steps)  # land / rtl are always allowed
    if batt is not None and mission:
        if batt < L['min_batt_pct']:
            why.append(f'배터리가 {batt}%로 {L["min_batt_pct"]}%보다 낮아 착륙과 복귀만 할 수 있습니다')
        budget_s = (batt - L['min_batt_pct']) / 100 * L['flight_min_full'] * 60
        if time_s > budget_s:
            why.append(f'비행에 약 {time_s / 60:.1f}분이 필요한데 배터리는 약 {max(budget_s, 0) / 60:.1f}분만 쓸 수 있습니다')
    summary = {'steps': len(steps), 'distance_m': round(dist), 'est_time_min': round(time_s / 60, 1),
               'end': {'north_m': round(n, 1), 'east_m': round(e, 1), 'alt_m': round(alt, 1), 'airborne': air}}
    return not why, why, summary
