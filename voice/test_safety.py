"""Offline checks for the safety layer (no drone needed): python test_safety.py"""
from safety import check_plan

ground = {'armed': False, 'alt_m': 0, 'north_m': 0, 'east_m': 0, 'heading_deg': 0, 'battery_pct': 100}
air = {**ground, 'armed': True, 'alt_m': 10}
low = {**air, 'battery_pct': 20}

cases = [
    ('normal mission', ground, [{'takeoff': {'alt_m': 10}}, {'move': {'direction': '앞', 'dist_m': 20}},
                                {'orbit': {'radius_m': 10, 'turns': 1}}, {'rtl': {}}], True),
    ('too high', ground, [{'takeoff': {'alt_m': 300}}], False),
    ('climb past limit', air, [{'move': {'direction': '위', 'dist_m': 45}}], False),
    ('too far', air, [{'goto_bearing': {'bearing': '북', 'dist_m': 500}}], False),
    ('move before takeoff', ground, [{'move': {'direction': '앞', 'dist_m': 5}}], False),
    ('unknown tool', air, [{'flip': {}}], False),
    ('bad direction', air, [{'move': {'direction': '대각선', 'dist_m': 5}}], False),
    ('missing argument', air, [{'move': {'direction': '앞'}}], False),
    ('low battery mission', low, [{'move': {'direction': '앞', 'dist_m': 5}}], False),
    ('low battery rtl allowed', low, [{'rtl': {}}], True),
    ('english + tool/args form', ground, [{'tool': 'takeoff', 'args': {'alt_m': 5}},
                                          {'tool': 'goto_bearing', 'args': {'bearing': 'northeast', 'dist_m': 15}},
                                          {'tool': 'land', 'args': {}}], True),
    ('move with compass word', air, [{'move': {'direction': '동', 'dist_m': 10}}], True),
    ('too fast', air, [{'set_speed': {'mps': 25}}], False),
    ('long orbit over budget', {**air, 'battery_pct': 35}, [{'orbit': {'radius_m': 40, 'turns': 5}}], False),
]
bad = 0
for name, st, plan, expect in cases:
    ok, why, summary = check_plan(plan, st)
    mark = 'PASS' if ok == expect else 'FAIL'
    bad += ok != expect
    print(f'{mark}  {name:28s} -> {"OK" if ok else "REJECTED"} {"; ".join(why)[:90]}')
assert bad == 0, f'{bad} case(s) failed'
print('all safety cases passed')
