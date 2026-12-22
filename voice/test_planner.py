"""Offline checks for the plan fixes (no LLM, no drone): python test_planner.py"""
from planner import add_takeoff, describe, drop_unasked, missing_number, normalize_text

T = lambda tool, **args: {'tool': tool, 'args': args}
up30, fwd = T('set_alt', alt_m=30), T('move', direction='앞', dist_m=5)

assert add_takeoff([up30]) == [T('takeoff', alt_m=30)]
assert add_takeoff([T('move', direction='위', dist_m=7), fwd]) == [T('takeoff', alt_m=7), fwd]
assert add_takeoff([fwd]) == [T('takeoff', alt_m=10), fwd]
assert add_takeoff([T('status'), fwd]) == [T('status'), T('takeoff', alt_m=10), fwd]
for same in ([T('takeoff', alt_m=5), fwd], [T('land')], [T('rtl')], [T('status')], []):
    assert add_takeoff(same) == same
assert missing_number('10m 올라가', [T('set_alt', alt_m=1)]) == '10'
assert missing_number('10m 올라가', [T('takeoff', alt_m=10)]) is None
assert missing_number('2분 기다려', [T('hover', sec=120)]) is None
assert normalize_text(' 10 m  올라가') == '10m  올라가'
assert normalize_text('반경 8미터로 한 바퀴 반 돌아') == '반경 8미터로 1.5바퀴 돌아'
assert normalize_text('두 바퀴 돌아') == '2바퀴 돌아'
assert normalize_text('반 바퀴 돌아') == '0.5바퀴 돌아'
assert normalize_text('한 바퀴 반경 5미터로') == '1바퀴 반경 5미터로'
assert drop_unasked('5m 올라가', [T('takeoff', alt_m=5), T('land')]) == [T('takeoff', alt_m=5)]
assert drop_unasked('가서 착륙해', [fwd, T('land')]) == [fwd, T('land')]
assert describe([T('takeoff', alt_m=5), fwd]) == '5미터로 이륙, 앞 방향으로 5미터 이동.'
assert describe([T('move', direction='앞')]) == '' and describe([T('flip')]) == ''
print('all planner cases passed')
