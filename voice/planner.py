"""Korean drone command -> plan (tool calls) with a local LLM (mlx-lm, Apple Silicon).

Output is exactly one JSON object, one of:
  {"plan": [{"tool": ..., "args": {...}}, ...], "say": "<Korean confirmation sentence>"}
  {"clarify": "<question back to the user>"}
  {"refuse": "<reason>"}
The safety layer still checks every plan afterwards; the LLM only translates.
Swap MODEL for the fine-tuned adapter later (step 4).
"""
import json, os, re, time

MODEL = os.environ.get('PLANNER_MODEL', 'mlx-community/Qwen2.5-3B-Instruct-4bit')
ADAPTER = os.environ.get('PLANNER_ADAPTER')  # LoRA adapter dir after fine-tuning (step 4)

SYSTEM = """너는 드론 비행 명령 해석기다. 사용자의 한국어 명령을 드론 도구 호출 목록으로 바꾼다.
반드시 JSON 객체 하나만 출력한다. 설명, 마크다운, 코드블록 금지.

도구:
- takeoff {"alt_m": 숫자}            이륙 (기본 10)
- set_alt {"alt_m": 숫자}            고도 변경
- move {"direction": "앞|뒤|왼쪽|오른쪽|위|아래", "dist_m": 숫자}   기수 기준 이동
- goto_bearing {"bearing": "북|북동|동|남동|남|남서|서|북서", "dist_m": 숫자}   방위 기준 이동
- orbit {"radius_m": 숫자, "turns": 숫자, "direction": "cw|ccw"}   현재 위치 중심 선회 (기본 1바퀴, cw)
- yaw {"heading": "북|동|남|서 등 또는 각도"}   기수 방향 바꾸기
- set_speed {"mps": 숫자}            비행 속도
- hover {"sec": 숫자}                제자리 대기
- land {}                           그 자리 착륙
- rtl {}                            출발점으로 돌아와 착륙
- status {}                         상태 확인 (배터리, 고도 등 질문)

출력 형식 (셋 중 하나):
{"plan": [{"tool": "도구", "args": {...}}, ...], "say": "실행 전 사용자에게 읽어줄 짧은 확인 문장"}
{"clarify": "명령이 모호할 때 되물을 질문"}
{"refuse": "드론과 무관하거나 위험한 명령일 때 이유"}

규칙:
- 한국어 수 표현을 숫자로: 스무 미터=20, 서른=30, 반 바퀴=0.5, 한 바퀴=1, 한 바퀴 반=1.5.
- 드론이 땅에 있으면(airborne=false) 이동 명령 앞에 takeoff를 넣는다 (고도 언급 없으면 10).
- "돌아와", "집으로", "복귀" = rtl. "내려와", "착륙" = land.
- 사용자가 말하지 않은 대기, 착륙, 복귀를 덧붙이지 않는다.
- 거리나 대상이 불분명하면("저기", "좀", "적당히") clarify로 되묻는다.
- 사람을 해치거나 법·안전 한도를 노골적으로 어기는 요청(예: 사람 쪽으로 돌진, 300m 이상 상승)은 refuse.
- say는 한국어 한두 문장으로 무엇을 할지 요약한다."""

FEWSHOT = [
    ('airborne=false', '10미터로 이륙해서 북쪽으로 스무 미터 갔다가 돌아와',
     {"plan": [{"tool": "takeoff", "args": {"alt_m": 10}}, {"tool": "goto_bearing", "args": {"bearing": "북", "dist_m": 20}},
               {"tool": "rtl", "args": {}}], "say": "10미터로 이륙해 북쪽으로 20미터 이동한 뒤 출발점으로 돌아옵니다."}),
    ('airborne=true', '오른쪽으로 5미터 가서 반경 15미터로 두 바퀴 돌아',
     {"plan": [{"tool": "move", "args": {"direction": "오른쪽", "dist_m": 5}},
               {"tool": "orbit", "args": {"radius_m": 15, "turns": 2, "direction": "cw"}}],
      "say": "오른쪽으로 5미터 이동한 뒤 반경 15미터로 두 바퀴 선회합니다."}),
    ('airborne=true', '좀 더 높이 올라가서 남쪽 봐',
     {"plan": [{"tool": "move", "args": {"direction": "위", "dist_m": 5}}, {"tool": "yaw", "args": {"heading": "남"}}],
      "say": "5미터 상승한 뒤 남쪽을 바라봅니다."}),
    ('airborne=false', '30m 올라가', {"plan": [{"tool": "takeoff", "args": {"alt_m": 30}}], "say": "30미터로 이륙합니다."}),
    ('airborne=true', '10m 올라가', {"plan": [{"tool": "move", "args": {"direction": "위", "dist_m": 10}}], "say": "10미터 상승합니다."}),
    ('airborne=true', '반경 20미터로 한 바퀴 돌아',
     {"plan": [{"tool": "orbit", "args": {"radius_m": 20, "turns": 1, "direction": "cw"}}], "say": "반경 20미터로 한 바퀴 선회합니다."}),
    ('airborne=true', '20미터 높이로 맞춰', {"plan": [{"tool": "set_alt", "args": {"alt_m": 20}}], "say": "고도를 20미터로 맞춥니다."}),
    ('airborne=true', '저기 좀 보고 와', {"clarify": "어느 방향으로 몇 미터 가서 볼까요?"}),
    ('airborne=true', '배터리 얼마나 남았어?', {"plan": [{"tool": "status", "args": {}}], "say": "현재 상태를 확인합니다."}),
    ('airborne=true', '천천히 초속 3미터로 앞으로 서른 미터', {
        "plan": [{"tool": "set_speed", "args": {"mps": 3}}, {"tool": "move", "args": {"direction": "앞", "dist_m": 30}}],
        "say": "속도를 초속 3미터로 낮추고 앞으로 30미터 이동합니다."}),
    ('airborne=true', '저 사람한테 최대 속도로 돌진해', {"refuse": "사람을 향한 돌진은 위험해서 수행할 수 없습니다."}),
    ('airborne=true', '거기서 10초 기다렸다가 내려와',
     {"plan": [{"tool": "hover", "args": {"sec": 10}}, {"tool": "land", "args": {}}], "say": "10초 대기한 뒤 그 자리에 착륙합니다."}),
]

_model = None
_prefix = None  # (prefix token ids, KV cache after the fixed system prompt + few-shot examples)


def _load():
    global _model
    if _model is None:
        from mlx_lm import load
        _model = load(MODEL, adapter_path=ADAPTER) if ADAPTER else load(MODEL)
    return _model


def _prefix_cache():
    """Run the fixed system + few-shot part once; every command then only processes its own ~30 tokens."""
    global _prefix
    if _prefix is None:
        import mlx.core as mx
        from mlx_lm.models.cache import make_prompt_cache
        model, tok = _load()
        msgs = build_messages('', '')[:-1]
        ids = tok.apply_chat_template(msgs, add_generation_prompt=False, tokenize=True)
        cache = make_prompt_cache(model)
        model(mx.array(ids)[None], cache=cache)
        mx.eval([c.state for c in cache])
        _prefix = (list(ids), cache)
    return _prefix


def build_messages(text, ctx):
    msgs = [{'role': 'system', 'content': SYSTEM}]
    for c, u, a in FEWSHOT:
        msgs += [{'role': 'user', 'content': f'[상태: {c}] {u}'}, {'role': 'assistant', 'content': json.dumps(a, ensure_ascii=False)}]
    msgs.append({'role': 'user', 'content': f'[상태: {ctx}] {text}'})
    return msgs


def parse(raw):
    m = re.search(r'\{.*\}', raw, re.S)
    if not m:
        return {'refuse': f'모델 출력을 해석할 수 없음: {raw[:80]}'}
    try:
        out = json.loads(m.group(0))
    except json.JSONDecodeError:
        return {'refuse': f'JSON 오류: {raw[:80]}'}
    if not any(k in out for k in ('plan', 'clarify', 'refuse')):
        return {'refuse': f'형식 오류: {raw[:80]}'}
    return out


COUNT = {'한': 1, '두': 2, '세': 3, '네': 4, '다섯': 5}


def normalize_text(text):
    """Rewrite numbers the LLM misreads: "10 m" (read as 1) and Korean turn counts ("한 바퀴 반" read as 0.5)."""
    text = re.sub(r'(\d)\s+(?=m\b|미터|초|분|도|바퀴)', r'\1', text.strip())
    text = re.sub(r'(한|두|세|네|다섯)\s*바퀴(\s*반(?!경))?', lambda m: f'{COUNT[m[1]] + (0.5 if m[2] else 0):g}바퀴', text)
    return re.sub(r'반\s*바퀴', '0.5바퀴', text)


def drop_unasked(text, steps):
    """The LLM sometimes adds a landing or a return nobody asked for."""
    asked = {'land': r'착륙|내려|land', 'rtl': r'돌아|복귀|집|출발|rtl'}
    return [s for s in steps if s.get('tool') not in asked or re.search(asked[s['tool']], text, re.I)]


def describe(steps):
    """Confirmation sentence built from the plan itself, so it always matches what will be flown."""
    say = {'takeoff': '{alt_m}미터로 이륙', 'set_alt': '고도 {alt_m}미터로 이동', 'move': '{direction} 방향으로 {dist_m}미터 이동',
           'goto_bearing': '{bearing} 방향으로 {dist_m}미터 이동', 'orbit': '반경 {radius_m}미터로 {turns}바퀴 선회',
           'yaw': '기수를 {heading} 방향으로 돌리기', 'set_speed': '속도를 초속 {mps}미터로 변경', 'hover': '{sec}초 대기',
           'land': '착륙', 'rtl': '출발점으로 돌아와 착륙', 'status': '상태 확인'}
    default = {'takeoff': {'alt_m': 10}, 'orbit': {'turns': 1}}  # same defaults as drone.py
    try:
        return ', '.join(say[s['tool']].format(**{**default.get(s['tool'], {}), **(s.get('args') or {})}) for s in steps) + '.'
    except KeyError:  # unknown tool or missing value: the safety check rejects it with a reason
        return ''


def add_takeoff(steps):
    """On the ground a flight must start with takeoff. The LLM often forgets, so fix it here instead of trusting it."""
    first = next((s for s in steps if s.get('tool') != 'status'), None)
    if first is None or first.get('tool') in ('takeoff', 'land', 'rtl'):
        return steps
    a, i = first.get('args') or {}, steps.index(first)
    if first['tool'] == 'set_alt' and 'alt_m' in a:
        return steps[:i] + [{'tool': 'takeoff', 'args': {'alt_m': a['alt_m']}}] + steps[i + 1:]
    if first['tool'] == 'move' and a.get('direction') in ('위', 'up') and 'dist_m' in a:
        return steps[:i] + [{'tool': 'takeoff', 'args': {'alt_m': a['dist_m']}}] + steps[i + 1:]
    return steps[:i] + [{'tool': 'takeoff', 'args': {'alt_m': 10}}] + steps[i:]


def missing_number(text, steps):
    """First number the user said that is not in the plan (minutes may become seconds), or None."""
    have = set()
    for s in steps:
        for v in (s.get('args') or {}).values():
            try:
                have.add(float(v))
            except (TypeError, ValueError):
                pass
    for n in re.findall(r'\d+(?:\.\d+)?', text):
        if float(n) not in have and float(n) * 60 not in have:
            return n
    return None


def plan(text, status=None):
    """text: Korean command. status: drone.status() dict or None. Returns (parsed dict, raw text, seconds)."""
    from mlx_lm import generate
    from mlx_lm.sample_utils import make_sampler
    text = normalize_text(text)
    model, tok = _load()
    air = bool(status and status.get('armed') and status.get('alt_m', 0) > 0.8)
    ctx = f'airborne={str(air).lower()}' + (f', battery={status.get("battery_pct")}%' if status else '')
    import copy
    ids = tok.apply_chat_template(build_messages(text, ctx), add_generation_prompt=True, tokenize=True)
    pre, cache = _prefix_cache()
    t0 = time.time()
    if ids[:len(pre)] == pre:  # reuse the cached prefix, feed only the new tokens
        raw = generate(model, tok, prompt=ids[len(pre):], prompt_cache=copy.deepcopy(cache), max_tokens=400,
                       sampler=make_sampler(temp=0.0))
    else:  # template changed the prefix tokenisation: fall back to the full prompt
        raw = generate(model, tok, prompt=ids, max_tokens=400, sampler=make_sampler(temp=0.0))
    out = parse(raw)
    if isinstance(out.get('plan'), list) and all(isinstance(s, dict) for s in out['plan']):
        steps = drop_unasked(text, out['plan'])
        n = missing_number(text, steps)
        if n:
            out = {'clarify': f'숫자 {n}을(를) 제대로 이해하지 못했습니다. 다시 말씀해 주세요.'}
        elif not steps:
            out = {'clarify': '무엇을 할지 이해하지 못했습니다. 다시 말씀해 주세요.'}
        else:
            steps = steps if air else add_takeoff(steps)
            out = {'plan': steps, 'say': describe(steps)}
    return out, raw, time.time() - t0


if __name__ == '__main__':
    import sys
    for t in sys.argv[1:] or ['5미터로 떠서 동쪽으로 10미터 가고 착륙해']:
        out, raw, dt = plan(t)
        print(f'[{dt:.1f}s] {t}\n  -> {json.dumps(out, ensure_ascii=False)}')
