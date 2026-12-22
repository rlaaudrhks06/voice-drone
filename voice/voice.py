"""Voice front end: speak a Korean command -> Whisper (mlx) -> LLM plan -> safety -> spoken confirmation -> fly.

usage: voice.py [--url tcp:127.0.0.1:5770]
       voice.py --wav cmd.wav --yes        transcribe a file instead of the mic (tests)
Press Enter, speak; recording stops after ~1 s of silence. Say "응/네" to confirm, "아니/취소" to cancel.
Emergency words (정지/멈춰/착륙/복귀) skip the LLM and the confirmation.
"""
import argparse, os, re, subprocess, sys, time
import numpy as np
import sounddevice as sd
import mlx_whisper
from drone import Drone
import chat, planner

SR = 16000
STT_MODEL = os.environ.get('STT_MODEL', 'mlx-community/whisper-large-v3-turbo')
VOICE = os.environ.get('TTS_VOICE', 'Yuna')
YES_WORDS = ('응', '네', '예', '그래', '실행', '좋아', '어', '맞아', '오케이', 'ok', 'yes')
NO_WORDS = ('아니', '취소', '하지마', '하지 마', '멈춰', '노', 'no')


def say(text):
    print('🔊', text)
    try:
        subprocess.run(['say', '-v', VOICE, text], check=True, capture_output=True)
    except subprocess.CalledProcessError:
        subprocess.run(['say', text])  # fall back to the default voice


def record(max_s=10, silence_s=1.0, start_timeout_s=6):
    """Record until silence_s of quiet after speech (energy VAD) or max_s."""
    blocks, block = [], int(SR * 0.05)
    noise, spoke, quiet, t0 = None, False, 0.0, time.time()
    with sd.InputStream(samplerate=SR, channels=1, dtype='float32', blocksize=block) as st:
        while time.time() - t0 < max_s:
            x, _ = st.read(block); x = x[:, 0]; blocks.append(x)
            e = float(np.sqrt(np.mean(x ** 2)))
            if noise is None or len(blocks) < 6:  # first 0.3 s = background level
                noise = e if noise is None else max(noise, e); continue
            if e > max(noise * 3, 0.01):
                spoke, quiet = True, 0.0
            elif spoke:
                quiet += 0.05
                if quiet >= silence_s:
                    break
            elif time.time() - t0 > start_timeout_s:
                break
    return np.concatenate(blocks), spoke


def stt(audio):
    r = mlx_whisper.transcribe(audio, path_or_hf_repo=STT_MODEL, language='ko', temperature=0.0,
                               condition_on_previous_text=False)
    return r['text'].strip()


def listen(prompt='말씀하세요'):
    print(f'🎤 {prompt} (말이 끝나면 자동 종료)')
    audio, spoke = record()
    if not spoke:
        return ''
    t0 = time.time(); text = stt(audio)
    print(f'📝 "{text}"  [{time.time() - t0:.1f}s]')
    return text


def report(r):
    if r['kind'] != 'executed':
        return r['msg']
    return '명령을 마쳤습니다.' if r['ok'] else '명령을 끝내지 못했습니다. ' + r['msg']


def voice_ask(prompt):
    """Confirmation by voice: returns '' for yes, 'n' otherwise (chat.handle's contract)."""
    say(re.sub(r'\[.*?\]', '', prompt).strip())
    ans = listen('예 / 아니오')
    if any(w in ans for w in NO_WORDS):
        return 'n'
    return '' if any(w in ans for w in YES_WORDS) else 'n'


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--url', default=os.environ.get('DRONE_URL', 'tcp:127.0.0.1:5770'))
    ap.add_argument('--wav')
    ap.add_argument('--yes', action='store_true')
    a = ap.parse_args()
    print('LLM 준비 중...'); planner._prefix_cache()
    print('음성 인식 준비 중...'); stt(np.zeros(SR, dtype=np.float32))
    print('드론 연결 중...', a.url); d = Drone(a.url, log=lambda s: None)
    ask = (lambda p: (say(re.sub(r'\[.*?\]', '', p).strip()), '')[1]) if a.yes else voice_ask
    if a.wav:
        import wave
        w = wave.open(a.wav); pcm = np.frombuffer(w.readframes(w.getnframes()), '<i2').astype(np.float32) / 32768
        t0 = time.time(); text = stt(pcm); print(f'📝 "{text}"  [{time.time() - t0:.1f}s]')
        r = chat.handle(d, text, ask=ask); say(report(r)); sys.exit(0 if r['ok'] else 1)
    say('준비됐습니다. 엔터를 누르고 명령을 말씀하세요.')
    while True:
        try:
            if input('\n[Enter=말하기, q=종료] ').strip().lower() in ('q', '종료'):
                break
        except (EOFError, KeyboardInterrupt):
            break
        text = listen()
        if not text:
            say('잘 못 들었습니다.'); continue
        say(report(chat.handle(d, text, ask=ask)))
