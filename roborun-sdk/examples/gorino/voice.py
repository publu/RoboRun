"""Bounded push-to-talk/file speech -> Gorino task tools -> optional local spoken reply.

Microphone capture happens only when --mic-seconds is explicitly selected. Speech
recognition and the task model use the configured OpenAI account; MuJoCo itself
requires no provider account. Spoken output uses an installed local speech engine.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import wave


def transcribe(client, path, *, model='gpt-transcribe'):
    path = Path(path)
    if not path.is_file() or not 0 < path.stat().st_size < 25_000_000:
        raise ValueError('Expected a nonempty audio file below 25 MB')
    with path.open('rb') as audio:
        result = client.audio.transcriptions.create(model=model, file=audio, timeout=60)
    text = result.text.strip()
    if not text:
        raise ValueError('No speech recognized; no task submitted')
    return text


def record(path, seconds):
    import sounddevice as sd
    if not 0 < seconds <= 20:
        raise ValueError('Microphone duration must be in (0,20] seconds')
    audio = sd.rec(round(seconds * 16000), samplerate=16000, channels=1, dtype='int16')
    try:
        sd.wait()
    finally:
        sd.stop()
    with wave.open(str(path), 'wb') as output:
        output.setnchannels(1); output.setsampwidth(2); output.setframerate(16000)
        output.writeframes(audio.tobytes())


def speak(text):
    engine = shutil.which('say') or shutil.which('espeak')
    if engine is None:
        raise RuntimeError('Install a local speech engine (macOS say or espeak), or omit --speak')
    subprocess.run([engine, '--', text], check=True, timeout=60)


if __name__ == '__main__':
    from openai import OpenAI
    from .agent import run
    p = argparse.ArgumentParser(description=__doc__)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument('--audio'); src.add_argument('--mic-seconds', type=float)
    p.add_argument('--out', required=True, help='New local directory for recording and transcript/result')
    p.add_argument('--sim-assets'); p.add_argument('--checkpoint')
    p.add_argument('--model', default='gpt-6.1-sol'); p.add_argument('--transcription-model', default='gpt-transcribe')
    p.add_argument('--execute', action='store_true'); p.add_argument('--speak', action='store_true')
    args = p.parse_args()
    if args.checkpoint and not args.sim_assets: p.error('--checkpoint requires --sim-assets')
    out = Path(args.out); out.mkdir(parents=True, exist_ok=False)
    if args.sim_assets:
        from .sim_robot import SimulationRobot
        robot = SimulationRobot(args.sim_assets, args.checkpoint)
    else:
        from roborun_sdk.client import Robot
        robot = Robot()
    try:
        audio = args.audio
        if args.mic_seconds is not None:
            audio = out / 'input.wav'
            record(audio, args.mic_seconds)
        client = OpenAI(max_retries=0)
        text = transcribe(client, audio, model=args.transcription_model)
        result = run(client, robot, text, model=args.model, execute=args.execute)
        (out / 'dialogue.json').write_text(json.dumps(dict(transcript=text, reply=result, execute=args.execute), indent=2))
        print(result)
        if args.speak: speak(result)
    finally:
        if args.execute: robot.stop()
