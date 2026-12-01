"""VORA offline Vosk input. Speech ONLY: never opens a Pico serial port.

Compatible with existing clients:
    model = load_model("models/vosk-model-small-en-us-0.15")
    for text in listen_live(model, device=0): ...

Options (environment variables):
    VORA_VOSK_MODE=guided   # default: improve short, known voice phrases
    VORA_VOSK_MODE=open     # unrestricted speech (future natural-language tasks)
    VORA_MIC_DEVICE=2       # device number or exact device name override
    VORA_AUDIO_RATE=16000   # use if the microphone supports it
    VORA_VOICE_DEBUG=1      # print audio overflow and recognition diagnostics

Guided mode is deliberately constrained to currently known spoken commands;
for new commands add grammar phrases or temporarily use open mode. Neither
mode should be treated as independent confirmation of a physical command.
"""
from __future__ import annotations

import json
import os
import queue
import sys
import wave
from itertools import product

import sounddevice as sd
from vosk import KaldiRecognizer, Model

NUMBERS = [
    "one", "two", "three", "four", "five", "six", "seven", "eight", "nine", "ten",
    "eleven", "twelve", "fifteen", "twenty", "thirty", "forty", "forty five",
    "fifty", "sixty", "ninety", "one hundred", "one hundred eighty",
]


def command_grammar():
    """Return phrase-based Vosk grammar; unknown speech remains possible via [unk]."""
    phrases = {
        "stop", "stop now", "stop moving", "emergency stop", "halt",
        "exit voice mode", "quit voice mode", "stop listening",
        "open gripper", "open the gripper", "close gripper", "close the gripper",
        "go home", "go back home", "home", "return home",
        "center wrist servo", "home wrist servo",
        "go to position one", "go to position two",
        "go to the first position", "go to the second position",
        "move to position one", "move to position two",
        "move to the cup", "move to the tray", "go to the cup", "go to the tray",
    }
    for joint, direction in product(("base", "shoulder", "elbow", "wrist"),
                                    ("left", "right", "up", "down")):
        for prefix in ("move", "move the", ""):
            base = " ".join(x for x in (prefix, joint, direction) if x)
            phrases.add(base)
            for n in NUMBERS:
                phrases.add(f"{base} {n} degrees")
    for direction in ("left", "right", "up", "down"):
        phrases.add(f"move {direction}")
        for n in NUMBERS:
            phrases.add(f"move {direction} {n} degrees")
    for n in NUMBERS:
        phrases.add(f"rotate wrist to {n} degrees")
        phrases.add(f"rotate the wrist to {n} degrees")
        phrases.add(f"rotate wrist servo to {n} degrees")
    # Open-ended speech will normally decode to [unk], which is ignored by
    # command parsing.  Never fuzzy-convert unknown text into motor actions.
    # Additional Stage 9 spoken commands (VORA command coverage update).
    phrases.update({
        "go to sleep", "go to sleep position", "return to sleep",
        "park", "park the arm", "sleep", "park path clear",
        "parking path clear", "sleep path clear",
        "hey vora go to sleep", "vora go to sleep",
        "wake up", "initialize", "start up", "hey vora wake up",
        "sleep verified", "sleep position verified",
        "home verified", "physical home verified",
        "set all speeds to two rpm", "set all speeds to three rpm",
        "go back home", "return home", "return to home",
        "what is your status", "are you ready", "what are you doing",
        "show joint angles", "what are the current joint angles",
        "where is the gripper", "what was the last error",
        "what caused the last error", "what is your current position",
        "cancel", "cancel movement", "cancel remaining tasks", "cancel the remaining tasks",
        "transfer from position one to position two",
        "transfer from position two to position one",
        "move from position one to position two",
        "move from position two to position one",
    })
    for rpm in (*NUMBERS, "point five", "zero point five", "two point five"):
        phrases.add(f"set all speeds to {rpm} rpm")
        for category in ("movement", "motion", "manual", "jog", "parking"):
            phrases.add(f"set {category} speed to {rpm} rpm")
    for joint in ("base", "shoulder", "elbow", "wrist"):
        for value in NUMBERS:
            phrases.add(f"move {joint} to {value} degrees")
            phrases.add(f"move the {joint} to {value} degrees")
    phrases.add("[unk]")
    return sorted(phrases)


# Backwards-compatible export for older tests; phrase grammar, not separate words.
VOCABULARY = command_grammar()
USE_RESTRICTED_GRAMMAR = True


def load_model(path):
    """Load the model named by caller or VORA_VOSK_MODEL override."""
    return Model(os.getenv("VORA_VOSK_MODEL", path))


def _mode():
    value = os.getenv("VORA_VOSK_MODE", "guided").strip().lower()
    if value not in ("guided", "open"):
        raise ValueError("VORA_VOSK_MODE must be 'guided' or 'open'")
    return value


def _new_recognizer(model, rate):
    if _mode() == "guided":
        rec = KaldiRecognizer(model, rate, json.dumps(command_grammar()))
    else:
        rec = KaldiRecognizer(model, rate)
    if hasattr(rec, "SetWords"):
        rec.SetWords(True)
    return rec


def _device(selected):
    raw = os.getenv("VORA_MIC_DEVICE", "").strip()
    if not raw:
        return selected
    try:
        return int(raw)
    except ValueError:
        return raw


def _samplerate(device):
    info = sd.query_devices(device, "input")
    preferred = int(os.getenv("VORA_AUDIO_RATE", "16000"))
    if preferred <= 0:
        raise ValueError("VORA_AUDIO_RATE must be positive")
    try:
        sd.check_input_settings(device=device, samplerate=preferred,
                                channels=1, dtype="int16")
        return preferred
    except Exception:
        # Some USB microphones only expose 44100/48000 Hz. Vosk receives the
        # actual sample rate; do not falsely label 48 kHz audio as 16 kHz.
        return int(info["default_samplerate"])


def transcribe_file(audio_file, model_path):
    """Offline transcription helper; compatible with original caller."""
    with wave.open(audio_file, "rb") as audio:
        if audio.getnchannels() != 1 or audio.getsampwidth() != 2:
            raise ValueError("Use mono 16-bit PCM WAV")
        rec = _new_recognizer(load_model(model_path), audio.getframerate())
        while True:
            frames = audio.readframes(4000)
            if not frames:
                break
            rec.AcceptWaveform(frames)
        return json.loads(rec.FinalResult()).get("text", "").strip()


def listen_live(model, device=None):
    """Yield complete utterances from the selected input device.

    Never modifies the robot state, even when the voice text says STOP.
    The motion-service side remains responsible for priority STOP handling.
    """
    device = _device(device)
    rate = _samplerate(device)
    mode = _mode()
    debug = os.getenv("VORA_VOICE_DEBUG", "0") == "1"
    audio = queue.Queue(maxsize=100)
    overflows = [0]
    rec = _new_recognizer(model, rate)

    def callback(indata, frames, time_info, status):
        if status:
            overflows[0] += 1
        try:
            audio.put_nowait(bytes(indata))
        except queue.Full:
            overflows[0] += 1
            # Discard one old fragment; do not indefinitely replay stale audio.
            try:
                audio.get_nowait()
                audio.put_nowait(bytes(indata))
            except queue.Empty:
                pass

    print(f"VORA microphone {device!r}; sample rate {rate} Hz; recognition: {mode}")
    print("Listening; Ctrl+C to exit.")
    blocksize = max(800, round(rate * 0.1))
    with sd.RawInputStream(samplerate=rate, blocksize=blocksize, device=device,
                           dtype="int16", channels=1, callback=callback):
        seen_overflows = 0
        while True:
            data = audio.get()
            if overflows[0] != seen_overflows:
                if debug:
                    print("Audio overflow detected; ignored incomplete utterance",
                          file=sys.stderr)
                # Reset recognizer after any missing audio to avoid splicing
                # unrelated phrases into accidental movement commands.
                seen_overflows = overflows[0]
                rec = _new_recognizer(model, rate)
                continue
            if rec.AcceptWaveform(data):
                result = json.loads(rec.Result())
                heard = result.get("text", "").strip()
                if debug and heard:
                    words = result.get("result", [])
                    conf = [float(w["conf"]) for w in words if "conf" in w]
                    if conf:
                        print(f"Vosk word confidence mean: {sum(conf)/len(conf):.2f}")
                if heard and heard != "[unk]":
                    yield heard


def main():
    import argparse
    ap = argparse.ArgumentParser(description="VORA speech-only diagnostics (motors never move)")
    ap.add_argument("--list-devices", action="store_true")
    ap.add_argument("--test", action="store_true", help="Display recognized speech only")
    ap.add_argument("--model", default="models/vosk-model-small-en-us-0.15")
    args = ap.parse_args()
    if args.list_devices:
        print(sd.query_devices())
        return
    if args.test:
        for phrase in listen_live(load_model(args.model)):
            print("HEARD:", phrase, flush=True)
        return
    ap.print_help()


if __name__ == "__main__":
    main()
