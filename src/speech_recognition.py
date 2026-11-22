"""Vosk offline microphone recognizer. No Pico access."""
import json
import queue
import time
import wave
import sounddevice as sd
from vosk import Model, KaldiRecognizer

# Individual words let Vosk assemble natural commands and spoken numbers.
VOCABULARY = list(dict.fromkeys("""
base shoulder elbow wrist servo gripper move rotate turn raise lift lower
left right up down open close center home go stop emergency halt moving
please the to angle at of speed degree degrees percent and
zero one two three four five six seven eight nine ten eleven twelve
thirteen fourteen fifteen sixteen seventeen eighteen nineteen twenty
thirty forty fifty sixty seventy eighty ninety hundred don't do not never no
""".split() + ["[unk]"]))

# Prefer unrestricted decoding if grammar constrained recognition drops critical words.
USE_RESTRICTED_GRAMMAR = False

def load_model(path):
    return Model(path)

def transcribe_file(audio_file, model_path):
    with wave.open(audio_file, "rb") as audio:
        if audio.getnchannels() != 1 or audio.getsampwidth() != 2:
            raise ValueError("Use mono 16-bit PCM WAV")
        recognizer = KaldiRecognizer(Model(model_path), audio.getframerate())
        while True:
            chunk = audio.readframes(4000)
            if not chunk:
                break
            recognizer.AcceptWaveform(chunk)
        return json.loads(recognizer.FinalResult()).get("text", "")

def listen_live(model, device=None):
    audio_queue = queue.Queue(maxsize=40)
    info = sd.query_devices(device, "input")
    rate = int(info["default_samplerate"])
    recognizer = (KaldiRecognizer(model, rate, json.dumps(VOCABULARY))
                  if USE_RESTRICTED_GRAMMAR else KaldiRecognizer(model, rate))
    def callback(indata, frames, time_info, status):
        try:
            audio_queue.put_nowait(bytes(indata))
        except queue.Full:
            pass
    print("Listening; Ctrl+C to exit. Sample rate:", rate)
    with sd.RawInputStream(samplerate=rate, blocksize=4000, device=device,
                           dtype="int16", channels=1, callback=callback):
        while True:
            data = audio_queue.get()
            if recognizer.AcceptWaveform(data):
                text = json.loads(recognizer.Result()).get("text", "").strip()
                if text:
                    yield text
