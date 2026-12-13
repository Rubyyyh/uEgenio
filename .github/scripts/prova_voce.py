"""
Prova la parte "voce" del controller senza microfono: una voce sintetica (Piper,
voci neurali italiana e inglese) dice le frasi, il controller le trascrive con Whisper
come se arrivassero dal microfono (numeri a 16 kHz per 4 secondi, come record_audio)
e calcola i comandi.

Uso: PIPER_VOCI=<cartella delle voci> python prova_voce.py
     (le voci: python -m piper_tts.download_voices --download-dir <cartella> it_IT-paola-medium en_US-lessac-medium)
"""
import os
import sys
import tempfile
import wave
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Progetto1.0"))

try:
    import sounddevice  # noqa: F401
except Exception:
    # Sul PC Linux di GitHub non c'è un sistema audio e sounddevice non parte.
    # Qui il microfono non serve (l'audio arriva dalla voce sintetica);
    # sounddevice su Windows lo prova prova-windows.yml.
    import types

    sys.modules["sounddevice"] = types.ModuleType("sounddevice")

import AiMoodsGenAI as ctrl  # noqa: E402

# (parti della frase con la lingua della voce, comandi attesi con il robot in IDLE)
FRASI = [
    ([("it", "manda un bacio")], ["3"]),
    ([("it", "controlla la zona")], ["4"]),
    ([("it", "prendi l'oggetto")], ["7"]),
    ([("it", "fai il"), ("en", "pick and place")], ["7"]),
    ([("it", "che ore sono")], []),
]


VOCI = {"it": "it_IT-paola-medium", "en": "en_US-lessac-medium"}


def load_voices(folder: Path) -> dict:
    from piper_tts import PiperVoice

    return {lang: PiperVoice.load(folder / f"{name}.onnx") for lang, name in VOCI.items()}


def speak(voice, text: str, tmp: Path) -> np.ndarray:
    """La voce sintetica dice il testo: audio mono float32 a 16 kHz."""
    out = tmp / "voce.wav"
    with wave.open(str(out), "wb") as wav_file:
        voice.synthesize_wav(text, wav_file)
    with wave.open(str(out)) as w:
        rate = w.getframerate()
        data = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768
    n = int(len(data) * ctrl.FS / rate)
    return np.interp(np.linspace(0, len(data) - 1, n), np.arange(len(data)), data).astype(np.float32)


def like_microphone(parts: list) -> np.ndarray:
    """Come record_audio: 4 secondi a 16 kHz, la voce dopo un attimo di silenzio, a volume normale."""
    pause = np.zeros(int(0.15 * ctrl.FS), dtype=np.float32)
    voice = np.concatenate([np.concatenate([part, pause]) for part in parts])
    voice *= 0.1 / max(float(np.sqrt(np.mean(voice ** 2))), 1e-6)
    audio = np.zeros(int(ctrl.DURATION * ctrl.FS), dtype=np.float32)
    start = int(0.3 * ctrl.FS)
    voice = np.clip(voice[: len(audio) - start], -1.0, 1.0)
    audio[start:start + len(voice)] = voice
    return audio


def main() -> int:
    voices = load_voices(Path(os.environ["PIPER_VOCI"]))
    model = ctrl.load_whisper_model()
    results = []

    silence = np.zeros(int(ctrl.DURATION * ctrl.FS), dtype=np.float32)
    text = ctrl.transcribe(model, silence)
    results.append(text == "")
    print(f"{'✅' if results[-1] else '❌'} silenzio -> nessuna trascrizione ({text!r})\n", flush=True)

    with tempfile.TemporaryDirectory() as tmp:
        for parts, expected in FRASI:
            spoken = " ".join(text for _, text in parts)
            audio = like_microphone([speak(voices[lang], text, Path(tmp)) for lang, text in parts])
            heard = ctrl.transcribe(model, audio)
            commands = ctrl.analyze_commands(None, heard, "IDLE")
            results.append(commands == expected)
            print(
                f"{'✅' if results[-1] else '❌'} detto {spoken!r} -> Whisper {heard!r} "
                f"-> comandi {commands} | attesi {expected}\n",
                flush=True,
            )

    failed = results.count(False)
    print(f"{len(results) - failed}/{len(results)} frasi capite", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
