"""
Prova avvia.bat su Windows come lo usa uno studente, senza scheda né microfono.

1. Prima volta: scarica lo ZIP del commit da provare, lo estrae, apre avvia.bat
   (installa i pacchetti, controlla tutto) e verifica che arrivi in fondo.
2. Aggiornamento: estrae di nuovo lo ZIP, cambia avvia.bat e controlla che
   si aggiorni da GitHub mentre gira, riparta e arrivi in fondo senza errori di cmd.

Uso: python prova_avvio_windows.py <commit da provare>
"""
import codecs
import os
import subprocess
import sys
import threading
import time
import urllib.request
import zipfile
from pathlib import Path

REPO = "Rubyyyh/uEgenio"
WORK = Path(os.environ.get("RUNNER_TEMP", ".")) / "prova-avvio"
EXTRA_BAT_LINES = b"".join(b"rem riga in piu' per cambiare la lunghezza di avvia.bat %d\r\n" % i for i in range(8))

# Risposte di uno studente con il PC senza scheda né microfono.
COMMON_ANSWERS = {
    "Continuo lo stesso?": "s",         # microfono mancante
    "Riprovo?": "n",                    # scheda non collegata
    "Continuo senza robot": "s",
    "Carico il firmware nuovo": "n",
}
PAUSE_MARKERS = ("Press any key", "Premere un tasto")
CMD_ERRORS = ("is not recognized", "riconosciuto come comando", "was unexpected at this time", "imprevisto")
UNKNOWN_PROMPT_WAIT_S = 60
IDLE_LIMIT_S = 20 * 60


def download_and_extract(sha: str, dest: Path) -> Path:
    """Come fa lo studente: scarica lo ZIP da GitHub e fa 'Estrai tutto'."""
    zip_path = dest.with_suffix(".zip")
    url = f"https://codeload.github.com/{REPO}/zip/{sha}"
    request = urllib.request.Request(url, headers={"User-Agent": "uEgenio-prova"})
    with urllib.request.urlopen(request, timeout=120) as response:
        zip_path.write_bytes(response.read())
    with zipfile.ZipFile(zip_path) as archive:
        archive.extractall(dest)
    (folder,) = [p for p in dest.iterdir() if p.is_dir()]
    return folder / "Progetto1.0"


def run_bat(project: Path, answers: dict, timeout_s: float) -> tuple[int, str]:
    """Apre avvia.bat in cmd.exe e risponde alle domande quando compaiono."""
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUNBUFFERED"] = "1"
    # La chiave c'è già (lo studente l'ha salvata con setx): la richiesta nascosta di
    # getpass legge dalla console, non da qui.
    env["GEMINI_API_KEY"] = "chiave-finta-per-la-prova"
    proc = subprocess.Popen(
        ["cmd", "/c", str(project / "avvia.bat"), "--solo-controlli"],
        cwd=project.parent.parent,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env=env,
    )
    chunks: list[str] = []
    last_output = [time.monotonic()]
    lock = threading.Lock()

    def reader() -> None:
        decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        while True:
            data = os.read(proc.stdout.fileno(), 4096)
            if not data:
                break
            text = decoder.decode(data)
            try:
                sys.stdout.write(text)
                sys.stdout.flush()
            except (UnicodeError, OSError):
                pass  # mostrarlo nel log è un di più: raccoglierlo è quello che conta
            with lock:
                chunks.append(text)
                last_output[0] = time.monotonic()

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    answered: dict = {}
    paused = False
    start = time.monotonic()
    while proc.poll() is None:
        time.sleep(0.2)
        with lock:
            out = "".join(chunks)
            idle = time.monotonic() - last_output[0]
        for marker, answer in answers.items():
            if out.count(marker) > answered.get(marker, 0):
                answered[marker] = answered.get(marker, 0) + 1
                print(f"   [prova] rispondo {answer!r} a {marker!r}", flush=True)
                send(proc, (answer + "\n").encode())
        if not paused and any(m in out for m in PAUSE_MARKERS):
            paused = True
            print("   [prova] premo un tasto per chiudere", flush=True)
            send(proc, b"\n", close=True)
        tail = out.rstrip(" ")[-12:]
        if (tail.endswith(("[S/n]", "[s/N]", ":")) and idle > UNKNOWN_PROMPT_WAIT_S) or idle > IDLE_LIMIT_S:
            proc.kill()
            return -1, out + "\n[prova] FERMO: domanda inattesa o nessuna risposta dal programma\n"
        if time.monotonic() - start > timeout_s:
            proc.kill()
            return -1, out + "\n[prova] FERMO: tempo scaduto\n"
    thread.join(timeout=10)
    return proc.returncode, "".join(chunks)


def send(proc: subprocess.Popen, data: bytes, close: bool = False) -> None:
    """Scrive come dalla tastiera; se il programma ha già chiuso, pazienza."""
    try:
        proc.stdin.write(data)
        proc.stdin.flush()
        if close:
            proc.stdin.close()
    except OSError:
        pass


def check(results: list, name: str, ok: bool, detail: str = "") -> None:
    results.append(ok)
    print(f"{'✅' if ok else '❌'} {name}{(' — ' + detail) if detail else ''}", flush=True)


def no_cmd_errors(out: str) -> bool:
    return not any(err in out for err in CMD_ERRORS)


def prepare_console() -> None:
    """La console di GitHub su Windows è cp1252: senza UTF-8 le emoji di avvia.py la fanno cadere."""
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8", errors="replace")


def main() -> int:
    prepare_console()
    sha = sys.argv[1]
    WORK.mkdir(parents=True, exist_ok=True)
    results: list = []

    print(f"\n===== 1. Prima volta: ZIP di {sha[:7]} =====", flush=True)
    # Uno spazio nel percorso, come in C:\Users\Nome Cognome\Desktop.
    project = download_and_extract(sha, WORK / "Desktop di prova")
    # Le prove dell'aggiornamento (backup, niente file fuori da Progetto1.0) sul codice che ricevono gli studenti.
    st = subprocess.run([sys.executable, str(project / "avvia.py"), "--self-test"], capture_output=True, text=True,
                        encoding="utf-8", errors="replace", env={**os.environ, "PYTHONIOENCODING": "utf-8"})
    check(results, "self-test di avvia.py", st.returncode == 0, st.stdout[-3000:] + st.stderr[-3000:] if st.returncode else "")
    # "n" all'aggiornamento: si prova questo commit così com'è, anche se main è diverso.
    code, out = run_bat(project, {**COMMON_ANSWERS, "La scarico?": "n"}, 50 * 60)
    print(f"\n----- avvia.bat è uscito con {code} -----", flush=True)
    check(results, "trova Python", "✅ Python 3." in out)
    check(results, "controlla gli aggiornamenti", "✅ uEgenio aggiornato" in out or "Uso la versione che c'è" in out)
    check(results, "pacchetti pronti", "✅ Pacchetti installati" in out or "✅ Pacchetti Python già installati" in out)
    check(results, "self-test del controller", "✅ Self-test del controller superato" in out)
    check(results, "arriva in fondo", "✅ Controlli completati (senza robot)" in out)
    check(results, "nessun errore di cmd", no_cmd_errors(out))
    check(results, "si chiude con un tasto", any(m in out for m in PAUSE_MARKERS) and code != -1)

    # Basta un avvia.bat diverso da quello su GitHub perché l'aggiornamento parta.
    print(f"\n===== 2. Aggiornamento mentre gira: ZIP di {sha[:7]} con avvia.bat cambiato =====", flush=True)
    old_project = download_and_extract(sha, WORK / "vecchia")
    bat = old_project / "avvia.bat"
    original = bat.read_bytes()
    bat.write_bytes(original.replace(b"@echo off\r\n", b"@echo off\r\n" + EXTRA_BAT_LINES, 1))
    code, out = run_bat(old_project, {**COMMON_ANSWERS, "La scarico?": "s"}, 20 * 60)
    print(f"\n----- avvia.bat è uscito con {code} -----", flush=True)
    after_restart = out.split("riparto con la versione nuova", 1)[-1]
    backups = list((old_project / "backup").glob("*/avvia.bat"))
    check(results, "trova la versione nuova su GitHub", "⬇️ Su GitHub c'è una versione nuova" in out)
    check(results, "aggiorna e riparte", "riparto con la versione nuova" in out and "✅ Python 3." in after_restart)
    check(results, "avvia.bat sostituito mentre girava", b"riga in piu'" not in bat.read_bytes())
    check(results, "copia di avvia.bat modificato nel backup", any(b"riga in piu'" in p.read_bytes() for p in backups))
    check(results, "dopo il riavvio arriva in fondo", "✅ Controlli completati (senza robot)" in after_restart)
    check(results, "nessun errore di cmd", no_cmd_errors(out))
    check(results, "si chiude con un tasto", any(m in after_restart for m in PAUSE_MARKERS) and code != -1)

    failed = results.count(False)
    print(f"\n{len(results) - failed}/{len(results)} controlli superati", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
