"""
Avvio automatico di uEgenio.

Fa tutto quello che serve per far partire il robot:
- controlla su GitHub se c'è una versione nuova e, se vuoi, la scarica (solo Progetto1.0,
  con un backup dei file che hai modificato);
- controlla Python e installa i pacchetti mancanti;
- chiede la chiave Gemini se manca e la salva;
- trova la scheda STM32 e le chiede la versione del firmware: se è diversa da
  quella pronta in firmware/ (compilata da GitHub) chiede se caricarla;
- esegue il self-test e avvia il controller vocale.

Uso (dalla cartella Progetto1.0, oppure doppio clic su avvia.bat):
    python avvia.py
    python avvia.py --solo-controlli   # controlla tutto senza avviare il robot
    python avvia.py --self-test        # test della logica del programma di avvio
    python avvia.py --senza-aggiornamento   # non controlla GitHub
"""

from __future__ import annotations

import argparse
import contextlib
import getpass
import hashlib
import importlib
import io
import json
import os
import re
import shutil
import site
import socket
import string
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import zipfile
from importlib import metadata
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Iterable, List, Mapping, Optional, Sequence

HERE = Path(__file__).resolve().parent
REQUIREMENTS_FILE = HERE / "requirements.txt"
CONTROLLER_SCRIPT = HERE / "AiMoodsGenAI.py"

MIN_PYTHON = (3, 9)
RECOMMENDED_PYTHON = "3.12"

FIRMWARE_DIR = HERE / "uEgenio"
FIRMWARE_BUILD_DIRS = ("BUILD", "cmake_build")
# Firmware compilato da GitHub (.github/workflows/firmware.yml).
PACKAGED_FIRMWARE_DIR = HERE / "firmware"
PACKAGED_BIN_NAME = "uEgenio.bin"
PACKAGED_VERSION_NAME = "versione.txt"

# Aggiornamento automatico dallo ZIP di GitHub (solo i file dentro Progetto1.0).
GITHUB_REPO = "Rubyyyh/uEgenio"
GITHUB_BRANCH = "main"
LATEST_COMMIT_URL = f"https://api.github.com/repos/{GITHUB_REPO}/commits/{GITHUB_BRANCH}"
COMMIT_ZIP_URL = f"https://codeload.github.com/{GITHUB_REPO}/zip/{{sha}}"
PROJECT_FOLDER_IN_REPO = "Progetto1.0"
UPDATE_STATE_FILE = HERE / ".aggiornamento.json"
UPDATE_BACKUP_DIR = HERE / "backup"
UPDATE_TIMEOUT_S = 5
UPDATE_MAX_ZIP_BYTES = 50 * 1024 * 1024

# Scheda Nucleo: ST-Link di STMicroelectronics.
STLINK_VID = 0x0483
STLINK_WORDS = ("stlink", "st-link", "stmicroelectronics")

# Righe che stampa solo il firmware aggiornato (main.cpp).
NEW_FIRMWARE_MARKERS = (">> Stop: faccia felice", "6=Stop  7=Sequenza")
ANY_FIRMWARE_MARKERS = ("Mode:", ">> ")

# File presenti nella chiavetta USB che la Nucleo mostra al PC.
NUCLEO_DRIVE_FILES = ("MBED.HTM", "DETAILS.TXT")


# ============================================================
# CONTROLLI DELL'AMBIENTE
# ============================================================

def python_version_problem(version: tuple[int, int]) -> Optional[str]:
    """None se la versione di Python va bene, altrimenti il messaggio da mostrare."""
    if tuple(version[:2]) >= MIN_PYTHON:
        return None
    return (
        f"❌ Serve Python {MIN_PYTHON[0]}.{MIN_PYTHON[1]} o più recente "
        f"(trovato {version[0]}.{version[1]}). Installa Python {RECOMMENDED_PYTHON} da python.org."
    )


def parse_requirements(lines: Iterable[str]) -> List[str]:
    """Nomi dei pacchetti di requirements.txt, senza versioni, commenti e marcatori."""
    names: List[str] = []
    for line in lines:
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        for separator in (";", "[", "=", "<", ">", "!", "~", " "):
            line = line.split(separator, 1)[0]
        if line:
            names.append(line)
    return names


def missing_packages(names: Sequence[str], is_installed: Callable[[str], bool]) -> List[str]:
    return [name for name in names if not is_installed(name)]


def package_installed(name: str) -> bool:
    try:
        metadata.distribution(name)
        return True
    except metadata.PackageNotFoundError:
        return False


def install_packages(names: Sequence[str], run: Callable[[List[str]], int]) -> Optional[str]:
    """Installa i pacchetti con pip. None se va bene, altrimenti il messaggio d'errore."""
    if not names:
        return None

    code = run([sys.executable, "-m", "pip", "install", *names])
    if code == 0:
        return None
    return (
        f"❌ Installazione dei pacchetti non riuscita (pip ha restituito {code}).\n"
        "   Controlla la connessione a internet e riprova.\n"
        f"   Se l'errore riguarda torch o numba, la tua versione di Python potrebbe essere troppo nuova:\n"
        f"   installa Python {RECOMMENDED_PYTHON} (da python.org, oppure con il comando\n"
        f"   winget install -e --id Python.Python.{RECOMMENDED_PYTHON}) e riavvia avvia.bat:\n"
        f"   userà da solo Python {RECOMMENDED_PYTHON}."
    )


def add_user_site_to_path(user_site: str, enabled: bool, sys_path: List[str], add: Callable[[str], None]) -> bool:
    """
    Se pip ha installato nella cartella utente (Python installato per tutti, o dallo Store),
    quella cartella entra nel percorso di Python solo al prossimo avvio: la aggiunge subito.
    """
    if not enabled or not os.path.isdir(user_site) or user_site in sys_path:
        return False
    add(user_site)
    return True


def describe_microphone_error(exc: Exception) -> str:
    """Un pacchetto mancante non va spiegato come un microfono mancante."""
    if isinstance(exc, ImportError):
        return (
            f"Il pacchetto sounddevice non si carica ({exc}).\n"
            "   Chiudi questa finestra e riapri avvia.bat: di solito basta."
        )
    return f"Non trovo un microfono ({exc}).\n   Collegalo o controlla le impostazioni audio di Windows."


def ensure_gemini_key(
    env: Mapping[str, str],
    ask: Callable[[], str],
    save: Callable[[str], None],
) -> Optional[str]:
    """Ritorna la chiave Gemini; se manca la chiede una volta e la salva. INVIO = nessuna chiave."""
    key = env.get("GEMINI_API_KEY", "").strip()
    if key:
        return key

    key = ask().strip()
    if not key:
        return None

    save(key)
    return key


def whisper_model_cached(model_name: str, cache_root: Path) -> bool:
    """True se il modello Whisper è già stato scaricato (cache_root di solito è ~/.cache)."""
    return (cache_root / "whisper" / f"{model_name}.pt").is_file()


# ============================================================
# SCHEDA E FIRMWARE
# ============================================================

def stlink_ports(ports: Sequence[Any]) -> List[Any]:
    """Porte seriali della scheda Nucleo (ST-Link), da serial.tools.list_ports.comports()."""
    found: List[Any] = []
    for port in ports:
        text = f"{getattr(port, 'description', '') or ''} {getattr(port, 'manufacturer', '') or ''}".lower()
        if getattr(port, "vid", None) == STLINK_VID or any(word in text for word in STLINK_WORDS):
            found.append(port)
    return found


def classify_firmware(output: str) -> str:
    """'nuovo', 'vecchio' oppure 'muto' in base a ciò che ha stampato la scheda."""
    if any(marker in output for marker in NEW_FIRMWARE_MARKERS):
        return "nuovo"
    if any(marker in output for marker in ANY_FIRMWARE_MARKERS):
        return "vecchio"
    return "muto"


FIRMWARE_VERSION_LINE = re.compile(r"^FW: (\S+)[ \t]*\r?\n", re.MULTILINE)


def parse_firmware_version(output: str) -> Optional[str]:
    """La versione dall'ultima riga completa "FW: <versione>", oppure None."""
    versions = FIRMWARE_VERSION_LINE.findall(output)
    return versions[-1] if versions else None


def probe_board(ser: Any, sleep: Callable[[float], None] = time.sleep, wait_s: float = 1.5) -> tuple[str, Optional[str]]:
    """
    Manda due volte 6 (stop) e poi v (versione). Il primo 6 riporta il robot in IDLE,
    il secondo produce ">> Stop: faccia felice" solo con il firmware corretto,
    v fa stampare "FW: <versione>" al firmware che conosce le versioni.
    Ritorna (stato, versione): stato 'nuovo', 'vecchio' o 'muto'; versione None se non risponde a v.
    """
    ser.reset_input_buffer()
    ser.write(b"6")
    sleep(0.5)
    ser.write(b"6")
    sleep(0.2)
    ser.write(b"v")
    sleep(wait_s)
    output = ser.read(ser.in_waiting or 0).decode("ascii", errors="ignore")
    version = parse_firmware_version(output)
    status = "nuovo" if version is not None else classify_firmware(output)
    return status, version


def packaged_firmware(folder: Path) -> Optional[tuple[Path, str]]:
    """Il firmware compilato da GitHub: (uEgenio.bin, versione) se ci sono entrambi."""
    bin_path = folder / PACKAGED_BIN_NAME
    version_path = folder / PACKAGED_VERSION_NAME
    if not bin_path.is_file() or not version_path.is_file():
        return None
    try:
        lines = version_path.read_text(encoding="utf-8-sig", errors="replace").split()
    except OSError:
        return None
    return (bin_path, lines[0]) if lines else None


def describe_board_firmware(status: str, version: Optional[str]) -> str:
    """Cosa c'è sulla scheda, in parole semplici, dal risultato di probe_board."""
    if version == "dev":
        return "firmware compilato a mano (versione dev)"
    if version:
        return f"firmware versione {version}"
    if status == "nuovo":
        return "firmware senza numero di versione"
    if status == "vecchio":
        return "firmware vecchio"
    return "nessuna risposta"


def parse_latest_commit(text: str) -> Optional[tuple[str, str]]:
    """(sha, titolo) dalla risposta di api.github.com/repos/.../commits/main, oppure None."""
    try:
        data = json.loads(text)
    except ValueError:
        return None
    if not isinstance(data, dict):
        return None
    sha = data.get("sha")
    if not isinstance(sha, str) or not re.fullmatch(r"[0-9a-f]{7,40}", sha):
        return None
    commit = data.get("commit") if isinstance(data.get("commit"), dict) else {}
    message = str(commit.get("message") or "").strip()
    return sha, (message.splitlines()[0] if message else "")


def is_safe_relative(rel: str) -> bool:
    parts = rel.split("/")
    return all(part not in ("", ".", "..") and ":" not in part and "\\" not in part for part in parts)


def safe_local_path(folder: Path, rel: str) -> Path:
    """Il percorso di `rel` dentro `folder`; errore se uscirebbe dalla cartella."""
    if not is_safe_relative(rel):
        raise ValueError(f"percorso fuori dalla cartella: {rel}")
    return folder.joinpath(*rel.split("/"))


def zip_project_files(data: bytes) -> Optional[dict]:
    """
    I file di Progetto1.0 dentro lo ZIP di GitHub ("<repo>-<sha>/Progetto1.0/..."),
    con il percorso relativo a Progetto1.0. Le voci con ".." o assolute sono scartate.
    """
    try:
        archive = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        return None

    files = {}
    with archive:
        for info in archive.infolist():
            if info.is_dir():
                continue
            parts = info.filename.replace("\\", "/").split("/")
            if len(parts) < 3 or parts[0] in ("", ".", "..") or parts[1] != PROJECT_FOLDER_IN_REPO:
                continue
            rel = "/".join(parts[2:])
            if is_safe_relative(rel):
                files[rel] = archive.read(info)
    return files


def file_digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def load_update_state(path: Path) -> dict:
    """Commit e impronte dei file dell'ultimo aggiornamento; {} se manca o è rovinato."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict) or not isinstance(data.get("commit"), str) or not isinstance(data.get("files"), dict):
        return {}
    return data


def save_update_state(path: Path, commit: str, files: Mapping[str, str]) -> None:
    temporary = path.with_name(path.name + ".nuovo")
    temporary.write_text(json.dumps({"commit": commit, "files": dict(files)}, indent=1, sort_keys=True), encoding="utf-8")
    try:
        os.replace(temporary, path)
    except OSError:
        temporary.unlink()
        raise


def save_update_state_or_warn(path: Path, commit: str, files: Mapping[str, str]) -> None:
    """Un errore nel salvare la versione non deve impedire al robot di partire."""
    try:
        save_update_state(path, commit, files)
    except OSError as exc:
        print(f"⚠️ Non riesco a salvare {path.name} ({exc}): al prossimo avvio ricontrollo i file.")


def plan_update(local_dir: Path, new_files: Mapping[str, bytes], state_files: Optional[Mapping[str, str]]) -> tuple[List[str], List[str]]:
    """
    (file da scrivere, file da salvare prima nel backup).
    `state_files` sono le impronte dei file di GitHub all'ultimo aggiornamento (None = mai aggiornato).
    - Un file non cambiato su GitHub da allora resta com'è sul PC (anche se lo studente lo ha
      modificato o cancellato).
    - Va nel backup un file che cambia e che lo studente ha modificato: impronta diversa da
      quella salvata, oppure nessuna impronta salvata.
    """
    to_write: List[str] = []
    to_backup: List[str] = []
    for rel in sorted(new_files):
        path = safe_local_path(local_dir, rel)
        if state_files is not None and state_files.get(rel) == file_digest(new_files[rel]):
            continue
        if not path.is_file():
            to_write.append(rel)
            continue
        current = path.read_bytes()
        if current == new_files[rel]:
            continue
        to_write.append(rel)
        if state_files is None or state_files.get(rel) != file_digest(current):
            to_backup.append(rel)
    return to_write, to_backup


def apply_update(
    local_dir: Path, new_files: Mapping[str, bytes], to_write: Sequence[str], to_backup: Sequence[str], backup_dir: Path
) -> None:
    """Copia nel backup i file modificati dallo studente, poi scrive i file nuovi."""
    # Prima controlla tutti i percorsi: un percorso sbagliato non lascia un aggiornamento a metà.
    targets = {rel: safe_local_path(local_dir, rel) for rel in to_write}
    copies = {rel: (safe_local_path(local_dir, rel), safe_local_path(backup_dir, rel)) for rel in to_backup}

    for source, destination in copies.values():
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)

    for rel, path in targets.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(path.name + ".nuovo")
        temporary.write_bytes(new_files[rel])
        try:
            os.replace(temporary, path)
        except OSError:
            temporary.unlink()
            raise


def is_git_checkout(here: Path) -> bool:
    """La cartella viene da git clone: lì si aggiorna con git pull, non con lo ZIP."""
    return (here / ".git").exists() or (here.parent / ".git").exists()


def describe_update_error(exc: Exception) -> str:
    """Il motivo per cui non si riesce a parlare con GitHub, in parole semplici."""
    if isinstance(exc, urllib.error.HTTPError):
        if exc.code in (403, 429):
            return "GitHub ha ricevuto troppe richieste da questa rete, riprova più tardi"
        return f"GitHub ha risposto con l'errore {exc.code}"
    if isinstance(exc, (TimeoutError, socket.timeout)) or "timed out" in str(exc):
        return "GitHub non risponde"
    if isinstance(exc, urllib.error.URLError):
        return f"niente internet o rete bloccata: {exc.reason}"
    return str(exc) or type(exc).__name__


def http_get(url: str, timeout: float) -> bytes:
    request = urllib.request.Request(url, headers={"User-Agent": "uEgenio-avvio", "Accept": "application/vnd.github+json"})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        data = response.read(UPDATE_MAX_ZIP_BYTES + 1)
    if len(data) > UPDATE_MAX_ZIP_BYTES:
        raise ValueError("file scaricato troppo grande")
    return data


def restart_command(solo_controlli: bool) -> List[str]:
    """Riparte con avvia.py appena aggiornato, senza ricontrollare gli aggiornamenti."""
    command = [sys.executable, str(HERE / "avvia.py"), "--senza-aggiornamento"]
    if solo_controlli:
        command.append("--solo-controlli")
    return command


LAUNCHER_TEST_TIMEOUT_S = 120


def launcher_self_test(data: bytes) -> Optional[str]:
    """
    Prova un avvia.py scaricato prima di sostituire quello che c'è: lo salva in una
    cartella temporanea e lancia il suo --self-test. None se va bene, altrimenti il motivo.
    Serve perché è avvia.py a scaricare gli aggiornamenti: un avvia.py rotto non
    potrebbe più scaricare la correzione.
    """
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "avvia.py"
        script.write_bytes(data)
        try:
            result = subprocess.run(
                [sys.executable, str(script), "--self-test"],
                cwd=tmp,
                env=child_env(),
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=LAUNCHER_TEST_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            return "la prova non è finita in tempo"
        except OSError as exc:
            return f"non riesco a lanciare la prova ({exc})"
    if result.returncode == 0:
        return None
    lines = [line for line in (result.stderr or result.stdout or "").strip().splitlines() if line.strip()]
    return lines[-1].strip() if lines else f"codice di uscita {result.returncode}"


def step_update(
    here: Path,
    fetch: Callable[[str, float], bytes],
    ask: Callable[[str, bool], bool],
    check_launcher: Callable[[bytes], Optional[str]] = launcher_self_test,
) -> str:
    """
    Controlla su GitHub se c'è una versione nuova di Progetto1.0 e, se lo studente vuole,
    la scarica. Ritorna "riavvia" se ha aggiornato i file, altrimenti "continua".
    Un avvia.py nuovo che non supera il suo self-test non viene installato.
    """
    if is_git_checkout(here):
        print("ℹ️ Questa cartella viene da git: per aggiornarla usa git pull.")
        return "continua"

    try:
        latest = parse_latest_commit(fetch(LATEST_COMMIT_URL, UPDATE_TIMEOUT_S).decode("utf-8", errors="replace"))
    except Exception as exc:
        print(f"ℹ️ Non riesco a controllare gli aggiornamenti ({describe_update_error(exc)}): uso la versione che c'è.")
        return "continua"
    if latest is None:
        print("ℹ️ GitHub ha risposto in modo strano: uso la versione che c'è.")
        return "continua"

    sha, title = latest
    state_path = here / UPDATE_STATE_FILE.name
    state = load_update_state(state_path)
    if state.get("commit") == sha:
        print(f"✅ uEgenio aggiornato (versione {sha[:7]})")
        return "continua"

    try:
        new_files = zip_project_files(fetch(COMMIT_ZIP_URL.format(sha=sha), 60))
    except Exception as exc:
        print(f"ℹ️ Non riesco a scaricare la versione nuova ({describe_update_error(exc)}): uso quella che c'è.")
        return "continua"
    if not new_files:
        print("ℹ️ Lo ZIP scaricato da GitHub non è valido: uso la versione che c'è.")
        return "continua"

    try:
        to_write, to_backup = plan_update(here, new_files, state.get("files") if state else None)
    except OSError as exc:
        print(f"ℹ️ Non riesco a leggere i file di questa cartella ({exc}): uso la versione che c'è.")
        return "continua"
    digests = {rel: file_digest(data) for rel, data in new_files.items()}
    if not to_write:
        save_update_state_or_warn(state_path, sha, digests)
        print(f"✅ uEgenio aggiornato (versione {sha[:7]})")
        return "continua"

    # La versione resta da installare: al prossimo avvio si riprova, così una correzione arriva.
    if "avvia.py" in to_write:
        problem = check_launcher(new_files["avvia.py"])
        if problem is not None:
            print(f"⚠️ Su GitHub c'è una versione nuova ({sha[:7]}), ma il suo avvia.py non supera la prova:")
            print(f"   {problem}")
            print("ℹ️ Uso la versione che c'è. Riprovo al prossimo avvio.")
            return "continua"

    print(f"⬇️ Su GitHub c'è una versione nuova di uEgenio ({sha[:7]}: {title}).")
    print(f"   Cambiano {len(to_write)} file.")
    if to_backup and state:
        print(f"   {len(to_backup)} li hai modificati tu: prima di sostituirli li copio nella cartella backup.")
    elif to_backup:
        print(f"   {len(to_backup)} sono diversi sul PC e non so se sono modifiche tue:")
        print("   prima di sostituirli li copio nella cartella backup.")
    if not ask("   La scarico?", True):
        print("ℹ️ Uso la versione che c'è.")
        return "continua"

    backup_dir = here / UPDATE_BACKUP_DIR.name / time.strftime("%Y-%m-%d_%H%M%S")
    try:
        apply_update(here, new_files, to_write, to_backup, backup_dir)
    except OSError as exc:
        print(f"❌ Aggiornamento non finito: {exc}")
        print("   Chiudi i programmi che usano i file di uEgenio (per esempio Mbed Studio)")
        print("   e riapri avvia.bat: riproverò.")
        return "continua"

    save_update_state_or_warn(state_path, sha, digests)
    if to_backup:
        print(f"💾 Le tue modifiche sono salvate in {backup_dir}")
    print(f"✅ Aggiornato alla versione {sha[:7]}: riparto con la versione nuova...\n")
    return "riavvia"


def firmware_update_needed(board_version: Optional[str], packaged_version: str) -> bool:
    """Va caricato se la scheda ha un'altra versione o non sa dirla (firmware vecchio, 'dev')."""
    return board_version != packaged_version


def find_firmware_bin(firmware_dir: Path) -> Optional[Path]:
    """Il .bin compilato più recente (Mbed Studio / mbed-cli), escluso mbed-os."""
    candidates: List[Path] = []
    for build_dir in FIRMWARE_BUILD_DIRS:
        root = firmware_dir / build_dir
        if not root.is_dir():
            continue
        for path in root.rglob("*.bin"):
            if "mbed-os" not in path.relative_to(firmware_dir).parts and path.is_file():
                candidates.append(path)
    return max(candidates, key=lambda p: p.stat().st_mtime, default=None)


def nucleo_drives(roots: Iterable[Path]) -> List[Path]:
    """Unità (es. D:\\) che sono la chiavetta della Nucleo: copiando un .bin la si programma."""
    return [root for root in roots if any((root / name).is_file() for name in NUCLEO_DRIVE_FILES)]


def windows_drive_roots() -> List[Path]:
    """Unità rimovibili di Windows (la Nucleo è una di queste). [] su altri sistemi."""
    if os.name != "nt":
        return []

    import ctypes

    kernel32 = ctypes.windll.kernel32
    # Nessuna finestra "inserisci un disco" per i lettori di schede vuoti.
    kernel32.SetErrorMode(0x0001)  # SEM_FAILCRITICALERRORS
    drive_removable = 2
    mask = kernel32.GetLogicalDrives()

    roots: List[Path] = []
    for index, letter in enumerate(string.ascii_uppercase):
        if mask & (1 << index) and kernel32.GetDriveTypeW(f"{letter}:\\") == drive_removable:
            roots.append(Path(f"{letter}:\\"))
    return roots


def wait_for_port(
    list_ports: Callable[[], Sequence[Any]],
    timeout_s: float = 15,
    sleep: Callable[[float], None] = time.sleep,
) -> Optional[str]:
    """Aspetta che la scheda ricompaia (es. dopo il caricamento del firmware)."""
    step = 0.5
    waited = 0.0
    while True:
        ports = stlink_ports(list_ports())
        if ports:
            return ports[0].device
        if waited >= timeout_s:
            return None
        sleep(step)
        waited += step


# ============================================================
# SELF-TEST
# ============================================================

class SelfTest:
    """Raccoglie i risultati con lo stesso formato ✅/❌ di AiMoodsGenAI.py."""

    def __init__(self) -> None:
        self.ok = True

    def check(self, name: str, test: Callable[[], Any], expected: Any) -> None:
        try:
            got = test()
        except Exception as exc:  # una funzione mancante o rotta è un test fallito
            got = f"errore: {exc!r}"
        passed = got == expected
        self.ok = self.ok and passed
        print(f"  {'✅' if passed else '❌'} {name} -> {got!r} | atteso {expected!r}")


def run_self_test() -> int:
    t = SelfTest()

    print("🧪 Self-test ambiente:")
    t.check("Python 3.8 -> messaggio con 3.9", lambda: "3.9" in (python_version_problem((3, 8)) or ""), True)
    t.check("Python 3.9 -> ok", lambda: python_version_problem((3, 9)), None)
    t.check("Python 3.13 -> ok", lambda: python_version_problem((3, 13)), None)

    t.check(
        "parse_requirements",
        lambda: parse_requirements([
            "sounddevice\n", "numpy>=1.24\n", "# commento\n", "\n",
            "google-genai ; python_version>'3.8'\n", "openai-whisper==20250625\r\n",
        ]),
        ["sounddevice", "numpy", "google-genai", "openai-whisper"],
    )
    t.check(
        "missing_packages",
        lambda: missing_packages(["numpy", "pyserial"], lambda n: n == "numpy"),
        ["pyserial"],
    )

    received: List[List[str]] = []

    def fake_run(code: int) -> Callable[[List[str]], int]:
        def run(cmd: List[str]) -> int:
            received.append(cmd)
            return code
        return run

    t.check("pip fallisce -> messaggio con 3.12", lambda: "3.12" in (install_packages(["pyserial"], fake_run(1)) or ""), True)
    t.check("pip ok -> None", lambda: install_packages(["pyserial"], fake_run(0)), None)
    t.check("comando pip", lambda: received[-1], [sys.executable, "-m", "pip", "install", "pyserial"])

    t.check("pip fallisce -> messaggio con il comando winget", lambda: "winget install -e --id Python.Python.3.12" in (install_packages(["pyserial"], fake_run(1)) or ""), True)

    # pip installa nella cartella utente se quella di Python non è scrivibile:
    # Python la aggiunge al percorso solo all'avvio, quindi va aggiunta a mano.
    with tempfile.TemporaryDirectory() as tmp:
        user_site = str(Path(tmp) / "site-packages")
        added: List[str] = []
        t.check("cartella utente che non esiste -> niente", lambda: add_user_site_to_path(user_site, True, [], added.append), False)
        Path(user_site).mkdir()
        (Path(user_site) / "uegenio_prova_utente.py").write_text("VALORE = 42\n", encoding="utf-8")
        t.check("cartella utente disattivata -> niente", lambda: add_user_site_to_path(user_site, False, [], added.append), False)
        t.check("cartella utente già nel percorso -> niente", lambda: add_user_site_to_path(user_site, True, [user_site], added.append), False)
        t.check("... nessuna aggiunta", lambda: added, [])

        def import_after_add() -> Any:
            saved_path = list(sys.path)
            try:
                add_user_site_to_path(user_site, True, sys.path, site.addsitedir)
                importlib.invalidate_caches()
                return importlib.import_module("uegenio_prova_utente").VALORE
            finally:
                sys.path[:] = saved_path
                sys.modules.pop("uegenio_prova_utente", None)

        t.check("pacchetto nella cartella utente importabile subito", import_after_add, 42)

    t.check(
        "microfono: pacchetto mancante non è un microfono mancante",
        lambda: "sounddevice" in describe_microphone_error(ModuleNotFoundError("No module named 'sounddevice'"))
        and "microfono" not in describe_microphone_error(ModuleNotFoundError("No module named 'sounddevice'")).lower(),
        True,
    )
    t.check(
        "microfono: nessun dispositivo",
        lambda: describe_microphone_error(ValueError("No input device matching")).startswith("Non trovo un microfono"),
        True,
    )

    asked: List[bool] = []
    saved: List[str] = []

    def ask(answer: str) -> Callable[[], str]:
        def _ask() -> str:
            asked.append(True)
            return answer
        return _ask

    t.check("chiave già impostata", lambda: ensure_gemini_key({"GEMINI_API_KEY": "k"}, ask("x"), saved.append), "k")
    t.check("... senza chiederla", lambda: asked, [])
    t.check("chiave saltata con INVIO", lambda: ensure_gemini_key({}, ask(""), saved.append), None)
    t.check("... e non salvata", lambda: saved, [])
    t.check("chiave inserita", lambda: ensure_gemini_key({}, ask(" abc "), saved.append), "abc")
    t.check("... e salvata", lambda: saved, ["abc"])

    with tempfile.TemporaryDirectory() as tmp:
        cache = Path(tmp)
        t.check("modello Whisper assente", lambda: whisper_model_cached("small", cache), False)
        (cache / "whisper").mkdir()
        (cache / "whisper" / "small.pt").write_bytes(b"x")
        t.check("modello Whisper presente", lambda: whisper_model_cached("small", cache), True)

    print("\n🧪 Self-test scheda e firmware:")
    com5 = SimpleNamespace(device="COM5", vid=0x0483, description="STMicroelectronics STLink Virtual COM Port (COM5)", manufacturer="STMicroelectronics")
    com3 = SimpleNamespace(device="COM3", vid=0x8087, description="Bluetooth", manufacturer="Microsoft")
    com7 = SimpleNamespace(device="COM7", vid=None, description="STLink Virtual COM Port", manufacturer=None)
    t.check("porte ST-Link", lambda: [p.device for p in stlink_ports([com5, com3, com7])], ["COM5", "COM7"])

    t.check("firmware: risposta allo stop", lambda: classify_firmware(">> Stop: faccia felice\r\n"), "nuovo")
    t.check(
        "firmware: banner nuovo",
        lambda: classify_firmware("IDLE:   1=Happy  2=Sad  3=Kiss+Heart  4=Patrol  5=Braccio loop  6=Stop  7=Sequenza braccio"),
        "nuovo",
    )
    t.check("firmware: solo righe Mode", lambda: classify_firmware("Mode: IDLE | comandi: 1 2 3 4 5 7\r\n"), "vecchio")
    t.check("firmware: messaggio patrol", lambda: classify_firmware(">> PATROL MODE DISATTIVATA"), "vecchio")
    t.check("firmware: niente", lambda: classify_firmware(""), "muto")
    t.check("firmware: rumore", lambda: classify_firmware("\x00\xff"), "muto")

    class FakeBoard:
        """Seriale finta: `reply(n)` è il testo stampato dopo l'n-esimo comando."""

        def __init__(self, reply: Callable[[int], str]) -> None:
            self.reply = reply
            self.written: List[bytes] = []
            self.buffer = b"vecchio output prima della prova\r\n"

        @property
        def in_waiting(self) -> int:
            return len(self.buffer)

        def reset_input_buffer(self) -> None:
            self.buffer = b""

        def write(self, data: bytes) -> int:
            self.written.append(data)
            self.buffer += self.reply(len(self.written)).encode("ascii")
            return len(data)

        def read(self, size: int) -> bytes:
            data, self.buffer = self.buffer[:size], self.buffer[size:]
            return data

    t.check("versione: riga FW", lambda: parse_firmware_version("FW: abc1234\r\n"), "abc1234")
    t.check(
        "versione: righe Mode intorno, due righe FW -> l'ultima",
        lambda: parse_firmware_version("Mode: IDLE | comandi\r\nFW: dev\r\nMode: IDLE\r\nFW: abc1234\r\nMode: IDLE | com"),
        "abc1234",
    )
    t.check("versione: nessuna riga FW", lambda: parse_firmware_version("Mode: IDLE\r\n"), None)
    t.check("versione: riga FW non finita", lambda: parse_firmware_version("Mode: IDLE\r\nFW: ab"), None)
    t.check("versione: riga completa prima di una non finita", lambda: parse_firmware_version("FW: abc1234\r\nFW: ab"), "abc1234")
    t.check("versione: solo LF", lambda: parse_firmware_version("FW: dev\n"), "dev")

    new_board = FakeBoard(lambda n: {
        1: ">> PATROL MODE DISATTIVATA\r\n",
        2: ">> Stop: faccia felice\r\nMode: IDLE | comandi\r\n",
        3: "FW: abc1234\r\n",
    }[n])
    stop_only_board = FakeBoard(lambda n: ">> Stop: faccia felice\r\n" if n == 2 else "")
    old_board = FakeBoard(lambda n: "Mode: IDLE | comandi: 1 2 3 4 5 7\r\n")
    mute_board = FakeBoard(lambda n: "")
    no_sleep = lambda seconds: None
    t.check("prova scheda con versione", lambda: probe_board(new_board, sleep=no_sleep), ("nuovo", "abc1234"))
    t.check("prova scheda senza comando v", lambda: probe_board(stop_only_board, sleep=no_sleep), ("nuovo", None))
    t.check("prova firmware vecchio", lambda: probe_board(old_board, sleep=no_sleep), ("vecchio", None))
    t.check("prova scheda muta", lambda: probe_board(mute_board, sleep=no_sleep), ("muto", None))
    t.check(
        "comandi inviati nella prova",
        lambda: [b.written for b in (new_board, stop_only_board, old_board, mute_board)],
        [[b"6", b"6", b"v"]] * 4,
    )

    t.check("descrizione: con versione", lambda: describe_board_firmware("nuovo", "abc1234"), "firmware versione abc1234")
    t.check("descrizione: compilato a mano", lambda: describe_board_firmware("nuovo", "dev"), "firmware compilato a mano (versione dev)")
    t.check("descrizione: senza comando v", lambda: describe_board_firmware("nuovo", None), "firmware senza numero di versione")
    t.check("descrizione: vecchio", lambda: describe_board_firmware("vecchio", None), "firmware vecchio")
    t.check("descrizione: muta", lambda: describe_board_firmware("muto", None), "nessuna risposta")

    t.check("aggiornare: scheda senza versione", lambda: firmware_update_needed(None, "abc"), True)
    t.check("aggiornare: scheda compilata a mano (dev)", lambda: firmware_update_needed("dev", "abc"), True)
    t.check("aggiornare: stessa versione", lambda: firmware_update_needed("abc", "abc"), False)
    t.check("aggiornare: versione diversa", lambda: firmware_update_needed("abc", "def"), True)

    with tempfile.TemporaryDirectory() as tmp:
        ready = Path(tmp)
        t.check("firmware pronto: cartella vuota", lambda: packaged_firmware(ready), None)
        t.check("firmware pronto: cartella che non esiste", lambda: packaged_firmware(ready / "manca"), None)
        (ready / "uEgenio.bin").write_bytes(b"bin")
        t.check("firmware pronto: manca versione.txt", lambda: packaged_firmware(ready), None)
        (ready / "versione.txt").write_bytes(b"abc1234\r\n")
        t.check("firmware pronto: .bin + versione (CRLF)", lambda: packaged_firmware(ready), (ready / "uEgenio.bin", "abc1234"))
        (ready / "versione.txt").write_bytes(b"\xef\xbb\xbf  abc1234  \n")
        t.check("firmware pronto: versione con BOM e spazi", lambda: packaged_firmware(ready), (ready / "uEgenio.bin", "abc1234"))
        (ready / "versione.txt").write_bytes(b"")
        t.check("firmware pronto: versione.txt vuoto", lambda: packaged_firmware(ready), None)
        (ready / "versione.txt").write_bytes(b"abc1234\n")
        (ready / "uEgenio.bin").unlink()
        t.check("firmware pronto: manca il .bin", lambda: packaged_firmware(ready), None)

    with tempfile.TemporaryDirectory() as tmp:
        fw = Path(tmp)
        t.check("nessun .bin", lambda: find_firmware_bin(fw), None)
        old_bin = fw / "BUILD" / "NUCLEO_F401RE" / "ARMC6" / "uEgenio.bin"
        new_bin = fw / "cmake_build" / "NUCLEO_F401RE" / "develop" / "GCC_ARM" / "uEgenio.bin"
        lib_bin = fw / "mbed-os" / "BUILD" / "x.bin"
        for index, path in enumerate((old_bin, new_bin, lib_bin)):
            path.parent.mkdir(parents=True)
            path.write_bytes(b"bin")
            os.utime(path, (1_700_000_000 + index * 100, 1_700_000_000 + index * 100))
        t.check(".bin più recente, escluso mbed-os", lambda: find_firmware_bin(fw), new_bin)

        drive_a, drive_b, drive_c = fw / "a", fw / "b", fw / "c"
        for drive in (drive_a, drive_b, drive_c):
            drive.mkdir()
        (drive_a / "MBED.HTM").write_text("x")
        (drive_c / "DETAILS.TXT").write_text("x")
        t.check("unità Nucleo", lambda: nucleo_drives([drive_a, drive_b, drive_c]), [drive_a, drive_c])

    answers = iter([[], [], [com5]])
    t.check("la scheda ricompare dopo qualche secondo", lambda: wait_for_port(lambda: next(answers), sleep=no_sleep), "COM5")
    t.check("la scheda non ricompare", lambda: wait_for_port(lambda: [], timeout_s=1, sleep=no_sleep), None)

    print("\n🧪 Self-test aggiornamento da GitHub:")
    api_reply = json.dumps({"sha": "abc1234def5678", "commit": {"message": "Gemini su v1beta\n\nDettagli..."}})
    t.check("ultimo commit di main", lambda: parse_latest_commit(api_reply), ("abc1234def5678", "Gemini su v1beta"))
    t.check("risposta API rotta", lambda: parse_latest_commit("<html>rate limit</html>"), None)
    t.check("risposta API senza sha", lambda: parse_latest_commit('{"message": "Not Found"}'), None)

    def make_zip(entries: Mapping[str, bytes]) -> bytes:
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, "w") as archive:
            for name, data in entries.items():
                archive.writestr(name, data)
        return buffer.getvalue()

    github_zip = make_zip({
        "uEgenio-abc/": b"",
        "uEgenio-abc/README.md": b"readme",
        "uEgenio-abc/Progetto1.0/": b"",
        "uEgenio-abc/Progetto1.0/avvia.py": b"nuovo avvia",
        "uEgenio-abc/Progetto1.0/uEgenio/main.cpp": b"nuovo main",
        "uEgenio-abc/Progetto1.0/../evil.txt": b"fuori",
        "uEgenio-abc/Progetto1.0/uEgenio/../../../evil2.txt": b"fuori",
        "/abs.txt": b"assoluto",
    })
    t.check(
        "ZIP: solo i file di Progetto1.0, niente percorsi pericolosi",
        lambda: zip_project_files(github_zip),
        {"avvia.py": b"nuovo avvia", "uEgenio/main.cpp": b"nuovo main"},
    )
    t.check("ZIP rotto", lambda: zip_project_files(b"non sono uno zip"), None)
    t.check("impronta", lambda: file_digest(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")

    with tempfile.TemporaryDirectory() as tmp:
        outside = Path(tmp)
        local = outside / "Progetto1.0"
        (local / "uEgenio").mkdir(parents=True)
        (local / "uguale.txt").write_bytes(b"uguale")
        (local / "intatto.txt").write_bytes(b"vecchio intatto")
        (local / "modificato.txt").write_bytes(b"cambiato dallo studente")
        (local / "solo_locale.txt").write_bytes(b"mio")
        new_files = {
            "uguale.txt": b"uguale",
            "intatto.txt": b"nuovo intatto",
            "modificato.txt": b"nuovo modificato",
            "uEgenio/nuovo.cpp": b"nuovo file",
        }
        state = {
            "uguale.txt": file_digest(b"uguale"),
            "intatto.txt": file_digest(b"vecchio intatto"),
            "modificato.txt": file_digest(b"versione scaricata"),
        }
        t.check(
            "da aggiornare e da salvare (con stato)",
            lambda: plan_update(local, new_files, state),
            (["intatto.txt", "modificato.txt", "uEgenio/nuovo.cpp"], ["modificato.txt"]),
        )
        t.check(
            "senza stato: backup di ogni file che cambia",
            lambda: plan_update(local, new_files, None),
            (["intatto.txt", "modificato.txt", "uEgenio/nuovo.cpp"], ["intatto.txt", "modificato.txt"]),
        )
        t.check("tutto uguale -> niente", lambda: plan_update(local, {"uguale.txt": b"uguale"}, None), ([], []))
        upstream_unchanged = {"modificato.txt": file_digest(b"nuovo modificato"), "uEgenio/nuovo.cpp": file_digest(b"nuovo file")}
        t.check(
            "modificato dallo studente, uguale su GitHub -> resta il suo",
            lambda: plan_update(local, {"modificato.txt": b"nuovo modificato"}, upstream_unchanged),
            ([], []),
        )
        t.check(
            "cancellato dallo studente, uguale su GitHub -> resta cancellato",
            lambda: plan_update(local, {"uEgenio/nuovo.cpp": b"nuovo file"}, upstream_unchanged),
            ([], []),
        )

        backup = local / "backup" / "prova"
        to_write, to_backup = plan_update(local, new_files, state)
        apply_update(local, new_files, to_write, to_backup, backup)
        t.check("file aggiornato", lambda: (local / "intatto.txt").read_bytes(), b"nuovo intatto")
        t.check("file modificato aggiornato", lambda: (local / "modificato.txt").read_bytes(), b"nuovo modificato")
        t.check("file nuovo in sottocartella", lambda: (local / "uEgenio" / "nuovo.cpp").read_bytes(), b"nuovo file")
        t.check("backup della modifica dello studente", lambda: (backup / "modificato.txt").read_bytes(), b"cambiato dallo studente")
        t.check("nessun backup dei file non toccati", lambda: (backup / "intatto.txt").exists(), False)
        t.check("file solo locale lasciato", lambda: (local / "solo_locale.txt").read_bytes(), b"mio")
        t.check("niente scritto fuori da Progetto1.0", lambda: sorted(p.name for p in outside.iterdir()), ["Progetto1.0"])
        t.check(
            "percorso pericoloso rifiutato",
            lambda: apply_update(local, {"../fuori.txt": b"x"}, ["../fuori.txt"], [], backup) or (outside / "fuori.txt").exists(),
            "errore: ValueError('percorso fuori dalla cartella: ../fuori.txt')",
        )

        state_path = local / ".aggiornamento.json"
        t.check("stato assente", lambda: load_update_state(state_path), {})
        save_update_state(state_path, "abc1234def", {"a.txt": "123"})
        t.check("stato salvato e riletto", lambda: load_update_state(state_path), {"commit": "abc1234def", "files": {"a.txt": "123"}})
        state_path.write_text("{rotto", encoding="utf-8")
        t.check("stato rotto -> come assente", lambda: load_update_state(state_path), {})

        t.check("non è un clone git", lambda: is_git_checkout(local), False)
        (outside / ".git").mkdir()
        t.check("clone git", lambda: is_git_checkout(local), True)

    t.check(
        "errore: niente internet",
        lambda: "internet" in describe_update_error(urllib.error.URLError(OSError(11001, "getaddrinfo failed"))),
        True,
    )
    t.check(
        "errore: limite di GitHub",
        lambda: "più tardi" in describe_update_error(urllib.error.HTTPError(LATEST_COMMIT_URL, 403, "rate limit exceeded", None, None)),
        True,
    )
    t.check("errore: GitHub non risponde", lambda: "non risponde" in describe_update_error(TimeoutError("timed out")), True)
    t.check(
        "comando per ripartire",
        lambda: restart_command(True),
        [sys.executable, str(HERE / "avvia.py"), "--senza-aggiornamento", "--solo-controlli"],
    )
    t.check("comando per ripartire (normale)", lambda: restart_command(False), [sys.executable, str(HERE / "avvia.py"), "--senza-aggiornamento"])

    print("\n🧪 Self-test passo di aggiornamento (GitHub finto):")
    new_sha = "1234567aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
    commit_reply = json.dumps({"sha": new_sha, "commit": {"message": "Aggiunto il saluto"}}).encode()
    update_zip = make_zip({
        "uEgenio-1234567/Progetto1.0/avvia.py": b"avvia nuovo",
        "uEgenio-1234567/Progetto1.0/uEgenio/main.cpp": b"main nuovo",
    })

    class FakeGitHub:
        """fetch(url, timeout) finto: risponde dalla tabella o solleva l'errore dato."""

        def __init__(self, replies: Mapping[str, Any]) -> None:
            self.replies = replies
            self.urls: List[str] = []

        def __call__(self, url: str, timeout: float) -> bytes:
            self.urls.append(url)
            reply = self.replies[url]
            if isinstance(reply, Exception):
                raise reply
            return reply

    class FakeAsk:
        def __init__(self, answer: bool) -> None:
            self.answer = answer
            self.questions: List[str] = []

        def __call__(self, question: str, default: bool) -> bool:
            self.questions.append(question)
            return self.answer

    zip_url = COMMIT_ZIP_URL.format(sha=new_sha)
    normal_github = {LATEST_COMMIT_URL: commit_reply, zip_url: update_zip}

    launcher_ok = lambda data: None  # gli avvia.py finti dei test non sono Python vero

    def update_scenario(
        github: Mapping[str, Any], answer: bool, prepare: Callable[[Path], None], check_launcher: Callable[[bytes], Optional[str]] = launcher_ok
    ) -> tuple:
        """Esegue step_update in una cartella Progetto1.0 temporanea; ritorna cosa è successo."""
        with tempfile.TemporaryDirectory() as tmp:
            here = Path(tmp) / "Progetto1.0"
            (here / "uEgenio").mkdir(parents=True)
            (here / "avvia.py").write_bytes(b"avvia vecchio")
            (here / "uEgenio" / "main.cpp").write_bytes(b"main vecchio")
            prepare(here)
            fetch, ask = FakeGitHub(github), FakeAsk(answer)
            result = step_update(here, fetch, ask, check_launcher)
            state = load_update_state(here / ".aggiornamento.json")
            return (
                result,
                (here / "avvia.py").read_bytes(),
                state.get("commit"),
                len(ask.questions),
                len(fetch.urls),
                sorted(str(p.relative_to(here)).replace("\\", "/") for p in (here / "backup").rglob("*") if p.is_file()),
            )

    nothing = lambda here: None
    old_state = lambda here: save_update_state(
        here / ".aggiornamento.json", "0000000old", {"avvia.py": file_digest(b"avvia vecchio"), "uEgenio/main.cpp": file_digest(b"main vecchio")}
    )
    t.check(
        "niente internet -> si va avanti",
        lambda: update_scenario({LATEST_COMMIT_URL: urllib.error.URLError("offline")}, True, nothing),
        ("continua", b"avvia vecchio", None, 0, 1, []),
    )
    t.check(
        "limite di GitHub (403) -> si va avanti",
        lambda: update_scenario({LATEST_COMMIT_URL: urllib.error.HTTPError(LATEST_COMMIT_URL, 403, "rate limit", None, None)}, True, nothing),
        ("continua", b"avvia vecchio", None, 0, 1, []),
    )
    same_state = lambda here: save_update_state(here / ".aggiornamento.json", new_sha, {})
    t.check(
        "stessa versione -> niente domande, niente ZIP",
        lambda: update_scenario(normal_github, True, same_state),
        ("continua", b"avvia vecchio", new_sha, 0, 1, []),
    )
    t.check(
        "versione nuova, risposta sì -> aggiorna e riparte",
        lambda: update_scenario(normal_github, True, old_state),
        ("riavvia", b"avvia nuovo", new_sha, 1, 2, []),
    )
    t.check(
        "versione nuova, risposta no -> niente cambia",
        lambda: update_scenario(normal_github, False, old_state),
        ("continua", b"avvia vecchio", "0000000old", 1, 2, []),
    )

    def student_edit(here: Path) -> None:
        old_state(here)
        (here / "uEgenio" / "main.cpp").write_bytes(b"main dello studente")

    scenario = update_scenario(normal_github, True, student_edit)
    t.check("modifica dello studente -> aggiorna", lambda: scenario[0], "riavvia")
    t.check(
        "... e la sua versione è nel backup",
        lambda: [path.split("/", 2)[2] for path in scenario[5]],  # backup/<data-ora>/<file>
        ["uEgenio/main.cpp"],
    )

    def first_run_output() -> str:
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            update_scenario(normal_github, True, nothing)
        return output.getvalue()

    t.check(
        "primo aggiornamento: non dice che li hai modificati tu",
        lambda: ("li hai modificati tu" in first_run_output(), "non so se sono modifiche tue" in first_run_output()),
        (False, True),
    )

    def same_files(here: Path) -> None:
        (here / "avvia.py").write_bytes(b"avvia nuovo")
        (here / "uEgenio" / "main.cpp").write_bytes(b"main nuovo")

    first_run_same = update_scenario(normal_github, True, same_files)
    t.check(
        "primo avvio, file già uguali -> salva la versione senza domande",
        lambda: (first_run_same[0], first_run_same[2], first_run_same[3]),
        ("continua", new_sha, 0),
    )

    with tempfile.TemporaryDirectory() as tmp:
        here = Path(tmp) / "Progetto1.0"
        (here / "uEgenio").mkdir(parents=True)
        (here / "uEgenio" / "main.cpp").write_bytes(b"main vecchio")
        old_state(here)
        (here / "avvia.py").mkdir()  # una cartella al posto del file: la scrittura fallisce
        result = step_update(here, FakeGitHub(normal_github), FakeAsk(True), launcher_ok)
        t.check("scrittura fallita -> si va avanti", lambda: result, "continua")
        t.check("... versione non salvata", lambda: load_update_state(here / ".aggiornamento.json").get("commit"), "0000000old")
        t.check("... nessun file .nuovo lasciato", lambda: sorted(p.name for p in here.glob("*.nuovo")), [])

    def unwritable_state(here: Path) -> None:
        same_files(here)
        (here / ".aggiornamento.json").mkdir()  # una cartella al posto del file: non si può salvare

    t.check(
        "stato non salvabile, file uguali -> si va avanti senza errori",
        lambda: update_scenario(normal_github, True, unwritable_state)[0],
        "continua",
    )

    def unwritable_state_after_update(here: Path) -> None:
        (here / ".aggiornamento.json").mkdir()

    t.check(
        "stato non salvabile dopo l'aggiornamento -> riparte lo stesso",
        lambda: update_scenario(normal_github, True, unwritable_state_after_update)[0:2],
        ("riavvia", b"avvia nuovo"),
    )

    tested: List[bytes] = []

    def broken_launcher(data: bytes) -> Optional[str]:
        tested.append(data)
        return "SyntaxError: invalid syntax"

    t.check(
        "avvia.py nuovo rotto -> niente domande, resta il vecchio, si riprova al prossimo avvio",
        lambda: update_scenario(normal_github, True, old_state, broken_launcher),
        ("continua", b"avvia vecchio", "0000000old", 0, 2, []),
    )
    t.check("... la prova riceve l'avvia.py scaricato", lambda: tested[-1:], [b"avvia nuovo"])

    def only_main_changes(here: Path) -> None:
        old_state(here)
        (here / "avvia.py").write_bytes(b"avvia nuovo")

    t.check(
        "avvia.py non cambia -> nessuna prova",
        lambda: (update_scenario(normal_github, True, only_main_changes, broken_launcher)[0], len(tested)),
        ("riavvia", 1),
    )
    t.check("prova vera: avvia.py con errore di sintassi", lambda: "SyntaxError" in (launcher_self_test(b"def rotto(:\n") or ""), True)
    t.check("prova vera: avvia.py che esce con errore", lambda: launcher_self_test(b"raise SystemExit(3)\n") is not None, True)
    # Non si prova questo stesso avvia.py: il suo self-test rilancerebbe sé stesso all'infinito.
    t.check("prova vera: avvia.py che supera la prova", lambda: launcher_self_test(b"import sys\nsys.exit(0)\n"), None)

    bad_zip_github = {LATEST_COMMIT_URL: commit_reply, zip_url: b"non sono uno zip"}
    t.check("ZIP rovinato -> si va avanti", lambda: update_scenario(bad_zip_github, True, old_state)[0:2], ("continua", b"avvia vecchio"))

    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / ".git").mkdir()
        here = Path(tmp) / "Progetto1.0"
        here.mkdir()
        git_fetch = FakeGitHub(normal_github)
        t.check("clone git -> nessuna richiesta a GitHub", lambda: (step_update(here, git_fetch, FakeAsk(True), launcher_ok), git_fetch.urls), ("continua", []))

    print("\n🧪 Self-test domande e avvio:")

    class FakeInput:
        """Risponde con le risposte date, in ordine, e conta le domande."""

        def __init__(self, *answers: str) -> None:
            self.answers = list(answers)
            self.prompts: List[str] = []

        def __call__(self, prompt: str = "") -> str:
            self.prompts.append(prompt)
            return self.answers.pop(0)

    t.check("sì/no: INVIO -> default sì", lambda: ask_yes_no("?", True, FakeInput("")), True)
    t.check("sì/no: INVIO -> default no", lambda: ask_yes_no("?", False, FakeInput("")), False)
    for answer in ("s", "si", "sì", "S", "y", "yes"):
        t.check(f"sì/no: {answer!r}", lambda a=answer: ask_yes_no("?", False, FakeInput(a)), True)
    for answer in ("n", "no", "NO"):
        t.check(f"sì/no: {answer!r}", lambda a=answer: ask_yes_no("?", True, FakeInput(a)), False)
    unclear = FakeInput("forse", "n")
    t.check("sì/no: risposta non chiara, poi 'n'", lambda: ask_yes_no("?", True, unclear), False)
    t.check("... chiede di nuovo", lambda: len(unclear.prompts), 2)

    one_port = FakeInput()
    t.check("una porta -> usata subito", lambda: choose_port([com5], one_port), "COM5")
    t.check("... senza domande", lambda: one_port.prompts, [])
    t.check("due porte, scelta 2", lambda: choose_port([com5, com7], FakeInput("2")), "COM7")
    t.check("due porte, '9' poi '1'", lambda: choose_port([com5, com7], FakeInput("9", "1")), "COM5")
    t.check("nessuna porta", lambda: choose_port([], FakeInput()), None)

    def busy_port(device: str) -> Any:
        raise PermissionError(13, "Accesso negato.")

    t.check("porta occupata -> nessuna seriale", lambda: open_serial("COM5", busy_port)[0], None)
    t.check("... messaggio sul monitor seriale", lambda: "monitor seriale" in (open_serial("COM5", busy_port)[1] or ""), True)
    t.check("porta libera", lambda: open_serial("COM5", lambda device: f"seriale {device}"), ("seriale COM5", None))

    script = Path("C:/Users/Mario Rossi/uEgenio/AiMoodsGenAI.py")
    t.check("comando con porta", lambda: controller_command(script, "COM5"), [sys.executable, str(script), "--serial-port", "COM5"])
    t.check("comando senza robot", lambda: controller_command(script, None), [sys.executable, str(script), "--no-serial"])

    print("\n✅ Self-test completato." if t.ok else "\n❌ Self-test fallito.")
    return 0 if t.ok else 1


# ============================================================
# DOMANDE ALL'UTENTE
# ============================================================

YES_ANSWERS = {"s", "si", "sì", "y", "yes"}
NO_ANSWERS = {"n", "no"}


def ask_yes_no(question: str, default: bool, input_fn: Callable[[str], str] = input) -> bool:
    suffix = " [S/n] " if default else " [s/N] "
    while True:
        try:
            answer = input_fn(question + suffix).strip().lower()
        except EOFError:
            return default
        if not answer:
            return default
        if answer in YES_ANSWERS:
            return True
        if answer in NO_ANSWERS:
            return False
        print("   Rispondi s (sì) oppure n (no).")


def choose_port(ports: Sequence[Any], input_fn: Callable[[str], str] = input) -> Optional[str]:
    """Una sola scheda: la usa. Più schede: le elenca e chiede quale. Nessuna: None."""
    if not ports:
        return None
    if len(ports) == 1:
        return ports[0].device

    print("🔌 Ho trovato più schede:")
    for index, port in enumerate(ports, start=1):
        print(f"   {index}) {port.device} - {port.description}")
    while True:
        try:
            answer = input_fn(f"Quale uso? [1-{len(ports)}] ").strip()
        except EOFError:
            return ports[0].device
        if answer.isdigit() and 1 <= int(answer) <= len(ports):
            return ports[int(answer) - 1].device
        print(f"   Scrivi un numero da 1 a {len(ports)}.")


def open_serial(device: str, opener: Callable[[str], Any]) -> tuple[Optional[Any], Optional[str]]:
    try:
        return opener(device), None
    except Exception as exc:
        return None, (
            f"❌ Non riesco ad aprire la porta {device}: {exc}\n"
            "   Di solito è già usata da un altro programma: chiudi il monitor seriale\n"
            "   di Mbed Studio (o PuTTY, Arduino IDE...) e riprova."
        )


def controller_command(script: Path, port: Optional[str]) -> List[str]:
    if port is None:
        return [sys.executable, str(script), "--no-serial"]
    return [sys.executable, str(script), "--serial-port", port]


# ============================================================
# PASSAGGI DELL'AVVIO
# ============================================================

BAUDRATE = 115200


def child_env() -> dict:
    """Ambiente per i programmi figli: UTF-8, così le emoji non bloccano l'output su Windows."""
    env = os.environ.copy()
    env.setdefault("PYTHONIOENCODING", "utf-8")
    return env


def step_packages() -> bool:
    names = parse_requirements(REQUIREMENTS_FILE.read_text(encoding="utf-8").splitlines())
    missing = missing_packages(names, package_installed)
    if not missing:
        print("✅ Pacchetti Python già installati")
        return True

    print(f"📦 Installo i pacchetti mancanti: {', '.join(missing)}")
    print("   La prima volta può richiedere diversi minuti (torch, usato da Whisper, è grande).")
    error = install_packages(missing, lambda cmd: subprocess.call(cmd))
    if error:
        print(error)
        return False

    add_user_site_to_path(site.getusersitepackages(), bool(site.ENABLE_USER_SITE), sys.path, site.addsitedir)
    importlib.invalidate_caches()
    print("✅ Pacchetti installati")
    return True


def save_gemini_key(key: str) -> None:
    os.environ["GEMINI_API_KEY"] = key
    if os.name == "nt":
        code = subprocess.call(["setx", "GEMINI_API_KEY", key], stdout=subprocess.DEVNULL)
        if code == 0:
            print("✅ Chiave salvata: non te la chiederò più")
        else:
            print("⚠️ Non sono riuscito a salvarla: la uso solo per questa volta")
    else:
        print("ℹ️ La uso per questa volta. Per salvarla aggiungi al profilo della shell:")
        print('   export GEMINI_API_KEY="LA_TUA_API_KEY"')


def ask_gemini_key() -> str:
    print("🔑 Manca la chiave Gemini. Serve per capire le frasi che le regole locali non conoscono.")
    print("   Si crea gratis su https://aistudio.google.com/apikey")
    try:
        return getpass.getpass("   Incolla la chiave (non viene mostrata) oppure premi INVIO per saltare: ")
    except EOFError:
        return ""


def step_gemini_key() -> None:
    key = ensure_gemini_key(os.environ, ask_gemini_key, save_gemini_key)
    if key:
        print("✅ Chiave Gemini pronta")
    else:
        print("ℹ️ Nessuna chiave Gemini: userò solo le regole locali")


def step_microphone() -> bool:
    try:
        import sounddevice

        device = sounddevice.query_devices(kind="input")
        print(f"✅ Microfono: {device['name']}")
        return True
    except Exception as exc:
        print(f"⚠️ {describe_microphone_error(exc)}")
        return ask_yes_no("   Continuo lo stesso?", False)


FIRMWARE_MESSAGES = {
    "nuovo": "✅ Scheda su {device}: firmware aggiornato",
    "vecchio": (
        "⚠️ La scheda su {device} ha il firmware vecchio (mancano le ultime correzioni).\n"
        "   Compilalo in Mbed Studio: se trovo il file compilato, te lo carico qui."
    ),
    "muto": (
        "⚠️ La scheda su {device} non risponde.\n"
        "   Forse il firmware non è caricato: premi il tasto nero RESET sulla scheda,\n"
        "   oppure compilalo in Mbed Studio e te lo carico qui."
    ),
}


def open_board(serial_module: Any, device: str, attempts: int = 1) -> tuple[Optional[Any], Optional[str]]:
    opener = lambda d: serial_module.Serial(d, BAUDRATE, timeout=0.2)
    ser, error = open_serial(device, opener)
    for _ in range(attempts - 1):
        if ser is not None:
            break
        time.sleep(1)
        ser, error = open_serial(device, opener)
    return ser, error


NO_NUCLEO_DRIVE_MESSAGE = (
    "   Non vedo la chiavetta della Nucleo (di solito si chiama NODE_F401RE):\n"
    "   per caricarlo ricollega il cavo USB e riavvia questo programma."
)


def flash_and_reopen(
    serial_module: Any, list_ports: Callable[[], Sequence[Any]], ser: Any, device: str, bin_path: Path, drive: Path
) -> tuple[Optional[Any], str, bool]:
    """
    Copia il .bin sulla chiavetta della Nucleo (così la scheda si programma da sola),
    aspetta che torni e riapre la seriale. Ritorna (seriale, porta, caricato?).
    """
    ser.close()
    try:
        shutil.copyfile(bin_path, drive / bin_path.name)
    except OSError as exc:
        print(f"❌ Copia non riuscita: {exc}")
        ser, _ = open_board(serial_module, device, attempts=3)
        return ser, device, False

    print("⏳ Caricamento in corso: la scheda si riavvia da sola...")
    time.sleep(3)
    new_device = wait_for_port(list_ports)
    if new_device is None:
        print("⚠️ La scheda non è ricomparsa: ricollega il cavo USB e riavvia questo programma.")
        return None, device, False

    time.sleep(2)  # avvio del firmware
    ser, error = open_board(serial_module, new_device, attempts=5)
    if ser is None:
        print(error)
        return None, new_device, False
    return ser, new_device, True


def step_update_firmware(
    serial_module: Any,
    list_ports: Callable[[], Sequence[Any]],
    ser: Any,
    device: str,
    status: str,
    board_version: Optional[str],
    packaged: tuple[Path, str],
) -> tuple[Optional[Any], str]:
    """Firmware pronto da GitHub: se la scheda ha un'altra versione chiede se caricarlo."""
    bin_path, version = packaged
    if not firmware_update_needed(board_version, version):
        print(f"✅ Scheda su {device}: firmware aggiornato (versione {version})")
        return ser, device

    print(f"⚠️ Scheda su {device}: {describe_board_firmware(status, board_version)}.")
    print(f"   Il firmware giusto per questo programma è la versione {version}.")
    drives = nucleo_drives(windows_drive_roots())
    if not drives:
        print(NO_NUCLEO_DRIVE_MESSAGE)
        return ser, device

    # Firmware compilato a mano (dev): un INVIO distratto non deve sostituirlo.
    if not ask_yes_no(f"💾 Carico il firmware nuovo sulla scheda ({drives[0]})?", board_version != "dev"):
        print("ℹ️ Lascio il firmware che c'è: alcuni comandi potrebbero non funzionare come previsto.")
        return ser, device

    ser, device, flashed = flash_and_reopen(serial_module, list_ports, ser, device, bin_path, drives[0])
    if ser is None or not flashed:
        return ser, device

    status, new_version = probe_board(ser)
    if new_version == version:
        print(f"✅ Firmware versione {version} caricato: la scheda su {device} è aggiornata")
    else:
        print(f"⚠️ Dopo il caricamento la scheda dice: {describe_board_firmware(status, new_version)}.")
        print("   Premi il tasto nero RESET sulla scheda e riavvia questo programma.")
    return ser, device


def step_flash_firmware(serial_module: Any, list_ports: Callable[[], Sequence[Any]], ser: Any, device: str, status: str) -> tuple[Optional[Any], str]:
    """Senza firmware pronto: se c'è un .bin compilato da Mbed Studio propone di caricarlo."""
    print(FIRMWARE_MESSAGES[status].format(device=device))
    bin_path = find_firmware_bin(FIRMWARE_DIR)
    if bin_path is None:
        return ser, device

    drives = nucleo_drives(windows_drive_roots())
    if not drives:
        if os.name == "nt":
            print(f"ℹ️ Ho il firmware compilato ({bin_path.name}), ma non vedo la chiavetta della Nucleo")
            print("   (di solito si chiama NODE_F401RE): per caricarlo ricollega il cavo USB.")
        return ser, device

    when = time.strftime("%d/%m/%Y %H:%M", time.localtime(bin_path.stat().st_mtime))
    question = f"💾 Trovato il firmware compilato {bin_path.name} ({when}). Lo carico sulla scheda ({drives[0]})?"
    if not ask_yes_no(question, status != "nuovo"):
        return ser, device

    ser, device, flashed = flash_and_reopen(serial_module, list_ports, ser, device, bin_path, drives[0])
    if ser is None or not flashed:
        return ser, device

    status, _ = probe_board(ser)
    print(FIRMWARE_MESSAGES[status].format(device=device))
    return ser, device


def step_board() -> tuple[bool, Optional[str]]:
    """Trova e controlla la scheda. Ritorna (continua?, porta oppure None = senza robot)."""
    import serial
    import serial.tools.list_ports as list_ports

    while True:
        device = choose_port(stlink_ports(list_ports.comports()))
        if device is None:
            print("⚠️ Non trovo la scheda STM32 (Nucleo): controlla il cavo USB.")
        else:
            ser, error = open_board(serial, device)
            if ser is not None:
                break
            print(error)

        if ask_yes_no("   Riprovo?", True):
            continue
        if ask_yes_no("   Continuo senza robot (il programma capisce le frasi ma non muove nulla)?", True):
            return True, None
        return False, None

    status, version = probe_board(ser)
    packaged = packaged_firmware(PACKAGED_FIRMWARE_DIR)
    if packaged is not None:
        ser, device = step_update_firmware(serial, list_ports.comports, ser, device, status, version, packaged)
    else:
        ser, device = step_flash_firmware(serial, list_ports.comports, ser, device, status)
    if ser is not None:
        ser.close()
    return True, device


def step_controller_self_test() -> bool:
    result = subprocess.run(
        [sys.executable, str(CONTROLLER_SCRIPT), "--self-test"],
        cwd=HERE,
        env=child_env(),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if result.returncode == 0:
        print("✅ Self-test del controller superato")
        return True

    print("❌ Il self-test del controller è fallito:")
    print(result.stdout[-3000:])
    print(result.stderr[-3000:])
    return False


def step_whisper_note() -> None:
    model_name = os.getenv("WHISPER_MODEL_NAME", "small")
    cache_root = Path(os.getenv("XDG_CACHE_HOME") or Path.home() / ".cache")
    if not whisper_model_cached(model_name, cache_root):
        size = " (circa 460 MB)" if model_name == "small" else ""
        print(f"ℹ️ Al primo avvio Whisper scarica il modello '{model_name}'{size}:")
        print("   serve internet e qualche minuto.")


def parse_args(argv: Optional[Sequence[str]]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Avvio automatico di uEgenio.")
    parser.add_argument("--self-test", action="store_true", help="Test della logica del programma di avvio.")
    parser.add_argument(
        "--solo-controlli",
        action="store_true",
        help="Fa tutti i controlli e le installazioni, ma non avvia il controller vocale.",
    )
    parser.add_argument(
        "--senza-aggiornamento",
        action="store_true",
        help="Non controlla se su GitHub c'è una versione nuova.",
    )
    return parser.parse_args(argv)


def run_launcher(solo_controlli: bool, senza_aggiornamento: bool = False) -> int:
    print("=== Avvio uEgenio ===\n")

    problem = python_version_problem(sys.version_info[:2])
    if problem:
        print(problem)
        return 1
    print(f"✅ Python {sys.version_info[0]}.{sys.version_info[1]}")

    if not senza_aggiornamento and step_update(HERE, http_get, ask_yes_no) == "riavvia":
        return subprocess.call(restart_command(solo_controlli), cwd=HERE)

    if not step_packages():
        return 1

    step_gemini_key()

    if not step_microphone():
        return 1

    proceed, port = step_board()
    if not proceed:
        return 1

    if not step_controller_self_test():
        return 1

    step_whisper_note()

    if solo_controlli:
        robot = f"scheda su {port}" if port else "senza robot"
        print(f"\n✅ Controlli completati ({robot}). Per avviare il robot lancia avvia.bat senza opzioni.")
        return 0

    print("\n🚀 Avvio il controller vocale...\n")
    return subprocess.call(controller_command(CONTROLLER_SCRIPT, port), cwd=HERE, env=child_env())


def main(argv: Optional[Sequence[str]] = None) -> int:
    # Su una console che non supporta le emoji, meglio un "?" che un errore.
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(errors="replace")

    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    try:
        return run_launcher(args.solo_controlli, args.senza_aggiornamento)
    except KeyboardInterrupt:
        print("\n👋 Uscita.")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
