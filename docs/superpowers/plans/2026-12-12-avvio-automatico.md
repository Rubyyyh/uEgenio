# Avvio automatico di uEgenio – piano di implementazione

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** un doppio clic su `Progetto1.0/avvia.bat` prepara l'ambiente, trova la scheda e avvia il controller vocale.

**Architecture:** `avvia.bat` trova Python e lancia `avvia.py`. `avvia.py` contiene funzioni pure (testate con `--self-test`, come `AiMoodsGenAI.py`) e una `main()` che le usa in sequenza; il controller viene avviato come processo figlio con `--serial-port` o `--no-serial`.

**Tech Stack:** Python 3.9+ (solo libreria standard + `pyserial` dopo l'installazione), batch di Windows, `pip`, `setx`, `winget` (solo per installare Python se manca).

**Spec:** `docs/superpowers/specs/2026-12-12-avvio-automatico-design.md`

**Modifica alla spec emersa dall'analisi:** FFmpeg non serve. Whisper lo usa solo per leggere file (`whisper/audio.py: load_audio`), mentre `AiMoodsGenAI.py` passa un array numpy. Il passo 3 della spec viene tolto e FFmpeg sparisce anche da `setup.bat` e dal README.

## Global Constraints

- Python minimo: 3.9. Con un errore di `pip` si suggerisce Python 3.12.
- Messaggi all'utente in italiano, con le stesse emoji di `AiMoodsGenAI.py`.
- Tutti i `subprocess` con lista di argomenti (mai stringhe con `shell=True`).
- `winget` e `setx` solo con `os.name == "nt"`; su altri sistemi il programma non deve andare in errore.
- Porta scheda: ST-Link, VID `0x0483` oppure descrizione/produttore con "stlink", "st-link" o "stmicroelectronics".
- Firmware nuovo riconosciuto da `>> Stop: faccia felice` o `6=Stop  7=Sequenza`; vecchio da `Mode:` o `>> ` senza quei segni; altrimenti nessuna risposta.
- Unità della Nucleo: radice con `MBED.HTM` o `DETAILS.TXT`.
- `.bin` cercato sotto `Progetto1.0/uEgenio/BUILD` e `Progetto1.0/uEgenio/cmake_build`, il più recente, escluso `mbed-os`.
- Modello Whisper in cache: `~/.cache/whisper/<nome>.pt` (o `$XDG_CACHE_HOME/whisper`).

## Review Focus

1. Porta occupata da un altro programma (monitor seriale di Mbed Studio aperto): messaggio "chiudi il monitor seriale" e scelta tra riprovare e continuare senza robot. → test in Task 3.
2. Percorsi con spazi o accenti (`C:\Users\Mario Rossi`): la riga di comando del controller è una lista, con il percorso come elemento singolo. → test in Task 3.
3. `pip` fallisce (niente internet, Python troppo nuovo per torch): stop con un messaggio che nomina Python 3.12. → test in Task 1.
4. Dopo la copia del firmware la scheda ricompare con qualche secondo di ritardo: attesa fino a 15 s. → test in Task 2.
5. Alias "python" del Microsoft Store (apre lo Store invece di Python): `avvia.bat` controlla il codice di uscita di `--version`. Non testabile qui: va controllato a mano su Windows.

---

### Task 1: Controlli dell'ambiente

**Files:**
- Create: `Progetto1.0/avvia.py` (funzioni + `run_self_test()` + `--self-test`)

**Interfaces:**
- Produces:
  - `python_version_problem(version: tuple[int, int]) -> Optional[str]`
  - `parse_requirements(lines: Iterable[str]) -> List[str]`
  - `missing_packages(names: Sequence[str], is_installed: Callable[[str], bool]) -> List[str]`
  - `package_installed(name: str) -> bool` (via `importlib.metadata`)
  - `install_packages(names: Sequence[str], run: Callable[[List[str]], int]) -> Optional[str]` (None = ok, altrimenti messaggio)
  - `ensure_gemini_key(env: Mapping[str, str], ask: Callable[[], str], save: Callable[[str], None]) -> Optional[str]`
  - `whisper_model_cached(model_name: str, cache_root: Path) -> bool`
  - `run_self_test() -> int` con lo stesso formato ✅/❌ di `AiMoodsGenAI.py`

- [ ] **Step 1: test che falliscono** in `run_self_test()`:
  - `python_version_problem((3, 8))` contiene `"3.9"`; `(3, 9)` e `(3, 13)` → `None`.
  - `parse_requirements(["sounddevice\n", "numpy>=1.24\n", "# commento\n", "\n", "google-genai ; python_version>'3.8'\n", "openai-whisper==20250625\r\n"])` → `["sounddevice", "numpy", "google-genai", "openai-whisper"]`.
  - `missing_packages(["numpy", "pyserial"], lambda n: n == "numpy")` → `["pyserial"]`.
  - `install_packages(["pyserial"], run=lambda cmd: 1)` → messaggio che contiene `"3.12"`; con `run=lambda cmd: 0` → `None`; il comando ricevuto è `[sys.executable, "-m", "pip", "install", "pyserial"]`.
  - `ensure_gemini_key({"GEMINI_API_KEY": "k"}, ask, save)` → `"k"` senza chiamare `ask`; con env vuoto e `ask` → `""` → `None` e `save` non chiamato; con `ask` → `" abc "` → `"abc"` e `save("abc")`.
  - `whisper_model_cached("small", tmp)` → False, poi True dopo aver creato `tmp/whisper/small.pt`.
- [ ] **Step 2:** `python avvia.py --self-test` → fallisce (funzioni mancanti).
- [ ] **Step 3:** implementare le funzioni.
- [ ] **Step 4:** `python avvia.py --self-test` → exit 0, nessun ❌.
- [ ] **Step 5:** commit.

### Task 2: Scheda e firmware

**Files:**
- Modify: `Progetto1.0/avvia.py`

**Interfaces:**
- Produces:
  - `stlink_ports(ports: Sequence[Any]) -> List[Any]` (oggetti con `.device`, `.vid`, `.description`, `.manufacturer`, come `serial.tools.list_ports.comports()`)
  - `classify_firmware(output: str) -> str` → `"nuovo" | "vecchio" | "muto"`
  - `probe_firmware(ser: Any, sleep: Callable[[float], None] = time.sleep, wait_s: float = 1.5) -> str`: svuota il buffer, invia `b"6"`, attende 0.5 s, invia `b"6"` (il primo porta in IDLE, il secondo produce la risposta del firmware nuovo), legge per `wait_s`, classifica
  - `find_firmware_bin(firmware_dir: Path) -> Optional[Path]`
  - `nucleo_drives(roots: Iterable[Path]) -> List[Path]`
  - `windows_drive_roots() -> List[Path]` (A:–Z: esistenti; `[]` fuori da Windows)
  - `wait_for_port(list_ports: Callable[[], Sequence[Any]], timeout_s: float = 15, sleep: Callable[[float], None] = time.sleep) -> Optional[str]`

- [ ] **Step 1: test che falliscono:**
  - `stlink_ports` con COM5 (vid 0x0483), COM3 (vid 0x8087, "Bluetooth") e COM7 (vid None, "STLink Virtual COM Port") → device `["COM5", "COM7"]`.
  - `classify_firmware`: `">> Stop: faccia felice\r\n"` → nuovo; `"IDLE:   1=Happy  2=Sad  3=Kiss+Heart  4=Patrol  5=Braccio loop  6=Stop  7=Sequenza braccio"` → nuovo; `"Mode: IDLE | comandi: 1 2 3 4 5 7\r\n"` → vecchio; `">> PATROL MODE DISATTIVATA"` → vecchio; `""` e `"\x00\xff"` → muto.
  - `probe_firmware` con tre seriali finte (risponde `>> Stop: faccia felice` al secondo `6`; stampa solo `Mode: IDLE`; muta) → nuovo / vecchio / muto, e ognuna ha ricevuto `[b"6", b"6"]`.
  - `find_firmware_bin`: in una cartella temporanea `BUILD/NUCLEO_F401RE/ARMC6/uEgenio.bin` (vecchio), `cmake_build/NUCLEO_F401RE/develop/GCC_ARM/uEgenio.bin` (più nuovo) e `mbed-os/BUILD/x.bin` (il più nuovo) → il file di `cmake_build`; cartella vuota → `None`.
  - `nucleo_drives([a con MBED.HTM, b vuota, c con DETAILS.TXT])` → `[a, c]`.
  - `wait_for_port` con `list_ports` che ritorna `[]`, `[]`, poi `[COM5 ST-Link]` → `"COM5"`; sempre `[]` con timeout 1 s e sleep finto → `None`.
- [ ] **Step 2:** `--self-test` fallisce.
- [ ] **Step 3:** implementare.
- [ ] **Step 4:** `--self-test` → exit 0.
- [ ] **Step 5:** commit.

### Task 3: Sequenza di avvio, avvia.bat e documentazione

**Files:**
- Modify: `Progetto1.0/avvia.py` (`main(argv: Optional[Sequence[str]] = None) -> int`)
- Create: `Progetto1.0/avvia.bat`
- Modify: `Progetto1.0/setup.bat` (togliere FFmpeg), `README.md` (sezione "Avvio con doppio clic", FFmpeg non serve)

**Interfaces:**
- Consumes: tutte le funzioni dei Task 1–2.
- Produces:
  - `ask_yes_no(question: str, default: bool, input_fn: Callable[[str], str] = input) -> bool`: `""` → default; `s`, `si`, `sì`, `y`, `yes` → True; `n`, `no` → False; altro → richiede di nuovo
  - `choose_port(ports: Sequence[Any], input_fn=input) -> Optional[str]`: 1 porta → la usa senza chiedere; più porte → elenco numerato; 0 → `None`
  - `open_serial(device: str, opener: Callable[[str], Any]) -> tuple[Optional[Any], Optional[str]]` → (seriale, None) oppure (None, messaggio che nomina il monitor seriale di Mbed Studio)
  - `controller_command(script: Path, port: Optional[str]) -> List[str]` → `[sys.executable, str(script), "--serial-port", port]` oppure `[..., "--no-serial"]`
  - Opzioni: `--self-test`, `--solo-controlli` (fa tutti i controlli ma non avvia il controller)

Ordine in `main()`: versione Python → pacchetti mancanti (installa; errore → esci con 1) → chiave Gemini (`getpass`; salva con `setx` su Windows e in `os.environ` del processo) → microfono (`sounddevice.query_devices(kind="input")`; se manca avvisa e chiede se continuare) → scelta porta (0 → chiedi se continuare senza robot) → apertura (porta occupata → riprova o senza robot) → `probe_firmware` (vecchio/muto → avviso) → se c'è un `.bin` e un'unità Nucleo: chiede se copiarlo (default sì se il firmware non è nuovo); dopo la copia chiude la porta, `wait_for_port`, nuovo controllo → chiude la porta → self-test di `AiMoodsGenAI.py` (errore → mostra l'output, esci con 1) → nota sul download del modello Whisper se non è in cache → avvia il controller e ritorna il suo codice di uscita.

`avvia.bat`: `cd /d "%~dp0"`; Python = `py -3`, altrimenti `python` (solo se `--version` esce con 0); se manca, chiede se installare `Python.Python.3.12` con `winget` e poi usa `%LOCALAPPDATA%\Programs\Python\Python312\python.exe`; lancia `avvia.py %*`; `pause` alla fine. Solo ASCII.

- [ ] **Step 1: test che falliscono:** `ask_yes_no` (risposte sopra, più `"forse"` seguito da `"n"` → False); `choose_port` (una porta → nessuna domanda; due porte con input `"2"` → seconda; `"9"` poi `"1"` → prima); `open_serial` con un opener che lancia `PermissionError` → `(None, msg)` con `"monitor seriale"` in `msg`; `controller_command(Path("C:/Users/Mario Rossi/uEgenio/AiMoodsGenAI.py"), "COM5")` → il percorso è un solo elemento e la lista finisce con `["--serial-port", "COM5"]`; con `None` finisce con `["--no-serial"]`.
- [ ] **Step 2:** `--self-test` fallisce.
- [ ] **Step 3:** implementare `main()`, `avvia.bat`, aggiornare `setup.bat` e `README.md`.
- [ ] **Step 4:** `python avvia.py --self-test` → exit 0; `python avvia.py --solo-controlli` su Linux senza scheda arriva in fondo senza eccezioni (rispondendo "s" a "continuo senza robot?"); `python AiMoodsGenAI.py --self-test` ancora exit 0.
- [ ] **Step 5:** commit e push su `claude/nifty-planck-hkro6g`.
