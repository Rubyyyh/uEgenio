# Firmware caricato in automatico – piano

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** GitHub compila il firmware, `avvia.bat` lo carica sulla scheda quando la versione è diversa, dopo aver chiesto.

**Architecture:** comando `v` nel firmware → riga `FW: <versione>`; workflow GitHub Actions che compila con mbed-cli 1 e fa commit di `Progetto1.0/firmware/`; `avvia.py` confronta le versioni.

**Tech Stack:** mbed-cli 1, GCC Arm 10.3-2021.10, GitHub Actions, Python 3.9+.

**Spec:** `docs/superpowers/specs/2026-12-12-firmware-automatico-design.md`

## Global Constraints
- Riga di versione esatta: `FW: <versione>`; senza `fw_version.h` la versione è `dev`.
- File pronti: `Progetto1.0/firmware/uEgenio.bin`, `Progetto1.0/firmware/versione.txt` (una riga).
- Il workflow non deve riattivarsi da solo (il commit del bot tocca solo `Progetto1.0/firmware/`, messaggio con `[skip ci]`).
- Il firmware deve compilare in C++14 (GCC_ARM di mbed-os 6 usa gnu++14).

## Review Focus
1. Scheda con il firmware vecchio, che ignora `v`: va considerata da aggiornare. → test Task 3.
2. Riga `FW:` spezzata o mescolata alle righe `Mode:` stampate ogni 500 ms: si prende l'ultima completa. → test Task 3.
3. `versione.txt` con CRLF o spazi (checkout su Windows): va pulita. → test Task 3.
4. `v` in PATROL/ARM non deve fermare o cambiare la modalità. → test Task 1.
5. Commit del bot in concorrenza con un push dell'utente: `git pull --rebase` prima del push. → verificato nel Task 2.

---

### Task 1: Comando versione nel firmware
**Files:** Modify `Progetto1.0/uEgenio/main.cpp`, `Progetto1.0/uEgenio/.gitignore` (`fw_version.h`).
- [ ] Test nel simulatore (scratch): `v` in IDLE → `FW: dev`; `4` poi `v` → `FW: dev`, nessun "Comando ignorato" e ancora `Mode: PATROL`; banner contiene `FW: dev`; con `fw_version.h` che definisce `"abc1234"` → `FW: abc1234`. Prima devono fallire.
- [ ] Implementare con `__has_include("fw_version.h")` e `#ifndef FW_VERSION`.
- [ ] Simulatore verde anche compilando con `-std=gnu++14`; commit.

### Task 2: Workflow di compilazione
**Files:** Create `.github/workflows/firmware.yml`; modify `.gitattributes` (`*.bin binary`).
- [ ] Trigger: push su `main` e `claude/**` con path `Progetto1.0/uEgenio/**` o il workflow, più `workflow_dispatch`.
- [ ] Passi: checkout (fetch-depth 0), Python 3.9, GCC Arm 10.3-2021.10, mbed-os alla revisione di `mbed-os.lib` (fetch depth 1), `setuptools<70`, mbed-cli e requisiti di mbed-os, `fw_version.h`, `mbed compile -m NUCLEO_F401RE -t GCC_ARM --profile release --build BUILD/ci`, copia in `Progetto1.0/firmware/`, artifact, commit del bot con `[skip ci]` e `git pull --rebase` prima del push. In caso di errore, le ultime righe del log come annotazione.
- [ ] Verifica: push sul branch, la run finisce con successo e sul branch compare il commit con `uEgenio.bin` e `versione.txt` uguale ai primi 7 caratteri del commit.

### Task 3: Programma di avvio che confronta le versioni
**Files:** Modify `Progetto1.0/avvia.py`, `README.md`.
- Produces: `parse_firmware_version(output: str) -> Optional[str]`; `probe_board(ser, sleep=time.sleep, wait_s=1.5) -> tuple[str, Optional[str]]` (invia `6`, `6`, `v`; sostituisce `probe_firmware`); `packaged_firmware(folder: Path) -> Optional[tuple[Path, str]]`; `firmware_update_needed(board_version: Optional[str], packaged_version: str) -> bool`.
- [ ] Test: `parse_firmware_version("FW: abc1234\r\n")` → `"abc1234"`; con righe `Mode:` intorno e due righe `FW:` → l'ultima; `"Mode: IDLE"` → None; `"FW: ab"` senza fine riga alla fine del buffer → None. `probe_board` su scheda nuova con versione → `("nuovo", "abc1234")`, vecchia → `("vecchio", None)`, comandi inviati `[b"6", b"6", b"v"]`. `packaged_firmware`: cartella vuota → None; `.bin` + `versione.txt` con `"abc1234\r\n"` → `(bin, "abc1234")`; `versione.txt` vuoto → None. `firmware_update_needed(None, "abc")` → True; `("dev", "abc")` → True; `("abc", "abc")` → False.
- [ ] Implementare e collegare in `step_flash_firmware`: firmware pronto preferito al `.bin` locale; stessa versione → nessuna domanda; dopo la copia controllo della versione.
- [ ] `--self-test` verde, prova del flusso con scheda finta, README aggiornato; commit.
