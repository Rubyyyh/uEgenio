# Aggiornamento automatico da GitHub (ZIP) – piano

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** a ogni avvio `avvia.py` scarica da GitHub le novità di `main` dentro `Progetto1.0/`, chiedendo prima e salvando le modifiche locali.

**Architecture:** funzioni pure in `avvia.py` (parsing, lettura ZIP, confronto, applicazione) testate da `--self-test`; un passo `step_update` con rete e domande iniettate; `avvia.bat` reso sicuro contro la propria sostituzione.

**Tech Stack:** Python 3.9+ libreria standard, cmd.exe.

**Spec:** `docs/superpowers/specs/2026-12-12-aggiornamento-zip-design.md`

## Global Constraints
- Solo libreria standard; timeout 5 s per la domanda a GitHub; ZIP massimo 50 MB; header `User-Agent: uEgenio-avvio`.
- Repository `Rubyyyh/uEgenio`, ramo `main`; ZIP del commit esatto: `https://codeload.github.com/Rubyyyh/uEgenio/zip/<sha>`.
- Si scrive solo dentro la cartella di `avvia.py` (`HERE`); stato in `HERE/.aggiornamento.json`; backup in `HERE/backup/<AAAA-MM-GG_HHMMSS>/`.
- `avvia.bat` resta ASCII con CRLF.

## Review Focus
1. Niente rete, GitHub 403 (limite), errore SSL → messaggio "vado avanti", nessun crash. → test Task 2.
2. Voci dello ZIP con `..` o percorsi assoluti → ignorate. → test Task 1.
3. `Progetto1.0` spostata fuori dal progetto (es. Desktop) → niente scritto fuori da `HERE`. → test Task 1.
4. `avvia.bat` sostituito mentre gira → cmd non lo rilegge dopo Python (riga di avvio unica). → test Task 2.
5. Aggiornamento interrotto a metà → `.aggiornamento.json` non aggiornato, backup già fatti restano. → test Task 2.

---

### Task 1: Funzioni pure dell'aggiornamento
**Files:** Modify `Progetto1.0/avvia.py`.
- Produces: `parse_latest_commit(text: str) -> Optional[tuple[str, str]]` (sha, prima riga del messaggio); `zip_project_files(data: bytes) -> dict[str, bytes]` (solo `<cartella>/Progetto1.0/...`, percorsi relativi con `/`, niente cartelle, niente `..`/assoluti); `file_digest(data: bytes) -> str`; `load_update_state(path) -> dict` / `save_update_state(path, commit, files)`; `plan_update(local_dir, new_files, state_files: Optional[dict]) -> tuple[list[str], list[str]]` (da scrivere, da salvare in backup); `apply_update(local_dir, new_files, to_write, to_backup, backup_dir) -> None`; `is_git_checkout(here: Path) -> bool`.
- [ ] Test nel self-test: JSON dell'API → (sha, titolo); JSON rotto → None. ZIP in memoria con `uEgenio-abc/README.md`, `uEgenio-abc/Progetto1.0/avvia.py`, `uEgenio-abc/Progetto1.0/uEgenio/main.cpp`, `uEgenio-abc/Progetto1.0/../evil.txt`, `/abs.txt`, una cartella → solo `avvia.py` e `uEgenio/main.cpp`. `plan_update`: file uguale → niente; file diverso non toccato dallo studente → solo da scrivere; file diverso modificato dallo studente → anche backup; senza stato → backup di ogni file esistente che cambia; file nuovo → solo da scrivere. `apply_update` in una cartella temporanea dentro un'altra: scrive, crea sottocartelle, copia il backup, niente fuori dalla cartella. Prima devono fallire.
- [ ] Implementare; `--self-test` verde; commit.

### Task 2: Passo di aggiornamento, avvio e avvia.bat
**Files:** Modify `Progetto1.0/avvia.py`, `Progetto1.0/avvia.bat`, `.gitignore`, `README.md`.
- Consumes: Task 1.
- Produces: `step_update(here: Path, fetch: Callable[[str, int], bytes], ask: Callable[[str, bool], bool]) -> str` che ritorna `"riavvia"`, `"continua"`; opzione `--senza-aggiornamento`; in `run_launcher` il passo viene prima dei pacchetti e con `"riavvia"` rilancia `avvia.py` e ne restituisce il codice.
- [ ] Test con GitHub finto: errore di rete / 403 → `"continua"`; stesso commit → `"continua"` senza domande; commit nuovo con file diversi e risposta sì → file scritti, stato salvato, `"riavvia"`; risposta no → niente scritto; primo avvio con file uguali → stato salvato senza domande; errore durante la scrittura → stato non salvato; clone git → nessuna richiesta di rete.
- [ ] `avvia.bat`: riga di avvio `%PY% avvia.py %* & echo. & pause & endlocal & exit /b`. Test (scratch): una sola riga di avvio, che finisce con `& exit /b`; ASCII con CRLF.
- [ ] `.gitignore`: `.aggiornamento.json`, `backup/`. README: sezione "Aggiornamento automatico".
- [ ] Self-test verde, prova del flusso, commit.
