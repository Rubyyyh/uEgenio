# Firmware caricato in automatico – design breve

## Perché
Sulla scheda deve finire sempre il firmware giusto, senza usare Mbed Studio.
Il programma di avvio chiede conferma prima di caricarlo.

## Obiettivi
- GitHub Actions compila il firmware quando cambia `Progetto1.0/uEgenio/**`
  e salva `Progetto1.0/firmware/uEgenio.bin` + `Progetto1.0/firmware/versione.txt`
  (versione = primi 7 caratteri del commit compilato).
- Il firmware risponde a `v` con `FW: <versione>` (in ogni modalità, senza cambiarla)
  e stampa la stessa riga all'accensione. Compilato senza versione: `FW: dev`.
- `avvia.py` chiede la versione alla scheda: uguale al file pronto → "già aggiornato",
  nessuna domanda; diversa o assente → "Carico il firmware nuovo? [S/n]", poi copia
  sulla chiavetta Nucleo e verifica che la scheda risponda con la versione nuova.
- Se non c'è un firmware pronto, resta il comportamento attuale con il `.bin` di Mbed Studio.

## Non obiettivi
- Compilare sul PC dell'utente.

## Approcci
- Compilare sul PC (toolchain ARM + mbed-os, 1–2 GB): scartato, pesante e fragile.
- **Compilazione su GitHub, `.bin` salvato nel repository (scelto):** arriva con `git pull`
  o con lo ZIP, funziona anche senza internet e senza token (repository pubblico).
- Compilazione su GitHub con `.bin` in una release da scaricare: richiede rete al momento
  dell'avvio e più codice nel programma di avvio.

## Scelte lasciate a me dall'utente ("usa quel che vuoi")
mbed-cli 1 (il progetto è in formato Mbed Studio / mbed-cli 1), GCC Arm 10.3,
mbed-os scaricato alla versione indicata in `mbed-os.lib`.

## Rischi
La compilazione si verifica solo su GitHub (da qui mbed-os non è scaricabile).
Mbed OS non è più mantenuto da Arm: se il download sparisse resterebbe l'ultimo `.bin`.
