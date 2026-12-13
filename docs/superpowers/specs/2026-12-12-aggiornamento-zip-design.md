# Aggiornamento automatico da GitHub (ZIP) – design breve

## Perché
Lo studente scarica il progetto come ZIP da GitHub. Ad ogni avvio `avvia.bat` deve
prendere da solo le novità di `main` (codice e firmware compilato), chiedendo prima,
senza far perdere le modifiche fatte a mano. Approvato dall'utente: "sì, fai
l'aggiornamento automatico con lo ZIP".

## Obiettivi
- All'avvio, prima dei pacchetti, `avvia.py` chiede a GitHub l'ultimo commit di `main`
  (`api.github.com`, attesa massima 5 s). Senza rete o con un errore: un messaggio e si va avanti.
- Se la cartella è un clone git (c'è `.git` nella cartella sopra `Progetto1.0`): non tocca
  niente e suggerisce `git pull`.
- La versione scaricata è in `Progetto1.0/.aggiornamento.json` (commit + impronta sha256
  di ogni file). Stesso commit → "✅ uEgenio aggiornato", nessuna domanda.
- Commit diverso o sconosciuto (primo avvio): scarica lo ZIP di quel commit e confronta i
  file di `Progetto1.0/`. Nessuna differenza → salva solo la versione, nessuna domanda.
  Differenze → "⬇️ Su GitHub c'è una versione nuova (abc1234: titolo). La scarico? [S/n]".
- Aggiorna solo i file dentro `Progetto1.0/` (la cartella può essere stata spostata, per
  esempio sul Desktop): mai fuori. I file che esistono solo sul PC restano; i file tolti
  da GitHub restano.
- Backup: i file modificati dallo studente (impronta diversa da quella salvata; senza
  `.aggiornamento.json`, ogni file che sta per cambiare) vengono copiati prima in
  `Progetto1.0/backup/<data-ora>/`, e il programma lo dice.
- Dopo l'aggiornamento `avvia.py` riparte da solo con la versione nuova
  (`--senza-aggiornamento`, così non ricontrolla).
- `avvia.bat` può essere sostituito mentre gira: cmd.exe lo rilegge dalla posizione in cui
  era. La riga che lancia Python contiene anche tutto ciò che segue (cmd la legge intera),
  quindi dopo Python il file non viene più letto. (Le versioni vecchie di `avvia.bat` non
  lanciano mai un `avvia.py` che si aggiorna: arrivano sempre insieme nello stesso ZIP.)

## Non obiettivi
Aggiornare con git; cancellare file; scrivere fuori da `Progetto1.0/`; aggiornare senza chiedere.

## Approcci
- `git pull`: scartato, lo studente usa lo ZIP e spesso non ha git.
- **ZIP del commit, confronto file per file, backup delle modifiche (scelto).**
- Scaricare sempre lo ZIP senza chiedere a GitHub il commit: scartato, scarica a ogni avvio.

## Scelte mie
Solo libreria standard (urllib, zipfile, hashlib, json); repository `Rubyyyh/uEgenio`, ramo `main`;
ZIP massimo 50 MB; aggiornamento interrotto (file bloccato, disco pieno) → messaggio e
`.aggiornamento.json` non aggiornato, così riprova al prossimo avvio.

## Rischi
Limite di GitHub di 60 richieste all'ora per rete senza login (scuola con molti PC): errore →
si va avanti. Reti con proxy o certificati intercettati: errore → si va avanti.
