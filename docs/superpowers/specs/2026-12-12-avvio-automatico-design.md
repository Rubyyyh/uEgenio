# Avvio automatico di uEgenio – design breve

## Perché
Avviare il robot con un doppio clic, senza passaggi a mano (setup.bat, setx,
riaprire il terminale, scoprire la porta COM, entrare nella cartella giusta).

## Obiettivi
- `Progetto1.0/avvia.bat` (doppio clic) lancia `Progetto1.0/avvia.py`.
- `avvia.py`, in ordine, fermandosi con un messaggio chiaro se qualcosa non va:
  1. controlla la versione di Python;
  2. installa solo i pacchetti di `requirements.txt` che mancano;
  3. cerca FFmpeg; se manca lo installa con `winget` e lo aggiunge al PATH
     del processo, senza riaprire il terminale;
  4. se manca `GEMINI_API_KEY` la chiede una volta e la salva (`setx`);
     INVIO = salta, solo regole locali;
  5. trova la porta della scheda (ST-Link); se più di una la fa scegliere,
     se nessuna chiede se continuare senza robot;
  6. verifica che la scheda risponda con il firmware nuovo (messaggi stampati);
     avvisa se risponde quello vecchio o nessuno;
  7. esegue il self-test, poi avvia `AiMoodsGenAI.py` sulla porta trovata;
  8. se trova un `.bin` compilato da Mbed Studio, chiede se copiarlo sulla
     chiavetta della Nucleo (`NODE_...`) per programmare la scheda.

## Non obiettivi
- Compilare il firmware o installare il compilatore ARM.
- Supporto a sistemi diversi da Windows oltre al minimo (il controllo funziona,
  winget/setx solo su Windows).

## Approcci
- A. Solo parte PC: più semplice, ma il firmware resta a mano.
- **B. Parte PC + copia del `.bin` già compilato (scelto):** copre il caso
  comune senza strumenti pesanti.
- C. Anche compilazione del firmware: richiede toolchain ARM, pesante e fragile.

## Lasciato a chi costruisce
Messaggi, ordine esatto dei controlli secondari, test della logica pura
(scelta porta, riconoscimento firmware, ricerca FFmpeg/.bin/unità NODE).
