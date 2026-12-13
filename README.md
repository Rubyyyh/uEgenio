# uEgenio

Progetto robotico **uEgenio** con controllo vocale in italiano, pipeline AI (Whisper locale + Gemini) e firmware STM32/mbed per movimenti, sensori e animazioni.

## Panoramica

Il repository contiene due parti principali:

- **Controller Python (`AiMoodsGenAI.py`)**: ascolta audio dal microfono, trascrive la frase, interpreta i comandi (regole locali, poi Gemini se servono) e li invia via seriale alla scheda STM32.
- **Firmware embedded (`Progetto1.0/uEgenio`)**: esegue i comandi ricevuti (espressioni OLED, modalità patrol, saluto braccio, pick & place), integra sensore HC-SR04 e gestione servo.

## Struttura cartelle

- `README.md` → documentazione del progetto.
- `Manuale.png` → manuale visuale del progetto.
- `Progetto1.0/`
  - `avvia.bat` + `avvia.py` → avvio con doppio clic: prepara tutto e fa partire il robot.
  - `AiMoodsGenAI.py` → controller vocale/AI lato PC.
  - `requirements.txt` → dipendenze Python.
  - `setup.bat` → solo installazione dei pacchetti Python (alternativa manuale).
  - `uEgenio/`
    - `main.cpp` → logica firmware principale STM32.
    - `HCSR04.cpp` + `include/HCSR04.h` → driver ultrasonico HC-SR04.
    - `mbed_app.json` → configurazione mbed (pin del sensore: TRIG `D7`, ECHO `D8`).
    - `mbed-os.lib` → riferimento libreria mbed-os.

## Manuale (immagine)

![Manuale uEgenio](./Manuale.png)

## Flusso operativo

1. Il PC registra audio dal microfono.
2. Whisper trascrive la frase in italiano.
3. Le regole locali riconoscono le frasi più comuni; se non bastano, Gemini (`gemini-2.5-flash-lite`) converte la frase in comandi (`0..7`).
4. I comandi vengono inviati su seriale (`115200`) alla STM32.
5. Il firmware aggiorna modalità e attuatori (testa, braccio, OLED, buzzer, patrol).
6. Il controller legge le righe `Mode: ...` stampate dal firmware per sapere in che stato è davvero il robot.

## Mappa comandi seriali

- `0` = nessuna azione
- `1` = reazione positiva al robot
- `2` = reazione negativa
- `3` = animazione bacio/cuore (anche complimenti alla preside)
- `4` = patrol mode
- `5` = saluto col braccio (2 cicli, poi torna in IDLE da solo)
- `6` = stop/ritorno IDLE (in IDLE ferma anche bacio/cuore e faccia triste)
- `7` = sequenza pick-and-place

In PATROL e durante i movimenti del braccio il firmware accetta solo `6`: il controller lo invia da solo prima di una nuova azione.

## Come vengono interpretate le frasi

- Una sola azione per frase: in "saluta e prendi l'oggetto" viene eseguito solo il saluto.
- Conta l'ultimo stop: "saluta e poi fermati" → solo `6`; "fermati e fai la pattuglia" → `6`, poi `4`.
- Fermare un'azione non la fa ripartire: "interrompi la pattuglia", "stop saluto" → solo `6`.
- Le azioni negate non vengono eseguite: "non fare la pattuglia" → nessun comando.
- Il pick-and-place parte solo con verbo + oggetto ("prendi l'oggetto", "afferra il cubo"), non con parole sciolte come "porta" o "posa".

## Avvio con doppio clic (Windows)

Collega la scheda con il cavo USB e fai doppio clic su `Progetto1.0/avvia.bat`. Il programma:

1. trova Python (se manca propone di installare Python 3.12 con `winget`);
2. controlla su GitHub se c'è una versione nuova e, se rispondi sì, la scarica (vedi sotto);
3. installa i pacchetti Python che mancano (la prima volta ci vogliono alcuni minuti);
4. se manca la chiave Gemini la chiede una volta e la salva (INVIO = solo regole locali);
5. controlla che ci sia un microfono;
6. trova da solo la porta della scheda e le chiede la versione del firmware;
7. se è diversa da quella pronta in `Progetto1.0/firmware/`, chiede "Carico il firmware nuovo? [S/n]", lo copia sulla chiavetta della Nucleo (`NODE_F401RE`) e controlla che la scheda risponda con la versione giusta;
8. esegue il self-test e avvia il controller vocale.

Per fare solo i controlli senza avviare il robot:

```bat
avvia.bat --solo-controlli
```

FFmpeg non serve: Whisper riceve l'audio direttamente dal microfono.

## Aggiornamento automatico

A ogni avvio `avvia.bat` chiede a GitHub l'ultima versione di `main`. Se è diversa da quella che hai, scrive per esempio:

```
⬇️ Su GitHub c'è una versione nuova di uEgenio (abc1234: Aggiunto il saluto).
   Cambiano 3 file.
   La scarico? [S/n]
```

- Scarica lo ZIP di quella versione e cambia **solo i file dentro la cartella `Progetto1.0`** (anche se l'hai spostata, per esempio sul Desktop). I file che hai solo tu restano.
- Un file viene aggiornato solo se è cambiato su GitHub: se hai modificato `main.cpp` e su GitHub è cambiato altro, il tuo `main.cpp` resta com'è.
- Se un file che hai modificato cambia anche su GitHub, prima di sostituirlo ne copia la tua versione in `Progetto1.0/backup/<data-ora>/`.
- Dopo l'aggiornamento riparte da solo con la versione nuova; se c'è un firmware nuovo, chiede se caricarlo sulla scheda.
- Senza internet (o se GitHub non risponde) va avanti con la versione che c'è.
- La versione scaricata è in `Progetto1.0/.aggiornamento.json`. Se la cartella è un clone git, non fa niente: aggiorna con `git pull`.
- Per saltare il controllo: `avvia.bat --senza-aggiornamento`.

## Firmware della scheda (senza Mbed Studio)

Il firmware viene compilato da GitHub (`.github/workflows/firmware.yml`) ogni volta che cambia il codice in `Progetto1.0/uEgenio`. Il risultato finisce nel repository:

- `Progetto1.0/firmware/uEgenio.bin` → il file da caricare sulla scheda;
- `Progetto1.0/firmware/versione.txt` → la versione (i primi 7 caratteri del commit compilato).

La stessa versione è scritta dentro il firmware: inviando `v` sulla seriale la scheda risponde `FW: <versione>` (in qualsiasi modalità, senza cambiarla) e la stampa anche all'accensione. Compilato a mano con Mbed Studio risponde `FW: dev`.

Per avere il firmware nuovo basta aggiornare la cartella del progetto (`git pull` oppure scaricare di nuovo lo ZIP) e fare doppio clic su `avvia.bat`: se la versione sulla scheda è diversa, chiede se caricarla. Se `Progetto1.0/firmware/` non c'è, `avvia.bat` propone come prima il `.bin` compilato da Mbed Studio (`uEgenio/BUILD` o `uEgenio/cmake_build`).

Per caricarlo a mano: copia `uEgenio.bin` sulla chiavetta `NODE_F401RE` che compare collegando la scheda.

## Prove automatiche su GitHub

A ogni modifica GitHub prova il progetto da solo (scheda **Actions** del repository):

- **Firmware**: compila il codice della scheda e lo accende in Renode, un emulatore di STM32F4. Lo salva in `Progetto1.0/firmware/` solo se si avvia, dice la sua versione e risponde ai comandi sulla seriale (`v`, `1`, `4`, `6`, `7`).
- **Prova firmware nell'emulatore**: la stessa prova sul firmware già salvato nel repository.
- **Prova su Windows**: su un PC Windows scarica lo ZIP, lo estrae in una cartella con uno spazio nel nome, apre `avvia.bat` e risponde come uno studente senza scheda né microfono. Poi cambia `avvia.bat` e controlla che si aggiorni da solo da GitHub mentre gira.
- **Prova voce (Whisper)**: una voce sintetica (Piper) dice alcune frasi, per esempio "fai il pick and place", e il controller le trascrive con il vero Whisper (modello `small`) come se arrivassero dal microfono, poi calcola i comandi per il robot.

Queste prove non sostituiscono quella sulla scheda vera: servo, OLED, sensore, microfono e la chiave Gemini si provano in laboratorio con `avvia.bat`.

## Setup manuale (Windows)

```bat
cd Progetto1.0
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Chiave Gemini (poi riapri il terminale):

```bat
setx GEMINI_API_KEY "LA_TUA_API_KEY"
```

Senza chiave il controller funziona lo stesso, ma usa solo le regole locali.

Variabili opzionali: `GEMINI_MODEL_NAME` (default `gemini-2.5-flash-lite`), `GEMINI_MAX_OUTPUT_TOKENS` (default `1024`), `GEMINI_API_VERSION` (default `v1beta`: con `v1` Gemini rifiuta la risposta in JSON), `WHISPER_MODEL_NAME` (default `small`).

## Avvio manuale del controller Python

1. Verificare la porta seriale della STM32 (default `COM5`; `avvia.bat` la trova da solo).
2. Avviare lo script dalla cartella `Progetto1.0`:

```bat
python AiMoodsGenAI.py --serial-port COM5
```

Prove senza microfono e senza robot:

```bat
python AiMoodsGenAI.py --self-test
python AiMoodsGenAI.py --text "mandami un bacio" --no-serial
```
