"""
Controller vocale GenAI per uEgenio.

Obiettivi principali:
- usare regole locali prima di Gemini, così i comandi chiari sono immediati;
- usare Gemini solo quando serve davvero;
- interpretare correttamente comandi come "mandami un bacio" / "manda un cuore" -> 3;
- evitare fallback pericolosi: se non capisce, non invia comandi casuali al robot.

Prerequisiti principali:
    pip install sounddevice numpy openai-whisper pyserial google-genai

Prima dell'avvio imposta la chiave Gemini:
    setx GEMINI_API_KEY "LA_TUA_API_KEY"

Avvio consigliato dalla cartella Progetto1.0:
    python AiMoodsGenAI.py

Test senza microfono/seriale:
    python AiMoodsGenAI.py --self-test
    python AiMoodsGenAI.py --text "mandami un bacio" --no-serial
"""

from __future__ import annotations

import argparse
import json
import os
import re
import time
import unicodedata
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Any, Iterable, List, Optional, Sequence

# Le dipendenze pesanti audio/seriale vengono importate solo quando servono.
# Così `--self-test` e `--text ... --no-serial` funzionano anche senza microfono,
# porta seriale o Whisper già pronti.
genai: Any = None
types: Any = None
gemini_client_cache: Any = None
gemini_client_checked = False
np: Any = None
serial: Any = None
sd: Any = None
whisper: Any = None


# ============================================================
# CONFIGURAZIONE
# ============================================================

MIC_INDEX = None                  # None = microfono di default
SERIAL_PORT = "COM5"              # Cambia con la porta della tua STM32
BAUDRATE = 115200

FS = 16000                        # Frequenza campionamento audio per Whisper
DURATION = 4.0                    # Secondi di ascolto per ogni comando
MIN_AUDIO_RMS = 0.003             # Sotto questa soglia evita trascrizioni casuali

# True  = prova prima le regole locali veloci, poi Gemini se serve.
# False = salta completamente le regole locali e usa direttamente Gemini.
USE_HEURISTIC = True

WHISPER_MODEL_NAME = os.getenv("WHISPER_MODEL_NAME", "small")
WHISPER_INITIAL_PROMPT = (
    "Comandi per il robot: manda un bacio, controlla la zona, pattuglia, saluta, "
    "fermati, stop, prendi l'oggetto, pick and place."
)
GEMINI_MODEL_NAME = os.getenv("GEMINI_MODEL_NAME", "gemini-2.5-flash-lite")
GEMINI_API_VERSION = os.getenv("GEMINI_API_VERSION", "v1beta")
# Nei modelli con "thinking" (es. gemini-2.5-flash/pro) anche il ragionamento
# consuma questo limite: con un valore troppo basso la risposta arriva vuota.
GEMINI_MAX_OUTPUT_TOKENS = int(os.getenv("GEMINI_MAX_OUTPUT_TOKENS", "1024"))
GEMINI_API_KEY = os.getenv("GEMINI_API_KEY")

COMMAND_DELAY_SECONDS = 1.0       # Pausa tra comandi multipli, es. 6 poi 7

VALID_COMMANDS = {"0", "1", "2", "3", "4", "5", "6", "7"}
REAL_COMMANDS = {"1", "2", "3", "4", "5", "6", "7"}
MOTION_COMMANDS = {"4", "5", "7"}
# Tutti i comandi tranne 6: il firmware li accetta solo in IDLE.
ACTION_COMMANDS = {"1", "2", "3", "4", "5", "7"}
ACTIVE_STATES = {"PATROL", "ARM_WAVE_LOOP", "ARM_PICK_PLACE"}


# ============================================================
# STATO ROBOT STIMATO
# ============================================================

robot_state = "IDLE"


@dataclass(frozen=True)
class CommandMatch:
    command: str
    position: int


# ============================================================
# UTILITY TESTO
# ============================================================

CLAUSE_BREAK = "|"


def normalize_text(text: str) -> str:
    """
    Minuscolo, senza accenti, con punteggiatura semplificata.

    - Gli apostrofi diventano spazi: "l'area" e "l’area" -> "l area".
    - La punteggiatura forte (, . ; : ! ?) diventa il separatore "|", così
      "non so, fai la pattuglia" non viene letto come una negazione della pattuglia.
    - "è" da sola diventa "essere", per non confonderla con la congiunzione "e".
    """
    text = text.lower().strip()
    text = re.sub(r"(?<![^\W\d_])[èé](?![^\W\d_])", " essere ", text)
    text = unicodedata.normalize("NFD", text)
    text = "".join(ch for ch in text if unicodedata.category(ch) != "Mn")
    text = re.sub(r"[,.;:!?]+", f" {CLAUSE_BREAK} ", text)
    text = re.sub(r"[^a-z0-9|\s]+", " ", text)

    words: List[str] = []
    for word in text.split():
        if word == CLAUSE_BREAK and (not words or words[-1] == CLAUSE_BREAK):
            continue
        words.append(word)
    while words and words[-1] == CLAUSE_BREAK:
        words.pop()
    return " ".join(words)


def find_all_spans(text: str, phrases: Iterable[str]) -> List[tuple[int, int]]:
    """Trova tutte le occorrenze delle frasi, come intervalli [inizio, fine)."""
    spans: List[tuple[int, int]] = []
    for phrase in phrases:
        normalized_phrase = normalize_text(phrase)
        if not normalized_phrase:
            continue

        pattern = rf"(?<![a-z0-9]){re.escape(normalized_phrase)}(?![a-z0-9])"
        for match in re.finditer(pattern, text):
            spans.append((match.start(), match.end()))

    return spans


def is_inside_spans(position: int, spans: Sequence[tuple[int, int]]) -> bool:
    return any(start <= position < end for start, end in spans)


def find_pattern_spans(text: str, patterns: Iterable[re.Pattern[str]]) -> List[tuple[int, int]]:
    spans: List[tuple[int, int]] = []
    for pattern in patterns:
        for match in pattern.finditer(text):
            spans.append((match.start(), match.end()))
    return spans


def contains_any(text: str, phrases: Iterable[str]) -> bool:
    return bool(find_all_spans(text, phrases))


def dedupe_consecutive(commands: Sequence[str]) -> List[str]:
    cleaned: List[str] = []
    for cmd in commands:
        if cmd in VALID_COMMANDS and (not cleaned or cleaned[-1] != cmd):
            cleaned.append(cmd)
    return cleaned


def unique_in_order(commands: Iterable[str]) -> List[str]:
    seen: List[str] = []
    for cmd in commands:
        if cmd not in seen:
            seen.append(cmd)
    return seen


# Parole che chiudono una proposizione: la negazione non le attraversa.
CLAUSE_BREAK_WORDS = {
    CLAUSE_BREAK, "e", "poi", "ma", "pero", "invece", "quindi", "allora", "dopo", "oppure",
}

# Quante parole prima di un'azione può stare "non" per negarla ("non mandarmi un bacio").
NEGATION_WINDOW = 4


def preceding_words(text: str, position: int, limit: int) -> List[str]:
    """Parole prima di `position` nella stessa proposizione, dalla più vicina."""
    result: List[str] = []
    for word in reversed(text[:position].split()):
        if word in CLAUSE_BREAK_WORDS or len(result) >= limit:
            break
        result.append(word)
    return result


def is_negated(text: str, position: int) -> bool:
    return "non" in preceding_words(text, position, NEGATION_WINDOW)


def contains_unnegated(text: str, phrases: Iterable[str]) -> bool:
    return any(not is_negated(text, start) for start, _ in find_all_spans(text, phrases))


# ============================================================
# REGOLE LOCALI VELOCI
# ============================================================

STOP_PHRASES = [
    "fermati", "ferma", "stop", "basta", "smetti", "smettila", "interrompi", "annulla",
    "blocca", "arresta", "torna al centro", "torna in idle", "torna fermo",
    "esci dalla patrol", "esci dalla pattuglia", "ferma la patrol", "ferma la pattuglia",
    "smetti di pattugliare", "basta pattugliare", "ferma il giro", "ferma il controllo",
    "non muovere", "basta muovere", "smetti di muovere", "ferma il braccio",
    "non salutare", "smetti di salutare", "basta salutare", "ferma il saluto",
]

# Verbi di stop che possono reggere il nome dell'azione da fermare:
# "interrompi la pattuglia", "stop saluto", "basta con la pattuglia".
STOP_VERBS = {
    "fermati", "ferma", "fermare", "stop", "basta", "smetti", "smettila", "interrompi",
    "annulla", "blocca", "arresta", "termina", "finisci", "esci", "sospendi",
}

# Parole che possono stare tra il verbo di stop e l'azione fermata.
STOP_TARGET_FILLERS = {
    "di", "fare", "con", "col", "la", "il", "lo", "l", "le", "i", "gli",
    "a", "al", "alla", "allo", "ai", "alle", "da", "dal", "dalla", "dallo", "dai", "dalle",
    "del", "della", "dello", "dei", "delle", "un", "una", "uno",
    "tuo", "tua", "tuoi", "tue", "questo", "questa", "quest", "quel", "quella", "quell", "quello",
    "subito", "ora", "adesso", "pure", "piu", "mai",
}
STOP_TARGET_WINDOW = 5

# Un'azione che inizia con un imperativo è una nuova richiesta anche dopo uno stop:
# "stop, saluta" -> 6,5 mentre "stop saluto" -> 6.
IMPERATIVE_WORDS = {
    "saluta", "salutami", "fai", "fammi", "dammi", "manda", "mandami", "baciami",
    "muovi", "controlla", "inizia", "sorveglia", "perlustra",
    "prendi", "afferra", "raccogli", "sposta", "preleva", "posa", "porta", "solleva", "metti",
    "prendilo", "prendila", "afferralo", "afferrala", "raccoglilo", "raccoglila",
    "spostalo", "spostala", "posalo", "posala", "mettilo", "mettila",
}

KISS_PHRASES = [
    "bacio", "baci", "bacino", "baciami", "kiss", "cuore", "cuoricino",
    "manda un bacio", "mandami un bacio", "fai un bacio", "fammi un bacio",
    "dammi un bacio", "dammi un bacino", "manda un bacino", "mandami un bacino",
    "manda un cuore", "mandami un cuore", "fai un cuore", "fammi un cuore",
    "animazione bacio", "animazione kiss",
]

PATROL_PHRASES = [
    "patrol", "pattuglia", "pattugliare", "fai la pattuglia", "inizia la pattuglia",
    "controlla la zona", "controlla l area", "controlla area", "giro di controllo",
    # Whisper a volte unisce "controlla la" in una parola: "Controllala zona."
    "controllala zona", "controllala area",
    "fai un giro", "sorveglia", "ronda", "perlustra", "controlla intorno",
]

WAVE_PHRASES = [
    "saluta", "salutami", "saluto", "fai ciao", "fai un ciao", "ciao con la mano",
    "muovi la mano", "saluta con il braccio", "fai un saluto", "wave",
]

# Solo frasi esplicite: parole comuni come "porta", "posa" o "oggetto" da sole
# ("apri la porta", "mettiti in posa") non devono avviare il braccio.
PICK_PLACE_PHRASES = [
    "pick", "pick and place", "sequenza braccio", "sequenza del braccio",
    "prendilo", "prendila", "afferralo", "afferrala", "raccoglilo", "raccoglila",
    "spostalo", "spostala", "posalo", "posala", "mettilo", "mettila",
]

PICK_PLACE_VERBS = [
    "prendi", "prendere", "afferra", "afferrare", "raccogli", "raccogliere",
    "sposta", "spostare", "preleva", "prelevare", "posa", "posare", "porta", "portare",
    "solleva", "sollevare", "metti", "mettere",
]

PICK_PLACE_OBJECTS = [
    "oggetto", "oggetti", "pezzo", "pezzi", "pallina", "palline", "palla", "palle",
    "cubo", "cubi", "cubetto", "cubetti", "blocco", "blocchi", "blocchetto", "blocchetti",
    "scatola", "scatole", "scatolina", "scatoletta", "penna", "matita", "gomma",
    "tappo", "bicchiere", "bottiglia",
]

# Verbo + (al massimo 2 parole) + oggetto: "prendi l oggetto", "sposta quella pallina".
# Più i modi in cui Whisper scrive "pick and place": "Pic and Place", "pic end place"...
PICK_PLACE_PATTERNS = [
    re.compile(
        r"(?<![a-z0-9])(?:" + "|".join(PICK_PLACE_VERBS) + r")"
        r"(?: [a-z0-9]+){0,2} "
        r"(?:" + "|".join(PICK_PLACE_OBJECTS) + r")(?![a-z0-9])"
    ),
    re.compile(
        r"(?<![a-z0-9])pi(?:ck|c|k|cc)(?: (?:and|end|en|an|ed|e|n))? "
        r"(?:place|plays|play|pleis|pleys|plais|pleace)(?![a-z0-9])"
    ),
]

POSITIVE_ROBOT_PHRASES = [
    "bravo", "sei bravo", "sei bello", "sei bellissimo", "ottimo", "grande robot",
    "mi piaci", "sei fantastico", "sei forte", "sei simpatico", "ben fatto",
]

NEGATIVE_ROBOT_PHRASES = [
    "fai schifo", "sei inutile", "stupido", "cretino", "brutto", "non servi",
    "sei scarso", "sei pessimo", "sei cattivo", "non mi piaci",
]

PRESIDE_PHRASES = ["preside", "dirigente"]

POSITIVE_PRESIDE_PHRASES = [
    "brava", "bravissima", "grande", "gentile", "simpatica", "bella", "fantastica", "forte",
]


def is_stop_target(text: str, start: int, end: int) -> bool:
    """
    True se l'azione è l'oggetto di un verbo di stop: "interrompi la pattuglia",
    "smetti di pattugliare", "stop saluto". Un imperativo ("stop, saluta") è
    invece una nuova richiesta.
    """
    first_word = text[start:end].split()[0]
    if first_word in IMPERATIVE_WORDS:
        return False

    for word in preceding_words(text, start, STOP_TARGET_WINDOW):
        if word in STOP_VERBS:
            return True
        if word not in STOP_TARGET_FILLERS:
            return False
    return False


def heuristic_commands(text: str) -> List[str]:
    """
    Riconosce localmente i comandi più frequenti.

    Regole:
    1. un'azione negata ("non fare la pattuglia") o fermata ("interrompi la pattuglia")
       non è una nuova richiesta;
    2. conta solo ciò che viene dopo l'ultimo stop: "saluta e poi fermati" -> 6;
    3. lo stop viene inviato sempre per primo: "fermati e saluta" -> 6,5;
    4. se non ci sono azioni, valgono i mood positivi/negativi.

    Ritorna ["0"] se la frase nega soltanto un'azione: nessun invio e nessuna
    chiamata a Gemini. Ritorna [] se le regole locali non bastano.
    """
    t = normalize_text(text)
    if not t:
        return []

    # Uno stop negato non è uno stop: "fai la pattuglia non stop" -> 4.
    stop_spans = [span for span in find_all_spans(t, STOP_PHRASES) if not is_negated(t, span[0])]
    stop_positions = [start for start, _ in stop_spans]

    action_groups = [
        ("3", find_all_spans(t, KISS_PHRASES)),
        ("7", find_all_spans(t, PICK_PLACE_PHRASES) + find_pattern_spans(t, PICK_PLACE_PATTERNS)),
        ("5", find_all_spans(t, WAVE_PHRASES)),
        ("4", find_all_spans(t, PATROL_PHRASES)),
    ]

    actions: List[CommandMatch] = []
    negated_action = False
    for command, spans in action_groups:
        for start, end in spans:
            # "ferma il saluto": "saluto" fa parte della frase di stop.
            if is_inside_spans(start, stop_spans) or is_stop_target(t, start, end):
                continue
            if is_negated(t, start):
                negated_action = True
                continue
            actions.append(CommandMatch(command, start))

    if stop_positions:
        last_stop = max(stop_positions)
        actions = [m for m in actions if m.position > last_stop]
        ordered = sorted(actions, key=lambda m: m.position)
        return unique_in_order(["6"] + [m.command for m in ordered])

    if actions:
        ordered = sorted(actions, key=lambda m: m.position)
        return unique_in_order(m.command for m in ordered)

    positive_preside = contains_any(t, PRESIDE_PHRASES) and contains_unnegated(t, POSITIVE_PRESIDE_PHRASES)
    if positive_preside:
        # Nel firmware il comando 3 è kiss+heart; è usato anche come animazione positiva speciale.
        return ["3"]

    if contains_unnegated(t, NEGATIVE_ROBOT_PHRASES):
        return ["2"]

    if contains_unnegated(t, POSITIVE_ROBOT_PHRASES):
        return ["1"]

    if negated_action:
        return ["0"]

    # Anche i mood negati ("non sei bravo") finiscono qui: decide Gemini.
    return []


# ============================================================
# GEMINI
# ============================================================

def ensure_gemini_dependency() -> bool:
    """Importa google-genai solo quando serve chiamare Gemini."""
    global genai, types

    if genai is not None and types is not None:
        return True

    try:
        from google import genai as _genai
        from google.genai import types as _types
    except ImportError:
        print("⚠️ Libreria google-genai non installata. Gemini disattivato.")
        print("   Per abilitarlo: pip install google-genai")
        return False

    genai = _genai
    types = _types
    return True


def create_gemini_client():
    if not GEMINI_API_KEY:
        print("⚠️ GEMINI_API_KEY non trovata. Userò solo le regole locali.")
        print("   Per abilitarla: setx GEMINI_API_KEY \"LA_TUA_API_KEY\"")
        return None

    if not ensure_gemini_dependency():
        return None

    return genai.Client(**gemini_client_kwargs(GEMINI_API_KEY))


def gemini_client_kwargs(api_key: str) -> dict:
    """
    google-genai 3.x usa l'API v1 per default, che rifiuta la risposta in JSON
    ("JSON mode is not enabled for api version v1"): chiediamo v1beta.
    """
    return {"api_key": api_key, "http_options": {"api_version": GEMINI_API_VERSION}}


def get_gemini_client():
    """Inizializza Gemini una sola volta e solo se le euristiche non bastano."""
    global gemini_client_cache, gemini_client_checked

    if gemini_client_checked:
        return gemini_client_cache

    gemini_client_checked = True
    gemini_client_cache = create_gemini_client()
    return gemini_client_cache


def build_prompt(text: str, current_state: str) -> str:
    return f"""
Sei il classificatore comandi di un robot STM32 chiamato uEgenio.

Devi convertire una frase italiana in una sequenza di comandi numerici.

Rispondi SOLO con JSON valido nel formato:
{{"commands":["NUMERO"]}}
oppure:
{{"commands":["6","7"]}}

Non aggiungere spiegazioni, markdown o testo fuori dal JSON.

Comandi validi:
"0" = nessuna azione, frase non rilevante o non chiara
"1" = faccia felice, complimento o frase positiva verso il robot
"2" = faccia triste, insulto o frase negativa verso il robot
"3" = bacio/cuore/kiss: "manda un bacio", "mandami un bacio", "fammi un bacio", "dammi un bacino", "manda un cuore"
"4" = patrol/pattuglia/controllo zona/giro di controllo
"5" = saluto con il braccio/fai ciao/salutami
"6" = stop/fermati/smetti/ferma braccio/ferma patrol/torna idle
"7" = prendi/afferra/raccogli/sposta/posa un oggetto

Stato stimato attuale del robot: {current_state}

Regole:
- Al massimo un'azione per frase, eventualmente preceduta da "6".
- Se la frase contiene uno stop e poi una nuova azione, metti prima "6".
- Se lo stop viene detto dopo l'azione, conta lo stop: rispondi solo "6".
- Un'azione negata ("non fare...", "non prendere...") non va eseguita.
- "bacio", "bacino", "kiss", "cuore" significano comando "3", se non sono negati.
- Se non sei sicuro, usa "0" invece di inventare un comando.
- Usa solo stringhe numeriche tra "0" e "7".

Esempi:
"mandami un bacio" -> {{"commands":["3"]}}
"manda un cuore" -> {{"commands":["3"]}}
"dammi un bacino" -> {{"commands":["3"]}}
"fermati e manda un bacio" -> {{"commands":["6","3"]}}
"ferma il saluto e prendi l'oggetto" -> {{"commands":["6","7"]}}
"smetti di pattugliare e salutami" -> {{"commands":["6","5"]}}
"interrompi la pattuglia" -> {{"commands":["6"]}}
"saluta e poi fermati" -> {{"commands":["6"]}}
"non fare la pattuglia" -> {{"commands":["0"]}}
"non sei bravo" -> {{"commands":["2"]}}
"controlla la zona" -> {{"commands":["4"]}}
"sei brutto" -> {{"commands":["2"]}}
"che ore sono" -> {{"commands":["0"]}}

Frase da classificare:
{text}
""".strip()


def parse_ai_commands(raw: str) -> List[str]:
    """Parsing restrittivo dell'output Gemini."""
    if not raw:
        return []

    raw = raw.strip()

    # Caso ideale: JSON puro.
    try:
        data = json.loads(raw)
        commands = data.get("commands", []) if isinstance(data, dict) else []
        if isinstance(commands, list):
            parsed = [str(cmd).strip() for cmd in commands if str(cmd).strip() in VALID_COMMANDS]
            return dedupe_consecutive(parsed)
    except json.JSONDecodeError:
        pass

    # Caso Gemini aggiunga testo per errore: estrai solo il primo oggetto JSON.
    match = re.search(r"\{.*\}", raw, flags=re.DOTALL)
    if match:
        try:
            data = json.loads(match.group(0))
            commands = data.get("commands", []) if isinstance(data, dict) else []
            if isinstance(commands, list):
                parsed = [str(cmd).strip() for cmd in commands if str(cmd).strip() in VALID_COMMANDS]
                return dedupe_consecutive(parsed)
        except json.JSONDecodeError:
            pass

    # Fallback controllato per risposte tipo "6,7". Non prende cifre dentro numeri lunghi.
    if re.fullmatch(r"\s*[0-7](\s*,\s*[0-7])*\s*", raw):
        return dedupe_consecutive(re.findall(r"\b[0-7]\b", raw))

    return []


def empty_response_reason(response: Any) -> str:
    """Spiega perché Gemini non ha restituito testo (es. finish_reason=MAX_TOKENS)."""
    candidates = getattr(response, "candidates", None) or []
    if not candidates:
        feedback = getattr(response, "prompt_feedback", None)
        return f"nessun candidato (prompt_feedback={feedback})"

    reason = getattr(candidates[0], "finish_reason", None)
    return f"finish_reason={getattr(reason, 'name', reason)}"


def generate_gemini(client, prompt: str, json_mode: bool) -> Any:
    config = {"temperature": 0, "max_output_tokens": GEMINI_MAX_OUTPUT_TOKENS}
    if json_mode:
        config["response_mime_type"] = "application/json"
    return client.models.generate_content(model=GEMINI_MODEL_NAME, contents=prompt, config=config)


def ai_commands(client, text: str, current_state: str) -> List[str]:
    if client is None:
        return []

    print("🤖 Regole locali insufficienti: chiedo a Gemini...")
    prompt = build_prompt(text, current_state)

    try:
        try:
            response = generate_gemini(client, prompt, json_mode=True)
        except Exception as exc:
            if "json mode" not in str(exc).lower():
                raise
            # Questa versione dell'API non accetta la risposta in JSON: il prompt
            # chiede comunque solo JSON e parse_ai_commands lo estrae dal testo.
            print("ℹ️ Gemini non accetta la modalità JSON: riprovo con una risposta normale...")
            response = generate_gemini(client, prompt, json_mode=False)
        raw = response.text or ""
        print(f"🔎 Output grezzo Gemini: {raw!r}")
        if not raw:
            print(f"⚠️ Gemini non ha restituito testo: {empty_response_reason(response)}")
            print("   Se è MAX_TOKENS, aumenta GEMINI_MAX_OUTPUT_TOKENS o usa un modello senza thinking.")
        return parse_ai_commands(raw)
    except Exception as exc:
        print(f"❌ Errore Gemini: {exc}")
        return []


# ============================================================
# NORMALIZZAZIONE SEQUENZA
# ============================================================

def normalize_command_sequence(commands: Sequence[str], current_state: str) -> List[str]:
    """
    Trasforma i comandi grezzi (regole locali o Gemini) in ciò che il firmware
    può eseguire davvero: al massimo uno stop seguito da una sola azione.

    - "0" è solo interno e non viene mai inviato.
    - Conta solo ciò che viene dopo l'ultimo 6: ["5","6"] -> ["6"].
    - Una sola azione: il firmware ignora 4/5/7 mentre è in PATROL/ARM e un 5/7
      sostituisce subito la faccia del 3, quindi la seconda azione andrebbe persa.
    - Il firmware accetta 1/2/3/4/5/7 solo in IDLE: se il robot è stimato attivo,
      manda prima 6.
    """
    real = [cmd for cmd in commands if cmd in REAL_COMMANDS]
    if not real:
        return []

    if "6" in real:
        last_stop = len(real) - 1 - real[::-1].index("6")
        actions = [cmd for cmd in real[last_stop + 1:] if cmd in ACTION_COMMANDS]
        return ["6"] + actions[:1]

    actions = [cmd for cmd in real if cmd in ACTION_COMMANDS]
    if current_state in ACTIVE_STATES:
        return ["6"] + actions[:1]
    return actions[:1]


def analyze_commands(client, text: str, current_state: str) -> List[str]:
    print("🧠 Analizzo frase...")

    heuristic = heuristic_commands(text) if USE_HEURISTIC else []

    if heuristic:
        print(f"⚡ Comandi da regole locali: {heuristic}")
        selected = heuristic
    else:
        if not USE_HEURISTIC:
            print("⚙️ Euristica disattivata: uso direttamente Gemini.")

        if client is None:
            client = get_gemini_client()
        selected = ai_commands(client, text, current_state)
        print(f"🧠 Comandi da Gemini: {selected}")

    final_commands = normalize_command_sequence(selected, current_state)
    dropped = [cmd for cmd in unique_in_order(selected) if cmd in ACTION_COMMANDS and cmd not in final_commands]
    if dropped:
        print(f"ℹ️ Il robot esegue una sola azione per frase: ignoro {dropped}")
    print(f"🎭 Comandi finali: {final_commands if final_commands else '[nessun invio]'}")
    return final_commands


# ============================================================
# AUDIO / WHISPER
# ============================================================

def ensure_audio_dependencies() -> None:
    """Importa le dipendenze audio solo quando servono davvero."""
    global np, sd, whisper

    if np is not None and sd is not None and whisper is not None:
        return

    try:
        import numpy as _np
        import sounddevice as _sd
        import whisper as _whisper
    except ImportError as exc:
        raise RuntimeError(
            "Dipendenza audio mancante. Installa con: "
            "pip install sounddevice numpy openai-whisper"
        ) from exc

    np = _np
    sd = _sd
    whisper = _whisper


def load_whisper_model():
    ensure_audio_dependencies()
    print(f"🔊 Carico Whisper ({WHISPER_MODEL_NAME})...")
    model = whisper.load_model(WHISPER_MODEL_NAME)
    print("✅ Whisper pronto.")
    return model


def record_audio() -> np.ndarray:
    ensure_audio_dependencies()
    print("🎤 Sto ascoltando...")
    audio = sd.rec(
        int(DURATION * FS),
        samplerate=FS,
        channels=1,
        dtype="float32",
        device=MIC_INDEX,
    )
    sd.wait()
    return audio.flatten()


def audio_rms(audio: np.ndarray) -> float:
    ensure_audio_dependencies()
    if audio.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(np.square(audio))))


def transcribe(model, audio: np.ndarray) -> str:
    rms = audio_rms(audio)
    print(f"📈 Volume RMS: {rms:.5f}")
    if rms < MIN_AUDIO_RMS:
        print("⚠️ Audio troppo basso/silenzio: salto la trascrizione.")
        return ""

    print("📝 Trascrivo...")
    # Le parole dei comandi aiutano Whisper a scriverle giuste, anche quelle inglesi
    # come "pick and place" (con solo language="it" diventava "Your turn.").
    result = model.transcribe(audio, fp16=False, language="it", initial_prompt=WHISPER_INITIAL_PROMPT)
    return result.get("text", "").strip()


# ============================================================
# SERIALE STM32
# ============================================================

def ensure_serial_dependency() -> bool:
    """Importa pyserial solo se bisogna davvero usare la seriale."""
    global serial

    if serial is not None:
        return True

    try:
        import serial as _serial
    except ImportError:
        print("⚠️ Dipendenza pyserial mancante: la seriale sarà disattivata.")
        print("   Installa con: pip install pyserial")
        return False

    serial = _serial
    return True


def connect_serial() -> Optional[serial.Serial]:
    if not ensure_serial_dependency():
        return None

    try:
        ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=1)
        time.sleep(2)  # tempo per eventuale reset STM quando si apre la seriale
        print(f"✅ Seriale aperta su {SERIAL_PORT} a {BAUDRATE} baud\n")
        return ser
    except Exception as exc:
        print(f"❌ Errore apertura seriale: {exc}")
        print("   Il programma continuerà: analizzerà i comandi ma non li invierà.\n")
        return None


def next_state_after_command(state: str, cmd: str) -> str:
    """Stato del robot dopo un comando, come lo gestisce il firmware."""
    if cmd == "6":
        return "IDLE"

    # In PATROL/ARM il firmware ignora tutto tranne 6.
    if state != "IDLE":
        return state

    return {"4": "PATROL", "5": "ARM_WAVE_LOOP", "7": "ARM_PICK_PLACE"}.get(cmd, "IDLE")


def update_robot_state_after_command(cmd: str) -> None:
    global robot_state
    robot_state = next_state_after_command(robot_state, cmd)


# Righe stampate dal firmware (main.cpp) che rivelano lo stato reale del robot.
# Il firmware stampa "Mode: ..." ogni 500 ms e torna in IDLE da solo
# alla fine del saluto e del pick-and-place.
SERIAL_STATE_PATTERNS = [
    (re.compile(r"Mode: IDLE\b"), "IDLE"),
    (re.compile(r"Mode: PATROL\b"), "PATROL"),
    (re.compile(r"Mode: ARM LOOP\b"), "ARM_WAVE_LOOP"),
    (re.compile(r"Mode: ARM SEQ\b"), "ARM_PICK_PLACE"),
    (re.compile(r"ritorno automatico in IDLE"), "IDLE"),
    (re.compile(r"PATROL MODE ATTIVA"), "PATROL"),
    (re.compile(r"PATROL MODE DISATTIVATA"), "IDLE"),
    (re.compile(r"ARM LOOP MODE ATTIVA"), "ARM_WAVE_LOOP"),
    (re.compile(r"ARM SEQUENCE MODE ATTIVA"), "ARM_PICK_PLACE"),
    (re.compile(r"ARM DISATTIVATO"), "IDLE"),
]


def state_from_serial_output(output: str, current_state: str) -> str:
    """Ritorna lo stato indicato dall'ultima riga di stato nell'output del firmware."""
    last_end = -1
    state = current_state
    for pattern, pattern_state in SERIAL_STATE_PATTERNS:
        for match in pattern.finditer(output):
            if match.end() > last_end:
                last_end = match.end()
                state = pattern_state
    return state


def discard_serial_input(ser: Optional[serial.Serial]) -> None:
    """Scarta l'output vecchio del firmware, così la prossima lettura è recente."""
    if ser is None or not ser.is_open:
        return
    try:
        ser.reset_input_buffer()
    except Exception as exc:
        print(f"⚠️ Pulizia buffer seriale non riuscita: {exc}")


def sync_robot_state_from_serial(ser: Optional[serial.Serial]) -> None:
    """Aggiorna robot_state leggendo ciò che il firmware ha stampato."""
    global robot_state

    if ser is None or not ser.is_open:
        return

    try:
        waiting = ser.in_waiting
        if not waiting:
            return
        output = ser.read(waiting).decode("ascii", errors="ignore")
    except Exception as exc:
        print(f"⚠️ Lettura seriale non riuscita: {exc}")
        return

    new_state = state_from_serial_output(output, robot_state)
    if new_state != robot_state:
        print(f"🔄 Stato letto dal robot: {new_state} (stimato prima: {robot_state})")
        robot_state = new_state


def send_command(ser: serial.Serial, cmd: str) -> None:
    # Alla STM32 deve arrivare SOLO il numero del comando, nessun newline/testo/JSON.
    ser.write(cmd.encode("ascii"))
    ser.flush()
    print(f"📡 Inviato comando {cmd} ad STM")
    update_robot_state_after_command(cmd)


def send_command_sequence(ser: Optional[serial.Serial], commands: Sequence[str]) -> None:
    commands = [cmd for cmd in commands if cmd in REAL_COMMANDS]
    if not commands:
        print("ℹ️ Nessun comando inviato.\n")
        return

    if ser is None or not ser.is_open:
        print(f"❌ Seriale non disponibile, comandi non inviati: {commands}\n")
        return

    try:
        for index, cmd in enumerate(commands):
            send_command(ser, cmd)
            if index < len(commands) - 1:
                print(f"⏳ Aspetto {COMMAND_DELAY_SECONDS:.1f}s prima del prossimo comando...")
                time.sleep(COMMAND_DELAY_SECONDS)

        print(f"🤖 Stato stimato robot: {robot_state}\n")
    except Exception as exc:
        print(f"❌ Errore invio seriale: {exc}\n")


# ============================================================
# LOOP PRINCIPALE
# ============================================================

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Controller vocale GenAI/Gemini per uEgenio."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Esegue test locali su euristiche e parser, senza microfono/seriale/Gemini.",
    )
    parser.add_argument(
        "--text",
        type=str,
        default=None,
        help="Analizza una frase singola da terminale invece di usare il microfono.",
    )
    parser.add_argument(
        "--no-serial",
        action="store_true",
        help="Non apre la porta seriale e stampa soltanto i comandi calcolati.",
    )
    parser.add_argument(
        "--serial-port",
        type=str,
        default=SERIAL_PORT,
        help=f"Porta seriale STM32, default: {SERIAL_PORT}.",
    )
    return parser.parse_args()


def run_self_test() -> int:
    # (frase, stato stimato del robot, comandi attesi)
    tests = [
        ("mandami un bacio", "IDLE", ["3"]),
        ("manda un cuore", "IDLE", ["3"]),
        ("dammi un bacino", "IDLE", ["3"]),
        ("fermati e manda un bacio", "IDLE", ["6", "3"]),
        ("ferma il saluto e prendi l oggetto", "IDLE", ["6", "7"]),
        ("ferma il saluto e prendi l'oggetto", "IDLE", ["6", "7"]),
        ("smetti di pattugliare e salutami", "IDLE", ["6", "5"]),
        ("controlla la zona", "IDLE", ["4"]),
        ("Controllala zona.", "IDLE", ["4"]),
        ("salutami", "IDLE", ["5"]),
        ("sei brutto", "IDLE", ["2"]),
        ("bravo robot", "IDLE", ["1"]),
        ("ferma il saluto", "IDLE", ["6"]),
        ("smetti di pattugliare", "IDLE", ["6"]),
        ("questa cosa è importante", "IDLE", []),
        ("che ore sono", "IDLE", []),
        # Apostrofo dritto (come lo scrive Whisper) e apostrofo tipografico.
        ("Controlla l'area.", "IDLE", ["4"]),
        ("controlla l’area", "IDLE", ["4"]),
        # Stop + nome dell'azione: si ferma e basta, non riparte.
        ("stop patrol", "PATROL", ["6"]),
        ("interrompi la pattuglia", "PATROL", ["6"]),
        ("basta con la pattuglia", "PATROL", ["6"]),
        ("smetti la pattuglia", "PATROL", ["6"]),
        ("smetti di fare la pattuglia", "PATROL", ["6"]),
        ("interrompi il saluto", "ARM_WAVE_LOOP", ["6"]),
        ("stop saluto", "ARM_WAVE_LOOP", ["6"]),
        ("basta prendere oggetti", "ARM_PICK_PLACE", ["6"]),
        ("esci dalla patrol", "PATROL", ["6"]),
        # "non stop" chiede di continuare, non di fermarsi.
        ("fai la pattuglia non stop", "IDLE", ["4"]),
        ("saluta non stop", "PATROL", ["6", "5"]),
        # Stop + nuova azione all'imperativo: prima 6, poi l'azione.
        ("stop, saluta", "PATROL", ["6", "5"]),
        ("stop fai la pattuglia", "ARM_WAVE_LOOP", ["6", "4"]),
        # Lo stop detto per ultimo vince.
        ("saluta e poi fermati", "IDLE", ["6"]),
        ("fai la pattuglia e poi basta", "IDLE", ["6"]),
        ("manda un bacio e poi fermati", "IDLE", ["6"]),
        ("saluta, fermati e fai la pattuglia", "IDLE", ["6", "4"]),
        # Una seconda richiesta vera non va persa.
        ("ferma il saluto e fai un saluto alla preside", "ARM_WAVE_LOOP", ["6", "5"]),
        ("smetti di pattugliare e poi ricomincia a pattugliare", "PATROL", ["6", "4"]),
        # Una sola azione per frase: il firmware ignora la seconda.
        ("saluta e prendi l'oggetto", "IDLE", ["5"]),
        ("saluta e manda un bacio", "IDLE", ["5"]),
        ("manda un bacio e saluta", "IDLE", ["3"]),
        ("saluta e prendi l'oggetto", "PATROL", ["6", "5"]),
        # Negazioni: nessuna azione.
        ("non fare la pattuglia", "IDLE", []),
        ("non prendere l'oggetto", "IDLE", []),
        ("non mandarmi un bacio", "IDLE", []),
        ("non fare la pattuglia, fermati", "PATROL", ["6"]),
        ("non fare la pattuglia ma saluta", "IDLE", ["5"]),
        ("non salutare", "ARM_WAVE_LOOP", ["6"]),
        ("non so, fai la pattuglia", "IDLE", ["4"]),
        # Mood negati: decide Gemini (qui non disponibile -> nessun invio).
        ("non sei bravo", "IDLE", []),
        ("non sei simpatico", "IDLE", []),
        ("non mi piaci", "IDLE", ["2"]),
        ("la preside non è brava", "IDLE", []),
        ("la preside è bravissima", "IDLE", ["3"]),
        # Parole comuni che non devono avviare il pick-and-place.
        ("apri la porta", "IDLE", []),
        ("mettiti in posa", "IDLE", []),
        ("che bel oggetto", "IDLE", []),
        ("prendi una pausa", "IDLE", []),
        # Pick-and-place vero.
        ("prendi l'oggetto", "IDLE", ["7"]),
        ("afferra il cubo", "IDLE", ["7"]),
        ("sposta quella pallina", "IDLE", ["7"]),
        ("prendilo", "IDLE", ["7"]),
        ("fai il pick and place", "IDLE", ["7"]),
        # Come lo scrive Whisper.
        ("Pic and Place", "IDLE", ["7"]),
        ("fai il PIC AND PLACE", "IDLE", ["7"]),
        ("fai il pic end place", "IDLE", ["7"]),
        ("pick-and-place", "IDLE", ["7"]),
        ("pick & place", "IDLE", ["7"]),
        ("pic e place", "IDLE", ["7"]),
        ("ferma il pic and place", "ARM_PICK_PLACE", ["6"]),
        # In stato attivo serve prima 6.
        ("bravo, ora fermati", "PATROL", ["6"]),
        ("mandami un bacio", "PATROL", ["6", "3"]),
    ]

    # Comandi grezzi (es. da Gemini) -> sequenza finale.
    sequence_tests = [
        (["4", "5"], "IDLE", ["4"]),
        (["5", "6"], "IDLE", ["6"]),
        (["6", "4", "5"], "IDLE", ["6", "4"]),
        (["0", "3"], "IDLE", ["3"]),
        (["0"], "IDLE", []),
        (["3"], "ARM_WAVE_LOOP", ["6", "3"]),
        (["6"], "PATROL", ["6"]),
    ]

    parser_tests = [
        ('{"commands":["3"]}', ["3"]),
        ('{"commands":["6","7"]}', ["6", "7"]),
        ('{"commands":["0"]}', ["0"]),
        ("6,7", ["6", "7"]),
        ("comando 7", []),
    ]

    # Output seriale del firmware -> stato reale del robot.
    serial_state_tests = [
        ("Mode: IDLE | comandi: 1 2 3 4 5 7\r\n", "ARM_WAVE_LOOP", "IDLE"),
        ("Mode: PATROL | Ang:   12.0 deg | Dist:   -1.0 cm\r\n", "IDLE", "PATROL"),
        ("Mode: ARM LOOP | ciclo=1/2 | p1=90\r\n", "IDLE", "ARM_WAVE_LOOP"),
        ("Mode: ARM SEQ | step=2/7 | p1=90\r\n", "IDLE", "ARM_PICK_PLACE"),
        ("Mode: ARM LOOP | ciclo=1/2\r\n>> Saluto finito: ritorno automatico in IDLE\r\n", "ARM_WAVE_LOOP", "IDLE"),
        (">> Sequenza braccio finita: ritorno automatico in IDLE\r\nMode: IDLE | c", "ARM_PICK_PLACE", "IDLE"),
        (">> PATROL MODE ATTIVA\r\n", "IDLE", "PATROL"),
        ("Mode: IDLE | comandi\r\n>> PATROL MODE ATTIVA\r\nMode: PAT", "IDLE", "PATROL"),
        ("", "PATROL", "PATROL"),
        ("rumore senza stato", "ARM_WAVE_LOOP", "ARM_WAVE_LOOP"),
    ]

    # Stato dopo un comando: il firmware ignora tutto tranne 6 se non è in IDLE.
    command_state_tests = [
        ("IDLE", "4", "PATROL"),
        ("IDLE", "5", "ARM_WAVE_LOOP"),
        ("IDLE", "7", "ARM_PICK_PLACE"),
        ("IDLE", "3", "IDLE"),
        ("IDLE", "6", "IDLE"),
        ("PATROL", "6", "IDLE"),
        ("PATROL", "5", "PATROL"),
        ("ARM_WAVE_LOOP", "7", "ARM_WAVE_LOOP"),
        ("ARM_PICK_PLACE", "3", "ARM_PICK_PLACE"),
    ]

    ok = True
    print("🧪 Self-test stato da seriale:")
    for raw, state, expected in serial_state_tests:
        got = state_from_serial_output(raw, state)
        passed = got == expected
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {raw!r} [{state}] -> {got} | atteso {expected}")

    print("\n🧪 Self-test stato dopo comando:")
    for state, cmd, expected in command_state_tests:
        got = next_state_after_command(state, cmd)
        passed = got == expected
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {state} + {cmd} -> {got} | atteso {expected}")

    print("\n🧪 Self-test risposta Gemini vuota:")
    empty_response = SimpleNamespace(text=None, candidates=[SimpleNamespace(finish_reason="MAX_TOKENS")])
    got_reason = empty_response_reason(empty_response)
    passed = "MAX_TOKENS" in got_reason
    ok = ok and passed
    print(f"  {'✅' if passed else '❌'} finish_reason MAX_TOKENS -> {got_reason!r}")
    got_reason = empty_response_reason(SimpleNamespace(text=None, candidates=None))
    passed = got_reason != ""
    ok = ok and passed
    print(f"  {'✅' if passed else '❌'} nessun candidato -> {got_reason!r}")

    print("\n🧪 Self-test chiamata Gemini:")

    class FakeModels:
        """Finto client.models: risponde o solleva l'errore dato, e ricorda le config ricevute."""

        def __init__(self, reply: str, json_error: Optional[str] = None, other_error: Optional[str] = None) -> None:
            self.reply = reply
            self.json_error = json_error
            self.other_error = other_error
            self.configs: List[Any] = []

        def generate_content(self, model: str, contents: str, config: Any) -> Any:
            self.configs.append(config)
            if self.other_error:
                raise RuntimeError(self.other_error)
            if self.json_error and config.get("response_mime_type"):
                raise RuntimeError(self.json_error)
            return SimpleNamespace(text=self.reply, candidates=None)

    json_v1_error = (
        "400 INVALID_ARGUMENT. {'error': {'code': 400, 'message': 'JSON mode is not enabled for api "
        "version v1. Please use the API on v1beta instead.', 'status': 'INVALID_ARGUMENT'}}"
    )
    gemini_tests = [
        ("risposta JSON", FakeModels('{"commands":["3"]}'), ["3"], [True]),
        ("v1 senza JSON mode -> riprova senza", FakeModels('{"commands":["7"]}', json_error=json_v1_error), ["7"], [True, False]),
        ("altro errore -> nessun comando, una sola chiamata", FakeModels("", other_error="503 UNAVAILABLE"), [], [True]),
    ]
    for name, models, expected, json_modes in gemini_tests:
        got = ai_commands(SimpleNamespace(models=models), "fai qualcosa", "IDLE")
        got_modes = [bool(config.get("response_mime_type")) for config in models.configs]
        passed = got == expected and got_modes == json_modes
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {name} -> {got}, JSON mode {got_modes} | atteso {expected}, {json_modes}")

    got_kwargs = gemini_client_kwargs("k")
    passed = got_kwargs == {"api_key": "k", "http_options": {"api_version": "v1beta"}}
    ok = ok and passed
    print(f"  {'✅' if passed else '❌'} client Gemini su v1beta -> {got_kwargs}")

    print("\n🧪 Self-test euristiche:")
    for text, state, expected in tests:
        got = normalize_command_sequence(heuristic_commands(text), state)
        passed = got == expected
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {text!r} [{state}] -> {got} | atteso {expected}")

    print("\n🧪 Self-test sequenza comandi:")
    for commands, state, expected in sequence_tests:
        got = normalize_command_sequence(commands, state)
        passed = got == expected
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {commands} [{state}] -> {got} | atteso {expected}")

    print("\n🧪 Self-test parser Gemini:")
    for raw, expected in parser_tests:
        got = parse_ai_commands(raw)
        passed = got == expected
        ok = ok and passed
        print(f"  {'✅' if passed else '❌'} {raw!r} -> {got} | atteso {expected}")

    print("\n✅ Self-test completato." if ok else "\n❌ Self-test fallito.")
    return 0 if ok else 1


def run_text_mode(text: str, no_serial: bool) -> int:
    ser = None if no_serial else connect_serial()

    print(f"🗣️ Frase test: {text}")
    # connect_serial aspetta 2 s: nel buffer ci sono già righe "Mode: ..." recenti.
    sync_robot_state_from_serial(ser)
    commands = analyze_commands(None, text, robot_state)

    if no_serial:
        print(f"📋 Comandi calcolati: {commands if commands else '[nessun invio]'}")
    else:
        send_command_sequence(ser, commands)

    if ser is not None and ser.is_open:
        ser.close()
        print("🔌 Seriale chiusa.")

    return 0

def wait_enter(message: str = "➡️ Premi INVIO per parlare...") -> bool:
    try:
        print(message)
        input()
        return True
    except KeyboardInterrupt:
        return False


def run_voice_loop(no_serial: bool) -> int:
    whisper_model = load_whisper_model()
    ser = None if no_serial else connect_serial()

    print("Comandi principali:")
    print("  1=felice  2=triste  3=bacio/cuore  4=patrol  5=saluto  6=stop  7=pick&place")
    print("Esempi: 'mandami un bacio', 'manda un cuore', 'fermati e fai la pattuglia'.\n")

    if not wait_enter("➡️ Premi INVIO per iniziare..."):
        return 0

    try:
        while True:
            # Scarta l'output vecchio: durante registrazione e trascrizione
            # il firmware stampa righe "Mode: ..." nuove, lette subito dopo.
            discard_serial_input(ser)
            audio = record_audio()
            text = transcribe(whisper_model, audio)

            if not text:
                print("⚠️ Nessuna frase riconosciuta: non invio nulla.\n")
            else:
                print(f"🗣️ Hai detto: {text}")
                sync_robot_state_from_serial(ser)
                commands = analyze_commands(None, text, robot_state)
                send_command_sequence(ser, commands)

            if not wait_enter("➡️ Premi INVIO per parlare di nuovo..."):
                break

    except KeyboardInterrupt:
        print("\n👋 Uscita dal programma.")
    finally:
        if ser is not None and ser.is_open:
            ser.close()
            print("🔌 Seriale chiusa.")

    return 0


def main() -> int:
    global SERIAL_PORT

    args = parse_args()
    SERIAL_PORT = args.serial_port

    if args.self_test:
        return run_self_test()

    if args.text is not None:
        return run_text_mode(args.text, args.no_serial)

    return run_voice_loop(args.no_serial)


if __name__ == "__main__":
    raise SystemExit(main())