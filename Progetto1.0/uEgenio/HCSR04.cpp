#include "HCSR04.h"

// Velocità del suono a ~20°C: 343 m/s = 0.0343 cm/µs
// Andata + ritorno -> divisore 58.0 µs/cm
#define SOUND_DIV_CM   58.0f
#define SOUND_DIV_MM    5.8f

// Impulso di trigger minimo: 10 µs (usiamo 15 per sicurezza)
#define TRIG_PULSE_US  15

// Tempo massimo tra trigger e fronte di salita di ECHO.
#define RISE_TIMEOUT_US  2000

// Senza oggetti alcuni moduli tengono ECHO alto 38 ms, alcuni cloni molto di più.
// La misura bloccante aspetta al massimo questo tempo che ECHO torni basso.
#define ECHO_IDLE_TIMEOUT_US  60000

HCSR04::HCSR04(PinName trig_pin, PinName echo_pin, float max_cm)
    : _trig(trig_pin), _echo(echo_pin),
      _state(STATE_IDLE), _start_us(0), _rise_us(0), _echo_us(0)
{
    _trig = 0;
    // Timeout: tempo massimo di echo per max_cm (andata+ritorno) + 20% margine
    _timeout_us = (uint32_t)((max_cm * SOUND_DIV_CM) * 1.2f);

    _clock.start();
    _echo.rise(callback(this, &HCSR04::_on_rise));
    _echo.fall(callback(this, &HCSR04::_on_fall));
}

void HCSR04::_send_trigger()
{
    _trig = 0;
    wait_us(2);
    _trig = 1;
    wait_us(TRIG_PULSE_US);
    _trig = 0;
}

uint32_t HCSR04::_now_us()
{
    // Basta il valore a 32 bit: le differenze restano corrette anche dopo l'overflow.
    return (uint32_t)_clock.elapsed_time().count();
}

// ─────────────────────────────────────────────────────────────────────────────
// MISURA BLOCCANTE
// ─────────────────────────────────────────────────────────────────────────────
uint32_t HCSR04::_pulse_us()
{
    // 0. Se ECHO è ancora alto per la misura precedente, aspetta che torni basso:
    //    altrimenti si misurerebbe la coda del vecchio eco come un ostacolo vicino.
    _timer.reset();
    _timer.start();
    while (_echo.read() == 1) {
        if (_timer.elapsed_time().count() > ECHO_IDLE_TIMEOUT_US) {
            _timer.stop();
            return 0; // sensore ancora occupato
        }
    }

    // 1-2. Impulso TRIG
    _send_trigger();

    // 3. Attende fronte di salita di ECHO (con timeout)
    _timer.reset();
    _timer.start();
    while (_echo.read() == 0) {
        if (_timer.elapsed_time().count() > _timeout_us) {
            _timer.stop();
            return 0; // timeout fronte salita
        }
    }

    // 4. Misura durata ECHO
    _timer.reset();
    _timer.start();
    while (_echo.read() == 1) {
        if (_timer.elapsed_time().count() > _timeout_us) {
            _timer.stop();
            return 0; // timeout durata echo (oggetto troppo lontano)
        }
    }
    _timer.stop();

    return (uint32_t)_timer.elapsed_time().count(); // µs
}

float HCSR04::read_cm()
{
    uint32_t us = _pulse_us();
    if (us == 0) return -1.0f;
    return (float)us / SOUND_DIV_CM;
}

float HCSR04::read_mm()
{
    uint32_t us = _pulse_us();
    if (us == 0) return -1.0f;
    return (float)us / SOUND_DIV_MM;
}

float HCSR04::read_cm_avg(uint8_t samples, uint32_t delay_ms)
{
    float sum   = 0.0f;
    uint8_t ok  = 0;

    for (uint8_t i = 0; i < samples; i++) {
        float d = read_cm();
        if (d > 0.0f) {
            sum += d;
            ok++;
        }
        if (i < samples - 1) {
            thread_sleep_for(delay_ms);
        }
    }

    return (ok > 0) ? (sum / ok) : -1.0f;
}

// ─────────────────────────────────────────────────────────────────────────────
// MISURA NON BLOCCANTE (interrupt su ECHO)
// ─────────────────────────────────────────────────────────────────────────────
void HCSR04::_on_rise()
{
    if (_state == STATE_WAIT_RISE) {
        _rise_us = _now_us();
        _state = STATE_WAIT_FALL;
    }
}

void HCSR04::_on_fall()
{
    if (_state == STATE_WAIT_FALL) {
        _echo_us = _now_us() - _rise_us;
        _state = STATE_DONE;
    }
}

bool HCSR04::start()
{
    if (_state != STATE_IDLE) return false;

    // Eco precedente ancora in corso: un nuovo trigger verrebbe ignorato dal
    // sensore e il fronte di discesa del vecchio eco darebbe una distanza falsa.
    if (_echo.read() == 1) return false;

    _start_us = _now_us();
    _state = STATE_WAIT_RISE;
    _send_trigger();
    return true;
}

bool HCSR04::poll(float &cm)
{
    if (_state == STATE_IDLE) return false;

    if (_state != STATE_DONE) {
        // In attesa dell'eco: controlla il timeout.
        uint32_t elapsed = _now_us() - _start_us;
        if (elapsed <= RISE_TIMEOUT_US + _timeout_us) return false;
    }

    core_util_critical_section_enter();
    bool finished = (_state == STATE_DONE);
    uint32_t echo_us = _echo_us;
    _state = STATE_IDLE;
    core_util_critical_section_exit();

    // Un eco più lungo del timeout (poll chiamato in ritardo) vale come "nessun eco".
    cm = (finished && echo_us <= _timeout_us) ? (float)echo_us / SOUND_DIV_CM : -1.0f;
    return true;
}

bool HCSR04::busy() const
{
    return _state != STATE_IDLE;
}

void HCSR04::cancel()
{
    core_util_critical_section_enter();
    _state = STATE_IDLE;
    core_util_critical_section_exit();
}
