#ifndef HCSR04_H
#define HCSR04_H

#include "mbed.h"

/**
 * @brief Driver per sensore ultrasonico HC-SR04
 *
 * Collegamento STM32 (pin usati da main.cpp, configurabili in mbed_app.json):
 *   VCC  -> 5V
 *   GND  -> GND
 *   TRIG -> D7 (output digitale)
 *   ECHO -> D8 (input digitale - attenzione: HC-SR04 uscita 5V,
 *               usare partitore resistivo se STM32 è 3.3V)
 *
 * Sequenza di misura:
 *   1. Impulso TRIG HIGH per almeno 10 µs
 *   2. Il sensore emette 8 burst ultrasonici a 40 kHz
 *   3. ECHO resta HIGH per un tempo proporzionale alla distanza
 *   4. Distanza (cm) = durata_echo_us / 58.0
 *
 * Senza oggetti in portata molti moduli tengono ECHO alto 38 ms o più (alcuni
 * cloni fino a 200 ms): una nuova misura parte solo quando ECHO è tornato basso,
 * altrimenti la coda dell'eco precedente sembrerebbe un ostacolo vicino.
 *
 * Due modi d'uso (non mescolarli sullo stesso sensore):
 *   - bloccante: read_cm(), read_mm(), read_cm_avg();
 *   - non bloccante, per il loop principale: start() + poll().
 */
class HCSR04 {
public:
    /**
     * @param trig_pin  Pin digitale collegato a TRIG
     * @param echo_pin  Pin digitale collegato a ECHO (deve supportare interrupt)
     * @param max_cm    Distanza massima attesa (default 400 cm)
     */
    HCSR04(PinName trig_pin, PinName echo_pin, float max_cm = 400.0f);

    /**
     * @brief  Esegue una singola misura di distanza (bloccante, fino a ~90 ms)
     * @return Distanza in centimetri, oppure -1.0 in caso di timeout
     */
    float read_cm();

    /**
     * @brief  Esegue una singola misura di distanza (bloccante)
     * @return Distanza in millimetri, oppure -1.0 in caso di timeout
     */
    float read_mm();

    /**
     * @brief  Media di N misure (filtra i valori di errore, bloccante)
     * @param  samples  Numero di campioni (default 5)
     * @param  delay_ms Pausa tra campioni in ms (default 30)
     * @return Distanza media in cm, oppure -1.0 se tutti i campioni falliscono
     */
    float read_cm_avg(uint8_t samples = 5, uint32_t delay_ms = 30);

    /**
     * @brief  Avvia una misura senza bloccare: invia il trigger e ritorna subito.
     * @return false se una misura è già in corso o se ECHO è ancora alto
     *         (in quel caso riprovare più tardi)
     */
    bool start();

    /**
     * @brief  Controlla se la misura avviata con start() è finita.
     * @param  cm  Distanza in cm, oppure -1.0 se non è arrivato nessun eco
     * @return true quando c'è un risultato (una volta per ogni start())
     */
    bool poll(float &cm);

    /** @brief true se una misura avviata con start() non è ancora finita */
    bool busy() const;

    /** @brief Abbandona la misura in corso, se c'è */
    void cancel();

private:
    enum State {
        STATE_IDLE,
        STATE_WAIT_RISE,
        STATE_WAIT_FALL,
        STATE_DONE
    };

    DigitalOut  _trig;
    InterruptIn _echo;
    Timer       _timer;       // misure bloccanti
    Timer       _clock;       // sempre attivo, per le misure non bloccanti
    uint32_t    _timeout_us;  // timeout calcolato da max_cm

    volatile State    _state;
    volatile uint32_t _start_us;
    volatile uint32_t _rise_us;
    volatile uint32_t _echo_us;

    void _send_trigger();
    uint32_t _now_us();
    void _on_rise();
    void _on_fall();

    /**
     * @brief Invia l'impulso di trigger e misura la durata dell'echo
     * @return Durata in microsecondi, 0 in caso di timeout
     */
    uint32_t _pulse_us();
};

#endif // HCSR04_H
