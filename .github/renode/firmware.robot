*** Comments ***
Accende il firmware compilato in Renode (lo lancia .github/renode/prova.sh), un
emulatore di microcontrollori STM32F4, e gli parla sulla seriale USART2, quella
che avvia.py e il controller vocale usano tramite il cavo USB della Nucleo.
Senza OLED, servo e sensore collegati: controlla l'avvio, la versione e i comandi.

*** Variables ***
${FIRMWARE}                 %{FW_BIN}
${VERSIONE}                 %{FW_VERSIONE}

*** Keywords ***
Accendi La Scheda
    Execute Command         mach create "nucleo-f401re"
    Execute Command         machine LoadPlatformDescription @platforms/cpus/stm32f4.repl
    Execute Command         sysbus LoadBinary @${FIRMWARE} 0x08000000
    Execute Command         cpu VectorTableOffset 0x08000000
    Create Terminal Tester  sysbus.usart2    timeout=30
    Start Emulation

Manda
    [Arguments]             ${comando}    ${risposta}
    Write Char On Uart      ${comando}
    Wait For Line On Uart   ${risposta}

*** Test Cases ***
Il firmware si avvia e dice la sua versione
    Accendi La Scheda
    Wait For Line On Uart   === ROBOT OLED + HCSR04 + TESTA + BRACCIO ===
    Wait For Line On Uart   FW: ${VERSIONE}

Risponde ai comandi come vuole avvia.py
    Accendi La Scheda
    Wait For Line On Uart   FW: ${VERSIONE}
    Manda    v    FW: ${VERSIONE}
    Manda    1    >> Happy
    Manda    4    >> PATROL MODE ATTIVA
    Manda    v    FW: ${VERSIONE}
    Manda    1    >> Comando ignorato in PATROL
    Manda    6    >> PATROL MODE DISATTIVATA
    Manda    7    >> ARM SEQUENCE MODE ATTIVA
    Manda    6    >> ARM DISATTIVATO

La prova se ne accorge se la versione è sbagliata
    Accendi La Scheda
    Wait For Line On Uart   === ROBOT OLED + HCSR04 + TESTA + BRACCIO ===
    Run Keyword And Expect Error    *    Wait For Line On Uart    FW: versione-sbagliata    timeout=5
