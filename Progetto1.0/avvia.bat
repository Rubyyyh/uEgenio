@echo off
setlocal
title Avvio uEgenio
rem Lavora sempre nella cartella di questo file.
cd /d "%~dp0"

rem Aperto dall'interno dello ZIP, Windows estrae solo questo file: avvia.py manca.
if exist "avvia.py" goto find_python
echo Non trovo avvia.py accanto a questo file.
echo Se lo hai aperto dentro lo ZIP: chiudi questa finestra, fai clic destro sullo ZIP,
echo scegli "Estrai tutto" e poi apri avvia.bat dalla cartella estratta.
goto end

:find_python
rem ---- Cerca Python: prima la 3.12, con cui funzionano tutti i pacchetti ----
set "PY="
rem "py -0" elenca i Python installati senza proporre installazioni.
py -0 2>nul | findstr /C:"3.12" >nul
if not errorlevel 1 set "PY=py -3.12"
if defined PY goto run

py -3 --version >nul 2>&1
if not errorlevel 1 set "PY=py -3"
if defined PY goto run

rem "python" puo' essere il collegamento al Microsoft Store: vale solo se --version funziona.
python --version >nul 2>&1
if not errorlevel 1 set "PY=python"
if defined PY goto run

call :find_installed
if defined PY goto run

echo Python non e' installato su questo PC.
choice /C SN /M "Lo installo adesso (Python 3.12, con winget)"
if errorlevel 2 goto nopython
winget install -e --id Python.Python.3.12 --accept-source-agreements --accept-package-agreements
call :find_installed
if defined PY goto run

:nopython
echo.
echo Installa Python 3.12 da https://www.python.org/downloads/
echo Durante l'installazione spunta "Add python.exe to PATH", poi riapri avvia.bat.
goto end

:run
rem Tutto sulla stessa riga: cmd la legge intera, quindi un aggiornamento di questo file
rem mentre avvia.py gira non cambia quello che succede dopo.
%PY% avvia.py %* & echo. & pause & endlocal & exit /b

:end
echo.
pause
endlocal
goto :eof

rem ---- Python appena installato: non e' ancora nel PATH di questa finestra ----
:find_installed
if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set PY="%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if not defined PY if exist "%ProgramFiles%\Python312\python.exe" set PY="%ProgramFiles%\Python312\python.exe"
goto :eof
