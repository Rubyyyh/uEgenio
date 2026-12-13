@echo off
title Setup progetto Robot AI
rem Lavora sempre nella cartella dello script, dove si trova requirements.txt.
cd /d "%~dp0"
echo ===============================
echo Installazione dipendenze Python
echo ===============================

python -m pip install --upgrade pip
pip install -r requirements.txt

echo.
echo ===============================
echo Chiave API Gemini
echo ===============================
echo Se non l'hai ancora fatto, imposta la chiave e riapri il terminale:
echo    setx GEMINI_API_KEY "LA_TUA_API_KEY"

echo.
echo ===============================
echo Setup completato
echo ===============================
echo Per avviare il robot: doppio clic su avvia.bat
pause