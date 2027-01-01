@echo off
setlocal
chcp 65001 >nul
title RoboArm Studio
cd /d "%~dp0"
set "BASE=%~dp0"
set "UV=%BASE%strumenti\windows\uv.exe"
set "AMB=%BASE%ambiente"
set "UV_PYTHON_INSTALL_DIR=%AMB%\python"
set "UV_CACHE_DIR=%AMB%\cache"
set "UV_PYTHON_PREFERENCE=only-managed"
set "UV_NO_CONFIG=1"
set "UV_LINK_MODE=copy"
set "PYTHONUTF8=1"
set "PY=%AMB%\venv\Scripts\python.exe"
set "RIPARA="

if not exist "%UV%" (
  echo Scarico uv ^(gestore di Python^) in strumenti\windows ...
  powershell -NoProfile -ExecutionPolicy Bypass -Command "$env:UV_INSTALL_DIR='%BASE%strumenti\windows'; $env:UV_NO_MODIFY_PATH='1'; irm https://astral.sh/uv/install.ps1 | iex"
)
if not exist "%UV%" (
  echo Non riesco a scaricare uv: controlla internet, oppure scarica lo zip completo dalla pagina Releases.
  pause & exit /b 1
)

if not exist "%PY%" (
  echo ============================================================
  echo  Primo avvio: preparo l'ambiente nella cartella "ambiente".
  echo  Serve internet per qualche minuto ^(circa 1,3 GB^). Solo la prima volta.
  echo ============================================================
  "%UV%" venv "%AMB%\venv" --python 3.12 --quiet || goto errore
)

rem controllo vero: le librerie principali si caricano? (se una manca o e' rotta, si reinstalla)
if exist "%AMB%\installato.txt" (
  "%PY%" -c "import pymycobot, serial, numpy, matplotlib, PIL" >nul 2>&1
  if errorlevel 1 (
    echo Alcune librerie mancano o sono danneggiate: le reinstallo.
    del "%AMB%\installato.txt"
    set "RIPARA=--reinstall"
  )
)
fc /b "app\requirements.txt" "%AMB%\installato.txt" >nul 2>&1
if errorlevel 1 (
  echo Installo le librerie del pannello...
  "%UV%" pip install --python "%PY%" %RIPARA% -r "app\requirements.txt" || goto errore
  echo Installo vista 3D fotorealistica e visione ^(facoltative^)...
  "%UV%" pip install --python "%PY%" -r "app\requirements-extra.txt" || echo   [avviso] facoltative non installate: il pannello funziona lo stesso.
  copy /y "app\requirements.txt" "%AMB%\installato.txt" >nul
  "%UV%" cache clean --quiet >nul 2>&1
)

echo Avvio RoboArm Studio...
"%PY%" "app\roboarm_studio.py"
if errorlevel 1 (
  echo.
  echo Il programma si e' chiuso con un errore ^(vedi sopra^).
  pause
)
exit /b 0

:errore
echo.
echo Installazione non riuscita. Controlla la connessione a internet e riprova.
echo Se il problema continua, cancella la cartella "ambiente" e riavvia.
pause
exit /b 1
