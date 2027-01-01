#!/usr/bin/env bash
# Parte comune di Linux e macOS: usa l'uv contenuto nella cartella per installare Python 3.12 e le librerie
# dentro "ambiente", poi avvia il pannello. Niente viene installato fuori dalla cartella.
set -u
SISTEMA="$1"
RIPARA=""
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$BASE"
UV="$BASE/strumenti/$SISTEMA/uv"
AMB="$BASE/ambiente"
export UV_PYTHON_INSTALL_DIR="$AMB/python" UV_CACHE_DIR="$AMB/cache" UV_PYTHON_PREFERENCE=only-managed UV_NO_CONFIG=1 UV_LINK_MODE=copy
PY="$AMB/venv/bin/python"

pausa() { echo; read -r -p "Premi Invio per chiudere..." _; }

if [ "$SISTEMA" = "linux" ] && [ "$(uname -m)" != "x86_64" ]; then
  echo "Questa cartella contiene uv per Linux x86_64; il tuo processore è $(uname -m)."
  echo "Installa uv (https://docs.astral.sh/uv/) e mettilo in strumenti/linux/uv."
  pausa; exit 1
fi
[ -x "$UV" ] || chmod +x "$UV" 2>/dev/null
if [ ! -f "$UV" ]; then
  # copia presa da GitHub senza lo zip completo: scarico uv (una volta sola) dentro la cartella
  echo "Scarico uv (gestore di Python) in strumenti/$SISTEMA ..."
  mkdir -p "$BASE/strumenti/$SISTEMA"
  if command -v curl >/dev/null 2>&1; then
    curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$BASE/strumenti/$SISTEMA" UV_NO_MODIFY_PATH=1 sh
  else
    wget -qO- https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$BASE/strumenti/$SISTEMA" UV_NO_MODIFY_PATH=1 sh
  fi
fi
if ! "$UV" --version >/dev/null 2>&1; then
  echo "Non riesco ad avviare $UV. Estrai di nuovo lo zip e riprova."; pausa; exit 1
fi

if [ ! -x "$PY" ]; then
  echo "============================================================"
  echo " Primo avvio: preparo l'ambiente nella cartella 'ambiente'."
  echo " Serve internet per qualche minuto (circa 1,3 GB). Solo la prima volta."
  echo "============================================================"
  "$UV" venv "$AMB/venv" --python 3.12 --quiet || { echo "Installazione di Python non riuscita."; pausa; exit 1; }
fi

# controllo vero: le librerie principali si caricano? (se una manca o e' rotta, si reinstalla)
if [ -f "$AMB/installato.txt" ] && ! "$PY" -c "import pymycobot, serial, numpy, matplotlib, PIL" >/dev/null 2>&1; then
  echo "Alcune librerie mancano o sono danneggiate: le reinstallo."
  rm -f "$AMB/installato.txt"
  RIPARA="--reinstall"
fi

if ! cmp -s app/requirements.txt "$AMB/installato.txt"; then
  echo "Installo le librerie del pannello..."
  "$UV" pip install --python "$PY" ${RIPARA:-} -r app/requirements.txt || { echo "Installazione non riuscita: controlla internet."; pausa; exit 1; }
  echo "Installo vista 3D fotorealistica e visione (facoltative)..."
  "$UV" pip install --python "$PY" -r app/requirements-extra.txt || echo "  [avviso] facoltative non installate: il pannello funziona lo stesso."
  cp app/requirements.txt "$AMB/installato.txt"
  "$UV" cache clean --quiet 2>/dev/null   # i file scaricati non servono piu': libera spazio
fi

if [ "$SISTEMA" = "linux" ] && ! id -nG | grep -qwE "dialout|uucp"; then
  echo "[avviso] Per usare la porta USB del braccio il tuo utente deve stare nel gruppo 'dialout':"
  echo "         sudo usermod -aG dialout ${USER:-$(id -un)}     (poi esci e rientra nella sessione)"
fi

echo "Avvio RoboArm Studio..."
"$PY" app/roboarm_studio.py
CODICE=$?
if [ $CODICE -ne 0 ]; then echo "Il programma si è chiuso con un errore (vedi sopra)."; pausa; fi
exit $CODICE
