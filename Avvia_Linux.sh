#!/usr/bin/env bash
# RoboArm Studio — avvio su Linux (x86_64). Prima volta: prepara tutto nella cartella "ambiente".
BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$BASE/strumenti/avvia_comune.sh" linux
