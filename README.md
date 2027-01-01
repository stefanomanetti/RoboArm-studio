# RoboArm Studio

**Ideazione: Stefano Manetti**

Pannello in italiano per programmare e simulare bracci robotici didattici, ispirato ai software industriali
(RoboDK, RobotStudio). Funziona su Windows, Linux e macOS (Apple Silicon e Intel) senza installare nulla prima.

![Stazione di esempio in simulazione](docs/immagini/stazione.png)

Robot supportati:

| Robot | Collegamento | Legge la posizione |
|---|---|---|
| Elephant Robotics **mechArm 270 M5** | USB (pymycobot) | sì |
| **Braccio 5 servo + pinza** su **PCA9685** (ESP32, Arduino Uno R3/R4, Mega, Nano, 101, Uno Q) | USB o Wi-Fi (ESP32) | no (servo hobby) |
| Arduino **TinkerKit Braccio** (shield Braccio ufficiale) | USB | no (servo hobby) |
| Hiwonder **MaxArm** (ESP32, servo bus) | USB o Wi-Fi | sì |

```
 RoboArm Studio (uguale per tutti i robot)
 programma · stazione · verifica · simulazione · PLC · visione · disegno · registro
                │
        scelta del robot (Stato > Robot)
     ┌──────────┬───────┴──────────┬─────────────────┐
 mechArm 270   braccio PCA9685    TinkerKit Braccio  MaxArm
 pymycobot     mecharm_pca9685    roboarm_braccio    mecharm_maxarm
```

## Avvio
1. Scarica lo zip del tuo sistema qui sotto (**RoboArm_Studio_Windows.zip**, **RoboArm_Studio_Mac.zip** o **RoboArm_Studio_Linux.zip**) ed estrailo in una cartella.
2. Estrai tutto e fai doppio clic su:
   - Windows: `Avvia_Windows.bat`
   - macOS: `Avvia_Mac.command` (la prima volta: tasto destro > Apri)
   - Linux: `Avvia_Linux.sh`

Al primo avvio il programma scarica Python 3.12 e le librerie nella sottocartella `ambiente` (serve internet,
circa 1,3 GB). Niente viene installato fuori dalla cartella. Se hai clonato il repository senza lo zip, al primo
avvio viene scaricato anche `uv`.

## Funzioni

- Movimento per giunti e cartesiano, punta fissa, utensili (pinza, ventosa), vista 3D fotorealistica
- Programmi con **MoveJ, MoveL, MoveC**, etichette, salti, contatori, attese, ingressi/uscite
- **Stazione**: frame di lavoro (da 3 punti), oggetti, modelli STL, nastro, sensore, generatore di pezzi
- **Verifica offline**: collisioni, raggiungibilità, fine corsa, singolarità, tempo di ciclo
- **Simulazione** completa (pick & place con gli oggetti della stazione)
- **PLC** via Modbus TCP (START/STOP/HOME, stato, angoli, bit di scambio)
- **Visione** con webcam: riconoscimento colore e calibrazione a 4 punti
- **Disegno** da SVG/DXF o testo
- Registro, grafici, moviola, CSV, **resoconto PDF**
- **Modalità classe**: profilo docente/studente con PIN, velocità limitata, zona di lavoro
- Generazione di un programma Python autonomo

## Documentazione

- [Manuale d'uso](docs/MANUALE.md)
- [Robot supportati: collegamenti, firmware, taratura](docs/ROBOT.md)
- [Collegamento a un PLC (Modbus TCP)](docs/PLC_MODBUS.md)
- [Protocollo dei firmware](docs/PROTOCOLLO_FIRMWARE.md)

| Verifica del programma | Hiwonder MaxArm |
|---|---|
| ![Analisi](docs/immagini/analisi.png) | ![MaxArm](docs/immagini/maxarm.png) |

## Firmware per le schede

In `app/firmware/` (si apre con l'IDE Arduino, nessuna libreria da installare):

- `mecharm_pca9685/` — bracci con servo su PCA9685: collegamenti per ogni scheda in cima al file
- `roboarm_braccio/` — TinkerKit Braccio con lo shield ufficiale (Uno, R4, Mega)
- `mecharm_maxarm/` — Hiwonder MaxArm: sostituisce il programma originale (ripristinabile con i file Hiwonder)

Dettagli in [docs/ROBOT.md](docs/ROBOT.md).

## Stato del progetto

Provato in simulazione e con schede simulate. I firmware per PCA9685, TinkerKit Braccio e MaxArm non sono ancora stati
provati su schede vere: segnala i problemi nelle Issues. I limiti dei giunti del MaxArm sono provvisori.

## Autore e diritti

Ideazione: **Stefano Manetti**.

© 2027 Stefano Manetti. Tutti i diritti riservati. Il codice è pubblico da consultare, ma non è rilasciato con
una licenza open source: per riusarlo, modificarlo o ridistribuirlo serve il permesso dell'autore.

## Crediti

- Modello 3D del mechArm 270 ricavato dai file URDF di Elephant Robotics (licenza BSD-2-Clause).
- Misure del MaxArm dal firmware open source Hiwonder.
- Pin e limiti del TinkerKit Braccio dalla libreria Braccio di Arduino (il firmware è scritto da zero, senza usarla).
- Python gestito con [uv](https://github.com/astral-sh/uv) (Astral, licenza MIT/Apache-2.0).
