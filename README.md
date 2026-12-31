## RoboArm Studio 1.0

Il primo rilascio di **RoboArm Studio**, il pannello in italiano per programmare, simulare e verificare braccia robotiche didattiche, pensato per la scuola e il laboratorio.

**Ideazione: Stefano Manetti**

### Come si usa
1. Scarica **RoboArm_Studio.zip** qui sotto ed estrailo in una cartella.
2. Avvia il file del tuo sistema:
   - Windows → `Avvia_Windows.bat`
   - macOS (Apple Silicon e Intel) → `Avvia_Mac.command` (la prima volta: tasto destro > Apri)
   - Linux → `Avvia_Linux.sh`
3. Al primo avvio il programma prepara da solo Python e le librerie nella cartella (serve internet per qualche minuto). Non c'è niente da installare prima e niente finisce fuori dalla cartella.

### Braccia robotiche supportate
- Elephant Robotics **mechArm 270 M5**
- Arduino **TinkerKit Braccio** con lo shield ufficiale
- Hiwonder **MaxArm**, con un firmware dedicato (lettura di posizione, temperatura e tensione dei servo)
- Braccia **5 servo + pinza** su **PCA9685** con ESP32 o Arduino (Uno R3/R4, Mega, Nano, 101, Uno Q)

### Cosa puoi fare
- Programmi con **MoveJ, MoveL e MoveC**, etichette, salti, contatori, ingressi e uscite
- **Stazione 3D**: frame di lavoro, oggetti e modelli STL, nastro, sensore e generatore di pezzi
- **Simulazione** completa e **verifica** di collisioni, raggiungibilità e tempo di ciclo prima di muovere il braccio
- **PLC** via Modbus TCP, **visione** con webcam, **disegno** da SVG/DXF
- Registro, grafici, moviola, CSV e **resoconto PDF**
- **Modalità classe** con profilo docente/studente

### Da sapere
I firmware per TinkerKit Braccio, MaxArm e PCA9685 sono stati provati in simulazione ma non ancora su schede vere. Se trovi un problema, apri una segnalazione nella scheda *Issues*.

Documentazione completa nella cartella `docs` del repository.
