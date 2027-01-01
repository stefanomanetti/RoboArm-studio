# Robot supportati

Il robot si sceglie in **Stato > Robot**. Il pannello si riapre con cinematica, limiti, utensili e modello 3D di quel braccio.

```
                 RoboArm Studio
     ┌──────────────────┬──────────┴──────────────┬─────────────────────────┐
 mechArm 270       Braccio 5+pinza          TinkerKit Braccio         Hiwonder MaxArm
 pymycobot, USB    PCA9685, USB o Wi-Fi     shield Braccio, USB       servo bus, USB o Wi-Fi
 6 giunti          5 giunti + pinza         5 giunti + pinza          3 giunti + rotazione ventosa
 legge la posa     NON legge la posa        NON legge la posa         legge la posa
```

---

## Elephant Robotics mechArm 270 M5

- Collegamento USB, libreria `pymycobot` (installata dal programma di avvio).
- Sullo schermo dell'M5: **Transponder > USB UART**, alimentatore collegato. Poi scegli la porta e Connetti.
- Driver della porta: CH9102/CH343 di WCH se la porta non compare.
- Utensili: pinza flessibile rossa, pinza adattiva, ventosa (pompa G5, valvola G2).
- Diagnostica: temperature e tensioni dei servi, con protezione termica.
- In `extra/ROS2` ci sono i file per ROS2 Jazzy + MoveIt in Docker (facoltativi).

---

## Braccio 5 servo + pinza su PCA9685

Kit in alluminio tipo "6 DOF" con servi MG996R: 5 servi muovono il braccio, il sesto è la pinza.

### Schede

| Scheda | Note |
|---|---|
| ESP32 (tutti) | USB o **Wi-Fi**; logica a 3,3 V |
| Arduino Uno R3, Mega, Nano | USB |
| Arduino Uno R4 Minima/WiFi | USB |
| Arduino 101 | USB; logica a 3,3 V |
| Arduino Uno Q | adattatore USB-seriale a **3,3 V** sui pin 0 (RX) e 1 (TX): lo STM32 non ha una USB propria |

### Collegamenti

```
 Scheda SDA ─────────── SDA  PCA9685        Uno/Nano: A4 · Mega: 20 · ESP32: 21
 Scheda SCL ─────────── SCL                 Uno/Nano: A5 · Mega: 21 · ESP32: 22
 Scheda 5V o 3V3 ────── VCC                 stessa tensione logica della scheda
 Scheda GND ──┬──────── GND
              │
 Alimentatore 5-6 V, almeno 5 A ── V+ / GND (morsetto)   ← MAI dal 5 V della scheda
                                     │
     canali 0 base · 1 spalla · 2 gomito · 3 polso · 4 ruota pinza · 5 pinza
```

### Messa in funzione
1. Carica `app/firmware/mecharm_pca9685/mecharm_pca9685.ino` con l'IDE Arduino (nessuna libreria da installare).
   Per il Wi-Fi dell'ESP32 scrivi nome e password della rete in cima al file; se li lasci vuoti crea la rete
   `RoboArm` (password `roboarm270`) e la porta nel pannello è `tcp://192.168.4.1:3333`.
2. Stato > Robot > **Braccio 5+pinza (PCA9685)**.
3. **Misure e limiti**: col calibro, tra i centri degli alberi dei servi.

```
        ┌─ polso → flangia
        │       ┌──────── avambraccio (gomito → polso) ────────┐
        ●══════════════════════════════════════════════════════● gomito
                                                               ║
                                                     braccio   ║ (spalla → gomito)
                                                               ║
                                                               ● spalla
                                                               │ base ruotante → spalla
                                                         ══════╧══════  piano → base ruotante
```

4. In SIMULAZIONE controlla che il braccio sullo schermo si muova come previsto.
5. Connetti, poi **Taratura servo**: per ogni giunto il cursore "Prova" muove solo quel servo; trova la posizione
   dello zero del modello e premi "→ zero". Se un servo gira al contrario metti verso = -1.
   La prima volta tieni una mano sull'interruttore dell'alimentatore.

**Angolo 0 del modello**: braccio dritto in alto, avambraccio orizzontale in avanti, polso in linea, pinza orizzontale.
**Angoli positivi**: base verso sinistra (antiorario visto dall'alto), spalla in avanti, gomito e polso verso il basso.

### Limiti
- I servi MG996R non dicono dove sono: Leggi posa, registrazione a mano e temperature non funzionano. Il pannello mostra la posizione comandata.
- Al primo comando dopo l'accensione ogni servo va dritto alla posizione chiesta: parti da una posa vicina a quella di riposo.
- Senza rotazione dell'avambraccio la pinza punta solo nel piano verticale del braccio (pick & place e disegno funzionano).
- Precisione di qualche millimetro (giochi meccanici del kit).

---

## Arduino TinkerKit Braccio

Stessa struttura del braccio 5+pinza, ma i servi si collegano allo **shield Braccio** montato sulla scheda Arduino (Uno R3, Uno R4, Mega).

```
 Arduino + shield Braccio
   pin 11 → M1 base           0-180°
   pin 10 → M2 spalla        15-165°
   pin  9 → M3 gomito         0-180°
   pin  5 → M4 polso su/giù   0-180°
   pin  6 → M5 ruota polso    0-180°
   pin  3 → M6 pinza         10° aperta … 73° chiusa
   pin 12 → accensione morbida dei servi
 alimentatore 5 V dello shield
```

### Messa in funzione
1. Carica `app/firmware/roboarm_braccio/roboarm_braccio.ino` con l'IDE Arduino (usa solo la libreria Servo, già presente).
   Con il vecchio shield "Arm Robot V1.6" metti `ACCENSIONE_MORBIDA` a `false` in cima al file.
2. Stato > Robot > **TinkerKit Braccio**.
3. **Misure e limiti**: le misure predefinite sono indicative (base 72 mm, braccio e avambraccio 125 mm ciascuno, polso 60 mm, pinza 130 mm): controllale col calibro.
4. **Taratura servo**: i valori di partenza seguono la libreria Braccio (tutti i servi a 90° = braccio dritto in alto).
   Controlla il verso di ogni giunto con il cursore "Prova".

### Modello 3D
Per ora il Braccio è disegnato con un modello parametrico in scala. Arduino ha pubblicato i file CAD ufficiali del Braccio:
quando saranno inseriti in `app/modelli/braccio`, il pannello userà il modello vero (vedi `modello_stl` in [PLUGIN_ROBOT.md](PLUGIN_ROBOT.md)).

### Note
- All'accensione i servi restano spenti; al primo movimento si accendono gradualmente in circa 6 secondi, già nella posa chiesta.
- I servi non dicono dove sono: Leggi posa e registrazione a mano non funzionano.
- Il polso arriva a ±90° dall'avambraccio: la pinza verticale verso il basso si ottiene solo con l'avambraccio orizzontale o inclinato in giù.
  Per prendere oggetti sul tavolo usa la pinza un po' inclinata.

---

## Hiwonder MaxArm

Braccio a leve con 3 servo bus HTS-35H (ID 1 base, 2 spalla, 3 gomito), servo PWM che ruota la ventosa, pompa e valvola.
Le leve tengono la ventosa **sempre verticale**: J5 segue da solo spalla e gomito.

### Messa in funzione
1. Carica `app/firmware/mecharm_maxarm/mecharm_maxarm.ino` con l'IDE Arduino (pacchetto **esp32**, scheda **ESP32 Dev Module**).
   Sostituisce il programma originale Hiwonder, che puoi rimettere con i loro file.
2. Accendi l'alimentatore 12 V del MaxArm.
3. Stato > Robot > **Hiwonder MaxArm**, poi Connetti: il pannello legge la posizione dai servi.
4. **Misure e limiti**: misura in verticale la distanza tra l'asse del polso e la punta della ventosa (predefinito 45 mm).
5. Verifica i limiti con calma: Sblocca servi, muovi a mano, Leggi posa.

### Pin (dai sorgenti Hiwonder)

| Funzione | GPIO |
|---|---|
| Bus servo TX / RX | 12 / 35 |
| Abilitazione TX / RX | 14 / 13 (il firmware rileva da solo il livello giusto all'avvio) |
| Servo ventosa | 15 |
| Pompa (M1) | 21, 19 |
| Valvola (M2) | 18, 5 |
| Pulsante K1 | 25 |
| I2C (sensori, visione) | SDA 17, SCL 16 |

### Note
- Misure delle leve dal firmware Hiwonder: L0 84,4 · L1 8,14 · L2 128,4 · L3 138 · L4 16,8 mm.
- I limiti dei giunti sono **provvisori**. Il firmware non manda comunque i servi bus oltre i limiti di sicurezza scritti in cima al file.
- Se la base gira al contrario rispetto alla vista 3D, cambia il verso di J1 nella taratura.
- Il modulo di visione AI del kit Advanced non è ancora collegato: usa la visione del pannello con una webcam USB.
