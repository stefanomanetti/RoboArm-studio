# RoboArm Studio

### L'ambiente di sviluppo robotico accessibile

**Progetta, simula e programma una cella robotizzata come nell'industria, poi fai lavorare un braccio robotico vero, anche da poche decine di euro.**

*Ideazione: Stefano Manetti* · Windows · macOS (Apple Silicon e Intel) · Linux · tutto in italiano

![Le quattro braccia robotiche supportate, nella stessa cella di prova](docs/immagini/robot_supportati.png)

---

## In breve

Un braccio robotico in laboratorio di solito si programma in due modi: con istruzioni che lo muovono alla cieca, o con
software industriali costosi pensati per robot da decine di migliaia di euro. **RoboArm Studio sta nel mezzo.**
Ti dà gli strumenti e i concetti di un ambiente industriale (frame, utensile, MoveL, verifica fuori linea,
integrazione con un PLC) e li fa girare su braccia economiche da scuola o fai-da-te.

Prima di muovere il robot vero, **vedi tutto in 3D**: se il programma funziona, se il braccio ci arriva, se urta qualcosa e
quanto dura il ciclo. Poi premi un tasto e **lo stesso programma** fa lavorare il braccio sul tavolo.

<p align="center">
  <img src="docs/demo/demo_mecharm.gif" alt="mechArm 270: pick and place del cubo rosso nel contenitore, con MoveL e MoveC" width="720">
  <br><em>mechArm 270 in simulazione: prende il cubo rosso con MoveL, lo porta con un arco MoveC e lo posa nel contenitore.</em>
</p>

---

## Da un'idea al robot che lavora, in sei passi

```
 ┌──────────┐   ┌──────────┐   ┌───────────┐   ┌──────────┐   ┌─────────────┐   ┌──────────┐
 │ PROGETTA │──►│  SIMULA  │──►│ PROGRAMMA │──►│ VERIFICA │──►│ TRASFERISCI │──►│ MONITORA │
 │ la cella │   │ il robot │   │ MoveJ/L/C │   │ percorsi │   │ sul robot   │   │ I/O e    │
 │          │   │ in scala │   │ e logica  │   │ e urti   │   │ vero        │   │ sensori  │
 └──────────┘   └──────────┘   └───────────┘   └──────────┘   └─────────────┘   └──────────┘
```

### 🏭 1. Progetta la cella
Metti intorno al braccio tavoli, pezzi, contenitori e i tuoi modelli **STL**. Crea i sistemi di riferimento del lavoro
(**frame**) toccando tre punti col robot, come si fa con i robot industriali. Aggiungi **nastro trasportatore, sensore di
presenza e generatore di pezzi**: reagiscono alle uscite del programma come quelli veri.

### 🎮 2. Simula con le misure reali
Il braccio virtuale ha le **dimensioni del tuo robot**. Lavora in un'area 3D **in scala, con griglia in centimetri** e il
cerchio della portata massima. Se non conosci le misure ufficiali, le prendi col metro e le inserisci: il modello 3D e l'area
di lavoro si ricostruiscono. Puoi ruotare, avvicinare e guardare la cella da ogni lato.

### ✍️ 3. Programma come nell'industria
Porti il braccio nella posizione che vuoi e premi **📍 Memorizza posizione attuale**. Oppure scrivi i passi con
**MoveJ, MoveL e MoveC**, con punti nei frame di lavoro, utensile e velocità. Hai anche **etichette, salti condizionati,
contatori e attese sugli ingressi**, e in più **pallettizzazione** automatica, **disegno da file SVG e DXF** e prese guidate
dalla **webcam**. Con la spunta *Partenze e arrivi graduali* il braccio accelera e frena dolcemente, senza strappi.

### ✅ 4. Verifica prima di rischiare
Con un clic controlli tutto il programma: **urti** con tavolo, oggetti e con il braccio stesso, **punti fuori portata**,
**fine corsa**, **singolarità**, zona di lavoro consentita e **tempo di ciclo**. Il percorso verificato compare nella vista 3D
come una linea, e l'errore ti dice il passo e il motivo.

### 🔌 5. Trasferisci sul robot vero
Lo stesso programma gira sul braccio reale, via **USB o Wi-Fi**. La prima volta usi la **modalità prova**: velocità al 30% e
conferma a ogni passo. Poi vai a piena velocità. Se preferisci, generi uno **script Python autonomo** che funziona anche senza il pannello.

### 📡 6. Monitora e documenta
Vedi **braccio reale e virtuale sovrapposti** (gemello digitale), ingressi e uscite, temperature e tensioni dei servo
(dove il robot le fornisce). Un **PLC** può avviare e fermare il ciclo via **Modbus TCP** e leggere stato, passo e posizione.
Ogni movimento viene registrato: **grafici, moviola, CSV** e un **resoconto PDF** da consegnare.

![L'interfaccia: comandi dei giunti, vista 3D in scala e programma](docs/immagini/interfaccia.png)

---

## Guardalo all'opera

Tutte le demo sono registrate dentro RoboArm Studio, in simulazione, con lo stesso programma di pick & place adattato a ogni
braccio. Non sono montaggi.

| Braccio 5 servo + pinza su PCA9685 | Hiwonder MaxArm con ventosa |
|:---:|:---:|
| ![Braccio fai-da-te con servo MG996R e pinza in alluminio](docs/demo/demo_pca9685.gif) | ![MaxArm: prende il cubo blu con la ventosa](docs/demo/demo_maxarm.gif) |
| Servo MG996R, staffe in alluminio, pinza ad artiglio. ESP32 o Arduino. | Presa a ventosa, polso che resta orizzontale, USB o Wi-Fi. |

| TinkerKit Braccio | Verifica del programma |
|:---:|:---:|
| ![TinkerKit Braccio: pick and place con la pinza](docs/demo/demo_braccio.gif) | ![Verifica del programma: percorso, urti e tempo di ciclo](docs/immagini/analisi.png) |
| Shield ufficiale Arduino, partenza morbida dei servo. | Urti, portata, fine corsa e tempo di ciclo prima di muovere il braccio. |

| Integrazione PLC (Modbus TCP) | Taratura dei servo |
|:---:|:---:|
| ![Pannello PLC con la mappa dei registri Modbus](docs/immagini/plc.png) | ![Taratura dei servo per il braccio su PCA9685](docs/immagini/taratura_pca9685.png) |
| Avvio, stop e stato del ciclo da un PLC Siemens S7-1200/1500 o da ogni PLC Modbus TCP. | Canali, impulsi, zeri e versi dei servo, con prova dal vivo. |

---

## Perché è utile

- **Impari i concetti giusti.** Frame, utensile, MoveL, verifica fuori linea, segnali con il PLC: sono le stesse idee
  che si trovano sui robot industriali, qui su un braccio che sta sul banco.
- **Provi senza rompere niente.** Simulazione e verifica trovano gli errori prima che il braccio urti il tavolo o i servo
  forzino a fine corsa.
- **Un programma solo, dalla simulazione al robot.** Non devi riscrivere nulla: cambi interruttore e il braccio vero
  ripete quello che hai visto in 3D.
- **Costa poco.** Funziona con braccia economiche e schede che probabilmente hai già in laboratorio.
- **Non installi nulla.** Scarichi lo zip e avvii: il programma prepara da solo tutto ciò che gli serve.

## Per chi è

- **Scuole superiori e ITS**: automazione e robotica con concetti industriali e braccia da poche centinaia di euro.
- **Docenti**: la **modalità classe** ha un profilo studente con velocità limitata, funzioni critiche bloccate e zona di lavoro
  delimitata. I resoconti PDF documentano il lavoro di ogni studente.
- **Laboratori e maker**: un ambiente completo per braccia fai-da-te con ESP32 o Arduino, firmware compresi.

## Braccia robotiche supportate

| Robot | Modello 3D | Collegamento | Legge la posizione |
|---|---|---|---|
| Elephant Robotics **mechArm 270 M5** | reale (dal CAD del produttore) | USB | sì |
| **Braccia 5 servo + pinza** su **PCA9685** (ESP32, Arduino Uno R3/R4, Mega, Nano, 101, Uno Q) | parametrico in scala | USB o Wi-Fi | no (servo hobby) |
| Hiwonder **MaxArm** (firmware dedicato) | parametrico in scala | USB o Wi-Fi | sì |
| Arduino **TinkerKit Braccio** (shield ufficiale) | parametrico in scala | USB | no (servo hobby) |
| **Il tuo braccio**: basta un file JSON ([come si fa](docs/PLUGIN_ROBOT.md)) | parametrico o da STL | | |

Il modello **parametrico** si disegna dalle misure dei giunti: se le cambi, il 3D si aggiorna in scala reale.
Puoi anche caricare gli STL veri del tuo braccio.

<details>
<summary><strong>📋 Tutte le funzioni, una per una</strong></summary>

| Area | Cosa c'è |
|---|---|
| **Comandi** | giunti con cursori e pulsanti, coordinate cartesiane, movimento in diretta, home, lettura della posa, servi bloccati/sbloccati |
| **Insegnamento** | memorizza posizione attuale (MoveJ o MoveL), aggiorna punto, registrazione del percorso muovendo il braccio a mano |
| **Istruzioni** | MoveJ, MoveL, MoveC, attese, uscite digitali, ingressi, etichette, salti condizionati, contatori, cicli, segnali PLC |
| **Utensili** | pinza flessibile, pinza adattiva con apertura a valore, pinza ad artiglio, ventosa con pompa e valvola; punto di presa (TCP) calibrabile, punta fissa |
| **Movimento** | partenze e arrivi graduali (legge quintica), velocità per passo, compensazione del cedimento dei servo, controllo di temperature e tensioni con arresto se un servo è a rischio |
| **Stazione** | frame da 3 punti o da coordinate, cubi, cilindri, contenitori, modelli STL, prendi e posa, stazioni salvabili |
| **Componenti virtuali** | nastro trasportatore, sensore di presenza, generatore di pezzi, I/O virtuali |
| **Verifica** | urti (tavolo, oggetti, autourto), raggiungibilità, fine corsa, singolarità, zona di lavoro, tempo di ciclo |
| **Vista 3D** | modello fotorealistico o leggero, ombre, area di lavoro in scala in cm, cerchio della portata, nuvola dei punti raggiungibili |
| **Analisi** | registro dei movimenti, grafici dei giunti, moviola, esportazione CSV, resoconto PDF |
| **Produzione** | pallettizzazione, disegno da SVG e DXF, prese con la webcam (colori, calibrazione) |
| **PLC** | server Modbus TCP: avvio, stop, home, azzera cicli, stato, passo, posizione, bit di scambio |
| **Sicurezza** | modalità prova, STOP con la barra spaziatrice, zona di lavoro, profilo studente con PIN |
| **Robot** | profili JSON, misure e limiti modificabili, taratura dei servo, firmware per ESP32/Arduino/MaxArm/TinkerKit |
| **Esportazione** | script Python autonomo, programmi e stazioni in JSON |
| **Distribuzione** | zip per Windows, macOS e Linux; Python e librerie preparati in automatico al primo avvio, con autoriparazione |
| **Extra** | integrazione ROS 2 + MoveIt per il mechArm (cartella `extra/ROS2`) |

</details>

## Come iniziare

1. Dalla pagina **Releases** scarica lo zip del tuo sistema (Windows, Mac o Linux) ed estrailo.
2. Avvia `Avvia_Windows.bat`, `Avvia_Mac.command` (la prima volta: tasto destro > Apri) o `Avvia_Linux.sh`.
3. Al primo avvio il programma prepara da solo Python e le librerie nella sua cartella. Serve internet per qualche minuto (circa 1,3 GB).
4. Scegli il tuo robot, attiva **SIMULAZIONE**, in *Stazione* premi **Esempio** e prova subito un pick & place, anche senza braccio.

## Documentazione

- [Manuale d'uso](docs/MANUALE.md)
- [Braccia supportate: collegamenti, firmware, taratura](docs/ROBOT.md)
- [Aggiungere un robot con un file JSON](docs/PLUGIN_ROBOT.md)
- [Collegamento a un PLC (Modbus TCP)](docs/PLC_MODBUS.md)
- [Protocollo dei firmware](docs/PROTOCOLLO_FIRMWARE.md)
- [Architettura del software](docs/ARCHITETTURA.md)

## Come è fatto

Un motore cinematico unico per tutte le braccia, un'API comune per simulazione e hardware, un profilo JSON per ogni robot
e test automatici eseguiti a ogni modifica. I dettagli sono in [ARCHITETTURA.md](docs/ARCHITETTURA.md).

## Stato del progetto

Versione 1.3. Simulazione, verifica e programmi sono coperti da test automatici. I firmware per PCA9685, TinkerKit Braccio e
MaxArm sono stati provati con schede simulate, ma non ancora su hardware reale.
Prossimi passi: modello 3D reale del TinkerKit con i suoi utensili, collaudo guidato sul robot reale, linguaggio testuale
stile industriale, editor a blocchi e tutorial per la classe.

## Autore e diritti

Ideazione: **Stefano Manetti**.

© 2027 Stefano Manetti. Tutti i diritti riservati. Il codice non è rilasciato con una licenza open source: per riusarlo,
modificarlo o ridistribuirlo serve il permesso dell'autore.

## Crediti e licenze di terze parti

L'elenco completo, con i testi delle licenze, è in [licenze/TERZE_PARTI.md](licenze/TERZE_PARTI.md).

- Modello 3D del mechArm 270 ricavato dai file URDF di Elephant Robotics (licenza BSD-2-Clause).
- Misure del MaxArm dal firmware open source Hiwonder.
- Pin e limiti del TinkerKit Braccio dalla libreria Braccio di Arduino (il firmware è scritto da zero, senza usarla).
- Python gestito con [uv](https://github.com/astral-sh/uv) (Astral, licenza MIT/Apache-2.0).

I nomi dei prodotti citati sono marchi dei rispettivi proprietari. RoboArm Studio è un progetto indipendente e non è affiliato ai produttori.
