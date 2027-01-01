# Manuale di RoboArm Studio

Ideazione: Stefano Manetti

## Indice

1. [Avvio](#1-avvio)
2. [La finestra](#2-la-finestra)
3. [Muovere il braccio](#3-muovere-il-braccio)
4. [Utensili](#4-utensili)
5. [Il programma](#5-il-programma)
6. [La stazione](#6-la-stazione)
7. [Simulazione e verifica](#7-simulazione-e-verifica)
8. [Analisi: registro, grafici, resoconto](#8-analisi-registro-grafici-resoconto)
9. [Disegno da SVG, DXF o testo](#9-disegno-da-svg-dxf-o-testo)
10. [Visione con webcam](#10-visione-con-webcam)
11. [PLC](#11-plc)
12. [Modalità classe](#12-modalità-classe)
13. [Codice Python generato](#13-codice-python-generato)
14. [Sicurezza](#14-sicurezza)
15. [Problemi frequenti](#15-problemi-frequenti)

---

## 1. Avvio

```
 doppio clic su Avvia_* ──► primo avvio? ──sì──► uv scarica Python 3.12 e le librerie in "ambiente"
                                  │                         (internet, qualche minuto, ~1,3 GB)
                                  no
                                  ▼
                          si apre RoboArm Studio
```

| Sistema | File da aprire |
|---|---|
| Windows 10/11 | `Avvia_Windows.bat` |
| macOS (M1-M4 e Intel) | `Avvia_Mac.command` — la prima volta tasto destro > Apri > Apri |
| Linux x86_64 | `Avvia_Linux.sh` (oppure `bash Avvia_Linux.sh`) |

- Estrai sempre lo zip in una cartella: non avviare da dentro lo zip.
- Niente viene installato fuori dalla cartella. Per togliere tutto basta cancellarla.
- Se qualcosa si rovina, cancella solo la sottocartella `ambiente` e riavvia.
- Linux: per la porta USB l'utente deve stare nel gruppo `dialout` (`sudo usermod -aG dialout $USER`, poi esci e rientra).

Il robot si sceglie in **Stato > Robot**: la finestra si riapre subito con il modello 3D, i giunti, gli utensili e
l'area di lavoro di quel braccio (vedi [ROBOT.md](ROBOT.md)).

## 2. La finestra

```
┌──────────────────────────────────────────────────────────────────────────────────────┐
│ Porta · Connetti · SIMULAZIONE · Modalità prova · Velocità · STOP (barra spaziatrice) │
├────────────┬──────────────────────┬──────────────────────┬────────────────────────────┤
│ Giunti     │                      │                      │ Programma                  │
│ Cartesiano │   comandi della      │     vista 3D         │  elenco dei passi          │
│ Utensili   │   scheda scelta      │  (ruota col mouse)   │  + MoveJ / MoveL / MoveC   │
│ Stazione   │                      │                      │  + Altre istruzioni        │
│ I/O        │                      │                      │  Verifica · Riproduci      │
│ PLC        │                      │                      │  Apri / Salva              │
│ Visione    │                      │                      │                            │
│ Analisi    │                      │                      │                            │
│ Stato      │                      │                      │                            │
├────────────┴──────────────────────┴──────────────────────┴────────────────────────────┤
│ messaggi                                                                               │
└──────────────────────────────────────────────────────────────────────────────────────┘
```

**Vista 3D** — mouse sinistro ruota, destro o rotella zoom, centrale (o Maiusc + sinistro) sposta.
Colori: bianco = braccio (verde chiaro in simulazione), arancione trasparente = dove porterebbero i cursori,
blu = punti del programma, viola = percorso verificato e disegni, rosso = parte del braccio che tocca qualcosa.

**STOP**: pulsante rosso o **barra spaziatrice**, sempre attivo.

**Partenze e arrivi graduali** (spunta in alto, attiva di serie): ogni movimento parte e si ferma dolcemente, senza
accelerazioni brusche. Vale per Invia posa, Home, MoveJ, MoveL e MoveC, su tutti i robot e in simulazione.
La velocità massima resta quella scelta; il movimento dura circa il doppio. La verifica ne tiene conto nel tempo di ciclo.

**Modelli 3D**: il mechArm ha il modello vero; gli altri robot sono disegnati dalle loro misure, in scala reale, con
staffe, servo, basi e colori come nelle foto. Se correggi le misure in Stato > Robot > *Misure e limiti*, il modello 3D
e l'area di lavoro si ricostruiscono.

**Area di lavoro in scala**: il pavimento della vista 3D è una griglia in centimetri (linee ogni 5 cm, più marcate ogni 10),
con le quote lungo gli assi X e Y, un righello verticale e il cerchio della **portata massima**. Tutto viene calcolato dalle
misure del robot scelto e dall'utensile montato: se cambi robot o correggi le misure in "Misure e limiti", l'area si adatta.

## 3. Muovere il braccio

**Scheda Giunti**
- Cursori J1-J6 (i giunti che il robot non ha sono disattivati). I pulsanti − e + muovono subito del passo scelto.
- "Movimento in diretta": il braccio segue i cursori mentre li sposti.
- Invia posa, Home, Leggi posa, Cursori = reale.
- Sblocca servi / Blocca servi: per muovere il braccio a mano (solo robot con servi che dicono dove sono).
- **Punta fissa**: fissa la punta in un punto; muovendo un giunto gli altri si adattano e la punta resta ferma.
- **Registra percorso a mano**: sblocca i servi, muovi il braccio con le mani, il percorso diventa un passo del programma.

**Scheda Cartesiano**
- Sposta la punta in X, Y, Z (mm) e ruota l'utensile. Con la scheda aperta: frecce = X/Y, Pagina su/giù = Z.

## 4. Utensili

Scheda **Utensili**: scegli l'utensile montato (pinza, ventosa, penna). La lunghezza (TCP) dice dove si trova la punta.
- Pinza: valori di apertura e chiusura, prova.
- Ventosa: pin di pompa e valvola, livello attivo.
- **Calibrazione della punta**: porta la punta sullo stesso punto da 4-6 direzioni diverse; il pannello calcola la lunghezza vera.

Ogni passo del programma può comandare l'utensile all'arrivo: apri, chiudi, valore, aspira, rilascia.

## 5. Il programma

### Istruzioni

| Istruzione | Cosa fa |
|---|---|
| **📍 Memorizza posizione attuale** | un solo tasto: aggiunge un punto con la posizione in cui si trova il braccio (reale o simulato), come MoveJ o MoveL a scelta |
| **✎ Aggiorna punto selezionato** | sostituisce la posizione del passo selezionato con quella attuale (come il "ModPos" dei robot industriali) |
| **MoveJ** | va alla posa muovendo tutti i giunti insieme (il percorso della punta non è una retta) |
| **MoveL** | la punta va in **linea retta**; il punto è salvato in un frame (Mondo, Tavolo, ...) |
| **MoveC** | arco: premi MoveC sul punto di passaggio, poi di nuovo sul punto finale |
| Attesa | pausa in secondi |
| Utensile a braccio fermo | apri/chiudi/aspira senza muoversi |
| ◆ Etichetta | segnaposto a cui si può saltare |
| ↪ Salta | salto a un'etichetta: sempre, se un ingresso vale…, se un bit PLC vale…, finché un contatore è minore di… |
| # Contatore | azzera o incrementa un contatore |
| Attendi ingresso / Imposta uscita | I/O digitali della scheda del robot |
| Attendi / imposta bit PLC | scambio con il PLC (bit 8-15) |
| ✏ Disegno | percorso della penna da SVG, DXF o testo |
| 📷 Visione | cerca un pezzo di un colore e lo prende |
| Pallettizzazione | genera i passi per riempire una griglia di posti |

Il passo selezionato si modifica con **Modifica…** (doppio clic). Sotto l'elenco: utensile all'arrivo, pausa e velocità del passo.

### Esempio: ciclo di 3 pezzi

```
 Contatore pezzi = 0
 ◆ ciclo
 MoveL sopra pezzo → MoveL presa (chiudi) → MoveL su
 MoveC arco → MoveL posa (apri)
 Contatore pezzi + 1
 ↪ Salta a "ciclo" finché pezzi < 3
 MoveJ home
```

### Esecuzione
- **Riproduci** dall'inizio, **Da selezionata**, **Passo** (un passo alla volta), **Ripeti in loop**.
- **Modalità prova**: velocità massima 30% e conferma prima di ogni passo. Usala sempre per un programma nuovo.
- Se un MoveL non è possibile (fuori portata, singolarità) il passo diventa un MoveJ e compare un avviso.

### File
Apri/Salva usano file `.json` che contengono il programma **e la stazione**.

## 6. La stazione

Scheda **Stazione**: ciò che c'è intorno al braccio.

**Frame (sistemi di riferimento)**
- *Nuovo da 3 punti*: porta la punta sull'origine, su un punto dell'asse X e su un punto del piano. Comodo per fogli, pallet, tavoli inclinati.
- I nuovi MoveL/MoveC usano il frame scelto in "Frame per i nuovi target": spostando il frame si sposta tutto il lavoro.

**Oggetti**: cubi, cilindri, modelli STL, ostacoli fissi. Si possono prendere e posare in simulazione.

**Componenti virtuali**

| Componente | Funziona così |
|---|---|
| Nastro | si muove quando un'uscita (es. 26) vale 1 e trascina gli oggetti appoggiati |
| Sensore | l'ingresso indicato (es. 35) vale 1 quando un pezzo è nella sua zona |
| Generatore | crea un pezzo quando un'uscita passa a 1 (o ogni N secondi) |

"Esempio" carica una stazione pronta con tre cubi, contenitore, nastro, sensore e generatore.

## 7. Simulazione e verifica

**SIMULAZIONE** (casella in alto): il braccio reale non riceve comandi; si muove solo quello sullo schermo,
gli oggetti vengono presi e posati, il nastro gira, il sensore scatta. Se l'opzione è attiva, il programma si ferma
quando il braccio tocca qualcosa.

**Verifica programma** (senza muovere niente): per ogni passo controlla
- collisioni con tavolo, oggetti e con il braccio stesso (forme semplificate a capsule: tieni un margine);
- raggiungibilità, fine corsa, singolarità;
- zona di lavoro consentita (modalità classe);
- tempo di ciclo stimato.

I passi con errori diventano rossi, quelli con avvisi gialli. Nella vista 3D compare il percorso viola.

## 8. Analisi: registro, grafici, resoconto

Scheda **Analisi**
- **Zona raggiungibile**: nuvola di punti colorati dove la punta può arrivare con l'utensile attuale.
- **Posa attuale**: posizione della punta e avvisi (fine corsa, singolarità, contatti).
- **Registro**: durante l'esecuzione salva angoli e posizione ogni 0,12 s.
  - Grafici: angoli, velocità dei giunti, velocità e quota della punta.
  - Moviola: rivede il movimento nella vista 3D, avanti e indietro.
  - CSV: si apre in Excel (separatore `;`, virgola decimale).
- **Resoconto PDF**: elenco dei passi, esito della verifica, immagine della stazione e grafico dei giunti.

## 9. Disegno da SVG, DXF o testo

*+ Altre istruzioni > Disegno da file* oppure *Scritta*.
- Il disegno viene scalato nel rettangolo indicato e appoggiato sul frame scelto.
- SVG: linee, polilinee, poligoni, rettangoli, cerchi, ellissi, percorsi (curve comprese). DXF: LINE, CIRCLE, ARC, LWPOLYLINE, POLYLINE.
- Consiglio: crea un frame "Foglio" con 3 punti sul foglio vero e regola la quota della penna con prove leggere.

## 10. Visione con webcam

Scheda **Visione** (richiede OpenCV, installato dal programma di avvio).
1. Accendi la webcam e scegli un colore, oppure "Campiona colore" e clicca sul pezzo.
2. **Calibra (4 punti)**: clicca 4 segni sul tavolo nell'immagine e porta la punta sopra ognuno. Da quel momento le posizioni sono in mm nel sistema del robot. La webcam non deve più muoversi.
3. Nel programma: istruzione *Visione* (colore, quota di presa, avvicinamento, utensile).

In SIMULAZIONE senza webcam l'istruzione usa gli oggetti della stazione di quel colore.

## 11. PLC

Il pannello è un **server Modbus TCP**: il PLC avvia/ferma il programma e legge lo stato. Mappa completa in [PLC_MODBUS.md](PLC_MODBUS.md).

## 12. Modalità classe

Stato > Classe
- **Studente**: velocità massima 40%, modalità prova sempre attiva, bloccati calibrazioni, sblocco servi, PLC, zona di lavoro.
- **Docente**: si torna con il PIN (predefinito **1234**, cambialo con "PIN…").
- **Zona di lavoro**: parallelepipedo (mm) fuori dal quale la punta non può andare, né in esecuzione né in verifica.

## 13. Codice Python generato

"Mostra codice Python" crea un programma autonomo equivalente (pymycobot per il mechArm, il driver `roboarm.driver` per le altre braccia).
Va messo nella cartella `app` e si avvia con il Python di `ambiente`.

## 14. Sicurezza

- Prova sempre un programma nuovo in **SIMULAZIONE**, poi con **Modalità prova**.
- Tieni il braccio lontano da persone e oggetti fragili; la barra spaziatrice ferma tutto.
- La verifica usa forme semplificate: non sostituisce l'attenzione.
- mechArm: avviso a 55 °C, stop a 65 °C su un servo. MaxArm: temperatura e tensione lette dai servo bus.
- Braccia con PCA9685: servi alimentati SEMPRE da un alimentatore separato, mai dal 5 V della scheda.

## 15. Problemi frequenti

| Problema | Soluzione |
|---|---|
| "porta occupata" | chiudi altri programmi che usano la porta (IDE Arduino, myBlockly, ROS) |
| mechArm: nessuna risposta | sullo schermo M5 scegli Transponder > USB UART, alimentatore collegato |
| la porta non compare | driver CH9102/CH34x (Windows/macOS), gruppo dialout (Linux) |
| vista 3D grigia o lenta | Modello > "dettagliato" o "scheletro" (scheda video senza OpenGL adatto) |
| macOS blocca l'avvio | tasto destro > Apri; oppure Impostazioni > Privacy e sicurezza > Apri comunque |
| il primo avvio si interrompe | controlla internet, cancella `ambiente`, riavvia |
| MoveL diventa MoveJ | il percorso passa vicino a una singolarità o fuori portata: sposta i punti |
