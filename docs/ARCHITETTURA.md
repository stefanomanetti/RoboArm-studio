# Architettura di RoboArm Studio

```
 app/
 ├─ roboarm_studio.py        finestra principale (Tkinter)
 ├─ roboarm/                 il pacchetto
 │   ├─ cinematica.py        motore cinematico: diretta, inversa, MoveL/MoveC, collisioni, zona raggiungibile
 │   ├─ robot.py             profili dei robot (plugin JSON) e modelli 3D generati dalle misure
 │   ├─ driver.py            API comune dei robot + driver hardware (pymycobot, firmware RoboArm)
 │   ├─ scena.py             stazione: frame, oggetti, STL, nastro, sensore, generatore
 │   ├─ programma.py         istruzioni, esecutore, verifica offline, codice Python generato
 │   ├─ disegno.py           SVG / DXF / testo → tratti della penna
 │   ├─ plc.py               server Modbus TCP
 │   ├─ visione.py           webcam, riconoscimento colore, calibrazione
 │   ├─ vista3d.py           vista 3D fotorealistica (PyVista) e semplice (matplotlib)
 │   └─ gui_pro.py           schede Stazione, Analisi, PLC, Visione, Classe, Robot
 ├─ robot/*.json             un file per robot (plugin)
 └─ firmware/                firmware per le schede (PCA9685, TinkerKit Braccio, MaxArm)
 tests/                      test automatici (pytest), eseguiti da GitHub a ogni modifica
```

## Livelli

```
        Interfaccia (roboarm_studio.py, gui_pro.py, vista3d.py)
                              │
          ┌───────────────────┼────────────────────┐
     Simulatore          Esecutore e verifica     Stazione
     (vista3d)           (programma)              (scena)
          └───────────────────┼────────────────────┘
                              │
          API comune del robot (driver.RobotBase)
        muovi · leggi posa · utensile · I/O · stato
                              │
      ┌──────────────┬────────┴───────┬────────────────┐
  DriverMechArm   DriverFirmware (USB o Wi-Fi)    FirmwareFinto
  (pymycobot)     PCA9685 · Braccio · MaxArm      (test senza hardware)
                              │
        Motore cinematico (cinematica.py) ◄── profilo (robot.py + robot/*.json)
```

## Principi

- **Il motore cinematico non dipende da niente**: solo libreria standard di Python. Si può usare da solo, anche da script.
- **Un robot = un profilo**: catena dei giunti, limiti, taratura dei servo, utensili. Il codice non contiene `if robot == ...`:
  le differenze stanno nel campo `cinematica` (`mecharm`, `seriale_5assi`, `leve_maxarm`) e nel `driver`.
- **Stessa API per simulazione e hardware**: l'esecutore chiama gli stessi metodi; in simulazione risponde il braccio virtuale,
  altrimenti il driver. Il simulatore mostra insieme braccio reale e virtuale (gemello digitale).
- **Tarature sul PC, firmware semplici**: le schede ricevono solo impulsi e durate; lo stesso firmware va bene per molte schede.

## Limiti noti (da migliorare)

- Il motore cinematico usa variabili di modulo configurate da `robot.applica_profilo()`: un solo robot attivo per volta.
- La cinematica inversa è numerica (minimi quadrati smorzati): affidabile ma non garantisce la soluzione più vicina in ogni caso.
- Collisioni con forme semplificate (capsule per il braccio, scatole per gli oggetti).
- I movimenti non si raccordano (nessuna "zona" tra un punto e l'altro).
- La finestra principale è ancora grande (`roboarm_studio.py`): va divisa ulteriormente.

## Test

```
python -m pytest -q tests
```

Coprono: valori noti della cinematica per ogni robot (mechArm dal modello URDF, MaxArm dal firmware Hiwonder,
altezza del TinkerKit dalla scheda tecnica), andata e ritorno della cinematica inversa, MoveL rettilineo, MoveC,
collisioni, plugin JSON, driver con firmware simulato, stazione, verifica dei programmi, codice generato, Modbus.
