# Aggiungere un robot (plugin)

Ogni robot è un file JSON nella cartella `app/robot/`. Per aggiungerne uno **non serve toccare il codice**:

```
 1. copia il file del robot più simile     (es. app/robot/braccio_pca9685.json → app/robot/mio_braccio.json)
 2. cambia "tipo" (unico) e "nome"
 3. scrivi le tue misure, i limiti e i canali dei servo
 4. riavvia RoboArm Studio → Stato > Robot → il tuo braccio compare nell'elenco
```

Le chiavi che non scrivi vengono prese dal robot base con la stessa `cinematica`.

## Campi principali

| Campo | Significato |
|---|---|
| `tipo` | identificativo unico, senza spazi (es. `"mio_braccio"`) |
| `nome` | nome mostrato nel menu |
| `descrizione` | una riga di descrizione |
| `ordine` | posizione nel menu |
| `driver` | `"firmware"` (firmware RoboArm via USB o Wi-Fi) oppure `"pymycobot"` |
| `firmware` | cartella del firmware in `app/firmware` (`mecharm_pca9685`, `roboarm_braccio`, `mecharm_maxarm`) |
| `cinematica` | `"seriale_5assi"` (base, spalla, gomito, polso, rotazione pinza) · `"leve_maxarm"` (pallettizzatore a leve) · `"mecharm"` |
| `misure` | distanze tra gli assi in mm (vedi sotto) |
| `limiti` | `[min, max]` in gradi per J1…J6; `[0, 0]` = giunto assente |
| `servo` | per J1…J6: `canale`, `us_min`, `us_max`, `gradi`, `zero`, `verso` (e `somma` per i giunti mossi da leve) |
| `pinza` | `canale`, `us_aperta`, `us_chiusa` (`canale: -1` = nessuna pinza) |
| `tcp` | lunghezza dell'utensile in mm |
| `vel_max` | velocità massima dei servo al 100% (°/s) |
| `retroazione` | `true` se i servo dicono dove sono (servo bus) |
| `colori` | colori del modello 3D: `struttura`, `servo`, `etichetta`, `base`, `dettagli` (es. `"#c9ced6"`) |
| `modello_stl` | modello vero da file STL, uno o più per pezzo (vedi sotto); senza, il modello è parametrico |

### Misure per `seriale_5assi`

```
 base + spalla   = altezza dell'asse della spalla dal piano
 braccio         = spalla → gomito
 avambraccio     = gomito → polso
 polso           = polso → flangia della pinza
```

Angolo 0 di tutti i giunti: braccio dritto in alto, avambraccio orizzontale in avanti, polso in linea, pinza orizzontale.

### Esempio minimo

```json
{
  "tipo": "mio_braccio",
  "nome": "Il mio braccio",
  "cinematica": "seriale_5assi",
  "driver": "firmware",
  "firmware": "mecharm_pca9685",
  "misure": {"base": 60, "spalla": 20, "braccio": 100, "avambraccio": 100, "polso": 40},
  "tcp": 80
}
```

Dopo il riavvio: *Misure e limiti* e *Taratura servo* in Stato > Robot modificano il profilo; le modifiche vengono
salvate nelle impostazioni del pannello (il file JSON resta il punto di partenza).

## Modello 3D

Senza altre indicazioni RoboArm Studio **disegna il braccio dalle misure** (staffe, servo, base, pinza) in scala reale:
cambiando le misure in *Misure e limiti* il modello si ricostruisce. I colori si scelgono con `colori`.

Per usare il **modello vero**, metti gli STL in una cartella dentro `app/` e descrivili:

```json
"modello_stl": {
  "cartella": "modelli/mio_braccio",
  "unita": "mm",
  "pezzi": {
    "base":  [{"file": "base.stl", "posa": [0, 0, 0, 0, 0, 0], "colore": "#2b2c30"}],
    "link1": [{"file": "spalla.stl", "posa": [0, 0, -12, 0, 0, 0]}],
    "link2": [{"file": "braccio.stl", "posa": [0, 0, 0, 90, 0, 0]}]
  }
}
```

`posa` (mm e gradi) sposta e ruota il file nel sistema del pezzo: origine sull'asse del giunto, asse z lungo l'asse del giunto.
Se un file manca, si torna al modello parametrico.

Se il tuo braccio ha una meccanica che nessuna `cinematica` descrive, apri una segnalazione nelle *Issues*.
