# Protocollo dei firmware

I firmware `mecharm_pca9685`, `roboarm_braccio` e `mecharm_maxarm` ricevono righe di testo a **115200 baud** (USB) oppure via TCP
sulla porta **3333** (ESP32 in Wi-Fi). Ogni comando termina con un a-capo. Le righe che iniziano con `#` sono messaggi informativi.

Le tarature (angoli → impulsi) stanno sul PC: la scheda riceve solo valori e durate. Così il firmware è uguale per tutte le schede.

## Comandi comuni

| Comando | Risposta | Effetto |
|---|---|---|
| `V` | `MECHARM-PCA 1.0` / `MECHARM-BRACCIO 1.0` / `MECHARM-MAXARM 1.0` | versione |
| `F 50` | `OK` | frequenza PWM dei servi (PCA9685) |
| `M <ms> <ch>:<val> ...` | — | porta i canali ai valori indicati in `<ms>` millisecondi |
| `S` | — | ferma i servi dove sono |
| `R` | — | rilascia i servi (si muovono a mano) |
| `O <pin> <0/1>` | — | uscita digitale |
| `I <pin>` | `I <pin> <0/1>` | ingresso digitale con pull-up |

## PCA9685

- Canali 0-15, valori in microsecondi (400-2700).
- Movimento con partenza e arrivo morbidi, aggiornato 100 volte al secondo.
- All'accensione nessun servo riceve impulsi; il primo comando di un canale va diretto al valore.
- `?` → `OK <in movimento> <µs canale 0> … <µs canale 15>`.

Esempio:
```
M 600 0:1500 1:1720 2:1167 3:1944 4:1278
M 400 5:1900
O 7 1
```

## TinkerKit Braccio

- Canali 0-5 = M1-M6 sui pin 11, 10, 9, 5, 6, 3 dello shield; valori in µs (544-2400 come `Servo.write`).
- Limiti applicati dalla scheda: spalla 699-2245 µs (15-165°), pinza 647-1297 µs (10-73°).
- Al primo `M` i servi si accendono gradualmente tramite il pin 12 (circa 6 s). `R` li spegne.

## MaxArm

- Canali 1-3 = servo bus (passi 0-1000 = 240°), canale 4 = servo della ventosa (µs).
- `L` → riblocca i servo bus.
- `P` → `P 1:500 2:480 3:620` posizioni (−1 = servo che non risponde).
- `T` → `T 1:38 2:41 3:37` temperature °C.
- `U` → `U 1:11800 2:11750 3:11790` tensioni in mV.
- Pompa: `O 21 1` / `O 21 0`. Sfiato: `O 18 1`, poi `O 18 0`.
- Limiti di sicurezza in passi, applicati dalla scheda: ID1 100-900, ID2 300-700, ID3 470-900.

## Uso da Python senza pannello

```python
import sys
sys.path.insert(0, "app")
from roboarm import robot, driver

profilo = robot.profilo_predefinito("pca9685")   # oppure "braccio", "maxarm" o un tuo plugin
robot.applica_profilo(profilo)
braccio = driver.apri_robot(profilo, "COM5")     # oppure "tcp://192.168.4.1:3333"
braccio.send_angles([0, 20, 30, 0, 40, 0], 40)
print(braccio.get_angles())
```
