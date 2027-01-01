# Collegamento a un PLC (Modbus TCP)

RoboArm Studio fa da **server** Modbus TCP; il PLC è il **client**.

```
 PLC (client) ──── rete Ethernet ────► PC con RoboArm Studio (server, porta 1502)
   scrive coil e holding register        legge discrete input e input register
```

Avvio: scheda **PLC**, scegli la porta (consigliata 1502), *Avvia server*. Il pannello mostra l'IP del PC.
La porta 502 è quella standard ma su Linux/macOS richiede i permessi di amministratore.
Consenti l'app nel firewall di Windows alla prima richiesta.

## Mappa

Indirizzi a partire da 0. Nella notazione classica aggiungi 1 (coil 00001…, discrete 10001…, input register 30001…, holding 40001…).

### Coil (il PLC scrive)

| Indirizzo | Funzione |
|---|---|
| 0 | START (fronte di salita): avvia il programma dall'inizio |
| 1 | STOP |
| 2 | HOME |
| 3 | azzera il contatore dei cicli |
| 8-15 | bit letti dall'istruzione *Attendi bit PLC* |

### Discrete input (il PLC legge)

| Indirizzo | Significato |
|---|---|
| 0 | PRONTO |
| 1 | IN ESECUZIONE |
| 2 | FINE CICLO (impulso di 1 s) |
| 3 | ERRORE / protezione |
| 4 | SIMULAZIONE attiva |
| 8-15 | bit scritti dall'istruzione *Imposta bit PLC* |

### Holding register (il PLC scrive)

| Indirizzo | Significato |
|---|---|
| 0 | velocità % (0 = non cambia) |

### Input register (il PLC legge)

| Indirizzo | Significato |
|---|---|
| 0 | passo corrente (0 = fermo) |
| 1 | cicli completati |
| 2-7 | giunti J1-J6 in decimi di grado (con segno) |
| 8-10 | punta X, Y, Z in decimi di mm (con segno) |

## Siemens S7-1200 / S7-1500 (TIA Portal)

- Blocco **MB_CLIENT**: IP del PC, porta scelta, `MB_MODE` 0 = lettura, 1 = scrittura.
- Esempio di avvio: impulso su coil 0 (`MB_DATA_ADDR` 1, `MB_MODE` 1); poi lettura dei discrete input 0-4 (`MB_DATA_ADDR` 10001).
- Interblocco tipico: il PLC dà START solo con PRONTO = 1 e attende FINE CICLO prima del pezzo successivo.

## Prova senza PLC

Un qualsiasi client Modbus TCP (es. *Modbus Poll*, *QModMaster*) sul PC stesso con IP 127.0.0.1.
