# Componenti di terze parti

RoboArm Studio è scritto da zero. Usa questi componenti di altri autori, ciascuno con la propria licenza.

## Inclusi nei file distribuiti

| Componente | Dove | Licenza | Testo |
|---|---|---|---|
| Modello 3D del mechArm 270 (dai file URDF di Elephant Robotics, mesh ridotte) | `app/mecharm_270_modello.json`, `app/mecharm_270_hd.npz` | BSD 2-Clause, © 2020 Elephant Robotics | [mecharm_270_modello_3D-BSD-2-Clause.txt](mecharm_270_modello_3D-BSD-2-Clause.txt) |
| uv (gestore di Python, Astral) | `strumenti/*/uv` negli zip della Release | MIT oppure Apache-2.0 | [uv-LICENSE-MIT.txt](uv-LICENSE-MIT.txt), [uv-LICENSE-APACHE.txt](uv-LICENSE-APACHE.txt) |

## Scaricati al primo avvio (non contenuti nel repository)

| Libreria | Uso | Licenza |
|---|---|---|
| Python 3.12 (build standalone) | interprete | PSF License |
| pymycobot (Elephant Robotics) | comunicazione con il mechArm | MIT |
| pyserial | porte seriali | BSD-3-Clause |
| NumPy | calcolo numerico | BSD-3-Clause |
| Matplotlib | grafici, vista 3D semplice | licenza Matplotlib (stile PSF/BSD) |
| PyVista, VTK | vista 3D fotorealistica | MIT, BSD-3-Clause |
| Pillow | immagini | MIT-CMU |
| OpenCV (opencv-python) | visione | Apache-2.0 |

## Dati tecnici usati come riferimento (nessun codice copiato)

- Misure delle leve e pin del MaxArm: documentazione e firmware open source Hiwonder.
- Pin dei servo e limiti del TinkerKit Braccio: libreria Braccio di Arduino (LGPL-2.1). Il firmware `roboarm_braccio` è scritto da zero e non usa né include la libreria.
- Protocollo dei servo bus Hiwonder/LewanSoul: documentazione pubblica del protocollo.

## Marchi

mechArm ed Elephant Robotics, Arduino e TinkerKit, Hiwonder e MaxArm, ESP32 ed Espressif, e gli altri nomi di prodotti citati
sono marchi dei rispettivi proprietari. RoboArm Studio è un progetto indipendente, non affiliato né approvato da questi produttori.
I nomi servono solo a indicare con quali prodotti funziona.
