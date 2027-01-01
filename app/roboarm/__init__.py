"""RoboArm Studio — pacchetto principale.

Ideazione: Stefano Manetti

Struttura:
    cinematica   cinematica diretta/inversa, traiettorie, collisioni (solo libreria standard)
    robot        profili dei robot (plugin JSON in app/robot) e modelli 3D generati
    driver       API comune dei robot e driver hardware (pymycobot, firmware RoboArm)
    scena        stazione: frame, oggetti, componenti virtuali
    programma    istruzioni, esecutore, verifica offline, codice generato
    disegno      SVG/DXF/testo -> tratti
    plc          server Modbus TCP
    visione      webcam e riconoscimento colore
    vista3d      vista 3D (PyVista fotorealistica, matplotlib di riserva)
    gui_pro      schede aggiuntive della finestra
"""
import os

CARTELLA_APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VERSIONE = "1.3"
