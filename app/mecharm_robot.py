"""
Scelta del robot e braccio fai-da-te con servo su PCA9685 (ESP32, Arduino Uno R3/R4/Mega/Nano/101/Q).

Il pannello e' scritto per un braccio a 6 giunti. Un braccio "5 + pinza" (base, spalla, gomito, polso
su/giu', rotazione pinza) ha la stessa catena del mechArm con il giunto 4 (rotazione dell'avambraccio)
bloccato a 0: cosi' cinematica, verifica e programmi restano gli stessi.

BraccioPCA9685 si comporta come pymycobot.MechArm270 (solo i comandi usati dal pannello) e parla col
firmware mecharm_pca9685.ino via USB seriale o, con ESP32, via Wi-Fi (porta "tcp://indirizzo:3333").
Le tarature dei servo stanno qui sul PC: la scheda riceve solo microsecondi e durate.
"""
import copy
import math
import socket
import threading
import time

import mecharm_core as mcore

# ============================================================ profili
PROFILO_MECHARM = {"nome": "mechArm 270 M5", "tipo": "mecharm"}

PROFILO_PCA = {
    "nome": "Braccio 5+pinza (PCA9685)",
    "tipo": "pca9685",
    # misure in mm, tra gli assi dei giunti (vedi la finestra "Misure del braccio")
    "misure": {"base": 70.0, "spalla": 30.0, "braccio": 105.0, "avambraccio": 98.0, "polso": 30.0},
    # limiti in gradi del modello: 0 = braccio dritto in su, avambraccio orizzontale, polso in linea
    "limiti": [[-90, 90], [-80, 80], [-90, 80], [0, 0], [-90, 90], [-90, 90]],
    # per ogni giunto del modello (J1..J6): canale del PCA9685 (-1 = non presente) e taratura del servo
    "servo": [
        {"canale": 0, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 1, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 2, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": -1, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 3, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 4, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
    ],
    "pinza": {"canale": 5, "us_aperta": 1000, "us_chiusa": 1900},
    "tcp": 90,                    # mm dalla flangia del polso alla punta della pinza
    "vel_max": 90.0,              # gradi/s dei servo al 100% (gli MG996R fanno ~300°/s a vuoto: si resta prudenti)
    "frequenza": 50,
}


# Hiwonder MaxArm: 3 servo bus HTS-35H (ID 1 base, 2 spalla, 3 gomito con leve) + servo PWM che ruota la ventosa.
# Misure dei link dal firmware Hiwonder (L0..L4). I servo bus vanno da 0 a 1000 passi = 240°.
# Il gomito e' mosso da una leva: il suo servo segue l'angolo ASSOLUTO dell'avambraccio (somma J2+J3).
PROFILO_MAXARM = {
    "nome": "Hiwonder MaxArm",
    "tipo": "maxarm",
    "misure": {"base": 84.4, "offset_spalla": 8.14, "braccio": 128.4, "avambraccio": 138.0, "offset_polso": 16.8},
    # J2: 0 = braccio verticale, + in avanti · J3: 0 = avambraccio orizzontale, + verso il basso
    # limiti PROVVISORI (da verificare sul tuo braccio con cautela): J2 e J1 misurati da altri utenti,
    # l'avambraccio (J2+J3, angolo assoluto) non puo' salire oltre l'orizzontale: il firmware Hiwonder lo blocca a -7°
    "limiti": [[-90, 90], [-44, 44], [-10, 100], [0, 0], [-180, 180], [-80, 80]],
    "somma_23": [-7, 80],
    "servo": [
        {"canale": 1, "us_min": 0, "us_max": 1000, "gradi": 240, "zero": 120, "verso": -1},
        {"canale": 2, "us_min": 0, "us_max": 1000, "gradi": 240, "zero": 120, "verso": -1},
        {"canale": 3, "us_min": 0, "us_max": 1000, "gradi": 240, "zero": 120, "verso": 1, "somma": [1, 2]},
        {"canale": -1, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": -1, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 4, "us_min": 500, "us_max": 2500, "gradi": 180, "zero": 90, "verso": 1},
    ],
    "pinza": {"canale": -1, "us_aperta": 1500, "us_chiusa": 1500},
    "pompa": {"pin_pompa": 21, "pin_valvola": 18, "attivo_basso": False},
    "tcp": 45,                     # mm dall'asse del polso alla punta della ventosa (da misurare)
    "vel_max": 120.0,
    "retroazione": True,           # i servo bus dicono dove sono
    "frequenza": 50,
}


# TinkerKit Braccio di Arduino con lo shield ufficiale: stessa struttura del braccio 5+pinza, servo sui pin dello shield.
# Gradi dei servo come nella libreria Braccio (90 = braccio dritto in alto); impulsi come Servo.write (544-2400 µs).
# Le misure sono indicative: vanno controllate col calibro.
PROFILO_BRACCIO = {
    "nome": "TinkerKit Braccio",
    "tipo": "braccio",
    "misure": {"base": 50.0, "spalla": 22.0, "braccio": 125.0, "avambraccio": 125.0, "polso": 60.0},
    "limiti": [[-90, 90], [-75, 75], [-180, 0], [0, 0], [-90, 90], [-90, 90]],
    "servo": [
        {"canale": 0, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 1, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 90, "verso": -1},
        {"canale": 2, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 180, "verso": 1},
        {"canale": -1, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 3, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 90, "verso": 1},
        {"canale": 4, "us_min": 544, "us_max": 2400, "gradi": 180, "zero": 90, "verso": 1},
    ],
    "pinza": {"canale": 5, "us_aperta": 647, "us_chiusa": 1297},
    "tcp": 130,
    "vel_max": 60.0,
    "avvio_s": 6.0,            # lo shield accende i servo gradualmente al primo movimento
    "frequenza": 50,
}

TIPI_FAIDATE = ("pca9685", "maxarm", "braccio")


def profilo_predefinito(tipo="pca9685"):
    return copy.deepcopy({"pca9685": PROFILO_PCA, "maxarm": PROFILO_MAXARM, "braccio": PROFILO_BRACCIO}.get(tipo, PROFILO_MECHARM))


def completa_profilo(p):
    """Aggiunge le chiavi mancanti (file salvati da versioni precedenti)."""
    if not p or p.get("tipo") not in TIPI_FAIDATE:
        return copy.deepcopy(PROFILO_MECHARM)
    base = profilo_predefinito(p["tipo"])
    for k, v in base.items():
        if k not in p:
            p[k] = copy.deepcopy(v)
        elif isinstance(v, dict):
            for k2, v2 in v.items():
                p[k].setdefault(k2, v2)
    return p


def bloccati(p):
    return [j for j, (lo, hi) in enumerate(p.get("limiti", [])) if abs(hi - lo) < 1e-6] if p.get("tipo") in TIPI_FAIDATE else []


def urdf_maxarm(m):
    """Catena equivalente del MaxArm: le leve tengono la ventosa verticale (J5 = 90 - J2 - J3)."""
    mm = lambda k: float(m[k]) / 1000.0
    h = math.pi / 2
    return [((0, 0, mm("base")), (0, 0, 0)),
            ((mm("offset_spalla"), 0, 0), (-h, 0, 0)),
            ((0, -mm("braccio"), 0), (0, 0, 0)),
            ((mm("avambraccio"), 0, 0), (0, h, 0)),
            ((0, 0, 0), (0, -h, 0)),
            ((0, -mm("offset_polso"), 0), (-h, 0, -h))]   # a 0° la ventosa e' allineata col braccio


def urdf_da_misure(m):
    """Catena dei giunti (xyz in m, rpy in rad) con la stessa struttura del mechArm."""
    mm = lambda k: float(m[k]) / 1000.0
    h = math.pi / 2
    return [((0, 0, mm("base")), (0, 0, 0)),          # J1 base: asse verticale
            ((0, 0, mm("spalla")), (-h, 0, 0)),       # J2 spalla
            ((0, -mm("braccio"), 0), (0, 0, 0)),      # J3 gomito (braccio verticale a 0°)
            ((mm("avambraccio"), 0, 0), (0, h, 0)),   # J4 rotazione avambraccio (bloccata)
            ((0, 0, 0), (0, -h, 0)),                  # J5 polso su/giu'
            ((mm("polso"), 0, 0), (0, h, 0))]         # J6 rotazione pinza


_ORIGINALE = None


def applica_profilo(p):
    """Imposta il nucleo di calcolo sul robot scelto. Le liste sono modificate sul posto, cosi' i moduli
    che le hanno importate vedono i nuovi valori."""
    global _ORIGINALE
    if _ORIGINALE is None:
        _ORIGINALE = {"LIMITI": list(mcore.LIMITI), "URDF": list(mcore.URDF_GIUNTI), "NOMI": list(mcore.NOMI_GIUNTI),
                      "FLANGIA": mcore.FLANGIA_Z, "UT": copy.deepcopy(mcore.UTENSILI_MONTATI),
                      "RAGGI": dict(mcore.RAGGI_CAPSULE), "BASE": mcore.BASE_CAPSULA}
    o = _ORIGINALE
    if p.get("tipo") not in TIPI_FAIDATE:
        mcore.LIMITI[:] = o["LIMITI"]
        mcore.URDF_GIUNTI[:] = o["URDF"]
        mcore.NOMI_GIUNTI[:] = o["NOMI"]
        mcore.FLANGIA_Z = o["FLANGIA"]
        mcore.UTENSILI_MONTATI.clear()
        mcore.UTENSILI_MONTATI.update(copy.deepcopy(o["UT"]))
        mcore.RAGGI_CAPSULE.update(o["RAGGI"])
        mcore.BASE_CAPSULA = o["BASE"]
        mcore.GIUNTI_BLOCCATI[:] = []
        mcore.ACCOPPIAMENTO_J5 = None
        mcore.LIMITE_SOMMA_23 = None
        return
    if p.get("tipo") == "maxarm":
        mcore.LIMITI[:] = [tuple(x) for x in p["limiti"]]
        mcore.URDF_GIUNTI[:] = urdf_maxarm(p["misure"])
        mcore.NOMI_GIUNTI[:] = ["J1 base", "J2 spalla", "J3 gomito", "J4 (non presente)", "J5 (segue le leve)", "J6 ruota ventosa"]
        mcore.FLANGIA_Z = 0.0
        mcore.UTENSILI_MONTATI.clear()
        mcore.UTENSILI_MONTATI.update({
            "Ventosa MaxArm": {"tipo": "ventosa", "tcp": int(p.get("tcp", 45)), "pinza": None},
            "Penna": {"tipo": "nessuno", "tcp": int(p.get("tcp", 45)), "pinza": None},
            "Nessuno": {"tipo": "nessuno", "tcp": 0, "pinza": None}})
        mcore.RAGGI_CAPSULE.update({"spalla": 0.03, "braccio": 0.022, "avambraccio": 0.02, "polso": 0.02, "utensile": 0.012})
        mcore.BASE_CAPSULA = ("base", [0, 0, 0.0], [0, 0, float(p["misure"]["base"]) / 1000 - 0.01], 0.07)
        mcore.GIUNTI_BLOCCATI[:] = [3]
        mcore.ACCOPPIAMENTO_J5 = 90.0
        mcore.LIMITE_SOMMA_23 = tuple(p.get("somma_23", (-2, 54)))
        return
    mcore.LIMITI[:] = [tuple(x) for x in p["limiti"]]
    mcore.URDF_GIUNTI[:] = urdf_da_misure(p["misure"])
    mcore.NOMI_GIUNTI[:] = ["J1 base", "J2 spalla", "J3 gomito", "J4 (non presente)", "J5 polso", "J6 ruota pinza"]
    mcore.FLANGIA_Z = 0.0
    mcore.UTENSILI_MONTATI.clear()
    mcore.UTENSILI_MONTATI.update({
        ("Pinza Braccio" if p.get("tipo") == "braccio" else "Pinza del kit"):
            {"tipo": "pinza_ad", "tcp": int(p.get("tcp", 90)), "pinza": "Servo"},
        "Ventosa": {"tipo": "ventosa", "tcp": 60, "pinza": None},
        "Penna": {"tipo": "nessuno", "tcp": int(p.get("tcp", 90)), "pinza": None},
        "Nessuno": {"tipo": "nessuno", "tcp": 0, "pinza": None}})
    mcore.RAGGI_CAPSULE.update({"spalla": 0.035, "braccio": 0.028, "avambraccio": 0.026, "polso": 0.024, "utensile": 0.022})
    mcore.BASE_CAPSULA = ("base", [0, 0, 0.0], [0, 0, float(p["misure"]["base"]) / 1000], 0.055)
    mcore.GIUNTI_BLOCCATI[:] = bloccati(p)
    mcore.ACCOPPIAMENTO_J5 = None
    mcore.LIMITE_SOMMA_23 = None


# ============================================================ modello 3D generato dalle misure
def modello_hd(p):
    """Mesh dei 7 pezzi (base, link1..link6) nel sistema di ogni pezzo, come mecharm_270_hd.npz."""
    import numpy as np
    import pyvista as pv
    urdf = urdf_da_misure(p["misure"])
    m = {k: float(v) / 1000 for k, v in p["misure"].items()}
    nomi = ["base", "link1", "link2", "link3", "link4", "link5", "link6"]

    def trave(a, b, larg=0.034, spess=0.026):
        a, b = np.array(a, float), np.array(b, float)
        L = np.linalg.norm(b - a)
        if L < 1e-4:
            return None
        c = pv.Cube(center=(0, 0, 0), x_length=L, y_length=larg, z_length=spess).triangulate()
        d = (b - a) / L
        asse = np.cross([1, 0, 0], d)
        ang = math.degrees(math.acos(max(-1, min(1, d[0]))))
        if np.linalg.norm(asse) > 1e-6:
            c = c.rotate_vector(asse, ang, point=(0, 0, 0), inplace=False)
        elif d[0] < 0:
            c = c.rotate_z(180, inplace=False)
        return c.translate((a + b) / 2, inplace=False)

    def servo(centro=(0, 0, 0)):
        # MG996R: 40 x 20 x 37 mm, asse dell'albero lungo z del pezzo
        return pv.Cube(center=centro, x_length=0.040, y_length=0.020, z_length=0.037).triangulate()

    def mozzo(r=0.012, h=0.006, z=0.0):
        return pv.Cylinder(center=(0, 0, z), direction=(0, 0, 1), radius=r, height=h, resolution=32).triangulate()

    parti = {}
    parti["base"] = [pv.Cylinder(center=(0, 0, 0.004), direction=(0, 0, 1), radius=0.07, height=0.008, resolution=64).triangulate(),
                     pv.Cube(center=(0, 0, m["base"] / 2), x_length=0.075, y_length=0.075, z_length=max(0.01, m["base"] - 0.004)).triangulate()]
    # link1 (ruota con la base): servo della spalla con staffa
    parti["link1"] = [mozzo(0.03, 0.006, 0.003), servo((0.0, 0, m["spalla"])),
                      trave((0, 0, 0.004), (0, 0, m["spalla"]), 0.05, 0.004)]
    # link2: braccio dalla spalla al gomito, lungo -y del pezzo
    parti["link2"] = [trave((0, 0, 0.02), (0, -m["braccio"], 0.02), 0.03, 0.003),
                      trave((0, 0, -0.02), (0, -m["braccio"], -0.02), 0.03, 0.003), mozzo(0.014, 0.046)]
    # link3: avambraccio dal gomito al polso, lungo x del pezzo, con il servo del gomito
    parti["link3"] = [servo((0.0, 0, 0)), trave((0.02, 0, 0), (m["avambraccio"], 0, 0), 0.03, 0.022)]
    parti["link4"] = [mozzo(0.008, 0.01)]
    # link5: staffa del polso con il servo di rotazione della pinza
    parti["link5"] = [servo((m["polso"] * 0.5, 0, 0)), mozzo(0.013, 0.044)]
    parti["link6"] = [mozzo(0.012, 0.006, -0.003)]
    out = {}
    colori = {}
    for n in nomi:
        valide = [x for x in parti[n] if x is not None]
        mesh = pv.merge(valide).triangulate().clean()
        out[n + "_v"] = np.asarray(mesh.points, float)
        out[n + "_f"] = np.asarray(mesh.faces.reshape(-1, 4)[:, 1:], int)
    return out


def modello_hd_maxarm(p):
    import numpy as np
    import pyvista as pv
    m = {k: float(v) / 1000 for k, v in p["misure"].items()}

    def piastra(a, b, larg=0.026, spess=0.006, dz=0.0):
        a, b = np.array(a, float), np.array(b, float)
        L = np.linalg.norm(b - a)
        c = pv.Cube(center=(0, 0, 0), x_length=L, y_length=larg, z_length=spess).triangulate()
        d = (b - a) / L
        asse = np.cross([1, 0, 0], d)
        if np.linalg.norm(asse) > 1e-6:
            c = c.rotate_vector(asse, math.degrees(math.acos(max(-1, min(1, d[0])))), point=(0, 0, 0), inplace=False)
        elif d[0] < 0:
            c = c.rotate_z(180, inplace=False)
        return c.translate((a + b) / 2 + np.array([0, 0, dz]), inplace=False)

    def cil(r, h, z=0.0, direz=(0, 0, 1), centro=None):
        return pv.Cylinder(center=centro or (0, 0, z), direction=direz, radius=r, height=h, resolution=40).triangulate()

    parti = {
        "base": [cil(0.075, 0.012, 0.006), cil(0.055, m["base"] - 0.012, (m["base"] + 0.012) / 2 - 0.006)],
        "link1": [pv.Cube(center=(0.0, 0, 0.012), x_length=0.07, y_length=0.06, z_length=0.024).triangulate(),
                  pv.Cube(center=(m["offset_spalla"], 0, 0.0), x_length=0.03, y_length=0.05, z_length=0.04).triangulate()],
        "link2": [piastra((0, 0, 0), (0, -m["braccio"], 0), dz=0.022), piastra((0, 0, 0), (0, -m["braccio"], 0), dz=-0.022),
                  cil(0.012, 0.05)],
        "link3": [piastra((0, 0, 0), (m["avambraccio"], 0, 0), 0.02, 0.008, 0.012),
                  piastra((0, 0, 0), (m["avambraccio"], 0, 0), 0.012, 0.006, -0.012), cil(0.011, 0.034)],
        "link4": [cil(0.006, 0.02)],
        "link5": [pv.Cube(center=(0, -m["offset_polso"] / 2, 0), x_length=0.02, y_length=m["offset_polso"] + 0.02,
                          z_length=0.026).triangulate()],
        "link6": [cil(0.009, 0.02, 0.0)],
    }
    out = {}
    for n, lista in parti.items():
        mesh = pv.merge(lista).triangulate().clean()
        out[n + "_v"] = np.asarray(mesh.points, float)
        out[n + "_f"] = np.asarray(mesh.faces.reshape(-1, 4)[:, 1:], int)
    return out


# ============================================================ comunicazione col firmware
class _Collegamento:
    """Seriale USB o TCP (ESP32 in Wi-Fi). Righe di testo terminate da \\n."""

    def __init__(self, porta, baud=115200):
        self.tcp = None
        self.ser = None
        if porta.startswith("tcp://") or porta.count(".") == 3:
            host = porta.replace("tcp://", "")
            host, _, p = host.partition(":")
            self.tcp = socket.create_connection((host, int(p or 3333)), timeout=3)
            self.tcp.settimeout(0.5)
            self._buf = b""
        else:
            import serial
            self.ser = serial.Serial(porta, baud, timeout=0.5)
            time.sleep(2.0)        # Uno/Mega/Nano si riavviano all'apertura della porta
            self.ser.reset_input_buffer()

    def reset_input_buffer(self):
        if self.ser:
            self.ser.reset_input_buffer()
        else:
            self._buf = b""

    def scrivi(self, riga):
        dati = (riga + "\n").encode("ascii")
        if self.ser:
            self.ser.write(dati)
        else:
            self.tcp.sendall(dati)

    def leggi_riga(self, timeout=0.6):
        if self.ser:
            self.ser.timeout = timeout
            return self.ser.readline().decode("ascii", "replace").strip()
        t0 = time.time()
        while b"\n" not in self._buf and time.time() - t0 < timeout:
            try:
                d = self.tcp.recv(256)
                if not d:
                    break
                self._buf += d
            except socket.timeout:
                pass
        riga, _, self._buf = self._buf.partition(b"\n")
        return riga.decode("ascii", "replace").strip()

    def close(self):
        try:
            (self.ser or self.tcp).close()
        except Exception:
            pass


class BraccioPCA9685:
    """Stessi comandi di pymycobot.MechArm270 usati dal pannello, per un braccio con servo su PCA9685.

    I servo hobby non dicono dove sono: get_angles() restituisce la posizione comandata, stimata nel tempo
    in base alla velocita' (la scheda muove i servo con un profilo morbido della durata indicata).
    """

    def __init__(self, porta, profilo, collegamento=None):
        self.p = completa_profilo(copy.deepcopy(profilo))
        self.lock = threading.Lock()
        self.link = collegamento or _Collegamento(porta)
        self._serial_port = self.link
        self.versione = self._chiedi("V") or "?"
        if not self.versione.startswith("MECHARM-"):
            raise IOError(f"La scheda su {porta} non risponde col firmware mecharm_pca9685 (risposta: {self.versione!r}).\n"
                          "Carica mecharm_pca9685.ino con l'IDE Arduino e controlla la velocità 115200.")
        self._chiedi(f"F {int(self.p.get('frequenza', 50))}")
        self.da = [0.0] * 6
        self.a = [0.0] * 6
        self.t0, self.durata = 0.0, 0.0
        self.pinza = 50
        self.alimentato = False

    # ------------------------------------------------------------ conversioni
    def _angolo_servo(self, j, q):
        s = self.p["servo"][j]
        return sum(q[k] for k in s["somma"]) if s.get("somma") else q[j]

    def gradi_a_us(self, j, gradi_modello):
        s = self.p["servo"][j]
        servo_deg = s["zero"] + s["verso"] * gradi_modello
        servo_deg = max(0.0, min(float(s["gradi"]), servo_deg))
        return int(round(s["us_min"] + (s["us_max"] - s["us_min"]) * servo_deg / float(s["gradi"])))

    def _chiedi(self, cmd, attese=1):
        with self.lock:
            self.link.reset_input_buffer()
            self.link.scrivi(cmd)
            risposta = ""
            for _ in range(attese + 2):
                r = self.link.leggi_riga()
                if r and not r.startswith("#"):
                    risposta = r
                    break
            return risposta

    def _invia(self, cmd):
        with self.lock:
            self.link.scrivi(cmd)

    # ------------------------------------------------------------ movimenti
    def _attuale(self):
        if self.durata <= 0:
            return list(self.a)
        t = min(1.0, (time.time() - self.t0) / self.durata)
        s = t * t * (3 - 2 * t)      # stesso profilo morbido del firmware
        return [x + (y - x) * s for x, y in zip(self.da, self.a)]

    def send_angles(self, angoli, velocita=50, _async=False):
        q = [max(lo, min(hi, float(a))) for a, (lo, hi) in zip(angoli, mcore.LIMITI)]
        ora = self._attuale()
        gps = max(5.0, float(self.p.get("vel_max", 90)) * max(1, min(100, int(velocita))) / 100.0)
        dur = max(0.04, max(abs(x - y) for x, y in zip(q, ora)) / gps)
        if _async:                       # punti fitti di un percorso: niente rampa, il passo e' gia' piccolo
            dur = max(0.03, dur)
        if mcore.LIMITE_SOMMA_23:
            lo, hi = mcore.LIMITE_SOMMA_23
            q[2] = max(lo - q[1], min(hi - q[1], q[2]))
        if not self.alimentato and self.p.get("avvio_s"):
            dur += float(self.p["avvio_s"])       # accensione morbida dello shield prima del primo movimento
        parti = [f"{s['canale']}:{self.gradi_a_us(j, self._angolo_servo(j, q))}"
                 for j, s in enumerate(self.p["servo"]) if s["canale"] >= 0]
        self._invia(f"M {int(dur * 1000)} " + " ".join(parti))
        self.da, self.a, self.t0, self.durata = ora, q, time.time(), dur
        self.alimentato = True
        return 1

    def send_angle(self, giunto, gradi, velocita=50):
        q = self._attuale()
        q[int(giunto) - 1] = float(gradi)
        return self.send_angles(q, velocita)

    def get_angles(self):
        q = self._attuale()
        if self.p.get("retroazione"):
            letti = self._leggi_posizioni()
            if letti:
                q = letti
        return [round(x, 2) for x in q]

    def _leggi_posizioni(self):
        """Servo bus: legge le posizioni vere e le converte in angoli del modello."""
        r = self._chiedi("P").split()
        if len(r) < 2 or r[0] != "P":
            return None
        try:
            valori = {int(k): float(v) for k, v in (x.split(":") for x in r[1:])}
        except ValueError:
            return None
        q = list(self._attuale())
        servo_deg = {}
        for j, s in enumerate(self.p["servo"]):
            v = valori.get(s["canale"])
            if v is None or v < 0:
                continue
            servo_deg[j] = (v - s["us_min"]) * s["gradi"] / float(s["us_max"] - s["us_min"])
        for j in sorted(servo_deg):           # prima i giunti semplici, poi quelli che sommano
            s = self.p["servo"][j]
            a = (servo_deg[j] - s["zero"]) / s["verso"]
            if s.get("somma"):
                a -= sum(q[k] for k in s["somma"] if k != j)
            q[j] = a
        if mcore.ACCOPPIAMENTO_J5 is not None:
            q[4] = mcore.ACCOPPIAMENTO_J5 - q[1] - q[2]
        return q

    def is_moving(self):
        return 1 if self.durata > 0 and time.time() - self.t0 < self.durata else 0

    def stop(self):
        q = self._attuale()
        self._invia("S")
        self.da = self.a = q
        self.durata = 0.0
        return 1

    # coordinate come il firmware del mechArm: x y z (mm) rx ry rz (gradi) della flangia
    def get_coords(self):
        P, R = mcore.posa_tcp(self._attuale(), 0)
        rx, ry, rz = mcore.rpy_da_rot(R)
        return [round(P[0] * 1000, 1), round(P[1] * 1000, 1), round(P[2] * 1000, 1), round(rx, 1), round(ry, 1), round(rz, 1)]

    def send_coords(self, coords, velocita=50, modo=0, _async=False):
        P = [c / 1000.0 for c in coords[:3]]
        R = mcore.rot_da_rpy(*coords[3:6])
        q, ok = mcore.ik_posa(self._attuale(), P, R, 0)
        if not ok:
            return -1
        return self.send_angles(q, velocita, _async)

    # ------------------------------------------------------------ pinza, I/O, servi
    def set_gripper_value(self, valore, velocita=50, tipo=None):
        pz = self.p["pinza"]
        if pz.get("canale", -1) < 0:
            return -1
        v = max(0, min(100, int(valore)))
        us = int(pz["us_chiusa"] + (pz["us_aperta"] - pz["us_chiusa"]) * v / 100.0)
        dur = 0.1 + 0.8 * (100 - max(1, min(100, int(velocita)))) / 100.0
        self._invia(f"M {int(dur * 1000)} {pz['canale']}:{us}")
        self.pinza = v
        return 1

    def set_gripper_state(self, stato, velocita=50, tipo=None):
        return self.set_gripper_value(100 if int(stato) == 0 else 0, velocita)

    def get_gripper_value(self, tipo=None):
        return self.pinza

    def set_basic_output(self, pin, valore):
        self._invia(f"O {int(pin)} {int(valore)}")
        return 1

    set_digital_output = set_basic_output

    def get_basic_input(self, pin):
        r = self._chiedi(f"I {int(pin)}")
        try:
            return int(r.split()[-1])
        except (ValueError, IndexError):
            return -1

    get_digital_input = get_basic_input

    def release_all_servos(self):
        self._invia("R")
        self.alimentato = False
        return 1

    def power_on(self):
        if self.p.get("retroazione"):
            letti = self._leggi_posizioni()      # riparte da dove l'hai lasciato con le mani
            if letti:
                self.da = self.a = letti
                self.durata = 0.0
            self._invia("L")
        self.send_angles(self._attuale(), 30)
        return 1

    focus_all_servos = power_on

    def is_power_on(self):
        return 1 if self.alimentato else 0

    def get_system_version(self):
        return self.versione

    # comandi del mechArm che qui non esistono: risposte neutre
    def _per_giunto(self, cmd, scala=1.0):
        if not self.p.get("retroazione"):
            return None
        r = self._chiedi(cmd).split()
        if len(r) < 2 or r[0] != cmd:
            return None
        valori = {}
        for x in r[1:]:
            k, _, v = x.partition(":")
            try:
                valori[int(k)] = round(float(v) * scala, 1)
            except ValueError:
                pass
        return [valori.get(s["canale"]) if s["canale"] in valori else None for s in self.p["servo"]]

    def get_servo_temps(self):
        return self._per_giunto("T")

    def get_servo_voltages(self):
        return self._per_giunto("U", 0.001)

    def get_servo_status(self):
        return None

    def get_error_information(self):
        return 0

    def set_color(self, *a):
        return 1

    def set_fresh_mode(self, *a):
        return 1

    def __getattr__(self, nome):          # qualsiasi altro comando pymycobot: nessun effetto
        if nome.startswith("_"):
            raise AttributeError(nome)
        return lambda *a, **k: None

    def close(self):
        self.link.close()


# ============================================================ firmware simulato (per le prove senza scheda)
class FirmwareFinto:
    """Si comporta come mecharm_pca9685.ino: utile per provare il collegamento senza hardware."""

    def __init__(self):
        self.us = {}
        self.uscite = {}
        self.ingressi = {}
        self.righe = []
        self.comandi = []

    def reset_input_buffer(self):
        self.righe.clear()

    def scrivi(self, riga):
        self.comandi.append(riga)
        p = riga.split()
        c = p[0]
        if c == "V":
            self.righe.append("MECHARM-PCA 1.0 finto")
        elif c == "F":
            self.righe.append("OK")
        elif c == "M":
            for x in p[2:]:
                ch, us = x.split(":")
                self.us[int(ch)] = int(us)
        elif c == "O":
            self.uscite[int(p[1])] = int(p[2])
        elif c == "I":
            self.righe.append(f"I {p[1]} {self.ingressi.get(int(p[1]), 0)}")
        elif c == "R":
            self.us.clear()
        elif c == "P":
            self.righe.append("P " + " ".join(f"{k}:{v}" for k, v in sorted(self.us.items()) if k in (1, 2, 3)))
        elif c == "T":
            self.righe.append("T 1:41 2:44 3:39")
        elif c == "U":
            self.righe.append("U 1:11800 2:11750 3:11790")

    def leggi_riga(self, timeout=0.6):
        return self.righe.pop(0) if self.righe else ""

    def close(self):
        pass
