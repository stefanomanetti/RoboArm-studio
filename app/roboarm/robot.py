"""
Profili dei robot di RoboArm Studio (plugin) e modelli 3D generati dalle misure.

Ogni robot e' descritto da un file JSON nella cartella app/robot (vedi docs/PLUGIN_ROBOT.md):
    tipo        identificativo unico (es. "maxarm")
    driver      "pymycobot" (mechArm) oppure "firmware" (firmware RoboArm via USB o Wi-Fi)
    cinematica  "mecharm" | "seriale_5assi" | "leve_maxarm"
    misure, limiti, servo, pinza, tcp ...

applica_profilo() configura il motore cinematico sul robot scelto. Per semplicita' il motore usa variabili
di modulo (una sola configurazione attiva alla volta): il pannello gestisce un robot per volta.
"""
import copy
import glob
import json
import math
import os

from . import CARTELLA_APP
from . import cinematica as mcore

CARTELLA_PROFILI = os.path.join(CARTELLA_APP, "robot")

# ============================================================ profili
PROFILO_MECHARM = {"nome": "mechArm 270 M5", "tipo": "mecharm", "driver": "pymycobot", "cinematica": "mecharm", "ordine": 1,
                   "descrizione": "Elephant Robotics mechArm 270 M5, 6 giunti, collegato via USB con pymycobot."}

PROFILO_PCA = {
    "nome": "Braccio 5+pinza (PCA9685)",
    "tipo": "pca9685",
    "driver": "firmware", "cinematica": "seriale_5assi", "firmware": "mecharm_pca9685", "ordine": 2,
    "descrizione": "Braccio con 5 servo + pinza su PCA9685 (ESP32 o Arduino), USB o Wi-Fi.",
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
    "driver": "firmware", "cinematica": "leve_maxarm", "firmware": "mecharm_maxarm", "ordine": 4,
    "descrizione": "Hiwonder MaxArm con firmware RoboArm: servo bus con lettura della posizione, ventosa.",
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
    "driver": "firmware", "cinematica": "seriale_5assi", "firmware": "roboarm_braccio", "ordine": 3,
    "descrizione": "Arduino TinkerKit Braccio con lo shield ufficiale (Uno, R4, Mega).",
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

INCORPORATI = {p["tipo"]: p for p in (PROFILO_MECHARM, PROFILO_PCA, PROFILO_BRACCIO, PROFILO_MAXARM)}
BASE_PER_CINEMATICA = {"mecharm": PROFILO_MECHARM, "seriale_5assi": PROFILO_PCA, "leve_maxarm": PROFILO_MAXARM}
_PROFILI = None


def carica_profili(cartella=None, ricarica=False):
    """Profili disponibili: quelli incorporati, sostituiti o ampliati dai file JSON della cartella robot/.
    Un file con un "tipo" nuovo aggiunge un robot (plugin)."""
    global _PROFILI
    if _PROFILI is not None and not ricarica and cartella is None:
        return _PROFILI
    profili = {k: copy.deepcopy(v) for k, v in INCORPORATI.items()}
    for f in sorted(glob.glob(os.path.join(cartella or CARTELLA_PROFILI, "*.json"))):
        try:
            with open(f, encoding="utf-8") as fh:
                p = json.load(fh)
            if not isinstance(p, dict) or "tipo" not in p or p.get("cinematica") not in BASE_PER_CINEMATICA:
                print(f"profilo ignorato (manca 'tipo' o 'cinematica' valida): {f}")
                continue
            p["_file"] = os.path.basename(f)
            profili[p["tipo"]] = _completa(p)
        except (OSError, ValueError) as e:
            print(f"profilo non valido {f}: {e}")
    if cartella is None:
        _PROFILI = profili
    return profili


def elenco_robot():
    """[(tipo, nome)] in ordine, per il menu Stato > Robot."""
    return [(k, p["nome"]) for k, p in sorted(carica_profili().items(), key=lambda kv: (kv[1].get("ordine", 99), kv[1]["nome"]))]


def profilo_predefinito(tipo="pca9685"):
    return copy.deepcopy(carica_profili().get(tipo, PROFILO_MECHARM))


def e_faidate(p):
    """True per i robot con firmware RoboArm (tutti tranne il mechArm)."""
    return bool(p) and p.get("driver", "firmware") == "firmware" and p.get("cinematica") != "mecharm"


def _completa(p):
    base = copy.deepcopy(INCORPORATI.get(p["tipo"]) or BASE_PER_CINEMATICA.get(p.get("cinematica"), PROFILO_PCA))
    for k, v in base.items():
        if k not in p:
            p[k] = copy.deepcopy(v)
        elif isinstance(v, dict) and isinstance(p[k], dict):
            for k2, v2 in v.items():
                p[k].setdefault(k2, v2)
    return p


def completa_profilo(p):
    """Aggiunge le chiavi mancanti (file salvati da versioni precedenti)."""
    if not p or not e_faidate(_completa(dict(p)) if p.get("tipo") else p):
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
    return [j for j, (lo, hi) in enumerate(p.get("limiti", [])) if abs(hi - lo) < 1e-6] if e_faidate(p) else []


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
    if not e_faidate(p):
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
    if p.get("cinematica") == "leve_maxarm":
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
            {"tipo": "artiglio", "tcp": int(p.get("tcp", 90)), "pinza": "Servo"},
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


def modello_3d(p):
    """Mesh dei 7 pezzi del robot. mechArm: modello vero dal file. TinkerKit Braccio: modello vero se in
    app/modelli/braccio ci sono gli STL ufficiali, altrimenti parametrico. Gli altri: parametrici in scala reale."""
    from . import modelli3d
    if p.get("modello_stl"):
        try:
            return modelli3d.modello_da_stl(p)
        except Exception as e:      # file mancanti o non leggibili: si usa il modello parametrico
            print("modello STL non caricato:", e)
    if p.get("cinematica") == "leve_maxarm":
        return modelli3d.modello_maxarm(p)
    return modelli3d.modello_seriale(p)


def salva_profilo_json(p, percorso):
    """Scrive un profilo come plugin JSON (es. per partire da un robot esistente e crearne uno nuovo)."""
    dati = {k: v for k, v in p.items() if not k.startswith("_")}
    with open(percorso, "w", encoding="utf-8") as fh:
        json.dump(dati, fh, indent=2, ensure_ascii=False)
