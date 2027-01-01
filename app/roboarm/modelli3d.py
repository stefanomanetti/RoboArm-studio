"""
Modelli 3D parametrici delle braccia robotiche: si costruiscono dalle misure del profilo (in scala reale)
e imitano l'aspetto dei robot veri (staffe, servo, basi, colori). Se cambi le misure in "Misure e limiti",
il modello si ricostruisce.

Ogni funzione restituisce un dizionario come mecharm_270_hd.npz, piu' i colori per faccia:
    "<pezzo>_v" vertici (m, nel sistema del pezzo) · "<pezzo>_f" triangoli · "<pezzo>_rgb" colore di ogni triangolo
pezzi: base, link1 ... link6 (link k si muove con il giunto k).

I colori si possono cambiare nel profilo JSON con la chiave "colori" (vedi docs/PLUGIN_ROBOT.md).
"""
import math

PEZZI = ["base", "link1", "link2", "link3", "link4", "link5", "link6"]

COLORI_KIT = {            # kit in alluminio con servo MG996R
    "struttura": "#c9ced6",   # staffe in alluminio
    "servo": "#18181b",       # corpo dei servo
    "etichetta": "#2f6fd6",   # etichetta blu del servo
    "base": "#26272b",
    "dettagli": "#9aa2ad",    # squadrette, viti, cuscinetti
}
COLORI_BRACCIO = {        # TinkerKit Braccio (modello parametrico in attesa del CAD ufficiale)
    "struttura": "#2b2c30",
    "servo": "#111113",
    "etichetta": "#e07b1a",
    "base": "#1d1e21",
    "dettagli": "#8d949e",
}
COLORI_MAXARM = {
    "struttura": "#1f2024",   # alluminio anodizzato scuro
    "servo": "#2d2f34",
    "etichetta": "#3a7bd5",
    "base": "#18191c",
    "dettagli": "#a7adb6",
}


def _rgb(hex_):
    h = hex_.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


class _Costruttore:
    """Raccoglie parti (mesh PyVista + colore) per ogni pezzo e le unisce con i colori per faccia."""

    def __init__(self, colori):
        import numpy as np
        import pyvista as pv
        self.np, self.pv = np, pv
        self.c = colori
        self.parti = {n: [] for n in PEZZI}

    # ---------------------------------------------------------------- primitive
    def box(self, pezzo, centro, dim, colore, ruota=None):
        m = self.pv.Cube(center=(0, 0, 0), x_length=dim[0], y_length=dim[1], z_length=dim[2])
        self._aggiungi(pezzo, m, colore, centro, ruota)

    def cil(self, pezzo, centro, raggio, altezza, asse, colore, lati=40):
        m = self.pv.Cylinder(center=(0, 0, 0), direction=asse, radius=raggio, height=altezza, resolution=lati)
        self._aggiungi(pezzo, m, colore, centro, None)

    def tubo(self, pezzo, a, b, raggio, colore, lati=20):
        a, b = self.np.array(a, float), self.np.array(b, float)
        L = float(self.np.linalg.norm(b - a))
        if L < 1e-5:
            return
        m = self.pv.Cylinder(center=(a + b) / 2, direction=(b - a) / L, radius=raggio, height=L, resolution=lati)
        self._aggiungi(pezzo, m, colore, (0, 0, 0), None)

    def piastra(self, pezzo, a, b, larghezza, spessore, normale, colore):
        """Barretta rettangolare da a a b; 'normale' indica la direzione dello spessore."""
        np = self.np
        a, b, n = np.array(a, float), np.array(b, float), np.array(normale, float)
        d = b - a
        L = float(np.linalg.norm(d))
        if L < 1e-5:
            return
        x = d / L
        n = n - x * (n @ x)
        n /= np.linalg.norm(n)
        y = np.cross(n, x)
        m = self.pv.Cube(center=(0, 0, 0), x_length=L, y_length=larghezza, z_length=spessore)
        R = np.eye(4)
        R[:3, 0], R[:3, 1], R[:3, 2] = x, y, n
        R[:3, 3] = (a + b) / 2
        self.parti[pezzo].append((m.transform(R, inplace=False).triangulate(), colore))

    def _aggiungi(self, pezzo, m, colore, centro, ruota):
        m = m.triangulate()
        if ruota:
            for asse, gradi in ruota:
                m = getattr(m, "rotate_" + asse)(gradi, point=(0, 0, 0), inplace=False)
        self.parti[pezzo].append((m.translate(centro, inplace=False), colore))

    # ---------------------------------------------------------------- componenti
    def servo_mg996r(self, pezzo, centro, asse_albero):
        """Servo MG996R: corpo 40 x 20 x 37 mm con alette, albero lungo 'asse_albero' (x, y o z del pezzo)."""
        ax = {"x": 0, "y": 1, "z": 2}[asse_albero]
        dims = [0.0, 0.0, 0.0]
        lato_lungo = (ax + 1) % 3
        lato_corto = (ax + 2) % 3
        dims[ax], dims[lato_lungo], dims[lato_corto] = 0.037, 0.0407, 0.0197
        self.box(pezzo, centro, dims, self.c["servo"])
        alette = list(dims)
        alette[ax], alette[lato_lungo] = 0.0025, 0.054
        cz = list(centro)
        cz[ax] += 0.0265 - 0.037 / 2
        self.box(pezzo, cz, alette, self.c["servo"])
        etichetta = list(dims)
        etichetta[lato_corto] += 0.0008
        etichetta[ax] *= 0.45
        ce = list(centro)
        ce[ax] -= 0.004
        self.box(pezzo, ce, etichetta, self.c["etichetta"])
        # albero e squadretta
        ca = list(centro)
        ca[ax] += 0.037 / 2 + 0.002
        ca[lato_lungo] += 0.0407 / 2 - 0.010
        direzione = [0, 0, 0]
        direzione[ax] = 1
        self.cil(pezzo, ca, 0.0095, 0.004, direzione, self.c["dettagli"])

    def staffa_u(self, pezzo, centro, asse, apertura, profondita, altezza, colore=None):
        """Staffa a U in alluminio (due fianchi + fondo), aperta verso +asse 'altezza'."""
        col = colore or self.c["struttura"]
        s = 0.0022
        cx, cy, cz = centro
        if asse == "z":
            self.box(pezzo, (cx, cy, cz - altezza / 2), (profondita, apertura + 2 * s, s), col)
            for seg in (-1, 1):
                self.box(pezzo, (cx, cy + seg * (apertura / 2 + s / 2), cz), (profondita, s, altezza), col)
        else:   # fianchi perpendicolari a z
            self.box(pezzo, (cx, cy - altezza / 2, cz), (profondita, s, apertura + 2 * s), col)
            for seg in (-1, 1):
                self.box(pezzo, (cx, cy, cz + seg * (apertura / 2 + s / 2)), (profondita, altezza, s), col)

    # ---------------------------------------------------------------- uscita
    def risultato(self):
        np, pv = self.np, self.pv
        out = {}
        for n in PEZZI:
            lista = self.parti[n] or [(pv.Sphere(radius=0.001).triangulate(), self.c["dettagli"])]
            meshes, colori = [], []
            for m, col in lista:
                meshes.append(m)
                colori.append(np.tile(_rgb(col), (m.n_cells, 1)))
            tutto = pv.merge(meshes, merge_points=False)
            out[n + "_v"] = np.asarray(tutto.points, float)
            out[n + "_f"] = np.asarray(tutto.faces.reshape(-1, 4)[:, 1:], int)
            out[n + "_rgb"] = np.vstack(colori).astype(np.uint8)
        return out


# ================================================================ braccio seriale 5 assi (kit alluminio, Braccio)
def modello_seriale(p, colori_base=None):
    """Kit 'base, spalla, gomito, polso, rotazione pinza' con staffe e servo, in scala con le misure del profilo."""
    m = {k: float(v) / 1000 for k, v in p["misure"].items()}
    colori = dict(colori_base or (COLORI_BRACCIO if p.get("tipo") == "braccio" else COLORI_KIT))
    colori.update(p.get("colori", {}))
    c = _Costruttore(colori)
    B, S, L1, L2, W = m["base"], m["spalla"], m["braccio"], m["avambraccio"], m["polso"]

    # base fissa: piastra tonda, cuscinetto, servo della base sotto il piatto
    c.cil("base", (0, 0, 0.004), 0.075, 0.008, (0, 0, 1), colori["base"], 64)
    c.cil("base", (0, 0, 0.009), 0.060, 0.002, (0, 0, 1), colori["dettagli"], 64)
    torre_h = max(0.02, B - 0.012)
    c.box("base", (0, 0, 0.010 + torre_h / 2), (0.064, 0.064, torre_h), colori["base"])
    c.servo_mg996r("base", (0, 0.006, B - 0.024), "z")
    c.cil("base", (0, 0, B - 0.004), 0.038, 0.004, (0, 0, 1), colori["dettagli"], 48)      # cuscinetto

    # link1: piatto girevole e staffa della spalla, con il servo della spalla (albero lungo y del pezzo)
    c.cil("link1", (0, 0, 0.002), 0.045, 0.004, (0, 0, 1), colori["struttura"], 56)
    c.staffa_u("link1", (0, 0, max(0.01, S) / 2 + 0.002), "z", 0.044, 0.048, max(0.012, S))
    c.servo_mg996r("link1", (0, 0.0, S), "y")

    # link2: braccio = due staffe lunghe ai lati dei servo (lungo -y del pezzo), squadrette alle estremita'
    for seg in (-1, 1):
        z = seg * 0.0255
        c.piastra("link2", (0, 0.010, z), (0, -L1 - 0.010, z), 0.028, 0.0022, (0, 0, 1), colori["struttura"])
        c.cil("link2", (0, 0, z), 0.011, 0.003, (0, 0, 1), colori["dettagli"])
        c.cil("link2", (0, -L1, z), 0.011, 0.003, (0, 0, 1), colori["dettagli"])
    c.box("link2", (0, -L1 * 0.5, 0), (0.028, 0.004, 0.051), colori["struttura"])              # traversino

    # link3: avambraccio con il servo del gomito (albero z) e quello del polso in fondo
    c.servo_mg996r("link3", (0.0, 0.0, 0.0), "z")
    for seg in (-1, 1):
        y = seg * 0.0165
        c.piastra("link3", (0.016, y, 0), (L2 - 0.018, y, 0), 0.024, 0.0022, (0, 1, 0), colori["struttura"])
    c.box("link3", (L2 * 0.55, 0, -0.0115), (L2 * 0.5, 0.035, 0.0022), colori["struttura"])
    c.servo_mg996r("link3", (L2, 0.0, 0.0), "z")

    # link5: staffa del polso con il servo di rotazione della pinza (albero lungo x del pezzo)
    c.staffa_u("link5", (W * 0.35, 0, 0), "y", 0.044, 0.03, W * 0.7)
    c.servo_mg996r("link5", (max(0.02, W - 0.022), 0, 0), "x")

    # link6: flangia della pinza
    c.cil("link6", (0, 0, 0.002), 0.016, 0.004, (0, 0, 1), colori["struttura"], 32)
    return c.risultato()


# ================================================================ Hiwonder MaxArm (leve)
def modello_maxarm(p):
    """MaxArm con base tonda, spalla, leve parallele e polso verticale, in scala con L0..L4 del profilo."""
    import numpy as np
    m = {k: float(v) / 1000 for k, v in p["misure"].items()}
    colori = dict(COLORI_MAXARM)
    colori.update(p.get("colori", {}))
    c = _Costruttore(colori)
    L0, L1, L2, L3, L4 = m["base"], m["offset_spalla"], m["braccio"], m["avambraccio"], m["offset_polso"]

    # base: scatola tonda con la scheda ESP32 e il servo bus della base
    c.cil("base", (0, 0, 0.006), 0.085, 0.012, (0, 0, 1), colori["base"], 72)
    c.cil("base", (0, 0, 0.012 + (L0 - 0.045) / 2), 0.062, max(0.01, L0 - 0.045), (0, 0, 1), colori["base"], 64)
    c.box("base", (0.05, 0, 0.018), (0.03, 0.05, 0.012), colori["etichetta"])                 # pannello/porta
    c.cil("base", (0, 0, L0 - 0.031), 0.05, 0.004, (0, 0, 1), colori["dettagli"], 64)          # ralla

    # link1: piatto girevole, due fianchi che portano i servo bus di spalla e gomito
    c.cil("link1", (0, 0, -0.027), 0.048, 0.006, (0, 0, 1), colori["struttura"], 56)
    for seg in (-1, 1):
        c.box("link1", (L1 * 0.5, seg * 0.034, -0.008), (0.05, 0.005, 0.045), colori["struttura"])
    c.box("link1", (L1 * 0.5 - 0.012, 0.0, -0.012), (0.036, 0.055, 0.032), colori["servo"])   # servo spalla
    c.box("link1", (L1 * 0.5 - 0.012, 0.0, 0.006), (0.036, 0.040, 0.002), colori["etichetta"])

    # link2: braccio (coppia di bielle) dalla spalla al gomito, lungo -y del pezzo
    for seg in (-1, 1):
        c.piastra("link2", (0, 0.008, seg * 0.026), (0, -L2 - 0.008, seg * 0.026), 0.022, 0.005, (0, 0, 1), colori["struttura"])
        c.cil("link2", (0, 0, seg * 0.026), 0.012, 0.006, (0, 0, 1), colori["dettagli"])
        c.cil("link2", (0, -L2, seg * 0.026), 0.010, 0.006, (0, 0, 1), colori["dettagli"])
    # biella di rinvio del gomito (parallela al braccio, spostata): dà l'aspetto del quadrilatero articolato
    c.piastra("link2", (-0.024, 0.0, 0.0), (-0.024, -L2, 0.0), 0.010, 0.004, (0, 0, 1), colori["dettagli"])

    # link3: avambraccio fino al polso (lungo x), con il tirante che tiene verticale la ventosa
    c.piastra("link3", (-0.012, 0, 0.0), (L3 + 0.008, 0, 0.0), 0.026, 0.008, (0, 1, 0), colori["struttura"])
    c.piastra("link3", (0.0, 0.0, 0.016), (L3, 0.0, 0.016), 0.008, 0.004, (0, 1, 0), colori["dettagli"])
    c.cil("link3", (0, 0, 0), 0.011, 0.034, (0, 0, 1), colori["dettagli"])

    # link5: staffa del polso (verticale) che porta il servo PWM della ventosa a distanza L4
    c.box("link5", (0, -L4 / 2, 0), (0.024, L4 + 0.018, 0.028), colori["struttura"])
    c.box("link5", (0.0, -L4, 0.0), (0.024, 0.02, 0.032), colori["servo"])
    # link6: flangia della ventosa
    c.cil("link6", (0, 0, -0.003), 0.010, 0.006, (0, 0, 1), colori["dettagli"])
    return c.risultato()


# ================================================================ modello vero da file STL
def modello_da_stl(p):
    """Modello vero da file STL, un file (o piu') per ogni pezzo, descritti nel profilo:

        "modello_stl": {
          "cartella": "modelli/braccio",            (relativa alla cartella app)
          "unita": "mm",                            (mm o m)
          "pezzi": {
            "base":  [{"file": "base.stl", "posa": [x, y, z, rx, ry, rz], "colore": "#2b2c30"}],
            "link1": [ ... ], ...
          }
        }

    "posa" (mm e gradi) porta il file nel sistema del pezzo: origine sull'asse del giunto, asse z = asse del giunto.
    """
    import os

    import numpy as np
    import pyvista as pv

    from . import CARTELLA_APP
    cfg = p["modello_stl"]
    cartella = os.path.join(CARTELLA_APP, cfg.get("cartella", ""))
    scala = 0.001 if cfg.get("unita", "mm") == "mm" else 1.0
    colori = dict(COLORI_BRACCIO)
    colori.update(p.get("colori", {}))
    c = _Costruttore(colori)
    trovati = 0
    for pezzo, lista in cfg.get("pezzi", {}).items():
        if pezzo not in c.parti:
            continue
        for voce in lista:
            f = os.path.join(cartella, voce["file"])
            if not os.path.exists(f):
                raise FileNotFoundError(f)
            m = pv.read(f).triangulate().scale(scala, inplace=False)
            x, y, z, rx, ry, rz = (list(voce.get("posa", [0, 0, 0, 0, 0, 0])) + [0] * 6)[:6]
            m = m.rotate_x(rx, point=(0, 0, 0), inplace=False).rotate_y(ry, point=(0, 0, 0), inplace=False)
            m = m.rotate_z(rz, point=(0, 0, 0), inplace=False).translate((x * 0.001, y * 0.001, z * 0.001), inplace=False)
            if m.n_cells > 60000:                       # i CAD sono pesanti: si alleggeriscono per la vista
                m = m.decimate(1 - 60000 / m.n_cells)
            c.parti[pezzo].append((m, voce.get("colore", colori["struttura"])))
            trovati += 1
    if not trovati:
        raise FileNotFoundError("nessun file STL indicato nel profilo")
    return c.risultato()
