"""
Stazione di lavoro del mechArm: sistemi di riferimento (frame), oggetti, componenti virtuali.

- Frame: insegnati con 3 punti toccati dalla punta (origine, direzione X, un punto del piano XY)
- Oggetti: parallelepipedi, cilindri o file STL; si possono prendere con la pinza/ventosa in simulazione
- Componenti virtuali: nastro trasportatore, sensore di presenza, generatore di pezzi, collegati
  a ingressi/uscite virtuali (gli stessi numeri di pin usati nei programmi)

Solo libreria standard: le matrici sono liste 4x4 in metri.
"""
import json
import math
import os
import struct

from mecharm_core import _mat_mul, _mm3, _tr3, rot_asse


# ------------------------------------------------------------------ matrici
def identita():
    return [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]


def mat_da_xyz_rz(x, y, z, rz_gradi=0.0):
    c, s = math.cos(math.radians(rz_gradi)), math.sin(math.radians(rz_gradi))
    return [[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def inversa(T):
    R = [r[:3] for r in T[:3]]
    Rt = _tr3(R)
    p = [T[0][3], T[1][3], T[2][3]]
    t = [-sum(Rt[i][k] * p[k] for k in range(3)) for i in range(3)]
    return [Rt[0] + [t[0]], Rt[1] + [t[1]], Rt[2] + [t[2]], [0, 0, 0, 1]]


def trasforma_punto(T, p):
    return [sum(T[i][k] * p[k] for k in range(3)) + T[i][3] for i in range(3)]


def rz_di(T):
    return math.degrees(math.atan2(T[1][0], T[0][0]))


def frame_da_tre_punti(origine, punto_x, punto_piano):
    """Frame con origine nel primo punto, asse X verso il secondo, piano XY passante per il terzo."""
    x = [punto_x[i] - origine[i] for i in range(3)]
    nx = math.sqrt(sum(v * v for v in x))
    if nx < 1e-4:
        raise ValueError("origine e punto X coincidono")
    x = [v / nx for v in x]
    w = [punto_piano[i] - origine[i] for i in range(3)]
    z = [x[1] * w[2] - x[2] * w[1], x[2] * w[0] - x[0] * w[2], x[0] * w[1] - x[1] * w[0]]
    nz = math.sqrt(sum(v * v for v in z))
    if nz < 1e-5:
        raise ValueError("i tre punti sono allineati")
    z = [v / nz for v in z]
    if z[2] < 0:                       # Z del frame sempre verso l'alto (come il tavolo)
        z = [-v for v in z]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [[x[0], y[0], z[0], origine[0]], [x[1], y[1], z[1], origine[1]],
            [x[2], y[2], z[2], origine[2]], [0, 0, 0, 1]]


# ------------------------------------------------------------------ STL
def leggi_stl(percorso, scala=0.001):
    """Legge un STL (binario o testo). Restituisce (vertici [m], facce). Unita' del file: mm."""
    with open(percorso, "rb") as fh:
        dati = fh.read()
    vert, facce, indice = [], [], {}

    def aggiungi(v):
        k = (round(v[0], 5), round(v[1], 5), round(v[2], 5))
        if k not in indice:
            indice[k] = len(vert)
            vert.append([v[0] * scala, v[1] * scala, v[2] * scala])
        return indice[k]

    binario = len(dati) >= 84 and 84 + 50 * struct.unpack("<I", dati[80:84])[0] == len(dati)
    if binario:
        n = struct.unpack("<I", dati[80:84])[0]
        for i in range(n):
            base = 84 + 50 * i + 12
            v = struct.unpack("<9f", dati[base:base + 36])
            facce.append([aggiungi(v[0:3]), aggiungi(v[3:6]), aggiungi(v[6:9])])
    else:
        corrente = []
        for riga in dati.decode("utf-8", "ignore").splitlines():
            parti = riga.strip().split()
            if parti[:1] == ["vertex"] and len(parti) >= 4:
                corrente.append(aggiungi([float(parti[1]), float(parti[2]), float(parti[3])]))
                if len(corrente) == 3:
                    facce.append(corrente)
                    corrente = []
    if not facce:
        raise ValueError("file STL vuoto o non riconosciuto")
    return vert, facce


# ------------------------------------------------------------------ oggetti
COLORI = {"rosso": "#d62728", "blu": "#1f77b4", "verde": "#2ca02c", "giallo": "#f2c12e",
          "arancione": "#ff7f0e", "grigio": "#9aa0a6", "bianco": "#f0f0f0", "nero": "#333333",
          "legno": "#c8a27a"}


class Oggetto:
    """Oggetto nella scena. La posa e' la matrice del suo centro alla base (appoggio)."""

    def __init__(self, nome, tipo="box", dim=(0.03, 0.03, 0.03), posa=None, colore="rosso",
                 file_stl=None, prendibile=True, fisso=False):
        self.nome = nome
        self.tipo = tipo                  # box | cilindro | stl
        self.dim = list(dim)              # box: lx, ly, lz · cilindro: diametro, -, altezza · stl: calcolate
        self.posa = posa or identita()
        self.colore = colore
        self.file_stl = file_stl
        self.prendibile = prendibile
        self.fisso = fisso                # es. tavolo/contenitore: ostacolo ma non si prende
        self.attaccato = False            # tenuto dall'utensile
        self.offset_utensile = None       # posa relativa all'utensile quando attaccato
        self.mesh = None                  # (vertici, facce) per gli STL, nel sistema dell'oggetto
        self.centro_mesh = [0, 0, 0]
        if tipo == "stl" and file_stl:
            self.carica_stl(file_stl)

    def carica_stl(self, percorso):
        v, f = leggi_stl(percorso)
        xs, ys, zs = [p[0] for p in v], [p[1] for p in v], [p[2] for p in v]
        cx, cy, z0 = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, min(zs)
        self.mesh = ([[p[0] - cx, p[1] - cy, p[2] - z0] for p in v], f)   # appoggiato sull'origine
        self.dim = [max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)]
        self.file_stl = percorso

    # geometria per collisioni e presa: parallelepipedo orientato (centro, R, semiassi)
    def obb(self):
        lx, ly, lz = (self.dim[0], self.dim[0], self.dim[2]) if self.tipo == "cilindro" else self.dim
        c = trasforma_punto(self.posa, [0, 0, lz / 2])
        R = [r[:3] for r in self.posa[:3]]
        return c, R, [lx / 2, ly / 2, lz / 2]

    def punto_presa(self):
        """Centro della faccia superiore (dove prende la ventosa / il centro tra le dita)."""
        return trasforma_punto(self.posa, [0, 0, self.dim[2]])

    def centro(self):
        return trasforma_punto(self.posa, [0, 0, self.dim[2] / 2])

    def a_dict(self):
        return {"nome": self.nome, "tipo": self.tipo, "dim": self.dim, "posa": self.posa, "colore": self.colore,
                "file_stl": self.file_stl, "prendibile": self.prendibile, "fisso": self.fisso}

    @staticmethod
    def da_dict(d, cartella=""):
        stl = d.get("file_stl")
        if stl and not os.path.isabs(stl) and cartella:
            stl = os.path.join(cartella, stl)
        o = Oggetto(d["nome"], d.get("tipo", "box"), d.get("dim", (0.03, 0.03, 0.03)), d.get("posa"),
                    d.get("colore", "rosso"), None, d.get("prendibile", True), d.get("fisso", False))
        if o.tipo == "stl" and stl:
            try:
                o.carica_stl(stl)
            except Exception:
                o.tipo = "box"            # file mancante: resta un ingombro
        return o


# ------------------------------------------------------------------ componenti virtuali
class Nastro:
    """Nastro trasportatore: muove gli oggetti appoggiati quando l'uscita di comando e' attiva."""

    def __init__(self, nome="nastro", posa=None, lunghezza=0.30, larghezza=0.06, altezza=0.04,
                 velocita=0.04, pin_comando=26):
        self.nome, self.posa = nome, posa or mat_da_xyz_rz(0.05, -0.20, 0.0, 0.0)
        self.lunghezza, self.larghezza, self.altezza = lunghezza, larghezza, altezza
        self.velocita, self.pin_comando = velocita, pin_comando
        self.tipo = "nastro"

    def sopra(self, p):
        loc = trasforma_punto(inversa(self.posa), p)
        return (abs(loc[0]) <= self.lunghezza / 2 and abs(loc[1]) <= self.larghezza / 2
                and abs(loc[2] - self.altezza) < 0.01)

    def a_dict(self):
        return {"tipo": "nastro", "nome": self.nome, "posa": self.posa, "lunghezza": self.lunghezza,
                "larghezza": self.larghezza, "altezza": self.altezza, "velocita": self.velocita,
                "pin_comando": self.pin_comando}


class Sensore:
    """Sensore di presenza: l'ingresso virtuale vale 1 quando un oggetto e' nella sua zona."""

    def __init__(self, nome="sensore", posa=None, dim=(0.04, 0.08, 0.06), pin_uscita=35):
        self.nome, self.posa, self.dim, self.pin_uscita = nome, posa or mat_da_xyz_rz(0.17, -0.20, 0.0), list(dim), pin_uscita
        self.tipo = "sensore"

    def rileva(self, oggetti):
        inv = inversa(self.posa)
        for o in oggetti:
            if o.fisso:
                continue
            loc = trasforma_punto(inv, o.centro())
            if abs(loc[0]) <= self.dim[0] / 2 and abs(loc[1]) <= self.dim[1] / 2 and 0 <= loc[2] <= self.dim[2]:
                return True
        return False

    def a_dict(self):
        return {"tipo": "sensore", "nome": self.nome, "posa": self.posa, "dim": self.dim, "pin_uscita": self.pin_uscita}


class Generatore:
    """Crea un nuovo pezzo nel punto indicato quando l'uscita di comando passa da 0 a 1 (o ogni N s)."""

    def __init__(self, nome="generatore", posa=None, pin_comando=27, periodo=0.0, modello=None, massimo=20):
        self.nome, self.posa, self.pin_comando, self.periodo = nome, posa or mat_da_xyz_rz(-0.07, -0.20, 0.04), pin_comando, periodo
        self.modello = modello or {"tipo": "box", "dim": [0.025, 0.025, 0.025], "colore": "blu"}
        self.massimo = massimo
        self.tipo = "generatore"
        self._prec, self._t, self.creati = 0, 0.0, 0

    def a_dict(self):
        return {"tipo": "generatore", "nome": self.nome, "posa": self.posa, "pin_comando": self.pin_comando,
                "periodo": self.periodo, "modello": self.modello, "massimo": self.massimo}


def componente_da_dict(d):
    t = d.get("tipo")
    if t == "nastro":
        return Nastro(d["nome"], d["posa"], d["lunghezza"], d["larghezza"], d["altezza"], d["velocita"], d["pin_comando"])
    if t == "sensore":
        return Sensore(d["nome"], d["posa"], d["dim"], d["pin_uscita"])
    if t == "generatore":
        return Generatore(d["nome"], d["posa"], d["pin_comando"], d.get("periodo", 0.0), d.get("modello"),
                          d.get("massimo", 20))
    return None


# ------------------------------------------------------------------ scena
class Scena:
    def __init__(self):
        self.frame = {"Mondo": identita()}         # nome -> matrice (rispetto alla base del robot)
        self.oggetti = []
        self.componenti = []
        self.io_uscite = {}                         # pin -> 0/1 impostati dal programma
        self.io_ingressi = {}                       # pin -> 0/1 prodotti dai sensori
        self.tenuto = None                          # oggetto attaccato all'utensile
        self.versione = 0                           # cresce a ogni modifica (per ridisegnare)

    # --------------------------------------------------------- gestione
    def nome_libero(self, base):
        nomi = {o.nome for o in self.oggetti} | {c.nome for c in self.componenti}
        if base not in nomi:
            return base
        i = 2
        while f"{base}{i}" in nomi:
            i += 1
        return f"{base}{i}"

    def aggiungi(self, ogg):
        ogg.nome = self.nome_libero(ogg.nome)
        self.oggetti.append(ogg)
        self.versione += 1
        return ogg

    def rimuovi(self, nome):
        self.oggetti = [o for o in self.oggetti if o.nome != nome]
        self.componenti = [c for c in self.componenti if c.nome != nome]
        if self.tenuto and self.tenuto.nome == nome:
            self.tenuto = None
        self.versione += 1

    def trova(self, nome):
        for o in self.oggetti:
            if o.nome == nome:
                return o
        return None

    def ostacoli(self):
        """Ostacoli per il controllo collisioni: (nome, centro, R, semiassi) + nastro come blocco."""
        out = [(o.nome, *o.obb()) for o in self.oggetti]
        for c in self.componenti:
            if c.tipo == "nastro":
                ctr = trasforma_punto(c.posa, [0, 0, c.altezza / 2])
                out.append((c.nome, ctr, [r[:3] for r in c.posa[:3]], [c.lunghezza / 2, c.larghezza / 2, c.altezza / 2]))
        return out

    # --------------------------------------------------------- presa e rilascio
    def prendi(self, T_utensile, raggio=0.02):
        """Attacca all'utensile l'oggetto prendibile piu' vicino alla punta (entro raggio + meta' oggetto)."""
        if self.tenuto:
            return self.tenuto
        p = [T_utensile[0][3], T_utensile[1][3], T_utensile[2][3]]
        migliore, dmin = None, 1e9
        for o in self.oggetti:
            if not o.prendibile or o.fisso:
                continue
            c, R, semi = o.obb()
            d = [p[i] - c[i] for i in range(3)]
            loc = [sum(R[k][i] * d[k] for k in range(3)) for i in range(3)]
            fuori = math.sqrt(sum(max(0.0, abs(loc[i]) - semi[i]) ** 2 for i in range(3)))
            if fuori < raggio and fuori < dmin:
                migliore, dmin = o, fuori
        if migliore:
            migliore.attaccato = True
            migliore.offset_utensile = _mat_mul(inversa(T_utensile), migliore.posa)
            self.tenuto = migliore
            self.versione += 1
        return migliore

    def aggiorna_tenuto(self, T_utensile):
        if self.tenuto:
            self.tenuto.posa = _mat_mul(T_utensile, self.tenuto.offset_utensile)

    def rilascia(self):
        """Stacca l'oggetto e lo appoggia su quello che c'e' sotto (tavolo, nastro o altro oggetto)."""
        o = self.tenuto
        if not o:
            return None
        o.attaccato, o.offset_utensile, self.tenuto = False, None, None
        # raddrizza (resta solo la rotazione attorno a Z) e appoggia
        x, y = o.posa[0][3], o.posa[1][3]
        rz = rz_di(o.posa)
        z_appoggio = 0.0
        for c in self.componenti:
            if c.tipo == "nastro" and c.sopra([x, y, c.posa[2][3] + c.altezza]):
                z_appoggio = max(z_appoggio, c.posa[2][3] + c.altezza)
        for altro in self.oggetti:
            if altro is o:
                continue
            ctr, R, semi = altro.obb()
            loc = [sum(R[k][i] * ([x, y, ctr[2]][k] - ctr[k]) for k in range(3)) for i in range(3)]
            if abs(loc[0]) <= semi[0] and abs(loc[1]) <= semi[1]:
                cima = ctr[2] + semi[2]
                if cima <= o.posa[2][3] + 0.03:
                    z_appoggio = max(z_appoggio, cima)
        o.posa = mat_da_xyz_rz(x, y, z_appoggio, rz)
        self.versione += 1
        return o

    # --------------------------------------------------------- simulazione nel tempo
    def passo(self, dt):
        """Avanza la simulazione dei componenti di dt secondi. Restituisce True se qualcosa e' cambiato."""
        cambiato = False
        for c in self.componenti:
            if c.tipo == "nastro" and self.io_uscite.get(c.pin_comando, 0):
                dx = [c.posa[0][0] * c.velocita * dt, c.posa[1][0] * c.velocita * dt]
                fine = trasforma_punto(c.posa, [c.lunghezza / 2, 0, c.altezza])
                for o in self.oggetti:
                    if o.attaccato or o.fisso:
                        continue
                    base = [o.posa[0][3], o.posa[1][3], o.posa[2][3]]
                    if c.sopra(base):
                        nuovo = [base[0] + dx[0], base[1] + dx[1]]
                        # si ferma a fine nastro (fermo meccanico)
                        loc = trasforma_punto(inversa(c.posa), [nuovo[0], nuovo[1], base[2]])
                        if loc[0] <= c.lunghezza / 2 - o.dim[0] / 2:
                            o.posa[0][3], o.posa[1][3] = nuovo
                            cambiato = True
                _ = fine
            elif c.tipo == "generatore":
                attivo = self.io_uscite.get(c.pin_comando, 0)
                crea = (attivo and not c._prec)
                if c.periodo > 0 and attivo:
                    c._t += dt
                    if c._t >= c.periodo:
                        c._t, crea = 0.0, True
                c._prec = attivo
                if crea and c.creati < c.massimo:
                    libero = all(math.dist([o.posa[0][3], o.posa[1][3]], [c.posa[0][3], c.posa[1][3]]) > 0.02
                                 for o in self.oggetti if not o.fisso)
                    if libero:
                        m = c.modello
                        self.aggiungi(Oggetto("pezzo", m.get("tipo", "box"), m.get("dim", [0.025] * 3),
                                              [r[:] for r in c.posa], m.get("colore", "blu")))
                        c.creati += 1
                        cambiato = True
        for c in self.componenti:
            if c.tipo == "sensore":
                v = 1 if c.rileva(self.oggetti) else 0
                if self.io_ingressi.get(c.pin_uscita) != v:
                    self.io_ingressi[c.pin_uscita] = v
                    cambiato = True
        if cambiato:
            self.versione += 1
        return cambiato

    # --------------------------------------------------------- salvataggio
    def a_dict(self):
        return {"frame": self.frame, "oggetti": [o.a_dict() for o in self.oggetti],
                "componenti": [c.a_dict() for c in self.componenti]}

    def carica_dict(self, d, cartella=""):
        self.frame = d.get("frame") or {"Mondo": identita()}
        self.frame.setdefault("Mondo", identita())
        self.oggetti = [Oggetto.da_dict(o, cartella) for o in d.get("oggetti", [])]
        self.componenti = [c for c in (componente_da_dict(x) for x in d.get("componenti", [])) if c]
        self.tenuto = None
        self.io_uscite, self.io_ingressi = {}, {}
        self.versione += 1

    def salva(self, percorso):
        with open(percorso, "w", encoding="utf-8") as fh:
            json.dump(self.a_dict(), fh, indent=1)

    def carica(self, percorso):
        with open(percorso, encoding="utf-8") as fh:
            self.carica_dict(json.load(fh), os.path.dirname(percorso))


def stazione_esempio():
    """Stazione di partenza: tavolo, tre cubi colorati, contenitore, nastro con sensore e generatore."""
    s = Scena()
    s.frame["Tavolo"] = mat_da_xyz_rz(0.16, 0.0, 0.0, 0.0)
    for i, col in enumerate(("rosso", "verde", "blu")):
        s.aggiungi(Oggetto(f"cubo_{col}", "box", (0.025, 0.025, 0.025), mat_da_xyz_rz(0.15, -0.05 + i * 0.05, 0.0), col))
    s.aggiungi(Oggetto("contenitore", "box", (0.07, 0.07, 0.02), mat_da_xyz_rz(0.10, 0.16, 0.0), "grigio",
                       prendibile=False, fisso=True))
    s.componenti += [Nastro(), Sensore(), Generatore()]
    s.versione += 1
    return s
