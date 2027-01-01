"""
Pannello di comando mechArm 270 M5 - Windows
============================================
Comandi (schede a sinistra)
  - Giunti: cursori, -/+ a passo, movimento in diretta, sblocca/blocca servi,
    registrazione di un percorso muovendo il braccio a mano
  - Cartesiano: X/Y/Z/RX/RY/RZ a passo, vai a coordinate, scorciatoie tastiera
  - Utensili: pinza (apertura, valori aperta/chiusa, calibrazione) e pompa a ventosa
  - I/O: ingressi e uscite della Basic (dialogo con sensori e PLC), LED
  - Stato: posizione reale, diagnostica, modalita' prova

Vista 3D (centro): posa reale, posa obiettivo, percorso della sequenza.

Sequenza (destra): pose in giunti o in coordinate, percorsi registrati,
attese di ingresso, uscite, azioni utensile; riproduzione continua, in loop,
passo-passo; pallettizzazione automatica; "Mostra codice" Python; salva/apri .json.

SIMULAZIONE (in alto): i comandi muovono solo il braccio virtuale nella vista 3D,
con tempi realistici; il braccio reale resta fermo. Provi, poi disattivi e invii.

Scorciatoie: SPAZIO = STOP, frecce = X/Y, PagSu/PagGiu = Z (scheda Cartesiano).

Richiede: Python 3 con tkinter + pymycobot. Per la vista 3D: matplotlib.
"""
import collections
import json
import math
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    from pymycobot import MechArm270
except Exception as e:  # pragma: no cover
    MechArm270 = None
    IMPORT_ERROR = str(e)
else:
    IMPORT_ERROR = ""

try:
    from serial.tools import list_ports
except Exception:  # pragma: no cover
    list_ports = None

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAS_MPL = True
except Exception:  # pragma: no cover
    HAS_MPL = False

try:
    import numpy as _np
    import pyvista as pv
    from PIL import Image, ImageTk
    pv.global_theme.allow_empty_mesh = True
    HAS_PV = True
except Exception:  # pragma: no cover
    HAS_PV = False

import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # moduli accanto al programma
from mecharm_core import (  # noqa: F401  nucleo di calcolo (cinematica, IK)
    LIMITI, NOMI_GIUNTI, URDF_GIUNTI, LUNG_UTENSILE, _mat_mul, _mat_rpy_xyz,
    _mat_rz, cinematica, cinematica_frame, FLANGIA_Z, UTENSILI_MONTATI, TCP_LATERALE,
    frame_tcp, calibra_punta, _rot3, _mm3, _tr3, rot_asse,
    errore_rotazione, _risolvi, ik_punto, ik_posa,
)

from mecharm_programma import (  # noqa: F401  programmi, esecuzione, verifica
    UTENSILI, normalizza_elemento, testo_utensile, descrivi, genera_pallet, genera_pallet_movel, genera_codice,
    Esecutore, ErroreProgramma, Interrotto, verifica_programma, target_mondo, locale_da_mondo, punti_disegno,
    oggetti_in_presa,
)
import mecharm_core as mcore
import mecharm_robot as mrobot  # noqa: E402
import mecharm_scena as msc  # noqa: E402
import mecharm_scena as mscena  # noqa: E402
import mecharm_disegno as mdisegno  # noqa: E402
import mecharm_plc as mplc  # noqa: E402
try:
    import mecharm_visione as mvisione
except Exception:  # pragma: no cover
    mvisione = None
from mecharm_gui_pro import FunzioniPro, Navigatore, TIPI_NUOVI, VEL_MAX_STUDENTE  # noqa: E402

# ------------------------------------------------------------------ costanti
BAUD = 115200
ASSI = ["X", "Y", "Z", "RX", "RY", "RZ"]
PINZE = {"Flessibile (4)": 4, "Adattiva (1)": 1, "Parallela (3)": 3}

INTERVALLO_DIRETTA = 0.08   # s tra due invii in diretta
VEL_MIN_DIRETTA = 70        # velocita' minima in diretta
VEL_MAX_PROVA = 30          # tetto di velocita' in modalita' prova
PIN_POMPA = 5               # Basic G5 = motore pompa (versione M5)
PIN_VALVOLA = 2             # Basic G2 = elettrovalvola rilascio aria
TEMPO_RILASCIO = 1.0
PERIODO_REGISTRAZIONE = 0.1  # s tra due campioni del percorso
PERIODO_LETTURA = 0.35       # s tra due letture della posizione reale
TEMP_ATTENZIONE = 55         # °C: avviso
TEMP_STOP = 65               # °C: il pannello ferma i movimenti
PERIODO_SALUTE = 8.0         # s tra due controlli di temperatura e tensione

COLORI_LED = {"pronto": (0, 255, 0), "movimento": (0, 80, 255), "stop": (255, 0, 0),
              "registra": (255, 180, 0), "attesa": (180, 0, 255)}


# ============================================================ vista 3D
def carica_modello():
    """Legge mecharm_270_modello.json (mesh del mechArm) accanto al programma."""
    f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mecharm_270_modello.json")
    try:
        with open(f, encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return None


LINK_MODELLO = ["base", "link1", "link2", "link3", "link4", "link5", "link6"]

class GeometriaUtensile:
    """Forme semplici dell'utensile (pinza, ventosa) nel sistema della flangia."""

    # ------------------------------------------------------------ utensile
    def _box(self, cx, cy, cz, sx, sy, sz):
        import numpy as np
        x, y, z = sx / 2, sy / 2, sz / 2
        V = np.array([[cx + a * x, cy + b * y, cz + c * z] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
        F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                      [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
        return V, F

    def _cilindro(self, r0, r1, z0, z1, n=18):
        import numpy as np
        a = np.linspace(0, 2 * np.pi, n, endpoint=False)
        V = np.vstack([np.c_[r0 * np.cos(a), r0 * np.sin(a), np.full(n, z0)],
                       np.c_[r1 * np.cos(a), r1 * np.sin(a), np.full(n, z1)],
                       [[0, 0, z0], [0, 0, z1]]])
        F = []
        for i in range(n):
            j = (i + 1) % n
            F += [[i, j, n + j], [i, n + j, n + i], [2 * n, j, i], [2 * n + 1, n + i, n + j]]
        return V, np.array(F)

    def _cuneo(self, segno, interno, z0, z1, spess_base, spess_punta, larg):
        """Dito a pinna: faccia interna piatta, faccia esterna inclinata (base spessa, punta sottile)."""
        import numpy as np
        xi = segno * interno
        xb, xp = segno * (interno + spess_base), segno * (interno + spess_punta)
        y = larg / 2
        V = np.array([[xi, -y, z0], [xb, -y, z0], [xp, -y, z1], [xi, -y, z1],
                      [xi, y, z0], [xb, y, z0], [xp, y, z1], [xi, y, z1]])
        F = np.array([[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6], [0, 4, 5], [0, 5, 1],
                      [3, 2, 6], [3, 6, 7], [0, 3, 7], [0, 7, 4], [1, 5, 6], [1, 6, 2]])
        return V, F

    def _parti_utensile(self, ut):
        """Parti dell'utensile nel sistema della flangia: lista di (V, F, colore)."""
        if not ut or ut["tipo"] == "nessuno":
            return []
        L = max(0.03, ut["tcp_mm"] / 1000.0)
        ap = max(0, min(100, ut.get("apertura", 50))) / 100.0
        nero, grigio, rosso = (0.12, 0.12, 0.14), (0.3, 0.31, 0.34), (0.86, 0.14, 0.12)
        parti = []
        if ut["tipo"] in ("pinza_flex", "pinza_ad"):
            corpo_h = 0.04 if ut["tipo"] == "pinza_flex" else 0.045
            parti.append((*self._cilindro(0.02, 0.02, 0.0, 0.005), nero))
            parti.append((*self._box(0, 0, 0.005 + corpo_h / 2, 0.05, 0.032, corpo_h), grigio))
            z0 = 0.005 + corpo_h
            z1 = max(z0 + 0.025, L + 0.012)
            meta = 0.003 + 0.02 * ap                      # meta' apertura tra le dita
            col = rosso if ut["tipo"] == "pinza_flex" else nero
            sx, sy = (0.012, 0.022) if ut["tipo"] == "pinza_flex" else (0.008, 0.02)
            for seg in (-1, 1):
                if ut["tipo"] == "pinza_flex":
                    parti.append((*self._cuneo(seg, meta, z0, z1, 0.018, 0.004, 0.022), col))
                else:
                    parti.append((*self._box(seg * (meta + sx / 2), 0, (z0 + z1) / 2, sx, sy, z1 - z0), col))
        elif ut["tipo"] == "ventosa":
            parti.append((*self._cilindro(0.02, 0.02, 0.0, 0.005), nero))
            parti.append((*self._cilindro(0.009, 0.009, 0.005, L - 0.012), grigio))
            parti.append((*self._cilindro(0.007, 0.016, L - 0.012, L), nero))
        return parti


class Vista3D(GeometriaUtensile):
    """Disegno 3D del mechArm: modello vero (o scheletro), obiettivo, percorso della sequenza."""

    COLORE_CORPO = (0.88, 0.89, 0.91)
    COLORE_CORPO_SIM = (0.74, 0.90, 0.77)
    COLORE_BASE = (0.33, 0.34, 0.38)
    COLORE_FANTASMA = (1.0, 0.55, 0.0)

    def __init__(self, fig, modello=None):
        import numpy as np
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        self.np = np
        self.fig = fig
        self.modello = modello
        self.livello = "dettagliato" if modello else "scheletro"
        self._cache = {}
        self.ax = fig.add_subplot(111, projection="3d")
        ax = self.ax
        fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        ax.set_xlim(-0.25, 0.25)
        ax.set_ylim(-0.25, 0.25)
        ax.set_zlim(0, 0.38)
        try:
            ax.set_box_aspect((1, 1, 0.75))
        except Exception:
            pass
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.view_init(elev=22, azim=-60)
        for g in [i * 0.1 - 0.3 for i in range(7)]:
            ax.plot([g, g], [-0.3, 0.3], [0, 0], color="#d0d0d0", lw=0.6)
            ax.plot([-0.3, 0.3], [g, g], [0, 0], color="#d0d0d0", lw=0.6)
        t = [i * 2 * math.pi / 30 for i in range(31)]
        self.cerchi = [ax.plot([0.045 * math.cos(a) for a in t], [0.045 * math.sin(a) for a in t], [z] * 31,
                               color="#b08050", lw=1.5)[0] for z in (0.0, 0.1)]
        self.pc_robot = Poly3DCollection([], linewidths=0.25)
        self.pc_ghost = Poly3DCollection([], edgecolors="none")
        ax.add_collection3d(self.pc_robot)
        ax.add_collection3d(self.pc_ghost)
        self.l_reale, = ax.plot([], [], [], "-o", color="#2b2b2b", lw=5, ms=6, mfc="#e8a33d", label="reale")
        self.l_obiet, = ax.plot([], [], [], "-o", color="#ff8c00", lw=3, ms=4, alpha=0.45, label="obiettivo")
        self.l_seq, = ax.plot([], [], [], "--", color="#1f77b4", lw=1, alpha=0.8, label="sequenza")
        self.p_seq, = ax.plot([], [], [], "o", color="#1f77b4", ms=4)
        self.p_sel, = ax.plot([], [], [], "o", color="#d62728", ms=9)
        self.p_fisso, = ax.plot([], [], [], "*", color="#c2185b", ms=16, label="punta fissa")
        # ordine di disegno fisso: fantasma dietro, braccio, poi marcatori sempre visibili
        try:
            ax.computed_zorder = False
        except Exception:
            pass
        self.pc_ghost.set_zorder(1)
        self.pc_robot.set_zorder(2)
        for art, z in ((self.l_seq, 3), (self.p_seq, 3), (self.p_sel, 4), (self.p_fisso, 5)):
            art.set_zorder(z)
        ax.legend(loc="upper left", fontsize=8)
        self.txt_sim = ax.text2D(0.5, 0.97, "SIMULAZIONE · il braccio reale non riceve comandi",
                                 transform=ax.transAxes, ha="center", va="top",
                                 color="#d35400", fontsize=11, fontweight="bold")
        self.txt_sim.set_visible(False)
        self._sim_prec = None
        self.luce = np.array([0.35, -0.55, 0.76])
        self.luce /= np.linalg.norm(self.luce)

    # ------------------------------------------------------------ mesh
    def _mesh(self, livello):
        if livello not in self._cache:
            np = self.np
            L = self.modello["livelli"][livello]
            ori = self.modello["origini_visual"]
            parti = []
            for n in LINK_MODELLO:
                V = np.array(L[n]["v"], dtype=float).reshape(-1, 3) / 10000.0
                F = np.array(L[n]["f"], dtype=int).reshape(-1, 3)
                O = np.array(_mat_rpy_xyz(ori[n][0], ori[n][1]))
                V = (O[:3, :3] @ V.T).T + O[:3, 3]       # gia' nel sistema del link
                parti.append((V, F))
            self._cache[livello] = parti
        return self._cache[livello]

    def _triangoli(self, angoli, livello, colore_corpo, ombreggia=True, utensile=None, colore_unico=None):
        np = self.np
        frame = cinematica_frame(angoli)
        tri, col = [], []
        if utensile:
            T6 = np.array(frame[6])
            Tf = T6 @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, mcore.FLANGIA_Z], [0, 0, 0, 1]])
            for V, F, c in self._parti_utensile(utensile):
                t = ((Tf[:3, :3] @ V.T).T + Tf[:3, 3])[F]
                tri.append(t)
                base = np.array(colore_unico or c)
                if ombreggia:
                    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
                    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
                    col.append(np.outer(0.35 + 0.65 * np.abs(n @ self.luce), base))
                else:
                    col.append(np.tile(base, (len(t), 1)))
        for i, (V, F) in enumerate(self._mesh(livello)):
            T = np.array(frame[i])
            W = (T[:3, :3] @ V.T).T + T[:3, 3]
            t = W[F]
            tri.append(t)
            base = np.array(self.COLORE_BASE if i == 0 else colore_corpo)
            if ombreggia:
                n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
                n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
                sh = 0.28 + 0.72 * np.abs(n @ self.luce)
                col.append(np.outer(sh, base))
            else:
                col.append(np.tile(base, (len(t), 1)))
        return np.concatenate(tri), np.concatenate(col)

    def imposta_livello(self, livello):
        if livello != "scheletro" and not self.modello:
            livello = "scheletro"
        self.livello = livello

    # ------------------------------------------------------------ disegno
    @staticmethod
    def _xyz(punti):
        return [p[0] for p in punti], [p[1] for p in punti], [p[2] for p in punti]

    def aggiorna(self, reale, obiettivo, punti_seq, sel, simulazione=False, utensile=None, punto_fisso=None, **extra):
        np = self.np
        if punto_fisso:
            self.p_fisso.set_data_3d([punto_fisso[0]], [punto_fisso[1]], [punto_fisso[2]])
        else:
            self.p_fisso.set_data_3d([], [], [])
        if simulazione != self._sim_prec:
            self._sim_prec = simulazione
            self.txt_sim.set_visible(simulazione)
            self.l_reale.set_color("#1a6b3a" if simulazione else "#2b2b2b")
            self.l_reale.set_label("virtuale" if simulazione else "reale")
            self.ax.legend(loc="upper left", fontsize=8)
        mesh = self.livello != "scheletro"
        for c in self.cerchi:
            c.set_visible(not mesh)

        # braccio reale / virtuale
        if reale and mesh:
            corpo = self.COLORE_CORPO_SIM if simulazione else self.COLORE_CORPO
            t, c = self._triangoli(reale, self.livello, corpo, utensile=utensile)
            self.pc_robot.set_verts(t)
            self.pc_robot.set_facecolor(np.c_[c, np.ones(len(c))])
            self.pc_robot.set_edgecolor(np.c_[c, np.ones(len(c))])
            self.l_reale.set_data_3d([], [], [])
        else:
            self.pc_robot.set_verts([])
            if reale:
                self.l_reale.set_data_3d(*self._xyz(cinematica(reale)))
            else:
                self.l_reale.set_data_3d([], [], [])

        # obiettivo: fantasma solo se diverso dalla posa attuale
        diverso = obiettivo and (not reale or max(abs(a - b) for a, b in zip(obiettivo, reale)) > 1.0)
        if diverso and mesh:
            t, _ = self._triangoli(obiettivo, "leggero", self.COLORE_FANTASMA, ombreggia=False,
                                   utensile=utensile, colore_unico=self.COLORE_FANTASMA)
            self.pc_ghost.set_verts(t)
            self.pc_ghost.set_facecolor((*self.COLORE_FANTASMA, 0.22))
            self.l_obiet.set_data_3d(*self._xyz(cinematica(obiettivo)))
            self.l_obiet.set_alpha(0.35)
        else:
            self.pc_ghost.set_verts([])
            if diverso:
                self.l_obiet.set_data_3d(*self._xyz(cinematica(obiettivo)))
            else:
                self.l_obiet.set_data_3d([], [], [])

        if punti_seq:
            self.l_seq.set_data_3d(*self._xyz(punti_seq))
            self.p_seq.set_data_3d(*self._xyz(punti_seq))
        else:
            self.l_seq.set_data_3d([], [], [])
            self.p_seq.set_data_3d([], [], [])
        self.p_sel.set_data_3d(*self._xyz([sel])) if sel else self.p_sel.set_data_3d([], [], [])


# ============================================================ vista fotorealistica
def carica_modello_hd():
    f = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mecharm_270_hd.npz")
    try:
        return _np.load(f) if HAS_PV else None
    except Exception:
        return None


class VistaFoto(GeometriaUtensile):
    """Vista 3D fotorealistica con PyVista/VTK: superfici lisce, luci, ombre, antialiasing.

    Disegna fuori schermo e mostra l'immagine in un'etichetta Tk; mouse per ruotare/zoom.
    """

    BIANCO, BIANCO_SIM, BASE = "#f2f2f0", "#d4f0dc", "#3b3f46"
    ARANCIO = "#ff8c00"

    def __init__(self, parent, hd):
        self.parent = parent
        self.lbl = tk.Label(parent, bg="#e9edf2", bd=0, cursor="fleur")
        self.lbl.pack(fill="both", expand=True)
        self.dim = (800, 600)
        self.pl = pv.Plotter(off_screen=True, window_size=self.dim, lighting="none")
        pl = self.pl
        pl.set_background("#dfe4ea", top="#ffffff")
        pl.add_mesh(pv.Plane(center=(0.05, 0, 0), direction=(0, 0, 1), i_size=4, j_size=4),
                    color="#f4f5f7", ambient=0.3, diffuse=0.75, specular=0.0)
        # direzione della luce principale (verso la luce) per l'ombra proiettata sul pavimento
        self.luce_dir = _np.array([0.35, -0.3, 1.0])
        self.luce_dir /= _np.linalg.norm(self.luce_dir)
        # griglia leggera ogni 5 cm (strisce sottili: con le ombre VTK non accetta linee semplici)
        strisce = []
        for g in _np.arange(-0.25, 0.2501, 0.05):
            strisce.append(pv.Plane(center=(g, 0, 0.0004), direction=(0, 0, 1), i_size=0.0012, j_size=0.5))
            strisce.append(pv.Plane(center=(0.0, g, 0.0004), direction=(0, 0, 1), i_size=0.5, j_size=0.0012))
        pl.add_mesh(pv.merge(strisce), color="#cdd2da", ambient=0.4, diffuse=0.6, specular=0.0)
        # braccio (reale/virtuale), sua ombra e fantasma
        self.attori, self.fantasmi, self.ombre = [], [], []
        for i, n in enumerate(LINK_MODELLO):
            V, F = hd[n + "_v"], hd[n + "_f"]
            mesh = pv.PolyData(V, _np.c_[_np.full(len(F), 3), F].ravel()).compute_normals(
                feature_angle=40, split_vertices=True, auto_orient_normals=False)
            self.attori.append(pl.add_mesh(mesh, color=self.BASE if i == 0 else self.BIANCO, smooth_shading=True,
                                           ambient=0.18, diffuse=0.85, specular=0.45, specular_power=40))
            g = pl.add_mesh(mesh.copy(), color=self.ARANCIO, opacity=0.22, smooth_shading=True, ambient=0.5)
            g.SetVisibility(False)
            self.fantasmi.append(g)
            o = pl.add_mesh(mesh.copy(), color="#cfd3d9", lighting=False)
            self.ombre.append(o)
        self.attori_ut, self.fantasmi_ut, self.ombre_ut, self._chiave_ut = [], [], [], None
        # marcatori
        self.a_stella = pl.add_mesh(pv.Sphere(radius=0.006), color="#c2185b", ambient=0.6)
        self.a_sel = pl.add_mesh(pv.Sphere(radius=0.007), color="#d62728", ambient=0.6)
        self.a_seq = None
        self._chiave_seq = None
        # stazione: oggetti, componenti, frame, linee, zona raggiungibile, zona di lavoro
        self.attori_scena, self._chiave_scena = [], None
        self.attori_frame, self._chiave_frame = [], None
        self.a_linee, self._chiave_linee = None, None
        self.a_nuvola, self._chiave_nuvola = None, None
        self.a_zona, self._chiave_zona = None, None
        for a in (self.a_stella, self.a_sel):
            a.SetVisibility(False)
        # luci: principale (dalla stessa direzione dell'ombra) e due di riempimento
        for pos, inten in ((tuple(_np.array([0.08, 0, 0.12]) + self.luce_dir), 0.9),
                           ((-0.6, -0.3, 0.5), 0.35), ((0.0, 0.7, 0.6), 0.3)):
            L = pv.Light(position=pos, focal_point=(0.08, 0, 0.12), intensity=inten, light_type="scene light")
            L.positional = False
            pl.add_light(L)
        try:
            pl.enable_anti_aliasing("ssaa")
        except Exception:
            pass
        self.txt_sim = pl.add_text("SIMULAZIONE", position="upper_edge",
                                   font_size=8, color="#d35400")
        self.txt_sim.SetVisibility(False)
        self.vista_iniziale()
        self.livello = "foto"
        self._foto = None
        self._mouse = None
        self.lbl.bind("<Configure>", self._ridimensiona)
        self.lbl.bind("<ButtonPress-1>", lambda e: self._premi(e, "ruota"))
        self.lbl.bind("<ButtonPress-3>", lambda e: self._premi(e, "zoom"))
        self.lbl.bind("<ButtonPress-2>", lambda e: self._premi(e, "sposta"))
        self.lbl.bind("<Shift-ButtonPress-1>", lambda e: self._premi(e, "sposta"))
        for b in ("<B1-Motion>", "<B2-Motion>", "<B3-Motion>"):
            self.lbl.bind(b, self._trascina)
        self.lbl.bind("<MouseWheel>", lambda e: self._zoom(1.1 if e.delta > 0 else 1 / 1.1))
        self.lbl.bind("<Button-4>", lambda e: self._zoom(1.1))
        self.lbl.bind("<Button-5>", lambda e: self._zoom(1 / 1.1))

    # ------------------------------------------------------------ camera e mouse
    def vista_iniziale(self):
        self.pl.camera_position = [(0.55, -0.55, 0.38), (0.08, 0, 0.13), (0, 0, 1)]
        self._adatta_angolo()
        self.mostra()

    def vista_angolo(self, elev, azim):
        r = 0.8
        fx, fy, fz = 0.08, 0.0, 0.13
        e, a = math.radians(elev), math.radians(azim)
        pos = (fx + r * math.cos(e) * math.cos(a), fy + r * math.cos(e) * math.sin(a), fz + r * math.sin(e))
        self.pl.camera_position = [pos, (fx, fy, fz), (0, 0, 1) if elev < 85 else (0, 1, 0)]
        self.mostra()

    def _premi(self, e, modo):
        self._mouse = (e.x, e.y, modo)

    def _trascina(self, e):
        if not self._mouse:
            return
        x0, y0, modo = self._mouse
        dx, dy = e.x - x0, e.y - y0
        self._mouse = (e.x, e.y, modo)
        cam = self.pl.camera
        if modo == "ruota":
            cam.Azimuth(-dx * 0.4)
            cam.Elevation(dy * 0.4)
            cam.OrthogonalizeViewUp()
            vx, vy, vz = cam.GetViewUp()
            if vz < 0.05:   # non capovolgere la scena
                cam.Elevation(-dy * 0.4)
                cam.OrthogonalizeViewUp()
        elif modo == "zoom":
            cam.Dolly(1.0 + dy * -0.01)
        else:
            f = cam.GetFocalPoint()
            p = cam.GetPosition()
            d = math.dist(f, p) * 0.0015
            up = _np.array(cam.GetViewUp())
            dirv = _np.array(f) - _np.array(p)
            dirv /= _np.linalg.norm(dirv)
            dx_v = _np.cross(dirv, up)
            spost = (-dx * dx_v + dy * up) * d
            cam.SetFocalPoint(*(_np.array(f) + spost))
            cam.SetPosition(*(_np.array(p) + spost))
        self.pl.renderer.ResetCameraClippingRange()
        self.mostra()

    def _zoom(self, fattore):
        self.pl.camera.Dolly(fattore)
        self.pl.renderer.ResetCameraClippingRange()
        self.mostra()

    def _ridimensiona(self, e):
        w, h = max(200, e.width), max(150, e.height)
        if (w, h) != self.dim:
            self.dim = (w, h)
            self.pl.window_size = [w, h]
            self._adatta_angolo()
            self.mostra()

    def _adatta_angolo(self):
        # in una vista stretta e alta allarga l'angolo verticale, cosi' il braccio resta tutto inquadrato
        w, h = self.dim
        asp = w / max(1, h)
        ang = 30.0 if asp >= 1 else math.degrees(2 * math.atan(math.tan(math.radians(15)) / asp))
        self.pl.camera.view_angle = min(70.0, ang)

    def mostra(self):
        try:
            self.pl.render()
            img = self.pl.screenshot(return_img=True)
        except Exception:
            return
        self._foto = ImageTk.PhotoImage(Image.fromarray(img))
        self.lbl.configure(image=self._foto)

    # ------------------------------------------------------------ contenuti
    def _utensile(self, ut):
        chiave = None if not ut else (ut["tipo"], round(ut["tcp_mm"]), round(ut.get("apertura", 50) / 5))
        if chiave == self._chiave_ut:
            return
        self._chiave_ut = chiave
        for a in self.attori_ut + self.fantasmi_ut + self.ombre_ut:
            self.pl.remove_actor(a, render=False)
        self.attori_ut, self.fantasmi_ut, self.ombre_ut = [], [], []
        self._colori_ut = []
        for V, F, col in self._parti_utensile(ut):
            self._colori_ut.append(col)
            mesh = pv.PolyData(_np.asarray(V, float), _np.c_[_np.full(len(F), 3), F].ravel()).compute_normals(
                feature_angle=35, split_vertices=True)
            rosso = col[0] > 0.6
            self.attori_ut.append(self.pl.add_mesh(mesh, color=col, smooth_shading=True, ambient=0.2, diffuse=0.85,
                                                   specular=0.15 if rosso else 0.4, specular_power=20, render=False))
            g = self.pl.add_mesh(mesh.copy(), color=self.ARANCIO, opacity=0.22, ambient=0.5, render=False)
            g.SetVisibility(False)
            self.fantasmi_ut.append(g)
            self.ombre_ut.append(self.pl.add_mesh(mesh.copy(), color="#cfd3d9", lighting=False, render=False))

    def _posa(self, attori, attori_ut, angoli, ombre=None, ombre_ut=None):
        fr = cinematica_frame(angoli)
        Tf = _np.array(fr[6]) @ _np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, mcore.FLANGIA_Z], [0, 0, 0, 1]])
        for a, T in zip(attori, fr):
            a.user_matrix = _np.array(T)
        for a in attori_ut:
            a.user_matrix = Tf
        if ombre is not None:
            # proiezione sul pavimento (z = h) lungo la direzione della luce
            lx, ly, lz = self.luce_dir
            h = 0.0008
            S = _np.array([[1, 0, -lx / lz, lx / lz * h], [0, 1, -ly / lz, ly / lz * h],
                           [0, 0, 0, h], [0, 0, 0, 1]])
            for a, T in zip(ombre, fr):
                a.user_matrix = S @ _np.array(T)
            for a in ombre_ut:
                a.user_matrix = S @ Tf

    def imposta_livello(self, livello):
        self.livello = livello

    # ------------------------------------------------------------ stazione
    @staticmethod
    def _poly(V, F):
        return pv.PolyData(_np.asarray(V, float), _np.c_[_np.full(len(F), 3), _np.asarray(F)].ravel())

    def _mesh_oggetto(self, o):
        if o.tipo == "stl" and o.mesh:
            return self._poly(*o.mesh).compute_normals(feature_angle=35, split_vertices=True)
        lx, ly, lz = o.dim
        if o.tipo == "cilindro":
            return pv.Cylinder(center=(0, 0, lz / 2), direction=(0, 0, 1), radius=lx / 2, height=lz,
                               resolution=40).triangulate().compute_normals(feature_angle=35, split_vertices=True)
        return pv.Cube(center=(0, 0, lz / 2), x_length=lx, y_length=ly, z_length=lz).triangulate()

    def _ombra_matrice(self):
        lx, ly, lz = self.luce_dir
        h = 0.0008
        return _np.array([[1, 0, -lx / lz, lx / lz * h], [0, 1, -ly / lz, ly / lz * h], [0, 0, 0, h], [0, 0, 0, 1]])

    def _aggiungi_scena(self, mesh, colore, T, ombra=True, **kw):
        prop = dict(smooth_shading=True, ambient=0.22, diffuse=0.8, specular=0.25, specular_power=25)
        prop.update(kw)
        a = self.pl.add_mesh(mesh, color=colore, render=False, **prop)
        a.user_matrix = _np.array(T)
        o = None
        if ombra:
            o = self.pl.add_mesh(mesh.copy(), color="#cfd3d9", lighting=False, render=False)
            o.user_matrix = self._ombra_matrice() @ _np.array(T)
        return a, o

    def _scena(self, scena):
        if scena is None:
            chiave = None
        else:
            chiave = (tuple((o.nome, o.tipo, tuple(round(d, 4) for d in o.dim), o.colore, id(o.mesh))
                            for o in scena.oggetti) +
                      tuple((c.nome, c.tipo, json.dumps(c.a_dict(), sort_keys=True, default=str)) for c in scena.componenti))
        if chiave != self._chiave_scena:
            self._chiave_scena = chiave
            for _, a, o, _ in self.attori_scena:
                self.pl.remove_actor(a, render=False)
                if o is not None:
                    self.pl.remove_actor(o, render=False)
            self.attori_scena = []
            if scena is not None:
                for ob in scena.oggetti:
                    a, o = self._aggiungi_scena(self._mesh_oggetto(ob), msc.COLORI.get(ob.colore, "#999999"), ob.posa)
                    self.attori_scena.append((ob, a, o, "oggetto"))
                for c in scena.componenti:
                    for mesh, col, kw, tipo in self._parti_componente(c):
                        a, o = self._aggiungi_scena(mesh, col, c.posa, ombra=tipo != "zona", **kw)
                        self.attori_scena.append((c, a, o, tipo))
        if scena is None:
            return
        S = self._ombra_matrice()
        for ob, a, o, tipo in self.attori_scena:
            T = _np.array(ob.posa)
            a.user_matrix = T
            if o is not None:
                o.user_matrix = S @ T
            if tipo == "zona":
                attivo = scena.io_ingressi.get(ob.pin_uscita, 0)
                a.prop.color = "#2ca02c" if attivo else "#ffcc00"
            elif tipo == "nastro_top":
                a.prop.color = "#4a8f4a" if scena.io_uscite.get(ob.pin_comando, 0) else "#555a61"

    def _parti_componente(self, c):
        if c.tipo == "nastro":
            L, W, H = c.lunghezza, c.larghezza, c.altezza
            corpo = pv.Cube(center=(0, 0, (H - 0.004) / 2), x_length=L, y_length=W + 0.012, z_length=H - 0.004).triangulate()
            nastro = pv.Cube(center=(0, 0, H - 0.002), x_length=L - 0.004, y_length=W, z_length=0.004).triangulate()
            rulli = pv.merge([pv.Cylinder(center=(sx * (L / 2), 0, H - 0.008), direction=(0, 1, 0), radius=0.009,
                                          height=W + 0.016, resolution=24).triangulate() for sx in (-1, 1)])
            freccia = pv.Cube(center=(L / 2 - 0.03, 0, H + 0.0005), x_length=0.02, y_length=0.006, z_length=0.001).triangulate()
            return [(corpo, "#8a9099", {}, "corpo"), (nastro, "#555a61", {"specular": 0.05}, "nastro_top"),
                    (rulli, "#c0c4ca", {"specular": 0.6}, "corpo"), (freccia, "#ffffff", {"ambient": 0.6}, "corpo")]
        if c.tipo == "sensore":
            dx, dy, dz = c.dim
            palo = pv.Cube(center=(0, dy / 2 + 0.006, dz / 2 + 0.01), x_length=0.012, y_length=0.012, z_length=dz + 0.02).triangulate()
            testa = pv.Cube(center=(0, dy / 2 - 0.002, dz * 0.6), x_length=0.016, y_length=0.006, z_length=0.016).triangulate()
            zona = pv.Cube(center=(0, 0, dz / 2), x_length=dx, y_length=dy, z_length=dz).triangulate()
            return [(palo, "#3b3f46", {}, "corpo"), (testa, "#1f77b4", {}, "corpo"),
                    (zona, "#ffcc00", {"opacity": 0.16, "ambient": 0.6, "smooth_shading": False}, "zona")]
        # generatore: piattaforma con cornice dove compaiono i pezzi
        d = c.modello.get("dim", [0.025, 0.025, 0.025])
        s = max(d[0], d[1]) + 0.02
        bordi = []
        for sx, sy, lx, ly in ((0, s / 2, s, 0.004), (0, -s / 2, s, 0.004), (s / 2, 0, 0.004, s), (-s / 2, 0, 0.004, s)):
            bordi.append(pv.Cube(center=(sx, sy, -0.003), x_length=lx, y_length=ly, z_length=0.006).triangulate())
        base = pv.Cube(center=(0, 0, -0.004 - c.posa[2][3] / 2), x_length=s + 0.01, y_length=s + 0.01,
                       z_length=max(0.002, c.posa[2][3] - 0.002)).triangulate()
        return [(base, "#8a9099", {}, "corpo"), (pv.merge(bordi), msc.COLORI.get(c.modello.get("colore", "blu"), "#1f77b4"), {}, "corpo")]

    def _frame(self, frame):
        chiave = tuple((n, tuple(round(v, 4) for r in T for v in r)) for n, T in sorted(frame.items()) if n != "Mondo") if frame else None
        if chiave == self._chiave_frame:
            return
        self._chiave_frame = chiave
        for a in self.attori_frame:
            self.pl.remove_actor(a, render=False)
        self.attori_frame = []
        for n, T in (frame or {}).items():
            if n == "Mondo":
                continue
            T = _np.array(T)
            o = T[:3, 3] + _np.array([0, 0, 0.0012])
            for k, col in enumerate(("#d62728", "#2ca02c", "#1f77b4")):
                asse = pv.Cylinder(center=o + T[:3, k] * 0.02, direction=T[:3, k], radius=0.0016, height=0.04, resolution=12)
                self.attori_frame.append(self.pl.add_mesh(asse, color=col, ambient=0.5, render=False))
            self.attori_frame.append(self.pl.add_mesh(pv.Sphere(radius=0.003, center=o), color="#333333", render=False))

    def _linee(self, linee):
        chiave = tuple((len(l), tuple(round(c, 4) for c in l[0]), tuple(round(c, 4) for c in l[-1])) for l in linee if len(l) >= 2) if linee else None
        if chiave == self._chiave_linee:
            return
        self._chiave_linee = chiave
        if self.a_linee is not None:
            self.pl.remove_actor(self.a_linee, render=False)
            self.a_linee = None
        tubi = [pv.lines_from_points(_np.array(l, float)).tube(radius=0.0009, n_sides=8) for l in (linee or []) if len(l) >= 2]
        if tubi:
            self.a_linee = self.pl.add_mesh(pv.merge(tubi), color="#7b1fa2", ambient=0.5, render=False)

    def _nuvola(self, nuvola):
        chiave = len(nuvola) if nuvola else None
        if chiave == self._chiave_nuvola:
            return
        self._chiave_nuvola = chiave
        if self.a_nuvola is not None:
            self.pl.remove_actor(self.a_nuvola, render=False)
            self.a_nuvola = None
        if nuvola:
            pts = pv.PolyData(_np.array(nuvola, float))
            pts["z"] = pts.points[:, 2]
            self.a_nuvola = self.pl.add_mesh(pts, scalars="z", cmap="viridis", point_size=5, render_points_as_spheres=True,
                                             opacity=0.55, show_scalar_bar=False, lighting=False, render=False)

    def _zona(self, zona):
        chiave = tuple(round(v, 4) for v in zona) if zona else None
        if chiave == self._chiave_zona:
            return
        self._chiave_zona = chiave
        if self.a_zona is not None:
            self.pl.remove_actor(self.a_zona, render=False)
            self.a_zona = None
        if zona:
            x0, x1, y0, y1, z0, z1 = zona
            spigoli = pv.Box(bounds=(x0, x1, y0, y1, max(z0, 0.0005), z1)).extract_feature_edges(
                boundary_edges=False, feature_edges=True, manifold_edges=False, non_manifold_edges=False)
            self.a_zona = self.pl.add_mesh(spigoli.tube(radius=0.0008, n_sides=6), color="#00897b", ambient=0.6, render=False)

    def aggiorna(self, reale, obiettivo, punti_seq, sel, simulazione=False, utensile=None, punto_fisso=None,
                 scena=None, linee=None, nuvola=None, contatti=None, zona=None):
        self._utensile(utensile)
        self._scena(scena)
        self._frame(scena.frame if scena is not None else None)
        self._linee(linee)
        self._nuvola(nuvola)
        self._zona(zona)
        self.txt_sim.SetVisibility(bool(simulazione))
        corpo = self.BIANCO_SIM if simulazione else self.BIANCO
        rossi = set()
        for pezzo, _ in (contatti or []):
            rossi |= {"spalla": {1}, "braccio": {2}, "avambraccio": {3}, "polso": {4, 5, 6}, "utensile": {7}}.get(pezzo, set())
        for i, a in enumerate(self.attori):
            if i > 0:
                a.prop.color = "#ff4d4d" if i in rossi else corpo
        if 7 in rossi:
            for a in self.attori_ut:
                a.prop.color = "#ff4d4d"
        else:
            for a, col in zip(self.attori_ut, getattr(self, "_colori_ut", [])):
                a.prop.color = col
        vis = bool(reale)
        for a in self.attori + self.attori_ut + self.ombre + self.ombre_ut:
            a.SetVisibility(vis)
        if reale:
            self._posa(self.attori, self.attori_ut, reale, self.ombre, self.ombre_ut)
        # fantasma solo sui pezzi che sono davvero in un'altra posizione (> 3 mm o > 2 gradi)
        vis_g = [False] * 7
        if obiettivo:
            fr_t = cinematica_frame(obiettivo)
            fr_r = cinematica_frame(reale) if reale else None
            for i in range(1, 7):
                if fr_r is None:
                    vis_g[i] = True
                    continue
                Ta, Tb = fr_r[i], fr_t[i]
                dpos = math.sqrt(sum((Ta[r][3] - Tb[r][3]) ** 2 for r in range(3)))
                cosang = (sum(Ta[r][c] * Tb[r][c] for r in range(3) for c in range(3)) - 1) / 2
                dang = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
                vis_g[i] = dpos > 0.003 or dang > 2.0
            for i in range(2, 7):          # se un pezzo e' spostato, lo sono anche quelli dopo
                vis_g[i] = vis_g[i] or vis_g[i - 1]
            self._posa(self.fantasmi, self.fantasmi_ut, obiettivo)
        for i, a in enumerate(self.fantasmi):
            a.SetVisibility(vis_g[i] if i > 0 else False)
        for a in self.fantasmi_ut:
            a.SetVisibility(vis_g[6])
        # stella e selezione
        self.a_stella.SetVisibility(bool(punto_fisso))
        if punto_fisso:
            self.a_stella.position = tuple(punto_fisso)
        self.a_sel.SetVisibility(bool(sel))
        if sel:
            self.a_sel.position = tuple(sel)
        # percorso della sequenza
        chiave = tuple(tuple(round(c, 4) for c in p) for p in punti_seq) if punti_seq else None
        if chiave != self._chiave_seq:
            self._chiave_seq = chiave
            if self.a_seq is not None:
                self.pl.remove_actor(self.a_seq, render=False)
                self.a_seq = None
            if punti_seq and len(punti_seq) >= 1:
                pts = _np.array(punti_seq, float)
                parti = [pv.PolyData(pts).glyph(geom=pv.Sphere(radius=0.004), scale=False, orient=False)]
                if len(pts) >= 2:
                    linea = pv.lines_from_points(pts)
                    parti.append(linea.tube(radius=0.0012, n_sides=10))
                self.a_seq = self.pl.add_mesh(pv.merge(parti), color="#1f77b4", smooth_shading=True,
                                              ambient=0.4, render=False)
        self.mostra()


# ============================================================ adattatore esecutore <-> pannello
class RobotPannello:
    """Collega l'esecutore dei programmi al pannello: braccio reale o simulato, stazione, PLC, visione."""

    def __init__(self, p, par):
        self.p, self.par = p, par
        self.tcp_mm = par["tcp"]
        self.frame = p.scena.frame
        self.velocita = par["vel"]
        self.lineare = par["lineare"]
        self.indice = par["da"]

    def _v(self, v):
        return min(int(v), VEL_MAX_PROVA) if self.par["prova"] else int(v)

    def angoli(self):
        p = self.p
        if p.simulazione:
            return list(p.sim_target or p.sim_angoli)
        for _ in range(6):
            a = p._serial("get_angles")
            if isinstance(a, list) and len(a) == 6:
                p.reale_angoli = a
                return list(a)
            time.sleep(0.1)
        if p.reale_angoli:
            return list(p.reale_angoli)
        raise ErroreProgramma(self.indice, "il braccio non restituisce gli angoli")

    def muovi_giunti(self, q, vel):
        p = self.p
        p._controlla_zona(q)
        p._serial("send_angles", [round(a, 2) for a in q], self._v(vel))
        p._attendi_arrivo(q)

    def esegui_percorso(self, perc, dt):
        p = self.p
        vel = self._v(max(self.velocita, 50))
        for k, q in enumerate(perc):
            if p.stop_flag.is_set():
                raise Interrotto()
            if k % 3 == 0:
                p._controlla_zona(q)
                if p.simulazione:
                    p._controlla_collisione_sim(q)
            p._send_async([round(a, 2) for a in q], vel)
            p._vista_dirty = True
            time.sleep(dt)
        if perc:
            p._attendi_arrivo(perc[-1])

    def muovi_coords(self, c, vel, lineare):
        p = self.p
        p._serial("send_coords", c, self._v(vel), 1 if lineare else 0)
        p._attendi_arrivo(c, coordinate=True)

    def utensile(self, az, val):
        p = self.p
        q = list(p.sim_target or p.sim_angoli) if p.simulazione else (p.reale_angoli or p._angoli_cursori())
        T = frame_tcp(q, self.tcp_mm)
        if az in ("apri", "chiudi"):
            cfg = self.par["pinza"]
            p._manda_pinza(cfg["chiusa"] if az == "chiudi" else cfg["aperta"], cfg)
            self.attendi(1.0)
        elif az == "pinza a valore":
            p._manda_pinza(val if val is not None else 50, self.par["pinza"])
            self.attendi(1.0)
        elif az == "aspira":
            p._pompa_aspira(self.par["pompa"])
            self.attendi(0.8)
        elif az == "rilascia":
            p._pompa_rilascia(self.par["pompa"])
        # gemello digitale: la stazione segue prese e rilasci (reale e simulazione)
        if az in ("chiudi", "aspira"):
            o = p.scena.prendi(T)
            if o:
                p.msg(f"Preso: {o.nome}")
        elif az in ("apri", "rilascia"):
            o = p.scena.rilascia()
            if o:
                p.msg(f"Rilasciato: {o.nome}")
        p._vista_dirty = True

    def uscita(self, pin, v):
        self.p._serial("set_basic_output", pin, v)

    def ingresso(self, pin):
        return self.p._serial("get_basic_input", pin)

    def plc_get(self, bit):
        plc = self.p.plc
        return plc.coils[bit] if plc and plc.attivo else 0

    def plc_set(self, bit, v):
        plc = self.p.plc
        if plc and plc.attivo:
            with plc.lock:
                plc.discrete[bit] = 1 if v else 0

    def attendi(self, s):
        fine = time.time() + s
        while time.time() < fine:
            if self.p.stop_flag.is_set():
                raise Interrotto()
            time.sleep(0.03)

    def fermato(self):
        return self.p.stop_flag.is_set()

    def msg(self, t):
        self.p.msg(t)

    def avviso(self, i, t):
        self.p.msg("Avviso · " + t)

    def passo(self, i, e):
        p = self.p
        self.indice = i
        p.passo_corrente = i
        p.after(0, lambda k=i: p._ridisegna(k))
        p.msg(f"{i + 1}/{len(p.sequenza)} · {e['nome']} · {descrivi(e)}")
        if self.par["prova"] and e["tipo"] not in ("etichetta", "contatore", "salta"):
            if not p._conferma_da_thread(f"Eseguo '{e['nome']}'?\n{descrivi(e)}"):
                p.stop_flag.set()
                raise Interrotto()

    def rileva_pezzo(self, colore, frame):
        return self.p._rileva_pezzo(colore, frame)


# ============================================================ finestra
class Pannello(FunzioniPro, tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("RoboArm Studio — mechArm 270 M5")
        self.geometry("1560x900")
        self.minsize(1320, 780)

        self.mc = None
        self.porta = "COM3"
        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.in_riproduzione = False
        self.registrando = False
        self.sequenza = []
        self.file_corrente = None

        self.reale_angoli = None
        self.reale_coords = None
        self.calib = None             # (phi, dx, dy, dz): coordinate robot -> vista 3D
        self.cursori_cambiati = False
        self.live_target = None
        self.live_event = threading.Event()
        self.ultimo_live = 0.0
        self.passo_indice = 0
        self.stato_led = None
        self._vista_dirty = True
        self.lettura_attiva = True
        # simulazione
        self.simulazione = False
        self.sim_angoli = [0.0] * 6
        self.sim_target = None
        self.sim_vel = 30
        self.sim_coords_target = None
        self.sim_pinza = 50
        self._calib_salvata = 0.0
        self._carica_calibrazione()
        self.pinza_attuale = 50
        self.punto_fisso = None
        self.pf_q = None              # ultima posa valida con la punta sulla stella
        self.coda_vincolo = collections.deque()
        self._vincolo_ultimo_input = 0.0
        self._vincolo_target = None
        self._vincolo_compensato = True
        self.pose_calib_tcp = []
        self._vincolo_in_corso = False
        self._vincolo_giunto = None
        self.imp = self._carica_impostazioni()
        lat = self.imp.get("tcp_laterale")
        if isinstance(lat, list) and len(lat) == 2:
            TCP_LATERALE[0], TCP_LATERALE[1] = float(lat[0]), float(lat[1])
        tipo_robot = self.imp.get("robot", "mecharm")
        if tipo_robot in mrobot.TIPI_FAIDATE:
            self.profilo_robot = mrobot.completa_profilo(self.imp.get(self._chiave_profilo(tipo_robot))
                                                         or mrobot.profilo_predefinito(tipo_robot))
        else:
            self.profilo_robot = mrobot.profilo_predefinito("mecharm")
        self.diy = self.profilo_robot["tipo"] in mrobot.TIPI_FAIDATE
        mrobot.applica_profilo(self.profilo_robot)
        self._init_pro()

        self._costruisci_gui()
        if self.diy:
            self.title(f"RoboArm Studio — {self.profilo_robot['nome']}")
            pz = self.profilo_robot.get("pompa")
            if pz:
                self.var_pin_pompa.set(pz["pin_pompa"])
                self.var_pin_valvola.set(pz["pin_valvola"])
                self.var_attivo_basso.set(bool(pz["attivo_basso"]))
        self._aggiorna_porte()
        self._ridisegna()
        threading.Thread(target=self._worker_diretta, daemon=True).start()
        threading.Thread(target=self._worker_lettura, daemon=True).start()
        threading.Thread(target=self._worker_simulazione, daemon=True).start()
        threading.Thread(target=self._worker_vincolo, daemon=True).start()
        threading.Thread(target=self._worker_salute, daemon=True).start()
        self.after(50, self._ciclo_diretta)
        self.after(250, self._ciclo_gui)
        self.bind_all("<KeyPress>", self._tasto)
        self.protocol("WM_DELETE_WINDOW", self._chiudi)

        if IMPORT_ERROR:
            messagebox.showerror("pymycobot mancante",
                                 "Non riesco a importare pymycobot:\n" + IMPORT_ERROR +
                                 "\n\nInstallalo con:\npython -m pip install \"pymycobot>=3.6\"")

    # ================================================================ GUI
    def _costruisci_gui(self):
        st = ttk.Style(self)
        try:
            st.theme_use("vista")
        except tk.TclError:
            pass
        st.configure("Big.TButton", padding=5)
        st.configure("Stop.TButton", foreground="#b00000", padding=6, font=("Segoe UI", 10, "bold"))
        st.configure("Jog.TButton", padding=2, width=5)

        # ---------------- barra superiore
        barra = ttk.Frame(self, padding=6)
        barra.pack(fill="x")
        ttk.Label(barra, text="Porta:").pack(side="left")
        self.cb_porta = ttk.Combobox(barra, width=32, state="normal" if self.diy else "readonly")
        self.cb_porta.pack(side="left", padx=4)
        ttk.Button(barra, text="↻", width=3, command=self._aggiorna_porte).pack(side="left")
        self.btn_conn = ttk.Button(barra, text="Connetti", command=self._connetti)
        self.btn_conn.pack(side="left", padx=8)
        self.lbl_stato = ttk.Label(barra, text="● Non connesso", foreground="#b00000")
        self.lbl_stato.pack(side="left", padx=6)
        self.var_sim = tk.BooleanVar(value=False)
        st.configure("Sim.TCheckbutton", foreground="#d35400", font=("Segoe UI", 10, "bold"))
        ttk.Checkbutton(barra, text="SIMULAZIONE (non invia al braccio)", style="Sim.TCheckbutton",
                        variable=self.var_sim, command=self._toggle_sim).pack(side="left", padx=(16, 0))
        self.var_prova = tk.BooleanVar(value=False)
        ttk.Checkbutton(barra, text=f"Modalità prova (max {VEL_MAX_PROVA}%, conferma ogni passo)",
                        variable=self.var_prova).pack(side="left", padx=16)
        ttk.Button(barra, text="■ STOP  (Spazio)", style="Stop.TButton", command=self._stop).pack(side="right")
        ttk.Label(barra, text="Velocità").pack(side="right", padx=(12, 2))
        self.var_vel = tk.IntVar(value=30)
        self.lbl_vel = ttk.Label(barra, text="30", width=4)
        self.lbl_vel.pack(side="right")
        ttk.Scale(barra, from_=5, to=100, variable=self.var_vel, length=140,
                  command=lambda _=None: self.lbl_vel.config(text=f"{self.var_vel.get()}")).pack(side="right")

        # ---------------- tre colonne
        corpo = ttk.PanedWindow(self, orient="horizontal")
        corpo.pack(fill="both", expand=True, padx=6, pady=(0, 4))
        sx = ttk.Frame(corpo)
        centro = ttk.Frame(corpo)
        dx = ttk.Frame(corpo)
        corpo.add(sx, weight=0)
        corpo.add(centro, weight=1)
        corpo.add(dx, weight=0)

        nb = Navigatore(sx)
        nb.pack(fill="both", expand=True)
        self.nb = nb
        self._tab_giunti(nb)
        self._tab_cartesiano(nb)
        self._tab_utensili(nb)
        self._tab_stazione(nb)
        self._tab_io(nb)
        self._tab_plc(nb)
        self._tab_visione(nb)
        self._tab_analisi(nb)
        self._tab_stato(nb)
        self._vista_3d(centro)
        self._pannello_sequenza(dx)
        self._cambia_utensile(nuovo=False)

        self.var_msg = tk.StringVar(value="Schermo M5 su Transponder → USB UART, alimentatore collegato, poi Connetti.")
        ttk.Label(self, textvariable=self.var_msg, relief="sunken", anchor="w", padding=4).pack(fill="x", side="bottom")

    # ---------------------------------------------------------- scheda Giunti
    def _tab_giunti(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="🦾  Giunti")
        f.columnconfigure(2, weight=1)
        ttk.Label(f, text="Passo").grid(row=0, column=0, sticky="w")
        self.cb_passo_g = ttk.Combobox(f, values=["1", "5", "10"], width=4, state="readonly")
        self.cb_passo_g.set("5")
        self.cb_passo_g.grid(row=0, column=1, sticky="w")
        ttk.Label(f, text="gradi  (−/+ muovono subito il braccio)").grid(row=0, column=2, columnspan=3, sticky="w")
        self.var_giunti, self.lbl_valori = [], []
        for i, (nome, (lo, hi)) in enumerate(zip(NOMI_GIUNTI, LIMITI)):
            r = i + 1
            ttk.Label(f, text=nome, width=13).grid(row=r, column=0, columnspan=2, sticky="w", pady=3)
            ttk.Button(f, text="−", width=3, command=lambda k=i: self._jog_giunto(k, -1)).grid(row=r, column=1, sticky="e")
            v = tk.DoubleVar(value=0.0)
            sc = ttk.Scale(f, from_=lo, to=hi if hi > lo else lo + 0.001, variable=v,
                           command=lambda _=None, k=i: self._cursore_mosso(k))
            sc.grid(row=r, column=2, sticky="ew", padx=4)
            if hi - lo < 1e-6 or (i == 4 and mcore.ACCOPPIAMENTO_J5 is not None):
                sc.state(["disabled"])
            ttk.Button(f, text="+", width=3, command=lambda k=i: self._jog_giunto(k, 1)).grid(row=r, column=3)
            lbl = ttk.Label(f, text="0.0°", width=7, anchor="e")
            lbl.grid(row=r, column=4)
            self.var_giunti.append(v)
            self.lbl_valori.append(lbl)
        r = 8
        self.var_diretta = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text=f"Movimento in diretta mentre sposto i cursori (vel. min {VEL_MIN_DIRETTA})",
                        variable=self.var_diretta).grid(row=r, column=0, columnspan=5, sticky="w", pady=(8, 4))
        bt = ttk.Frame(f)
        bt.grid(row=r + 1, column=0, columnspan=5, sticky="ew")
        for c in range(3):
            bt.columnconfigure(c, weight=1)
        ttk.Button(bt, text="Invia posa", style="Big.TButton", command=self._invia_cursori).grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(bt, text="Home (0°)", style="Big.TButton", command=self._home).grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(bt, text="Leggi posa", style="Big.TButton", command=self._leggi_posa).grid(row=0, column=2, sticky="ew", padx=2, pady=2)
        ttk.Button(bt, text="Sblocca servi", command=self._sblocca).grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(bt, text="Blocca servi", command=self._blocca).grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(bt, text="Cursori = reale", command=self._cursori_da_reale).grid(row=1, column=2, sticky="ew", padx=2, pady=2)

        vf = ttk.LabelFrame(f, text=" Punta fissa (la stella fa da perno) ", padding=6)
        vf.grid(row=r + 2, column=0, columnspan=5, sticky="ew", pady=(10, 0))
        rv = ttk.Frame(vf)
        rv.pack(fill="x")
        ttk.Button(rv, text="📌 Fissa la punta qui", command=self._pf_fissa).pack(side="left")
        ttk.Button(rv, text="Libera", command=self._pf_libera).pack(side="left", padx=4)
        self.var_vincolo = tk.BooleanVar(value=False)
        ttk.Checkbutton(vf, text="Mantieni la punta sulla stella: muovi un giunto qualsiasi,\n"
                                 "gli altri si adattano e la punta resta ferma nello spazio",
                        variable=self.var_vincolo, command=self._toggle_vincolo).pack(anchor="w", pady=(6, 0))
        self.var_compensa = tk.BooleanVar(value=True)
        ttk.Checkbutton(vf, text="A fine movimento compensa il cedimento dei servi",
                        variable=self.var_compensa).pack(anchor="w")
        self.lbl_vincolo = ttk.Label(vf, text="Prima fissa la punta, poi attiva l'opzione.\n"
                                             "Per la massima precisione calibra la pinza (scheda Utensili).",
                                     foreground="#555", justify="left")
        self.lbl_vincolo.pack(anchor="w")

        rg = ttk.LabelFrame(f, text=" Registra percorso a mano ", padding=6)
        rg.grid(row=r + 3, column=0, columnspan=5, sticky="ew", pady=(10, 0))
        ttk.Label(rg, text="Sblocca i servi, premi Registra, muovi il braccio con le mani, poi Ferma.\n"
                           "Il percorso viene aggiunto alla sequenza.", foreground="#555").pack(anchor="w")
        self.btn_reg = ttk.Button(rg, text="● Registra", style="Big.TButton", command=self._registra)
        self.btn_reg.pack(fill="x", pady=(6, 0))

    # ------------------------------------------------------- scheda Cartesiano
    def _tab_cartesiano(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="✥  Cartesiano")
        self.tab_cart = f
        pos = ttk.LabelFrame(f, text=" Posizione punta (dal braccio) ", padding=6)
        pos.pack(fill="x")
        self.lbl_coord = []
        for i, a in enumerate(ASSI):
            ttk.Label(pos, text=a, width=3).grid(row=i // 3, column=(i % 3) * 2, sticky="e")
            l = ttk.Label(pos, text="---", width=8, anchor="e", font=("Consolas", 10))
            l.grid(row=i // 3, column=(i % 3) * 2 + 1, padx=(0, 10))
            self.lbl_coord.append(l)

        jg = ttk.LabelFrame(f, text=" Sposta la punta ", padding=6)
        jg.pack(fill="x", pady=8)
        top = ttk.Frame(jg)
        top.pack(fill="x")
        ttk.Label(top, text="Passo").pack(side="left")
        self.cb_passo_c = ttk.Combobox(top, values=["1", "5", "10", "20", "50"], width=4, state="readonly")
        self.cb_passo_c.set("10")
        self.cb_passo_c.pack(side="left", padx=4)
        ttk.Label(top, text="mm / gradi").pack(side="left")
        self.var_lineare = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Movimento lineare", variable=self.var_lineare).pack(side="right")
        g = ttk.Frame(jg)
        g.pack(pady=6)
        for i, a in enumerate(ASSI):
            r, c = i % 3, (i // 3) * 3
            ttk.Button(g, text=f"{a} −", style="Jog.TButton", command=lambda k=i: self._jog_cart(k, -1)).grid(row=r, column=c, padx=2, pady=2)
            ttk.Button(g, text=f"{a} +", style="Jog.TButton", command=lambda k=i: self._jog_cart(k, 1)).grid(row=r, column=c + 1, padx=2, pady=2)
            if c == 0:
                ttk.Label(g, text="   ").grid(row=r, column=2)
        ttk.Label(jg, text="Tastiera (con questa scheda aperta): frecce = X / Y,  PagSu / PagGiù = Z",
                  foreground="#555").pack()

        vai = ttk.LabelFrame(f, text=" Vai a coordinate ", padding=6)
        vai.pack(fill="x")
        self.ent_coord = []
        for i, a in enumerate(ASSI):
            ttk.Label(vai, text=a).grid(row=i // 3 * 2, column=i % 3, sticky="w")
            e = ttk.Entry(vai, width=9)
            e.insert(0, "0")
            e.grid(row=i // 3 * 2 + 1, column=i % 3, padx=2, pady=(0, 4))
            self.ent_coord.append(e)
        bb = ttk.Frame(vai)
        bb.grid(row=4, column=0, columnspan=3, sticky="ew")
        bb.columnconfigure(0, weight=1)
        bb.columnconfigure(1, weight=1)
        ttk.Button(bb, text="Copia posizione attuale", command=self._coord_da_reale).grid(row=0, column=0, sticky="ew", padx=2)
        ttk.Button(bb, text="Vai", style="Big.TButton", command=self._vai_coord).grid(row=0, column=1, sticky="ew", padx=2)
        ttk.Button(f, text="+ Aggiungi posa in coordinate alla sequenza", command=self._aggiungi_coord).pack(fill="x", pady=(8, 4))

        pf = ttk.LabelFrame(f, text=" Punta fissa: il braccio si muove, la punta resta lì ", padding=6)
        pf.pack(fill="x", pady=(6, 0))
        r0 = ttk.Frame(pf)
        r0.pack(fill="x")
        ttk.Button(r0, text="📌 Fissa la punta qui", command=self._pf_fissa).pack(side="left")
        ttk.Button(r0, text="Libera", command=self._pf_libera).pack(side="left", padx=4)
        ttk.Label(r0, text="Passo").pack(side="left", padx=(10, 2))
        self.cb_passo_pf = ttk.Combobox(r0, values=["2", "5", "10", "15"], width=3, state="readonly")
        self.cb_passo_pf.set("5")
        self.cb_passo_pf.pack(side="left")
        ttk.Label(r0, text="°").pack(side="left")
        self.lbl_pf = ttk.Label(pf, text="Punta non fissata", foreground="#555")
        self.lbl_pf.pack(anchor="w", pady=(4, 2))
        g = ttk.Frame(pf)
        g.pack()
        comandi = [("Pinza più in giù", "giu", 1), ("Pinza più in su", "giu", -1),
                   ("Pinza verso sinistra", "lato", 1), ("Pinza verso destra", "lato", -1),
                   ("Gira la pinza ⟲", "ruota", 1), ("Gira la pinza ⟳", "ruota", -1)]
        for k, (testo, tipo, segno) in enumerate(comandi):
            ttk.Button(g, text=testo, width=17, command=lambda t=tipo, sg=segno: self._pf_passo(t, sg)
                       ).grid(row=k // 2, column=k % 2, padx=2, pady=2)
        ttk.Label(pf, text="Sposta la punta senza cambiare inclinazione (passo in mm come sopra):",
                  foreground="#555").pack(anchor="w", pady=(6, 2))
        g2 = ttk.Frame(pf)
        g2.pack()
        for k, a in enumerate("XYZ"):
            ttk.Button(g2, text=f"{a} −", style="Jog.TButton", command=lambda i=k: self._pf_sposta(i, -1)).grid(row=0, column=2 * k, padx=2)
            ttk.Button(g2, text=f"{a} +", style="Jog.TButton", command=lambda i=k: self._pf_sposta(i, 1)).grid(row=0, column=2 * k + 1, padx=(0, 8))

    # ---------------------------------------------------------- scheda Utensili
    def _tab_utensili(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="✋  Utensili")
        um = ttk.LabelFrame(f, text=" Utensile montato ", padding=6)
        um.pack(fill="x", pady=(0, 10))
        self.cb_utensile = ttk.Combobox(um, values=list(UTENSILI_MONTATI), state="readonly", width=24)
        nome = self.imp.get("utensile", "Pinza flessibile (rossa)")
        self.cb_utensile.set(nome if nome in UTENSILI_MONTATI else list(UTENSILI_MONTATI)[0])
        self.cb_utensile.grid(row=0, column=0, columnspan=2, sticky="w")
        self.cb_utensile.bind("<<ComboboxSelected>>", lambda e: self._cambia_utensile(nuovo=True))
        ttk.Label(um, text="Lunghezza fino al punto di presa (mm)").grid(row=1, column=0, sticky="w", pady=(6, 0))
        self.var_tcp = tk.IntVar(value=int(self.imp.get("tcp", UTENSILI_MONTATI[self.cb_utensile.get()]["tcp"])))
        ttk.Spinbox(um, from_=0, to=250, width=6, textvariable=self.var_tcp,
                    command=self._salva_impostazioni).grid(row=1, column=1, sticky="w", padx=4, pady=(6, 0))
        self.var_tcp.trace_add("write", lambda *a: self._segna_vista())
        ttk.Label(um, text="Misurala dalla faccia della flangia al centro della presa\n"
                           "(dita chiuse o bordo della ventosa). Serve per la 'punta fissa'.",
                  foreground="#555", justify="left").grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))
        cal = ttk.Frame(um)
        cal.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ttk.Button(cal, text="Calibra la punta…", command=self._calibrazione_tcp).pack(side="left")
        self.lbl_cal_tcp = ttk.Label(cal, text="", foreground="#555")
        self.lbl_cal_tcp.pack(side="left", padx=6)
        pz = ttk.LabelFrame(f, text=" Pinza ", padding=6)
        self.fr_pinza = pz
        pz.pack(fill="x")
        pz.columnconfigure(1, weight=1)
        r0 = ttk.Frame(pz)
        r0.grid(row=0, column=0, columnspan=4, sticky="ew")
        ttk.Label(r0, text="Tipo").pack(side="left")
        self.cb_pinza = ttk.Combobox(r0, values=list(PINZE), state="readonly", width=15)
        self.cb_pinza.current(0)
        self.cb_pinza.pack(side="left", padx=(4, 12))
        ttk.Label(r0, text="Velocità").pack(side="left")
        self.var_vel_pinza = tk.IntVar(value=70)
        ttk.Spinbox(r0, from_=1, to=100, width=5, textvariable=self.var_vel_pinza).pack(side="left", padx=4)
        ttk.Label(pz, text="Apertura").grid(row=1, column=0, sticky="w", pady=(8, 2))
        self.var_apertura = tk.IntVar(value=50)
        sc = ttk.Scale(pz, from_=0, to=100, variable=self.var_apertura,
                       command=lambda _=None: self.lbl_apertura.config(text=f"{int(self.var_apertura.get())}"))
        sc.grid(row=1, column=1, sticky="ew", padx=6, pady=(8, 2))
        sc.bind("<ButtonRelease-1>", lambda e: self._pinza_valore(int(self.var_apertura.get())))
        self.lbl_apertura = ttk.Label(pz, text="50", width=4, anchor="e")
        self.lbl_apertura.grid(row=1, column=2, pady=(8, 2))
        ttk.Button(pz, text="Leggi", width=7, command=self._leggi_pinza).grid(row=1, column=3, padx=(4, 0), pady=(8, 2))
        lim = ttk.Frame(pz)
        lim.grid(row=2, column=0, columnspan=4, sticky="ew", pady=4)
        self.var_pinza_aperta = tk.IntVar(value=100)
        self.var_pinza_chiusa = tk.IntVar(value=0)
        ttk.Label(lim, text="Aperta =").pack(side="left")
        ttk.Spinbox(lim, from_=0, to=100, width=4, textvariable=self.var_pinza_aperta).pack(side="left", padx=2)
        ttk.Button(lim, text="← attuale", width=9,
                   command=lambda: self.var_pinza_aperta.set(int(self.var_apertura.get()))).pack(side="left", padx=(0, 12))
        ttk.Label(lim, text="Chiusa =").pack(side="left")
        ttk.Spinbox(lim, from_=0, to=100, width=4, textvariable=self.var_pinza_chiusa).pack(side="left", padx=2)
        ttk.Button(lim, text="← attuale", width=9,
                   command=lambda: self.var_pinza_chiusa.set(int(self.var_apertura.get()))).pack(side="left")
        cmd = ttk.Frame(pz)
        cmd.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        for c in range(3):
            cmd.columnconfigure(c, weight=1)
        ttk.Button(cmd, text="Apri", style="Big.TButton", command=lambda: self._pinza(0)).grid(row=0, column=0, sticky="ew", padx=2)
        ttk.Button(cmd, text="Chiudi", style="Big.TButton", command=lambda: self._pinza(1)).grid(row=0, column=1, sticky="ew", padx=2)
        ttk.Button(cmd, text="Calibra zero…", command=self._calibra_pinza).grid(row=0, column=2, sticky="ew", padx=2)

        pm = ttk.LabelFrame(f, text=" Pompa a ventosa ", padding=6)
        self.fr_pompa = pm
        pm.pack(fill="x", pady=(12, 0))
        for c in range(3):
            pm.columnconfigure(c, weight=1)
        ttk.Button(pm, text="Aspira (pompa ON)", style="Big.TButton", command=self._aspira).grid(row=0, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        ttk.Button(pm, text="Rilascia (aria)", style="Big.TButton", command=self._rilascia).grid(row=0, column=2, sticky="ew", padx=2, pady=2)
        ttk.Button(pm, text="Pompa OFF", command=lambda: self._io_manuale("pompa", False)).grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(pm, text="Valvola apri", command=lambda: self._io_manuale("valvola", True)).grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(pm, text="Valvola chiudi", command=lambda: self._io_manuale("valvola", False)).grid(row=1, column=2, sticky="ew", padx=2, pady=2)
        cfgp = ttk.Frame(pm)
        cfgp.grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.var_pin_pompa = tk.IntVar(value=PIN_POMPA)
        self.var_pin_valvola = tk.IntVar(value=PIN_VALVOLA)
        self.var_attivo_basso = tk.BooleanVar(value=True)
        ttk.Label(cfgp, text="Pin pompa").pack(side="left")
        ttk.Spinbox(cfgp, from_=0, to=40, width=4, textvariable=self.var_pin_pompa).pack(side="left", padx=(2, 10))
        ttk.Label(cfgp, text="Pin valvola").pack(side="left")
        ttk.Spinbox(cfgp, from_=0, to=40, width=4, textvariable=self.var_pin_valvola).pack(side="left", padx=(2, 10))
        ttk.Checkbutton(cfgp, text="Attivo con 0", variable=self.var_attivo_basso).pack(side="left")

    # --------------------------------------------------------------- scheda I/O
    def _tab_io(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="⚡  I/O")
        ttk.Label(f, text="Pin della Basic M5 per sensori, pulsanti e PLC.\n"
                          "Verifica sullo schema quali pin sono liberi (2 e 5 sono della pompa).\n"
                          "Collega il PLC tramite relè o optoisolatore: la Basic lavora a 3,3 V.",
                  foreground="#555", justify="left").pack(anchor="w")

        ing = ttk.LabelFrame(f, text=" Ingressi ", padding=6)
        ing.pack(fill="x", pady=8)
        ttk.Label(ing, text="Pin da leggere (separati da spazio)").grid(row=0, column=0, sticky="w")
        self.ent_pin_in = ttk.Entry(ing, width=14)
        self.ent_pin_in.insert(0, "35 36")
        self.ent_pin_in.grid(row=0, column=1, padx=4)
        ttk.Button(ing, text="Leggi", command=self._leggi_ingressi).grid(row=0, column=2)
        self.lbl_ingressi = ttk.Label(ing, text="—", font=("Consolas", 10))
        self.lbl_ingressi.grid(row=1, column=0, columnspan=3, sticky="w", pady=(6, 0))

        usc = ttk.LabelFrame(f, text=" Uscite ", padding=6)
        usc.pack(fill="x")
        ttk.Label(usc, text="Pin").grid(row=0, column=0)
        self.var_pin_out = tk.IntVar(value=26)
        ttk.Spinbox(usc, from_=0, to=40, width=4, textvariable=self.var_pin_out).grid(row=0, column=1, padx=4)
        ttk.Button(usc, text="Uscita = 0", command=lambda: self._uscita_manuale(0)).grid(row=0, column=2, padx=2)
        ttk.Button(usc, text="Uscita = 1", command=lambda: self._uscita_manuale(1)).grid(row=0, column=3, padx=2)

        sq = ttk.LabelFrame(f, text=" Aggiungi alla sequenza ", padding=6)
        sq.pack(fill="x", pady=8)
        ttk.Label(sq, text="Attendi che il pin").grid(row=0, column=0, sticky="w")
        self.var_att_pin = tk.IntVar(value=35)
        ttk.Spinbox(sq, from_=0, to=40, width=4, textvariable=self.var_att_pin).grid(row=0, column=1, padx=2)
        ttk.Label(sq, text="valga").grid(row=0, column=2)
        self.var_att_val = tk.IntVar(value=1)
        ttk.Spinbox(sq, from_=0, to=1, width=3, textvariable=self.var_att_val).grid(row=0, column=3, padx=2)
        ttk.Label(sq, text="max s (0 = sempre)").grid(row=1, column=0, sticky="w")
        self.var_att_to = tk.DoubleVar(value=0)
        ttk.Spinbox(sq, from_=0, to=600, width=5, textvariable=self.var_att_to).grid(row=1, column=1, padx=2)
        ttk.Button(sq, text="+ Attendi ingresso", command=self._aggiungi_attendi).grid(row=1, column=2, columnspan=2, sticky="ew", pady=2)
        ttk.Separator(sq).grid(row=2, column=0, columnspan=4, sticky="ew", pady=6)
        ttk.Label(sq, text="Imposta il pin").grid(row=3, column=0, sticky="w")
        self.var_usc_pin = tk.IntVar(value=26)
        ttk.Spinbox(sq, from_=0, to=40, width=4, textvariable=self.var_usc_pin).grid(row=3, column=1, padx=2)
        ttk.Label(sq, text="a").grid(row=3, column=2)
        self.var_usc_val = tk.IntVar(value=1)
        ttk.Spinbox(sq, from_=0, to=1, width=3, textvariable=self.var_usc_val).grid(row=3, column=3, padx=2)
        ttk.Button(sq, text="+ Imposta uscita", command=self._aggiungi_uscita).grid(row=4, column=2, columnspan=2, sticky="ew", pady=2)

        led = ttk.LabelFrame(f, text=" LED della base ", padding=6)
        led.pack(fill="x")
        for nome, rgb in [("Verde", (0, 255, 0)), ("Blu", (0, 80, 255)), ("Rosso", (255, 0, 0)),
                          ("Giallo", (255, 180, 0)), ("Spento", (0, 0, 0))]:
            ttk.Button(led, text=nome, width=7, command=lambda c=rgb: self._led(c)).pack(side="left", padx=2)
        self.var_led_auto = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="LED di stato automatico (verde pronto, blu movimento, rosso STOP,\n"
                                "giallo registrazione, viola attesa ingresso)",
                        variable=self.var_led_auto).pack(anchor="w", pady=4)

    # -------------------------------------------------------------- scheda Stato
    def _tab_stato(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="🩺  Stato")
        self.var_lettura = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Leggi continuamente la posizione reale", variable=self.var_lettura).pack(anchor="w")
        rl = ttk.LabelFrame(f, text=" Posizione reale ", padding=6)
        rl.pack(fill="x", pady=6)
        self.lbl_reale = ttk.Label(rl, text="—", font=("Consolas", 10), justify="left")
        self.lbl_reale.pack(anchor="w")
        dg = ttk.LabelFrame(f, text=" Diagnostica ", padding=6)
        dg.pack(fill="both", expand=True)
        b = ttk.Frame(dg)
        b.pack(fill="x")
        ttk.Button(b, text="Leggi diagnostica", command=self._diagnostica).pack(side="left")
        ttk.Button(b, text="Cancella errori", command=lambda: self._comando_semplice("clear_error_information", "Errori cancellati.")).pack(side="left", padx=6)
        self.txt_diag = tk.Text(dg, height=10, width=50, font=("Consolas", 9))
        self.txt_diag.pack(fill="both", expand=True, pady=(6, 0))
        self._sezione_classe(f)
        self._sezione_robot(f)

    # ---------------------------------------------------------------- vista 3D
    def _vista_3d(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x")
        ttk.Label(top, text="Vista 3D", font=("Segoe UI", 10, "bold")).pack(side="left", padx=4)
        self.var_mostra_obiet = tk.BooleanVar(value=True)
        self.var_mostra_seq = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Obiettivo (cursori)", variable=self.var_mostra_obiet,
                        command=self._segna_vista).pack(side="left", padx=6)
        ttk.Checkbutton(top, text="Percorso sequenza", variable=self.var_mostra_seq,
                        command=self._segna_vista).pack(side="left", padx=6)
        self.modello = carica_modello() if HAS_MPL and not self.diy else None
        self.vista_foto = self.vista_mpl = None
        area = ttk.Frame(parent)
        area.pack(fill="both", expand=True)
        self.fr_foto = ttk.Frame(area)
        self.fr_mpl = ttk.Frame(area)
        hd = carica_modello_hd()
        if self.diy and HAS_PV:
            try:
                hd = (mrobot.modello_hd_maxarm if self.profilo_robot["tipo"] == "maxarm" else mrobot.modello_hd)(self.profilo_robot)
            except Exception as e:
                print("modello del braccio:", e)
                hd = None
        if hd is not None:
            try:
                self.vista_foto = VistaFoto(self.fr_foto, hd)
            except Exception as e:      # scheda video / OpenGL non adatti: si usa la vista semplice
                self.vista_foto = None
                print("Vista fotorealistica non disponibile:", e)
        if HAS_MPL:
            fig = Figure(figsize=(6, 6), dpi=90)
            self.vista_mpl = Vista3D(fig, self.modello)
            self.canvas = FigureCanvasTkAgg(fig, master=self.fr_mpl)
            self.canvas.get_tk_widget().pack(fill="both", expand=True)
        scelte = (["fotorealistico"] if self.vista_foto else []) + \
                 (["dettagliato", "leggero"] if self.vista_mpl and self.modello else []) + \
                 (["scheletro"] if self.vista_mpl else [])
        self.cb_modello = ttk.Combobox(top, values=scelte or ["—"], state="readonly", width=13)
        pref = self.imp.get("vista")
        self.cb_modello.set(pref if pref in scelte else (scelte[0] if scelte else "—"))
        self.cb_modello.bind("<<ComboboxSelected>>", lambda e: self._cambia_modello())
        ttk.Label(top, text="Modello").pack(side="left", padx=(12, 2))
        self.cb_modello.pack(side="left")
        ttk.Button(top, text="Vista iniziale", command=self._vista_reset).pack(side="right", padx=2)
        ttk.Button(top, text="Dall'alto", command=lambda: self._vista_angolo(89, -90)).pack(side="right", padx=2)
        ttk.Button(top, text="Di lato", command=lambda: self._vista_angolo(0, -90)).pack(side="right", padx=2)
        self.vista = None
        if scelte:
            ttk.Label(parent, text="Mouse: sinistro = ruota · destro o rotella = zoom · centrale / Maiusc+sinistro = sposta · "
                                   "arancione = obiettivo · blu = sequenza · ● viola = punta fissa",
                      foreground="#555").pack()
            self._cambia_modello(salva=False)
        else:
            ttk.Label(area, text="\n\nVista 3D non disponibile.\n\nInstalla le librerie:\n"
                                 "python -m pip install pyvista matplotlib\n\npoi riavvia il pannello.",
                      justify="center").pack(expand=True)

    # ---------------------------------------------------------- pannello sequenza
    def _pannello_sequenza(self, parent):
        f = ttk.LabelFrame(parent, text=" Programma ", padding=6)
        f.pack(fill="both", expand=True)
        f.rowconfigure(0, weight=1)
        f.columnconfigure(0, weight=1)
        cols = ("n", "nome", "dettagli", "ut", "vel", "pausa")
        self.tv = ttk.Treeview(f, columns=cols, show="headings", selectmode="browse", height=16)
        for c, t, w in zip(cols, ("#", "Nome", "Dettagli", "Utensile", "Vel", "Pausa s"), (30, 100, 190, 72, 38, 48)):
            self.tv.heading(c, text=t)
            self.tv.column(c, width=w, anchor="w" if c in ("nome", "dettagli") else "center", stretch=(c == "dettagli"))
        self.tv.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(f, orient="vertical", command=self.tv.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.tv.configure(yscrollcommand=sb.set)
        self.tv.bind("<Double-1>", lambda e: self._vai_selezionata())
        self.tv.bind("<<TreeviewSelect>>", lambda e: (self._segna_vista(), self._carica_editor()))

        ed = ttk.LabelFrame(f, text=" Passo selezionato: tempi e utensile ", padding=4)
        ed.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        self.var_ed_ut = tk.StringVar(value="-")
        self.var_ed_val = tk.StringVar(value="50")
        self.var_ed_pausa = tk.StringVar(value="0.5")
        self.var_ed_vel = tk.StringVar(value="0")
        ttk.Label(ed, text="Utensile all'arrivo").grid(row=0, column=0, sticky="w")
        self.cb_ed_ut = ttk.Combobox(ed, values=UTENSILI, textvariable=self.var_ed_ut, state="readonly", width=13)
        self.cb_ed_ut.grid(row=0, column=1, sticky="w", padx=2)
        ttk.Label(ed, text="valore").grid(row=0, column=2, sticky="e")
        ttk.Spinbox(ed, from_=0, to=100, width=5, textvariable=self.var_ed_val).grid(row=0, column=3, padx=2)
        ttk.Label(ed, text="Pausa dopo (s)").grid(row=1, column=0, sticky="w", pady=(3, 0))
        ttk.Spinbox(ed, from_=0, to=60, increment=0.5, width=6, textvariable=self.var_ed_pausa).grid(row=1, column=1, sticky="w", padx=2, pady=(3, 0))
        ttk.Label(ed, text="velocità").grid(row=1, column=2, sticky="e", pady=(3, 0))
        ttk.Spinbox(ed, from_=0, to=100, width=5, textvariable=self.var_ed_vel).grid(row=1, column=3, padx=2, pady=(3, 0))
        ttk.Label(ed, text="velocità 0 = quella generale · 'valore' serve per 'pinza a valore' (0-100)",
                  foreground="#666").grid(row=2, column=0, columnspan=4, sticky="w")
        self._editor_carico = False
        for v in (self.var_ed_ut, self.var_ed_val, self.var_ed_pausa, self.var_ed_vel):
            v.trace_add("write", lambda *a: self._applica_editor())

        b1 = ttk.Frame(f)
        b1.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        for c in range(4):
            b1.columnconfigure(c, weight=1)
        ttk.Button(b1, text="+ MoveJ", command=self._aggiungi_posa).grid(row=0, column=0, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="+ MoveL", command=self._aggiungi_movel).grid(row=0, column=1, sticky="ew", padx=1, pady=1)
        self.btn_movec = ttk.Button(b1, text="+ MoveC", command=self._aggiungi_movec)
        self.btn_movec.grid(row=0, column=2, sticky="ew", padx=1, pady=1)
        self._menu_istruzioni(b1).grid(row=0, column=3, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="Vai", command=self._vai_selezionata).grid(row=1, column=0, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="▲ Su", command=lambda: self._sposta(-1)).grid(row=1, column=1, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="▼ Giù", command=lambda: self._sposta(1)).grid(row=1, column=2, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="Duplica", command=self._duplica).grid(row=1, column=3, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="Modifica…", command=self._modifica).grid(row=2, column=0, columnspan=2, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="Elimina", command=self._elimina).grid(row=2, column=2, columnspan=2, sticky="ew", padx=1, pady=1)
        ttk.Button(b1, text="✔ Verifica programma (collisioni, raggiungibilità, tempi)",
                   command=self._verifica).grid(row=3, column=0, columnspan=4, sticky="ew", padx=1, pady=(4, 1))

        b2 = ttk.LabelFrame(f, text=" Esecuzione ", padding=4)
        b2.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        for c in range(3):
            b2.columnconfigure(c, weight=1)
        ttk.Button(b2, text="▶ Riproduci", style="Big.TButton", command=lambda: self._riproduci(0)).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(b2, text="▶ Da selezionata", command=lambda: self._riproduci(None)).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(b2, text="Passo ▶|", command=self._passo).grid(row=0, column=2, sticky="ew", padx=1)
        self.var_loop = tk.BooleanVar(value=False)
        ttk.Checkbutton(b2, text="Ripeti in loop", variable=self.var_loop).grid(row=1, column=0, sticky="w", pady=(4, 0))
        self.lbl_cicli = ttk.Label(b2, text="Cicli: 0   Tempo ciclo: —")
        self.lbl_cicli.grid(row=1, column=1, columnspan=2, sticky="w", pady=(4, 0))

        b3 = ttk.Frame(f)
        b3.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        for c in range(2):
            b3.columnconfigure(c, weight=1)
        ttk.Button(b3, text="Pallettizza…", command=self._pallettizza).grid(row=0, column=0, sticky="ew", padx=1, pady=1)
        ttk.Button(b3, text="Mostra codice Python", command=self._mostra_codice).grid(row=0, column=1, sticky="ew", padx=1, pady=1)

        b4 = ttk.Frame(f)
        b4.grid(row=5, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        for c in range(3):
            b4.columnconfigure(c, weight=1)
        ttk.Button(b4, text="Nuova", command=self._nuova).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(b4, text="Apri…", command=self._apri).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(b4, text="Salva…", command=self._salva).grid(row=0, column=2, sticky="ew", padx=1)

    # ================================================================ utilita'
    def msg(self, testo):
        self.after(0, lambda: self.var_msg.set(testo))

    def _angoli_cursori(self):
        return [round(v.get(), 1) for v in self.var_giunti]

    def _imposta_cursori(self, angoli):
        for v, lbl, a in zip(self.var_giunti, self.lbl_valori, angoli):
            v.set(a)
            lbl.config(text=f"{a:.1f}°")
        self.cursori_cambiati = False
        self._segna_vista()

    def _attivo(self):
        return self.simulazione or self.mc is not None

    def _richiede_connessione(self):
        if not self._attivo():
            messagebox.showwarning("Non connesso", "Prima connetti il braccio, oppure attiva la SIMULAZIONE.")
            return False
        return True

    def _in_thread(self, funzione, *args):
        threading.Thread(target=funzione, args=args, daemon=True).start()

    def _serial(self, metodo, *args, **kw):
        if self.simulazione:
            return self._sim_serial(metodo, *args, **kw)
        with self.lock:
            if metodo.startswith("get_") or metodo.startswith("is_"):
                try:
                    self.mc._serial_port.reset_input_buffer()
                except Exception:
                    pass
            return getattr(self.mc, metodo)(*args, **kw)

    def _send_async(self, angoli, vel):
        try:
            self._serial("send_angles", angoli, vel, _async=True)
        except TypeError:
            self._serial("send_angles", angoli, vel)

    def _velocita(self):
        v = int(self.var_vel.get())
        if getattr(self, "profilo", "docente") == "studente":
            v = min(v, VEL_MAX_STUDENTE)
        return min(v, VEL_MAX_PROVA) if self.var_prova.get() else v

    def _leggi_int(self, var, default):
        try:
            return int(var.get())
        except (tk.TclError, ValueError):
            return default

    def _segna_vista(self):
        self._vista_dirty = True

    def _led_stato(self, stato):
        if self.mc is None or self.simulazione or stato == self.stato_led:
            return
        self.stato_led = stato
        if self.var_led_auto.get():
            r, g, b = COLORI_LED[stato]
            self._in_thread(lambda: self._try_serial("set_color", r, g, b))

    def _try_serial(self, metodo, *args):
        try:
            return self._serial(metodo, *args)
        except Exception as e:
            self.msg(f"Errore {metodo}: {e}")

    def _comando_semplice(self, metodo, testo):
        if not self._richiede_connessione():
            return
        self._in_thread(lambda: (self._try_serial(metodo), self.msg(testo)))

    # ============================================================ connessione
    def _aggiorna_porte(self):
        porte, scelta = [], 0
        if list_ports:
            for i, p in enumerate(list_ports.comports()):
                porte.append(f"{p.device} - {p.description}")
                if any(k in (p.description or "") for k in ("CH910", "CH34", "USB-Enhanced", "CP210", "Arduino", "USB Serial", "ACM")):
                    scelta = i
        if self.diy:
            porte.append("tcp://192.168.4.1:3333 - ESP32 in Wi-Fi (scrivi l'indirizzo)")
        self.cb_porta["values"] = porte or ["COM3"]
        self.cb_porta.current(scelta)

    def _connetti(self):
        if self.mc is not None:
            self._disconnetti()
            return
        if MechArm270 is None and not self.diy:
            messagebox.showerror("Errore", "pymycobot non è installato.")
            return
        porta = self.cb_porta.get().split(" - ")[0].strip()
        self.msg(f"Connessione a {porta}…")
        self._in_thread(self._connetti_worker, porta)

    def _connetti_worker(self, porta):
        try:
            if self.diy:
                mc = mrobot.BraccioPCA9685(porta, self.profilo_robot)
                self.mc, self.porta = mc, porta
                if self.profilo_robot.get("retroazione"):
                    angoli = mc.get_angles()
                    mc.da = mc.a = list(angoli)
                    self.reale_angoli = angoli
                    self.after(0, lambda a=angoli: self._imposta_cursori(a))
                    self.msg(f"Connesso a {mc.versione} su {porta}: posizione letta dai servo.")
                else:
                    self.reale_angoli = list(self.sim_angoli if self.simulazione else self._angoli_cursori())
                    self.msg(f"Connesso a {mc.versione} su {porta}. I servo non si muovono finché non invii una posa "
                             "(il braccio non dice dove si trova: parti da una posa sicura).")
                self.after(0, self._stato_connesso)
                return
            mc = MechArm270(porta, BAUD)
            time.sleep(0.5)
            try:
                mc.set_fresh_mode(1)
            except Exception:
                pass
            angoli = None
            for _ in range(5):
                angoli = mc.get_angles()
                if isinstance(angoli, list) and len(angoli) == 6:
                    break
                time.sleep(0.3)
            self.mc = mc
            self.porta = porta
            if isinstance(angoli, list) and len(angoli) == 6:
                self.reale_angoli = angoli
                self.after(0, lambda: self._imposta_cursori(angoli))
                self.msg(f"Connesso su {porta}.")
            else:
                self.msg(f"Porta {porta} aperta, ma il braccio non risponde: alimentazione e Transponder?")
            self.after(0, self._stato_connesso)
            self.stato_led = None
            self._led_stato("pronto")
        except Exception as e:
            self.mc = None
            err = str(e)
            if "Access" in err or "denied" in err.lower() or "PermissionError" in err:
                err += "\n\nLa porta è occupata: chiudi myBlockly/myStudio o il .bat di ROS2."
            self.after(0, lambda: messagebox.showerror("Connessione fallita", err))
            self.msg("Connessione fallita.")

    def _stato_connesso(self):
        self.btn_conn.config(text="Disconnetti")
        self.lbl_stato.config(text="● Connesso", foreground="#0a7d00")

    def _disconnetti(self):
        self.stop_flag.set()
        self.registrando = False
        mc, self.mc = self.mc, None
        try:
            with self.lock:
                mc._serial_port.close()
        except Exception:
            pass
        self.reale_angoli = self.reale_coords = None
        self.btn_conn.config(text="Connetti")
        self.lbl_stato.config(text="● Non connesso", foreground="#b00000")
        self.msg("Disconnesso.")
        self._segna_vista()

    # ============================================================ cicli periodici
    def _worker_lettura(self):
        """Legge la posizione reale quando il braccio non e' occupato da altro."""
        conta = 0
        while True:
            time.sleep(PERIODO_LETTURA)
            if (self.mc is None or self.simulazione or not self.lettura_attiva or self.in_riproduzione or self.registrando
                    or time.time() - self.ultimo_live < 0.25):
                continue
            try:
                a = self._serial("get_angles")
                if isinstance(a, list) and len(a) == 6:
                    self.reale_angoli = a
                conta += 1
                if conta % 2 == 0:
                    c = self._serial("get_coords")
                    if isinstance(c, list) and len(c) == 6:
                        self.reale_coords = c
                        self._aggiorna_calibrazione()
                self._vista_dirty = True
            except Exception:
                pass

    def _aggiorna_calibrazione(self):
        """Allinea le coordinate del braccio (mm) alla vista 3D (m)."""
        if not self.reale_angoli or not self.reale_coords:
            return
        p6 = cinematica(self.reale_angoli)[6]
        cx, cy, cz = (v / 1000.0 for v in self.reale_coords[:3])
        if math.hypot(cx, cy) > 0.05 and math.hypot(p6[0], p6[1]) > 0.05:
            phi = math.atan2(p6[1], p6[0]) - math.atan2(cy, cx)
        else:
            phi = self.calib[0] if self.calib else 0.0
        rx = cx * math.cos(phi) - cy * math.sin(phi)
        ry = cx * math.sin(phi) + cy * math.cos(phi)
        self.calib = (phi, p6[0] - rx, p6[1] - ry, p6[2] - cz)
        if time.time() - self._calib_salvata > 10:
            self._calib_salvata = time.time()
            try:
                with open(self._file_calib(), "w", encoding="utf-8") as fh:
                    json.dump(list(self.calib), fh)
            except Exception:
                pass

    @staticmethod
    def _file_calib():
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibrazione_vista.json")

    def _carica_calibrazione(self):
        try:
            with open(self._file_calib(), encoding="utf-8") as fh:
                c = json.load(fh)
            if isinstance(c, list) and len(c) == 4:
                self.calib = tuple(float(x) for x in c)
        except Exception:
            pass

    def _vista_in_coord(self, p):
        """Inverso di _coord_in_vista: punto vista (m) -> coordinate braccio (mm)."""
        phi, dx, dy, dz = self.calib if self.calib else (0.0, 0.0, 0.0, 0.0)
        x, y, z = p[0] - dx, p[1] - dy, p[2] - dz
        return [1000 * (x * math.cos(-phi) - y * math.sin(-phi)),
                1000 * (x * math.sin(-phi) + y * math.cos(-phi)), 1000 * z]

    def _coord_in_vista(self, c):
        phi, dx, dy, dz = self.calib if self.calib else (0.0, 0.0, 0.0, 0.0)
        x, y, z = c[0] / 1000.0, c[1] / 1000.0, c[2] / 1000.0
        return (x * math.cos(phi) - y * math.sin(phi) + dx, x * math.sin(phi) + y * math.cos(phi) + dy, z + dz)

    def _ciclo_gui(self):
        self.lettura_attiva = bool(self.var_lettura.get())
        if self.reale_angoli:
            self.lbl_reale.config(text="Giunti  " + "  ".join(f"{a:6.1f}" for a in self.reale_angoli) +
                                  ("\nXYZ     " + "  ".join(f"{c:6.1f}" for c in self.reale_coords[:3]) +
                                   "\nRX RY RZ" + "  ".join(f"{c:6.1f}" for c in self.reale_coords[3:])
                                   if self.reale_coords else ""))
        if self.reale_coords:
            for l, c in zip(self.lbl_coord, self.reale_coords):
                l.config(text=f"{c:.1f}")
        self._conta_gui = getattr(self, "_conta_gui", 0) + 1
        try:
            self._passo_scena()
            self._registra_campione()
            if self._conta_gui % 3 == 0:
                q = self.moviola_q or (self.sim_angoli if self.simulazione else (self.reale_angoli or self._angoli_cursori()))
                self._aggiorna_avvisi(q)
            if self._conta_gui % 4 == 0:
                self._plc_aggiorna()
        except Exception as e:      # un errore nelle funzioni accessorie non deve bloccare il pannello
            print("ciclo gui:", e)
        if self.vista is not None and self._vista_dirty:
            self._vista_dirty = False
            try:
                self._disegna_vista()
            except Exception as e:
                print("vista:", e)
        self.after(120, self._ciclo_gui)

    def _punto_elemento(self, e):
        if e["tipo"] == "posa":
            return cinematica(e["angoli"])[-1]
        if e["tipo"] == "coord":
            return self._coord_in_vista(e["coords"])
        if e["tipo"] == "percorso" and e["punti"]:
            return cinematica(e["punti"][-1])[-1]
        if e["tipo"] in ("movel", "movec"):
            return target_mondo(e, self.scena.frame)[0]
        if e["tipo"] == "disegno" and e["tratti"]:
            return punti_disegno(e, self.scena.frame)[0][0][1]
        return None

    def _disegna_vista(self):
        obiettivo = self._angoli_cursori() if self.var_mostra_obiet.get() else None
        punti = []
        if self.var_mostra_seq.get():
            for e in self.sequenza:
                if e["tipo"] == "percorso":
                    passo = max(1, len(e["punti"]) // 40)
                    punti += [cinematica(q)[-1] for q in e["punti"][::passo]]
                else:
                    p = self._punto_elemento(e)
                    if p:
                        punti.append(p)
        i = self._selezionata()
        sel = self._punto_elemento(self.sequenza[i]) if i is not None else None
        braccio = self.moviola_q or (self.sim_angoli if self.simulazione else self.reale_angoli)
        # linee: tratti dei disegni e percorso verificato
        linee = []
        if self.var_mostra_seq.get():
            for e in self.sequenza:
                if e["tipo"] == "disegno":
                    for pts, _ in punti_disegno(e, self.scena.frame):
                        linee.append(pts[1:-1])
        if self.verifica and getattr(self, "var_mostra_verifica", None) and self.var_mostra_verifica.get():
            perc = self.verifica.get("percorso", [])
            passo = max(1, len(perc) // 600)
            linee.append([mcore.posa_tcp(q, self._tcp())[0] for _, q in perc[::passo]])
        # contatti della posa mostrata (evidenziati in rosso)
        self.contatti_live = []
        if braccio:
            T = frame_tcp(braccio, self._tcp())
            self.contatti_live = mcore.collisioni(braccio, self._tcp(), self.scena.ostacoli(),
                                                  ignora=oggetti_in_presa(self.scena, T))
        self.vista.aggiorna(braccio, obiettivo, punti, sel, self.simulazione,
                            utensile=self._utensile_vista(), punto_fisso=self.punto_fisso,
                            scena=self.scena, linee=linee, nuvola=self.nuvola, contatti=self.contatti_live,
                            zona=self._zona_attiva())
        if self.vista is self.vista_mpl:
            self.canvas.draw_idle()

    def _cambia_modello(self, salva=True):
        scelta = self.cb_modello.get()
        self.fr_foto.pack_forget()
        self.fr_mpl.pack_forget()
        if scelta == "fotorealistico" and self.vista_foto:
            self.vista = self.vista_foto
            self.fr_foto.pack(fill="both", expand=True)
        elif self.vista_mpl:
            self.vista = self.vista_mpl
            self.vista.imposta_livello(scelta)
            self.fr_mpl.pack(fill="both", expand=True)
        if salva:
            self.imp["vista"] = scelta
            self._salva_impostazioni()
        self._segna_vista()

    def _vista_angolo(self, elev, azim):
        if self.vista is None:
            return
        if self.vista is self.vista_foto:
            self.vista.vista_angolo(elev, azim)
        else:
            self.vista.ax.view_init(elev=elev, azim=azim)
            self.canvas.draw_idle()

    def _vista_reset(self):
        if self.vista is None:
            return
        if self.vista is self.vista_foto:
            self.vista.vista_iniziale()
            return
        ax = self.vista.ax
        ax.set_xlim(-0.25, 0.25)
        ax.set_ylim(-0.25, 0.25)
        ax.set_zlim(0, 0.38)
        self._vista_angolo(22, -60)

    # ============================================================ movimento in diretta
    def _cursore_mosso(self, k):
        self.lbl_valori[k].config(text=f"{self.var_giunti[k].get():.1f}°")
        if self._vincolo_in_corso:
            return
        if self._vincolo_attivo():
            if self._vincolo_giunto is None:
                self.after_idle(self._applica_vincolo)
            self._vincolo_giunto = k
            return
        self.cursori_cambiati = True
        self._segna_vista()

    # ------------------------------------------------------- punta fissa sui giunti
    def _vincolo_attivo(self):
        return bool(self.var_vincolo.get()) and self.punto_fisso is not None and self.pf_q is not None

    def _worker_salute(self):
        """Ogni pochi secondi controlla temperature e tensioni; se un servo e' a rischio ferma tutto."""
        ultimo_avviso = 0
        while True:
            time.sleep(PERIODO_SALUTE)
            if self.mc is None or self.simulazione or self.registrando:
                continue
            try:
                livello, avvisi = self.analizza_salute(self._serial("get_servo_voltages"),
                                                       self._serial("get_servo_temps"))
            except Exception:
                continue
            if livello == 2:
                self.stop_flag.set()
                self.coda_vincolo.clear()
                self.var_diretta.set(False) if hasattr(self, "var_diretta") else None
                try:
                    self._serial("stop")
                except Exception:
                    pass
                if time.time() - ultimo_avviso > 60:
                    ultimo_avviso = time.time()
                    testo = "\n".join(avvisi)
                    self.after(0, lambda t=testo: messagebox.showwarning(
                        "Protezione del braccio",
                        "Movimenti fermati per proteggere i servi:\n\n" + t +
                        "\n\nSostieni il braccio, spegni l'alimentatore e lascialo raffreddare 20-30 minuti."))
                self.msg("PROTEZIONE: " + " · ".join(avvisi))
            elif livello == 1:
                self.msg("Attenzione: " + " · ".join(avvisi))

    def _leggi_reale_veloce(self):
        """Legge gli angoli reali tra un invio e l'altro, cosi' la vista 3D segue il braccio vero."""
        if self.simulazione or self.mc is None:
            return
        try:
            a = self._serial("get_angles")
            if isinstance(a, list) and len(a) == 6:
                self.reale_angoli = a
                self._vista_dirty = True
        except Exception:
            pass

    def _worker_vincolo(self):
        """Invia le pose intermedie della punta fissa una alla volta; a fine movimento compensa il cedimento."""
        while True:
            if self.coda_vincolo and self._attivo():
                q = self.coda_vincolo.popleft()
                self.ultimo_live = time.time()
                try:
                    self._send_async(q, getattr(self, "vincolo_vel", 50))
                    self._conta_invii = getattr(self, "_conta_invii", 0) + 1
                    if self._conta_invii % 5 == 0:
                        self._leggi_reale_veloce()
                except Exception as e:
                    self.msg(f"Errore invio: {e}")
                time.sleep(0.045)
                continue
            time.sleep(0.02)
            if (not self._vincolo_compensato and self._vincolo_target and not self.simulazione
                    and self.mc is not None and time.time() - self._vincolo_ultimo_input > 0.8):
                self._vincolo_compensato = True
                try:
                    time.sleep(0.3)
                    reale = self._serial("get_angles")
                    if isinstance(reale, list) and len(reale) == 6:
                        target = self._vincolo_target
                        err = [t - r for t, r in zip(target, reale)]
                        if 0.4 < max(abs(e) for e in err) < 5.0:
                            corretto = [max(lo, min(hi, t + max(-3.0, min(3.0, e))))
                                        for t, e, (lo, hi) in zip(target, err, LIMITI)]
                            self._serial("send_angles", corretto, 30)
                            self.msg("Compensato il cedimento dei servi: " +
                                     "  ".join(f"{e:+.1f}°" for e in err))
                except Exception:
                    pass

    def _toggle_vincolo(self):
        if self.var_vincolo.get():
            if self.punto_fisso is None:
                self._pf_fissa()
            self.pf_q = self._angoli_cursori()
            self.lbl_vincolo.config(text="Attivo: la punta resta sulla stella (il braccio si muove davvero, "
                                         "salvo in SIMULAZIONE).", foreground="#0a7d00")
        else:
            self.lbl_vincolo.config(text="Disattivo: i giunti si muovono liberi.", foreground="#555")

    def _applica_vincolo(self):
        k, self._vincolo_giunto = self._vincolo_giunto, None
        if k is None or not self._vincolo_attivo():
            return
        valore = self.var_giunti[k].get()
        # passi intermedi da max 1 grado: ognuno e' gia' calcolato con la punta sulla stella
        inizio = self.pf_q[k]
        n = max(1, int(math.ceil(abs(valore - inizio) / 1.0)))
        q_corr, pose, ok = list(self.pf_q), [], True
        for i in range(1, n + 1):
            q_corr, ok = ik_punto(q_corr, k, inizio + (valore - inizio) * i / n, self.punto_fisso, self._tcp())
            if not ok:
                break
            pose.append([round(a, 2) for a in q_corr])
        if pose:
            q = list(pose[-1])
        self._vincolo_in_corso = True
        try:
            if pose:
                self.pf_q = q
                for j, v in enumerate(q):
                    self.var_giunti[j].set(v)
                    self.lbl_valori[j].config(text=f"{v:.1f}°")
                if self._attivo():
                    self.vincolo_vel = VEL_MAX_PROVA if self.var_prova.get() else max(self._velocita(), 50)
                    self.coda_vincolo.extend(pose)
                    self._vincolo_ultimo_input = time.time()
                    self._vincolo_target = q
                    self._vincolo_compensato = not bool(self.var_compensa.get())
                if not ok:
                    self.msg(f"{NOMI_GIUNTI[k]}: fermato a {q[k]:.1f}° — oltre, la punta non può restare sulla stella.")
            else:
                # oltre il limite: il cursore torna all'ultimo valore valido
                self.var_giunti[k].set(self.pf_q[k])
                self.lbl_valori[k].config(text=f"{self.pf_q[k]:.1f}°")
                self.msg(f"{NOMI_GIUNTI[k]}: oltre questo punto la punta non può restare sulla stella "
                         "(un altro giunto è a fine corsa o il braccio non arriva).")
        finally:
            self._vincolo_in_corso = False
        self._segna_vista()

    def _ciclo_diretta(self):
        if (self.var_diretta.get() and self.cursori_cambiati and self._attivo()
                and not self.in_riproduzione and not self.registrando):
            self.cursori_cambiati = False
            self.live_vel = max(self._velocita(), VEL_MIN_DIRETTA)
            if self.var_prova.get():
                self.live_vel = VEL_MAX_PROVA
            self.live_target = self._angoli_cursori()
            self.live_event.set()
        self.after(50, self._ciclo_diretta)

    def _worker_diretta(self):
        while True:
            self.live_event.wait()
            self.live_event.clear()
            angoli = self.live_target
            if angoli is None or not self._attivo():
                continue
            self.ultimo_live = time.time()
            try:
                self._send_async(angoli, self.live_vel)
                self._conta_invii = getattr(self, "_conta_invii", 0) + 1
                if self._conta_invii % 4 == 0:
                    self._leggi_reale_veloce()
            except Exception as e:
                self.msg(f"Errore invio: {e}")
            time.sleep(INTERVALLO_DIRETTA)

    # ============================================================ comandi giunti
    def _invia_angoli(self, angoli, vel):
        self._ultimo_cmd = time.time()
        try:
            self._serial("send_angles", angoli, vel)
        except Exception as e:
            self.msg(f"Errore invio: {e}")

    def _invia_cursori(self):
        if not self._richiede_connessione():
            return
        angoli = self._angoli_cursori()
        self._in_thread(self._invia_angoli, angoli, self._velocita())
        self.msg(f"Inviata posa {angoli}")

    def _jog_giunto(self, k, segno):
        lo, hi = LIMITI[k]
        passo = float(self.cb_passo_g.get())
        v = max(lo, min(hi, self.var_giunti[k].get() + segno * passo))
        self.var_giunti[k].set(v)
        if self._vincolo_attivo():
            self._vincolo_giunto = k
            self._applica_vincolo()
            return
        self._cursore_mosso(k)
        self.cursori_cambiati = False
        if self._attivo():
            self._in_thread(self._invia_angoli, self._angoli_cursori(), max(self._velocita(), 40)
                            if not self.var_prova.get() else VEL_MAX_PROVA)

    def _home(self):
        if not self._richiede_connessione():
            return
        self._imposta_cursori([0.0] * 6)
        self._in_thread(self._invia_angoli, [0.0] * 6, self._velocita())
        self.msg("Ritorno in home.")

    def _leggi_posa(self):
        if not self._richiede_connessione():
            return
        self._in_thread(self._leggi_worker)

    def _leggi_worker(self):
        try:
            for _ in range(5):
                a = self._serial("get_angles")
                if isinstance(a, list) and len(a) == 6:
                    a = [round(x, 1) for x in a]
                    if not self.simulazione:
                        self.reale_angoli = a
                    self.after(0, lambda: self._imposta_cursori(a))
                    self.msg(f"Posa letta: {a}")
                    return
                time.sleep(0.2)
            self.msg("Il braccio non ha restituito gli angoli. Riprova.")
        except Exception as e:
            self.msg(f"Errore lettura: {e}")

    def _cursori_da_reale(self):
        if self.reale_angoli:
            self._imposta_cursori([round(a, 1) for a in self.reale_angoli])
        else:
            self._leggi_posa()

    def _sblocca(self):
        if not self._solo_docente("lo sblocco dei servi"):
            return
        if not self._richiede_connessione():
            return
        if not messagebox.askokcancel("Sblocca servi",
                                      "I servi si rilassano e il braccio può cadere.\n"
                                      "Sostienilo con una mano prima di confermare."):
            return
        self.var_diretta.set(False)
        self._in_thread(lambda: self._try_serial("release_all_servos"))
        self.msg("Servi sbloccati: muovi il braccio a mano.")

    def _blocca(self):
        if not self._richiede_connessione():
            return
        self._in_thread(lambda: self._try_serial("power_on"))
        self.msg("Servi bloccati.")

    # ------------------------------------------------------- registrazione
    def _registra(self):
        if self.registrando:
            self.registrando = False
            return
        if self.simulazione:
            messagebox.showinfo("Registra percorso", "La registrazione a mano richiede il braccio reale:\n"
                                                     "disattiva la SIMULAZIONE.")
            return
        if not self._richiede_connessione() or self.in_riproduzione:
            return
        if not messagebox.askokcancel("Registra percorso",
                                      "I servi verranno sbloccati: sostieni il braccio.\n"
                                      "Premi OK, muovi il braccio a mano, poi premi 'Ferma'."):
            return
        self.var_diretta.set(False)
        self.registrando = True
        self.btn_reg.config(text="■ Ferma registrazione")
        self._led_stato("registra")
        self._in_thread(self._registra_worker)

    def _registra_worker(self):
        punti = []
        try:
            self._serial("release_all_servos")
            time.sleep(0.5)
            self.msg("Registrazione in corso… muovi il braccio.")
            while self.registrando and self.mc is not None:
                t0 = time.time()
                a = self._serial("get_angles")
                if isinstance(a, list) and len(a) == 6:
                    self.reale_angoli = a
                    self._vista_dirty = True
                    if not punti or max(abs(x - y) for x, y in zip(a, punti[-1])) > 0.5:
                        punti.append([round(x, 1) for x in a])
                time.sleep(max(0.0, PERIODO_REGISTRAZIONE - (time.time() - t0)))
        except Exception as e:
            self.msg(f"Errore registrazione: {e}")
        self.registrando = False

        def fine():
            self.btn_reg.config(text="● Registra")
            self._led_stato("pronto")
            if len(punti) >= 2:
                n = sum(1 for e in self.sequenza if e["tipo"] == "percorso") + 1
                self.sequenza.append(normalizza_elemento({"tipo": "percorso", "nome": f"percorso{n}",
                                                          "punti": punti, "dt": PERIODO_REGISTRAZIONE}))
                self._ridisegna(len(self.sequenza) - 1)
                self.msg(f"Percorso registrato: {len(punti)} punti. Premi 'Blocca servi' prima di riprodurlo.")
            else:
                self.msg("Percorso troppo corto: niente da salvare.")
        self.after(0, fine)

    # ============================================================ cartesiano
    def _jog_cart(self, asse, segno):
        if not self._richiede_connessione() or self.in_riproduzione:
            return
        passo = float(self.cb_passo_c.get())
        mode = 1 if self.var_lineare.get() else 0
        vel = self._velocita()
        self._in_thread(self._jog_cart_worker, asse, segno * passo, mode, vel)

    def _jog_cart_worker(self, asse, delta, mode, vel):
        try:
            c = self._serial("get_coords")
            if not (isinstance(c, list) and len(c) == 6):
                self.msg("Coordinate non disponibili: riprova.")
                return
            c = list(c)
            c[asse] += delta
            self._serial("send_coords", c, vel, mode)
            if not self.simulazione:
                self.reale_coords = c
            self.msg(f"{ASSI[asse]} {'+' if delta > 0 else ''}{delta:g} → {c[asse]:.1f}")
        except Exception as e:
            self.msg(f"Errore movimento cartesiano: {e}")

    def _tasto(self, ev):
        w = ev.widget
        if isinstance(w, (tk.Entry, ttk.Entry, ttk.Spinbox, tk.Text, ttk.Combobox)):
            return
        if ev.keysym == "space":
            self._stop()
            return "break"
        if self.nb.select() != str(self.tab_cart):
            return
        mappa = {"Up": (0, 1), "Down": (0, -1), "Left": (1, 1), "Right": (1, -1), "Prior": (2, 1), "Next": (2, -1)}
        if ev.keysym in mappa:
            self._jog_cart(*mappa[ev.keysym])
            return "break"

    def _coord_da_reale(self):
        if not self.reale_coords:
            self.msg("Coordinate non ancora lette.")
            return
        for e, c in zip(self.ent_coord, self.reale_coords):
            e.delete(0, "end")
            e.insert(0, f"{c:.1f}")

    def _leggi_campi_coord(self):
        try:
            return [float(e.get().replace(",", ".")) for e in self.ent_coord]
        except ValueError:
            messagebox.showwarning("Coordinate", "Valori non validi.")
            return None

    def _vai_coord(self):
        if not self._richiede_connessione():
            return
        c = self._leggi_campi_coord()
        if c is None:
            return
        mode, vel = (1 if self.var_lineare.get() else 0), self._velocita()
        self._in_thread(lambda: self._try_serial("send_coords", c, vel, mode))
        self.msg(f"Vado a {c}")

    # ============================================================ pinza
    # ============================================================ utensile montato
    @staticmethod
    def _file_impostazioni():
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "impostazioni_pannello.json")

    def _carica_impostazioni(self):
        try:
            with open(self._file_impostazioni(), encoding="utf-8") as fh:
                d = json.load(fh)
                return d if isinstance(d, dict) else {}
        except Exception:
            return {}

    def _salva_impostazioni(self):
        self.imp.update({"utensile": self.cb_utensile.get(), "tcp": self._tcp(), "tcp_laterale": list(TCP_LATERALE)})
        try:
            with open(self._file_impostazioni(), "w", encoding="utf-8") as fh:
                json.dump(self.imp, fh, indent=2, ensure_ascii=False)
        except Exception:
            pass

    def _calibrazione_tcp(self):
        if not self._solo_docente("la calibrazione"):
            return
        if self.simulazione or self.mc is None:
            messagebox.showinfo("Calibra la punta", "Serve il braccio reale connesso (SIMULAZIONE disattivata).")
            return
        win = tk.Toplevel(self)
        win.title("Calibrazione del punto di presa")
        win.transient(self)
        f = ttk.Frame(win, padding=10)
        f.pack(fill="both", expand=True)
        ttk.Label(f, justify="left", text=(
            "1. Fissa sul tavolo un riferimento appuntito (matita in un supporto, vite, chiodino).\n"
            "2. Premi 'Sblocca servi' e, sostenendo il braccio, porta il CENTRO DELLA PRESA\n"
            "   (tra le dita chiuse, o il bordo della ventosa) a toccare la punta del riferimento.\n"
            "3. Premi 'Registra posa'. Ripeti 4-6 volte inclinando la pinza in modi MOLTO diversi\n"
            "   (da sopra, da sinistra, da destra, inclinata in avanti...), sempre sullo stesso punto.\n"
            "4. Premi 'Calcola', controlla il risultato e poi 'Applica'.")).pack(anchor="w")
        self.pose_calib_tcp = []
        lbl_n = ttk.Label(f, text="Pose registrate: 0", font=("Segoe UI", 10, "bold"))
        lbl_n.pack(anchor="w", pady=(8, 4))
        bt = ttk.Frame(f)
        bt.pack(fill="x")
        txt = tk.Text(f, height=9, width=78, font=("Consolas", 9))
        risultato = {}

        def aggiorna_n():
            lbl_n.config(text=f"Pose registrate: {len(self.pose_calib_tcp)}  (servono almeno 4)")

        def registra():
            def worker():
                for _ in range(5):
                    try:
                        a = self._serial("get_angles")
                    except Exception:
                        a = None
                    if isinstance(a, list) and len(a) == 6:
                        self.pose_calib_tcp.append([float(x) for x in a])
                        self.after(0, aggiorna_n)
                        self.msg("Posa registrata: " + "  ".join(f"{x:.1f}" for x in a))
                        return
                    time.sleep(0.2)
                self.msg("Il braccio non ha restituito gli angoli: riprova.")
            self._in_thread(worker)

        def annulla():
            if self.pose_calib_tcp:
                self.pose_calib_tcp.pop()
                aggiorna_n()

        def calcola():
            pose = self.pose_calib_tcp
            if len(pose) < 4:
                messagebox.showinfo("Calibrazione", "Registra almeno 4 pose.", parent=win)
                return
            assi = [[cinematica_frame(q)[6][r][2] for r in range(3)] for q in pose]
            apertura = max(math.degrees(math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v))))))
                           for u in assi for v in assi)
            res = calibra_punta(pose)
            txt.delete("1.0", "end")
            if res is None:
                txt.insert("1.0", "Calcolo impossibile: le pose sono troppo simili. Inclina di più la pinza.")
                return
            t, P, residui = res
            lung = (t[2] - mcore.FLANGIA_Z) * 1000
            medio, massimo = sum(residui) / len(residui), max(residui)
            if medio < 3:
                giudizio = "ottima: la punta fissa sarà precisa entro pochi millimetri."
            elif medio < 7:
                giudizio = "buona: aspettati scostamenti di qualche millimetro."
            else:
                giudizio = ("scarsa: o le pose non toccavano davvero lo stesso punto, oppure il modello del "
                            "braccio differisce dal tuo (servi da ricalibrare in myStudio).")
            risultato.update(t=t, lung=lung)
            txt.insert("1.0",
                       f"Lunghezza fino al punto di presa : {lung:6.1f} mm   (ora impostata: {self._tcp()} mm)\n"
                       f"Punto toccato (vista 3D)         : X {P[0] * 1000:.0f}  Y {P[1] * 1000:.0f}  Z {P[2] * 1000:.0f} mm\n"
                       f"Differenza massima tra le inclinazioni usate: {apertura:.0f}°"
                       + ("   ← poco! inclina di più" if apertura < 40 else "") + "\n\n"
                       f"Precisione (errore medio / massimo): {medio:.1f} / {massimo:.1f} mm\n"
                       f"Valutazione: {giudizio}\n")
            btn_applica.state(["!disabled"])

        def applica():
            if not risultato:
                return
            t = risultato["t"]
            self.var_tcp.set(int(round(risultato["lung"])))
            TCP_LATERALE[0], TCP_LATERALE[1] = t[0] * 1000, t[1] * 1000
            self._salva_impostazioni()
            self.lbl_cal_tcp.config(text=f"calibrata: {risultato['lung']:.0f} mm "
                                         f"(laterale {TCP_LATERALE[0]:+.0f}, {TCP_LATERALE[1]:+.0f})")
            if self.punto_fisso is not None:
                self._pf_fissa()   # ricalcola la stella con la nuova punta
            self._segna_vista()
            self.msg("Calibrazione applicata.")
            win.destroy()

        ttk.Button(bt, text="Sblocca servi", command=self._sblocca).pack(side="left", padx=2)
        ttk.Button(bt, text="● Registra posa", style="Big.TButton", command=registra).pack(side="left", padx=2)
        ttk.Button(bt, text="Annulla ultima", command=annulla).pack(side="left", padx=2)
        ttk.Button(bt, text="Blocca servi", command=self._blocca).pack(side="left", padx=2)
        ttk.Button(bt, text="Calcola", command=calcola).pack(side="left", padx=(12, 2))
        btn_applica = ttk.Button(bt, text="Applica", command=applica)
        btn_applica.pack(side="left", padx=2)
        btn_applica.state(["disabled"])
        txt.pack(fill="both", expand=True, pady=(8, 0))
        aggiorna_n()

    def _tcp(self):
        return max(0, self._leggi_int(self.var_tcp, 0))

    def _cambia_utensile(self, nuovo):
        info = UTENSILI_MONTATI[self.cb_utensile.get()]
        if nuovo:
            self.var_tcp.set(info["tcp"])
            TCP_LATERALE[0] = TCP_LATERALE[1] = 0.0
            self.lbl_cal_tcp.config(text="")
        if info["pinza"]:
            self.cb_pinza.set(info["pinza"])
        # mostra solo i comandi utili
        self.fr_pinza.pack_forget()
        self.fr_pompa.pack_forget()
        if info["tipo"] in ("pinza_flex", "pinza_ad"):
            self.fr_pinza.pack(fill="x")
        elif info["tipo"] == "ventosa":
            self.fr_pompa.pack(fill="x")
        self._salva_impostazioni()
        self._segna_vista()
        if nuovo:
            self.msg(f"Utensile: {self.cb_utensile.get()} · punto di presa a {self._tcp()} mm dalla flangia "
                     "(controlla la misura sul tuo utensile).")

    def _utensile_vista(self):
        info = UTENSILI_MONTATI[self.cb_utensile.get()]
        apertura = self.sim_pinza if self.simulazione else self.pinza_attuale
        return {"tipo": info["tipo"], "tcp_mm": self._tcp(), "apertura": apertura}

    # ============================================================ punta fissa
    def _angoli_attuali(self):
        if self.simulazione:
            return list(self.sim_target or self.sim_angoli)
        return list(self.reale_angoli) if self.reale_angoli else self._angoli_cursori()

    def _pf_fissa(self):
        q = self._angoli_attuali()
        self._imposta_cursori([round(a, 1) for a in q])
        T = frame_tcp(q, self._tcp())
        self.punto_fisso = [T[0][3], T[1][3], T[2][3]]
        self.pf_q = [round(a, 1) for a in q]
        self._pf_etichetta()
        self.msg("Punta fissata: con i pulsanti 'Pinza…' e 'Gira la pinza' il braccio si muove attorno a quel punto.")

    def _pf_libera(self):
        self.punto_fisso = None
        self.pf_q = None
        self.var_vincolo.set(False)
        self._toggle_vincolo()
        self.lbl_pf.config(text="Punta non fissata")
        self._segna_vista()

    def _pf_etichetta(self):
        P = self.punto_fisso
        self.lbl_pf.config(text=f"Punta fissa in  X {P[0] * 1000:.0f}  Y {P[1] * 1000:.0f}  Z {P[2] * 1000:.0f} mm "
                                "(sistema della vista 3D)")
        self._segna_vista()

    def _pf_passo(self, tipo, segno):
        if not self._richiede_connessione() or self.in_riproduzione:
            return
        if self.punto_fisso is None:
            self._pf_fissa()
        q = self._angoli_cursori()
        tcp = self._tcp()
        T = frame_tcp(q, tcp)
        R = _rot3(T)
        P = list(self.punto_fisso)
        ang = math.radians(float(self.cb_passo_pf.get())) * segno
        radiale = [P[0], P[1], 0.0]
        if math.hypot(P[0], P[1]) < 1e-3:
            radiale = [1.0, 0.0, 0.0]
        su = [0.0, 0.0, 1.0]
        laterale = [su[1] * radiale[2] - su[2] * radiale[1], su[2] * radiale[0] - su[0] * radiale[2],
                    su[0] * radiale[1] - su[1] * radiale[0]]
        # giu: attorno all'asse orizzontale laterale · lato: attorno alla verticale · ruota: asse della pinza
        asse = {"giu": laterale, "lato": su, "ruota": [R[0][2], R[1][2], R[2][2]]}[tipo]
        Rt = _mm3(rot_asse(asse, ang), R)
        self._pf_esegui(q, P, Rt, tcp)

    def _pf_sposta(self, asse, segno):
        if not self._richiede_connessione() or self.in_riproduzione:
            return
        if self.punto_fisso is None:
            self._pf_fissa()
        q = self._angoli_cursori()
        tcp = self._tcp()
        R = _rot3(frame_tcp(q, tcp))
        P = list(self.punto_fisso)
        P[asse] += segno * float(self.cb_passo_c.get()) / 1000.0
        self._pf_esegui(q, P, R, tcp, nuovo_punto=P)

    def _pf_esegui(self, q, P, Rt, tcp, nuovo_punto=None):
        vel = self._velocita()

        def worker():
            q2, ok = ik_posa(q, P, Rt, tcp)
            if not ok:
                self.msg("Posa non raggiungibile da qui (limite di un giunto o fuori portata): prova un passo più piccolo.")
                return

            def applica():
                if nuovo_punto:
                    self.punto_fisso = nuovo_punto
                    self._pf_etichetta()
                self._imposta_cursori([round(a, 1) for a in q2])
                self.pf_q = list(q2)
                self._in_thread(self._invia_angoli, [round(a, 2) for a in q2], vel)
                self.msg("Giunti: " + "  ".join(f"{a:.1f}" for a in q2))
            self.after(0, applica)
        self._in_thread(worker)

    def _cfg_pinza(self):
        lim = lambda var, d: max(0, min(100, self._leggi_int(var, d)))
        return {"tipo": self.cb_pinza.get(), "aperta": lim(self.var_pinza_aperta, 100),
                "chiusa": lim(self.var_pinza_chiusa, 0), "velocita": max(1, lim(self.var_vel_pinza, 70))}

    def _manda_pinza(self, valore, cfg):
        self.pinza_attuale = int(valore)
        self._vista_dirty = True
        self._serial("set_gripper_value", int(valore), cfg["velocita"], PINZE.get(cfg["tipo"], 4))

    def _pinza_valore(self, valore):
        if not self._richiede_connessione():
            return
        self.lbl_apertura.config(text=f"{valore}")
        self._in_thread(self._manda_pinza, valore, self._cfg_pinza())
        self.msg(f"Pinza a {valore}")

    def _pinza(self, stato):
        cfg = self._cfg_pinza()
        valore = cfg["chiusa"] if stato else cfg["aperta"]
        self.var_apertura.set(valore)
        self._pinza_valore(valore)
        self.msg(("Pinza chiusa" if stato else "Pinza aperta") + f" (valore {valore})")

    def _leggi_pinza(self):
        if not self._richiede_connessione():
            return
        tipo = PINZE.get(self.cb_pinza.get(), 4)

        def worker():
            try:
                v = self._serial("get_gripper_value", tipo)
                if isinstance(v, int) and 0 <= v <= 100:
                    self.after(0, lambda: (self.var_apertura.set(v), self.lbl_apertura.config(text=f"{v}")))
                    self.msg(f"Apertura pinza letta: {v}")
                else:
                    self.msg("La pinza non ha restituito un valore valido.")
            except Exception as e:
                self.msg(f"Errore lettura pinza: {e}")
        self._in_thread(worker)

    def _calibra_pinza(self):
        if not self._solo_docente("la calibrazione della pinza"):
            return
        if not self._richiede_connessione():
            return
        if not messagebox.askokcancel("Calibra pinza",
                                      "La posizione ATTUALE della pinza diventerà il riferimento zero.\n\n"
                                      "Usala solo se aperta/chiusa sono sfasate: prima chiudi la pinza "
                                      "(o portala alla posizione indicata nel manuale), poi conferma."):
            return
        self._comando_semplice("set_gripper_calibration", "Pinza calibrata.")

    # ============================================================ pompa
    def _cfg_pompa(self):
        return {"pin_pompa": self._leggi_int(self.var_pin_pompa, PIN_POMPA),
                "pin_valvola": self._leggi_int(self.var_pin_valvola, PIN_VALVOLA),
                "attivo_basso": bool(self.var_attivo_basso.get())}

    def _io(self, cfg, quale, attivo):
        pin = cfg["pin_pompa"] if quale == "pompa" else cfg["pin_valvola"]
        livello = (0 if attivo else 1) if cfg["attivo_basso"] else (1 if attivo else 0)
        self._serial("set_basic_output", pin, livello)

    def _pompa_aspira(self, cfg):
        self._io(cfg, "valvola", False)
        self._io(cfg, "pompa", True)

    def _pompa_rilascia(self, cfg):
        self._io(cfg, "pompa", False)
        self._io(cfg, "valvola", True)
        time.sleep(TEMPO_RILASCIO)
        self._io(cfg, "valvola", False)

    def _aspira(self):
        if self._richiede_connessione():
            self._in_thread(self._pompa_aspira, self._cfg_pompa())
            self.msg("Pompa accesa: aspira.")

    def _rilascia(self):
        if self._richiede_connessione():
            self._in_thread(self._pompa_rilascia, self._cfg_pompa())
            self.msg("Pompa spenta e valvola aperta: rilascio.")

    def _io_manuale(self, quale, attivo):
        if self._richiede_connessione():
            self._in_thread(self._io, self._cfg_pompa(), quale, attivo)
            self.msg(f"{quale.capitalize()}: {'attiva' if attivo else 'disattiva'}")

    # ============================================================ I/O e LED
    def _leggi_ingressi(self):
        if not self._richiede_connessione():
            return
        try:
            pins = [int(x) for x in self.ent_pin_in.get().split()]
        except ValueError:
            messagebox.showwarning("Ingressi", "Scrivi i numeri dei pin separati da spazio.")
            return

        def worker():
            parti = []
            for p in pins:
                try:
                    parti.append(f"pin {p} = {self._serial('get_basic_input', p)}")
                except Exception as e:
                    parti.append(f"pin {p}: errore {e}")
            self.after(0, lambda: self.lbl_ingressi.config(text="    ".join(parti)))
        self._in_thread(worker)

    def _uscita_manuale(self, valore):
        if self._richiede_connessione():
            pin = self._leggi_int(self.var_pin_out, 26)
            self._in_thread(lambda: self._try_serial("set_basic_output", pin, valore))
            self.msg(f"Uscita {pin} = {valore}")

    def _led(self, rgb):
        if self._richiede_connessione():
            self.var_led_auto.set(False)
            self._in_thread(lambda: self._try_serial("set_color", *rgb))

    # ============================================================ diagnostica
    @staticmethod
    def analizza_salute(tensioni, temperature):
        """Restituisce (livello, messaggi): livello 0 ok, 1 attenzione, 2 stop."""
        livello, msg = 0, []
        if isinstance(temperature, list) and len(temperature) == 6:
            for i, t in enumerate(temperature):
                if isinstance(t, (int, float)) and t >= TEMP_STOP:
                    livello = 2
                    msg.append(f"{NOMI_GIUNTI[i]}: {t} °C — TROPPO CALDO, fermati e lascialo raffreddare")
                elif isinstance(t, (int, float)) and t >= TEMP_ATTENZIONE:
                    livello = max(livello, 1)
                    msg.append(f"{NOMI_GIUNTI[i]}: {t} °C — caldo, riduci il carico e fai pause")
        if isinstance(tensioni, list) and len(tensioni) == 6:
            valide = [v for v in tensioni if isinstance(v, (int, float)) and v > 1]
            for i, v in enumerate(tensioni):
                if isinstance(v, (int, float)) and v <= 1 and valide:
                    livello = 2
                    msg.append(f"{NOMI_GIUNTI[i]}: {v} V — il servo non risponde (protezione termica, cavo o guasto)")
            if valide:
                media = sum(valide) / len(valide)
                for i, v in enumerate(tensioni):
                    if isinstance(v, (int, float)) and 1 < v < media - 0.9:
                        livello = max(livello, 1)
                        msg.append(f"{NOMI_GIUNTI[i]}: {v} V, più bassa degli altri — giunto sotto sforzo")
        return livello, msg

    def _diagnostica(self):
        if not self._richiede_connessione():
            return

        def worker():
            righe = []
            for nome, metodo in [("Firmware", "get_system_version"), ("Alimentazione servi", "is_power_on"),
                                 ("Tensioni servi (V)", "get_servo_voltages"), ("Temperature servi (°C)", "get_servo_temps"),
                                 ("Stato servi", "get_servo_status"), ("Errori", "get_error_information"),
                                 ("In movimento", "is_moving"), ("Angoli", "get_angles"), ("Coordinate", "get_coords")]:
                try:
                    righe.append(f"{nome:24s} {self._serial(metodo)}")
                except Exception as e:
                    righe.append(f"{nome:24s} non disponibile ({e})")
            righe.append("")
            try:
                livello, avvisi = self.analizza_salute(self._serial("get_servo_voltages"), self._serial("get_servo_temps"))
            except Exception:
                livello, avvisi = 0, []
            righe.append(["Stato: tutto nella norma.", "Stato: ATTENZIONE", "Stato: FERMATI"][livello])
            righe += ["  • " + a for a in avvisi]
            righe.append("")
            righe.append("Note: -1 = nessuna risposta. Le tensioni lette ai servi (circa 7 V) sono")
            righe.append("più basse di quella dell'alimentatore: conta il confronto tra i giunti.")
            righe.append(f"Temperature: oltre {TEMP_ATTENZIONE} °C attenzione, oltre {TEMP_STOP} °C il pannello si ferma.")
            testo = "\n".join(righe)
            self.after(0, lambda: (self.txt_diag.delete("1.0", "end"), self.txt_diag.insert("1.0", testo)))
        self._in_thread(worker)

    # ============================================================ simulazione
    def _toggle_sim(self):
        if self.in_riproduzione or self.registrando:
            self.var_sim.set(self.simulazione)
            messagebox.showinfo("Simulazione", "Ferma prima la sequenza o la registrazione.")
            return
        self.simulazione = bool(self.var_sim.get())
        if self.simulazione:
            self.sim_angoli = list(self.reale_angoli or self._angoli_cursori())
            self.sim_target = None
            self.sim_coords_target = None
            self.lbl_stato.config(text="● SIMULAZIONE", foreground="#d35400")
            extra = "" if self.calib else " (pose in coordinate approssimate: connetti una volta il braccio per allineare la vista)"
            self.msg("Simulazione attiva: cursori, pulsanti e sequenze muovono solo il braccio virtuale." + extra)
        else:
            self.sim_target = None
            if self.mc is not None:
                self.lbl_stato.config(text="● Connesso", foreground="#0a7d00")
                self.msg("Simulazione disattivata: i comandi tornano al braccio reale "
                         "(che è rimasto fermo dov'era). 'Invia posa' o '▶ Riproduci' per eseguire davvero.")
            else:
                self.lbl_stato.config(text="● Non connesso", foreground="#b00000")
                self.msg("Simulazione disattivata.")
        self._segna_vista()

    def _sim_vai(self, angoli, vel):
        self.sim_target = [max(lo, min(hi, float(a))) for a, (lo, hi) in zip(angoli, LIMITI)]
        self.sim_vel = max(1, int(vel))

    def _worker_simulazione(self):
        """Muove il braccio virtuale verso l'obiettivo con velocita' realistica (max ~120 gradi/s)."""
        dt = 1 / 30
        while True:
            time.sleep(dt)
            t = self.sim_target
            if not self.simulazione or t is None:
                continue
            a = self.sim_angoli
            d = max(abs(x - y) for x, y in zip(t, a))
            passo = max(5.0, 120.0 * self.sim_vel / 100.0) * dt
            if d <= passo:
                self.sim_angoli = list(t)
                if self.sim_target is t:
                    self.sim_target = None
            else:
                k = passo / d
                self.sim_angoli = [y + (x - y) * k for x, y in zip(t, a)]
            self._vista_dirty = True

    def _ik(self, coords):
        """Cinematica inversa numerica (solo posizione) per simulare le pose in coordinate."""
        P = self._coord_in_vista(coords)
        q = list(self.sim_target or self.sim_angoli)
        lam = 0.02
        for _ in range(150):
            p = cinematica(q)[6]
            err = [P[i] - p[i] for i in range(3)]
            if math.sqrt(sum(v * v for v in err)) < 0.0005:
                return q, True
            J = []
            for j in range(5):
                q2 = list(q)
                q2[j] += 0.5
                p2 = cinematica(q2)[6]
                J.append([(p2[i] - p[i]) / math.radians(0.5) for i in range(3)])
            # A = J J^T + lam^2 I  (3x3)
            A = [[sum(J[j][r] * J[j][c] for j in range(5)) + (lam * lam if r == c else 0) for c in range(3)] for r in range(3)]
            det = (A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
                   + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]))
            if abs(det) < 1e-12:
                break
            inv = [[(A[(c + 1) % 3][(r + 1) % 3] * A[(c + 2) % 3][(r + 2) % 3] -
                     A[(c + 1) % 3][(r + 2) % 3] * A[(c + 2) % 3][(r + 1) % 3]) / det for c in range(3)] for r in range(3)]
            y = [sum(inv[r][c] * err[c] for c in range(3)) for r in range(3)]
            for j in range(5):
                dq = math.degrees(sum(J[j][i] * y[i] for i in range(3)))
                lo, hi = LIMITI[j]
                q[j] = max(lo, min(hi, q[j] + max(-10, min(10, dq))))
        return q, False

    def _sim_serial(self, metodo, *args, **kw):
        if metodo == "send_angles":
            self.sim_coords_target = None
            self._sim_vai(args[0], args[1])
            return 1
        if metodo == "get_angles":
            return [round(a, 1) for a in self.sim_angoli]
        if metodo == "send_coords":
            q, ok = self._ik(args[0])
            if not ok:
                self.msg("(simulazione) punto forse non raggiungibile: il braccio virtuale va al più vicino.")
            self.sim_coords_target = list(args[0])
            self._sim_vai(q, args[1])
            return 1
        if metodo == "get_coords":
            if self.sim_coords_target and self.sim_target is None:
                return list(self.sim_coords_target)
            xyz = self._vista_in_coord(cinematica(self.sim_angoli)[6])
            rot = (self.sim_coords_target or self.reale_coords or [0, 0, 0, 0, 0, 0])[3:]
            return [round(v, 1) for v in xyz] + list(rot)
        if metodo == "stop":
            self.sim_target = None
            return 1
        if metodo == "is_moving":
            return 0 if self.sim_target is None else 1
        if metodo == "set_gripper_value":
            self.sim_pinza = int(args[0])
            return 1
        if metodo == "get_gripper_value":
            return self.sim_pinza
        if metodo == "get_basic_input":
            return self.scena.io_ingressi.get(int(args[0]), 0)
        if metodo == "set_basic_output":
            self.scena.io_uscite[int(args[0])] = int(args[1])
            return 1
        if metodo == "get_system_version":
            return "simulazione"
        return 1  # uscite, LED, servi, pompa: nessun effetto in simulazione

    def _stop(self):
        self.stop_flag.set()
        self.registrando = False
        if self._attivo():
            self._in_thread(lambda: self._try_serial("stop"))
            self.stato_led = None
            self._led_stato("stop")
        self.msg("STOP.")

    # ============================================================ sequenza: elenco
    def _ridisegna(self, seleziona=None):
        self.tv.delete(*self.tv.get_children())
        for i, e in enumerate(self.sequenza):
            self.tv.insert("", "end", iid=str(i),
                           values=(i + 1, e["nome"], descrivi(e), testo_utensile(e),
                                   e.get("vel") or "—", e.get("pausa", 0)))
        if seleziona is not None and 0 <= seleziona < len(self.sequenza):
            self.tv.selection_set(str(seleziona))
            self.tv.see(str(seleziona))
        self._segna_vista()

    def _selezionata(self):
        sel = self.tv.selection()
        return int(sel[0]) if sel else None

    def _inserisci(self, e):
        i = self._selezionata()
        pos = len(self.sequenza) if i is None else i + 1
        self.sequenza.insert(pos, normalizza_elemento(e))
        self._ridisegna(pos)
        self._carica_editor()

    def _aggiungi_posa(self):
        n = sum(1 for e in self.sequenza if e["tipo"] == "posa") + 1
        self._inserisci({"tipo": "posa", "nome": f"posa{n}", "angoli": self._angoli_cursori(), "pausa": 0.5})
        self.msg(f"Aggiunta posa{n} (dai cursori). Doppio clic su una riga per andarci.")

    def _aggiungi_coord(self):
        c = self.reale_coords
        if not c:
            c = self._leggi_campi_coord()
            if c is None:
                return
        n = sum(1 for e in self.sequenza if e["tipo"] == "coord") + 1
        self._inserisci({"tipo": "coord", "nome": f"punto{n}", "coords": [round(x, 1) for x in c], "pausa": 0.5})
        self.msg(f"Aggiunto punto{n} (coordinate attuali della punta).")

    def _carica_editor(self):
        i = self._selezionata()
        if i is None:
            return
        e = self.sequenza[i]
        self._editor_carico = True
        self.var_ed_ut.set(e.get("pinza", "-"))
        self.var_ed_val.set(str(e.get("pinza_val", 50)))
        self.var_ed_pausa.set(str(e.get("pausa", 0)))
        self.var_ed_vel.set(str(e.get("vel", 0)))
        self._editor_carico = False

    def _applica_editor(self):
        if self._editor_carico:
            return
        i = self._selezionata()
        if i is None:
            return
        e = self.sequenza[i]
        try:
            e["pinza"] = self.var_ed_ut.get() or "-"
            e["pinza_val"] = max(0, min(100, int(float(self.var_ed_val.get() or 0))))
            e["pausa"] = max(0.0, float((self.var_ed_pausa.get() or "0").replace(",", ".")))
            e["vel"] = max(0, min(100, int(float(self.var_ed_vel.get() or 0))))
        except ValueError:
            return  # valore incompleto mentre si scrive
        self.tv.item(str(i), values=(i + 1, e["nome"], descrivi(e), testo_utensile(e),
                                     e.get("vel") or "—", e.get("pausa", 0)))

    def _aggiungi_attesa(self):
        self._inserisci({"tipo": "azione", "nome": "attesa", "pinza": "-", "pausa": 1.0})
        self._carica_editor()
        self.msg("Aggiunta un'attesa di 1 s: cambia la durata in 'Pausa dopo'.")

    def _aggiungi_azione(self):
        self._inserisci({"tipo": "azione", "nome": "utensile", "pinza": "chiudi", "pausa": 0.5})
        self._carica_editor()
        self.msg("Aggiunta un'azione utensile a braccio fermo: scegli quale in 'Utensile all'arrivo'.")

    def _aggiungi_attendi(self):
        self._inserisci({"tipo": "attendi", "nome": "attendi",
                         "pin": self._leggi_int(self.var_att_pin, 35), "valore": self._leggi_int(self.var_att_val, 1),
                         "timeout": float(self.var_att_to.get() or 0)})

    def _aggiungi_uscita(self):
        self._inserisci({"tipo": "uscita", "nome": "uscita",
                         "pin": self._leggi_int(self.var_usc_pin, 26), "valore": self._leggi_int(self.var_usc_val, 1)})

    def _elimina(self):
        i = self._selezionata()
        if i is not None:
            del self.sequenza[i]
            self._ridisegna(min(i, len(self.sequenza) - 1))

    def _duplica(self):
        i = self._selezionata()
        if i is not None:
            e = json.loads(json.dumps(self.sequenza[i]))
            e["nome"] += " (copia)"
            self.sequenza.insert(i + 1, e)
            self._ridisegna(i + 1)

    def _sposta(self, d):
        i = self._selezionata()
        if i is None or not (0 <= i + d < len(self.sequenza)):
            return
        self.sequenza[i], self.sequenza[i + d] = self.sequenza[i + d], self.sequenza[i]
        self._ridisegna(i + d)

    def _modifica(self):
        i = self._selezionata()
        if i is None:
            return
        e = self.sequenza[i]
        if e["tipo"] in TIPI_NUOVI:
            return self._modifica_pro(i, e)
        win = tk.Toplevel(self)
        win.title(f"Modifica {e['nome']}")
        win.transient(self)
        win.grab_set()
        f = ttk.Frame(win, padding=10)
        f.pack(fill="both")
        r = 0
        ttk.Label(f, text="Nome").grid(row=r, column=0, sticky="w", pady=3)
        e_nome = ttk.Entry(f, width=24)
        e_nome.insert(0, e["nome"])
        e_nome.grid(row=r, column=1, columnspan=3, sticky="w", pady=3)
        r += 1
        campi = {}
        if e["tipo"] in ("posa", "coord", "percorso"):
            ttk.Label(f, text="Utensile dopo l'arrivo").grid(row=r, column=0, sticky="w", pady=3)
            cb = ttk.Combobox(f, values=UTENSILI, state="readonly", width=12)
            cb.set(e.get("pinza", "-"))
            cb.grid(row=r, column=1, sticky="w", pady=3)
            campi["pinza"] = cb
            r += 1
        ttk.Label(f, text="Pausa dopo (s)").grid(row=r, column=0, sticky="w", pady=3)
        sp = ttk.Spinbox(f, from_=0, to=60, increment=0.5, width=8)
        sp.set(e.get("pausa", 0))
        sp.grid(row=r, column=1, sticky="w", pady=3)
        r += 1
        sostituisci = tk.BooleanVar(value=False)
        if e["tipo"] == "posa":
            ttk.Checkbutton(f, text="Sostituisci gli angoli con quelli dei cursori",
                            variable=sostituisci).grid(row=r, column=0, columnspan=4, sticky="w", pady=4)
            r += 1
        if e["tipo"] == "coord":
            ent = []
            for k, a in enumerate(ASSI):
                ttk.Label(f, text=a).grid(row=r + k // 3 * 2, column=k % 3, sticky="w")
                en = ttk.Entry(f, width=9)
                en.insert(0, f"{e['coords'][k]:.1f}")
                en.grid(row=r + k // 3 * 2 + 1, column=k % 3, padx=2)
                ent.append(en)
            campi["coords"] = ent
            r += 4
        if e["tipo"] in ("attendi", "uscita"):
            ttk.Label(f, text="Pin").grid(row=r, column=0, sticky="w")
            sp_pin = ttk.Spinbox(f, from_=0, to=40, width=5)
            sp_pin.set(e["pin"])
            sp_pin.grid(row=r, column=1, sticky="w")
            ttk.Label(f, text="Valore").grid(row=r + 1, column=0, sticky="w")
            sp_val = ttk.Spinbox(f, from_=0, to=1, width=5)
            sp_val.set(e["valore"])
            sp_val.grid(row=r + 1, column=1, sticky="w")
            campi["pin"], campi["valore"] = sp_pin, sp_val
            r += 2
            if e["tipo"] == "attendi":
                ttk.Label(f, text="Max attesa s (0 = sempre)").grid(row=r, column=0, sticky="w")
                sp_to = ttk.Spinbox(f, from_=0, to=600, width=5)
                sp_to.set(e["timeout"])
                sp_to.grid(row=r, column=1, sticky="w")
                campi["timeout"] = sp_to
                r += 1

        def ok():
            try:
                e["nome"] = e_nome.get().strip() or e["nome"]
                e["pausa"] = max(0.0, float(sp.get().replace(",", ".")))
                if "pinza" in campi:
                    e["pinza"] = campi["pinza"].get()
                if sostituisci.get():
                    e["angoli"] = self._angoli_cursori()
                if "coords" in campi:
                    e["coords"] = [float(x.get().replace(",", ".")) for x in campi["coords"]]
                if "pin" in campi:
                    e["pin"], e["valore"] = int(campi["pin"].get()), int(campi["valore"].get())
                if "timeout" in campi:
                    e["timeout"] = float(campi["timeout"].get().replace(",", "."))
            except ValueError:
                messagebox.showwarning("Modifica", "Controlla i valori numerici.", parent=win)
                return
            self._ridisegna(i)
            win.destroy()

        ttk.Button(f, text="OK", command=ok).grid(row=r, column=0, columnspan=4, pady=(10, 0))

    def _vai_selezionata(self):
        i = self._selezionata()
        if i is None or not self._richiede_connessione() or self.in_riproduzione:
            return
        self._riproduci(i, solo_uno=True)

    # ============================================================ sequenza: esecuzione
    def _passo(self):
        if not self.sequenza:
            return
        i = self._selezionata()
        i = 0 if i is None else i
        self._riproduci(i, solo_uno=True, avanza=True)

    def _riproduci(self, da, solo_uno=False, avanza=False):
        if not self._richiede_connessione() or self.in_riproduzione:
            return
        if not self.sequenza:
            messagebox.showinfo("Sequenza vuota", "Aggiungi almeno un elemento.")
            return
        if da is None:
            da = self._selezionata() or 0
        self.stop_flag.clear()
        self.var_diretta.set(False)
        par = {
            "da": da, "solo_uno": solo_uno, "avanza": avanza,
            "vel": self._velocita(), "loop": bool(self.var_loop.get()) and not solo_uno,
            "prova": bool(self.var_prova.get()), "lineare": bool(self.var_lineare.get()),
            "pinza": self._cfg_pinza(), "pompa": self._cfg_pompa(), "tcp": self._tcp(),
        }
        self.contatti = []
        self.in_riproduzione = True
        self._in_thread(self._riproduci_worker, par)

    def _conferma_da_thread(self, testo):
        ev, res = threading.Event(), {}

        def chiedi():
            res["ok"] = messagebox.askokcancel("Modalità prova", testo)
            ev.set()
        self.after(0, chiedi)
        ev.wait()
        return res.get("ok", False)

    def _attendi_arrivo(self, obiettivo, coordinate=False, timeout=12.0):
        t0 = time.time()
        time.sleep(0.3)
        n = 3 if coordinate else 6
        while time.time() - t0 < timeout and not self.stop_flag.is_set():
            try:
                a = self._serial("get_coords" if coordinate else "get_angles")
            except Exception:
                a = None
            if isinstance(a, list) and len(a) == 6:
                if self.simulazione:
                    pass
                elif coordinate:
                    self.reale_coords = a
                else:
                    self.reale_angoli = a
                self._vista_dirty = True
                if self.simulazione and not coordinate:
                    self._controlla_collisione_sim(a)
                if max(abs(x - y) for x, y in zip(a[:n], obiettivo[:n])) < 3.0:
                    return True
            time.sleep(0.15)
        if self.stop_flag.is_set():
            raise Interrotto()
        return False

    def _riproduci_worker(self, par):
        self._led_stato("movimento")
        cicli, da = 0, par["da"]
        self.passo_corrente = da
        try:
            while not self.stop_flag.is_set():
                t_ciclo = time.time()
                es = Esecutore(self.sequenza, RobotPannello(self, par))
                prossimo = es.esegui(da, solo_uno=par["solo_uno"])
                if par["solo_uno"]:
                    if par["avanza"] and prossimo < len(self.sequenza):
                        self.after(0, lambda k=prossimo: self._ridisegna(k))
                    break
                cicli += 1
                self.cicli_totali = getattr(self, "cicli_totali", 0) + 1
                durata = time.time() - t_ciclo
                self.after(0, lambda c=cicli, d=durata: self.lbl_cicli.config(text=f"Cicli: {c}   Tempo ciclo: {d:.1f} s"))
                self._plc_fine_ciclo()
                if not par["loop"]:
                    break
                da = 0
            self.msg("Interrotto." if self.stop_flag.is_set() else ("Fatto." if par["solo_uno"] else "Programma completato."))
        except Interrotto:
            self.msg("Interrotto.")
        except ErroreProgramma as err:
            self.stop_flag.set()
            testo = f"Passo {err.indice + 1}: {err.messaggio}"
            self.msg("ERRORE · " + testo)
            self.after(0, lambda k=err.indice: self._ridisegna(k))
            self.after(0, lambda t=testo: messagebox.showwarning("Programma fermato", t))
        except Exception as e:
            self.msg(f"Errore durante l'esecuzione: {e}")
        finally:
            self.in_riproduzione = False
            self.passo_corrente = None
            if not self.stop_flag.is_set():
                self._led_stato("pronto")

    def _controlla_collisione_sim(self, q):
        """In simulazione: se il braccio virtuale tocca qualcosa ferma tutto (se l'opzione e' attiva)."""
        if not self.simulazione or not self.var_coll_sim.get():
            return
        T = frame_tcp(q, self._tcp())
        contatti = mcore.collisioni(q, self._tcp(), self.scena.ostacoli(), ignora=oggetti_in_presa(self.scena, T))
        if contatti:
            self.contatti = contatti
            self.sim_target = None
            self._vista_dirty = True
            pezzo, contro = contatti[0]
            raise ErroreProgramma(self.passo_corrente or 0, f"collisione: {pezzo} contro {contro}")

    def _controlla_zona(self, q):
        z = self._zona_attiva()
        if not z:
            return
        P, _ = mcore.posa_tcp(q, self._tcp())
        x0, x1, y0, y1, z0, z1 = z
        if not (x0 <= P[0] <= x1 and y0 <= P[1] <= y1 and z0 <= P[2] <= z1):
            raise ErroreProgramma(self.passo_corrente or 0, "la punta uscirebbe dalla zona di lavoro consentita")

    # ============================================================ pallettizzazione
    def _pallettizza(self):
        cand = [(i, e) for i, e in enumerate(self.sequenza) if e["tipo"] == "movel"]
        if len(cand) < 2:
            cand = [(i, e) for i, e in enumerate(self.sequenza) if e["tipo"] == "coord"]
        if len(cand) < 2:
            messagebox.showinfo("Pallettizzazione",
                                "Servono almeno due MoveL nel programma:\n"
                                "1) la posa di PRESA del pezzo\n2) la posa del PRIMO posto sul pallet\n\n"
                                "Portaci la punta e usa '+ MoveL' (meglio con il frame del pallet).")
            return
        nomi = [f"{i + 1}. {e['nome']}" for i, e in cand]
        win = tk.Toplevel(self)
        win.title("Pallettizzazione")
        win.transient(self)
        win.grab_set()
        f = ttk.Frame(win, padding=10)
        f.pack()
        ttk.Label(f, text="Posa di presa").grid(row=0, column=0, sticky="w", pady=2)
        cb_p = ttk.Combobox(f, values=nomi, state="readonly", width=24)
        cb_p.current(0)
        cb_p.grid(row=0, column=1, columnspan=3, pady=2)
        ttk.Label(f, text="Primo posto sul pallet").grid(row=1, column=0, sticky="w", pady=2)
        cb_d = ttk.Combobox(f, values=nomi, state="readonly", width=24)
        cb_d.current(1)
        cb_d.grid(row=1, column=1, columnspan=3, pady=2)
        valori = {}
        for r, (et, chiave, default) in enumerate([("Righe", "righe", 2), ("Colonne", "colonne", 3),
                                                   ("Passo X (mm)", "px", 40), ("Passo Y (mm)", "py", 40),
                                                   ("Altezza di avvicinamento (mm)", "h", 40)], start=2):
            ttk.Label(f, text=et).grid(row=r, column=0, sticky="w", pady=2)
            s = ttk.Spinbox(f, from_=-300, to=300, width=8)
            s.set(default)
            s.grid(row=r, column=1, sticky="w", pady=2)
            valori[chiave] = s
        ttk.Label(f, text="Utensile").grid(row=7, column=0, sticky="w", pady=2)
        cb_u = ttk.Combobox(f, values=["pinza", "ventosa"], state="readonly", width=10)
        cb_u.current(0)
        cb_u.grid(row=7, column=1, sticky="w", pady=2)
        ttk.Label(f, text="Per ogni posto: sopra presa → presa → su → sopra posto → posa → via.\n"
                          "I passi Y negativi vanno verso destra. Controlla la griglia nella vista 3D.",
                  foreground="#555", justify="left").grid(row=8, column=0, columnspan=4, sticky="w", pady=6)

        def genera():
            try:
                righe, col = int(valori["righe"].get()), int(valori["colonne"].get())
                px, py, h = (float(valori[k].get().replace(",", ".")) for k in ("px", "py", "h"))
            except ValueError:
                messagebox.showwarning("Pallettizzazione", "Controlla i valori.", parent=win)
                return
            if righe < 1 or col < 1 or righe * col > 50:
                messagebox.showwarning("Pallettizzazione", "Da 1 a 50 posti in totale.", parent=win)
                return
            ep, ed = cand[cb_p.current()][1], cand[cb_d.current()][1]
            if ep["tipo"] == "movel" and ed["tipo"] == "movel":
                nuovi = genera_pallet_movel(ep, ed, righe, col, px, py, h, cb_u.get())
            else:
                nuovi = genera_pallet(ep["coords"], ed["coords"], righe, col, px, py, h, cb_u.get())
            self.sequenza.extend(nuovi)
            self._ridisegna(len(self.sequenza) - len(nuovi))
            self.msg(f"Aggiunti {len(nuovi)} passi per {righe * col} posti. Prova con 'Modalità prova' attiva.")
            win.destroy()

        ttk.Button(f, text="Genera passi", command=genera).grid(row=9, column=0, columnspan=4, pady=(6, 0))

    # ============================================================ codice
    def _mostra_codice(self):
        porta = self.cb_porta.get().split(" - ")[0].strip() or "COM3"
        codice = genera_codice(self.sequenza, porta, {
            "velocita": self._velocita(), "lineare": bool(self.var_lineare.get()),
            "loop": bool(self.var_loop.get()), "pinza": self._cfg_pinza(), "pompa": self._cfg_pompa(),
            "tcp_mm": self._tcp(), "tcp_laterale": list(TCP_LATERALE), "frame": self.scena.frame,
            "profilo_robot": self.profilo_robot if self.diy else None})
        win = tk.Toplevel(self)
        win.title("Codice Python della sequenza")
        win.geometry("760x600")
        txt = tk.Text(win, font=("Consolas", 10), wrap="none")
        sy = ttk.Scrollbar(win, orient="vertical", command=txt.yview)
        txt.configure(yscrollcommand=sy.set)
        bar = ttk.Frame(win, padding=4)
        bar.pack(side="bottom", fill="x")
        sy.pack(side="right", fill="y")
        txt.pack(fill="both", expand=True)
        txt.insert("1.0", codice)

        def copia():
            self.clipboard_clear()
            self.clipboard_append(txt.get("1.0", "end"))
            self.msg("Codice copiato negli appunti.")

        def salva():
            f = filedialog.asksaveasfilename(parent=win, defaultextension=".py", initialfile="sequenza_mecharm.py",
                                             filetypes=[("Python", "*.py")])
            if f:
                with open(f, "w", encoding="utf-8") as fh:
                    fh.write(txt.get("1.0", "end"))
                self.msg(f"Salvato {f}")

        ttk.Button(bar, text="Copia", command=copia).pack(side="left", padx=2)
        ttk.Button(bar, text="Salva .py…", command=salva).pack(side="left", padx=2)
        ttk.Label(bar, text="Per eseguirlo: chiudi il pannello (libera la porta) e lancia  python sequenza_mecharm.py",
                  foreground="#555").pack(side="left", padx=10)

    # ============================================================ file
    def _nuova(self):
        if self.sequenza and not messagebox.askyesno("Nuova sequenza", "Cancellare la sequenza attuale?"):
            return
        self.sequenza = []
        self.file_corrente = None
        self._ridisegna()

    def _apri(self):
        f = filedialog.askopenfilename(filetypes=[("Sequenza mechArm", "*.json"), ("Tutti", "*.*")])
        if not f:
            return
        try:
            with open(f, encoding="utf-8") as fh:
                dati = json.load(fh)
            self.sequenza = [normalizza_elemento(p) for p in dati.get("pose", [])]
            if dati.get("stazione"):
                self.scena.carica_dict(dati["stazione"], os.path.dirname(f))
                if dati.get("frame_attivo") in self.scena.frame:
                    self.cb_frame.set(dati["frame_attivo"])
                self._aggiorna_lista_scena()
            self.verifica = None
            cfg = dati.get("pinza", {})
            if cfg.get("tipo") in PINZE:
                self.cb_pinza.set(cfg["tipo"])
            for chiave, var in (("aperta", self.var_pinza_aperta), ("chiusa", self.var_pinza_chiusa),
                                ("velocita", self.var_vel_pinza)):
                if chiave in cfg:
                    var.set(int(cfg[chiave]))
            ut = dati.get("utensile", {})
            if ut.get("nome") in UTENSILI_MONTATI:
                self.cb_utensile.set(ut["nome"])
                self.var_tcp.set(int(ut.get("tcp", UTENSILI_MONTATI[ut["nome"]]["tcp"])))
                self._cambia_utensile(nuovo=False)
            cp = dati.get("pompa", {})
            if "pin_pompa" in cp:
                self.var_pin_pompa.set(int(cp["pin_pompa"]))
            if "pin_valvola" in cp:
                self.var_pin_valvola.set(int(cp["pin_valvola"]))
            if "attivo_basso" in cp:
                self.var_attivo_basso.set(bool(cp["attivo_basso"]))
            self.file_corrente = f
            self._ridisegna(0 if self.sequenza else None)
            self.msg(f"Aperta {f} ({len(self.sequenza)} elementi).")
        except Exception as e:
            messagebox.showerror("Errore", f"File non valido:\n{e}")

    def _salva(self):
        f = filedialog.asksaveasfilename(defaultextension=".json", initialfile="programma_mecharm.json",
                                         filetypes=[("Programma mechArm", "*.json")])
        if not f:
            return
        with open(f, "w", encoding="utf-8") as fh:
            json.dump({"robot": "mechArm 270 M5", "versione": 2,
                       "utensile": {"nome": self.cb_utensile.get(), "tcp": self._tcp(), "tcp_laterale": list(TCP_LATERALE)},
                       "pinza": self._cfg_pinza(), "pompa": self._cfg_pompa(),
                       "stazione": self.scena.a_dict(), "frame_attivo": self._frame_attivo(),
                       "pose": self.sequenza}, fh, indent=1, ensure_ascii=False)
        self.file_corrente = f
        self.msg(f"Salvata in {f}.")

    def _chiudi(self):
        self.stop_flag.set()
        self.registrando = False
        if self.mc is not None:
            try:
                with self.lock:
                    self.mc._serial_port.close()
            except Exception:
                pass
        self.destroy()


if __name__ == "__main__":
    Pannello().mainloop()
