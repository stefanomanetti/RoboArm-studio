"""
Vista 3D di RoboArm Studio: fotorealistica con PyVista/VTK (VistaFoto) e, in mancanza, con matplotlib (Vista3D).
"""
import json
import math
import os
import tkinter as tk

from . import CARTELLA_APP
from . import cinematica as mcore
from . import robot as mrobot  # noqa: F401
from . import scena as msc
from .cinematica import _mat_rpy_xyz, cinematica, cinematica_frame

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure  # noqa: F401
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


# ============================================================ vista 3D
def carica_modello():
    """Legge mecharm_270_modello.json (mesh del mechArm) accanto al programma."""
    f = os.path.join(CARTELLA_APP, "mecharm_270_modello.json")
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
        if ut["tipo"] == "artiglio":
            # pinza in alluminio dei kit con servo MG996R: piastra, servo, ingranaggi e due dita curve
            argento, servo_c = (0.79, 0.81, 0.84), (0.09, 0.09, 0.1)
            parti.append((*self._box(0, 0, 0.003, 0.05, 0.03, 0.006), argento))
            parti.append((*self._box(0, -0.018, 0.006 + 0.02, 0.0407, 0.0197, 0.037), servo_c))
            parti.append((*self._cilindro(0.009, 0.009, 0.006, 0.010), argento))
            z0, z1 = 0.010, max(0.045, L)
            meta = 0.004 + 0.026 * ap
            for seg in (-1, 1):
                parti.append((*self._cilindro(0.008, 0.008, z0, z0 + 0.004), argento))
                parti.append((*self._box(seg * (0.008 + meta * 0.5), 0.004, (z0 + z1 * 0.6) / 2, 0.004, 0.018, z1 * 0.6 - z0), argento))
                parti.append((*self._box(seg * (meta + 0.004), 0.004, z1 * 0.8, 0.005, 0.016, z1 * 0.4), argento))
            return parti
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
        r, zmax = mcore.portata_massima(85, n=400)
        E = max(0.25, math.ceil(r * 1.15 / 0.05) * 0.05)
        ax.set_xlim(-E, E)
        ax.set_ylim(-E, E)
        ax.set_zlim(0, max(0.38, zmax * 1.05))
        try:
            ax.set_box_aspect((1, 1, 0.75))
        except Exception:
            pass
        from matplotlib.ticker import FuncFormatter
        cm = FuncFormatter(lambda v, _p: f"{v * 100:.0f}")
        for asse in (ax.xaxis, ax.yaxis, ax.zaxis):
            asse.set_major_formatter(cm)
        ax.set_xlabel("X (cm)")
        ax.set_ylabel("Y (cm)")
        ax.set_zlabel("Z (cm)")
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
    f = os.path.join(CARTELLA_APP, "mecharm_270_hd.npz")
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
        # area di lavoro in scala (griglia in cm, portata massima, righello): costruita sul robot scelto
        self.attori_area, self._chiave_area, self.scala, self.info_area = [], None, 1.0, None
        # braccio (reale/virtuale), sua ombra e fantasma
        self.attori, self.fantasmi, self.ombre, self.colorati = [], [], [], []
        for i, n in enumerate(LINK_MODELLO):
            V, F = hd[n + "_v"], hd[n + "_f"]
            base = pv.PolyData(V, _np.c_[_np.full(len(F), 3), F].ravel())
            colorato = (n + "_rgb") in hd          # modelli parametrici: colore per faccia (staffe, servo, base)
            if colorato:
                base.cell_data["rgb"] = _np.asarray(hd[n + "_rgb"], _np.uint8)
            mesh = base.compute_normals(feature_angle=40, split_vertices=True, auto_orient_normals=False)
            if colorato:
                a = pl.add_mesh(mesh, scalars="rgb", rgb=True, smooth_shading=True, ambient=0.2, diffuse=0.8,
                                specular=0.55, specular_power=30)
            else:
                a = pl.add_mesh(mesh, color=self.BASE if i == 0 else self.BIANCO, smooth_shading=True,
                                ambient=0.18, diffuse=0.85, specular=0.45, specular_power=40)
            self.attori.append(a)
            self.colorati.append(colorato)
            semplice = mesh.copy()
            semplice.clear_data()
            g = pl.add_mesh(semplice, color=self.ARANCIO, opacity=0.22, smooth_shading=True, ambient=0.5)
            g.SetVisibility(False)
            self.fantasmi.append(g)
            o = pl.add_mesh(semplice.copy(), color="#cfd3d9", lighting=False)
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
    def _area_lavoro(self, tcp_mm):
        """Griglia del piano di lavoro in cm, dimensionata sulla portata del robot attivo (dalle sue misure)."""
        chiave = (round(tcp_mm or 0), tuple(tuple(map(tuple, j)) for j in mcore.URDF_GIUNTI), tuple(mcore.LIMITI))
        if chiave == self._chiave_area:
            return False
        self._chiave_area = chiave
        for a in self.attori_area:
            self.pl.remove_actor(a, render=False)
        self.attori_area = []
        r, zmax = mcore.portata_massima(tcp_mm or 0, n=500)
        E = max(0.25, math.ceil(r * 1.15 / 0.05) * 0.05)          # meta' lato della griglia, multiplo di 5 cm
        self.info_area = {"portata_cm": round(r * 100), "altezza_cm": round(zmax * 100), "lato_cm": round(2 * E * 100)}
        fini, grosse = [], []
        for g in _np.arange(-E, E + 1e-6, 0.05):
            grossa = abs(round(g * 100) % 10) < 1e-6
            lst, sp = (grosse, 0.0022) if grossa else (fini, 0.0011)
            lst.append(pv.Plane(center=(g, 0, 0.0004), direction=(0, 0, 1), i_size=sp, j_size=2 * E))
            lst.append(pv.Plane(center=(0, g, 0.0004), direction=(0, 0, 1), i_size=2 * E, j_size=sp))
        add = lambda mesh, **kw: self.attori_area.append(self.pl.add_mesh(mesh, render=False, **kw))  # noqa: E731
        add(pv.merge(fini), color="#d3d8df", ambient=0.5, diffuse=0.5, specular=0.0)
        add(pv.merge(grosse), color="#aeb6c1", ambient=0.5, diffuse=0.5, specular=0.0)
        # cerchio della portata massima
        t = _np.linspace(0, 2 * math.pi, 181)
        anello = pv.lines_from_points(_np.c_[r * _np.cos(t), r * _np.sin(t), _np.full_like(t, 0.0012)]).tube(radius=0.0016, n_sides=8)
        add(anello, color="#2a9d8f", ambient=0.6, diffuse=0.4)
        # righello verticale nell'angolo, tacche ogni 10 cm
        H = max(0.1, math.ceil(zmax * 1.05 / 0.1) * 0.1)
        add(pv.Cylinder(center=(-E, E, H / 2), direction=(0, 0, 1), radius=0.0018, height=H), color="#8b95a3", ambient=0.6)
        for z in _np.arange(0.1, H + 1e-6, 0.1):
            add(pv.Cylinder(center=(-E, E, z), direction=(1, -1, 0), radius=0.0013, height=0.02), color="#8b95a3", ambient=0.6)
        # etichette in cm
        punti, testi = [], []
        # quote lungo gli assi X e Y, che passano per la base (sempre inquadrate)
        for g in _np.arange(-E + 0.1, E - 0.05 + 1e-6, 0.1):
            v = round(g * 100)
            if abs(g) > 1e-6 and v % 10 == 0:
                punti += [(g, -0.012, 0.0), (-0.012, g, 0.0)]
                testi += [f"{v}", f"{v}"]
        punti += [(E - 0.02, 0.02, 0.0), (0.02, E - 0.02, 0.0)]
        testi += ["X cm", "Y cm"]
        assi = [pv.Plane(center=(0, 0, 0.0006), direction=(0, 0, 1), i_size=2 * E, j_size=0.003),
                pv.Plane(center=(0, 0, 0.0006), direction=(0, 0, 1), i_size=0.003, j_size=2 * E)]
        add(pv.merge(assi), color="#7d8896", ambient=0.6, diffuse=0.4, specular=0.0)
        for z in _np.arange(0.1, H + 1e-6, 0.1):
            punti.append((-E, E + 0.02, z))
            testi.append(f"{round(z * 100)} cm")
        punti.append((r * 0.707, -r * 0.707, 0.01))
        testi.append(f"portata max {round(r * 100)} cm")
        try:
            self.attori_area.append(self.pl.add_point_labels(
                _np.array(punti, float), testi, font_size=11, text_color="#4a5563", shape=None, show_points=False,
                always_visible=True, render=False))
        except TypeError:
            self.attori_area.append(self.pl.add_point_labels(_np.array(punti, float), testi, font_size=11,
                                                             text_color="#4a5563", shape=None, show_points=False))
        self.scala = max(1.0, E / 0.3, H / 0.45)
        return True

    def vista_iniziale(self):
        k = self.scala
        self.pl.camera_position = [(0.55 * k, -0.55 * k, 0.38 * k), (0.08 * k, 0, 0.13 * k), (0, 0, 1)]
        self._adatta_angolo()
        self.mostra()

    def vista_angolo(self, elev, azim):
        r = 0.8 * self.scala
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
        if self._area_lavoro((utensile or {}).get("tcp_mm", 0)) and not getattr(self, "_camera_adattata", False):
            self._camera_adattata = True
            k = self.scala
            self.pl.camera_position = [(0.55 * k, -0.55 * k, 0.38 * k), (0.08 * k, 0, 0.13 * k), (0, 0, 1)]
            self._adatta_angolo()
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
            if self.colorati[i]:
                a.mapper.scalar_visibility = i not in rossi       # colori veri, oppure rosso se tocca qualcosa
                if i in rossi:
                    a.prop.color = "#ff4d4d"
            elif i > 0:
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

