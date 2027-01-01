"""
Funzioni "professionali" del Pannello mechArm, come classe da cui eredita la finestra principale:

  Stazione  frame di lavoro, oggetti (cubi, cilindri, STL), componenti virtuali (nastro, sensore, generatore)
  Programma MoveJ / MoveL / MoveC, logica (etichette, salti, contatori), disegno da SVG/DXF/testo, visione
  Analisi   verifica offline (collisioni, raggiungibilita', tempi), zona raggiungibile, registro, grafici,
            moviola, CSV, resoconto PDF
  PLC       server Modbus TCP (START/STOP/HOME, stato, angoli, bit di scambio)
  Visione   webcam, riconoscimento colore, calibrazione a 4 punti
  Classe    profilo docente/studente, zona di lavoro consentita
"""
import csv
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from . import CARTELLA_APP
from . import cinematica as mcore
from . import scena as msc
from . import disegno as mdis
from . import plc as mplc
from .programma import (normalizza_elemento, descrivi, verifica_programma, target_mondo, locale_da_mondo,
                               punti_disegno, genera_pallet_movel)

try:
    from . import visione as mvis
except Exception:   # pragma: no cover
    mvis = None

TIPI_NUOVI = ("movel", "movec", "disegno", "visione", "etichetta", "salta", "contatore", "plc_attendi", "plc_imposta")
VEL_MAX_STUDENTE = 40
ZONA_CONSIGLIATA = (-0.20, 0.27, -0.27, 0.27, 0.005, 0.40)   # m: x, y, z min/max per la punta


# ============================================================ navigazione laterale
class Navigatore(ttk.Frame):
    """Colonna di pulsanti a sinistra al posto delle linguette (entrano tutte le schede)."""

    def __init__(self, parent):
        super().__init__(parent)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)
        self.barra = ttk.Frame(self, padding=(0, 2, 4, 2))
        self.barra.grid(row=0, column=0, sticky="ns")
        self.var = tk.StringVar()
        self._figli = {}
        st = ttk.Style(self)
        st.configure("Nav.TRadiobutton", padding=(8, 7), anchor="w", font=("Segoe UI", 10))

    def add(self, figlio, text=""):
        nome = str(figlio)
        self._figli[nome] = figlio
        ttk.Radiobutton(self.barra, text=text, value=nome, variable=self.var, style="Nav.TRadiobutton",
                        command=self._mostra).pack(fill="x", pady=1)
        figlio.grid(row=0, column=1, sticky="nsew")
        figlio.grid_remove()
        if len(self._figli) == 1:
            self.var.set(nome)
            self._mostra()

    def _mostra(self):
        for nome, f in self._figli.items():
            if nome == self.var.get():
                f.grid()
            else:
                f.grid_remove()

    def select(self, figlio=None):
        if figlio is not None:
            self.var.set(str(figlio))
            self._mostra()
        return self.var.get()


# ============================================================ funzioni professionali
class FunzioniPro:

    # ------------------------------------------------------------ chiamate dai thread
    # Con alcune versioni di Tcl/Tk (es. Tk 9 delle Python "standalone") un after() chiamato da un thread
    # secondario non viene mai eseguito. Le richieste dei thread passano quindi da una coda letta dal
    # thread principale: funziona con qualsiasi Python.
    def after(self, ms, func=None, *args):
        if threading.current_thread() is threading.main_thread() or func is None:
            return super().after(ms, func, *args)
        self._coda_gui.put((ms, func, args))
        return None

    def _svuota_coda_gui(self):
        try:
            while True:
                ms, func, args = self._coda_gui.get_nowait()
                if ms:
                    super().after(ms, func, *args)
                else:
                    try:
                        func(*args)
                    except Exception as e:     # come Tk: l'errore di una richiesta non ferma le altre
                        print("callback:", e)
        except queue.Empty:
            pass
        super().after(25, self._svuota_coda_gui)

    # ------------------------------------------------------------ stato iniziale
    def _init_pro(self):
        self._coda_gui = queue.Queue()
        super().after(25, self._svuota_coda_gui)
        self.scena = msc.Scena()
        self.scena.frame["Tavolo"] = msc.mat_da_xyz_rz(0.16, 0.0, 0.0)
        ult = self.imp.get("stazione")
        if ult and os.path.exists(ult):
            try:
                self.scena.carica(ult)
            except Exception:
                pass
        self.plc = None
        self.registro = []
        self._t_reg0 = time.time()
        self.moviola_q = None
        self.via_movec = None
        self.webcam = None
        self.vis_H = self.imp.get("visione_H")
        self.vis_campione = None
        self.vis_rilevati = []
        self.profilo = "docente"
        self.nuvola = None
        self.verifica = None
        self.contatti = []
        self.contatti_live = []
        self.cicli_totali = 0
        self.passo_corrente = None
        self._t_scena = time.time()
        self._ultimo_cmd = 0.0

    # ------------------------------------------------------------ utilita' comuni
    def _dialogo(self, titolo, campi, nota=None):
        """Finestra con campi: [(chiave, etichetta, tipo, valore, opzioni)]. tipo: int float str scelta bool."""
        win = tk.Toplevel(self)
        win.title(titolo)
        win.transient(self)
        win.grab_set()
        f = ttk.Frame(win, padding=12)
        f.pack(fill="both", expand=True)
        var = {}
        r = 0
        if nota:
            ttk.Label(f, text=nota, foreground="#555", justify="left", wraplength=420).grid(row=r, column=0, columnspan=2, sticky="w", pady=(0, 8))
            r += 1
        for chiave, etichetta, tipo, valore, opzioni in campi:
            ttk.Label(f, text=etichetta).grid(row=r, column=0, sticky="w", pady=3, padx=(0, 8))
            if tipo == "bool":
                v = tk.BooleanVar(value=bool(valore))
                ttk.Checkbutton(f, variable=v).grid(row=r, column=1, sticky="w")
            elif tipo == "scelta":
                v = tk.StringVar(value=str(valore))
                ttk.Combobox(f, textvariable=v, values=opzioni, state="readonly", width=22).grid(row=r, column=1, sticky="w")
            else:
                v = tk.StringVar(value=str(valore))
                ttk.Entry(f, textvariable=v, width=24).grid(row=r, column=1, sticky="w")
            var[chiave] = (v, tipo)
            r += 1
        esito = {}

        def ok():
            try:
                for k, (v, tipo) in var.items():
                    x = v.get()
                    if tipo == "int":
                        x = int(float(str(x).replace(",", ".")))
                    elif tipo == "float":
                        x = float(str(x).replace(",", "."))
                    esito[k] = x
            except ValueError:
                messagebox.showwarning(titolo, "Controlla i valori numerici.", parent=win)
                esito.clear()
                return
            win.destroy()
        b = ttk.Frame(f)
        b.grid(row=r, column=0, columnspan=2, pady=(10, 0))
        ttk.Button(b, text="OK", command=ok).pack(side="left", padx=4)
        ttk.Button(b, text="Annulla", command=win.destroy).pack(side="left", padx=4)
        win.bind("<Return>", lambda e: ok())
        self.wait_window(win)
        return esito or None

    def _solo_docente(self, cosa="questa funzione"):
        if self.profilo == "studente":
            messagebox.showinfo("Modalità studente", f"In modalità studente {cosa} è bloccata.\n"
                                                     "Chiedi al docente (Stato → Classe).")
            return False
        return True

    def _posa_attuale_mondo(self):
        q = self._angoli_attuali()
        P, R = mcore.posa_tcp(q, self._tcp())
        return q, P, R

    def _frame_attivo(self):
        nome = self.cb_frame.get() if hasattr(self, "cb_frame") else "Mondo"
        return nome if nome in self.scena.frame else "Mondo"

    # ============================================================ scheda Stazione
    def _tab_stazione(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="🏭  Stazione")
        fr = ttk.LabelFrame(f, text=" Sistemi di riferimento (frame) ", padding=6)
        fr.pack(fill="x")
        ttk.Label(fr, text="Frame per i nuovi target").grid(row=0, column=0, sticky="w")
        self.cb_frame = ttk.Combobox(fr, values=list(self.scena.frame), state="readonly", width=14)
        self.cb_frame.set(self.imp.get("frame_attivo", "Tavolo") if self.imp.get("frame_attivo") in self.scena.frame else "Mondo")
        self.cb_frame.grid(row=0, column=1, sticky="w", padx=4)
        ttk.Button(fr, text="Nuovo da 3 punti…", command=self._frame_tre_punti).grid(row=1, column=0, sticky="ew", pady=(6, 0))
        ttk.Button(fr, text="Da coordinate…", command=self._frame_coordinate).grid(row=1, column=1, sticky="ew", padx=4, pady=(6, 0))
        ttk.Button(fr, text="Elimina", command=self._frame_elimina).grid(row=1, column=2, sticky="ew", pady=(6, 0))

        ob = ttk.LabelFrame(f, text=" Oggetti e componenti ", padding=6)
        ob.pack(fill="both", expand=True, pady=8)
        cols = ("nome", "tipo", "pos")
        self.tv_scena = ttk.Treeview(ob, columns=cols, show="headings", height=7, selectmode="browse")
        for c, t, w in zip(cols, ("Nome", "Tipo", "Posizione (mm)"), (110, 80, 170)):
            self.tv_scena.heading(c, text=t)
            self.tv_scena.column(c, width=w, anchor="w")
        self.tv_scena.pack(fill="both", expand=True)
        self.tv_scena.bind("<Double-1>", lambda e: self._oggetto_modifica())
        g = ttk.Frame(ob)
        g.pack(fill="x", pady=(6, 0))
        for c in range(4):
            g.columnconfigure(c, weight=1)
        bott = [("+ Cubo", lambda: self._oggetto_nuovo("box")), ("+ Cilindro", lambda: self._oggetto_nuovo("cilindro")),
                ("+ STL…", self._oggetto_stl), ("+ Ostacolo", lambda: self._oggetto_nuovo("ostacolo")),
                ("+ Nastro", lambda: self._componente_nuovo("nastro")), ("+ Sensore", lambda: self._componente_nuovo("sensore")),
                ("+ Generatore", lambda: self._componente_nuovo("generatore")), ("Modifica…", self._oggetto_modifica),
                ("Sotto la punta", self._oggetto_sotto_punta), ("Lascia", self._oggetto_lascia),
                ("Elimina", self._oggetto_elimina), ("Duplica", self._oggetto_duplica)]
        for k, (t, cmd) in enumerate(bott):
            ttk.Button(g, text=t, command=cmd).grid(row=k // 4, column=k % 4, sticky="ew", padx=1, pady=1)

        st = ttk.LabelFrame(f, text=" Stazione ", padding=6)
        st.pack(fill="x")
        for c in range(4):
            st.columnconfigure(c, weight=1)
        ttk.Button(st, text="Nuova", command=self._stazione_nuova).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(st, text="Esempio", command=self._stazione_esempio).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(st, text="Apri…", command=self._stazione_apri).grid(row=0, column=2, sticky="ew", padx=1)
        ttk.Button(st, text="Salva…", command=self._stazione_salva).grid(row=0, column=3, sticky="ew", padx=1)
        self.var_coll_sim = tk.BooleanVar(value=True)
        ttk.Checkbutton(st, text="In SIMULAZIONE ferma il programma se il braccio tocca qualcosa",
                        variable=self.var_coll_sim).grid(row=1, column=0, columnspan=4, sticky="w", pady=(6, 0))
        self.lbl_io_virtuali = ttk.Label(st, text="", foreground="#555", font=("Consolas", 9))
        self.lbl_io_virtuali.grid(row=2, column=0, columnspan=4, sticky="w")
        self._aggiorna_lista_scena()

    def _aggiorna_lista_scena(self):
        if not hasattr(self, "tv_scena"):
            return
        sel = self.tv_scena.selection()
        self.tv_scena.delete(*self.tv_scena.get_children())
        for o in self.scena.oggetti:
            p = o.posa
            tipo = {"box": "cubo", "cilindro": "cilindro", "stl": "STL"}.get(o.tipo, o.tipo)
            if o.fisso:
                tipo += " (fisso)"
            if o.attaccato:
                tipo += " ✋"
            self.tv_scena.insert("", "end", iid="o:" + o.nome,
                                 values=(o.nome, tipo, f"{p[0][3] * 1000:.0f}  {p[1][3] * 1000:.0f}  {p[2][3] * 1000:.0f}"))
        for c in self.scena.componenti:
            p = c.posa
            self.tv_scena.insert("", "end", iid="c:" + c.nome,
                                 values=(c.nome, c.tipo, f"{p[0][3] * 1000:.0f}  {p[1][3] * 1000:.0f}  {p[2][3] * 1000:.0f}"))
        for s in sel:
            if self.tv_scena.exists(s):
                self.tv_scena.selection_set(s)
        self.cb_frame["values"] = list(self.scena.frame)
        self._lista_ver = self.scena.versione
        self._segna_vista()

    def _sel_scena(self):
        s = self.tv_scena.selection()
        if not s:
            return None, None
        k, nome = s[0].split(":", 1)
        if k == "o":
            return "o", self.scena.trova(nome)
        return "c", next((c for c in self.scena.componenti if c.nome == nome), None)

    # ------------------------------------------------------------ frame
    def _frame_tre_punti(self):
        win = tk.Toplevel(self)
        win.title("Nuovo frame da 3 punti")
        win.transient(self)
        f = ttk.Frame(win, padding=12)
        f.pack()
        ttk.Label(f, justify="left", foreground="#555", text=(
            "Porta la punta (con la SIMULAZIONE o col braccio vero) sui tre punti e premi 'Usa punta':\n"
            "1 = origine (es. angolo del foglio o del pallet)\n2 = un punto lungo l'asse X\n"
            "3 = un punto qualsiasi del piano, dalla parte della Y positiva")).grid(row=0, column=0, columnspan=3, sticky="w")
        punti = [None, None, None]
        lbl = []
        for i in range(3):
            ttk.Label(f, text=f"Punto {i + 1}").grid(row=i + 1, column=0, sticky="w", pady=3)
            l = ttk.Label(f, text="—", width=26, font=("Consolas", 9))
            l.grid(row=i + 1, column=1)
            lbl.append(l)

            def usa(k=i):
                _, P, _ = self._posa_attuale_mondo()
                punti[k] = P
                lbl[k].config(text=f"{P[0] * 1000:.1f} {P[1] * 1000:.1f} {P[2] * 1000:.1f} mm")
            ttk.Button(f, text="Usa punta", command=usa).grid(row=i + 1, column=2, padx=4)
        ttk.Label(f, text="Nome").grid(row=4, column=0, sticky="w", pady=(8, 0))
        e_nome = ttk.Entry(f, width=18)
        e_nome.insert(0, f"Frame{len(self.scena.frame)}")
        e_nome.grid(row=4, column=1, sticky="w", pady=(8, 0))

        def crea():
            if None in punti:
                messagebox.showinfo("Frame", "Servono tutti e tre i punti.", parent=win)
                return
            try:
                F = msc.frame_da_tre_punti(*punti)
            except ValueError as e:
                messagebox.showwarning("Frame", str(e), parent=win)
                return
            nome = e_nome.get().strip() or "Frame"
            self.scena.frame[nome] = F
            self.scena.versione += 1
            self.cb_frame.set(nome)
            self._aggiorna_lista_scena()
            self.msg(f"Frame «{nome}» creato. I nuovi MoveL/MoveC useranno questo frame.")
            win.destroy()
        ttk.Button(f, text="Crea frame", command=crea).grid(row=5, column=0, columnspan=3, pady=(10, 0))

    def _frame_coordinate(self):
        d = self._dialogo("Frame da coordinate", [("nome", "Nome", "str", f"Frame{len(self.scena.frame)}", None),
                                                  ("x", "X origine (mm)", "float", 160, None), ("y", "Y origine (mm)", "float", 0, None),
                                                  ("z", "Z origine (mm)", "float", 0, None), ("rz", "Rotazione attorno a Z (°)", "float", 0, None)])
        if d:
            self.scena.frame[d["nome"]] = msc.mat_da_xyz_rz(d["x"] / 1000, d["y"] / 1000, d["z"] / 1000, d["rz"])
            self.scena.versione += 1
            self.cb_frame.set(d["nome"])
            self._aggiorna_lista_scena()

    def _frame_elimina(self):
        nome = self.cb_frame.get()
        if nome == "Mondo":
            return
        usato = [e["nome"] for e in self.sequenza if e.get("frame") == nome]
        if usato and not messagebox.askyesno("Frame", f"Il frame è usato da {len(usato)} passi. Eliminarlo lo stesso?\n"
                                                      "(quei passi useranno il frame Mondo)"):
            return
        self.scena.frame.pop(nome, None)
        self.scena.versione += 1
        self.cb_frame.set("Mondo")
        self._aggiorna_lista_scena()

    # ------------------------------------------------------------ oggetti
    def _oggetto_nuovo(self, tipo):
        _, P, _ = self._posa_attuale_mondo()
        x, y = (P[0], P[1]) if math.hypot(P[0], P[1]) > 0.08 else (0.15, 0.0)
        if tipo == "box":
            o = msc.Oggetto("cubo", "box", (0.025, 0.025, 0.025), msc.mat_da_xyz_rz(x, y, 0), "rosso")
        elif tipo == "cilindro":
            o = msc.Oggetto("cilindro", "cilindro", (0.03, 0.03, 0.04), msc.mat_da_xyz_rz(x, y, 0), "giallo")
        else:
            o = msc.Oggetto("ostacolo", "box", (0.08, 0.04, 0.10), msc.mat_da_xyz_rz(x, y, 0), "grigio",
                            prendibile=False, fisso=True)
        self.scena.aggiungi(o)
        self._aggiorna_lista_scena()
        self.tv_scena.selection_set("o:" + o.nome)
        self._oggetto_modifica()

    def _oggetto_stl(self):
        f = filedialog.askopenfilename(filetypes=[("Modelli STL", "*.stl"), ("Tutti", "*.*")])
        if not f:
            return
        try:
            o = msc.Oggetto(os.path.splitext(os.path.basename(f))[0][:20], "stl", file_stl=f,
                            posa=msc.mat_da_xyz_rz(0.15, 0.0, 0), colore="arancione")
        except Exception as e:
            messagebox.showerror("STL", f"Non riesco a leggere il file:\n{e}")
            return
        if max(o.dim) > 0.6:
            if messagebox.askyesno("STL", f"L'oggetto è grande {max(o.dim) * 1000:.0f} mm: il file è forse in metri o "
                                          "pollici?\nVuoi ridurlo di 1000 volte?"):
                v, fc = o.mesh
                o.mesh = ([[c / 1000 for c in p] for p in v], fc)
                o.dim = [d / 1000 for d in o.dim]
        self.scena.aggiungi(o)
        self._aggiorna_lista_scena()
        self.msg(f"Caricato {o.nome}: {o.dim[0] * 1000:.0f} × {o.dim[1] * 1000:.0f} × {o.dim[2] * 1000:.0f} mm")

    def _oggetto_modifica(self):
        k, o = self._sel_scena()
        if o is None:
            return
        if k == "c":
            return self._componente_modifica(o)
        p = o.posa
        campi = [("nome", "Nome", "str", o.nome, None),
                 ("x", "X (mm)", "float", round(p[0][3] * 1000, 1), None), ("y", "Y (mm)", "float", round(p[1][3] * 1000, 1), None),
                 ("z", "Z appoggio (mm)", "float", round(p[2][3] * 1000, 1), None), ("rz", "Rotazione Z (°)", "float", round(msc.rz_di(p), 1), None)]
        if o.tipo != "stl":
            if o.tipo == "cilindro":
                campi += [("dx", "Diametro (mm)", "float", round(o.dim[0] * 1000, 1), None)]
            else:
                campi += [("dx", "Lunghezza X (mm)", "float", round(o.dim[0] * 1000, 1), None),
                          ("dy", "Larghezza Y (mm)", "float", round(o.dim[1] * 1000, 1), None)]
            campi += [("dz", "Altezza (mm)", "float", round(o.dim[2] * 1000, 1), None)]
        campi += [("colore", "Colore", "scelta", o.colore, list(msc.COLORI)),
                  ("prendibile", "Si può prendere", "bool", o.prendibile, None),
                  ("fisso", "Fisso (ostacolo)", "bool", o.fisso, None)]
        d = self._dialogo(f"Oggetto {o.nome}", campi)
        if not d:
            return
        if d["nome"] != o.nome:
            o.nome = self.scena.nome_libero(d["nome"].strip() or o.nome)
        o.posa = msc.mat_da_xyz_rz(d["x"] / 1000, d["y"] / 1000, d["z"] / 1000, d["rz"])
        if o.tipo == "cilindro":
            o.dim = [d["dx"] / 1000, d["dx"] / 1000, d["dz"] / 1000]
        elif o.tipo == "box":
            o.dim = [d["dx"] / 1000, d["dy"] / 1000, d["dz"] / 1000]
        o.colore, o.prendibile, o.fisso = d["colore"], d["prendibile"], d["fisso"]
        self.scena.versione += 1
        self._aggiorna_lista_scena()

    def _componente_nuovo(self, tipo):
        c = {"nastro": msc.Nastro, "sensore": msc.Sensore, "generatore": msc.Generatore}[tipo]()
        c.nome = self.scena.nome_libero(tipo)
        self.scena.componenti.append(c)
        self.scena.versione += 1
        self._aggiorna_lista_scena()
        self.tv_scena.selection_set("c:" + c.nome)
        self._componente_modifica(c)

    def _componente_modifica(self, c):
        p = c.posa
        campi = [("x", "X (mm)", "float", round(p[0][3] * 1000, 1), None), ("y", "Y (mm)", "float", round(p[1][3] * 1000, 1), None),
                 ("z", "Z (mm)", "float", round(p[2][3] * 1000, 1), None), ("rz", "Rotazione Z (°)", "float", round(msc.rz_di(p), 1), None)]
        if c.tipo == "nastro":
            campi += [("lung", "Lunghezza (mm)", "float", c.lunghezza * 1000, None), ("larg", "Larghezza (mm)", "float", c.larghezza * 1000, None),
                      ("alt", "Altezza piano (mm)", "float", c.altezza * 1000, None), ("vel", "Velocità (mm/s)", "float", c.velocita * 1000, None),
                      ("pin", "Uscita che lo accende (pin)", "int", c.pin_comando, None)]
            nota = "Il nastro si muove quando il programma imposta a 1 l'uscita indicata (istruzione 'uscita')."
        elif c.tipo == "sensore":
            campi += [("pin", "Ingresso che attiva (pin)", "int", c.pin_uscita, None)]
            nota = "Quando un pezzo entra nella zona del sensore, l'ingresso indicato vale 1 (istruzione 'attendi ingresso')."
        else:
            campi += [("pin", "Uscita che crea un pezzo (pin)", "int", c.pin_comando, None),
                      ("periodo", "Oppure ogni N secondi (0 = no)", "float", c.periodo, None),
                      ("colore", "Colore dei pezzi", "scelta", c.modello.get("colore", "blu"), list(msc.COLORI))]
            nota = "Crea un pezzo quando l'uscita passa da 0 a 1 (o periodicamente mentre è a 1)."
        d = self._dialogo(f"{c.tipo.capitalize()} {c.nome}", campi, nota)
        if not d:
            return
        c.posa = msc.mat_da_xyz_rz(d["x"] / 1000, d["y"] / 1000, d["z"] / 1000, d["rz"])
        if c.tipo == "nastro":
            c.lunghezza, c.larghezza, c.altezza = d["lung"] / 1000, d["larg"] / 1000, d["alt"] / 1000
            c.velocita, c.pin_comando = d["vel"] / 1000, d["pin"]
        elif c.tipo == "sensore":
            c.pin_uscita = d["pin"]
        else:
            c.pin_comando, c.periodo = d["pin"], d["periodo"]
            c.modello["colore"] = d["colore"]
        self.scena.versione += 1
        self._aggiorna_lista_scena()

    def _oggetto_sotto_punta(self):
        k, o = self._sel_scena()
        if o is None or k != "o":
            messagebox.showinfo("Stazione", "Seleziona un oggetto.")
            return
        _, P, _ = self._posa_attuale_mondo()
        o.posa = msc.mat_da_xyz_rz(P[0], P[1], 0.0, msc.rz_di(o.posa))
        self.scena.versione += 1
        self._aggiorna_lista_scena()

    def _oggetto_lascia(self):
        o = self.scena.rilascia()
        self.msg(f"Rilasciato {o.nome}" if o else "La pinza non tiene niente.")
        self._aggiorna_lista_scena()

    def _oggetto_elimina(self):
        k, o = self._sel_scena()
        if o is not None:
            self.scena.rimuovi(o.nome)
            self._aggiorna_lista_scena()

    def _oggetto_duplica(self):
        k, o = self._sel_scena()
        if o is None or k != "o":
            return
        d = o.a_dict()
        n = msc.Oggetto.da_dict(d)
        n.mesh = o.mesh
        n.posa = [r[:] for r in o.posa]
        n.posa[1][3] += max(o.dim[1], 0.02) + 0.01
        self.scena.aggiungi(n)
        self._aggiorna_lista_scena()

    def _stazione_nuova(self):
        if not messagebox.askyesno("Stazione", "Svuotare la stazione (oggetti, componenti e frame)?"):
            return
        self.scena = msc.Scena()
        self.scena.frame["Tavolo"] = msc.mat_da_xyz_rz(0.16, 0.0, 0.0)
        self._aggiorna_lista_scena()

    def _stazione_esempio(self):
        self.scena = msc.stazione_esempio()
        self.cb_frame.set("Tavolo")
        self._aggiorna_lista_scena()
        self.msg("Stazione di esempio: tre cubi, contenitore, nastro con sensore e generatore di pezzi.")

    def _stazione_apri(self):
        f = filedialog.askopenfilename(filetypes=[("Stazione mechArm", "*.stazione.json *.json"), ("Tutti", "*.*")])
        if f:
            try:
                self.scena.carica(f)
                self.imp["stazione"] = f
                self._salva_impostazioni()
                self._aggiorna_lista_scena()
            except Exception as e:
                messagebox.showerror("Stazione", f"File non valido:\n{e}")

    def _stazione_salva(self):
        f = filedialog.asksaveasfilename(defaultextension=".stazione.json", initialfile="stazione.stazione.json",
                                         filetypes=[("Stazione mechArm", "*.stazione.json")])
        if f:
            self.scena.salva(f)
            self.imp["stazione"] = f
            self._salva_impostazioni()
            self.msg(f"Stazione salvata in {f}")

    # ------------------------------------------------------------ simulazione della stazione nel tempo
    def _passo_scena(self):
        ora = time.time()
        dt = min(0.3, ora - self._t_scena)
        self._t_scena = ora
        q = self.moviola_q or (self.sim_angoli if self.simulazione else self.reale_angoli)
        if q and self.scena.tenuto:
            self.scena.aggiorna_tenuto(mcore.frame_tcp(q, self._tcp()))
            self._vista_dirty = True
        if self.simulazione and self.scena.componenti:
            if self.scena.passo(dt):
                self._vista_dirty = True
        if hasattr(self, "lbl_io_virtuali") and self.simulazione and self.scena.componenti:
            u = " ".join(f"{k}={v}" for k, v in sorted(self.scena.io_uscite.items()))
            i = " ".join(f"{k}={v}" for k, v in sorted(self.scena.io_ingressi.items()))
            self.lbl_io_virtuali.config(text=f"I/O virtuali · uscite: {u or '—'} · ingressi: {i or '—'}")
        if getattr(self, "_lista_ver", -1) != self.scena.versione and self.scena.versione % 3 == 0:
            self._aggiorna_lista_scena()

    # ============================================================ istruzioni del programma
    def _menu_istruzioni(self, parent):
        mb = ttk.Menubutton(parent, text="+ Altre istruzioni ▾")
        m = tk.Menu(mb, tearoff=False)
        m.add_command(label="Attesa (tempo)", command=self._aggiungi_attesa)
        m.add_command(label="Pinza / pompa a braccio fermo", command=self._aggiungi_azione)
        m.add_command(label="Posa con coordinate del firmware", command=self._aggiungi_coord)
        m.add_separator()
        m.add_command(label="◆ Etichetta…", command=self._ins_etichetta)
        m.add_command(label="↪ Salta a etichetta…", command=self._ins_salta)
        m.add_command(label="# Contatore…", command=self._ins_contatore)
        m.add_separator()
        m.add_command(label="Attendi ingresso…", command=self._ins_attendi)
        m.add_command(label="Imposta uscita…", command=self._ins_uscita)
        m.add_command(label="Attendi bit dal PLC…", command=lambda: self._ins_plc("plc_attendi"))
        m.add_command(label="Imposta bit verso il PLC…", command=lambda: self._ins_plc("plc_imposta"))
        m.add_separator()
        m.add_command(label="✏ Disegno da file SVG/DXF…", command=self._ins_disegno_file)
        m.add_command(label="✏ Scritta…", command=self._ins_disegno_testo)
        m.add_command(label="📷 Prendi pezzo con la visione…", command=self._ins_visione)
        m.add_separator()
        m.add_command(label="Pallettizzazione…", command=self._pallettizza)
        mb["menu"] = m
        return mb

    def _target_attuale(self):
        q, P, R = self._posa_attuale_mondo()
        nome_f = self._frame_attivo()
        p_loc, rpy = locale_da_mondo(P, R, self.scena.frame[nome_f])
        return q, nome_f, [round(v, 2) for v in p_loc], [round(v, 2) for v in rpy]

    def _aggiungi_movel(self):
        q, fr, p, r = self._target_attuale()
        n = sum(1 for e in self.sequenza if e["tipo"] == "movel") + 1
        self._inserisci({"tipo": "movel", "nome": f"L{n}", "frame": fr, "P": p, "R": r, "angoli_rif": q, "pausa": 0.2})
        self.msg(f"MoveL L{n} su «{fr}»: {p[0]:.0f} {p[1]:.0f} {p[2]:.0f} mm. La punta ci arriverà in linea retta.")

    def _aggiungi_movec(self):
        q, fr, p, r = self._target_attuale()
        if self.via_movec is None:
            self.via_movec = (fr, p)
            self.btn_movec.config(text="+ MoveC: fine ▸")
            self.msg("Punto di passaggio memorizzato. Ora porta la punta al punto FINALE dell'arco e premi di nuovo MoveC.")
            return
        fr_v, via = self.via_movec
        self.via_movec = None
        self.btn_movec.config(text="+ MoveC")
        if fr_v != fr:
            Pw, _ = target_mondo({"frame": fr_v, "P": via, "R": [0, 0, 0]}, self.scena.frame)
            via, _ = locale_da_mondo(Pw, mcore.rot_da_rpy(0, 0, 0), self.scena.frame[fr])
        n = sum(1 for e in self.sequenza if e["tipo"] == "movec") + 1
        self._inserisci({"tipo": "movec", "nome": f"C{n}", "frame": fr, "via": via, "P": p, "R": r, "angoli_rif": q, "pausa": 0.2})
        self.msg(f"MoveC C{n}: arco dal punto precedente, passando per il punto memorizzato.")

    def _ins_etichetta(self):
        d = self._dialogo("Etichetta", [("et", "Nome dell'etichetta", "str", f"punto{len(self.sequenza) + 1}", None)],
                          "Un segnaposto nel programma: le istruzioni 'Salta' possono tornare qui.")
        if d:
            self._inserisci({"tipo": "etichetta", "nome": d["et"], "etichetta": d["et"]})

    def _ins_salta(self, e=None):
        etichette = ["inizio", "fine"] + [x["etichetta"] for x in self.sequenza if x["tipo"] == "etichetta"]
        cond = {"sempre": "sempre", "ingresso": "se un ingresso vale…", "plc": "se un bit del PLC vale…",
                "contatore_minore": "finché un contatore è minore di…"}
        e = e or {}
        d = self._dialogo("Salta a etichetta", [
            ("dest", "Destinazione", "scelta", e.get("destinazione", etichette[-1]), etichette),
            ("cond", "Condizione", "scelta", cond[e.get("condizione", "contatore_minore")], list(cond.values())),
            ("pin", "Ingresso (pin)", "int", e.get("pin", 35), None), ("bit", "Bit PLC", "int", e.get("bit", 8), None),
            ("val", "Valore (0/1)", "int", e.get("valore", 1), None),
            ("cont", "Contatore", "str", e.get("contatore", "pezzi"), None), ("lim", "Limite", "int", e.get("limite", 3), None)],
            "Esempio di ciclo: Contatore 'pezzi' azzera → Etichetta 'ciclo' → … → Contatore +1 → "
            "Salta a 'ciclo' finché pezzi < 3.")
        if not d:
            return None
        inv = {v: k for k, v in cond.items()}
        dati = {"tipo": "salta", "nome": "salta", "destinazione": d["dest"], "condizione": inv[d["cond"]],
                "pin": d["pin"], "bit": d["bit"], "valore": d["val"], "contatore": d["cont"], "limite": d["lim"]}
        if not e:
            self._inserisci(dati)
        return dati

    def _ins_contatore(self, e=None):
        e = e or {}
        d = self._dialogo("Contatore", [("cont", "Nome", "str", e.get("contatore", "pezzi"), None),
                                         ("op", "Operazione", "scelta", e.get("operazione", "incrementa"), ["incrementa", "azzera"])])
        if not d:
            return None
        dati = {"tipo": "contatore", "nome": f"{d['cont']} {'+1' if d['op'] == 'incrementa' else '=0'}",
                "contatore": d["cont"], "operazione": d["op"]}
        if not e:
            self._inserisci(dati)
        return dati

    def _ins_attendi(self):
        d = self._dialogo("Attendi ingresso", [("pin", "Ingresso (pin)", "int", 35, None), ("val", "Valore atteso", "int", 1, None),
                                                ("to", "Tempo massimo s (0 = senza limite)", "float", 0, None)])
        if d:
            self._inserisci({"tipo": "attendi", "nome": "attendi", "pin": d["pin"], "valore": d["val"], "timeout": d["to"]})

    def _ins_uscita(self):
        d = self._dialogo("Imposta uscita", [("pin", "Uscita (pin)", "int", 26, None), ("val", "Valore", "int", 1, None)],
                          "In SIMULAZIONE le uscite comandano i componenti virtuali (nastro, generatore).")
        if d:
            self._inserisci({"tipo": "uscita", "nome": "uscita", "pin": d["pin"], "valore": d["val"]})

    def _ins_plc(self, tipo):
        d = self._dialogo("Bit PLC", [("bit", "Numero del bit (8-15 consigliati)", "int", 8, None), ("val", "Valore", "int", 1, None)],
                          "Attendi: il PLC scrive le coil 8-15. Imposta: il PLC legge i discrete input 8-15.")
        if d:
            self._inserisci({"tipo": tipo, "nome": "PLC", "bit": d["bit"], "valore": d["val"]})

    def _ins_disegno_file(self):
        f = filedialog.askopenfilename(filetypes=[("Disegni", "*.svg *.dxf"), ("SVG", "*.svg"), ("DXF", "*.dxf")])
        if not f:
            return
        try:
            tratti = mdis.leggi_disegno(f)
        except Exception as e:
            messagebox.showerror("Disegno", f"Non riesco a leggere il file:\n{e}")
            return
        if not tratti:
            messagebox.showinfo("Disegno", "Nel file non ci sono linee da disegnare.")
            return
        self._dialogo_disegno(tratti, os.path.basename(f))

    def _ins_disegno_testo(self):
        d = self._dialogo("Scritta", [("t", "Testo (lettere, numeri, - .)", "str", "MECHARM", None)])
        if d and d["t"].strip():
            self._dialogo_disegno(mdis.testo_a_tratti(d["t"], 10), d["t"][:16])

    def _dialogo_disegno(self, tratti, nome):
        x0, y0, x1, y1 = mdis.ingombro(tratti)
        frames = list(self.scena.frame)
        d = self._dialogo("Disegno", [
            ("frame", "Frame del foglio", "scelta", "Tavolo" if "Tavolo" in frames else self._frame_attivo(), frames),
            ("w", "Larghezza massima (mm)", "float", 80, None), ("h", "Altezza massima (mm)", "float", 60, None),
            ("ox", "Posizione X dell'angolo (mm)", "float", -40, None), ("oy", "Posizione Y dell'angolo (mm)", "float", -30, None),
            ("z", "Quota della penna (mm)", "float", 0, None), ("alz", "Alzata tra i tratti (mm)", "float", 10, None),
            ("vel", "Velocità (%)", "int", 30, None)],
            f"Disegno originale {x1 - x0:.0f} × {y1 - y0:.0f} mm, {len(tratti)} tratti. Viene scalato per entrare nel "
            "rettangolo e messo con l'angolo in basso a sinistra nella posizione indicata, sul frame scelto.\n"
            "Consiglio: crea un frame 'Foglio' con 3 punti sul foglio vero (Stazione → Nuovo da 3 punti).")
        if not d:
            return
        t = mdis.ordina_tratti(mdis.semplifica(mdis.adatta(tratti, d["w"], d["h"]), 0.3))
        t = [[(x + d["ox"], y + d["oy"]) for x, y in tr] for tr in t]
        self._inserisci({"tipo": "disegno", "nome": f"disegno {nome}", "frame": d["frame"], "tratti": t,
                         "z_penna": d["z"], "alzata": d["alz"], "vel": d["vel"], "pausa": 0})
        self.msg(f"Disegno aggiunto: {len(t)} tratti, {mdis.lunghezza(t):.0f} mm di linea. Provalo in SIMULAZIONE.")

    def _ins_visione(self, e=None):
        e = e or {}
        frames = list(self.scena.frame)
        colori = list(mvis.COLORI_HSV) if mvis else ["rosso", "verde", "blu", "giallo", "arancione"]
        d = self._dialogo("Prendi pezzo con la visione", [
            ("col", "Colore del pezzo", "scelta", e.get("colore", "rosso"), colori),
            ("frame", "Frame del tavolo", "scelta", e.get("frame", "Tavolo" if "Tavolo" in frames else "Mondo"), frames),
            ("z", "Quota di presa (mm)", "float", e.get("z_presa", 12), None), ("alz", "Avvicinamento dall'alto (mm)", "float", e.get("alzata", 40), None),
            ("ut", "Utensile", "scelta", e.get("utensile", "pinza"), ["pinza", "ventosa"]),
            ("all", "Ruota la pinza come il pezzo", "bool", e.get("allinea", True), None)],
            "Con la webcam calibrata (scheda Visione) il braccio cerca il pezzo e lo prende. In SIMULAZIONE senza "
            "webcam usa gli oggetti della stazione con quel colore.")
        if not d:
            return None
        dati = {"tipo": "visione", "nome": f"visione {d['col']}", "colore": d["col"], "frame": d["frame"], "z_presa": d["z"],
                "alzata": d["alz"], "utensile": d["ut"], "allinea": d["all"]}
        if not e:
            self._inserisci(dati)
        return dati

    def _modifica_pro(self, i, e):
        t = e["tipo"]
        if t in ("movel", "movec"):
            frames = list(self.scena.frame)
            campi = [("nome", "Nome", "str", e["nome"], None), ("frame", "Frame", "scelta", e["frame"], frames),
                     ("x", "X (mm)", "float", e["P"][0], None), ("y", "Y (mm)", "float", e["P"][1], None), ("z", "Z (mm)", "float", e["P"][2], None),
                     ("rx", "RX (°)", "float", e["R"][0], None), ("ry", "RY (°)", "float", e["R"][1], None), ("rz", "RZ (°)", "float", e["R"][2], None)]
            if t == "movec":
                campi += [("vx", "Via X (mm)", "float", e["via"][0], None), ("vy", "Via Y (mm)", "float", e["via"][1], None),
                          ("vz", "Via Z (mm)", "float", e["via"][2], None)]
            campi += [("attuale", "Sostituisci con la posa attuale della punta", "bool", False, None)]
            d = self._dialogo(f"Modifica {e['nome']}", campi)
            if not d:
                return
            e["nome"] = d["nome"]
            if d["attuale"]:
                q, fr, p, r = self._target_attuale()
                e.update(frame=fr, P=p, R=r, angoli_rif=q)
            else:
                if d["frame"] != e["frame"]:   # stesso punto nel mondo, espresso nel nuovo frame
                    Pw, Rw = target_mondo(e, self.scena.frame)
                    p, r = locale_da_mondo(Pw, Rw, self.scena.frame[d["frame"]])
                    e.update(frame=d["frame"], P=[round(v, 2) for v in p], R=[round(v, 2) for v in r])
                else:
                    e["P"] = [d["x"], d["y"], d["z"]]
                    e["R"] = [d["rx"], d["ry"], d["rz"]]
                if t == "movec":
                    e["via"] = [d["vx"], d["vy"], d["vz"]]
        elif t == "salta":
            n = self._ins_salta(e)
            if n:
                e.update(n)
        elif t == "contatore":
            n = self._ins_contatore(e)
            if n:
                e.update(n)
        elif t == "visione":
            n = self._ins_visione(e)
            if n:
                e.update(n)
        elif t == "etichetta":
            d = self._dialogo("Etichetta", [("et", "Nome", "str", e["etichetta"], None)])
            if d:
                vecchia = e["etichetta"]
                e["etichetta"] = e["nome"] = d["et"]
                for x in self.sequenza:
                    if x["tipo"] == "salta" and x["destinazione"] == vecchia:
                        x["destinazione"] = d["et"]
        elif t in ("plc_attendi", "plc_imposta"):
            d = self._dialogo("Bit PLC", [("bit", "Bit", "int", e["bit"], None), ("val", "Valore", "int", e["valore"], None)])
            if d:
                e["bit"], e["valore"] = d["bit"], d["val"]
        elif t == "disegno":
            frames = list(self.scena.frame)
            d = self._dialogo("Disegno", [("nome", "Nome", "str", e["nome"], None), ("frame", "Frame", "scelta", e["frame"], frames),
                                          ("z", "Quota penna (mm)", "float", e["z_penna"], None),
                                          ("alz", "Alzata (mm)", "float", e["alzata"], None),
                                          ("dx", "Sposta X (mm)", "float", 0, None), ("dy", "Sposta Y (mm)", "float", 0, None)])
            if d:
                e.update(nome=d["nome"], frame=d["frame"], z_penna=d["z"], alzata=d["alz"])
                e["tratti"] = [[(x + d["dx"], y + d["dy"]) for x, y in tr] for tr in e["tratti"]]
        self.sequenza[i] = normalizza_elemento(e)
        self._ridisegna(i)

    # ============================================================ scheda Analisi
    def _tab_analisi(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="📊  Analisi")
        vf = ttk.LabelFrame(f, text=" Verifica del programma (senza muovere il braccio) ", padding=6)
        vf.pack(fill="both", expand=True)
        r0 = ttk.Frame(vf)
        r0.pack(fill="x")
        ttk.Button(r0, text="▶ Verifica", style="Big.TButton", command=self._verifica).pack(side="left")
        self.var_mostra_verifica = tk.BooleanVar(value=True)
        ttk.Checkbutton(r0, text="Mostra il percorso nella vista 3D", variable=self.var_mostra_verifica,
                        command=self._segna_vista).pack(side="left", padx=8)
        self.lbl_verifica = ttk.Label(vf, text="Controlla collisioni (tavolo, oggetti, se stesso), raggiungibilità,\n"
                                               "fine corsa, zona di lavoro e stima il tempo di ciclo.", foreground="#555")
        self.lbl_verifica.pack(anchor="w", pady=4)
        self.txt_verifica = tk.Text(vf, height=10, width=52, font=("Consolas", 9), wrap="word")
        self.txt_verifica.pack(fill="both", expand=True)
        self.txt_verifica.tag_configure("ok", foreground="#0a7d00")
        self.txt_verifica.tag_configure("err", foreground="#b00000")
        self.txt_verifica.tag_configure("warn", foreground="#b36b00")

        zr = ttk.LabelFrame(f, text=" Posa attuale ", padding=6)
        zr.pack(fill="x", pady=6)
        self.var_nuvola = tk.BooleanVar(value=False)
        ttk.Checkbutton(zr, text="Mostra la zona raggiungibile dalla punta", variable=self.var_nuvola,
                        command=self._toggle_nuvola).pack(anchor="w")
        self.lbl_avvisi = ttk.Label(zr, text="—", foreground="#555", justify="left", wraplength=400)
        self.lbl_avvisi.pack(anchor="w", pady=(4, 0))

        rg = ttk.LabelFrame(f, text=" Registro dei movimenti ", padding=6)
        rg.pack(fill="x")
        self.var_reg = tk.BooleanVar(value=True)
        ttk.Checkbutton(rg, text="Registra durante l'esecuzione e i movimenti", variable=self.var_reg).grid(row=0, column=0, columnspan=4, sticky="w")
        for c in range(4):
            rg.columnconfigure(c, weight=1)
        ttk.Button(rg, text="Grafici", command=self._grafici).grid(row=1, column=0, sticky="ew", padx=1, pady=2)
        ttk.Button(rg, text="Moviola", command=self._moviola).grid(row=1, column=1, sticky="ew", padx=1, pady=2)
        ttk.Button(rg, text="CSV…", command=self._esporta_csv).grid(row=1, column=2, sticky="ew", padx=1, pady=2)
        ttk.Button(rg, text="Svuota", command=lambda: (self.registro.clear(), self._agg_lbl_registro())).grid(row=1, column=3, sticky="ew", padx=1, pady=2)
        self.lbl_registro = ttk.Label(rg, text="0 campioni", foreground="#555")
        self.lbl_registro.grid(row=2, column=0, columnspan=4, sticky="w")
        ttk.Button(f, text="📄 Resoconto PDF del programma…", command=self._resoconto_pdf).pack(fill="x", pady=(6, 0))

    def _verifica(self):
        if not self.sequenza:
            messagebox.showinfo("Verifica", "Il programma è vuoto.")
            return
        q0 = self._angoli_attuali()
        self.lbl_verifica.config(text="Verifica in corso…")
        prog = [dict(e) for e in self.sequenza]
        args = (prog, q0, self._tcp(), self.scena.frame, self._velocita(), self.scena,
                bool(self.var_lineare.get()), self._zona_attiva(), 3, bool(self.var_graduale.get()))

        def worker():
            try:
                ris = verifica_programma(*args)
            except Exception as e:
                ris = {"ok": False, "errori": [(0, f"errore interno: {e}")], "collisioni": [], "problemi": [],
                       "tempo": 0, "percorso": []}
            self.after(0, lambda: self._mostra_verifica(ris))
        threading.Thread(target=worker, daemon=True).start()

    def _mostra_verifica(self, ris):
        self.verifica = ris
        t = self.txt_verifica
        t.delete("1.0", "end")
        nome = lambda i: self.sequenza[i]["nome"] if 0 <= i < len(self.sequenza) else "?"
        gravi = bool(ris["errori"] or ris["collisioni"])
        if ris["ok"]:
            t.insert("end", "✔ Nessun problema trovato.\n", "ok")
        elif not gravi:
            t.insert("end", "✔ Nessuna collisione né errore; ci sono solo avvisi.\n", "ok")
        for i, m in ris["errori"]:
            t.insert("end", f"✖ Passo {i + 1} «{nome(i)}»: {m}\n", "err")
        visti = set()
        for i, pezzo, contro in ris["collisioni"]:
            if (i, pezzo, contro) in visti:
                continue
            visti.add((i, pezzo, contro))
            t.insert("end", f"✖ Passo {i + 1} «{nome(i)}»: collisione {pezzo} ↔ {contro}\n", "err")
        for i, m in ris["problemi"]:
            t.insert("end", f"⚠ Passo {i + 1} «{nome(i)}»: {m}\n", "warn")
        t.insert("end", f"\nTempo di ciclo stimato: {ris['tempo']:.1f} s alla velocità {self._velocita()}%\n")
        self.lbl_verifica.config(text=("✔ Programma verificato" if ris["ok"] else
                                       "✔ Verificato, con avvisi" if not gravi else "✖ Trovati dei problemi: vedi sotto")
                                 + f" · ciclo ≈ {ris['tempo']:.1f} s")
        # evidenzia i passi con errori nella sequenza
        self.tv.tag_configure("errore", background="#ffd9d9")
        self.tv.tag_configure("avviso", background="#fff1cc")
        cattivi = {i for i, *_ in ris["errori"]} | {i for i, *_ in ris["collisioni"]}
        dubbi = {i for i, _ in ris["problemi"]}
        for iid in self.tv.get_children():
            k = int(iid)
            self.tv.item(iid, tags=("errore",) if k in cattivi else ("avviso",) if k in dubbi else ())
        self._segna_vista()

    def _toggle_nuvola(self):
        if not self.var_nuvola.get():
            self.nuvola = None
            self._segna_vista()
            return
        tcp = self._tcp()
        self.msg("Calcolo della zona raggiungibile…")

        def worker():
            pts = mcore.nuvola_raggiungibile(tcp, n=1800)
            self.nuvola = pts
            self._vista_dirty = True
            self.msg(f"Zona raggiungibile: {len(pts)} posizioni della punta (con l'utensile attuale, senza toccare il tavolo).")
        threading.Thread(target=worker, daemon=True).start()

    def _aggiorna_avvisi(self, q):
        if not hasattr(self, "lbl_avvisi") or not q:
            return
        av = mcore.avvisi_posa(q, self._tcp())
        if self.contatti_live:
            av.insert(0, "CONTATTO: " + ", ".join(f"{a} ↔ {b}" for a, b in self.contatti_live[:3]))
        P, _ = mcore.posa_tcp(q, self._tcp())
        testo = f"Punta: X {P[0] * 1000:.0f}  Y {P[1] * 1000:.0f}  Z {P[2] * 1000:.0f} mm\n"
        testo += ("⚠ " + "\n⚠ ".join(av)) if av else "✔ nessun fine corsa, singolarità o contatto"
        self.lbl_avvisi.config(text=testo, foreground="#b00000" if self.contatti_live else ("#b36b00" if av else "#0a7d00"))

    # ------------------------------------------------------------ registro
    def _registra_campione(self):
        if not getattr(self, "var_reg", None) or not self.var_reg.get():
            return
        attivo = self.in_riproduzione or (time.time() - max(self.ultimo_live, self._ultimo_cmd)) < 1.5
        if not attivo:
            return
        q = self.sim_angoli if self.simulazione else self.reale_angoli
        if not q:
            return
        P, _ = mcore.posa_tcp(q, self._tcp())
        self.registro.append((time.time() - self._t_reg0, [round(a, 2) for a in q], [round(v * 1000, 1) for v in P],
                              self.passo_corrente if self.passo_corrente is not None else -1))
        if len(self.registro) > 30000:
            del self.registro[:5000]
        if len(self.registro) % 10 == 0:
            self._agg_lbl_registro()

    def _agg_lbl_registro(self):
        if hasattr(self, "lbl_registro"):
            n = len(self.registro)
            dur = self.registro[-1][0] - self.registro[0][0] if n > 1 else 0
            self.lbl_registro.config(text=f"{n} campioni · {dur:.0f} s registrati")

    def _grafici(self):
        if len(self.registro) < 3:
            messagebox.showinfo("Grafici", "Registro vuoto: esegui un programma o muovi il braccio.")
            return
        try:
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        except Exception:
            messagebox.showerror("Grafici", "Serve matplotlib.")
            return
        t0 = self.registro[0][0]
        t = [r[0] - t0 for r in self.registro]
        q = [r[1] for r in self.registro]
        P = [r[2] for r in self.registro]
        win = tk.Toplevel(self)
        win.title("Grafici del registro")
        win.geometry("900x700")
        fig = Figure(figsize=(9, 7), dpi=90)
        a1, a2, a3 = fig.add_subplot(311), fig.add_subplot(312), fig.add_subplot(313)
        for j in range(6):
            a1.plot(t, [x[j] for x in q], label=mcore.NOMI_GIUNTI[j])
        a1.set_ylabel("angolo (°)")
        a1.legend(fontsize=7, ncol=6, loc="upper center")
        a1.grid(alpha=0.3)
        for j in range(6):
            v = [0.0] + [(q[k][j] - q[k - 1][j]) / max(1e-3, t[k] - t[k - 1]) for k in range(1, len(t))]
            a2.plot(t, v)
        a2.set_ylabel("velocità giunti (°/s)")
        a2.grid(alpha=0.3)
        vp = [0.0] + [math.dist(P[k], P[k - 1]) / max(1e-3, t[k] - t[k - 1]) for k in range(1, len(t))]
        a3.plot(t, vp, color="#c2185b", label="velocità punta (mm/s)")
        a3b = a3.twinx()
        a3b.plot(t, [p[2] for p in P], color="#1f77b4", alpha=0.6, label="Z punta (mm)")
        a3.set_xlabel("tempo (s)")
        a3.set_ylabel("mm/s")
        a3b.set_ylabel("Z (mm)")
        a3.grid(alpha=0.3)
        fig.tight_layout()
        FigureCanvasTkAgg(fig, master=win).get_tk_widget().pack(fill="both", expand=True)

    def _esporta_csv(self):
        if not self.registro:
            messagebox.showinfo("CSV", "Registro vuoto.")
            return
        f = filedialog.asksaveasfilename(defaultextension=".csv", initialfile="registro_mecharm.csv",
                                         filetypes=[("CSV", "*.csv")])
        if not f:
            return
        t0 = self.registro[0][0]
        with open(f, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh, delimiter=";")
            w.writerow(["t_s", "J1", "J2", "J3", "J4", "J5", "J6", "X_mm", "Y_mm", "Z_mm", "passo"])
            for t, q, P, passo in self.registro:
                w.writerow([f"{t - t0:.3f}".replace(".", ",")] + [f"{a:.2f}".replace(".", ",") for a in q]
                           + [f"{v:.1f}".replace(".", ",") for v in P] + [passo + 1 if passo >= 0 else ""])
        self.msg(f"Registro esportato in {f} (separatore ; e virgola decimale, si apre in Excel).")

    def _moviola(self):
        if len(self.registro) < 2:
            messagebox.showinfo("Moviola", "Registro vuoto.")
            return
        win = tk.Toplevel(self)
        win.title("Moviola")
        win.transient(self)
        f = ttk.Frame(win, padding=10)
        f.pack(fill="x")
        n = len(self.registro)
        var = tk.IntVar(value=0)
        lbl = ttk.Label(f, text="", font=("Consolas", 9))
        stato = {"play": False}

        def mostra(*_):
            k = max(0, min(n - 1, int(var.get())))
            t, q, P, passo = self.registro[k]
            self.moviola_q = q
            self._vista_dirty = True
            lbl.config(text=f"t = {t - self.registro[0][0]:6.2f} s · passo {passo + 1 if passo >= 0 else '-'} · "
                            f"giunti {' '.join(f'{a:.0f}' for a in q)} · punta {P[0]:.0f} {P[1]:.0f} {P[2]:.0f} mm")
        s = ttk.Scale(f, from_=0, to=n - 1, variable=var, length=560, command=mostra)
        s.pack(fill="x")
        lbl.pack(anchor="w", pady=4)
        b = ttk.Frame(f)
        b.pack()

        def play():
            stato["play"] = not stato["play"]
            avanza()

        def avanza():
            if not stato["play"] or not win.winfo_exists():
                return
            k = int(var.get()) + 1
            if k >= n:
                stato["play"] = False
                return
            var.set(k)
            mostra()
            dt = (self.registro[k][0] - self.registro[k - 1][0]) if k > 0 else 0.1
            win.after(int(max(20, min(500, dt * 1000))), avanza)
        ttk.Button(b, text="⏮", command=lambda: (var.set(0), mostra())).pack(side="left", padx=2)
        ttk.Button(b, text="▶ / ❚❚", command=play).pack(side="left", padx=2)
        ttk.Button(b, text="⏭", command=lambda: (var.set(n - 1), mostra())).pack(side="left", padx=2)

        def chiudi():
            stato["play"] = False
            self.moviola_q = None
            self._vista_dirty = True
            win.destroy()
        win.protocol("WM_DELETE_WINDOW", chiudi)
        mostra()

    # ------------------------------------------------------------ resoconto PDF
    def _resoconto_pdf(self):
        try:
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_pdf import PdfPages
            from matplotlib.backends.backend_agg import FigureCanvasAgg
        except Exception:
            messagebox.showerror("Resoconto", "Serve matplotlib.")
            return
        f = filedialog.asksaveasfilename(defaultextension=".pdf", initialfile="resoconto_mecharm.pdf",
                                         filetypes=[("PDF", "*.pdf")])
        if not f:
            return
        if self.verifica is None and self.sequenza:
            self.verifica = verifica_programma([dict(e) for e in self.sequenza], self._angoli_attuali(), self._tcp(),
                                               self.scena.frame, self._velocita(), self.scena,
                                               bool(self.var_lineare.get()), self._zona_attiva(), 3,
                                               bool(self.var_graduale.get()))
        ris = self.verifica or {"ok": True, "errori": [], "collisioni": [], "problemi": [], "tempo": 0, "percorso": []}
        with PdfPages(f) as pdf:
            # pagina 1: dati e programma
            fig = Figure(figsize=(8.27, 11.69))
            FigureCanvasAgg(fig)
            fig.text(0.07, 0.95, "Resoconto programma mechArm 270", fontsize=17, weight="bold")
            fig.text(0.07, 0.925, time.strftime("%d/%m/%Y %H:%M") + f" · utensile: {self.cb_utensile.get()} "
                                                                     f"({self._tcp()} mm) · velocità {self._velocita()}%", fontsize=9, color="#444")
            esito = "VERIFICATO senza problemi" if ris["ok"] else "CON PROBLEMI (vedi sotto)"
            fig.text(0.07, 0.895, f"Verifica: {esito} · tempo di ciclo stimato {ris['tempo']:.1f} s", fontsize=10,
                     color="#0a7d00" if ris["ok"] else "#b00000")
            y = 0.86
            fig.text(0.07, y, "Passi del programma", fontsize=12, weight="bold")
            y -= 0.022
            for i, e in enumerate(self.sequenza[:70]):
                extra = f" · {e['pinza']}" if e.get("pinza", "-") != "-" else ""
                fig.text(0.07, y, f"{i + 1:3d}. {e['nome'][:22]:22s}  {descrivi(e)[:70]}{extra}", fontsize=7.5, family="monospace")
                y -= 0.0115
                if y < 0.25:
                    fig.text(0.07, y, f"… altri {len(self.sequenza) - i - 1} passi", fontsize=7.5)
                    break
            y = min(y, 0.24)
            fig.text(0.07, y, "Esito della verifica", fontsize=12, weight="bold")
            y -= 0.02
            righe = ([f"Errore passo {i + 1}: {m}" for i, m in ris["errori"]] +
                     [f"Collisione passo {i + 1}: {a} ↔ {b}" for i, a, b in ris["collisioni"]] +
                     [f"Avviso passo {i + 1}: {m}" for i, m in ris["problemi"]]) or ["Nessun problema."]
            for r in righe[:14]:
                fig.text(0.07, y, r[:110], fontsize=8)
                y -= 0.012
            pdf.savefig(fig)
            # pagina 2: immagine 3D e grafici
            fig = Figure(figsize=(8.27, 11.69))
            FigureCanvasAgg(fig)
            if self.vista_foto is not None:
                try:
                    img = self.vista_foto.pl.screenshot(return_img=True)
                    ax = fig.add_axes([0.05, 0.52, 0.9, 0.43])
                    ax.imshow(img)
                    ax.axis("off")
                    ax.set_title("Vista della stazione", fontsize=11)
                except Exception:
                    pass
            dati = [(k, q) for k, (_, q) in enumerate(ris.get("percorso", []))] if ris.get("percorso") else []
            if self.registro:
                t0 = self.registro[0][0]
                xs = [r[0] - t0 for r in self.registro]
                qs = [r[1] for r in self.registro]
                xl = "tempo (s) — dal registro"
            elif dati:
                xs = [k for k, _ in dati]
                qs = [q for _, q in dati]
                xl = "punto del percorso verificato"
            else:
                xs, qs, xl = [], [], ""
            if xs:
                ax = fig.add_axes([0.1, 0.08, 0.85, 0.38])
                for j in range(6):
                    ax.plot(xs, [q[j] for q in qs], label=mcore.NOMI_GIUNTI[j])
                ax.set_xlabel(xl)
                ax.set_ylabel("angolo (°)")
                ax.legend(fontsize=7, ncol=3)
                ax.grid(alpha=0.3)
            pdf.savefig(fig)
        self.msg(f"Resoconto salvato in {f}")

    # ============================================================ scheda PLC
    def _tab_plc(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="🔌  PLC")
        ttk.Label(f, justify="left", foreground="#555", wraplength=410, text=(
            "Il pannello fa da server Modbus TCP: il PLC (client) avvia e ferma il programma, "
            "legge stato, passo, cicli, angoli e posizione, e scambia bit con le istruzioni del programma.")).pack(anchor="w")
        r = ttk.Frame(f)
        r.pack(fill="x", pady=8)
        ttk.Label(r, text="Porta").pack(side="left")
        self.var_porta_plc = tk.IntVar(value=int(self.imp.get("porta_plc", 1502)))
        ttk.Spinbox(r, from_=1, to=65535, width=7, textvariable=self.var_porta_plc).pack(side="left", padx=4)
        self.btn_plc = ttk.Button(r, text="Avvia server", command=self._plc_toggle)
        self.btn_plc.pack(side="left", padx=6)
        self.lbl_plc = ttk.Label(f, text="● server fermo", foreground="#b00000")
        self.lbl_plc.pack(anchor="w")
        self.var_plc_comanda = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Il PLC può avviare/fermare il programma e andare in Home",
                        variable=self.var_plc_comanda).pack(anchor="w", pady=(4, 6))
        mappa = tk.Text(f, height=24, width=54, font=("Consolas", 9))
        mappa.insert("1.0", (
            "COIL (il PLC scrive)               DISCRETE INPUT (il PLC legge)\n"
            " 0 START  (fronte di salita)        0 PRONTO\n"
            " 1 STOP                             1 IN ESECUZIONE\n"
            " 2 HOME                             2 FINE CICLO (impulso 1 s)\n"
            " 3 AZZERA CICLI                     3 ERRORE / PROTEZIONE\n"
            " 8..15 bit per 'Attendi bit PLC'    4 SIMULAZIONE\n"
            "                                    8..15 bit da 'Imposta bit PLC'\n\n"
            "HOLDING REGISTER (il PLC scrive)    INPUT REGISTER (il PLC legge)\n"
            " 0 velocità % (0 = non cambia)      0 passo corrente (0 = fermo)\n"
            "                                    1 cicli completati\n"
            "                                    2..7 giunti J1..J6 in 0,1°\n"
            "                                    8..10 punta X,Y,Z in 0,1 mm\n\n"
            "Siemens S7-1200/1500: blocco MB_CLIENT, IP di questo PC,\n"
            "porta indicata sopra, MB_MODE 0 = lettura, 1 = scrittura.\n"
            "Indirizzi Modbus: coil 1..64 → 00001.., discrete 10001..,\n"
            "input register 30001.., holding 40001.. (+1 rispetto alla\n"
            "tabella sopra, che parte da 0).\n\n"
            "La porta 502 è quella standard ma su Linux/macOS richiede\n"
            "permessi di amministratore: usa 1502 e impostala nel PLC.\n"
            "Consenti l'app nel firewall di Windows alla prima richiesta."))
        mappa.config(state="disabled")
        mappa.pack(fill="both", expand=True)

    def _plc_toggle(self):
        if self.plc and self.plc.attivo:
            self.plc.ferma()
            self.plc = None
            self.btn_plc.config(text="Avvia server")
            self.lbl_plc.config(text="● server fermo", foreground="#b00000")
            return
        if not self._solo_docente("la configurazione del PLC"):
            return
        porta = int(self.var_porta_plc.get())
        try:
            srv = mplc.ServerModbus(porta)
            srv.su_scrittura = self._plc_scrittura
            srv.avvia()
        except OSError as e:
            messagebox.showerror("PLC", f"Non riesco ad aprire la porta {porta}:\n{e}\n\n"
                                        "Prova un'altra porta (es. 1502) o chiudi altri programmi Modbus.")
            return
        self.plc = srv
        self.imp["porta_plc"] = porta
        self._salva_impostazioni()
        self.btn_plc.config(text="Ferma server")
        self.msg(f"Server Modbus attivo sulla porta {porta}. IP di questo PC: {self._ip_locale()}")

    @staticmethod
    def _ip_locale():
        import socket
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("10.255.255.255", 1))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except Exception:
            return "127.0.0.1"

    def _plc_scrittura(self, tipo, ind, valori):
        if not self.var_plc_comanda.get():
            return
        if tipo == "coil":
            prec = getattr(self, "_plc_prec", [0] * 8)
            for k, v in enumerate(valori):
                n = ind + k
                if n < 4 and v and not prec[n]:
                    azione = {0: lambda: self._riproduci(0), 1: self._stop, 2: self._home,
                              3: lambda: setattr(self, "cicli_totali", 0)}[n]
                    self.after(0, azione)
                if n < 8:
                    prec[n] = v
            self._plc_prec = prec
        elif tipo == "holding" and ind == 0 and valori and 0 < valori[0] <= 100:
            self.after(0, lambda v=valori[0]: (self.var_vel.set(v), self.lbl_vel.config(text=str(v))))

    def _plc_aggiorna(self):
        if not self.plc or not self.plc.attivo:
            return
        q = self.sim_angoli if self.simulazione else self.reale_angoli
        P = [v * 1000 for v in mcore.posa_tcp(q, self._tcp())[0]] if q else None
        self.plc.imposta_stato(pronto=self._attivo() and not self.in_riproduzione, in_esecuzione=self.in_riproduzione,
                               errore=bool(self.contatti) or self.stop_flag.is_set() and not self.in_riproduzione and False,
                               simulazione=self.simulazione)
        self.plc.imposta_registri(passo=(self.passo_corrente + 1) if self.passo_corrente is not None else 0,
                                  cicli=self.cicli_totali, angoli=q, punta_mm=P)
        self.lbl_plc.config(text=f"● server attivo sulla porta {self.plc.porta} · PLC collegati: {self.plc.client_connessi}",
                            foreground="#0a7d00")

    def _plc_fine_ciclo(self):
        if self.plc and self.plc.attivo:
            self.plc.imposta_stato(fine_ciclo=True)
            threading.Timer(1.0, lambda: self.plc and self.plc.imposta_stato(fine_ciclo=False)).start()

    # ============================================================ scheda Visione
    def _tab_visione(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="📷  Visione")
        if not (mvis and mvis.HAS_CV):
            ttk.Label(f, justify="left", wraplength=400, text=(
                "La visione richiede OpenCV, che non risulta installato.\n\n"
                "Lo installa il programma di avvio; a mano:\n  python -m pip install opencv-python\n\n"
                "In SIMULAZIONE le istruzioni 'Prendi con la visione' funzionano comunque usando "
                "gli oggetti colorati della stazione.")).pack(anchor="w")
            return
        r = ttk.Frame(f)
        r.pack(fill="x")
        ttk.Label(r, text="Webcam n.").pack(side="left")
        self.var_cam = tk.IntVar(value=int(self.imp.get("webcam", 0)))
        ttk.Spinbox(r, from_=0, to=5, width=3, textvariable=self.var_cam).pack(side="left", padx=4)
        self.btn_cam = ttk.Button(r, text="Accendi", command=self._cam_toggle)
        self.btn_cam.pack(side="left", padx=4)
        ttk.Label(r, text="Colore").pack(side="left", padx=(10, 2))
        self.cb_vis_colore = ttk.Combobox(r, values=list(mvis.COLORI_HSV) + ["campionato"], state="readonly", width=10)
        self.cb_vis_colore.set("rosso")
        self.cb_vis_colore.pack(side="left")
        self.lbl_cam = tk.Label(f, bg="#20242a", width=400, height=300, cursor="crosshair")
        self.lbl_cam.pack(pady=6)
        self.lbl_cam.bind("<Button-1>", self._cam_clic)
        self.lbl_vis = ttk.Label(f, text="Clicca sull'immagine col modo 'Campiona' per scegliere un colore.",
                                 foreground="#555", wraplength=410, justify="left")
        self.lbl_vis.pack(anchor="w")
        b = ttk.Frame(f)
        b.pack(fill="x", pady=4)
        self.var_vis_modo = tk.StringVar(value="niente")
        ttk.Radiobutton(b, text="Campiona colore", value="campiona", variable=self.var_vis_modo).pack(side="left")
        ttk.Button(b, text="Calibra (4 punti)…", command=self._cam_calibra).pack(side="left", padx=8)
        stato = "calibrata ✔" if self.vis_H else "non calibrata"
        self.lbl_vis_cal = ttk.Label(f, text=f"Calibrazione: {stato}", foreground="#555")
        self.lbl_vis_cal.pack(anchor="w")
        self._cal_pixel = None

    def _cam_toggle(self):
        if self.webcam:
            self.webcam.chiudi()
            self.webcam = None
            self.btn_cam.config(text="Accendi")
            return
        try:
            self.webcam = mvis.Webcam(int(self.var_cam.get()))
            self.webcam.apri()
        except Exception as e:
            self.webcam = None
            messagebox.showerror("Webcam", str(e))
            return
        self.imp["webcam"] = int(self.var_cam.get())
        self._salva_impostazioni()
        self.btn_cam.config(text="Spegni")
        self._cam_ciclo()

    def _intervalli_colore(self, nome):
        if nome == "campionato" and self.vis_campione:
            return mvis.intervalli_da_campione(self.vis_campione)
        return mvis.COLORI_HSV.get(nome, mvis.COLORI_HSV["rosso"])

    def _cam_ciclo(self):
        if not self.webcam:
            return
        img = self.webcam.immagine()
        if img is not None:
            import cv2
            from PIL import Image, ImageTk
            vis = img.copy()
            ril = mvis.rileva(img, self._intervalli_colore(self.cb_vis_colore.get()))
            self.vis_rilevati = ril
            testo = []
            for k, (u, v, a, ang) in enumerate(ril[:5]):
                cv2.circle(vis, (int(u), int(v)), 9, (0, 255, 255), 2)
                if self.vis_H:
                    x, y = mvis.pixel_a_tavolo(self.vis_H, u, v)
                    testo.append(f"{k + 1}: X {x:.0f}  Y {y:.0f} mm")
                    cv2.putText(vis, f"{x:.0f},{y:.0f}", (int(u) + 10, int(v)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            if self._cal_pixel is not None:
                for k, (u, v) in enumerate(self._cal_pixel):
                    cv2.drawMarker(vis, (int(u), int(v)), (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
                    cv2.putText(vis, str(k + 1), (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
            h, w = vis.shape[:2]
            self._cam_scala = 400.0 / w
            vis = cv2.resize(vis, (400, int(h * self._cam_scala)))
            self._cam_foto = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)))
            self.lbl_cam.config(image=self._cam_foto, width=400, height=vis.shape[0])
            if self._cal_pixel is None:
                self.lbl_vis.config(text=(f"Trovati {len(ril)} pezzi {self.cb_vis_colore.get()}" +
                                          (" · " + " · ".join(testo) if testo else ("" if self.vis_H else " (calibra per avere i mm)"))))
        self.after(120, self._cam_ciclo)

    def _cam_clic(self, ev):
        if not self.webcam:
            return
        u, v = ev.x / getattr(self, "_cam_scala", 1.0), ev.y / getattr(self, "_cam_scala", 1.0)
        if self._cal_pixel is not None and len(self._cal_pixel) < 4:
            self._cal_pixel.append((u, v))
            self._cal_passo()
            return
        if self.var_vis_modo.get() == "campiona":
            import cv2
            img = self.webcam.immagine()
            if img is None:
                return
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            h, s, vv = (int(x) for x in hsv[int(v), int(u)])
            self.vis_campione = (h, s, vv)
            self.cb_vis_colore.set("campionato")
            self.var_vis_modo.set("niente")
            self.msg(f"Colore campionato (H {h}, S {s}, V {vv}).")

    def _cam_calibra(self):
        if not self.webcam:
            messagebox.showinfo("Calibrazione", "Accendi prima la webcam.")
            return
        if not messagebox.askokcancel("Calibrazione della visione", (
                "Metti 4 segni sul tavolo (es. 4 cubetti o crocette) ben distanziati, visibili dalla webcam.\n\n"
                "Per ciascuno, nell'ordine:\n 1) cliccalo nell'immagine\n 2) porta la punta del braccio esattamente sopra "
                "(anche in SIMULAZIONE se conosci la posizione) e conferma.\n\nLa webcam non deve più muoversi dopo la calibrazione.")):
            return
        self._cal_pixel, self._cal_tavolo = [], []
        self._cal_passo()

    def _cal_passo(self):
        n = len(self._cal_pixel)
        if n > len(self._cal_tavolo):
            if messagebox.askokcancel("Calibrazione", f"Punto {n}: porta la punta sopra il segno cliccato e premi OK."):
                _, P, _ = self._posa_attuale_mondo()
                self._cal_tavolo.append((P[0] * 1000, P[1] * 1000))
            else:
                self._cal_pixel.pop()
        if len(self._cal_tavolo) >= 4:
            try:
                self.vis_H = mvis.omografia(self._cal_pixel, self._cal_tavolo)
                self.imp["visione_H"] = self.vis_H
                self._salva_impostazioni()
                self.lbl_vis_cal.config(text="Calibrazione: calibrata ✔")
                self.msg("Visione calibrata: ora le posizioni sono in mm nel sistema del robot.")
            except Exception as e:
                messagebox.showerror("Calibrazione", str(e))
            self._cal_pixel = None
        else:
            self.lbl_vis.config(text=f"Calibrazione: clicca il segno n. {len(self._cal_tavolo) + 1} nell'immagine.")

    def _rileva_pezzo(self, colore, nome_frame):
        """(x, y, angolo) in mm nel frame indicato, dalla webcam (se calibrata) o dalla stazione in simulazione."""
        F = self.scena.frame.get(nome_frame) or self.scena.frame["Mondo"]
        invF = msc.inversa(F)
        if self.webcam and self.vis_H and mvis:
            img = self.webcam.immagine()
            if img is not None:
                ril = mvis.rileva(img, self._intervalli_colore(colore))
                if ril:
                    u, v, _, ang = ril[0]
                    x, y = mvis.pixel_a_tavolo(self.vis_H, u, v)
                    loc = msc.trasforma_punto(invF, [x / 1000, y / 1000, F[2][3]])
                    return loc[0] * 1000, loc[1] * 1000, (ang % 90)
        if self.simulazione:
            for o in self.scena.oggetti:
                if o.colore == colore and o.prendibile and not o.attaccato:
                    loc = msc.trasforma_punto(invF, [o.posa[0][3], o.posa[1][3], o.posa[2][3]])
                    return loc[0] * 1000, loc[1] * 1000, msc.rz_di(o.posa) % 90
        return None

    # ============================================================ classe: profilo e zona di lavoro
    def _sezione_classe(self, parent):
        cl = ttk.LabelFrame(parent, text=" Classe ", padding=6)
        cl.pack(fill="x", pady=(8, 0))
        r = ttk.Frame(cl)
        r.pack(fill="x")
        self.lbl_profilo = ttk.Label(r, text="Profilo: DOCENTE", font=("Segoe UI", 10, "bold"))
        self.lbl_profilo.pack(side="left")
        self.btn_profilo = ttk.Button(r, text="Passa a studente", command=self._cambia_profilo)
        self.btn_profilo.pack(side="right")
        ttk.Button(r, text="PIN…", command=self._cambia_pin).pack(side="right", padx=4)
        z = self.imp.get("zona", list(ZONA_CONSIGLIATA))
        self.var_zona_on = tk.BooleanVar(value=bool(self.imp.get("zona_attiva", False)))
        ttk.Checkbutton(cl, text="Limita la punta a una zona di lavoro (vale per programmi e verifica)",
                        variable=self.var_zona_on, command=self._salva_zona).pack(anchor="w", pady=(6, 2))
        g = ttk.Frame(cl)
        g.pack(anchor="w")
        self.var_zona = []
        for k, nome in enumerate(("X min", "X max", "Y min", "Y max", "Z min", "Z max")):
            ttk.Label(g, text=nome).grid(row=k // 2, column=(k % 2) * 2, sticky="e", padx=(6, 2))
            v = tk.StringVar(value=f"{z[k] * 1000:.0f}")
            ttk.Spinbox(g, from_=-400, to=500, width=6, textvariable=v, command=self._salva_zona).grid(row=k // 2, column=(k % 2) * 2 + 1)
            v.trace_add("write", lambda *a: self._salva_zona())
            self.var_zona.append(v)
        ttk.Label(cl, text="mm, nel sistema del robot. Studente: velocità max 40%, modalità prova,\n"
                           "niente calibrazioni, sblocco servi, PLC e modifiche alla zona.",
                  foreground="#555", justify="left").pack(anchor="w", pady=(4, 0))

    def _salva_zona(self):
        if self.profilo == "studente":
            return
        try:
            z = [float(v.get()) / 1000 for v in self.var_zona]
        except (ValueError, AttributeError):
            return
        self.imp["zona"] = z
        self.imp["zona_attiva"] = bool(self.var_zona_on.get())
        self._salva_impostazioni()
        self._segna_vista()

    def _zona_attiva(self):
        if not getattr(self, "var_zona_on", None) or not self.var_zona_on.get():
            return None
        try:
            return tuple(float(v.get()) / 1000 for v in self.var_zona)
        except ValueError:
            return None

    def _cambia_profilo(self):
        if self.profilo == "docente":
            self.profilo = "studente"
            self.var_prova.set(True)
            self.lbl_profilo.config(text="Profilo: STUDENTE", foreground="#1f5fbf")
            self.btn_profilo.config(text="Passa a docente…")
            self.msg("Modalità studente: velocità max 40%, conferma a ogni passo, funzioni avanzate bloccate.")
        else:
            from tkinter import simpledialog
            pin = simpledialog.askstring("Docente", "PIN del docente:", show="•", parent=self)
            if pin is None:
                return
            if pin != str(self.imp.get("pin", "1234")):
                messagebox.showwarning("Docente", "PIN errato.")
                return
            self.profilo = "docente"
            self.lbl_profilo.config(text="Profilo: DOCENTE", foreground="")
            self.btn_profilo.config(text="Passa a studente")
            self.msg("Modalità docente.")

    def _cambia_pin(self):
        if not self._solo_docente("la modifica del PIN"):
            return
        from tkinter import simpledialog
        pin = simpledialog.askstring("PIN", "Nuovo PIN del docente (predefinito 1234):", show="•", parent=self)
        if pin:
            self.imp["pin"] = pin
            self._salva_impostazioni()
            self.msg("PIN aggiornato.")

    # ============================================================ scelta del robot e braccio fai-da-te
    def _sezione_robot(self, parent):
        from . import robot as mrobot
        rb = ttk.LabelFrame(parent, text=" Robot ", padding=6)
        rb.pack(fill="x", pady=(8, 0))
        r = ttk.Frame(rb)
        r.pack(fill="x")
        nomi = dict(mrobot.elenco_robot())      # robot incorporati + plugin della cartella robot/
        attuale = self.profilo_robot["tipo"]
        self.cb_robot = ttk.Combobox(r, values=list(nomi.values()), state="readonly", width=26)
        self.cb_robot.set(nomi[attuale])
        self.cb_robot.pack(side="left")

        def cambia(_=None):
            nuovo = {v: k for k, v in nomi.items()}[self.cb_robot.get()]
            if nuovo == attuale:
                return
            self.imp["robot"] = nuovo
            if nuovo != "mecharm" and not self.imp.get(self._chiave_profilo(nuovo)):
                self.imp[self._chiave_profilo(nuovo)] = mrobot.profilo_predefinito(nuovo)
            self._salva_impostazioni()
            self._riavvia("Robot cambiato: il pannello si riapre con il nuovo robot.")
        self.cb_robot.bind("<<ComboboxSelected>>", cambia)
        if not self.diy:
            ttk.Label(rb, text="Per il braccio con servo su PCA9685 (ESP32 o Arduino) o il MaxArm scegli qui.",
                      foreground="#555").pack(anchor="w", pady=(4, 0))
            return
        g = ttk.Frame(rb)
        g.pack(fill="x", pady=(6, 0))
        for c in range(3):
            g.columnconfigure(c, weight=1)
        ttk.Button(g, text="Misure e limiti…", command=self._dialogo_misure).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(g, text="Taratura servo…", command=self._dialogo_taratura).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(g, text="Firmware scheda…", command=self._salva_firmware).grid(row=0, column=2, sticky="ew", padx=1)
        testo = ("Servo bus: posizione, temperatura e tensione vengono lette dal braccio.\n"
                 "La ventosa resta sempre verticale (le leve muovono il polso)." if self.profilo_robot.get("cinematica") == "leve_maxarm" else
                 "I servo non dicono dove sono: il pannello mostra la posizione comandata.\n"
                 "Lettura posa, registrazione a mano e temperature non sono disponibili.")
        ttk.Label(rb, justify="left", foreground="#555", text=testo).pack(anchor="w", pady=(4, 0))

    def _riavvia(self, testo):
        """Chiude e riapre la finestra nello stesso processo con il nuovo robot (cinematica, modello 3D, giunti)."""
        messagebox.showinfo("RoboArm Studio", testo)
        self.stop_flag.set()
        try:
            if self.mc is not None:
                self.mc.close() if hasattr(self.mc, "close") else self.mc._serial_port.close()
        except Exception:
            pass
        self.mc = None
        for chiudi in (lambda: self.plc and self.plc.ferma(), lambda: self.webcam and self.webcam.chiudi(),
                       lambda: self.vista_foto and self.vista_foto.pl.close()):
            try:
                chiudi()
            except Exception:
                pass
        self._riapri = True
        try:                                   # annulla i cicli periodici della finestra che si chiude
            for ident in self.tk.splitlist(self.tk.call("after", "info")):
                self.after_cancel(ident)
        except Exception:
            pass
        self.quit()
        self.destroy()

    @staticmethod
    def _chiave_profilo(tipo):
        return "profilo_robot" if tipo == "pca9685" else f"profilo_{tipo}"

    def _salva_profilo_robot(self, riavvia=True):
        self.imp[self._chiave_profilo(self.profilo_robot["tipo"])] = self.profilo_robot
        self._salva_impostazioni()
        if riavvia:
            self._riavvia("Misure salvate: il pannello si riapre per ricalcolare modello e cinematica.")

    def _dialogo_misure(self):
        p = self.profilo_robot
        if p.get("cinematica") == "leve_maxarm":
            return self._dialogo_misure_maxarm()
        m = p["misure"]
        L = p["limiti"]
        campi = [("nome", "Nome del braccio", "str", p["nome"], None),
                 ("base", "Piano → asse della base ruotante (mm)", "float", m["base"], None),
                 ("spalla", "Base ruotante → asse della spalla (mm)", "float", m["spalla"], None),
                 ("braccio", "Spalla → gomito, tra gli assi (mm)", "float", m["braccio"], None),
                 ("avambraccio", "Gomito → polso, tra gli assi (mm)", "float", m["avambraccio"], None),
                 ("polso", "Polso → flangia della pinza (mm)", "float", m["polso"], None),
                 ("tcp", "Flangia → punta della pinza (mm)", "float", p["tcp"], None)]
        for j, nome in ((0, "J1 base"), (1, "J2 spalla"), (2, "J3 gomito"), (4, "J5 polso"), (5, "J6 ruota pinza")):
            campi += [(f"min{j}", f"{nome}: minimo (°)", "float", L[j][0], None), (f"max{j}", f"{nome}: massimo (°)", "float", L[j][1], None)]
        campi += [("vel", "Velocità massima servo (°/s)", "float", p["vel_max"], None)]
        d = self._dialogo("Misure del braccio", campi, (
            "Misura col calibro tra i centri degli alberi dei servo.\nAngolo 0 di tutti i giunti = braccio dritto "
            "verso l'alto, avambraccio orizzontale in avanti, polso in linea con l'avambraccio, pinza orizzontale. "
            "Angoli positivi: base verso sinistra (antiorario visto dall'alto), spalla in avanti, gomito e polso "
            "verso il basso. Se un servo gira al contrario, cambia il 'verso' nella taratura."))
        if not d:
            return
        p["nome"] = d["nome"]
        for k in m:
            m[k] = d[k]
        p["tcp"] = d["tcp"]
        p["vel_max"] = d["vel"]
        for j in (0, 1, 2, 4, 5):
            L[j] = [min(d[f"min{j}"], d[f"max{j}"]), max(d[f"min{j}"], d[f"max{j}"])]
        self._salva_profilo_robot()

    def _dialogo_taratura(self):
        p = self.profilo_robot
        win = tk.Toplevel(self)
        win.title("Taratura dei servo (PCA9685)")
        win.transient(self)
        f = ttk.Frame(win, padding=10)
        f.pack(fill="both", expand=True)
        ttk.Label(f, justify="left", foreground="#555", wraplength=760, text=(
            "Per ogni giunto: il canale del PCA9685, gli impulsi del servo a 0° e al massimo (gli MG996R di solito "
            "500-2500 µs per 180°), l'angolo del servo che corrisponde allo 0 del modello e il verso (+1 o -1).\n"
            "Col braccio collegato, il cursore 'Prova' muove SOLO quel servo: trova lo 0 del modello e scrivilo in 'zero'. "
            "Tieni una mano sull'interruttore dell'alimentatore la prima volta."
            + ("\nMaxArm: canali 1-3 = servo bus (0-1000 passi = 240°), canale 4 = servo della ventosa (µs). "
               "Il gomito usa l'angolo assoluto dell'avambraccio (J2+J3)." if p.get("cinematica") == "leve_maxarm" else ""))
                  ).grid(row=0, column=0, columnspan=9, sticky="w")
        bus = p.get("cinematica") == "leve_maxarm"
        intest = ["Giunto", "Canale" if not bus else "ID / canale", "min (µs/passi)", "max (µs/passi)", "Gradi servo",
                  "Zero (°servo)", "Verso", "Prova (°servo)", ""]
        for c, t in enumerate(intest):
            ttk.Label(f, text=t, font=("Segoe UI", 9, "bold")).grid(row=1, column=c, padx=3, pady=(8, 2))
        righe = []
        for j, nome in enumerate(mcore.NOMI_GIUNTI):
            s = p["servo"][j]
            if j in mcore.GIUNTI_BLOCCATI or (j == 4 and mcore.ACCOPPIAMENTO_J5 is not None):
                continue
            r = j + 2
            ttk.Label(f, text=nome).grid(row=r, column=0, sticky="w")
            vv = {}
            for c, (k, w) in enumerate((("canale", 4), ("us_min", 6), ("us_max", 6), ("gradi", 5), ("zero", 6), ("verso", 4)), start=1):
                v = tk.StringVar(value=str(s[k]))
                ttk.Entry(f, textvariable=v, width=w).grid(row=r, column=c, padx=2)
                vv[k] = v
            prova = tk.DoubleVar(value=float(s["zero"]))
            lbl = ttk.Label(f, text=f"{s['zero']:.0f}°", width=5)

            def muovi(_=None, vv=vv, prova=prova, lbl=lbl):
                lbl.config(text=f"{prova.get():.0f}°")
                if self.mc is None or not hasattr(self.mc, "gradi_a_us") or self.simulazione:
                    return
                try:
                    ch, a, b, g = int(vv["canale"].get()), int(vv["us_min"].get()), int(vv["us_max"].get()), float(vv["gradi"].get())
                    us = int(a + (b - a) * prova.get() / g)
                    self.mc._invia(f"M 250 {ch}:{us}")
                except Exception as e:
                    self.msg(f"Prova servo: {e}")
            ttk.Scale(f, from_=0, to=float(s["gradi"]), variable=prova, length=170, command=muovi).grid(row=r, column=7)
            lbl.grid(row=r, column=8)
            ttk.Button(f, text="→ zero", width=7, command=lambda vv=vv, prova=prova: vv["zero"].set(f"{prova.get():.0f}")).grid(row=r, column=9, padx=2)
            righe.append((j, vv))
        pz = p["pinza"]
        rp = 10
        if p.get("cinematica") != "leve_maxarm":
            ttk.Label(f, text="Pinza").grid(row=rp, column=0, sticky="w", pady=(10, 0))
        vp = {}
        for c, (k, et) in enumerate((("canale", "canale"), ("us_aperta", "µs aperta"), ("us_chiusa", "µs chiusa")) if p.get("cinematica") != "leve_maxarm" else (), start=1):
            v = tk.StringVar(value=str(pz[k]))
            ttk.Entry(f, textvariable=v, width=6).grid(row=rp, column=c * 2 - 1 if c > 1 else 1, padx=2, pady=(10, 0))
            if c > 1:
                ttk.Label(f, text=et).grid(row=rp, column=c * 2 - 2, sticky="e", pady=(10, 0))
            vp[k] = v

        def prova_pinza(chiave):
            if self.mc is not None and hasattr(self.mc, "_invia") and not self.simulazione:
                self.mc._invia(f"M 400 {int(vp['canale'].get())}:{int(vp[chiave].get())}")
        if p.get("cinematica") != "leve_maxarm":
            ttk.Button(f, text="Prova aperta", command=lambda: prova_pinza("us_aperta")).grid(row=rp, column=6, pady=(10, 0))
            ttk.Button(f, text="Prova chiusa", command=lambda: prova_pinza("us_chiusa")).grid(row=rp, column=7, pady=(10, 0))
        ttk.Label(f, text=("Pompa sul pin 21, valvola di sfiato sul pin 18 (impostati da soli nella scheda Utensili)." if p.get("cinematica") == "leve_maxarm"
                           else "Pompa/relè: usa le uscite digitali della scheda (istruzione 'uscita', pin della scheda)."),
                  foreground="#555").grid(row=rp + 1, column=0, columnspan=9, sticky="w", pady=(6, 0))

        def salva():
            try:
                for j, vv in righe:
                    s = p["servo"][j]
                    for k in ("canale", "us_min", "us_max", "gradi"):
                        s[k] = int(float(vv[k].get()))
                    s["zero"] = float(vv["zero"].get())
                    s["verso"] = -1 if float(vv["verso"].get()) < 0 else 1
                for k in vp:
                    pz[k] = int(float(vp[k].get()))
            except ValueError:
                messagebox.showwarning("Taratura", "Controlla i numeri.", parent=win)
                return
            if self.mc is not None and hasattr(self.mc, "p"):
                self.mc.p = mrobot_copia(p)
            self._salva_profilo_robot(riavvia=False)
            self.msg("Taratura salvata (vale subito, senza riavviare).")
            win.destroy()
        ttk.Button(f, text="Salva taratura", command=salva).grid(row=rp + 2, column=0, columnspan=10, pady=(10, 0))

    def _salva_firmware(self):
        import shutil
        nome_fw = self.profilo_robot.get("firmware", "mecharm_pca9685")
        src = os.path.join(CARTELLA_APP, "firmware", nome_fw, nome_fw + ".ino")
        if not os.path.exists(src):
            messagebox.showerror("Firmware", "Non trovo firmware/mecharm_pca9685/mecharm_pca9685.ino accanto al programma.")
            return
        cart = filedialog.askdirectory(title="Dove salvo la cartella del firmware da aprire con l'IDE Arduino?")
        if not cart:
            return
        dest = os.path.join(cart, nome_fw)
        os.makedirs(dest, exist_ok=True)
        shutil.copy(src, dest)
        if nome_fw == "roboarm_braccio":
            messagebox.showinfo("Firmware", f"Salvato in:\n{dest}\n\nAprilo con l'IDE Arduino, scheda Uno (o Mega/R4) con lo "
                                            "shield Braccio montato, carica. Alimenta lo shield con il suo alimentatore 5 V. "
                                            "Al primo movimento i servo si accendono piano (circa 6 secondi).")
            return
        if nome_fw == "mecharm_maxarm":
            messagebox.showinfo("Firmware", f"Salvato in:\n{dest}\n\nAprilo con l'IDE Arduino (pacchetto 'esp32'), scheda "
                                            "'ESP32 Dev Module', porta del MaxArm, carica. Sostituisce il programma Hiwonder, "
                                            "che puoi rimettere con i loro file. Accendi l'alimentatore 12 V prima di collegarti.")
            return
        messagebox.showinfo("Firmware", f"Salvato in:\n{dest}\n\nAprilo con l'IDE Arduino, scegli la tua scheda e la porta, "
                                        "carica. Per l'ESP32 in Wi-Fi scrivi nome e password della rete in cima al file.\n"
                                        "Collegamenti: SDA/SCL della scheda → SDA/SCL del PCA9685, VCC del PCA9685 alla "
                                        "tensione logica della scheda (5 V o 3,3 V), servo alimentati dal morsetto V+ con "
                                        "un alimentatore 5-6 V di almeno 5 A, masse in comune.")


def mrobot_copia(p):
    import copy
    return copy.deepcopy(p)


def _misure_maxarm(self):
    p = self.profilo_robot
    m, L, sm = p["misure"], p["limiti"], p["somma_23"]
    campi = [("base", "L0 · piano → asse della spalla (mm)", "float", m["base"], None),
             ("offset_spalla", "L1 · asse base → asse spalla (mm)", "float", m["offset_spalla"], None),
             ("braccio", "L2 · spalla → gomito (mm)", "float", m["braccio"], None),
             ("avambraccio", "L3 · gomito → polso (mm)", "float", m["avambraccio"], None),
             ("offset_polso", "L4 · polso → asse ventosa (mm)", "float", m["offset_polso"], None),
             ("tcp", "Asse del polso → punta ventosa, in verticale (mm)", "float", p["tcp"], None)]
    for j, nome in ((0, "J1 base"), (1, "J2 spalla"), (2, "J3 gomito"), (5, "J6 ventosa")):
        campi += [(f"min{j}", f"{nome}: minimo (°)", "float", L[j][0], None), (f"max{j}", f"{nome}: massimo (°)", "float", L[j][1], None)]
    campi += [("smin", "Avambraccio J2+J3: minimo (°)", "float", sm[0], None),
              ("smax", "Avambraccio J2+J3: massimo (°)", "float", sm[1], None),
              ("vel", "Velocità massima (°/s)", "float", p["vel_max"], None)]
    d = self._dialogo("Misure del MaxArm", campi, (
        "Le misure L0-L4 vengono dal firmware Hiwonder: cambiale solo se sai cosa fai. Da misurare tu è la "
        "punta della ventosa sotto l'asse del polso. I limiti sono PROVVISORI: verificali muovendo piano il braccio "
        "(Sblocca servi + Leggi posa). Angolo 0 = braccio verticale, avambraccio orizzontale; J2 + in avanti, J3 + in basso."))
    if not d:
        return
    for k in m:
        m[k] = d[k]
    p["tcp"], p["vel_max"] = d["tcp"], d["vel"]
    for j in (0, 1, 2, 5):
        L[j] = [min(d[f"min{j}"], d[f"max{j}"]), max(d[f"min{j}"], d[f"max{j}"])]
    p["somma_23"] = [min(d["smin"], d["smax"]), max(d["smin"], d["smax"])]
    self._salva_profilo_robot()


FunzioniPro._dialogo_misure_maxarm = _misure_maxarm
