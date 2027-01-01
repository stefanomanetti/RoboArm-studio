"""
Programmi del mechArm: istruzioni, esecuzione, verifica offline, stima dei tempi, codice Python.

Istruzioni (campo "tipo"):
  posa      MoveJ: angoli dei giunti
  movel     MoveL: punta in linea retta verso un target (posizione mm + orientamento rx,ry,rz in un frame)
  movec     MoveC: arco passando per un punto di via
  coord     movimento con le coordinate del firmware (compatibilita')
  percorso  percorso registrato a mano (angoli nel tempo)
  disegno   tratti 2D su un frame (penna)
  visione   cerca un pezzo del colore indicato con la webcam e lo prende
  azione    solo utensile / attesa
  attendi   attende un ingresso    · uscita        imposta un'uscita
  plc_attendi / plc_imposta        bit scambiati con il PLC (Modbus)
  etichetta · salta · contatore    logica di controllo

Ogni istruzione di movimento puo' avere: vel (0 = generale), pinza (azione all'arrivo), pinza_val, pausa.
"""
import copy
import math

from . import cinematica as mc

UTENSILI = ["-", "apri", "chiudi", "pinza a valore", "aspira", "rilascia"]
TIPI_MOVIMENTO = ("posa", "movel", "movec", "coord", "percorso", "disegno", "visione")
GIU = (180.0, 0.0, 0.0)    # orientamento "utensile verso il basso" (rx, ry, rz) in un frame orizzontale


# ============================================================ normalizzazione e descrizione
def normalizza_elemento(p):
    e = dict(p)
    e.setdefault("tipo", "posa")
    t = e["tipo"]
    e.setdefault("nome", t)
    e.setdefault("pinza", "-")
    e.setdefault("pausa", 0.5 if t in ("posa", "coord", "percorso", "movel", "movec") else 0.0)
    e.setdefault("vel", 0)
    e.setdefault("pinza_val", 50)
    if t == "posa":
        e["angoli"] = [float(a) for a in e["angoli"]][:6]
    elif t == "coord":
        e["coords"] = [float(a) for a in e["coords"]][:6]
    elif t == "percorso":
        e["punti"] = [[float(a) for a in q][:6] for q in e["punti"]]
        e.setdefault("dt", 0.1)
    elif t in ("movel", "movec"):
        e.setdefault("frame", "Mondo")
        e["P"] = [float(v) for v in e["P"]][:3]
        e["R"] = [float(v) for v in e.get("R", GIU)][:3]
        e.setdefault("angoli_rif", None)
        if t == "movec":
            e["via"] = [float(v) for v in e["via"]][:3]
    elif t == "disegno":
        e.setdefault("frame", "Mondo")
        e.setdefault("z_penna", 0.0)      # mm sopra il frame
        e.setdefault("alzata", 15.0)      # mm di sollevamento tra un tratto e l'altro
        e.setdefault("R", list(GIU))
        e["tratti"] = [[(float(x), float(y)) for x, y in t_] for t_ in e.get("tratti", [])]
    elif t == "visione":
        e.setdefault("frame", "Tavolo")
        e.setdefault("colore", "rosso")
        e.setdefault("z_presa", 12.0)
        e.setdefault("alzata", 40.0)
        e.setdefault("utensile", "pinza")
        e.setdefault("allinea", True)
    elif t == "attendi":
        e.setdefault("pin", 35)
        e.setdefault("valore", 1)
        e.setdefault("timeout", 0.0)
    elif t == "uscita":
        e.setdefault("pin", 26)
        e.setdefault("valore", 1)
    elif t in ("plc_attendi", "plc_imposta"):
        e.setdefault("bit", 8)
        e.setdefault("valore", 1)
        e.setdefault("timeout", 0.0)
    elif t == "etichetta":
        e.setdefault("etichetta", e["nome"])
    elif t == "salta":
        e.setdefault("destinazione", "inizio")
        e.setdefault("condizione", "sempre")   # sempre | ingresso | plc | contatore_minore
        e.setdefault("pin", 35)
        e.setdefault("bit", 8)
        e.setdefault("valore", 1)
        e.setdefault("contatore", "pezzi")
        e.setdefault("limite", 3)
    elif t == "contatore":
        e.setdefault("contatore", "pezzi")
        e.setdefault("operazione", "incrementa")   # incrementa | azzera
    return e


def testo_utensile(e):
    az = e.get("pinza", "-")
    return f"pinza {e.get('pinza_val', 50)}" if az == "pinza a valore" else az


def descrivi(e):
    t = e["tipo"]
    if t == "posa":
        return "MoveJ  " + " ".join(f"{a:.0f}" for a in e["angoli"])
    if t == "movel":
        p = e["P"]
        return f"MoveL  {e['frame']}: {p[0]:.0f} {p[1]:.0f} {p[2]:.0f} mm"
    if t == "movec":
        p, v = e["P"], e["via"]
        return f"MoveC  via {v[0]:.0f} {v[1]:.0f} {v[2]:.0f} → {p[0]:.0f} {p[1]:.0f} {p[2]:.0f}"
    if t == "coord":
        c = e["coords"]
        return f"Coord firmware {c[0]:.0f} {c[1]:.0f} {c[2]:.0f}"
    if t == "percorso":
        return f"percorso {len(e['punti'])} punti ({len(e['punti']) * e['dt']:.1f} s)"
    if t == "disegno":
        n = sum(len(x) for x in e["tratti"])
        return f"disegno su {e['frame']}: {len(e['tratti'])} tratti, {n} punti"
    if t == "visione":
        return f"visione: prendi pezzo {e['colore']} ({e['utensile']})"
    if t == "attendi":
        to = f", max {e['timeout']:.0f} s" if e["timeout"] else ""
        return f"attendi ingresso {e['pin']} = {e['valore']}{to}"
    if t == "uscita":
        return f"uscita {e['pin']} = {e['valore']}"
    if t == "plc_attendi":
        return f"attendi PLC bit {e['bit']} = {e['valore']}"
    if t == "plc_imposta":
        return f"PLC bit {e['bit']} = {e['valore']}"
    if t == "etichetta":
        return f"◆ etichetta «{e['etichetta']}»"
    if t == "salta":
        c = e["condizione"]
        cond = {"sempre": "sempre", "ingresso": f"se ingresso {e['pin']} = {e['valore']}",
                "plc": f"se PLC bit {e['bit']} = {e['valore']}",
                "contatore_minore": f"se {e['contatore']} < {e['limite']}"}.get(c, c)
        return f"↪ salta a «{e['destinazione']}» {cond}"
    if t == "contatore":
        return f"# {e['contatore']} {'+1' if e['operazione'] == 'incrementa' else '= 0'}"
    if t == "azione":
        return "solo utensile (fermo)" if e.get("pinza", "-") != "-" else "attesa"
    return t


# ============================================================ geometria dei target
def target_mondo(e, frame, campo="P"):
    """Posizione (m) e orientamento nel mondo di un target movel/movec (P/via in mm nel frame)."""
    F = frame.get(e.get("frame", "Mondo")) or frame.get("Mondo")
    p = [v / 1000.0 for v in e[campo]]
    Pw = [sum(F[i][k] * p[k] for k in range(3)) + F[i][3] for i in range(3)]
    Rf = [r[:3] for r in F[:3]]
    Rw = mc._mm3(Rf, mc.rot_da_rpy(*e["R"]))
    return Pw, Rw


def locale_da_mondo(Pw, Rw, F):
    """Inverso: posizione (mm) e rx,ry,rz di una posa del mondo espressa nel frame F."""
    Rf = [r[:3] for r in F[:3]]
    Rt = mc._tr3(Rf)
    d = [Pw[i] - F[i][3] for i in range(3)]
    p = [1000 * sum(Rt[i][k] * d[k] for k in range(3)) for i in range(3)]
    return p, mc.rpy_da_rot(mc._mm3(Rt, Rw))


def punti_disegno(e, frame):
    """Tratti del disegno come liste di (P_mondo, R_mondo), con penna su e giu'."""
    F = frame.get(e["frame"]) or frame.get("Mondo")
    Rf = [r[:3] for r in F[:3]]
    Rw = mc._mm3(Rf, mc.rot_da_rpy(*e["R"]))

    def mondo(x, y, z):
        p = [x / 1000.0, y / 1000.0, z / 1000.0]
        return [sum(F[i][k] * p[k] for k in range(3)) + F[i][3] for i in range(3)]
    out = []
    for tr in e["tratti"]:
        punti = []
        x0, y0 = tr[0]
        punti.append(mondo(x0, y0, e["z_penna"] + e["alzata"]))     # sopra il primo punto
        dense = [tr[0]]
        for (xa, ya), (xb, yb) in zip(tr[:-1], tr[1:]):
            n = max(1, int(math.ceil(math.hypot(xb - xa, yb - ya) / 2.0)))
            dense += [(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n) for k in range(1, n + 1)]
        punti += [mondo(x, y, e["z_penna"]) for x, y in dense]
        xe, ye = tr[-1]
        punti.append(mondo(xe, ye, e["z_penna"] + e["alzata"]))     # penna su
        out.append((punti, Rw))
    return out


def genera_pallet(presa, primo_posto, righe, colonne, passo_x, passo_y, altezza, utensile):
    """Pose in coordinate del firmware (compatibilita' con le versioni precedenti)."""
    prendi, posa_az = ("chiudi", "apri") if utensile == "pinza" else ("aspira", "rilascia")
    sopra = lambda c: [c[0], c[1], c[2] + altezza] + list(c[3:])
    out, n = [], 0
    for r in range(righe):
        for k in range(colonne):
            n += 1
            dest = [primo_posto[0] + k * passo_x, primo_posto[1] + r * passo_y] + list(primo_posto[2:])
            for nome, c, az in [(f"P{n} sopra presa", sopra(presa), "-"), (f"P{n} presa", list(presa), prendi),
                                (f"P{n} su", sopra(presa), "-"), (f"P{n} sopra posto", sopra(dest), "-"),
                                (f"P{n} posa", dest, posa_az), (f"P{n} via", sopra(dest), "-")]:
                out.append(normalizza_elemento({"tipo": "coord", "nome": nome, "coords": c, "pinza": az, "pausa": 0.3}))
    return out


def genera_pallet_movel(presa, primo_posto, righe, colonne, passo_x, passo_y, altezza, utensile):
    """Pallettizzazione con MoveL: presa e primo_posto sono istruzioni movel (stesso frame consigliato).

    Il passo X/Y e' nel frame del primo posto, cosi' la griglia segue il tavolo/pallet."""
    prendi, posa_az = ("chiudi", "apri") if utensile == "pinza" else ("aspira", "rilascia")
    out, n = [], 0

    def mov(nome, base, dx=0.0, dy=0.0, dz=0.0, az="-"):
        p = [base["P"][0] + dx, base["P"][1] + dy, base["P"][2] + dz]
        return normalizza_elemento({"tipo": "movel", "nome": nome, "frame": base["frame"], "P": p, "R": list(base["R"]),
                                    "pinza": az, "pausa": 0.2, "angoli_rif": base.get("angoli_rif")})
    for r in range(righe):
        for k in range(colonne):
            n += 1
            dx, dy = k * passo_x, r * passo_y
            out += [mov(f"P{n} sopra presa", presa, dz=altezza), mov(f"P{n} presa", presa, az=prendi),
                    mov(f"P{n} su", presa, dz=altezza), mov(f"P{n} sopra posto", primo_posto, dx, dy, altezza),
                    mov(f"P{n} posa", primo_posto, dx, dy, az=posa_az), mov(f"P{n} via", primo_posto, dx, dy, altezza)]
    return out


# ============================================================ esecutore
class Interrotto(Exception):
    pass


class ErroreProgramma(Exception):
    def __init__(self, indice, messaggio):
        super().__init__(messaggio)
        self.indice, self.messaggio = indice, messaggio


class Esecutore:
    """Esegue un programma su un "robot" che offre questi metodi:

    angoli() · muovi_giunti(q, vel) · esegui_percorso(lista_q, dt) · muovi_coords(c, vel, lineare)
    utensile(azione, valore) · uscita(pin, v) · ingresso(pin) · plc_get(bit) · plc_set(bit, v)
    attendi(s) · fermato() · msg(testo) · passo(indice, elemento) · rileva_pezzo(colore, frame)
    e gli attributi: tcp_mm, frame (dict), velocita (default %), lineare (bool)
    """

    MAX_ISTRUZIONI = 100000

    def __init__(self, programma, robot):
        self.prog = programma
        self.r = robot
        self.contatori = {}
        self.etichette = {}
        for i, e in enumerate(programma):
            if e["tipo"] == "etichetta":
                self.etichette[e["etichetta"]] = i

    def _vel(self, e):
        return int(e.get("vel") or self.r.velocita)

    def _controlla(self):
        if self.r.fermato():
            raise Interrotto()

    def esegui(self, da=0, solo_uno=False):
        """Esegue dal passo 'da'. Restituisce l'indice successivo."""
        pc, conta = da, 0
        while 0 <= pc < len(self.prog):
            self._controlla()
            conta += 1
            if conta > self.MAX_ISTRUZIONI:
                raise ErroreProgramma(pc, "troppe istruzioni: forse un salto infinito")
            e = self.prog[pc]
            self.r.passo(pc, e)
            nuovo = self._esegui_elemento(pc, e)
            pc = nuovo if nuovo is not None else pc + 1
            if solo_uno:
                break
        return pc

    def _esegui_elemento(self, i, e):
        t = e["tipo"]
        r = self.r
        if t == "posa":
            r.muovi_giunti(e["angoli"], self._vel(e))
        elif t == "coord":
            r.muovi_coords(e["coords"], self._vel(e), r.lineare)
        elif t == "percorso":
            if e["punti"]:
                r.muovi_giunti(e["punti"][0], self._vel(e))
                r.esegui_percorso(e["punti"], e["dt"])
        elif t in ("movel", "movec"):
            Pw, Rw = target_mondo(e, r.frame)
            q0 = r.angoli()
            if t == "movel":
                perc, err = mc.pianifica_lineare(q0, Pw, Rw, r.tcp_mm)
            else:
                Pv, _ = target_mondo(e, r.frame, "via")
                perc, err = mc.pianifica_circolare(q0, Pv, Pw, Rw, r.tcp_mm)
            if err:
                # la retta/arco non e' fattibile (es. partenza da una singolarita'): se il target e'
                # raggiungibile ci si arriva con un MoveJ e lo si segnala, altrimenti errore
                q, ok = self._ik_robusto(q0, Pw, Rw)
                if not ok:
                    raise ErroreProgramma(i, f"{e['nome']}: target non raggiungibile ({err})")
                self._avviso(i, f"{e['nome']}: {'MoveL' if t == 'movel' else 'MoveC'} non possibile ({err}), "
                                f"eseguito come MoveJ")
                r.muovi_giunti(q, self._vel(e))
            else:
                _, dt = mc.tempo_percorso(perc, q0, self._vel(e))
                r.esegui_percorso(perc, dt)
        elif t == "disegno":
            self._disegno(i, e)
        elif t == "visione":
            self._visione(i, e)
        elif t == "attendi":
            limite = e["timeout"] or None
            attesa = 0.0
            while r.ingresso(e["pin"]) != e["valore"]:
                self._controlla()
                r.attendi(0.05)
                attesa += 0.05
                if limite and attesa >= limite:
                    r.msg(f"Tempo scaduto in attesa dell'ingresso {e['pin']}")
                    break
        elif t == "uscita":
            r.uscita(e["pin"], e["valore"])
        elif t == "plc_attendi":
            limite = e["timeout"] or None
            attesa = 0.0
            while r.plc_get(e["bit"]) != e["valore"]:
                self._controlla()
                r.attendi(0.05)
                attesa += 0.05
                if limite and attesa >= limite:
                    r.msg(f"Tempo scaduto in attesa del bit PLC {e['bit']}")
                    break
        elif t == "plc_imposta":
            r.plc_set(e["bit"], e["valore"])
        elif t == "contatore":
            if e["operazione"] == "azzera":
                self.contatori[e["contatore"]] = 0
            else:
                self.contatori[e["contatore"]] = self.contatori.get(e["contatore"], 0) + 1
            r.msg(f"{e['contatore']} = {self.contatori[e['contatore']]}")
        elif t == "salta":
            c = e["condizione"]
            if c == "sempre":
                ok = True
            elif c == "ingresso":
                ok = r.ingresso(e["pin"]) == e["valore"]
            elif c == "plc":
                ok = r.plc_get(e["bit"]) == e["valore"]
            else:
                ok = self.contatori.get(e["contatore"], 0) < e["limite"]
            if ok:
                dest = e["destinazione"]
                if dest == "inizio":
                    return 0
                if dest == "fine":
                    return len(self.prog)
                if dest not in self.etichette:
                    raise ErroreProgramma(i, f"etichetta «{dest}» inesistente")
                return self.etichette[dest]
        # azione utensile e pausa (per tutte le istruzioni che le prevedono)
        az = e.get("pinza", "-")
        if az != "-" and t not in ("salta", "etichetta", "contatore"):
            r.utensile(az, e.get("pinza_val"))
        if e.get("pausa", 0):
            r.attendi(float(e["pausa"]))
        return None

    def _avviso(self, i, testo):
        if hasattr(self.r, "avviso"):
            self.r.avviso(i, testo)
        else:
            self.r.msg(testo)

    def _ik_robusto(self, q0, P, R):
        """Cinematica inversa con piu' punti di partenza (utile vicino alle singolarita')."""
        q, ok = mc.ik_posa(q0, P, R, self.r.tcp_mm, iterazioni=300)
        if ok:
            return q, True
        semi = [list(q0)]
        semi += [[a + d for a, d in zip(q0, delta)] for delta in
                 ([0, 0, 0, 0, 30, 0], [0, 0, 0, 0, -30, 0], [0, 10, -20, 0, 40, 0], [0, 20, -40, 0, 60, 0],
                  [0, -10, -30, 0, 70, 0])]
        for s0 in semi:
            s0 = [max(lo, min(hi, a)) for a, (lo, hi) in zip(s0, mc.LIMITI)]
            q, ok = mc.ik_posa(s0, P, R, self.r.tcp_mm, iterazioni=300)
            if ok:
                return q, True
        return q, False

    def _cartesiano(self, i, punti, Rw, vel, nome):
        q0 = self.r.angoli()
        perc, err = mc._passi_cartesiani(q0, punti, [Rw] * len(punti), self.r.tcp_mm)
        if err:
            raise ErroreProgramma(i, f"{nome}: {err}")
        _, dt = mc.tempo_percorso(perc, q0, vel)
        self.r.esegui_percorso(perc, dt)

    def _vai_a(self, i, P, R, vel, nome):
        """Raggiunge una posa: prima prova in linea retta, altrimenti MoveJ verso la soluzione IK."""
        q0 = self.r.angoli()
        perc, err = mc.pianifica_lineare(q0, P, R, self.r.tcp_mm)
        if not err:
            _, dt = mc.tempo_percorso(perc, q0, vel)
            self.r.esegui_percorso(perc, dt)
            return
        q, ok = self._ik_robusto(q0, P, R)
        if not ok:
            raise ErroreProgramma(i, f"{nome}: posa non raggiungibile")
        self.r.muovi_giunti(q, vel)

    def _disegno(self, i, e):
        vel = self._vel(e)
        for k, (punti, Rw) in enumerate(punti_disegno(e, self.r.frame)):
            self._controlla()
            self._vai_a(i, punti[0], Rw, vel, f"{e['nome']} (inizio tratto {k + 1})")
            self._cartesiano(i, punti[1:], Rw, vel, f"{e['nome']} (tratto {k + 1})")

    def _visione(self, i, e):
        r = self.r
        trovato = r.rileva_pezzo(e["colore"], e["frame"])
        if not trovato:
            r.msg(f"Nessun pezzo {e['colore']} trovato")
            return
        x, y, ang = trovato
        F = r.frame.get(e["frame"]) or r.frame["Mondo"]
        rz = ang if e.get("allinea") else 0.0
        Rloc = mc.rot_da_rpy(180.0, 0.0, rz)
        Rw = mc._mm3([row[:3] for row in F[:3]], Rloc)

        def mondo(z):
            p = [x / 1000.0, y / 1000.0, z / 1000.0]
            return [sum(F[a][b] * p[b] for b in range(3)) + F[a][3] for a in range(3)]
        vel = self._vel(e)
        prendi = "chiudi" if e["utensile"] == "pinza" else "aspira"
        if e["utensile"] == "pinza":
            r.utensile("apri", None)
        self._vai_a(i, mondo(e["z_presa"] + e["alzata"]), Rw, vel, "visione: avvicinamento")
        self._cartesiano(i, [mondo(e["z_presa"])], Rw, max(10, vel // 2), "visione: discesa")
        r.utensile(prendi, None)
        self._cartesiano(i, [mondo(e["z_presa"] + e["alzata"])], Rw, vel, "visione: risalita")


# ============================================================ verifica offline
def oggetti_in_presa(scena, T_utensile, raggio=0.02):
    """Nomi degli oggetti che l'utensile sta tenendo o sta per prendere (da escludere dalle collisioni dell'utensile)."""
    nomi = [scena.tenuto.nome] if scena.tenuto else []
    p = [T_utensile[0][3], T_utensile[1][3], T_utensile[2][3]]
    for o in scena.oggetti:
        if not o.prendibile or o.fisso:
            continue
        c, R, semi = o.obb()
        d = [p[i] - c[i] for i in range(3)]
        loc = [sum(R[k][i] * d[k] for k in range(3)) for i in range(3)]
        if math.sqrt(sum(max(0.0, abs(loc[i]) - semi[i]) ** 2 for i in range(3))) < raggio:
            nomi.append(o.nome)
    return tuple(nomi)


class RobotVirtuale:
    """Robot istantaneo per la verifica: accumula tempo, collisioni e problemi senza muovere nulla."""

    def __init__(self, q0, tcp_mm, frame, velocita, scena=None, lineare=True, controlla_collisioni=True,
                 zona=None):
        self.q = list(q0)
        self.tcp_mm, self.frame, self.velocita, self.lineare = tcp_mm, frame, velocita, lineare
        self.scena = copy.deepcopy(scena) if scena else None
        self.tempo = 0.0
        self.graduale = False
        self.problemi = []          # (indice, testo)
        self.collisioni = []        # (indice, pezzo, contro)
        self.passi_q = []           # (indice, q) per il disegno del percorso
        self.indice = 0
        self.coll = controlla_collisioni
        self.zona = zona            # (xmin, xmax, ymin, ymax, zmin, zmax) in m: zona consentita alla punta
        self.contatore_passi = 0

    # interfaccia
    def angoli(self):
        return list(self.q)

    def _arriva(self, q):
        self.q = list(q)
        self.passi_q.append((self.indice, list(q)))
        if self.scena:
            T = mc.frame_tcp(self.q, self.tcp_mm)
            self.scena.aggiorna_tenuto(T)
        self.contatore_passi += 1
        if self.coll and self.contatore_passi % 2 == 0:
            ost = self.scena.ostacoli() if self.scena else []
            ignora = oggetti_in_presa(self.scena, mc.frame_tcp(self.q, self.tcp_mm)) if self.scena else ()
            for pezzo, contro in mc.collisioni(self.q, self.tcp_mm, ost, ignora=ignora):
                voce = (self.indice, pezzo, contro)
                if voce not in self.collisioni:
                    self.collisioni.append(voce)
        if self.zona:
            P, _ = mc.posa_tcp(self.q, self.tcp_mm)
            x0, x1, y0, y1, z0, z1 = self.zona
            if not (x0 <= P[0] <= x1 and y0 <= P[1] <= y1 and z0 <= P[2] <= z1):
                voce = (self.indice, "punta fuori dalla zona di lavoro consentita")
                if voce not in self.problemi:
                    self.problemi.append(voce)
        for av in mc.avvisi_posa(self.q, self.tcp_mm, margine=2.0):
            if "fine corsa" in av:
                voce = (self.indice, av)
                if voce not in self.problemi:
                    self.problemi.append(voce)

    def muovi_giunti(self, q, vel):
        self.tempo += mc.tempo_movej(self.q, q, vel) * (mc.PICCO_QUINTICA if self.graduale else 1.0)
        n = max(1, int(max(abs(a - b) for a, b in zip(q, self.q)) / 4))
        q0 = list(self.q)
        for k in range(1, n + 1):
            self._arriva([a + (b - a) * k / n for a, b in zip(q0, q)])

    def esegui_percorso(self, perc, dt):
        self.tempo += dt * len(perc) * (mc.PICCO_QUINTICA if self.graduale and len(perc) > 2 else 1.0)
        for q in perc:
            self._arriva(q)

    def muovi_coords(self, c, vel, lineare):
        self.problemi.append((self.indice, "coordinate del firmware: non verificabili offline"))
        self.tempo += 1.5

    def utensile(self, az, val):
        self.tempo += 1.0 if az in ("apri", "chiudi", "pinza a valore") else 0.8
        if self.scena:
            T = mc.frame_tcp(self.q, self.tcp_mm)
            if az in ("chiudi", "aspira"):
                if not self.scena.prendi(T):
                    self.problemi.append((self.indice, f"{az}: nessun oggetto sotto la punta"))
            elif az in ("apri", "rilascia"):
                self.scena.rilascia()

    def uscita(self, pin, v):
        if self.scena:
            self.scena.io_uscite[pin] = v

    def ingresso(self, pin):
        return self.scena.io_ingressi.get(pin, 0) if self.scena else 0

    def plc_get(self, bit):
        return 1      # in verifica si assume che le condizioni del PLC siano soddisfatte

    def plc_set(self, bit, v):
        pass

    def attendi(self, s):
        self.tempo += s

    def fermato(self):
        return False

    def msg(self, t):
        pass

    def passo(self, i, e):
        self.indice = i

    def avviso(self, i, testo):
        voce = (i, testo)
        if voce not in self.problemi:
            self.problemi.append(voce)

    def rileva_pezzo(self, colore, frame):
        """In verifica: usa un oggetto della scena con quel colore, se c'e'."""
        if not self.scena:
            return None
        F = self.frame.get(frame) or self.frame["Mondo"]
        for o in self.scena.oggetti:
            if o.colore == colore and o.prendibile and not o.attaccato:
                from .scena import inversa, trasforma_punto
                loc = trasforma_punto(inversa(F), [o.posa[0][3], o.posa[1][3], o.posa[2][3]])
                return loc[0] * 1000, loc[1] * 1000, 0.0
        return None


class VerificaIngressi(RobotVirtuale):
    """Per la verifica gli ingressi in attesa si considerano arrivati (altrimenti si resterebbe fermi)."""

    def ingresso(self, pin):
        v = super().ingresso(pin)
        return v if v else self._valore_atteso.get(pin, 1)

    _valore_atteso = {}


def verifica_programma(programma, q0, tcp_mm, frame, velocita=30, scena=None, lineare=True, zona=None,
                       max_cicli_salti=3, graduale=False):
    """Simula il programma senza muovere il braccio. Restituisce un dizionario con:
    ok, errori [(indice, testo)], collisioni [(indice, pezzo, contro)], problemi [(indice, testo)],
    tempo (s), percorso [(indice, q)]."""
    prog = [normalizza_elemento(e) for e in programma]
    # i salti "sempre" all'indietro verso l'inizio farebbero un ciclo infinito: in verifica si fa un giro solo
    prog_v = []
    for e in prog:
        if e["tipo"] == "salta" and e["condizione"] in ("sempre", "ingresso", "plc") and e["destinazione"] == "inizio":
            e = dict(e, condizione="contatore_minore", contatore="__giri__", limite=0)
        prog_v.append(e)
    robot = VerificaIngressi(q0, tcp_mm, frame, velocita, scena, lineare, zona=zona)
    robot.graduale = graduale
    for e in prog_v:
        if e["tipo"] == "attendi":
            robot._valore_atteso[e["pin"]] = e["valore"]
    es = Esecutore(prog_v, robot)
    es.MAX_ISTRUZIONI = 5000
    errori = []
    try:
        es.esegui(0)
    except ErroreProgramma as err:
        errori.append((err.indice, err.messaggio))
    return {"ok": not errori and not robot.collisioni and not robot.problemi, "errori": errori,
            "collisioni": robot.collisioni, "problemi": robot.problemi, "tempo": robot.tempo,
            "percorso": robot.passi_q, "scena_finale": robot.scena}


# ============================================================ codice Python
def genera_codice(programma, porta, cfg):
    """Programma Python autonomo equivalente (usa il pacchetto roboarm per MoveL/MoveC/disegno)."""
    v = cfg["velocita"]
    pz, pm = cfg["pinza"], cfg["pompa"]
    pinze = {"Flessibile (4)": 4, "Adattiva (1)": 1, "Parallela (3)": 3}
    prof = cfg.get("profilo_robot")
    L = [
        '"""Programma generato da RoboArm Studio (mechArm 270).',
        "",
        "Mettilo nella cartella app (accanto alla cartella roboarm) e avvialo con il Python della cartella ambiente.",
        '"""',
        "import time",
        "from pymycobot import MechArm270",
        "from roboarm import cinematica as mc",
        "",
        f'mc.TCP_LATERALE[:] = {list(cfg.get("tcp_laterale", [0.0, 0.0]))}',
        f"TCP_MM = {cfg.get('tcp_mm', 85)}",
        f"FRAME = {cfg.get('frame', {'Mondo': [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]})}",
        f'braccio = MechArm270("{porta}", 115200)',
        "time.sleep(0.5)",
        "braccio.power_on()",
        "braccio.set_fresh_mode(1)",
        f"VEL = {v}",
        f"PINZA_TIPO = {pinze.get(pz['tipo'], 4)}",
        f"PINZA_APERTA, PINZA_CHIUSA, PINZA_VEL = {pz['aperta']}, {pz['chiusa']}, {pz['velocita']}",
        f"PIN_POMPA, PIN_VALVOLA = {pm['pin_pompa']}, {pm['pin_valvola']}",
        f"ON, OFF = {'0, 1' if pm['attivo_basso'] else '1, 0'}",
        "contatori = {}",
        "",
        "",
        "def attendi_arrivo(obiettivo, timeout=12):",
        "    t0 = time.time()",
        "    time.sleep(0.3)",
        "    while time.time() - t0 < timeout:",
        "        a = braccio.get_angles()",
        "        if isinstance(a, list) and len(a) == 6 and max(abs(x - y) for x, y in zip(a, obiettivo)) < 3:",
        "            return",
        "        time.sleep(0.15)",
        "",
        "",
        "def angoli():",
        "    for _ in range(5):",
        "        a = braccio.get_angles()",
        "        if isinstance(a, list) and len(a) == 6:",
        "            return a",
        "        time.sleep(0.2)",
        "    raise RuntimeError('il braccio non risponde')",
        "",
        "",
        "def esegui_percorso(perc, vel):",
        "    if not perc:",
        "        return",
        "    _, dt = mc.tempo_percorso(perc, angoli(), vel)",
        "    for q in perc:",
        "        braccio.send_angles(q, max(vel, 50))",
        "        time.sleep(dt)",
        "    attendi_arrivo(perc[-1])",
        "",
        "",
        "def movel(frame, p_mm, rpy, vel):",
        "    F = FRAME[frame]",
        "    p = [v / 1000.0 for v in p_mm]",
        "    P = [sum(F[i][k] * p[k] for k in range(3)) + F[i][3] for i in range(3)]",
        "    R = mc._mm3([r[:3] for r in F[:3]], mc.rot_da_rpy(*rpy))",
        "    perc, err = mc.pianifica_lineare(angoli(), P, R, TCP_MM)",
        "    if err:",
        "        raise RuntimeError(err)",
        "    esegui_percorso(perc, vel)",
        "",
        "",
        "def movec(frame, via_mm, p_mm, rpy, vel):",
        "    F = FRAME[frame]",
        "    mondo = lambda pm: [sum(F[i][k] * pm[k] / 1000.0 for k in range(3)) + F[i][3] for i in range(3)]",
        "    R = mc._mm3([r[:3] for r in F[:3]], mc.rot_da_rpy(*rpy))",
        "    perc, err = mc.pianifica_circolare(angoli(), mondo(via_mm), mondo(p_mm), R, TCP_MM)",
        "    if err:",
        "        raise RuntimeError(err)",
        "    esegui_percorso(perc, vel)",
        "",
        "",
        "def utensile(azione, valore=None):",
        '    if azione == "apri":',
        "        braccio.set_gripper_value(PINZA_APERTA, PINZA_VEL, PINZA_TIPO); time.sleep(1)",
        '    elif azione == "chiudi":',
        "        braccio.set_gripper_value(PINZA_CHIUSA, PINZA_VEL, PINZA_TIPO); time.sleep(1)",
        '    elif azione == "pinza a valore":',
        "        braccio.set_gripper_value(int(valore), PINZA_VEL, PINZA_TIPO); time.sleep(1)",
        '    elif azione == "aspira":',
        "        braccio.set_basic_output(PIN_VALVOLA, OFF); braccio.set_basic_output(PIN_POMPA, ON); time.sleep(0.8)",
        '    elif azione == "rilascia":',
        "        braccio.set_basic_output(PIN_POMPA, OFF); braccio.set_basic_output(PIN_VALVOLA, ON)",
        "        time.sleep(1.0); braccio.set_basic_output(PIN_VALVOLA, OFF)",
        "",
        "",
        "def ciclo():",
    ]
    corpo = []
    etichette = {e.get("etichetta") for e in programma if e["tipo"] == "etichetta"}
    usa_salti = any(e["tipo"] == "salta" for e in programma)
    for i, e in enumerate(programma):
        t = e["tipo"]
        V = str(e["vel"]) if e.get("vel") else "VEL"
        blocco = [f"# {i + 1}. {e['nome']} — {descrivi(e)}"]
        if t == "posa":
            blocco += [f"braccio.send_angles({e['angoli']}, {V})", f"attendi_arrivo({e['angoli']})"]
        elif t == "movel":
            blocco += [f"movel({e['frame']!r}, {e['P']}, {e['R']}, {V})"]
        elif t == "movec":
            blocco += [f"movec({e['frame']!r}, {e['via']}, {e['P']}, {e['R']}, {V})"]
        elif t == "coord":
            blocco += [f"braccio.send_coords({e['coords']}, {V}, {1 if cfg.get('lineare') else 0}); time.sleep(2)"]
        elif t == "percorso":
            blocco += [f"esegui_percorso({e['punti']}, {V})"]
        elif t == "disegno":
            blocco += ["# disegno: un movel per ogni punto dei tratti (penna su tra un tratto e l'altro)"]
            for tr in e["tratti"]:
                (x0, y0) = tr[0]
                blocco.append(f"movel({e['frame']!r}, [{x0:.1f}, {y0:.1f}, {e['z_penna'] + e['alzata']:.1f}], {e['R']}, {V})")
                for x, y in tr:
                    blocco.append(f"movel({e['frame']!r}, [{x:.1f}, {y:.1f}, {e['z_penna']:.1f}], {e['R']}, {V})")
                xe, ye = tr[-1]
                blocco.append(f"movel({e['frame']!r}, [{xe:.1f}, {ye:.1f}, {e['z_penna'] + e['alzata']:.1f}], {e['R']}, {V})")
        elif t == "visione":
            blocco += ["# visione: richiede la webcam e il pannello (non disponibile nel programma autonomo)"]
        elif t == "attendi":
            blocco += [f"while braccio.get_basic_input({e['pin']}) != {e['valore']}:", "    time.sleep(0.05)"]
        elif t == "uscita":
            blocco += [f"braccio.set_basic_output({e['pin']}, {e['valore']})"]
        elif t in ("plc_attendi", "plc_imposta"):
            blocco += ["# bit PLC: disponibili solo con il pannello (server Modbus)"]
        elif t == "contatore":
            if e["operazione"] == "azzera":
                blocco += [f"contatori[{e['contatore']!r}] = 0"]
            else:
                blocco += [f"contatori[{e['contatore']!r}] = contatori.get({e['contatore']!r}, 0) + 1"]
        elif t == "etichetta":
            blocco += [f"# --- {e['etichetta']} ---"]
        elif t == "salta":
            blocco += ["# salto: gestito dal ciclo con 'passo' (vedi sotto)"]
        if e.get("pinza", "-") != "-" and t not in ("salta", "etichetta", "contatore"):
            blocco.append(f"utensile({e['pinza']!r}, {e.get('pinza_val', 50)})")
        if e.get("pausa", 0):
            blocco.append(f"time.sleep({e['pausa']})")
        corpo.append((i, e, blocco))
    if not usa_salti:
        for _, _, b in corpo:
            L += ["    " + x for x in b]
        if not corpo:
            L.append("    pass")
    else:
        # con i salti: macchina a stati con un indice di passo
        idx = {e.get("etichetta"): i for i, e in enumerate(programma) if e["tipo"] == "etichetta"}
        L += ["    passo = 0", f"    while passo < {len(programma)}:"]
        for i, e, b in corpo:
            L.append(f"        if passo == {i}:")
            L += ["            " + x for x in b]
            if e["tipo"] == "salta":
                c = e["condizione"]
                cond = {"sempre": "True", "ingresso": f"braccio.get_basic_input({e['pin']}) == {e['valore']}",
                        "plc": "False", "contatore_minore": f"contatori.get({e['contatore']!r}, 0) < {e['limite']}"}[c]
                dest = e["destinazione"]
                d = 0 if dest == "inizio" else len(programma) if dest == "fine" else idx.get(dest, i + 1)
                L += [f"            if {cond}:", f"                passo = {d}", "                continue"]
            L.append(f"            passo = {i + 1}")
            L.append("            continue")
        _ = etichette
    L += ["", "", 'if __name__ == "__main__":']
    L += (["    while True:      # Ctrl+C per fermare", "        ciclo()"] if cfg.get("loop") else ["    ciclo()"])
    if prof:      # altri robot: stesso programma, collegamento tramite il driver RoboArm
        L = [x.replace("from pymycobot import MechArm270",
                       "from roboarm import robot as profili, driver\nPROFILO = " + repr(prof) + "\nprofili.applica_profilo(PROFILO)")
             .replace(f'braccio = MechArm270("{porta}", 115200)', f'braccio = driver.DriverFirmware("{porta}", PROFILO)')
             .replace("RoboArm Studio (mechArm 270)", "RoboArm Studio (" + prof.get("nome", "braccio") + ")")
             for x in L]
    return "\n".join(L) + "\n"
