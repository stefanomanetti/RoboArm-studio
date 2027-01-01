"""
Disegno con il mechArm: legge file SVG o DXF e li trasforma in tratti da percorrere con una penna.

Restituisce una lista di tratti; ogni tratto e' una lista di punti (x, y) in millimetri,
con l'origine in basso a sinistra (asse Y verso l'alto, come sul foglio).
Supporta: SVG <path> (M L H V C S Q T A Z), <line>, <polyline>, <polygon>, <rect>, <circle>, <ellipse>;
DXF LINE, LWPOLYLINE, POLYLINE/VERTEX, CIRCLE, ARC.
"""
import math
import re
import xml.etree.ElementTree as ET

PASSO_CURVE = 1.0   # mm tra due punti quando si spezzano curve e archi


# ------------------------------------------------------------------ utilita'
def _num(s):
    return [float(x) for x in re.findall(r"[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?", s or "")]


def _bezier(p0, p1, p2, p3=None):
    if p3 is None:   # quadratica
        L = math.dist(p0, p1) + math.dist(p1, p2)
        n = max(2, int(L / PASSO_CURVE))
        return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * p1[0] + t ** 2 * p2[0],
                 (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * p1[1] + t ** 2 * p2[1]) for t in (i / n for i in range(1, n + 1))]
    L = math.dist(p0, p1) + math.dist(p1, p2) + math.dist(p2, p3)
    n = max(2, int(L / PASSO_CURVE))
    out = []
    for i in range(1, n + 1):
        t = i / n
        a, b, c, d = (1 - t) ** 3, 3 * (1 - t) ** 2 * t, 3 * (1 - t) * t ** 2, t ** 3
        out.append((a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0], a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1]))
    return out


def _arco_svg(p0, rx, ry, fi, large, sweep, p1):
    """Arco ellittico SVG (conversione da endpoint a centro, specifica W3C)."""
    if rx == 0 or ry == 0:
        return [p1]
    fi = math.radians(fi)
    cf, sf = math.cos(fi), math.sin(fi)
    dx, dy = (p0[0] - p1[0]) / 2, (p0[1] - p1[1]) / 2
    x1, y1 = cf * dx + sf * dy, -sf * dx + cf * dy
    rx, ry = abs(rx), abs(ry)
    lam = x1 ** 2 / rx ** 2 + y1 ** 2 / ry ** 2
    if lam > 1:
        rx, ry = rx * math.sqrt(lam), ry * math.sqrt(lam)
    num = rx ** 2 * ry ** 2 - rx ** 2 * y1 ** 2 - ry ** 2 * x1 ** 2
    den = rx ** 2 * y1 ** 2 + ry ** 2 * x1 ** 2
    co = math.sqrt(max(0.0, num / den)) if den else 0.0
    if large == sweep:
        co = -co
    cx1, cy1 = co * rx * y1 / ry, -co * ry * x1 / rx
    cx = cf * cx1 - sf * cy1 + (p0[0] + p1[0]) / 2
    cy = sf * cx1 + cf * cy1 + (p0[1] + p1[1]) / 2

    def ang(u, v):
        a = math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])
        return a
    t1 = ang((1, 0), ((x1 - cx1) / rx, (y1 - cy1) / ry))
    dt = ang(((x1 - cx1) / rx, (y1 - cy1) / ry), ((-x1 - cx1) / rx, (-y1 - cy1) / ry))
    if not sweep and dt > 0:
        dt -= 2 * math.pi
    elif sweep and dt < 0:
        dt += 2 * math.pi
    n = max(2, int(abs(dt) * max(rx, ry) / PASSO_CURVE))
    out = []
    for i in range(1, n + 1):
        t = t1 + dt * i / n
        x, y = rx * math.cos(t), ry * math.sin(t)
        out.append((cf * x - sf * y + cx, sf * x + cf * y + cy))
    return out


def _cerchio(cx, cy, r, a0=0.0, a1=2 * math.pi):
    n = max(8, int(abs(a1 - a0) * r / PASSO_CURVE))
    return [(cx + r * math.cos(a0 + (a1 - a0) * i / n), cy + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


# ------------------------------------------------------------------ SVG
def _unita_svg(valore):
    """Converte una lunghezza SVG in mm (px = 96 dpi)."""
    m = re.match(r"\s*([-+]?[\d.]+)\s*(mm|cm|in|pt|px)?", valore or "")
    if not m:
        return None
    v, u = float(m.group(1)), (m.group(2) or "px")
    return v * {"mm": 1, "cm": 10, "in": 25.4, "pt": 25.4 / 72, "px": 25.4 / 96}[u]


def _matrice_svg(attr):
    M = [1, 0, 0, 1, 0, 0]     # a b c d e f
    for nome, args in re.findall(r"(\w+)\s*\(([^)]*)\)", attr or ""):
        v = _num(args)
        if nome == "matrix" and len(v) == 6:
            T = v
        elif nome == "translate":
            T = [1, 0, 0, 1, v[0], v[1] if len(v) > 1 else 0]
        elif nome == "scale":
            T = [v[0], 0, 0, v[1] if len(v) > 1 else v[0], 0, 0]
        elif nome == "rotate":
            a = math.radians(v[0])
            c, s = math.cos(a), math.sin(a)
            T = [c, s, -s, c, 0, 0]
            if len(v) == 3:
                cx, cy = v[1], v[2]
                T = [c, s, -s, c, cx - c * cx + s * cy, cy - s * cx - c * cy]
        else:
            continue
        a, b, c, d, e, f = M
        A, B, C, D, E, F = T
        M = [a * A + c * B, b * A + d * B, a * C + c * D, b * C + d * D, a * E + c * F + e, b * E + d * F + f]
    return M


def _applica(M, pts):
    a, b, c, d, e, f = M
    return [(a * x + c * y + e, b * x + d * y + f) for x, y in pts]


def _path_svg(d):
    tratti, cur, start, pos = [], [], (0.0, 0.0), (0.0, 0.0)
    ultimo_ctrl, ultimo_cmd = None, ""
    token = re.findall(r"[MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?", d or "")
    i, cmd = 0, None

    def prendi(n):
        nonlocal i
        v = [float(t) for t in token[i:i + n]]
        i += n
        return v
    while i < len(token):
        if re.match(r"[A-Za-z]", token[i]):
            cmd = token[i]
            i += 1
            if cmd in "Zz":
                if cur:
                    cur.append(start)
                    tratti.append(cur)
                cur, pos = [], start
                ultimo_cmd = cmd
                continue
        if cmd is None:
            break
        rel = cmd.islower()
        C = cmd.upper()
        ox, oy = pos if rel else (0.0, 0.0)
        if C == "M":
            x, y = prendi(2)
            if cur:
                tratti.append(cur)
            pos = (ox + x, oy + y)
            start, cur = pos, [pos]
            cmd = "l" if rel else "L"
        elif C == "L":
            x, y = prendi(2)
            pos = (ox + x, oy + y)
            cur.append(pos)
        elif C == "H":
            (x,) = prendi(1)
            pos = ((pos[0] + x) if rel else x, pos[1])
            cur.append(pos)
        elif C == "V":
            (y,) = prendi(1)
            pos = (pos[0], (pos[1] + y) if rel else y)
            cur.append(pos)
        elif C == "C":
            v = prendi(6)
            p1, p2, p3 = (ox + v[0], oy + v[1]), (ox + v[2], oy + v[3]), (ox + v[4], oy + v[5])
            cur += _bezier(pos, p1, p2, p3)
            ultimo_ctrl, pos = p2, p3
        elif C == "S":
            v = prendi(4)
            p1 = (2 * pos[0] - ultimo_ctrl[0], 2 * pos[1] - ultimo_ctrl[1]) if ultimo_cmd.upper() in "CS" and ultimo_ctrl else pos
            p2, p3 = (ox + v[0], oy + v[1]), (ox + v[2], oy + v[3])
            cur += _bezier(pos, p1, p2, p3)
            ultimo_ctrl, pos = p2, p3
        elif C == "Q":
            v = prendi(4)
            p1, p2 = (ox + v[0], oy + v[1]), (ox + v[2], oy + v[3])
            cur += _bezier(pos, p1, p2)
            ultimo_ctrl, pos = p1, p2
        elif C == "T":
            v = prendi(2)
            p1 = (2 * pos[0] - ultimo_ctrl[0], 2 * pos[1] - ultimo_ctrl[1]) if ultimo_cmd.upper() in "QT" and ultimo_ctrl else pos
            p2 = (ox + v[0], oy + v[1])
            cur += _bezier(pos, p1, p2)
            ultimo_ctrl, pos = p1, p2
        elif C == "A":
            v = prendi(7)
            p1 = (ox + v[5], oy + v[6])
            cur += _arco_svg(pos, v[0], v[1], v[2], int(v[3]), int(v[4]), p1)
            pos = p1
        if not cur:
            cur = [pos]
        ultimo_cmd = C
    if len(cur) > 1:
        tratti.append(cur)
    return [t for t in tratti if len(t) > 1]


def leggi_svg(percorso):
    radice = ET.parse(percorso).getroot()
    vb = _num(radice.get("viewBox"))
    larg, alt = _unita_svg(radice.get("width")), _unita_svg(radice.get("height"))
    if vb and len(vb) == 4 and larg and alt:
        sx, sy = larg / vb[2], alt / vb[3]
        base = [sx, 0, 0, sy, -vb[0] * sx, -vb[1] * sy]
    else:
        base = [25.4 / 96, 0, 0, 25.4 / 96, 0, 0]
    tratti = []

    def compon(M1, M2):
        a, b, c, d, e, f = M1
        A, B, C, D, E, F = M2
        return [a * A + c * B, b * A + d * B, a * C + c * D, b * C + d * D, a * E + c * F + e, b * E + d * F + f]

    def visita(el, M):
        M = compon(M, _matrice_svg(el.get("transform")))
        tag = el.tag.split("}")[-1]
        g = lambda k, d=0.0: float(_num(el.get(k, str(d)))[0]) if _num(el.get(k, str(d))) else d
        nuovi = []
        if tag == "path":
            nuovi = _path_svg(el.get("d"))
        elif tag == "line":
            nuovi = [[(g("x1"), g("y1")), (g("x2"), g("y2"))]]
        elif tag in ("polyline", "polygon"):
            v = _num(el.get("points"))
            pts = list(zip(v[0::2], v[1::2]))
            if tag == "polygon" and pts:
                pts.append(pts[0])
            nuovi = [pts]
        elif tag == "rect":
            x, y, w, h = g("x"), g("y"), g("width"), g("height")
            nuovi = [[(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)]]
        elif tag == "circle":
            nuovi = [_cerchio(g("cx"), g("cy"), g("r"))]
        elif tag == "ellipse":
            cx, cy, rx, ry = g("cx"), g("cy"), g("rx"), g("ry")
            n = max(12, int(2 * math.pi * max(rx, ry) / PASSO_CURVE))
            nuovi = [[(cx + rx * math.cos(2 * math.pi * i / n), cy + ry * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]]
        for t in nuovi:
            if len(t) > 1:
                tratti.append(_applica(M, t))
        for figlio in el:
            if figlio.tag.split("}")[-1] not in ("defs", "clipPath", "mask", "symbol", "title", "desc", "metadata"):
                visita(figlio, M)
    visita(radice, base)
    # SVG ha Y verso il basso: capovolgi
    return [[(x, -y) for x, y in t] for t in tratti]


# ------------------------------------------------------------------ DXF
def leggi_dxf(percorso):
    with open(percorso, encoding="utf-8", errors="ignore") as fh:
        righe = [r.strip() for r in fh.read().splitlines()]
    coppie = [(righe[i], righe[i + 1]) for i in range(0, len(righe) - 1, 2)]
    tratti = []
    i = 0
    in_entita = False
    while i < len(coppie):
        cod, val = coppie[i]
        if cod == "2" and val == "ENTITIES":
            in_entita = True
        if cod == "0" and val == "ENDSEC":
            in_entita = False
        if not in_entita or cod != "0":
            i += 1
            continue
        tipo = val
        dati = []
        j = i + 1
        while j < len(coppie) and coppie[j][0] != "0":
            dati.append(coppie[j])
            j += 1
        f = lambda c, d=0.0: next((float(v) for k, v in dati if k == c), d)
        if tipo == "LINE":
            tratti.append([(f("10"), f("20")), (f("11"), f("21"))])
        elif tipo == "CIRCLE":
            tratti.append(_cerchio(f("10"), f("20"), f("40")))
        elif tipo == "ARC":
            a0, a1 = math.radians(f("50")), math.radians(f("51"))
            if a1 <= a0:
                a1 += 2 * math.pi
            tratti.append(_cerchio(f("10"), f("20"), f("40"), a0, a1))
        elif tipo == "LWPOLYLINE":
            xs = [float(v) for k, v in dati if k == "10"]
            ys = [float(v) for k, v in dati if k == "20"]
            pts = list(zip(xs, ys))
            chiusa = int(f("70")) & 1
            if chiusa and pts:
                pts.append(pts[0])
            tratti.append(pts)
        elif tipo == "POLYLINE":
            chiusa = int(f("70")) & 1
            pts = []
            k = j
            while k < len(coppie):
                if coppie[k] == ("0", "VERTEX"):
                    d2 = []
                    m = k + 1
                    while m < len(coppie) and coppie[m][0] != "0":
                        d2.append(coppie[m])
                        m += 1
                    x = next((float(v) for c, v in d2 if c == "10"), 0.0)
                    y = next((float(v) for c, v in d2 if c == "20"), 0.0)
                    pts.append((x, y))
                    k = m
                elif coppie[k] == ("0", "SEQEND"):
                    break
                else:
                    k += 1
            if chiusa and pts:
                pts.append(pts[0])
            tratti.append(pts)
            j = k
        i = j
    return [t for t in tratti if len(t) > 1]


# ------------------------------------------------------------------ elaborazione
def leggi_disegno(percorso):
    p = percorso.lower()
    if p.endswith(".svg"):
        return leggi_svg(percorso)
    if p.endswith(".dxf"):
        return leggi_dxf(percorso)
    raise ValueError("formato non supportato: usa .svg o .dxf")


def ingombro(tratti):
    xs = [x for t in tratti for x, _ in t]
    ys = [y for t in tratti for _, y in t]
    return min(xs), min(ys), max(xs), max(ys)


def adatta(tratti, larghezza_mm, altezza_mm, margine_mm=0.0, mantieni_proporzioni=True):
    """Scala e sposta il disegno dentro un rettangolo (origine in basso a sinistra)."""
    x0, y0, x1, y1 = ingombro(tratti)
    w, h = max(1e-9, x1 - x0), max(1e-9, y1 - y0)
    sx = (larghezza_mm - 2 * margine_mm) / w
    sy = (altezza_mm - 2 * margine_mm) / h
    if mantieni_proporzioni:
        sx = sy = min(sx, sy)
    return [[((x - x0) * sx + margine_mm, (y - y0) * sy + margine_mm) for x, y in t] for t in tratti]


def semplifica(tratti, tolleranza_mm=0.3):
    """Riduce i punti (Ramer-Douglas-Peucker) mantenendo la forma entro la tolleranza."""
    def rdp(pts):
        if len(pts) < 3:
            return pts
        a, b = pts[0], pts[-1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        dmax, imax = -1, 0
        for i in range(1, len(pts) - 1):
            p = pts[i]
            d = abs(dy * p[0] - dx * p[1] + b[0] * a[1] - b[1] * a[0]) / L if L > 1e-9 else math.dist(p, a)
            if d > dmax:
                dmax, imax = d, i
        if dmax > tolleranza_mm:
            return rdp(pts[:imax + 1])[:-1] + rdp(pts[imax:])
        return [a, b]
    return [rdp(t) for t in tratti]


def ordina_tratti(tratti):
    """Ordina i tratti per ridurre i movimenti a penna alzata (vicino piu' prossimo, anche invertendo)."""
    restanti = [list(t) for t in tratti]
    out, pos = [], (0.0, 0.0)
    while restanti:
        i_best, inv, d_best = 0, False, 1e18
        for i, t in enumerate(restanti):
            d0, d1 = math.dist(pos, t[0]), math.dist(pos, t[-1])
            if d0 < d_best:
                i_best, inv, d_best = i, False, d0
            if d1 < d_best:
                i_best, inv, d_best = i, True, d1
        t = restanti.pop(i_best)
        if inv:
            t.reverse()
        out.append(t)
        pos = t[-1]
    return out


def lunghezza(tratti):
    return sum(math.dist(t[i], t[i + 1]) for t in tratti for i in range(len(t) - 1))


def testo_a_tratti(testo, altezza_mm=10.0):
    """Scritta semplice a segmenti (font a 'display' 5x7) per prove senza file."""
    font = {
        "A": "0,0 0,5 2,7 4,5 4,0|0,3 4,3", "B": "0,0 0,7 3,7 4,6 3,4 0,4|3,4 4,3 4,1 3,0 0,0",
        "C": "4,1 3,0 1,0 0,1 0,6 1,7 3,7 4,6", "D": "0,0 0,7 3,7 4,6 4,1 3,0 0,0", "E": "4,0 0,0 0,7 4,7|0,4 3,4",
        "F": "0,0 0,7 4,7|0,4 3,4", "G": "4,6 3,7 1,7 0,6 0,1 1,0 3,0 4,1 4,3 2,3", "H": "0,0 0,7|4,0 4,7|0,4 4,4",
        "I": "1,0 3,0|2,0 2,7|1,7 3,7", "L": "0,7 0,0 4,0", "M": "0,0 0,7 2,4 4,7 4,0", "N": "0,0 0,7 4,0 4,7",
        "O": "1,0 0,1 0,6 1,7 3,7 4,6 4,1 3,0 1,0", "P": "0,0 0,7 3,7 4,6 4,5 3,4 0,4", "R": "0,0 0,7 3,7 4,6 4,5 3,4 0,4|2,4 4,0",
        "S": "4,6 3,7 1,7 0,6 0,5 1,4 3,4 4,3 4,1 3,0 1,0 0,1", "T": "0,7 4,7|2,7 2,0", "U": "0,7 0,1 1,0 3,0 4,1 4,7",
        "V": "0,7 2,0 4,7", "Z": "0,7 4,7 0,0 4,0", "0": "1,0 0,1 0,6 1,7 3,7 4,6 4,1 3,0 1,0|0,1 4,6",
        "1": "1,5 2,7 2,0|1,0 3,0", "2": "0,6 1,7 3,7 4,6 4,5 0,0 4,0", "3": "0,6 1,7 3,7 4,6 4,5 3,4 4,3 4,1 3,0 1,0 0,1|1,4 3,4",
        "4": "3,0 3,7 0,2 4,2", "5": "4,7 0,7 0,4 3,4 4,3 4,1 3,0 0,0", "6": "4,6 3,7 1,7 0,6 0,1 1,0 3,0 4,1 4,3 3,4 0,4",
        "7": "0,7 4,7 1,0", "8": "1,4 0,5 0,6 1,7 3,7 4,6 4,5 3,4 1,4 0,3 0,1 1,0 3,0 4,1 4,3 3,4",
        "9": "4,3 1,3 0,4 0,6 1,7 3,7 4,6 4,1 3,0 1,0", "-": "1,3.5 3,3.5", ".": "2,0 2,0.4",
    }
    sc = altezza_mm / 7.0
    out, x = [], 0.0
    for ch in testo.upper():
        if ch == " ":
            x += 4 * sc
            continue
        for tr in font.get(ch, "").split("|"):
            pts = [tuple(float(v) for v in p.split(",")) for p in tr.split()]
            if len(pts) >= 2:
                out.append([(x + px * sc, py * sc) for px, py in pts])
        x += 6 * sc
    return out
