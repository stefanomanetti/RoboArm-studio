"""
Motore cinematico di RoboArm Studio (vale per tutti i robot, configurato da roboarm.robot): cinematica diretta e inversa, punto utensile, calibrazione.

Usa solo la libreria standard di Python (niente numpy), cosi' funziona ovunque.
Le misure dei giunti vengono dal modello URDF di Elephant Robotics (corretto).
"""
import math

LIMITI = [(-160, 160), (-75, 90), (-175, 65), (-155, 155), (-115, 115), (-180, 180)]
NOMI_GIUNTI = ["J1 base", "J2 spalla", "J3 gomito", "J4 avambraccio", "J5 polso", "J6 flangia"]

# ============================================================ cinematica
# Giunti del modello URDF mechArm 270 (xyz in metri, rpy in radianti)
URDF_GIUNTI = [
    ((0, 0, 0.1), (0, 0, 0)),
    ((0, 0, 0.038), (-1.5708, 0, 0)),
    ((0, -0.1, 0), (0, 0, 0)),
    ((0.108, -0.005, -0.001), (0, 1.5708, 0)),
    ((-0.001, 0, 0), (0, -1.5708, 0)),
    ((0.06, 0, 0), (0, 1.5708, 0)),
]
LUNG_UTENSILE = 0.03  # m oltre la flangia (solo per il disegno)
GIUNTI_BLOCCATI = []  # giunti assenti nel robot scelto (es. braccio 5+pinza: [3]), vedi roboarm.robot
LIMITE_SOMMA_23 = None   # MaxArm: limite di J2+J3 (angolo assoluto dell'avambraccio) dovuto alle leve
ACCOPPIAMENTO_J5 = None  # MaxArm: il polso segue le leve, J5 = valore - J2 - J3 (utensile sempre verticale)


def _accoppia(angoli):
    if ACCOPPIAMENTO_J5 is None:
        return angoli
    q = list(angoli)
    q[4] = ACCOPPIAMENTO_J5 - q[1] - q[2]
    return q


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _mat_rpy_xyz(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp, cp * sr, cp * cr, xyz[2]],
        [0, 0, 0, 1],
    ]


def _mat_rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def cinematica(angoli_gradi):
    """Restituisce i punti (x, y, z in metri) dalla base alla punta utensile."""
    angoli_gradi = _accoppia(angoli_gradi)
    T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    punti = [(0.0, 0.0, 0.0)]
    for (xyz, rpy), a in zip(URDF_GIUNTI, angoli_gradi):
        T = _mat_mul(_mat_mul(T, _mat_rpy_xyz(xyz, rpy)), _mat_rz(math.radians(a)))
        punti.append((T[0][3], T[1][3], T[2][3]))
    punta = [sum(T[i][k] * v for k, v in enumerate((0, 0, LUNG_UTENSILE, 1))) for i in range(3)]
    punti.append(tuple(punta))
    return punti



def cinematica_frame(angoli_gradi):
    """Matrici 4x4 di base e dei 6 link (stessa catena di cinematica())."""
    angoli_gradi = _accoppia(angoli_gradi)
    T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    frame = [T]
    for (xyz, rpy), a in zip(URDF_GIUNTI, angoli_gradi):
        T = _mat_mul(_mat_mul(T, _mat_rpy_xyz(xyz, rpy)), _mat_rz(math.radians(a)))
        frame.append(T)
    return frame



FLANGIA_Z = 0.006   # m: faccia della flangia rispetto al centro del giunto 6 (misurata sul modello)
UTENSILI_MONTATI = {
    "Pinza flessibile (rossa)": {"tipo": "pinza_flex", "tcp": 85, "pinza": "Flessibile (4)"},
    "Pinza adattiva": {"tipo": "pinza_ad", "tcp": 100, "pinza": "Adattiva (1)"},
    "Ventosa": {"tipo": "ventosa", "tcp": 60, "pinza": None},
    "Nessuno": {"tipo": "nessuno", "tcp": 0, "pinza": None},
}


TCP_LATERALE = [0.0, 0.0]   # mm (x, y) nel sistema della flangia, dalla calibrazione


def frame_tcp(angoli, tcp_mm):
    """Matrice 4x4 del punto di presa dell'utensile (tcp_mm oltre la faccia della flangia)."""
    T6 = cinematica_frame(angoli)[6]
    d = FLANGIA_Z + tcp_mm / 1000.0
    dx, dy = TCP_LATERALE[0] / 1000.0, TCP_LATERALE[1] / 1000.0
    return _mat_mul(T6, [[1, 0, 0, dx], [0, 1, 0, dy], [0, 0, 1, d], [0, 0, 0, 1]])


def calibra_punta(pose_angoli, laterale=False):
    """Calibrazione 'a perno': la punta tocca sempre lo stesso punto con inclinazioni diverse.

    Minimi quadrati su  R_i t - P = -p_i. Di base stima solo la lunghezza lungo l'asse della
    pinza (piu' robusta); con laterale=True stima anche lo scostamento laterale (servono
    inclinazioni molto diverse). Restituisce (t, P, residui_mm) oppure None.
    """
    nt = 3 if laterale else 1
    righe, termini = [], []
    for q in pose_angoli:
        T = cinematica_frame(q)[6]
        for r in range(3):
            coeff_t = [T[r][0], T[r][1], T[r][2]] if laterale else [T[r][2]]
            righe.append(coeff_t + [-1.0 if c == r else 0.0 for c in range(3)])
            termini.append(-T[r][3])
    n = nt + 3
    A = [[sum(righe[k][i] * righe[k][j] for k in range(len(righe))) for j in range(n)] for i in range(n)]
    b = [sum(righe[k][i] * termini[k] for k in range(len(righe))) for i in range(n)]
    x = _risolvi(A, b)
    if x is None:
        return None
    t = x[:3] if laterale else [0.0, 0.0, x[0]]
    P = x[nt:]
    residui = []
    for q in pose_angoli:
        T = cinematica_frame(q)[6]
        punta = [T[r][3] + sum(T[r][c] * t[c] for c in range(3)) for r in range(3)]
        residui.append(1000 * math.sqrt(sum((punta[r] - P[r]) ** 2 for r in range(3))))
    return t, P, residui


def _rot3(T):
    return [r[:3] for r in T[:3]]


def _mm3(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _tr3(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def rot_asse(asse, ang):
    """Matrice di rotazione 3x3 attorno a un asse (Rodrigues)."""
    n = math.sqrt(sum(v * v for v in asse)) or 1.0
    x, y, z = (v / n for v in asse)
    c, s_, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    return [[c + x * x * C, x * y * C - z * s_, x * z * C + y * s_],
            [y * x * C + z * s_, c + y * y * C, y * z * C - x * s_],
            [z * x * C - y * s_, z * y * C + x * s_, c + z * z * C]]


def errore_rotazione(Rt, R):
    """Vettore asse*angolo che porta R su Rt."""
    M = _mm3(Rt, _tr3(R))
    v = [M[2][1] - M[1][2], M[0][2] - M[2][0], M[1][0] - M[0][1]]
    cos_a = max(-1.0, min(1.0, (M[0][0] + M[1][1] + M[2][2] - 1) / 2))
    a = math.acos(cos_a)
    if a < 1e-6:
        return [0.5 * x for x in v]
    s_ = math.sin(a)
    if abs(s_) < 1e-6:  # vicino a 180 gradi
        asse = [math.sqrt(max(0.0, (M[i][i] + 1) / 2)) for i in range(3)]
        return [a * x for x in asse]
    return [a / (2 * s_) * x for x in v]


def _risolvi(A, b):
    """Risolve A x = b (eliminazione di Gauss con pivot)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-14:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                M[r] = [x - f * y for x, y in zip(M[r], M[c])]
    return [M[i][n] / M[i][i] for i in range(n)]


def ik_punto(q0, k, valore, P, tcp_mm, iterazioni=120):
    """Giunto k imposto a 'valore': calcola gli altri 5 perche' la punta resti in P.

    Solo la posizione e' vincolata (l'inclinazione della pinza e' libera): tra le
    soluzioni sceglie quella piu' vicina alla posa di partenza (minimi quadrati smorzati).
    """
    liberi = [j for j in range(6) if j != k]
    q = list(q0)
    q[k] = max(LIMITI[k][0], min(LIMITI[k][1], float(valore)))
    lam = 0.003

    def punta(qq):
        T = frame_tcp(qq, tcp_mm)
        return [T[0][3], T[1][3], T[2][3]]

    def norma(v):
        return math.sqrt(sum(x * x for x in v))

    p = punta(q)
    e = [P[i] - p[i] for i in range(3)]
    for _ in range(iterazioni):
        if norma(e) < 0.0003:
            return q, True
        d = math.radians(0.1)
        J = []
        for j in liberi:
            q2 = list(q)
            q2[j] += 0.1
            p2 = punta(q2)
            J.append([(p2[i] - p[i]) / d for i in range(3)])
        A = [[sum(J[m][r] * J[m][c] for m in range(len(liberi))) + (lam * lam if r == c else 0) for c in range(3)]
             for r in range(3)]
        y = _risolvi(A, e)
        if y is None:
            break
        dq = [math.degrees(sum(J[m][i] * y[i] for i in range(3))) for m in range(len(liberi))]
        scala = min(1.0, 5.0 / (max(abs(x) for x in dq) or 1.0))
        migliorato = False
        for _ls in range(6):
            qn = list(q)
            for m, j in enumerate(liberi):
                qn[j] = max(LIMITI[j][0], min(LIMITI[j][1], q[j] + scala * dq[m]))
            pn = punta(qn)
            en = [P[i] - pn[i] for i in range(3)]
            if norma(en) < norma(e):
                q, p, e, migliorato = qn, pn, en, True
                break
            scala *= 0.5
        if migliorato:
            lam = max(0.001, lam * 0.7)
        else:
            lam *= 4
            if lam > 1.0:
                break
    return q, norma(e) < 0.0003


def ik_posa(q0, P, Rt, tcp_mm, iterazioni=150):
    """Cinematica inversa completa: punto di presa in P con orientamento Rt.

    Minimi quadrati smorzati con passo limitato e ricerca lineare, cosi' non oscilla
    vicino alle singolarita'. Restituisce (angoli, riuscito). Usa il modello URDF del mechArm.
    """
    K = 0.1           # peso dell'orientamento (1 rad ~ 10 cm)
    lam = 0.004
    if ACCOPPIAMENTO_J5 is not None:
        Rt = orientamento_verticale(Rt)
    elif 3 in GIUNTI_BLOCCATI:
        Rt = orientamento_5_assi(P, Rt)

    def errore(q):
        T = frame_tcp(q, tcp_mm)
        p, R = [T[i][3] for i in range(3)], _rot3(T)
        ep = [P[i] - p[i] for i in range(3)]
        er = errore_rotazione(Rt, R)
        return ep + [K * v for v in er], p, R, ep, er

    def norma(v):
        return math.sqrt(sum(x * x for x in v))

    q = list(q0)
    e, p, R, ep, er = errore(q)
    for _ in range(iterazioni):
        if norma(ep) < 0.0003 and norma(er) < math.radians(0.3):
            return _accoppia(q), True
        Jc = []  # colonne dello Jacobiano
        d = math.radians(0.1)
        for j in range(6):
            q2 = list(q)
            q2[j] += 0.1
            T2 = frame_tcp(q2, tcp_mm)
            p2, R2 = [T2[i][3] for i in range(3)], _rot3(T2)
            w = errore_rotazione(R2, R)
            Jc.append([(p2[i] - p[i]) / d for i in range(3)] + [K * w[i] / d for i in range(3)])
        A = [[sum(Jc[k][r] * Jc[k][c] for k in range(6)) + (lam * lam if r == c else 0) for c in range(6)]
             for r in range(6)]
        y = _risolvi(A, e)
        if y is None:
            break
        dq = [math.degrees(sum(Jc[j][i] * y[i] for i in range(6))) for j in range(6)]
        scala = min(1.0, 4.0 / (max(abs(x) for x in dq) or 1.0))   # passo massimo 4 gradi
        migliorato = False
        for _ls in range(6):                                          # ricerca lineare
            qn = [max(lo, min(hi, a + scala * x)) for a, x, (lo, hi) in zip(q, dq, LIMITI)]
            if LIMITE_SOMMA_23:
                qn[2] = max(LIMITE_SOMMA_23[0] - qn[1], min(LIMITE_SOMMA_23[1] - qn[1], qn[2]))
            en, pn, Rn, epn, ern = errore(qn)
            if norma(en) < norma(e):
                q, e, p, R, ep, er = qn, en, pn, Rn, epn, ern
                migliorato = True
                break
            scala *= 0.5
        if migliorato:
            lam = max(0.001, lam * 0.7)
        else:
            lam *= 4
            if lam > 1.0:
                break
    return _accoppia(q), (norma(ep) < 0.0003 and norma(er) < math.radians(0.3))


def orientamento_verticale(Rt):
    """MaxArm: utensile sempre rivolto in basso, resta libera solo la rotazione attorno alla verticale."""
    x = [Rt[0][0], Rt[1][0], 0.0]
    lx = math.hypot(x[0], x[1])
    x = [1.0, 0.0, 0.0] if lx < 1e-6 else [x[0] / lx, x[1] / lx, 0.0]
    a = [0.0, 0.0, -1.0]
    y = [a[1] * x[2] - a[2] * x[1], a[2] * x[0] - a[0] * x[2], a[0] * x[1] - a[1] * x[0]]
    return [[x[i], y[i], a[i]] for i in range(3)]


def orientamento_5_assi(P, Rt):
    """Braccio senza rotazione dell'avambraccio: la pinza puo' puntare solo nel piano verticale che passa
    per la base e per il punto. Restituisce l'orientamento raggiungibile piu' vicino a Rt."""
    phi = math.atan2(P[1], P[0]) if math.hypot(P[0], P[1]) > 1e-4 else 0.0
    n = [-math.sin(phi), math.cos(phi), 0.0]                # normale al piano del braccio
    a = [Rt[i][2] for i in range(3)]                          # direzione della pinza
    d = sum(a[i] * n[i] for i in range(3))
    a = [a[i] - d * n[i] for i in range(3)]
    la = math.sqrt(sum(x * x for x in a))
    if la < 1e-6:
        a = [0.0, 0.0, -1.0]
    else:
        a = [x / la for x in a]
    x = [Rt[i][0] for i in range(3)]
    d = sum(x[i] * a[i] for i in range(3))
    x = [x[i] - d * a[i] for i in range(3)]
    lx = math.sqrt(sum(v * v for v in x))
    if lx < 1e-6:
        x = n[:]
    else:
        x = [v / lx for v in x]
    y = [a[1] * x[2] - a[2] * x[1], a[2] * x[0] - a[0] * x[2], a[0] * x[1] - a[1] * x[0]]
    return [[x[i], y[i], a[i]] for i in range(3)]


# ============================================================ pose, interpolazione
def posa_tcp(q, tcp_mm):
    """(P, R): posizione (m) e orientamento 3x3 del punto utensile."""
    T = frame_tcp(q, tcp_mm)
    return [T[0][3], T[1][3], T[2][3]], _rot3(T)


def rot_da_rpy(rx, ry, rz):
    """Matrice da angoli in gradi (rotazioni fisse X, poi Y, poi Z)."""
    return _mm3(rot_asse([0, 0, 1], math.radians(rz)),
                _mm3(rot_asse([0, 1, 0], math.radians(ry)), rot_asse([1, 0, 0], math.radians(rx))))


def rpy_da_rot(R):
    """Angoli (rx, ry, rz) in gradi dalla matrice (convenzione di rot_da_rpy)."""
    ry = math.asin(max(-1.0, min(1.0, -R[2][0])))
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(R[2][1], R[2][2])
        rz = math.atan2(R[1][0], R[0][0])
    else:
        rx = math.atan2(-R[1][2], R[1][1])
        rz = 0.0
    return [math.degrees(rx), math.degrees(ry), math.degrees(rz)]


def interpola_rot(R0, R1, t):
    """Interpolazione sferica tra due orientamenti (t da 0 a 1)."""
    w = errore_rotazione(R1, R0)          # R1 = Rot(w) * R0
    ang = math.sqrt(sum(v * v for v in w))
    if ang < 1e-9:
        return [r[:] for r in R0]
    return _mm3(rot_asse(w, ang * t), R0)


# ============================================================ movimenti cartesiani
VEL_LIN_MAX = 150.0     # mm/s della punta al 100% di velocita'
VEL_GIUNTI_MAX = 120.0  # gradi/s dei servi al 100%


def _passi_cartesiani(q0, punti, rotazioni, tcp_mm, salto_max=12.0):
    """Risolve la cinematica inversa punto per punto partendo dalla soluzione precedente."""
    percorso, q = [], list(q0)
    for i, (P, R) in enumerate(zip(punti, rotazioni)):
        qn, ok = ik_posa(q, P, R, tcp_mm)
        if not ok:
            return percorso, f"punto {i + 1}/{len(punti)} non raggiungibile (fuori portata o fine corsa)"
        salto = max(abs(a - b) for a, b in zip(qn, q))
        if salto > salto_max:
            return percorso, f"cambio brusco di configurazione al punto {i + 1} (passa vicino a una singolarita')"
        percorso.append([round(a, 3) for a in qn])
        q = qn
    return percorso, None


def pianifica_lineare(q0, P1, R1, tcp_mm, passo_mm=2.0):
    """MoveL: la punta va in linea retta da posa(q0) a (P1, R1). Restituisce (percorso_giunti, errore)."""
    P0, R0 = posa_tcp(q0, tcp_mm)
    dist = math.dist(P0, P1) * 1000
    ang = math.degrees(math.sqrt(sum(v * v for v in errore_rotazione(R1, R0))))
    n = max(1, int(math.ceil(max(dist / passo_mm, ang / 2.0))))
    punti = [[P0[k] + (P1[k] - P0[k]) * i / n for k in range(3)] for i in range(1, n + 1)]
    rot = [interpola_rot(R0, R1, i / n) for i in range(1, n + 1)]
    perc, err = _passi_cartesiani(q0, punti, rot, tcp_mm)
    return perc, err


def cerchio_da_tre_punti(A, B, C):
    """Centro, raggio, base (u, v) del piano e angoli di B e C partendo da A."""
    ab = [B[i] - A[i] for i in range(3)]
    ac = [C[i] - A[i] for i in range(3)]
    n = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]]
    nn = sum(x * x for x in n)
    if nn < 1e-14:
        return None
    ab2, ac2 = sum(x * x for x in ab), sum(x * x for x in ac)
    t1 = [ac2 * (n[1] * ab[2] - n[2] * ab[1]), ac2 * (n[2] * ab[0] - n[0] * ab[2]), ac2 * (n[0] * ab[1] - n[1] * ab[0])]
    t2 = [ab2 * (ac[1] * n[2] - ac[2] * n[1]), ab2 * (ac[2] * n[0] - ac[0] * n[2]), ab2 * (ac[0] * n[1] - ac[1] * n[0])]
    O = [A[i] + (t1[i] + t2[i]) / (2 * nn) for i in range(3)]
    r = math.dist(O, A)
    u = [(A[i] - O[i]) / r for i in range(3)]
    nl = math.sqrt(nn)
    nz = [x / nl for x in n]
    v = [nz[1] * u[2] - nz[2] * u[1], nz[2] * u[0] - nz[0] * u[2], nz[0] * u[1] - nz[1] * u[0]]

    def angolo(P):
        d = [P[i] - O[i] for i in range(3)]
        a = math.atan2(sum(d[i] * v[i] for i in range(3)), sum(d[i] * u[i] for i in range(3)))
        return a if a >= 0 else a + 2 * math.pi
    return O, r, u, v, angolo(B), angolo(C)


def pianifica_circolare(q0, P_via, P1, R1, tcp_mm, passo_mm=2.0):
    """MoveC: arco dalla posa attuale passando per P_via fino a P1 (orientamento interpolato verso R1)."""
    P0, R0 = posa_tcp(q0, tcp_mm)
    c = cerchio_da_tre_punti(P0, P_via, P1)
    if c is None:
        return [], "i tre punti dell'arco sono allineati: usa MoveL"
    O, r, u, v, a_via, a_fin = c
    if a_via > a_fin:               # il punto di passaggio deve stare sull'arco percorso
        a_fin -= 2 * math.pi
        a_via -= 2 * math.pi if a_via > 0 else 0
    lung = abs(a_fin) * r * 1000
    n = max(2, int(math.ceil(lung / passo_mm)))
    punti, rot = [], []
    for i in range(1, n + 1):
        a = a_fin * i / n
        punti.append([O[k] + r * (math.cos(a) * u[k] + math.sin(a) * v[k]) for k in range(3)])
        rot.append(interpola_rot(R0, R1, i / n))
    return _passi_cartesiani(q0, punti, rot, tcp_mm)


def tempo_percorso(percorso, q0, vel, passo_mm=2.0, cartesiano=True):
    """Durata stimata (s) e intervallo tra i passi per eseguire un percorso alla velocita' vel (%)."""
    if not percorso:
        return 0.0, 0.05
    v_lin = max(1.0, VEL_LIN_MAX * vel / 100.0)
    v_g = max(1.0, VEL_GIUNTI_MAX * vel / 100.0)
    dt_lin = passo_mm / v_lin if cartesiano else 0.0
    q, tot, dts = q0, 0.0, []
    for p in percorso:
        dq = max(abs(a - b) for a, b in zip(p, q))
        dt = max(dt_lin, dq / v_g, 0.02)
        dts.append(dt)
        tot += dt
        q = p
    return tot, (sum(dts) / len(dts))


def tempo_movej(q0, q1, vel):
    """Durata stimata di un MoveJ (tutti i giunti arrivano insieme)."""
    v_g = max(1.0, VEL_GIUNTI_MAX * vel / 100.0)
    return max(abs(a - b) for a, b in zip(q0, q1)) / v_g + 0.3


# ============================================================ singolarita' e limiti
def jacobiano_posizione(q, tcp_mm):
    d = 0.1
    P, _ = posa_tcp(q, tcp_mm)
    J = []
    for j in range(6):
        q2 = list(q)
        q2[j] += d
        P2, _ = posa_tcp(q2, tcp_mm)
        J.append([(P2[i] - P[i]) / math.radians(d) for i in range(3)])
    return J   # colonne


def manipolabilita(q, tcp_mm):
    """Misura di Yoshikawa (solo posizione): vicino a 0 = singolarita'."""
    J = jacobiano_posizione(q, tcp_mm)
    A = [[sum(J[k][r] * J[k][c] for k in range(6)) for c in range(3)] for r in range(3)]
    det = (A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
           + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]))
    return math.sqrt(max(0.0, det))


def avvisi_posa(q, tcp_mm, margine=5.0):
    """Elenco di avvisi: giunti vicini al fine corsa, polso allineato, braccio disteso."""
    out = []
    for j, (a, (lo, hi)) in enumerate(zip(q, LIMITI)):
        if j in GIUNTI_BLOCCATI or (j == 4 and ACCOPPIAMENTO_J5 is not None):
            continue
        if a - lo < margine or hi - a < margine:
            out.append(f"{NOMI_GIUNTI[j]} a fine corsa ({a:.0f}°)")
    if LIMITE_SOMMA_23 and not (LIMITE_SOMMA_23[0] + margine < q[1] + q[2] < LIMITE_SOMMA_23[1] - margine):
        out.append(f"avambraccio a fine corsa delle leve (J2+J3 = {q[1] + q[2]:.0f}°)")
    if abs(q[4]) < 4 and 3 not in GIUNTI_BLOCCATI:
        out.append("polso allineato (J5≈0): singolarita' del polso")
    m = manipolabilita(q, tcp_mm)
    if m < 2e-4:
        out.append("braccio quasi disteso o ripiegato: singolarita'")
    return out


# ============================================================ collisioni (modello a capsule)
# Ogni pezzo del braccio e' una capsula (segmento + raggio). Valori stimati sul modello 3D.
RAGGI_CAPSULE = {"spalla": 0.040, "braccio": 0.030, "avambraccio": 0.028, "polso": 0.026, "utensile": 0.020}
ALTEZZA_TAVOLO = 0.0


def capsule_braccio(q, tcp_mm, con_utensile=True):
    """Lista di (nome, A, B, raggio) dalla spalla all'utensile."""
    pts = cinematica(q)                      # base, j1, j2, j3, j4, j5, j6, punta(30mm)
    T6 = cinematica_frame(q)[6]
    flang = [T6[r][3] + T6[r][2] * FLANGIA_Z for r in range(3)]
    caps = [("spalla", pts[1], pts[2], RAGGI_CAPSULE["spalla"]),
            ("braccio", pts[2], pts[3], RAGGI_CAPSULE["braccio"]),
            ("avambraccio", pts[3], pts[4], RAGGI_CAPSULE["avambraccio"]),
            ("polso", pts[4], flang, RAGGI_CAPSULE["polso"])]
    if con_utensile and tcp_mm > 5:
        P, _ = posa_tcp(q, tcp_mm)
        caps.append(("utensile", flang, P, RAGGI_CAPSULE["utensile"]))
    return caps


def _dist_seg_seg(p1, q1, p2, q2):
    """Distanza minima tra due segmenti 3D."""
    d1 = [q1[i] - p1[i] for i in range(3)]
    d2 = [q2[i] - p2[i] for i in range(3)]
    r = [p1[i] - p2[i] for i in range(3)]
    a = sum(x * x for x in d1)
    e = sum(x * x for x in d2)
    f = sum(d2[i] * r[i] for i in range(3))
    if a < 1e-12 and e < 1e-12:
        return math.dist(p1, p2)
    if a < 1e-12:
        s, t = 0.0, max(0.0, min(1.0, f / e))
    else:
        c = sum(d1[i] * r[i] for i in range(3))
        if e < 1e-12:
            t, s = 0.0, max(0.0, min(1.0, -c / a))
        else:
            b = sum(d1[i] * d2[i] for i in range(3))
            den = a * e - b * b
            s = max(0.0, min(1.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0:
                t, s = 0.0, max(0.0, min(1.0, -c / a))
            elif t > 1:
                t, s = 1.0, max(0.0, min(1.0, (b - c) / a))
    c1 = [p1[i] + d1[i] * s for i in range(3)]
    c2 = [p2[i] + d2[i] * t for i in range(3)]
    return math.dist(c1, c2)


def _dist_punto_obb(P, centro, R, semi):
    """Distanza di un punto da un parallelepipedo orientato (0 se dentro)."""
    d = [P[i] - centro[i] for i in range(3)]
    loc = [sum(R[k][i] * d[k] for k in range(3)) for i in range(3)]   # R^T d
    est = [max(0.0, abs(loc[i]) - semi[i]) for i in range(3)]
    return math.sqrt(sum(x * x for x in est))


def _dist_seg_obb(A, B, centro, R, semi, campioni=9):
    return min(_dist_punto_obb([A[i] + (B[i] - A[i]) * k / (campioni - 1) for i in range(3)], centro, R, semi)
               for k in range(campioni))


# coppie di pezzi non adiacenti da controllare tra loro (+ la base, come cilindro fisso)
COPPIE_AUTO = [("utensile", "spalla"), ("utensile", "braccio"), ("polso", "spalla"), ("utensile", "base"),
               ("polso", "base"), ("avambraccio", "base")]
BASE_CAPSULA = ("base", [0, 0, 0.0], [0, 0, 0.1], 0.05)


def collisioni(q, tcp_mm, ostacoli=(), tavolo=True, margine=0.002, ignora=()):
    """Restituisce l'elenco dei contatti [(pezzo, contro_cosa)] per la posa q.

    ostacoli: lista di (nome, centro, R, semi) in metri (parallelepipedi orientati).
    ignora: nomi di ostacoli da non considerare (es. l'oggetto tenuto in pinza).
    """
    caps = capsule_braccio(q, tcp_mm)
    diz = {c[0]: c for c in caps}
    diz["base"] = BASE_CAPSULA
    out = []
    if tavolo:
        for nome, A, B, r in caps:
            if nome in ("spalla",):
                continue
            if min(A[2], B[2]) - r < ALTEZZA_TAVOLO - margine and nome != "utensile":
                out.append((nome, "tavolo"))
            elif nome == "utensile" and B[2] < ALTEZZA_TAVOLO - margine:
                out.append((nome, "tavolo"))
    for a, b in COPPIE_AUTO:
        if a in diz and b in diz:
            _, A1, B1, r1 = diz[a]
            _, A2, B2, r2 = diz[b]
            if _dist_seg_seg(A1, B1, A2, B2) < r1 + r2 - margine:
                out.append((a, b))
    for nome_o, centro, R, semi in ostacoli:
        if nome_o in ignora:
            continue
        for nome, A, B, r in caps:
            if _dist_seg_obb(A, B, centro, R, semi) < r - margine:
                out.append((nome, nome_o))
    return out


# ============================================================ raggiungibilita'
def nuvola_raggiungibile(tcp_mm, n=2500, seme=7):
    """Punti (m) raggiungibili dalla punta con giunti casuali entro i limiti (senza collisioni col tavolo)."""
    import random
    rnd = random.Random(seme)
    pts = []
    tentativi = 0
    while len(pts) < n and tentativi < n * 4:
        tentativi += 1
        q = [rnd.uniform(lo, hi) for lo, hi in LIMITI]
        P, _ = posa_tcp(q, tcp_mm)
        if P[2] < 0.005:
            continue
        if collisioni(q, tcp_mm, tavolo=True):
            continue
        pts.append(P)
    return pts


# ============================================================ partenza e arrivo graduali
def _quintica(s):
    """Legge di moto 0->1 con velocita' e accelerazione nulle agli estremi (nessuno strappo)."""
    s = max(0.0, min(1.0, s))
    return s * s * s * (10 - 15 * s + 6 * s * s)


PICCO_QUINTICA = 1.875      # velocita' massima / velocita' media della legge quintica


def percorso_giunti_graduale(q0, q1, vel_gradi_s, dt=0.04):
    """Punti da q0 a q1 con accelerazione e decelerazione dolci; la velocita' di picco non supera vel_gradi_s."""
    delta = max(abs(b - a) for a, b in zip(q0, q1))
    if delta < 0.05:
        return [list(q1)]
    T = max(dt * 3, PICCO_QUINTICA * delta / max(1.0, vel_gradi_s))
    n = max(3, int(math.ceil(T / dt)))
    out = []
    for k in range(1, n + 1):
        s = _quintica(k / n)
        out.append([a + (b - a) * s for a, b in zip(q0, q1)])
    return out


def riparametrizza_graduale(perc, dt_in, dt_out=None):
    """Stessa traiettoria (MoveL/MoveC, punti equidistanti) percorsa partendo e fermandosi dolcemente.
    La velocita' di picco resta quella originale; il tempo totale cresce di ~1,9 volte."""
    if len(perc) < 3:
        return list(perc), dt_in
    dt_out = dt_out or dt_in
    T = PICCO_QUINTICA * dt_in * (len(perc) - 1)
    n = max(3, int(math.ceil(T / dt_out)))
    out = []
    for k in range(1, n + 1):
        u = _quintica(k / n) * (len(perc) - 1)
        i = min(int(u), len(perc) - 2)
        f = u - i
        out.append([a + (b - a) * f for a, b in zip(perc[i], perc[i + 1])])
    return out, dt_out


# ============================================================ area di lavoro
def portata_massima(tcp_mm, n=700, seme=7):
    """(raggio orizzontale massimo, altezza massima) della punta, in metri, con i limiti del robot attivo."""
    import random
    rnd = random.Random(seme)
    r_max = z_max = 0.0
    for _ in range(n):
        q = [rnd.uniform(lo, hi) if hi > lo else lo for lo, hi in LIMITI]
        P, _ = posa_tcp(q, tcp_mm)
        if P[2] >= 0:
            r_max = max(r_max, math.hypot(P[0], P[1]))
            z_max = max(z_max, P[2])
    # anche le pose "tese": zero e giunti ai limiti della spalla
    for q in ([0.0] * 6,):
        P, _ = posa_tcp(q, tcp_mm)
        r_max, z_max = max(r_max, math.hypot(P[0], P[1])), max(z_max, P[2])
    return r_max, z_max
