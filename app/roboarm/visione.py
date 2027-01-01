"""
Visione per il mechArm: webcam, riconoscimento dei pezzi per colore, conversione pixel -> tavolo.

- Calibrazione con 4 punti: si cliccano 4 punti nell'immagine e se ne danno le coordinate sul tavolo
  (oppure si toccano con la punta del braccio). Da qui si calcola un'omografia pixel -> mm.
- Riconoscimento: soglia in HSV attorno al colore scelto, contorni, centro e angolo di ogni pezzo.

Richiede OpenCV (opencv-python) per la webcam; l'omografia usa solo Python.
"""
import math
import threading
import time

try:
    import cv2
    import numpy as np
    HAS_CV = True
except Exception:   # pragma: no cover
    HAS_CV = False

# intervalli HSV di OpenCV (H 0-179)
COLORI_HSV = {
    "rosso": [((0, 90, 70), (8, 255, 255)), ((170, 90, 70), (179, 255, 255))],
    "arancione": [((9, 100, 90), (20, 255, 255))],
    "giallo": [((21, 90, 90), (34, 255, 255))],
    "verde": [((35, 60, 50), (85, 255, 255))],
    "blu": [((90, 80, 50), (130, 255, 255))],
}


# ------------------------------------------------------------------ omografia
def _risolvi(A, b):
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            raise ValueError("punti di calibrazione degeneri (tre allineati?)")
        M[c], M[p] = M[p], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                M[r] = [x - f * y for x, y in zip(M[r], M[c])]
    return [M[i][n] / M[i][i] for i in range(n)]


def omografia(pixel, tavolo):
    """4 coppie (u,v) -> (x,y). Restituisce la matrice 3x3 H."""
    A, b = [], []
    for (u, v), (x, y) in zip(pixel, tavolo):
        A.append([u, v, 1, 0, 0, 0, -u * x, -v * x])
        b.append(x)
        A.append([0, 0, 0, u, v, 1, -u * y, -v * y])
        b.append(y)
    h = _risolvi(A, b)
    return [h[0:3], h[3:6], [h[6], h[7], 1.0]]


def pixel_a_tavolo(H, u, v):
    w = H[2][0] * u + H[2][1] * v + H[2][2]
    return ((H[0][0] * u + H[0][1] * v + H[0][2]) / w, (H[1][0] * u + H[1][1] * v + H[1][2]) / w)


def tavolo_a_pixel(H, x, y):
    """Inversa (per disegnare sull'immagine)."""
    a, b, c = H[0]
    d, e, f = H[1]
    g, h, i = H[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    inv = [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
           [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
           [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]
    return pixel_a_tavolo(inv, x, y)


# ------------------------------------------------------------------ riconoscimento
def intervalli_da_campione(hsv, tolleranza_h=10):
    """Intervalli HSV attorno a un colore campionato (h, s, v)."""
    h, s, v = hsv
    smin, vmin = max(40, s - 80), max(40, v - 90)
    lo, hi = h - tolleranza_h, h + tolleranza_h
    if lo < 0:
        return [((0, smin, vmin), (hi, 255, 255)), ((180 + lo, smin, vmin), (179, 255, 255))]
    if hi > 179:
        return [((lo, smin, vmin), (179, 255, 255)), ((0, smin, vmin), (hi - 180, 255, 255))]
    return [((lo, smin, vmin), (hi, 255, 255))]


def rileva(img_bgr, intervalli, area_min=150):
    """Trova le macchie del colore indicato. Restituisce [(u, v, area, angolo_gradi)] dalla piu' grande."""
    if not HAS_CV:
        return []
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
    maschera = None
    for lo, hi in intervalli:
        m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        maschera = m if maschera is None else cv2.bitwise_or(maschera, m)
    k = np.ones((5, 5), np.uint8)
    maschera = cv2.morphologyEx(maschera, cv2.MORPH_OPEN, k)
    maschera = cv2.morphologyEx(maschera, cv2.MORPH_CLOSE, k)
    contorni, _ = cv2.findContours(maschera, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contorni:
        a = cv2.contourArea(c)
        if a < area_min:
            continue
        (u, v), (w, h), ang = cv2.minAreaRect(c)
        out.append((float(u), float(v), float(a), float(ang)))
    out.sort(key=lambda r: -r[2])
    return out


# ------------------------------------------------------------------ webcam
class Webcam:
    def __init__(self, indice=0, larghezza=640, altezza=480):
        self.indice, self.dim = indice, (larghezza, altezza)
        self.cap = None
        self.ultimo = None
        self._attivo = False
        self.lock = threading.Lock()

    def apri(self):
        if not HAS_CV:
            raise RuntimeError("OpenCV non installato (pip install opencv-python)")
        backend = cv2.CAP_DSHOW if hasattr(cv2, "CAP_DSHOW") and __import__("sys").platform == "win32" else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(self.indice, backend)
        if not self.cap.isOpened():
            raise RuntimeError(f"webcam {self.indice} non trovata")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.dim[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.dim[1])
        self._attivo = True
        threading.Thread(target=self._ciclo, daemon=True).start()

    def _ciclo(self):
        while self._attivo:
            ok, img = self.cap.read()
            if ok:
                with self.lock:
                    self.ultimo = img
            else:
                time.sleep(0.05)

    def immagine(self):
        with self.lock:
            return None if self.ultimo is None else self.ultimo.copy()

    def chiudi(self):
        self._attivo = False
        time.sleep(0.1)
        if self.cap is not None:
            self.cap.release()
