"""
API comune dei robot e driver hardware di RoboArm Studio.

Tutti i driver offrono gli stessi comandi (quelli di pymycobot usati dal pannello), cosi' programma,
simulatore ed esecutore non sanno quale braccio c'e' davvero dall'altra parte:

    RobotBase          l'interfaccia comune (documentata qui sotto)
    DriverMechArm      Elephant Robotics mechArm 270 (libreria pymycobot)
    DriverFirmware     braccia con firmware RoboArm: PCA9685, TinkerKit Braccio, MaxArm (USB o Wi-Fi)
    FirmwareFinto      firmware simulato, per i test senza hardware

apri_robot(profilo, porta) sceglie il driver giusto in base al campo "driver" del profilo.
"""
import copy
import socket
import threading
import time

from . import cinematica as mcore
from .robot import completa_profilo


class RobotBase:
    """Interfaccia comune. Angoli in gradi del modello, coordinate in mm e gradi, velocita' 1-100."""

    def send_angles(self, angoli, velocita=50, _async=False):
        raise NotImplementedError

    def get_angles(self):
        raise NotImplementedError

    def send_coords(self, coords, velocita=50, modo=0, _async=False):
        raise NotImplementedError

    def get_coords(self):
        raise NotImplementedError

    def is_moving(self):
        return 0

    def stop(self):
        raise NotImplementedError

    def set_gripper_value(self, valore, velocita=50, tipo=None):
        raise NotImplementedError

    def set_basic_output(self, pin, valore):
        raise NotImplementedError

    def get_basic_input(self, pin):
        raise NotImplementedError

    def release_all_servos(self):
        raise NotImplementedError

    def power_on(self):
        raise NotImplementedError

    def get_servo_temps(self):
        return None

    def get_servo_voltages(self):
        return None

    def close(self):
        pass


class DriverMechArm(RobotBase):
    """mechArm 270 tramite pymycobot: passa i comandi alla libreria (che ha gia' questa interfaccia)."""

    def __init__(self, porta, baud=115200):
        from pymycobot import MechArm270
        self._mc = MechArm270(porta, baud)
        self._serial_port = self._mc._serial_port

    def __getattr__(self, nome):
        if nome.startswith("__"):
            raise AttributeError(nome)
        return getattr(self._mc, nome)

    # i metodi dell'interfaccia comune vanno esplicitamente alla libreria
    def send_angles(self, angoli, velocita=50, _async=False):
        return self._mc.send_angles(angoli, velocita, _async=_async) if _async else self._mc.send_angles(angoli, velocita)

    def get_angles(self):
        return self._mc.get_angles()

    def send_coords(self, coords, velocita=50, modo=0, _async=False):
        return self._mc.send_coords(coords, velocita, modo)

    def get_coords(self):
        return self._mc.get_coords()

    def is_moving(self):
        return self._mc.is_moving()

    def stop(self):
        return self._mc.stop()

    def set_gripper_value(self, valore, velocita=50, tipo=None):
        return self._mc.set_gripper_value(valore, velocita, tipo) if tipo is not None else self._mc.set_gripper_value(valore, velocita)

    def set_basic_output(self, pin, valore):
        return self._mc.set_basic_output(pin, valore)

    def get_basic_input(self, pin):
        return self._mc.get_basic_input(pin)

    def release_all_servos(self):
        return self._mc.release_all_servos()

    def power_on(self):
        return self._mc.power_on()

    def get_servo_temps(self):
        return self._mc.get_servo_temps()

    def get_servo_voltages(self):
        return self._mc.get_servo_voltages()

    def close(self):
        try:
            self._serial_port.close()
        except Exception:
            pass


def apri_robot(profilo, porta, collegamento=None):
    """Crea il driver adatto al profilo ("driver": "pymycobot" oppure "firmware")."""
    if profilo.get("driver", "pymycobot" if profilo.get("tipo") == "mecharm" else "firmware") == "pymycobot":
        return DriverMechArm(porta)
    return DriverFirmware(porta, profilo, collegamento)


# ============================================================ comunicazione col firmware
class _Collegamento:
    """Seriale USB o TCP (ESP32 in Wi-Fi). Righe di testo terminate da \\n."""

    def __init__(self, porta, baud=115200):
        self.tcp = None
        self.ser = None
        if porta.startswith("tcp://") or porta.count(".") == 3:
            host = porta.replace("tcp://", "")
            host, _, p = host.partition(":")
            self.tcp = socket.create_connection((host, int(p or 3333)), timeout=3)
            self.tcp.settimeout(0.5)
            self._buf = b""
        else:
            import serial
            self.ser = serial.Serial(porta, baud, timeout=0.5)
            time.sleep(2.0)        # Uno/Mega/Nano si riavviano all'apertura della porta
            self.ser.reset_input_buffer()

    def reset_input_buffer(self):
        if self.ser:
            self.ser.reset_input_buffer()
        else:
            self._buf = b""

    def scrivi(self, riga):
        dati = (riga + "\n").encode("ascii")
        if self.ser:
            self.ser.write(dati)
        else:
            self.tcp.sendall(dati)

    def leggi_riga(self, timeout=0.6):
        if self.ser:
            self.ser.timeout = timeout
            return self.ser.readline().decode("ascii", "replace").strip()
        t0 = time.time()
        while b"\n" not in self._buf and time.time() - t0 < timeout:
            try:
                d = self.tcp.recv(256)
                if not d:
                    break
                self._buf += d
            except socket.timeout:
                pass
        riga, _, self._buf = self._buf.partition(b"\n")
        return riga.decode("ascii", "replace").strip()

    def close(self):
        try:
            (self.ser or self.tcp).close()
        except Exception:
            pass


class DriverFirmware(RobotBase):
    """Braccia con firmware RoboArm (PCA9685, TinkerKit Braccio, MaxArm): stessi comandi di pymycobot.

    I servo hobby non dicono dove sono: get_angles() restituisce la posizione comandata, stimata nel tempo
    in base alla velocita' (la scheda muove i servo con un profilo morbido della durata indicata).
    """

    def __init__(self, porta, profilo, collegamento=None):
        self.p = completa_profilo(copy.deepcopy(profilo))
        self.lock = threading.Lock()
        self.link = collegamento or _Collegamento(porta)
        self._serial_port = self.link
        self.versione = self._chiedi("V") or "?"
        if not self.versione.startswith("MECHARM-"):
            raise IOError(f"La scheda su {porta} non risponde col firmware mecharm_pca9685 (risposta: {self.versione!r}).\n"
                          "Carica mecharm_pca9685.ino con l'IDE Arduino e controlla la velocità 115200.")
        self._chiedi(f"F {int(self.p.get('frequenza', 50))}")
        self.da = [0.0] * 6
        self.a = [0.0] * 6
        self.t0, self.durata = 0.0, 0.0
        self.pinza = 50
        self.alimentato = False

    # ------------------------------------------------------------ conversioni
    def _angolo_servo(self, j, q):
        s = self.p["servo"][j]
        return sum(q[k] for k in s["somma"]) if s.get("somma") else q[j]

    def gradi_a_us(self, j, gradi_modello):
        s = self.p["servo"][j]
        servo_deg = s["zero"] + s["verso"] * gradi_modello
        servo_deg = max(0.0, min(float(s["gradi"]), servo_deg))
        return int(round(s["us_min"] + (s["us_max"] - s["us_min"]) * servo_deg / float(s["gradi"])))

    def _chiedi(self, cmd, attese=1):
        with self.lock:
            self.link.reset_input_buffer()
            self.link.scrivi(cmd)
            risposta = ""
            for _ in range(attese + 2):
                r = self.link.leggi_riga()
                if r and not r.startswith("#"):
                    risposta = r
                    break
            return risposta

    def _invia(self, cmd):
        with self.lock:
            self.link.scrivi(cmd)

    # ------------------------------------------------------------ movimenti
    def _attuale(self):
        if self.durata <= 0:
            return list(self.a)
        t = min(1.0, (time.time() - self.t0) / self.durata)
        s = t * t * (3 - 2 * t)      # stesso profilo morbido del firmware
        return [x + (y - x) * s for x, y in zip(self.da, self.a)]

    def send_angles(self, angoli, velocita=50, _async=False):
        q = [max(lo, min(hi, float(a))) for a, (lo, hi) in zip(angoli, mcore.LIMITI)]
        ora = self._attuale()
        gps = max(5.0, float(self.p.get("vel_max", 90)) * max(1, min(100, int(velocita))) / 100.0)
        dur = max(0.04, max(abs(x - y) for x, y in zip(q, ora)) / gps)
        if _async:                       # punti fitti di un percorso: niente rampa, il passo e' gia' piccolo
            dur = max(0.03, dur)
        if mcore.LIMITE_SOMMA_23:
            lo, hi = mcore.LIMITE_SOMMA_23
            q[2] = max(lo - q[1], min(hi - q[1], q[2]))
        if not self.alimentato and self.p.get("avvio_s"):
            dur += float(self.p["avvio_s"])       # accensione morbida dello shield prima del primo movimento
        parti = [f"{s['canale']}:{self.gradi_a_us(j, self._angolo_servo(j, q))}"
                 for j, s in enumerate(self.p["servo"]) if s["canale"] >= 0]
        self._invia(f"M {int(dur * 1000)} " + " ".join(parti))
        self.da, self.a, self.t0, self.durata = ora, q, time.time(), dur
        self.alimentato = True
        return 1

    def send_angle(self, giunto, gradi, velocita=50):
        q = self._attuale()
        q[int(giunto) - 1] = float(gradi)
        return self.send_angles(q, velocita)

    def get_angles(self):
        q = self._attuale()
        if self.p.get("retroazione"):
            letti = self._leggi_posizioni()
            if letti:
                q = letti
        return [round(x, 2) for x in q]

    def _leggi_posizioni(self):
        """Servo bus: legge le posizioni vere e le converte in angoli del modello."""
        r = self._chiedi("P").split()
        if len(r) < 2 or r[0] != "P":
            return None
        try:
            valori = {int(k): float(v) for k, v in (x.split(":") for x in r[1:])}
        except ValueError:
            return None
        q = list(self._attuale())
        servo_deg = {}
        for j, s in enumerate(self.p["servo"]):
            v = valori.get(s["canale"])
            if v is None or v < 0:
                continue
            servo_deg[j] = (v - s["us_min"]) * s["gradi"] / float(s["us_max"] - s["us_min"])
        for j in sorted(servo_deg):           # prima i giunti semplici, poi quelli che sommano
            s = self.p["servo"][j]
            a = (servo_deg[j] - s["zero"]) / s["verso"]
            if s.get("somma"):
                a -= sum(q[k] for k in s["somma"] if k != j)
            q[j] = a
        if mcore.ACCOPPIAMENTO_J5 is not None:
            q[4] = mcore.ACCOPPIAMENTO_J5 - q[1] - q[2]
        return q

    def is_moving(self):
        return 1 if self.durata > 0 and time.time() - self.t0 < self.durata else 0

    def stop(self):
        q = self._attuale()
        self._invia("S")
        self.da = self.a = q
        self.durata = 0.0
        return 1

    # coordinate come il firmware del mechArm: x y z (mm) rx ry rz (gradi) della flangia
    def get_coords(self):
        P, R = mcore.posa_tcp(self._attuale(), 0)
        rx, ry, rz = mcore.rpy_da_rot(R)
        return [round(P[0] * 1000, 1), round(P[1] * 1000, 1), round(P[2] * 1000, 1), round(rx, 1), round(ry, 1), round(rz, 1)]

    def send_coords(self, coords, velocita=50, modo=0, _async=False):
        P = [c / 1000.0 for c in coords[:3]]
        R = mcore.rot_da_rpy(*coords[3:6])
        q, ok = mcore.ik_posa(self._attuale(), P, R, 0)
        if not ok:
            return -1
        return self.send_angles(q, velocita, _async)

    # ------------------------------------------------------------ pinza, I/O, servi
    def set_gripper_value(self, valore, velocita=50, tipo=None):
        pz = self.p["pinza"]
        if pz.get("canale", -1) < 0:
            return -1
        v = max(0, min(100, int(valore)))
        us = int(pz["us_chiusa"] + (pz["us_aperta"] - pz["us_chiusa"]) * v / 100.0)
        dur = 0.1 + 0.8 * (100 - max(1, min(100, int(velocita)))) / 100.0
        self._invia(f"M {int(dur * 1000)} {pz['canale']}:{us}")
        self.pinza = v
        return 1

    def set_gripper_state(self, stato, velocita=50, tipo=None):
        return self.set_gripper_value(100 if int(stato) == 0 else 0, velocita)

    def get_gripper_value(self, tipo=None):
        return self.pinza

    def set_basic_output(self, pin, valore):
        self._invia(f"O {int(pin)} {int(valore)}")
        return 1

    set_digital_output = set_basic_output

    def get_basic_input(self, pin):
        r = self._chiedi(f"I {int(pin)}")
        try:
            return int(r.split()[-1])
        except (ValueError, IndexError):
            return -1

    get_digital_input = get_basic_input

    def release_all_servos(self):
        self._invia("R")
        self.alimentato = False
        return 1

    def power_on(self):
        if self.p.get("retroazione"):
            letti = self._leggi_posizioni()      # riparte da dove l'hai lasciato con le mani
            if letti:
                self.da = self.a = letti
                self.durata = 0.0
            self._invia("L")
        self.send_angles(self._attuale(), 30)
        return 1

    focus_all_servos = power_on

    def is_power_on(self):
        return 1 if self.alimentato else 0

    def get_system_version(self):
        return self.versione

    # comandi del mechArm che qui non esistono: risposte neutre
    def _per_giunto(self, cmd, scala=1.0):
        if not self.p.get("retroazione"):
            return None
        r = self._chiedi(cmd).split()
        if len(r) < 2 or r[0] != cmd:
            return None
        valori = {}
        for x in r[1:]:
            k, _, v = x.partition(":")
            try:
                valori[int(k)] = round(float(v) * scala, 1)
            except ValueError:
                pass
        return [valori.get(s["canale"]) if s["canale"] in valori else None for s in self.p["servo"]]

    def get_servo_temps(self):
        return self._per_giunto("T")

    def get_servo_voltages(self):
        return self._per_giunto("U", 0.001)

    def get_servo_status(self):
        return None

    def get_error_information(self):
        return 0

    def set_color(self, *a):
        return 1

    def set_fresh_mode(self, *a):
        return 1

    def __getattr__(self, nome):          # qualsiasi altro comando pymycobot: nessun effetto
        if nome.startswith("_"):
            raise AttributeError(nome)
        return lambda *a, **k: None

    def close(self):
        self.link.close()


BraccioPCA9685 = DriverFirmware   # nome usato dalle versioni precedenti


# ============================================================ firmware simulato (per le prove senza scheda)
class FirmwareFinto:
    """Si comporta come mecharm_pca9685.ino: utile per provare il collegamento senza hardware."""

    def __init__(self):
        self.us = {}
        self.uscite = {}
        self.ingressi = {}
        self.righe = []
        self.comandi = []

    def reset_input_buffer(self):
        self.righe.clear()

    def scrivi(self, riga):
        self.comandi.append(riga)
        p = riga.split()
        c = p[0]
        if c == "V":
            self.righe.append("MECHARM-PCA 1.0 finto")
        elif c == "F":
            self.righe.append("OK")
        elif c == "M":
            for x in p[2:]:
                ch, us = x.split(":")
                self.us[int(ch)] = int(us)
        elif c == "O":
            self.uscite[int(p[1])] = int(p[2])
        elif c == "I":
            self.righe.append(f"I {p[1]} {self.ingressi.get(int(p[1]), 0)}")
        elif c == "R":
            self.us.clear()
        elif c == "P":
            self.righe.append("P " + " ".join(f"{k}:{v}" for k, v in sorted(self.us.items()) if k in (1, 2, 3)))
        elif c == "T":
            self.righe.append("T 1:41 2:44 3:39")
        elif c == "U":
            self.righe.append("U 1:11800 2:11750 3:11790")

    def leggi_riga(self, timeout=0.6):
        return self.righe.pop(0) if self.righe else ""

    def close(self):
        pass
