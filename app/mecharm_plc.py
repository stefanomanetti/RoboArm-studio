"""
Server Modbus TCP minimo per collegare un PLC al pannello mechArm (solo libreria standard).

Il PLC fa da CLIENT (es. Siemens S7-1200 con MB_CLIENT, Schneider, Codesys, Arduino Ethernet)
e il pannello da SERVER sulla porta 502 (o un'altra, es. 1502, se 502 richiede permessi).

Mappa dei registri (indirizzi da 0):
  Coils (il PLC scrive, funzioni 1/5/15)
    0  START      fronte di salita: avvia il programma
    1  STOP       fronte di salita: ferma tutto
    2  HOME       fronte di salita: porta il braccio in posizione zero
    3  RESET_CICLI
    8..15  bit liberi usati dalle istruzioni "attendi PLC bit N" del programma
  Discrete inputs (il PLC legge, funzione 2)
    0  PRONTO (connesso e fermo)   1  IN_ESECUZIONE   2  FINE_CICLO (impulso 1 s)
    3  ERRORE / PROTEZIONE         4  SIMULAZIONE
    8..15  bit impostati dalle istruzioni "imposta PLC bit N" del programma
  Holding registers (il PLC scrive, funzioni 3/6/16)
    0  velocita' % (0 = non cambiare)
  Input registers (il PLC legge, funzione 4)
    0  passo corrente (1..n, 0 = fermo)   1  cicli completati
    2..7  angoli dei giunti in decimi di grado (con segno, complemento a 2)
    8..10 posizione della punta X, Y, Z in decimi di mm (con segno)
"""
import socket
import struct
import threading

N = 64


class ServerModbus:
    def __init__(self, porta=502, indirizzo="0.0.0.0"):
        self.porta, self.indirizzo = porta, indirizzo
        self.coils = [0] * N
        self.discrete = [0] * N
        self.holding = [0] * N
        self.input_reg = [0] * N
        self.lock = threading.Lock()
        self._sock = None
        self._attivo = False
        self.client_connessi = 0
        self.ultimo_errore = ""
        self.su_scrittura = None        # callback(tipo, indirizzo, valori) quando il PLC scrive

    # ------------------------------------------------------------ avvio/arresto
    def avvia(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.indirizzo, self.porta))
        self._sock.listen(4)
        self._sock.settimeout(0.5)
        self._attivo = True
        threading.Thread(target=self._accetta, daemon=True).start()

    def ferma(self):
        self._attivo = False
        try:
            self._sock.close()
        except Exception:
            pass

    @property
    def attivo(self):
        return self._attivo

    # ------------------------------------------------------------ rete
    def _accetta(self):
        while self._attivo:
            try:
                c, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._servi, args=(c,), daemon=True).start()

    def _ricevi(self, c, n):
        dati = b""
        while len(dati) < n:
            parte = c.recv(n - len(dati))
            if not parte:
                raise ConnectionError
            dati += parte
        return dati

    def _servi(self, c):
        self.client_connessi += 1
        c.settimeout(30)
        try:
            while self._attivo:
                testa = self._ricevi(c, 7)
                tid, pid, lung, unita = struct.unpack(">HHHB", testa)
                pdu = self._ricevi(c, lung - 1)
                risposta = self._elabora(pdu)
                c.sendall(struct.pack(">HHHB", tid, pid, len(risposta) + 1, unita) + risposta)
        except (ConnectionError, socket.timeout, OSError):
            pass
        finally:
            self.client_connessi -= 1
            try:
                c.close()
            except Exception:
                pass

    # ------------------------------------------------------------ protocollo
    @staticmethod
    def _bit_in_byte(bits):
        out = bytearray((len(bits) + 7) // 8)
        for i, b in enumerate(bits):
            if b:
                out[i // 8] |= 1 << (i % 8)
        return bytes(out)

    def _errore(self, fc, codice):
        return bytes([fc | 0x80, codice])

    def _elabora(self, pdu):
        fc = pdu[0]
        try:
            with self.lock:
                if fc in (1, 2):
                    ind, q = struct.unpack(">HH", pdu[1:5])
                    sorg = self.coils if fc == 1 else self.discrete
                    if ind + q > N or q == 0:
                        return self._errore(fc, 2)
                    b = self._bit_in_byte(sorg[ind:ind + q])
                    return bytes([fc, len(b)]) + b
                if fc in (3, 4):
                    ind, q = struct.unpack(">HH", pdu[1:5])
                    sorg = self.holding if fc == 3 else self.input_reg
                    if ind + q > N or q == 0:
                        return self._errore(fc, 2)
                    return bytes([fc, 2 * q]) + b"".join(struct.pack(">H", v & 0xFFFF) for v in sorg[ind:ind + q])
                if fc == 5:
                    ind, val = struct.unpack(">HH", pdu[1:5])
                    if ind >= N:
                        return self._errore(fc, 2)
                    self.coils[ind] = 1 if val == 0xFF00 else 0
                    scritto = ("coil", ind, [self.coils[ind]])
                    risp = pdu[:5]
                elif fc == 6:
                    ind, val = struct.unpack(">HH", pdu[1:5])
                    if ind >= N:
                        return self._errore(fc, 2)
                    self.holding[ind] = val
                    scritto = ("holding", ind, [val])
                    risp = pdu[:5]
                elif fc == 15:
                    ind, q, nb = struct.unpack(">HHB", pdu[1:6])
                    if ind + q > N:
                        return self._errore(fc, 2)
                    dati = pdu[6:6 + nb]
                    for i in range(q):
                        self.coils[ind + i] = (dati[i // 8] >> (i % 8)) & 1
                    scritto = ("coil", ind, self.coils[ind:ind + q])
                    risp = pdu[:5]
                elif fc == 16:
                    ind, q, nb = struct.unpack(">HHB", pdu[1:6])
                    if ind + q > N:
                        return self._errore(fc, 2)
                    for i in range(q):
                        self.holding[ind + i] = struct.unpack(">H", pdu[6 + 2 * i:8 + 2 * i])[0]
                    scritto = ("holding", ind, self.holding[ind:ind + q])
                    risp = pdu[:5]
                else:
                    return self._errore(fc, 1)
        except (struct.error, IndexError):
            return self._errore(fc, 3)
        if self.su_scrittura:
            try:
                self.su_scrittura(*scritto)
            except Exception as e:
                self.ultimo_errore = str(e)
        return risp

    # ------------------------------------------------------------ comodita' per il pannello
    def imposta_stato(self, pronto=None, in_esecuzione=None, fine_ciclo=None, errore=None, simulazione=None):
        with self.lock:
            for i, v in enumerate((pronto, in_esecuzione, fine_ciclo, errore, simulazione)):
                if v is not None:
                    self.discrete[i] = 1 if v else 0

    def imposta_registri(self, passo=None, cicli=None, angoli=None, punta_mm=None):
        s16 = lambda v: int(round(v)) & 0xFFFF
        with self.lock:
            if passo is not None:
                self.input_reg[0] = s16(passo)
            if cicli is not None:
                self.input_reg[1] = s16(cicli)
            if angoli:
                for i, a in enumerate(angoli[:6]):
                    self.input_reg[2 + i] = s16(a * 10)
            if punta_mm:
                for i, v in enumerate(punta_mm[:3]):
                    self.input_reg[8 + i] = s16(v * 10)


class ClienteModbus:
    """Client minimo per provare il server (e per leggere un PLC che fa da server)."""

    def __init__(self, host, porta=502, timeout=2.0):
        self.s = socket.create_connection((host, porta), timeout=timeout)
        self.tid = 0

    def _richiesta(self, pdu):
        self.tid = (self.tid + 1) & 0xFFFF
        self.s.sendall(struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, 1) + pdu)
        testa = self.s.recv(7)
        lung = struct.unpack(">HHHB", testa)[2]
        dati = b""
        while len(dati) < lung - 1:
            dati += self.s.recv(lung - 1 - len(dati))
        if dati[0] & 0x80:
            raise IOError(f"eccezione Modbus {dati[1]}")
        return dati

    def scrivi_coil(self, ind, val):
        self._richiesta(struct.pack(">BHH", 5, ind, 0xFF00 if val else 0))

    def leggi_discrete(self, ind, q):
        d = self._richiesta(struct.pack(">BHH", 2, ind, q))
        return [(d[2 + i // 8] >> (i % 8)) & 1 for i in range(q)]

    def leggi_input(self, ind, q):
        d = self._richiesta(struct.pack(">BHH", 4, ind, q))
        return [struct.unpack(">h", d[2 + 2 * i:4 + 2 * i])[0] for i in range(q)]

    def scrivi_holding(self, ind, val):
        self._richiesta(struct.pack(">BHH", 6, ind, val & 0xFFFF))

    def chiudi(self):
        self.s.close()
