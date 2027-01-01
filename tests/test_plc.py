"""Server Modbus TCP verso il PLC."""
import time

from roboarm import plc


def test_modbus_stato_registri_e_comandi():
    srv = plc.ServerModbus(15123, "127.0.0.1")
    eventi = []
    srv.su_scrittura = lambda tipo, ind, val: eventi.append((tipo, ind, list(val)))
    srv.avvia()
    try:
        srv.imposta_stato(pronto=True, simulazione=True)
        srv.imposta_registri(passo=3, cicli=7, angoli=[10, -20.5, 0, 0, 0, 0], punta_mm=[150, 0, 80])
        cl = plc.ClienteModbus("127.0.0.1", 15123)
        assert cl.leggi_discrete(0, 5)[:5] == [1, 0, 0, 0, 1]
        reg = cl.leggi_input(0, 4)
        assert reg[:3] == [3, 7, 100]
        cl.scrivi_coil(0, 1)
        time.sleep(0.2)
        assert ("coil", 0, [1]) in eventi
        cl.chiudi()
    finally:
        srv.ferma()
