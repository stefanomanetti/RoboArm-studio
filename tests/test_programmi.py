"""Stazione, esecuzione e verifica dei programmi, codice generato."""
from roboarm import disegno as md
from roboarm import programma as mp
from roboarm import robot
from roboarm import scena as sc


def programma_pick_place(s):
    cubo, cont = s.trova("cubo_rosso"), s.trova("contenitore")
    T = s.frame["Tavolo"]
    loc = lambda pw: [1000 * (pw[i] - T[i][3]) for i in range(3)]  # noqa: E731
    pp, pc = loc(cubo.punto_presa()), loc(cont.punto_presa())
    giu = [180, 0, 0]
    return [mp.normalizza_elemento(e) for e in [
        {"tipo": "posa", "nome": "home", "angoli": [0, 0, 0, 0, 0, 0], "pinza": "apri"},
        {"tipo": "contatore", "nome": "azzera", "contatore": "n", "operazione": "azzera"},
        {"tipo": "etichetta", "nome": "ciclo", "etichetta": "ciclo"},
        {"tipo": "movel", "nome": "sopra", "frame": "Tavolo", "P": [pp[0], pp[1], pp[2] + 40], "R": giu},
        {"tipo": "movel", "nome": "presa", "frame": "Tavolo", "P": [pp[0], pp[1], pp[2] - 5], "R": giu, "pinza": "chiudi"},
        {"tipo": "movel", "nome": "su", "frame": "Tavolo", "P": [pp[0], pp[1], pp[2] + 40], "R": giu},
        {"tipo": "movec", "nome": "arco", "frame": "Tavolo", "via": [pp[0] - 20, pp[1] + 80, pp[2] + 60],
         "P": [pc[0], pc[1], pc[2] + 50], "R": giu},
        {"tipo": "movel", "nome": "posa", "frame": "Tavolo", "P": [pc[0], pc[1], pc[2] + 20], "R": giu, "pinza": "apri"},
        {"tipo": "contatore", "nome": "+1", "contatore": "n", "operazione": "incrementa"},
        {"tipo": "salta", "nome": "ripeti", "destinazione": "ciclo", "condizione": "contatore_minore", "contatore": "n", "limite": 1},
        {"tipo": "posa", "nome": "home", "angoli": [0, 0, 0, 0, 0, 0]},
    ]]


def test_verifica_pick_and_place():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    s = sc.stazione_esempio()
    r = mp.verifica_programma(programma_pick_place(s), [0] * 6, 85, s.frame, 40, s)
    assert not r["errori"] and r["tempo"] > 5
    cubo = r["scena_finale"].trova("cubo_rosso")
    cont = s.trova("contenitore")
    assert abs(cubo.posa[0][3] - cont.posa[0][3]) < 0.01 and abs(cubo.posa[1][3] - cont.posa[1][3]) < 0.01


def test_verifica_trova_il_tavolo():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    s = sc.stazione_esempio()
    bad = [mp.normalizza_elemento({"tipo": "movel", "nome": "giu", "frame": "Tavolo", "P": [0, 0, -30], "R": [180, 0, 0]})]
    r = mp.verifica_programma(bad, [0, 30, -60, 0, 60, 0], 85, s.frame, 40, s)
    assert not r["ok"]


def test_codice_generato_compila(profilo):
    s = sc.stazione_esempio()
    cfg = {"velocita": 30, "lineare": True, "loop": False, "tcp_mm": 85, "frame": s.frame,
           "pinza": {"tipo": "Flessibile (4)", "aperta": 90, "chiusa": 10, "velocita": 70},
           "pompa": {"pin_pompa": 5, "pin_valvola": 2, "attivo_basso": True},
           "profilo_robot": profilo if robot.e_faidate(profilo) else None}
    codice = mp.genera_codice(programma_pick_place(s), "COM3", cfg)
    compile(codice, "generato.py", "exec")
    assert ("DriverFirmware" in codice) == robot.e_faidate(profilo)


def test_stazione_salva_e_ricarica(tmp_path):
    s = sc.stazione_esempio()
    f = tmp_path / "st.json"
    s.salva(str(f))
    s2 = sc.Scena()
    s2.carica(str(f))
    assert [o.nome for o in s2.oggetti] == [o.nome for o in s.oggetti] and "Tavolo" in s2.frame


def test_nastro_sensore_generatore():
    s = sc.stazione_esempio()
    gen = next(c for c in s.componenti if c.tipo == "generatore")
    nastro = next(c for c in s.componenti if c.tipo == "nastro")
    sens = next(c for c in s.componenti if c.tipo == "sensore")
    n0 = len(s.oggetti)
    s.io_uscite[gen.pin_comando] = 1
    s.passo(0.1)
    assert len(s.oggetti) == n0 + 1
    s.io_uscite[nastro.pin_comando] = 1
    for _ in range(200):
        s.passo(0.05)
        if s.io_ingressi.get(sens.pin_uscita):
            break
    assert s.io_ingressi.get(sens.pin_uscita) == 1


def test_disegno_svg_e_testo(tmp_path):
    f = tmp_path / "q.svg"
    f.write_text('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100"><rect x="10" y="10" width="50" height="30"/>'
                 '<circle cx="70" cy="70" r="10"/></svg>', encoding="utf-8")
    tratti = md.leggi_disegno(str(f))
    assert len(tratti) == 2
    x0, y0, x1, y1 = md.ingombro(md.adatta(tratti, 80, 60))
    assert x1 - x0 <= 80.01 and y1 - y0 <= 60.01
    assert md.testo_a_tratti("AB", 10)
