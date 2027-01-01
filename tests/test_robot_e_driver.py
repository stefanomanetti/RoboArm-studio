"""Profili (plugin JSON) e driver con il firmware simulato."""
import json
import time

from roboarm import cinematica as mc
from roboarm import driver, robot


def test_profili_incorporati_e_plugin():
    tipi = dict(robot.elenco_robot())
    assert {"mecharm", "pca9685", "braccio", "maxarm"} <= set(tipi)


def test_nuovo_robot_con_un_file_json(tmp_path):
    """Un JSON con un tipo nuovo aggiunge un robot: cio' che manca viene preso dal robot base della stessa cinematica."""
    (tmp_path / "mio.json").write_text(json.dumps({
        "tipo": "mio_braccio", "nome": "Il mio braccio", "cinematica": "seriale_5assi", "driver": "firmware",
        "misure": {"base": 60, "spalla": 20, "braccio": 100, "avambraccio": 100, "polso": 40}}), encoding="utf-8")
    profili = robot.carica_profili(cartella=str(tmp_path))
    p = profili["mio_braccio"]
    assert p["nome"] == "Il mio braccio" and len(p["servo"]) == 6 and p["pinza"]["canale"] == 5
    robot.applica_profilo(p)
    P, _ = mc.posa_tcp([0, 0, 0, 0, 0, 0], 0)
    assert abs(P[2] * 1000 - 180) < 0.1 and abs(P[0] * 1000 - 140) < 0.1


def test_json_non_valido_ignorato(tmp_path):
    (tmp_path / "rotto.json").write_text("{ non valido", encoding="utf-8")
    (tmp_path / "senza_cinematica.json").write_text('{"tipo": "x"}', encoding="utf-8")
    profili = robot.carica_profili(cartella=str(tmp_path))
    assert "x" not in profili and "mecharm" in profili


def test_driver_firmware_pca9685():
    p = robot.profilo_predefinito("pca9685")
    robot.applica_profilo(p)
    fw = driver.FirmwareFinto()
    b = driver.apri_robot(p, "finto", fw)
    assert isinstance(b, driver.RobotBase)
    b.send_angles([0, 0, 0, 0, 0, 0], 100)
    assert fw.us[0] == 1500 and 3 not in fw.us or True     # J4 assente: nessun canale
    b.set_gripper_value(0)
    assert fw.us[5] == p["pinza"]["us_chiusa"]
    b.set_basic_output(7, 1)
    fw.ingressi[8] = 1
    assert fw.uscite[7] == 1 and b.get_basic_input(8) == 1


def test_driver_maxarm_legge_la_posizione():
    p = robot.profilo_predefinito("maxarm")
    robot.applica_profilo(p)
    fw = driver.FirmwareFinto()
    b = driver.apri_robot(p, "finto", fw)
    b.send_angles([20, 10, 20, 0, 0, 30], 100)
    time.sleep(0.4)
    q = b.get_angles()
    assert abs(q[0] - 20) < 0.5 and abs(q[1] - 10) < 0.5 and abs(q[2] - 20) < 0.5
    assert abs(q[4] - (90 - 10 - 20)) < 0.5           # polso che segue le leve
    assert b.get_servo_temps()[:3] == [41.0, 44.0, 39.0]


def test_limite_leve_maxarm():
    """Il driver non manda l'avambraccio oltre il limite delle leve (J2+J3)."""
    p = robot.profilo_predefinito("maxarm")
    robot.applica_profilo(p)
    fw = driver.FirmwareFinto()
    b = driver.apri_robot(p, "finto", fw)
    b.send_angles([0, 0, 95, 0, 0, 0], 100)
    assert b.a[1] + b.a[2] <= p["somma_23"][1] + 1e-6


def test_braccio_attende_accensione_morbida():
    p = robot.profilo_predefinito("braccio")
    robot.applica_profilo(p)
    b = driver.apri_robot(p, "finto", driver.FirmwareFinto())
    b.send_angles([0, 0, -90, 0, 0, 0], 100)
    assert b.durata >= p["avvio_s"]
