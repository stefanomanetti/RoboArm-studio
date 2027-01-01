"""Motore cinematico: valori noti, andata e ritorno della cinematica inversa, traiettorie."""
import math

import pytest

from roboarm import cinematica as mc
from roboarm import robot

GIU = mc.rot_da_rpy(180, 0, 0)


def mm(P):
    return [v * 1000 for v in P]


def test_mecharm_posa_zero():
    """Punta a 0° come nel modello URDF di Elephant Robotics (misurato sul braccio vero)."""
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    p = mc.cinematica([0] * 6)[-1]
    assert abs(p[0] - 0.198) < 0.005 and abs(p[2] - 0.243) < 0.005


def test_maxarm_home_come_firmware_hiwonder():
    """Con i giunti a zero la punta e' dove la mette il calcolo del firmware Hiwonder: (L1+L3+L4, L0+L2)."""
    robot.applica_profilo(robot.profilo_predefinito("maxarm"))
    P, R = mc.posa_tcp([0] * 6, 0)
    assert math.isclose(P[0] * 1000, 8.14 + 138.0 + 16.8, abs_tol=0.05)
    assert math.isclose(P[2] * 1000, 84.4 + 128.4, abs_tol=0.05)
    assert math.isclose(R[2][2], -1.0, abs_tol=1e-9), "la ventosa deve puntare in basso"


def test_maxarm_ventosa_sempre_verticale():
    robot.applica_profilo(robot.profilo_predefinito("maxarm"))
    for q in ([0, 20, 10, 0, 0, 0], [30, -30, 40, 0, 0, 10], [-50, 40, 30, 0, 0, -20]):
        _, R = mc.posa_tcp(q, 45)
        assert math.isclose(R[2][2], -1.0, abs_tol=1e-9)


def test_braccio_altezza_massima():
    """TinkerKit Braccio dritto in alto: ~51 cm (scheda tecnica: 52 cm)."""
    robot.applica_profilo(robot.profilo_predefinito("braccio"))
    P, _ = mc.posa_tcp([0, 0, -90, 0, 0, 0], 130)
    assert 490 < P[2] * 1000 < 530


def test_ik_andata_e_ritorno(profilo):
    """Da una posa raggiungibile: cinematica diretta -> inversa -> diretta deve tornare allo stesso punto."""
    tcp = int(profilo.get("tcp", 85))
    pose = {"mecharm": [10, 20, -30, 5, 40, 10], "pca9685": [20, 30, -10, 0, 60, 15],
            "braccio": [15, 40, -60, 0, 60, 10], "maxarm": [20, 25, 20, 0, 0, 15]}[profilo["tipo"]]
    P, R = mc.posa_tcp(pose, tcp)
    seme = [a + 6 if i not in mc.GIUNTI_BLOCCATI else 0 for i, a in enumerate(pose)]
    q, ok = mc.ik_posa(seme, P, R, tcp)
    assert ok
    P2, _ = mc.posa_tcp(q, tcp)
    assert math.dist(mm(P), mm(P2)) < 0.5


def test_limiti_rispettati(profilo):
    P, R = mc.posa_tcp([0, 10, 10, 0, 30, 0] if profilo["tipo"] != "maxarm" else [0, 10, 10, 0, 0, 0], int(profilo.get("tcp", 85)))
    q, _ = mc.ik_posa([0] * 6, P, R, int(profilo.get("tcp", 85)))
    for a, (lo, hi) in zip(q, mc.LIMITI):
        assert lo - 1e-6 <= a <= hi + 1e-6 or (lo == hi == 0)


def test_movel_e_una_retta():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    q0, _ = mc.ik_posa([0, 20, -20, 0, 60, 0], [0.16, -0.05, 0.08], GIU, 85)
    perc, err = mc.pianifica_lineare(q0, [0.16, 0.05, 0.08], GIU, 85)
    assert err is None and len(perc) > 20
    A, B = [0.16, -0.05, 0.08], [0.16, 0.05, 0.08]
    for q in perc:
        P, _ = mc.posa_tcp(q, 85)
        t = (P[1] - A[1]) / (B[1] - A[1])
        atteso = [A[i] + (B[i] - A[i]) * t for i in range(3)]
        assert math.dist(mm(P), mm(atteso)) < 0.5


def test_movec_passa_dal_punto_intermedio():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    q0, _ = mc.ik_posa([0, 20, -20, 0, 60, 0], [0.15, -0.05, 0.08], GIU, 85)
    via = [0.18, 0.0, 0.08]
    perc, err = mc.pianifica_circolare(q0, via, [0.15, 0.05, 0.08], GIU, 85)
    assert err is None
    assert min(math.dist(mm(mc.posa_tcp(q, 85)[0]), mm(via)) for q in perc) < 1.5


def test_collisione_col_tavolo():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    q, _ = mc.ik_posa([0, 30, -30, 0, 60, 0], [0.16, 0.0, 0.005], GIU, 85)
    assert not mc.collisioni(q, 85)
    q2, _ = mc.ik_posa([0, 30, -30, 0, 60, 0], [0.16, 0.0, 0.04], GIU, 85)
    assert not mc.collisioni(q2, 85)
    assert ("utensile", "tavolo") in mc.collisioni([0, 60, -20, 0, 50, 0], 85)    # punta 29 mm sotto il piano


def test_zona_raggiungibile():
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))
    pts = mc.nuvola_raggiungibile(85, n=200)
    assert len(pts) > 50 and all(p[2] > 0 for p in pts)


def test_movimento_graduale_senza_strappi():
    """Partenza e arrivo dolci: velocita' nulla agli estremi, picco non oltre il limite richiesto."""
    perc = mc.percorso_giunti_graduale([0] * 6, [60, 0, 0, 0, 0, 0], 60, 0.04)
    j1 = [0.0] + [q[0] for q in perc]
    v = [(b - a) / 0.04 for a, b in zip(j1, j1[1:])]
    assert v[0] < 5 and v[-1] < 5 and max(v) <= 60 * 1.02
    assert abs(perc[-1][0] - 60) < 1e-9


def test_riparametrizza_mantiene_la_traiettoria():
    perc = [[i, 0, 0, 0, 0, 0] for i in range(51)]
    nuovo, dt = mc.riparametrizza_graduale(perc, 0.04)
    assert nuovo[-1][0] == 50 and len(nuovo) > len(perc)
    assert nuovo[1][0] - nuovo[0][0] < 0.2          # parte piano


def test_portata_dipende_dalle_misure():
    robot.applica_profilo(robot.profilo_predefinito("maxarm"))
    r_max, _ = mc.portata_massima(45)
    robot.applica_profilo(robot.profilo_predefinito("braccio"))
    r_br, z_br = mc.portata_massima(130)
    assert 0.18 < r_max < 0.28 and r_br > r_max and z_br > 0.4
