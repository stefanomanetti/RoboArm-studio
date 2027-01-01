"""Modelli 3D parametrici: si costruiscono per ogni robot e seguono le misure del profilo."""
import pytest

from roboarm import robot

pv = pytest.importorskip("pyvista")


@pytest.mark.parametrize("tipo", ["pca9685", "braccio", "maxarm"])
def test_modello_ha_tutti_i_pezzi_con_i_colori(tipo):
    p = robot.profilo_predefinito(tipo)
    robot.applica_profilo(p)
    hd = robot.modello_3d(p)
    for n in ["base", "link1", "link2", "link3", "link4", "link5", "link6"]:
        assert len(hd[n + "_f"]) == len(hd[n + "_rgb"]) > 0


def test_modello_in_scala_con_le_misure():
    p = robot.profilo_predefinito("pca9685")
    lunghezza = lambda hd: hd["link2_v"][:, 1].max() - hd["link2_v"][:, 1].min()  # noqa: E731
    corto = lunghezza(robot.modello_3d(p))
    p["misure"]["braccio"] = 200
    lungo = lunghezza(robot.modello_3d(p))
    assert abs((lungo - corto) - 0.095) < 0.002          # il braccio 3D cresce esattamente di 95 mm
