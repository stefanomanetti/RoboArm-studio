"""Configurazione dei test: rende importabile il pacchetto roboarm e ripristina il mechArm dopo ogni test."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))

from roboarm import robot  # noqa: E402


@pytest.fixture(autouse=True)
def mecharm_dopo():
    yield
    robot.applica_profilo(robot.profilo_predefinito("mecharm"))


@pytest.fixture(params=["mecharm", "pca9685", "braccio", "maxarm"])
def profilo(request):
    p = robot.profilo_predefinito(request.param)
    robot.applica_profilo(p)
    return p
