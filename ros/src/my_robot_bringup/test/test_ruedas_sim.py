"""Pruebas de las cuentas de los encoders simulados (scripts/ruedas_sim.py). Sin Gazebo."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from ruedas_sim import a_rpm, velocidad_de_cada_lado  # noqa: E402


def test_derecho_las_dos_ruedas_igual():
    assert velocidad_de_cada_lado(0.12, 0.0, 0.21) == (0.12, 0.12)


def test_girando_a_la_izquierda_la_derecha_va_mas_rapido():
    izquierda, derecha = velocidad_de_cada_lado(0.0, 1.0, 0.21)
    assert math.isclose(izquierda, -0.105) and math.isclose(derecha, 0.105)


def test_vuelve_a_dar_el_mismo_giro_que_calcula_el_mover():
    # El mover (angulo_por_encoders) hace (der - izq) / separacion: tiene que dar w otra vez
    izquierda, derecha = velocidad_de_cada_lado(0.05, 0.4, 0.21)
    assert math.isclose((derecha - izquierda) / 0.21, 0.4)
    assert math.isclose((izquierda + derecha) / 2, 0.05)


def test_rpm():
    # Rueda de 6,5 cm de diametro: una vuelta son ~20,4 cm. A 0,204 m/s, ~60 rpm
    assert math.isclose(a_rpm(2 * math.pi * 0.0325, 0.0325), 60.0)
