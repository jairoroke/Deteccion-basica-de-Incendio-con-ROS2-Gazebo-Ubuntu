"""La vista de scripts/seguir_dron.py queda detrás del dron y mira al punto pedido."""
import importlib.util
import math
import os

import numpy as np

_RUTA = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'seguir_dron.py')
_spec = importlib.util.spec_from_file_location('seguir_dron', _RUTA)
seguir_dron = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(seguir_dron)


def _girar(q, v):
    """Aplica el cuaternión (x, y, z, w) al vector v."""
    x, y, z, w = q
    u = np.array([x, y, z])
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


def test_vista_mira_al_punto():
    atras, mira = np.array([-2.8, -1.1, 1.3]), np.array([2.0, 0.0, -0.9])
    for psi in (0.0, 1.0, -2.5):
        p = np.array([3.0, -4.0, 15.0])
        C, q = seguir_dron.pose_camara(p, psi, atras, mira)
        assert math.isclose(np.linalg.norm(q), 1.0, rel_tol=1e-9)
        c, s = math.cos(psi), math.sin(psi)
        Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        objetivo = p + Rz @ mira
        assert np.allclose(C, p + Rz @ atras)
        d = (objetivo - C) / np.linalg.norm(objetivo - C)
        assert np.allclose(_girar(q, np.array([1.0, 0.0, 0.0])), d, atol=1e-9)
