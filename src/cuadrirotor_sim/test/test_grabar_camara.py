"""Conversión de sensor_msgs/Image a RGB en scripts/grabar_camara.py."""
import importlib.util
import os

import numpy as np

_RUTA = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'grabar_camara.py')
_spec = importlib.util.spec_from_file_location('grabar_camara', _RUTA)
grabar_camara = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(grabar_camara)


def test_rgb8_queda_igual():
    img = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    out = grabar_camara.a_rgb(2, 3, 'rgb8', img.tobytes())
    assert out.shape == (2, 3, 3)
    assert np.array_equal(out, img)


def test_bgr8_se_invierte():
    img = np.zeros((1, 2, 3), np.uint8)
    img[..., 0] = 255   # azul en BGR
    out = grabar_camara.a_rgb(1, 2, 'bgr8', img.tobytes())
    assert out[0, 0].tolist() == [0, 0, 255]


def test_rgba8_descarta_alfa():
    img = np.full((1, 1, 4), 7, np.uint8)
    out = grabar_camara.a_rgb(1, 1, 'rgba8', img.tobytes())
    assert out.shape == (1, 1, 3)
