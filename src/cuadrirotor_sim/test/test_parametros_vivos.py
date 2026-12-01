"""Qué parámetros acepta en vivo un nodo y con qué valores."""
from cuadrirotor_sim.parametros_vivos import revisar, umbrales

PERMITIDOS = {'confianza': (0.0, 1.0), 'confirmar': (1, 100)}


def test_cambios_validos():
    assert revisar({'confianza': 0.8}, PERMITIDOS) == ''
    assert revisar({'confianza': 0.0, 'confirmar': 5}, PERMITIDOS) == ''


def test_fuera_de_intervalo():
    assert 'entre 0.0 y 1.0' in revisar({'confianza': 1.5}, PERMITIDOS)
    assert 'entre 1 y 100' in revisar({'confirmar': 0}, PERMITIDOS)


def test_parametro_que_solo_se_lee_al_arrancar():
    razon = revisar({'modelo': 'otro.pt'}, PERMITIDOS)
    assert "'modelo'" in razon and 'al arrancar' in razon


def test_umbrales_por_clase():
    assert umbrales(0.35) == {'fuego': 0.35, 'humo': 0.35}
    assert umbrales(0.35, confianza_fuego=0.6) == {'fuego': 0.6, 'humo': 0.35}
    assert umbrales(0.5, 0.0, 0.7) == {'fuego': 0.5, 'humo': 0.7}
