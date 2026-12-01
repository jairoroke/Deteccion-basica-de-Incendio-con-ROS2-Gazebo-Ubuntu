"""Parámetros que se pueden cambiar con `ros2 param set` mientras corre un nodo.

No depende de ROS: los nodos lo usan en su callback de parámetros y se prueba
por separado. Un nodo declara qué parámetros acepta en vivo y su intervalo; los
demás se fijan al arrancar y un cambio se rechaza con la razón, que `ros2 param
set` muestra en la terminal.
"""


def revisar(cambios, permitidos):
    """Razón para rechazar los cambios, o '' si todos son válidos.

    cambios: {nombre: valor nuevo}; permitidos: {nombre: (mínimo, máximo)}.
    """
    for nombre, valor in cambios.items():
        if nombre not in permitidos:
            return f"'{nombre}' solo se lee al arrancar el nodo: cámbialo al lanzar la simulación"
        lo, hi = permitidos[nombre]
        if not lo <= valor <= hi:
            return f"'{nombre}' debe estar entre {lo} y {hi}"
    return ''


def umbrales(confianza, confianza_fuego=0.0, confianza_humo=0.0):
    """Umbral de cada clase: el de la clase si es mayor que cero; si no, el general."""
    return {'fuego': confianza_fuego or confianza, 'humo': confianza_humo or confianza}
