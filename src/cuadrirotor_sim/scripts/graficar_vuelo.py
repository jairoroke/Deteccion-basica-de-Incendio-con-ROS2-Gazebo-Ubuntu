#!/usr/bin/env python3
"""Grafica un vuelo grabado con ros2 bag: la altura en el tiempo y la ruta vista desde arriba.

Primero se graba el vuelo, con la simulación corriendo, en otra terminal:
    ros2 bag record -o vuelo1 --topics /cuadrirotor/odometria /cuadrirotor/foco_estimado
(Ctrl+C al terminar). Después, sin simulación:
    ~/.venvs/yolo/bin/python scripts/graficar_vuelo.py vuelo1
Guarda vuelo1.png junto a la carpeta del bag (o donde diga --salida).
"""
import argparse
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

FOCO_REAL = (8.0, 5.0)   # foco de incendio del mundo 'incendio' [m]


def leer(bag, topicos):
    """Mensajes de los tópicos pedidos: {tópico: [mensaje, ...]} en el orden en que se grabaron."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    lector = rosbag2_py.SequentialReader()
    lector.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions('', ''))
    tipos = {t.name: t.type for t in lector.get_all_topics_and_types()}
    datos = {t: [] for t in topicos}
    lector.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topicos if t in tipos]))
    while lector.has_next():
        topico, crudo, _ = lector.read_next()
        datos[topico].append(deserialize_message(crudo, get_message(tipos[topico])))
    return datos


def segundos(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='carpeta del bag (la que creó ros2 bag record -o)')
    ap.add_argument('--salida', help='imagen a guardar (por omisión <bag>.png)')
    ap.add_argument('--eje', choices=['x', 'y', 'z'], default='z',
                    help='coordenada que se grafica contra el tiempo (por omisión la altura z)')
    a = ap.parse_args()

    datos = leer(a.bag, ['/cuadrirotor/odometria', '/cuadrirotor/foco_estimado'])
    odom = datos['/cuadrirotor/odometria'][::10]   # la odometría llega a cientos por segundo
    if not odom:
        raise SystemExit(f'El bag {a.bag} no tiene /cuadrirotor/odometria')
    t0 = segundos(odom[0].header.stamp)
    t = [segundos(m.header.stamp) - t0 for m in odom]
    x = [m.pose.pose.position.x for m in odom]
    y = [m.pose.pose.position.y for m in odom]
    z = [m.pose.pose.position.z for m in odom]
    focos = datos['/cuadrirotor/foco_estimado']

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5), gridspec_kw={'width_ratios': [1.3, 1]})
    serie = {'x': x, 'y': y, 'z': z}[a.eje]
    ax1.plot(t, serie, color='tab:blue')
    ax1.set_xlabel('tiempo simulado [s]')
    ax1.set_ylabel('altura z [m]' if a.eje == 'z' else f'posición {a.eje} [m]')
    ax1.set_title('Altura del dron' if a.eje == 'z' else f'Posición {a.eje} del dron')
    ax1.grid(alpha=0.3)

    ax2.plot(x, y, color='tab:blue', label='ruta del dron')
    ax2.plot(x[0], y[0], 'o', color='tab:blue', label='inicio')
    ax2.plot(*FOCO_REAL, 'x', color='tab:red', markersize=12, mew=3, label=f'foco real {FOCO_REAL}')
    if focos:
        f = focos[-1].point
        ax2.plot(f.x, f.y, '+', color='black', markersize=14, mew=2, label=f'foco estimado ({f.x:.1f}, {f.y:.1f})')
    ax2.set_xlabel('x [m]')
    ax2.set_ylabel('y [m]')
    ax2.set_title('Ruta vista desde arriba')
    ax2.set_aspect('equal', adjustable='datalim')
    ax2.grid(alpha=0.3)
    ax2.legend(loc='upper left', fontsize=9)

    fig.tight_layout()
    salida = a.salida or os.path.normpath(a.bag) + '.png'
    fig.savefig(salida, dpi=130)
    print(f'{len(odom)} posiciones y {len(focos)} focos estimados; gráfica guardada en {salida}')


if __name__ == '__main__':
    main()
