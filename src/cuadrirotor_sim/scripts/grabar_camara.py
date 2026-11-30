#!/usr/bin/env python3
"""Guarda imágenes de la cámara del dron mientras corre la simulación.

Es el equivalente, en ROS 2, de grabar con el receptor FPV: se suscribe a
/cuadrirotor/camara y guarda una imagen cada --periodo segundos (de tiempo
simulado, el de la propia imagen), para subirlas a Roboflow y etiquetarlas.
Dejar al menos un segundo entre imágenes evita cuadros casi idénticos.

Uso (con la simulación corriendo, en otra terminal):
    ~/.venvs/yolo/bin/python scripts/grabar_camara.py --salida ~/imagenes_dron
    ~/.venvs/yolo/bin/python scripts/grabar_camara.py --salida ~/imagenes_dron --periodo 2 --max 300
Se detiene con Ctrl+C o al llegar a --max imágenes.
"""
import argparse
import os

import numpy as np
from PIL import Image as Pil


def a_rgb(alto, ancho, codificacion, datos):
    """Imagen RGB (alto x ancho x 3) a partir de los campos de sensor_msgs/Image."""
    img = np.frombuffer(bytes(datos), np.uint8).reshape(alto, ancho, -1)[..., :3]
    return img[..., ::-1] if codificacion.startswith('bgr') else img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--salida', default=os.path.expanduser('~/imagenes_dron'), help='carpeta de las imágenes')
    ap.add_argument('--periodo', type=float, default=1.0, help='segundos (simulados) entre imágenes')
    ap.add_argument('--max', type=int, default=0, help='detenerse tras guardar estas imágenes (0 = sin límite)')
    ap.add_argument('--topico', default='/cuadrirotor/camara')
    a = ap.parse_args()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    os.makedirs(a.salida, exist_ok=True)
    # Continúa la numeración si la carpeta ya tiene imágenes de otra grabación.
    previas = [f for f in os.listdir(a.salida) if f.startswith('dron_') and f.endswith('.jpg')]
    estado = {'n': len(previas), 'nuevas': 0, 'ultima': None}

    rclpy.init()
    nodo = Node('grabar_camara')

    def recibir(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if estado['ultima'] is not None and t - estado['ultima'] < a.periodo:
            return
        estado['ultima'] = t
        estado['n'] += 1
        estado['nuevas'] += 1
        ruta = os.path.join(a.salida, f"dron_{estado['n']:05d}.jpg")
        Pil.fromarray(a_rgb(msg.height, msg.width, msg.encoding, msg.data)).save(ruta, quality=92)
        nodo.get_logger().info(f"Imagen {estado['nuevas']} (t = {t:.1f} s): {ruta}")

    nodo.create_subscription(Image, a.topico, recibir, 2)
    nodo.get_logger().info(f'Esperando imágenes de {a.topico}; se guardan en {a.salida}')
    try:
        while rclpy.ok() and (a.max <= 0 or estado['nuevas'] < a.max):
            rclpy.spin_once(nodo, timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    print(f"\nListo: {estado['nuevas']} imágenes nuevas en {a.salida}")
    nodo.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
