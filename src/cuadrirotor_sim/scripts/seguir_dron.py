#!/usr/bin/env python3
"""Mueve la vista 3D de Gazebo para seguir al dron desde atrás y un poco arriba.

Al abrir la simulación, la vista de Gazebo mira al incendio y el dron queda
lejos, fuera de cuadro. Con la simulación corriendo, en otra terminal:

    ~/.venvs/yolo/bin/python scripts/seguir_dron.py

Lee /cuadrirotor/odometria y mueve la cámara de la ventana con el servicio
/gui/move_to/pose de Gazebo (el comando `gz`). Se detiene con Ctrl+C; la vista
se queda donde estaba y se puede mover otra vez con el ratón.
"""
import argparse
import math
import subprocess

import numpy as np


def pose_camara(p, psi, atras, mira):
    """Posición y orientación (cuaternión) de la vista para un dron en p con guiñada psi."""
    c, s = math.cos(psi), math.sin(psi)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    C, L = p + Rz @ atras, p + Rz @ mira
    d = L - C
    yaw, pitch = math.atan2(d[1], d[0]), math.atan2(-d[2], math.hypot(d[0], d[1]))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return C, (-sy * sp, cy * sp, sy * cp, cy * cp)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--atras', type=float, nargs=3, default=[-2.8, -1.1, 1.3], metavar=('X', 'Y', 'Z'),
                    help='posición de la vista respecto al dron, en su marco de guiñada [m]')
    ap.add_argument('--mira', type=float, nargs=3, default=[2.0, 0.0, -0.9], metavar=('X', 'Y', 'Z'),
                    help='punto al que mira la vista, en el mismo marco [m]')
    a = ap.parse_args()

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    atras, mira = np.array(a.atras), np.array(a.mira)
    rclpy.init()
    nodo = Node('seguir_dron')
    estado = {'odom': None, 'psi': None, 'proc': None}

    def odom(m):
        estado['odom'] = m

    def mover():
        o, proc = estado['odom'], estado['proc']
        if o is None or (proc is not None and proc.poll() is None):
            return
        q = o.pose.pose.orientation
        p = np.array([o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z])
        psi = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if estado['psi'] is None:
            estado['psi'] = psi
        # La vista gira poco a poco hacia la guiñada del dron, sin sacudidas.
        estado['psi'] += 0.35 * math.atan2(math.sin(psi - estado['psi']), math.cos(psi - estado['psi']))
        C, (qx, qy, qz, qw) = pose_camara(p, estado['psi'], atras, mira)
        req = (f'pose: {{position: {{x: {C[0]:.3f}, y: {C[1]:.3f}, z: {C[2]:.3f}}}, '
               f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}}}')
        estado['proc'] = subprocess.Popen(
            ['gz', 'service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '1000', '--req', req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    nodo.create_subscription(Odometry, '/cuadrirotor/odometria', odom, 5)
    nodo.create_timer(0.2, mover)
    nodo.get_logger().info('Siguiendo al dron en la ventana de Gazebo (Ctrl+C para dejar de seguirlo)')
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    nodo.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
