#!/usr/bin/env python3
"""Ejemplo de un nodo de ROS 2: avisa cuando tu red ve fuego y dice dónde estaba el dron.

Es el nodo de la práctica del manual. Usa las cinco piezas de un nodo:
  1. un nombre                     alerta_incendio
  2. un parámetro                  confianza (0.5 si no se da otro)
  3. dos suscripciones             /cuadrirotor/detecciones (lo que ve tu red)
                                   /cuadrirotor/odometria   (dónde está el dron)
  4. un publicador                 /alerta_incendio         (std_msgs/String)
  5. funciones que se llaman solas cada vez que llega un mensaje

Uso, con la simulación corriendo, en otra terminal:
    python3 scripts/alerta_incendio.py
    python3 scripts/alerta_incendio.py --ros-args -p confianza:=0.9
Se detiene con Ctrl+C.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


class AlertaIncendio(Node):

    def __init__(self):
        super().__init__('alerta_incendio')                                  # 1. nombre
        self.confianza = self.declare_parameter('confianza', 0.5).value      # 2. parámetro
        self.posicion = None
        self.avisos = 0
        self.create_subscription(Odometry, '/cuadrirotor/odometria',         # 3. suscripciones
                                 self.al_recibir_odometria, 10)
        self.create_subscription(Detection2DArray, '/cuadrirotor/detecciones',
                                 self.al_recibir_detecciones, 10)
        self.pub = self.create_publisher(String, '/alerta_incendio', 10)     # 4. publicador
        self.get_logger().info(f'Esperando fuego con confianza de {self.confianza} o más')

    # 5. Estas funciones las llama ROS 2 cada vez que llega un mensaje.
    def al_recibir_odometria(self, msg):
        p = msg.pose.pose.position
        self.posicion = (p.x, p.y, p.z)

    def al_recibir_detecciones(self, msg):
        if self.posicion is None:
            return
        for d in msg.detections:
            h = d.results[0].hypothesis
            if h.class_id == 'fuego' and h.score >= self.confianza:
                x, y, z = self.posicion
                aviso = String()
                aviso.data = f'Fuego ({h.score:.2f}) con el dron en x={x:.1f} y={y:.1f} z={z:.1f} m'
                self.pub.publish(aviso)
                self.avisos += 1
                # Un aviso en pantalla cada 2 s como máximo; en el tópico van todos.
                self.get_logger().info(f'{aviso.data} (aviso {self.avisos})', throttle_duration_sec=2.0)


def main():
    rclpy.init()
    nodo = AlertaIncendio()
    try:
        rclpy.spin(nodo)       # atiende los mensajes hasta Ctrl+C
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    nodo.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
