"""Converte os marcadores do avaliador para o frame do mapa calibrado."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def converter_marcador(marker, tx, ty, yaw):
    """Transforma a pose; pontos locais e demais propriedades são preservados."""
    if marker.action != Marker.DELETEALL and marker.header.frame_id != 'world':
        raise ValueError('frame inesperado: ' + marker.header.frame_id)
    marker.header.frame_id = 'map'
    if marker.action in (Marker.DELETE, Marker.DELETEALL):
        return marker
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = marker.pose.position.x, marker.pose.position.y
    marker.pose.position.x = tx + c * x - s * y
    marker.pose.position.y = ty + s * x + c * y
    q = marker.pose.orientation
    # q_map = q_z(yaw) * q_world; preserva rotações arbitrárias do marcador.
    a, b = math.cos(yaw / 2), math.sin(yaw / 2)
    x, y, z, w = q.x, q.y, q.z, q.w
    q.x, q.y, q.z, q.w = a*x - b*y, a*y + b*x, a*z + b*w, a*w - b*z
    return marker


class MarcadoresNoMapa(Node):
    def __init__(self):
        super().__init__('marcadores_no_mapa')
        path = Path(get_package_share_directory('meu_robo_control')) / 'config' / 'transformacao_world_map.yaml'
        with path.open(encoding='utf-8') as file:
            transform = yaml.safe_load(file)
        if transform['frame_origem'] != 'world' or transform['frame_destino'] != 'map':
            raise ValueError('Frames da calibração incompatíveis')
        self.tx, self.ty, self.yaw = (float(transform[k]) for k in ('x_m', 'y_m', 'yaw_rad'))
        if not all(math.isfinite(v) for v in (self.tx, self.ty, self.yaw)):
            raise ValueError('Calibração de marcadores inválida')
        self.pub = self.create_publisher(MarkerArray, '/challenge04/visual_markers_map', 10)
        self.create_subscription(MarkerArray, '/challenge04/visual_markers', self.converter, 10)
        self.get_logger().info('Convertendo /challenge04/visual_markers de world para map; calibração: ' + str(transform['mapa']))

    def converter(self, msg):
        result = MarkerArray()
        for marker in msg.markers:
            try:
                marker = converter_marcador(marker, self.tx, self.ty, self.yaw)
            except ValueError as exc:
                self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
                continue
            # O avaliador usa tempo de parede; RViz e localização usam /clock.
            marker.header.stamp = self.get_clock().now().to_msg()
            result.markers.append(marker)
        self.pub.publish(result)


def main():
    rclpy.init()
    node = MarcadoresNoMapa()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
