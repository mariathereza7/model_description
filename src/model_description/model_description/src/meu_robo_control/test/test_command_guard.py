from types import SimpleNamespace

from meu_robo_control.motion_noise_node import only_nav2_publisher


def endpoint(name, namespace='/', topic_type='geometry_msgs/msg/Twist'):
    return SimpleNamespace(node_name=name, node_namespace=namespace, topic_type=topic_type)


def test_guard_requires_one_matching_nav2_publisher():
    assert only_nav2_publisher([endpoint('velocity_smoother')])
    assert not only_nav2_publisher([])
    assert not only_nav2_publisher([endpoint('teleop_keyboard')])
    assert not only_nav2_publisher([endpoint('velocity_smoother'), endpoint('teleop_keyboard')])
    assert not only_nav2_publisher([endpoint('velocity_smoother', '/other')])
