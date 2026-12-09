import math
import pytest
from visualization_msgs.msg import Marker
from meu_robo_control.marcadores_no_mapa import converter_marcador


def test_pose_and_label_in_calibrated_map():
    marker = Marker(); marker.header.frame_id = 'world'
    marker.pose.position.x = 3.25; marker.pose.position.y = -1.24
    marker.pose.orientation.w = 1.0
    marker.text = 'PACK_A\nBLOQUEADA'; marker.color.r = .95
    yaw = -.15848016
    converted = converter_marcador(marker, 1.77046603, 2.45842647, yaw)
    assert converted.header.frame_id == 'map'
    assert converted.pose.position.x == pytest.approx(1.77046603 + math.cos(yaw)*3.25 - math.sin(yaw)*(-1.24))
    assert converted.pose.position.y == pytest.approx(2.45842647 + math.sin(yaw)*3.25 + math.cos(yaw)*(-1.24))
    assert converted.pose.orientation.z == pytest.approx(math.sin(yaw/2))
    assert converted.pose.orientation.w == pytest.approx(math.cos(yaw/2))
    assert converted.text == 'PACK_A\nBLOQUEADA'
    assert converted.color.r == pytest.approx(.95)


def test_reject_unknown_frame_and_preserve_deletion():
    marker = Marker(); marker.header.frame_id = 'odom'
    with pytest.raises(ValueError): converter_marcador(marker, 1., 2., 0.)
    marker.action = Marker.DELETEALL; marker.header.frame_id = ''
    assert converter_marcador(marker, 1., 2., 0.).header.frame_id == 'map'
