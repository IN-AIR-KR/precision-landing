"""Ground truth must use simulation sample time, regardless of receive jitter."""
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from pl_camera.sim_ground_truth import SimGroundTruth


def message(sec, ns, x):
    transforms = []
    for name, px in [('marker', x), ('drone', 0.)]:
        tf = TransformStamped(child_frame_id=name)
        tf.header.stamp.sec, tf.header.stamp.nanosec = sec, ns
        tf.transform.translation.x = px
        tf.transform.rotation.w = 1.
        transforms.append(tf)
    return TFMessage(transforms=transforms)


def relay():
    return SimpleNamespace(marker_model='marker', vehicle_model='drone', marker_height=1.928,
        last_stamp=None, marker_pub=Mock(), vehicle_pub=Mock(),
        publish_pose=SimGroundTruth.publish_pose, get_logger=lambda: Mock())


def test_preserves_source_stamp_and_uniform_motion_despite_receipt_jitter():
    node = relay()
    # There is deliberately no receipt clock on the fake node.
    SimGroundTruth.on_poses(node, message(10, 0, 0.))
    SimGroundTruth.on_poses(node, message(10, 60_000_000, .5))
    a, b = [call.args[0] for call in node.marker_pub.publish.call_args_list]
    assert a.header.stamp.sec == b.header.stamp.sec == 10
    assert a.header.stamp.nanosec == 0 and b.header.stamp.nanosec == 60_000_000
    assert (b.pose.position.x-a.pose.position.x)/.06 == pytest.approx(8.333333333)
    assert a.pose.position.z == pytest.approx(1.928)


def test_rejects_missing_or_mixed_time_samples():
    node = relay()
    SimGroundTruth.on_poses(node, message(0, 0, 0.))
    mixed = message(10, 0, 0.)
    mixed.transforms[1].header.stamp.nanosec = 1
    SimGroundTruth.on_poses(node, mixed)
    node.marker_pub.publish.assert_not_called()


def test_throttles_by_source_time():
    node = relay()
    SimGroundTruth.on_poses(node, message(10, 0, 0.))
    SimGroundTruth.on_poses(node, message(10, 20_000_000, .1))
    assert node.marker_pub.publish.call_count == 1
