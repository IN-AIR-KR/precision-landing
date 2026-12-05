from array import array
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from pl_detection.aruco_tracker import to_bgr, Detector, NestedDetector, MarkerBlend, quaternion_xyzw


@pytest.mark.parametrize('encoding,pixel,expected', [
    ('bgr8', [3, 5, 7], [3, 5, 7]), ('rgb8', [3, 5, 7], [7, 5, 3]),
    ('rgba8', [3, 5, 7, 9], [7, 5, 3]), ('bgra8', [3, 5, 7, 9], [3, 5, 7]),
    ('mono8', [17], [17, 17, 17])])
@pytest.mark.parametrize('bigendian', [0, 1])
def test_padding_and_owned_output(encoding, pixel, expected, bigendian):
    row = pixel*2 + [255, 254, 253]
    msg = SimpleNamespace(encoding=encoding, width=2, height=2, step=len(row),
                          data=array('B', row*2), is_bigendian=bigendian)
    result = to_bgr(msg)
    np.testing.assert_array_equal(result, np.tile(expected, (2, 2, 1)))
    result[:] = 0
    assert list(msg.data) == row*2


@pytest.mark.parametrize('encoding,width,height,step,data', [
    ('mono16', 1, 1, 2, [0, 0]), ('rgb8', 2, 1, 5, [0]*5),
    ('bgr8', 1, 2, 3, [0]*3), ('mono8', 0, 1, 0, [])])
def test_bad_images_rejected(encoding, width, height, step, data):
    with pytest.raises(ValueError):
        to_bgr(SimpleNamespace(encoding=encoding, width=width, height=height,
                              step=step, data=array('B', data)))


@pytest.mark.parametrize('axis', np.eye(3).tolist()+[[0, 0, 0]])
def test_quaternion_rotation(axis):
    rotation = cv2.Rodrigues(np.asarray(axis, dtype=float)*3.0)[0]
    x, y, z, w = quaternion_xyzw(rotation)
    reconstructed = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    np.testing.assert_allclose(reconstructed, rotation, atol=1e-14)


def test_known_marker_pose_and_missing_target():
    image = np.full((600, 800), 255, np.uint8)
    image[200:400, 300:500] = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(2), 0, 200)
    image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    camera = np.array([[600., 0, 399.5], [0, 600., 299.5], [0, 0, 1.]])
    position, quaternion = Detector(2, 0, 1.).process(image.copy(), camera, np.zeros(5))
    unannotated = image.copy()
    plain_position, plain_quaternion = Detector(2, 0, 1.).process(unannotated, camera, np.zeros(5), draw=False)
    np.testing.assert_array_equal(unannotated, image)
    np.testing.assert_array_equal(plain_position, position)
    np.testing.assert_array_equal(plain_quaternion, quaternion)
    # Subpixel refinement estimates the physical 200-pixel square boundary.
    np.testing.assert_allclose(position, [0, 0, 3.], atol=.005)
    assert abs(quaternion[0]) == pytest.approx(1.)
    assert Detector(2, 1, 1.).process(image.copy(), camera, np.zeros(5)) is None
    assert Detector(2, 0, 1.).process(image.copy(), None, None) is None


def test_observation_binds_frame_result_and_pose(monkeypatch):
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image
    from pl_detection.aruco_tracker import ArucoTracker

    rclpy.init()
    node = ArucoTracker()
    observations = []
    monkeypatch.setattr(node.observation_pub, 'publish', observations.append)
    try:
        node.info_callback(CameraInfo(k=[600., 0., 400., 0., 600., 300., 0., 0., 1.], d=[0.] * 5))
        frame = np.full((600, 800, 3), 255, np.uint8)
        marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(2), 0, 200)
        frame[200:400, 300:500] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        image = Image(height=600, width=800, encoding='bgr8', step=2400,
                      data=array('B', frame.tobytes()))
        image.header.stamp.sec = 17
        node.image_callback(image)
        assert len(observations) == 1
        assert observations[0].header.stamp == image.header.stamp
        assert observations[0].detected
        assert observations[0].pose.position.z > 0
        image.header.stamp.sec = 18
        image.data = array('B', np.full_like(frame, 255).tobytes())
        node.image_callback(image)
        assert len(observations) == 2
        assert observations[1].header.stamp == image.header.stamp
        assert not observations[1].detected
        assert observations[1].pose.position.z == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_nested_marker_simultaneous_pose_and_overlay_independence():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_250)
    marker = cv2.aruco.generateImageMarker(dictionary, 35, 810)
    marker[360:450, 360:450] = cv2.aruco.generateImageMarker(dictionary, 228, 90)
    frame = np.full((480, 640), 255, np.uint8)
    frame[60:420, 140:500] = cv2.resize(marker, (360, 360), interpolation=cv2.INTER_AREA)
    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    original = frame.copy()
    camera = np.array([[500., 0, 319.5], [0, 500., 239.5], [0, 0, 1.]])
    detector = NestedDetector(14, 35, .9, 228, .1)
    result = detector.process(frame, camera, np.zeros(5), draw=False, timestamp=1.)
    assert detector.detected_ids == [35, 228]
    np.testing.assert_array_equal(frame, original)
    assert result[0][2] == pytest.approx(1.25, abs=.04)
    np.testing.assert_allclose(result[0][:2], 0, atol=.01)
    # The two printed patterns describe the same center and orientation.
    large = detector.large.process(original, camera, np.zeros(5), draw=False)
    small = detector.small.process(original, camera, np.zeros(5), draw=False)
    np.testing.assert_allclose(large[0], small[0], atol=.04)
    # At only 40 pixels across, the inner planar pose has some tilt uncertainty;
    # it must nevertheless preserve the common printed orientation (not rotate 90 deg).
    assert abs(np.dot(large[1], small[1])) > .995
    annotated_detector = NestedDetector(14, 35, .9, 228, .1)
    annotated = annotated_detector.process(frame, camera, np.zeros(5), draw=True, timestamp=1.)
    np.testing.assert_array_equal(annotated[0], result[0])
    assert annotated_detector.detected_ids == [35, 228]
    assert not np.array_equal(frame, original)


def test_weighted_handover_uses_frame_time_and_retains_small_preference():
    blend = MarkerBlend(duration=.5, confirm_s=.3)
    large = (np.array([0., 0., 2.]), np.array([1., 0., 0., 0.]))
    small = (np.array([.1, 0., 2.]), -large[1])
    for timestamp in (0., .1, .2, .3):
        result = blend.update(large, small, timestamp)
        np.testing.assert_array_equal(result[0], large[0])
    for timestamp in np.arange(.35, .851, .05):
        result = blend.update(large, small, timestamp)
        expected = min(1., (timestamp - .3) / .5)
        assert blend.alpha == pytest.approx(expected)
        np.testing.assert_allclose(result[0], large[0] * (1-expected) + small[0] * expected)
        np.testing.assert_array_equal(result[1], large[1])
    assert blend.source == 'small'
    assert blend.update(None, small, .9) is small
    np.testing.assert_allclose(blend.update(large, small, .95)[0], small[0])


def test_handover_never_blends_stale_missing_pose_and_resets_on_gap():
    blend = MarkerBlend(duration=.5, confirm_s=.3)
    large = (np.array([0., 0., 2.]), np.array([1., 0., 0., 0.]))
    small = (np.array([.1, 0., 2.]), large[1])
    for stamp in (1., 1.1, 1.2, 1.3, 1.4):
        blend.update(large, small, stamp)
    assert 0 < blend.alpha < 1
    assert blend.update(large, None, 1.5) is large
    assert blend.alpha == 0
    # Losing the outer marker must not let an unapproved inner marker bypass
    # confirmation. The controller receives no measurement during this window.
    for stamp in (1.6, 1.7, 1.8):
        assert blend.update(None, small, stamp) is None
        assert not blend.small_approved
        assert blend.source == 'pending'
    assert blend.update(None, small, 1.9) is small
    assert blend.small_approved
    assert blend.alpha == 1
    assert blend.update(None, None, 2.) is None
    assert blend.source == 'none'
    for stamp in (2.1, 2.2, 2.3, 2.4, 2.5):
        blend.update(large, small, stamp)
    assert blend.alpha > 0
    np.testing.assert_array_equal(blend.update(large, small, 3.)[0], large[0])
    assert blend.alpha == 0
    assert not blend.small_approved


@pytest.mark.parametrize('hz', [10, 30, 100])
def test_small_only_confirmation_uses_elapsed_time_not_frame_count(hz):
    blend = MarkerBlend(confirm_s=.3)
    small = (np.array([.1, 0., 2.]), np.array([1., 0., 0., 0.]))
    for stamp in np.arange(0., .3-1e-9, 1./hz):
        assert blend.update(None, small, stamp) is None
        assert blend.alpha == 0
    assert blend.update(None, small, .3) is small
    assert blend.small_approved


@pytest.mark.parametrize('bad_stamp', [.2, .1, .5])
def test_small_confirmation_restarts_on_duplicate_reversed_or_gapped_frame(bad_stamp):
    blend = MarkerBlend(confirm_s=.3)
    small = (np.array([.1, 0., 2.]), np.array([1., 0., 0., 0.]))
    for stamp in (0., .1, .2):
        assert blend.update(None, small, stamp) is None
    assert blend.update(None, small, bad_stamp) is None
    assert not blend.small_approved
    assert blend.small_since == bad_stamp
