import pytest

from pl_camera.capture_timing import capture_stamp_ns


def test_pts_preserves_capture_time_despite_late_delivery():
    assert capture_stamp_ns(10_000_000_000, 5_000_000_000, 3_000_000_000,
                            1_900_000_000) == 9_900_000_000


@pytest.mark.parametrize('pipeline,base,pts', [(100,0,101), (3_000_000_000,0,0)])
def test_future_or_stale_pts_is_not_replaced_by_receipt_time(pipeline,base,pts):
    with pytest.raises(ValueError):
        capture_stamp_ns(10_000_000_000,pipeline,base,pts)
