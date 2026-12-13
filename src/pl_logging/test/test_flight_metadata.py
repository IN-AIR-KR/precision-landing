import json
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
pytest.importorskip('rclpy')
pytest.importorskip('px4_msgs')
from px4_msgs.msg import VehicleStatus
from std_msgs.msg import String
from pl_logging.flight_recorder import FlightRecorder


def recorder(tmp_path, world=None):
    r=SimpleNamespace(sim_world=world,controller='pid',test_metadata={},armed=False,
        status_seen=True,position_sample=None,arm_reference=None,control_active=False,
        output=tmp_path/'bag',start_recording=Mock(),stop_recording=Mock(),get_logger=lambda:Mock())
    r.write_metadata=lambda:FlightRecorder.write_metadata(r)
    return r


def test_sim_records_configured_height_without_reconstructing_flight(tmp_path):
    r=recorder(tmp_path,'starex_moving')
    FlightRecorder.on_test_metadata(r,String(data=json.dumps(dict(world='starex_moving',
        target_motion='moving',target_speed_mps=8.33333333,start_altitude_m=5.,
        start_altitude_reference='target',height_above_target_m=5.,takeoff_altitude_m=6.94))))
    saved=json.loads((tmp_path/'flight_metadata.json').read_text())
    assert saved['start_altitude_m']==5.
    assert saved['takeoff_altitude_m']==6.94
    assert saved['start_altitude_reference']=='target'
    assert saved['start_altitude_source']=='command'


def test_real_records_mode_entry_height_live(tmp_path):
    r=recorder(tmp_path)
    FlightRecorder.on_position(r,SimpleNamespace(z_valid=True,z=.02,z_reset_counter=0))
    FlightRecorder.on_status(r,SimpleNamespace(arming_state=VehicleStatus.ARMING_STATE_ARMED))
    FlightRecorder.on_position(r,SimpleNamespace(z_valid=True,z=-4.98,z_reset_counter=0))
    FlightRecorder.on_control(r,String(data='{"active":true}'))
    saved=json.loads((tmp_path/'flight_metadata.json').read_text())
    assert saved['start_altitude_m']==pytest.approx(5.)
    assert saved['start_altitude_reference']=='arm'
    assert saved['start_altitude_source']=='recorded'


def test_real_does_not_invent_height_across_position_reset(tmp_path):
    r=recorder(tmp_path)
    FlightRecorder.on_position(r,SimpleNamespace(z_valid=True,z=0.,z_reset_counter=0))
    FlightRecorder.on_status(r,SimpleNamespace(arming_state=VehicleStatus.ARMING_STATE_ARMED))
    FlightRecorder.on_position(r,SimpleNamespace(z_valid=True,z=-5.,z_reset_counter=1))
    FlightRecorder.on_control(r,String(data='{"active":true}'))
    assert 'start_altitude_m' not in r.test_metadata


def test_canonical_reference_does_not_require_legacy_clearance_field(tmp_path):
    r=recorder(tmp_path,'starex_moving')
    FlightRecorder.on_test_metadata(r,String(data=json.dumps(dict(world='starex_moving',
        target_motion='moving',target_speed_mps=8.33,start_altitude_m=5.,
        start_altitude_reference='target',takeoff_altitude_m=6.94))))
    assert r.test_metadata['start_altitude_reference']=='target'
    assert r.test_metadata['start_altitude_m']==5.
