#!/usr/bin/env python3
"""SITL-only flight check. Run after scripts/run.sh, with scripts/env.sh sourced.
Uses the local PX4 commander and a GCS heartbeat on the onboard UDP endpoint.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import re
import queue
import signal
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus, VehicleLandDetected
from pl_msgs.msg import TargetObservation
from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from pymavlink import mavutil

parser = argparse.ArgumentParser()
parser.add_argument('--exercise-handover', action='store_true', help='Use via test_mode_safety.py with its slow-descent profile: target loss then Hold/Land')
parser.add_argument('--start-via', choices=['service', 'mavlink'], default='service')
parser.add_argument('--image-transport', choices=['raw', 'compressed'], default='raw', help='Use compressed when testing the PC/Jetson split over Wi-Fi')
parser.add_argument('--speed', type=float, default=0.3)
parser.add_argument('--takeoff-altitude', type=float, default=2.5,
                    help='SITL takeoff height above the initial local position, in meters')
parser.add_argument('--height-above-target', type=float,
                    help='Instead set departure height above the recorded marker plane, in meters')
parser.add_argument('--rear-approach-distance', type=float, default=0.,
                    help='Start target this many meters behind the +X-facing drone, then approach after mode activation')
parser.add_argument('--output', type=Path, default=Path('.run/moving-flight.jsonl'))
parser.add_argument('--require-marker-handover', action='store_true',
                    help='Require simultaneous IDs, intermediate blend weights, small-marker use and FINISHED')
parser.add_argument('--require-pad-landing', action='store_true',
                    help='Require touchdown within the moving pad and verify its measured speed')
args = parser.parse_args()
if not math.isfinite(args.speed):
    parser.error('--speed must be finite')
if not math.isfinite(args.takeoff_altitude) or args.takeoff_altitude < 2.5:
    parser.error('--takeoff-altitude must be finite and at least 2.5 m')
if args.height_above_target is not None and (not math.isfinite(args.height_above_target) or args.height_above_target < 2.5):
    parser.error('--height-above-target must be finite and at least 2.5 m')
if not math.isfinite(args.rear_approach_distance) or args.rear_approach_distance < 0:
    parser.error('--rear-approach-distance must be finite and nonnegative')
root = Path(__file__).resolve().parents[2]
px4 = Path(os.environ.get('PX4_DIR', str(Path.home() / 'PX4-Autopilot-6ea3539')))
binary = px4 / 'build/px4_sitl_default/bin/px4'
pids = subprocess.check_output(['pgrep', '-x', 'px4'], text=True).split()
assert len(pids) == 1 and Path(f'/proc/{pids[0]}/exe').resolve() == binary.resolve(), 'Expected configured local SITL process'
runtime = Path(f'/proc/{pids[0]}/cwd').resolve()
assert runtime.name == 'px4-rootfs' and runtime.is_relative_to(root), 'Expected project-owned SITL working directory'
px4_environment = Path(f'/proc/{pids[0]}/environ').read_bytes().split(b'\0')
world = next((entry.partition(b'=')[2].decode() for entry in px4_environment
              if entry.startswith(b'PX4_GZ_WORLD=')), os.environ.get('SIM_WORLD', 'aruco_moving'))
if args.rear_approach_distance and (world not in ('aruco_moving', 'starex_moving') or args.speed <= 0):
    parser.error('Rear approach requires a moving-target world and positive target speed along world +X')
os.environ.setdefault('ROS_DOMAIN_ID', '42')
os.environ.setdefault('GZ_PARTITION', 'precision_landing')
stop = threading.Event()
mav_commands = queue.SimpleQueue()
def heartbeat():
    m = mavutil.mavlink_connection('udpout:127.0.0.1:14580', source_system=255, source_component=190)
    while not stop.is_set():
        while not mav_commands.empty():
            m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, *mav_commands.get())
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        deadline = time.monotonic() + .5
        while time.monotonic() < deadline:
            m.recv_match(blocking=True, timeout=.1)
    m.close()
thread = threading.Thread(target=heartbeat, daemon=True)
thread.start()
rclpy.init()
node = rclpy.create_node('precision_flight_test')
metadata_pub = node.create_publisher(
    String, '/pl/flight_test/metadata', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
commanded_speed = 0.0 if world == 'aruco' else args.speed
test_metadata = {
    'world': world,
    'target_motion': 'moving' if commanded_speed else 'stationary',
    'target_speed_mps': commanded_speed,
    'takeoff_altitude_m': args.takeoff_altitude,
    'start_altitude_m': args.height_above_target if args.height_above_target is not None else args.takeoff_altitude,
    'start_altitude_source': 'command',
    'start_altitude_reference': 'target' if args.height_above_target is not None else 'takeoff',
    'rear_approach_distance_m': args.rear_approach_distance,
    'height_above_target_m': args.height_above_target,
}
metadata_pub.publish(String(data=json.dumps(test_metadata)))
state = {'tags': 0, 'images': 0}
handover = {'both_frames': 0, 'blend_frames': 0, 'small_frames': 0, 'finished': False,
            'unapproved_small_used': 0}
takeoff_reference_z = None
last_marker_truth = None
touchdown_truth = None
target_placement = None
target_placed = False
def marker_truth(m):
    global last_marker_truth
    stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
    p = m.pose.position
    if last_marker_truth is not None and stamp > last_marker_truth[0]:
        dt = stamp - last_marker_truth[0]
        state['target_measured_speed_mps'] = math.hypot(p.x-last_marker_truth[1], p.y-last_marker_truth[2]) / dt
    last_marker_truth = (stamp, p.x, p.y)
    state.update(target_truth_x=p.x, target_truth_y=p.y, target_truth_z=p.z)
def vehicle_truth(m):
    p = m.pose.position
    state.update(vehicle_truth_x=p.x, vehicle_truth_y=p.y, vehicle_truth_z=p.z)
    q = m.pose.orientation
    state['vehicle_truth_yaw'] = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def position(m):
    state.update(x=m.x, y=m.y, z=m.z, vz=m.vz)
    if takeoff_reference_z is not None:
        state['relative_altitude_m'] = takeoff_reference_z - m.z
        state['max_altitude_m'] = max(state.get('max_altitude_m', 0), state['relative_altitude_m'])
def status(m):
    state.update(nav=m.nav_state, armed=m.arming_state == 2,
                 preflight_ready=m.pre_flight_checks_pass)
def landed(m): state.update(landed=m.landed)
def tag(m): state['tags'] += int(m.detected)
def image(m): state['images'] += 1
def detection(m):
    data = json.loads(m.data)
    state.update(marker_ids=data.get('marker_ids', []),
                 marker_source=data.get('marker_source'),
                 small_marker_weight=data.get('small_marker_weight'))
    if data.get('pose_valid'):
        handover['both_frames'] += int(len(data.get('marker_ids', [])) == 2)
        handover['blend_frames'] += int(0 < data.get('small_marker_weight', 0) < 1)
        handover['small_frames'] += int(data.get('marker_source') == 'small')
        handover['unapproved_small_used'] += int(
            data.get('small_marker_weight', 0) > 0 and not data.get('small_marker_approved', False))
def control(m):
    data = json.loads(m.data)
    state['fsm'] = data['state']
    handover['finished'] |= data['state'] == 'FINISHED'
def px4_topic(name, message_type):
    version = getattr(message_type, 'MESSAGE_VERSION', 0)
    return '/fmu/out/' + name + (f'_v{version}' if version else '')

subs = [node.create_subscription(t, topic, cb, qos_profile_sensor_data) for t, topic, cb in [
    (VehicleLocalPosition, px4_topic('vehicle_local_position', VehicleLocalPosition), position),
    (VehicleStatus, px4_topic('vehicle_status', VehicleStatus), status),
    (VehicleLandDetected, px4_topic('vehicle_land_detected', VehicleLandDetected), landed),
    (TargetObservation, '/pl/target_observation', tag),
    (String, '/pl/detection/status', detection),
    (String, '/pl/control/status', control),
    (PoseStamped, '/pl/sim/marker_pose', marker_truth),
    (PoseStamped, '/pl/sim/vehicle_pose', vehicle_truth),
    (CompressedImage if args.image_transport == 'compressed' else Image,
     '/pl/image_proc/compressed' if args.image_transport == 'compressed' else '/pl/image_proc', image)]]
client = node.create_client(Trigger, '/pl/start_landing')
assert client.wait_for_service(timeout_sec=10), 'Start landing service unavailable'
mode_id = None
start_future = repeat_future = paused_detector = None
def velocity(speed):
    if world == 'aruco':
        return
    command = ['gz', 'topic', '-t', '/model/aruco_moving_target/cmd_vel',
               '-m', 'gz.msgs.Twist', '-p', f'linear: {{x: {speed}, y: 0}}']
    # A one-shot publisher can exit before Gazebo transport discovers the subscriber.
    for _ in range(3):
        subprocess.run(command, check=True, timeout=5)
phase = 'ready'
start = last = time.monotonic()
success = False
try:
    with args.output.open('w') as log:
        while time.monotonic() - start < 120:
            rclpy.spin_once(node, timeout_sec=.1)
            elapsed = time.monotonic() - start
            if phase == 'tracking' and state.get('fsm') == 'ABORTED' and not args.exercise_handover:
                row = dict(elapsed=round(elapsed, 2), phase='failed', **state)
                print(json.dumps(row), flush=True)
                log.write(json.dumps(row) + '\n'); log.flush()
                raise RuntimeError('Precision landing entered ABORTED; stopping this flight test')
            if (args.rear_approach_distance and phase == 'ready' and not target_placed
                    and elapsed > 5 and state.get('preflight_ready')
                    and 'vehicle_truth_x' in state):
                assert abs(state['vehicle_truth_yaw']) < .2, 'Rear approach assumes initial heading world +X'
                velocity(0)
                target_placement = (state['vehicle_truth_x']-args.rear_approach_distance, state['vehicle_truth_y'])
                request = ('name: "aruco_moving_target", position: {x: %s, y: %s, z: 0}, '
                           'orientation: {w: 1}' % target_placement)
                response = subprocess.check_output([
                    'gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request], text=True, timeout=8)
                assert 'data: true' in response, 'Failed to place rear target'
                phase = 'position_target'
                placement_started = time.monotonic()
            if phase == 'position_target':
                assert time.monotonic()-placement_started < 8, 'Rear target placement feedback timed out'
                if (abs(state.get('target_truth_x', math.inf)-target_placement[0]) < .1
                        and abs(state.get('target_truth_y', math.inf)-target_placement[1]) < .1):
                    target_placed = True
                    print('Rear target placed: ' + json.dumps({'target_xy': target_placement,
                          'distance_m': args.rear_approach_distance}), flush=True)
                    phase = 'ready'
            if phase == 'tracking' and state.get('landed') and touchdown_truth is None:
                if all(k in state for k in ('vehicle_truth_x', 'vehicle_truth_y', 'target_truth_x', 'target_truth_y')):
                    touchdown_truth = {
                        'dx_m': state['vehicle_truth_x']-state['target_truth_x'],
                        'dy_m': state['vehicle_truth_y']-state['target_truth_y'],
                        'dz_m': state['vehicle_truth_z']-state['target_truth_z'],
                        'target_speed_mps': state.get('target_measured_speed_mps'),
                    }
                    state['touchdown_truth'] = touchdown_truth
            if phase == 'ready' and elapsed > 5 and 'z' in state and state.get('preflight_ready'):
                rejected = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, rejected, timeout_sec=7)
                assert rejected.done() and not rejected.result().success, 'Ground start must be rejected'
                print('Ground request rejected: ' + rejected.result().message, flush=True)
                mode_id = int(re.search(r'mode=(\d+)', rejected.result().message)[1])
                takeoff_reference_z = state['z']
                if args.height_above_target is not None:
                    assert 'target_truth_z' in state and 'vehicle_truth_z' in state, 'Missing target/vehicle height'
                    args.takeoff_altitude = state['target_truth_z'] + args.height_above_target - state['vehicle_truth_z']
                    test_metadata['takeoff_altitude_m'] = args.takeoff_altitude
                    metadata_pub.publish(String(data=json.dumps(test_metadata)))
                subprocess.run([str(binary.parent / 'px4-param'), 'set', 'MIS_TAKEOFF_ALT',
                                str(args.takeoff_altitude)], check=True)
                subprocess.run([str(binary.parent / 'px4-commander'), 'takeoff'], check=True)
                phase = 'takeoff'
            elif (phase == 'takeoff' and state.get('relative_altitude_m', 0) >= args.takeoff_altitude - .1
                  and abs(state.get('vz', 100)) < .3):
                tags_at_activation = state['tags']
                if args.start_via == 'service':
                    start_future = client.call_async(Trigger.Request())
                else:
                    # PX4/QGC custom AUTO external submode mapping (px4_custom_mode.h).
                    mav_commands.put((1, 4, 11 + mode_id - VehicleStatus.NAVIGATION_STATE_EXTERNAL1, 0, 0, 0, 0))
                phase = 'precision'
            elif phase == 'precision':
                if start_future is not None and start_future.done():
                    response = start_future.result()
                    assert response.success, response.message
                    mode_id = int(re.search(r'mode=(\d+)', response.message)[1])
                    start_future = None
                if (mode_id is not None and state.get('nav') == mode_id
                        and (args.rear_approach_distance or state['tags'] - tags_at_activation > 5)):
                    repeat_future = client.call_async(Trigger.Request())
                    if args.rear_approach_distance:
                        behind = state['target_truth_x']-state['vehicle_truth_x']
                        assert behind < -args.rear_approach_distance + .5, 'Target was not behind the waiting drone'
                        assert state.get('relative_altitude_m', 0) >= args.takeoff_altitude-.2
                        if args.height_above_target is not None:
                            clearance = state['vehicle_truth_z'] - state['target_truth_z']
                            assert abs(clearance - args.height_above_target) < .3, 'Departure height above target differs'
                            state['departure_height_above_target_m'] = clearance
                        print('Rear approach started: ' + json.dumps({
                            'relative_x_m': behind, 'altitude_m': state['relative_altitude_m'],
                            'fsm': state.get('fsm'), 'target_speed_mps': args.speed}), flush=True)
                        state['rear_approach_initial_offset_m'] = behind
                    velocity(args.speed)
                    phase = 'tracking'
                    if args.exercise_handover:
                        candidates = []
                        for proc in Path('/proc').iterdir():
                            if not proc.name.isdigit(): continue
                            try: command = (proc/'cmdline').read_bytes().split(b'\0')
                            except OSError: continue
                            if str(root/'install/pl_detection/lib/pl_detection/aruco_tracker').encode() in command:
                                candidates.append(int(proc.name))
                        assert len(candidates)==1, 'Expected one local detector'
                        paused_detector = candidates[0]
                        os.kill(paused_detector, signal.SIGSTOP)
                        loss_started = time.monotonic()
                        phase = 'target_loss'
            elif phase == 'target_loss' and time.monotonic()-loss_started > 5.5:
                roslog = Path(os.environ.get('RUN_LOG_DIR', str(root/'.run')))/'ros.log'
                assert 'Failed! Target lost during' in roslog.read_text(), 'Target loss was not detected'
                assert state.get('armed') and not state.get('landed'), 'Expected airborne target-loss test'
                os.kill(paused_detector, signal.SIGCONT)
                paused_detector = None
                mav_commands.put((1, 4, 3, 0, 0, 0, 0))  # QGC/MAVLink AUTO LOITER (Hold)
                phase = 'handover'
                hold_requested = time.monotonic()
            elif phase == 'handover':
                assert time.monotonic()-hold_requested < 8, 'Hold takeover timed out'
                if state.get('nav') == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER:
                    assert state['nav'] != mode_id, 'External mode retained control'
                    mav_commands.put((1, 4, 6, 0, 0, 0, 0))  # AUTO LAND
                    phase = 'tracking'
            elif phase == 'tracking' and state.get('landed') and not state.get('armed', True):
                assert repeat_future is not None and repeat_future.done() and repeat_future.result().success, 'Repeated active request failed'
                print('Repeated request: ' + repeat_future.result().message, flush=True)
                success = True
                phase = 'passed'
            if time.monotonic() - last > 1 or success:
                row = dict(elapsed=round(elapsed, 2), phase=phase, **state)
                print(json.dumps(row), flush=True)
                log.write(json.dumps(row) + '\n'); log.flush()
                last = time.monotonic()
            if success:
                break
finally:
    if paused_detector is not None:
        os.kill(paused_detector, signal.SIGCONT)
    velocity(0)
    if not success:
        subprocess.run([str(binary.parent / 'px4-commander'), 'land'], check=False)
    stop.set(); thread.join(timeout=2)
    node.destroy_node(); rclpy.shutdown()
if not success:
    raise SystemExit('FAIL: flight did not finish within 120 seconds; see .run logs')
if args.require_marker_handover:
    print('Marker handover: ' + json.dumps(handover), flush=True)
    assert all(handover[k] for k in ('both_frames', 'blend_frames', 'small_frames', 'finished')), 'Expected both IDs, weighted transition, small-marker use and FINISHED'
    assert handover['unapproved_small_used'] == 0, 'Unapproved small marker was used'
if args.require_pad_landing:
    print('Touchdown ground truth: ' + json.dumps(touchdown_truth), flush=True)
    assert touchdown_truth is not None, 'Missing simulator ground truth at touchdown'
    assert abs(touchdown_truth['dx_m']) < .5 and abs(touchdown_truth['dy_m']) < .5, 'Touchdown was outside the pad center area'
    if world == 'starex_moving':
        # x500 model origin is below base_link; its skids rest ~13 mm above
        # that origin. The marker plane is 3 mm above the roof collider.
        assert -.08 < touchdown_truth['dz_m'] < .08, 'Expected vehicle contact on the roof, not on the ground'
    assert touchdown_truth['target_speed_mps'] is not None and abs(touchdown_truth['target_speed_mps'] - abs(commanded_speed)) < max(.1, abs(commanded_speed)*.1), 'Measured pad speed did not match the command'
print(f'PASS: landing and automatic disarm (target speed {args.speed} m/s)', flush=True)
