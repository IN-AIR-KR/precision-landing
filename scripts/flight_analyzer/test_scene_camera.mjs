import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import * as THREE from './static/vendor/three/three.module.min.js';
import {cameraModel} from './static/scene-data.mjs';
import {CameraFrustum} from './static/camera-frustum.mjs';

function topics(distortion = {}) {
  return {'/pl/camera/camera_info': {t: [0], fields: {
    width: [640], height: [480], k_0: [320], k_1: [0], k_2: [320], k_4: [320], k_5: [240],
    ...distortion,
  }}};
}

function close(actual, expected, tolerance = 1e-6) {
  assert.equal(actual.length, expected.length);
  actual.forEach((v, i) => assert.ok(Math.abs(v-expected[i]) < tolerance, `${actual} != ${expected}`));
}

test('calibrated image corners include aspect ratio and asymmetric principal point', () => {
  const data = topics();
  close(cameraModel(data).rays[0], [-1, -.75, 1]);
  close(cameraModel(data).rays[2], [1, .75, 1]);
  data['/pl/camera/camera_info'].fields.k_2 = [300];
  close(cameraModel(data).rays[0], [-300/320, -.75, 1]);
});

test('raw distorted image corners are unprojected through the lens model', () => {
  const camera = cameraModel(topics({d_0: [.1]}));
  camera.rays.forEach(([x, y], i) => {
    const radial = 1 + .1*(x*x+y*y);
    close([x*radial, y*radial], [[-1,-.75],[1,-.75],[1,.75],[-1,.75]][i]);
  });
});

test('missing or unsupported calibration is not replaced by invented FOV', () => {
  assert.equal(cameraModel({}), null);
  assert.equal(cameraModel(topics({k_0: [0]})), null);
  const data = topics({d_0: [.1]});
  data['/pl/camera/camera_info'].strings = {distortion_model: ['equidistant']};
  assert.equal(cameraModel(data), null);
});

test('recorded mounting has priority; old logs explicitly use assumed downward mount', () => {
  const data = topics();
  assert.equal(cameraModel(data).assumed, true);
  close(cameraModel(data).position, [0,0,.1]);
  data['/pl/sim/vehicle_pose'] = {};
  close(cameraModel(data).position, [0,0,-.1]);
  const saved = {position: [.2,0,.1], rotation: [1,0,0,0]};
  close(cameraModel(data, saved).position, saved.position);
  data['/pl/monitor/status'] = {t: [0], fields: Object.fromEntries(
    [['position_0',.3],['position_1',0],['position_2',.2],['rotation_0',1],
     ['rotation_1',0],['rotation_2',0],['rotation_3',0]].map(([key,v]) => ['camera_extrinsic_'+key,[v]]))};
  const camera = cameraModel(data, saved);
  assert.equal(camera.assumed, false);
  close(camera.position, [.3,0,.2]);
});

function mountedCamera(roll = 0) {
  const drone = new THREE.Group();
  drone.position.set(2,3,5);
  drone.quaternion.set(Math.SQRT1_2,Math.SQRT1_2,0,0).multiply(
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1,0,0),roll));
  const frustum = new CameraFrustum(cameraModel(topics()));
  drone.add(frustum);
  frustum.update();
  return frustum;
}

function corners(frustum) {
  return [1,2,3,4].map(i => new THREE.Vector3().fromBufferAttribute(
    frustum.vertices,i).applyMatrix4(frustum.matrixWorld).toArray());
}

test('FRD mounting and NED attitude put the camera below the drone and rays on the plane', () => {
  const frustum = mountedCamera();
  close(frustum.origin.toArray(), [2,3,4.9]);
  const points = corners(frustum);
  points.forEach(p => assert.ok(Math.abs(p[2]) < 1e-6));
  close(points[0], [2-4.9,3+.75*4.9,0]);
  close(points[2], [2+4.9,3-.75*4.9,0]);
});

test('body roll tilts the optical volume and moves its footprint', () => {
  const frustum = mountedCamera(Math.PI/6);
  const points = corners(frustum);
  points.forEach(p => assert.ok(Math.abs(p[2]) < 1e-6));
  assert.ok(points.reduce((sum,p) => sum+p[0],0)/4 < frustum.origin.x-1);
});

test('view rays stay bounded and geometry is reused during playback', () => {
  const frustum = mountedCamera();
  const vertices = frustum.vertices;
  frustum.parent.position.z = 500;
  frustum.update();
  assert.equal(frustum.vertices, vertices);
  for (const point of corners(frustum)) {
    assert.ok(new THREE.Vector3(...point).distanceTo(frustum.origin) <= 100.00001);
  }
  frustum.parent.position.z = 0;
  frustum.update();
  assert.equal(frustum.visible, false);
});

test('simulation wide lens has 124x95 degree coverage and reaches the plane at 15 m', () => {
  const sdf = readFileSync(new URL('../../simulation/gz/models/mono_cam/model.sdf', import.meta.url), 'utf8');
  const value = tag => Number(sdf.match(new RegExp(`<${tag}>([^<]+)</${tag}>`))[1]);
  const [width, height, fx, fy, cx, cy] = ['width','height','fx','fy','cx','cy'].map(value);
  close([2*Math.atan(width/(2*fx))*180/Math.PI, 2*Math.atan(height/(2*fy))*180/Math.PI], [124,95]);
  const model = cameraModel({'/pl/camera/camera_info': {t: [0], fields: {
    width: [width], height: [height], k_0: [fx], k_1: [0], k_2: [cx], k_4: [fy], k_5: [cy],
  }}}, {position: [0,0,-.1], rotation: [0,0,0,1]});
  const drone = new THREE.Group();
  drone.position.z = 15;
  drone.quaternion.set(Math.SQRT1_2,Math.SQRT1_2,0,0);
  const frustum = new CameraFrustum(model);
  drone.add(frustum);
  frustum.update();
  const points = corners(frustum);
  points.forEach(point => assert.ok(Math.abs(point[2]) < 1e-5));
  const extent = axis => Math.max(...points.map(p => p[axis])) - Math.min(...points.map(p => p[axis]));
  // Portrait mounting puts the wide axis along body north (viewer ENU Y).
  assert.ok(Math.abs(extent(0) - 2*15.1*Math.tan(47.5*Math.PI/180)) < 1e-4);
  assert.ok(Math.abs(extent(1) - 2*15.1*Math.tan(62*Math.PI/180)) < 1e-4);
});
