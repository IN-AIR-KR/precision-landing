import test from 'node:test';
import assert from 'node:assert/strict';
import {landingPoint} from './static/landing-pad.mjs';

function pose(t, positions, stamps = t, quaternion = [0,0,0,1]) {
  return {t, fields: {
    source_stamp_ns: stamps,
    ...Object.fromEntries(['x','y','z'].map((a,k) => ['pose_position_'+a,positions.map(p=>p[k])])),
    ...Object.fromEntries(['x','y','z','w'].map((a,k) => ['pose_orientation_'+a,t.map(()=>quaternion[k])])),
  }};
}
const landed = {t:[0,1,3],fields:{landed:[1,0,1]}};
const descent = {t:[2],strings:{state:['APPROACH']}};

test('initial ground state is ignored; moving marker uses simultaneous ground truth at touchdown', () => {
  const r=landingPoint({
    '/pl/control/status':descent,
    '/fmu/out/vehicle_land_detected_v1':landed,
    '/pl/sim/vehicle_pose':pose([1,3],[[0,0,5],[100.556,.075,0]]),
    '/pl/sim/marker_pose':pose([1,3],[[-15,0,0],[100,0,0]]),
  });
  assert.equal(r.t,3);assert.equal(r.estimated,false);
  assert.ok(Math.abs(r.point[0]-.556)<1e-9);assert.equal(r.point[1],.075);
});

test('world displacement is rotated into marker axes', () => {
  const r=landingPoint({
    '/pl/control/status':descent,
    '/fmu/out/vehicle_land_detected':landed,
    '/pl/sim/vehicle_pose':pose([3],[[1,0,0]]),
    '/pl/sim/marker_pose':pose([3],[[0,0,0]],[3],[0,0,Math.SQRT1_2,Math.SQRT1_2]),
  });
  assert.ok(Math.abs(r.point[0])<1e-9);assert.ok(Math.abs(r.point[1]+1)<1e-9);
});

test('missing landing or unsynchronized/stale ground truth does not invent a touchdown', () => {
  assert.equal(landingPoint({'/fmu/out/vehicle_land_detected':{t:[0,1],fields:{landed:[1,1]}}}).point,undefined);
  for (const marker of [pose([3],[[0,0,0]],[999]),pose([2],[[0,0,0]],[3])]) {
    assert.equal(landingPoint({'/pl/control/status':descent,'/fmu/out/vehicle_land_detected':landed,
      '/pl/sim/vehicle_pose':pose([3],[[1,0,0]]),'/pl/sim/marker_pose':marker}).point,undefined);
  }
});

test('real flight uses recent recorded KF, labels it estimated, and rejects stale/future estimates', () => {
  const topics={'/pl/control/status':descent,'/fmu/out/vehicle_land_detected':landed,
    '/fmu/out/vehicle_local_position':{t:[3],fields:{x:[10.1],y:[20.2],z:[0],xy_valid:[1],z_valid:[1]}},
    '/pl/target_pose_world':pose([2.95],[[10,20,0]])};
  const r=landingPoint(topics);assert.equal(r.estimated,true);
  assert.ok(Math.abs(r.point[0]-.1)<1e-9);assert.ok(Math.abs(r.point[1]-.2)<1e-9);
  for (const t of [2,3.01]) {
    topics['/pl/target_pose_world']=pose([t],[[10,20,0]]);
    assert.equal(landingPoint(topics).point,undefined);
  }
});

test('ARM landed chatter before descent is not treated as touchdown', () => {
  const result=landingPoint({'/pl/control/status':descent,
    '/fmu/out/vehicle_land_detected':{t:[0,.5,.9,1,3],fields:{landed:[1,0,1,0,1]}},
    '/pl/sim/vehicle_pose':pose([.9,3],[[0,0,0],[5.1,0,0]]),
    '/pl/sim/marker_pose':pose([.9,3],[[-15,0,0],[5,0,0]])});
  assert.equal(result.t,3);assert.ok(Math.abs(result.point[0]-.1)<1e-9);
});
