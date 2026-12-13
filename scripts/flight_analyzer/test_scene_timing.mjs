import test from 'node:test';
import assert from 'node:assert/strict';
import {sceneData, sample} from './static/scene-data.mjs';
const pose = (times, x, sample_t) => ({t: times, sample_t, fields: {
  pose_position_x: x, pose_position_y: x.map(() => 0), pose_position_z: x.map(() => 0),
}});
test('truth motion interpolates using captured sample time despite late delivery', () => {
  const topics = {
    '/fmu/out/vehicle_local_position': {t:[0,.1,.2], fields:{x:[0,0,0], y:[0,0,0], z:[0,0,0]}},
    '/pl/sim/vehicle_pose': pose([0,.19,.195],[0,0,0],[0,.1,.2]),
    '/pl/sim/marker_pose': pose([0,.19,.195],[0,1,2],[0,.1,.2]),
  };
  assert.deepEqual(sample(sceneData(topics).truth,.15,.3),[1.5,0,0]);
  delete topics['/pl/sim/marker_pose'].sample_t;
  assert.ok(sample(sceneData(topics).truth,.15,.3)[0] < 1);
});
