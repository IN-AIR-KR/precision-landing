const XYZ = ["x", "y", "z"];
const POSE = XYZ.map((axis) => "pose_position_" + axis);

function px4(topics, name) {
  const prefix = "/fmu/out/" + name;
  return topics[prefix] || Object.entries(topics).find(([topic]) =>
    topic.startsWith(prefix + "_v") && /^\d+$/.test(topic.slice(prefix.length + 2)))?.[1];
}

function rows(topic, keys, valid = () => true, useSampleTime = false) {
  const result = topic?.t.map((received, i) => {
    const t = useSampleTime && Number.isFinite(topic.sample_t?.[i]) ? topic.sample_t[i] : received;
    const values = keys.map((key) => topic.fields[key]?.[i]);
    return valid(topic.fields, i) && values.every(Number.isFinite) ? [t, ...values] : [t];
  }) ?? [];
  return useSampleTime ? result.sort((a, b) => a[0] - b[0]) : result;
}

export function sample(rows, t, maxGap, interpolate = true) {
  let lo = 0, hi = rows.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (rows[mid][0] <= t) lo = mid + 1;
    else hi = mid;
  }
  const a = rows[lo - 1], b = rows[lo];
  if (!a || a.length === 1 || t - a[0] > maxGap) return null;
  if (!interpolate || !b || b.length === 1 || b[0] - a[0] > maxGap) return a.slice(1);
  const alpha = (t - a[0]) / (b[0] - a[0]);
  return a.slice(1).map((v, i) => v + alpha * (b[i + 1] - v));
}

const toEnu = ([t, n, e, d]) => n === undefined ? [t] : [t, e, n, -d];

function recordingOrigin(local, status) {
  const valid = local.filter((row) => row.length === 4);
  if (!valid.length) return {position: [0, 0, 0], source: "local"};

  const states = status?.fields.arming_state;
  // VehicleStatus defines ARMED as 2. ARM-triggered bags usually start already armed.
  const armIndex = states?.findIndex((state, i) => state === 2 && states[i - 1] === 1) ?? -1;
  if (armIndex >= 0) {
    const t = status.t[armIndex];
    const after = local.findIndex((row) => row[0] >= t);
    if (after >= 0 && local[after].length === 4) {
      const next = local[after];
      const prev = local[after - 1];
      if (next[0] === t || (prev?.length === 4 && next[0] - prev[0] <= 0.3)) {
        return {position: sample(local, t, 0.3), source: "arm"};
      }
    }
    const nearest = valid.reduce((a, b) => Math.abs(a[0] - t) <= Math.abs(b[0] - t) ? a : b);
    return {position: nearest.slice(1), source: "nearArm"};
  }
  return {position: valid[0].slice(1), source: "first"};
}

// Invert the Brown-Conrady lens model at each image corner. This avoids showing
// a rectified/pinhole FOV for a recorded raw, distorted camera image.
function undistort(xd, yd, d) {
  const [k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0, k4 = 0, k5 = 0, k6 = 0] = d;
  const distort = (x, y) => {
    const r2 = x*x + y*y, r4 = r2*r2, r6 = r4*r2;
    const radial = (1+k1*r2+k2*r4+k3*r6) / (1+k4*r2+k5*r4+k6*r6);
    return [x*radial+2*p1*x*y+p2*(r2+2*x*x), y*radial+p1*(r2+2*y*y)+2*p2*x*y];
  };
  let x = xd, y = yd;
  for (let i = 0; i < 20; i++) {
    const [u, v] = distort(x, y), ex = u-xd, ey = v-yd;
    if (Math.hypot(ex, ey) < 1e-9) return [x, y, 1];
    const step = 1e-6, a = distort(x+step, y), b = distort(x, y+step);
    const j00 = (a[0]-u)/step, j10 = (a[1]-v)/step;
    const j01 = (b[0]-u)/step, j11 = (b[1]-v)/step;
    const determinant = j00*j11-j01*j10;
    if (!Number.isFinite(determinant) || Math.abs(determinant) < 1e-12) return null;
    x -= (j11*ex-j01*ey)/determinant;
    y -= (-j10*ex+j00*ey)/determinant;
  }
  return null;
}

export function cameraModel(topics, recordedMount = null) {
  const info = topics['/pl/camera/camera_info'];
  if (!info) return null;
  const i = info.t.findIndex((_, n) => ['width', 'height', 'k_0', 'k_4'].every(
    (key) => Number.isFinite(info.fields[key]?.[n]) && info.fields[key][n] > 0));
  if (i < 0) return null;
  const f = info.fields, width = f.width[i], height = f.height[i];
  const fx = f.k_0[i], fy = f.k_4[i], cx = f.k_2?.[i], cy = f.k_5?.[i];
  const skew = f.k_1?.[i] ?? 0;
  if (![cx, cy, skew].every(Number.isFinite)) return null;
  const d = Array.from({length: 8}, (_, n) => f['d_' + n]?.[i] ?? 0);
  const model = info.strings?.distortion_model?.[i] || 'plumb_bob';
  if (!d.every(Number.isFinite) || (d.some(v => v !== 0) &&
      !['plumb_bob', 'rational_polynomial'].includes(model))) return null;
  const rays = [[0, 0], [width, 0], [width, height], [0, height]].map(([u, v]) => {
    const y = (v-cy)/fy;
    return undistort((u-cx-skew*y)/fx, y, d);
  });
  if (rays.some(ray => !ray || !ray.every(Number.isFinite))) return null;
  const status = topics['/pl/monitor/status'];
  const mountRows = rows(status, ['position_0', 'position_1', 'position_2',
    'rotation_0', 'rotation_1', 'rotation_2', 'rotation_3'].map(key => 'camera_extrinsic_' + key));
  const loggedMount = mountRows.find(row => row.length === 8);
  const validMount = mount => mount?.position?.length === 3 && mount?.rotation?.length === 4 &&
    [...mount.position, ...mount.rotation].every(Number.isFinite) && Math.hypot(...mount.rotation) > 1e-12;
  const statusMount = loggedMount ? {position: loggedMount.slice(1, 4), rotation: loggedMount.slice(4)} : null;
  const mount = validMount(statusMount) ? statusMount : validMount(recordedMount) ? recordedMount : null;
  const assumed = !mount;
  return {
    rays, width, height, assumed,
    position: mount?.position ?? [0, 0, topics['/pl/sim/vehicle_pose'] ? -0.1 : 0.1],
    rotation: mount?.rotation ?? [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
  };
}

export function sceneData(topics, recordedMount = null) {
  const local = rows(px4(topics, "vehicle_local_position"), XYZ, (f, i) =>
    (!f.xy_valid || f.xy_valid[i] === 1) && (!f.z_valid || f.z_valid[i] === 1)).map(toEnu);
  const gazeboVehicle = rows(topics["/pl/sim/vehicle_pose"], POSE, undefined, true);
  let offset = null;
  // Align Gazebo's origin to PX4's local origin once, at the first common position.
  // A fixed offset preserves subsequent position drift in the comparison.
  for (const [t, e, n, u] of local) {
    if (e === undefined) continue;
    const gazebo = sample(gazeboVehicle, t, 0.15);
    if (!gazebo) continue;
    offset = [e, n, u].map((v, i) => v - gazebo[i]);
    break;
  }
  const marker = rows(topics["/pl/sim/marker_pose"], POSE, undefined, true);
  const {position: origin, source: originSource} = recordingOrigin(local, px4(topics, "vehicle_status"));
  const shift = ([t, ...xyz]) => [t, ...xyz.map((v, i) => v - origin[i])];
  return {
    camera: cameraModel(topics, recordedMount),
    originSource,
    drone: local.map(shift),
    attitude: rows(px4(topics, "vehicle_attitude"), ["q_1", "q_2", "q_3", "q_0"]),
    estimate: rows(topics["/pl/target_pose_world"], POSE).map(toEnu).map(shift),
    hasTruth: marker.some((row) => row.length > 1),
    truth: offset ? marker.map(([t, ...xyz]) => shift([t, ...xyz.map((v, i) => v + offset[i])])) : [],
  };
}
