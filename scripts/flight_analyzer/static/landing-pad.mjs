// Landing coordinates come from recorded samples, never a viewer-side filter.
function topic(topics, name) {
  const key = '/fmu/out/' + name;
  return topics[key] || Object.entries(topics).find(([k]) => /^_v\d+$/.test(k.slice(key.length)) && k.startsWith(key))?.[1];
}

function nearest(stream, t, maxAge = .2, pastOnly = false) {
  if (!stream) return null;
  let best = -1, gap = Infinity;
  stream.t.forEach((stamp, i) => {
    const delta = t-stamp;
    if ((!pastOnly || delta >= 0) && Math.abs(delta) < gap) { best = i; gap = Math.abs(delta); }
  });
  return best >= 0 && gap <= maxAge ? best : null;
}

function xyz(stream, i, prefix = 'pose_position_') {
  const values = ['x','y','z'].map(axis => stream?.fields[prefix+axis]?.[i]);
  return values.every(Number.isFinite) ? values : null;
}

function localPoint(displacement, stream, i) {
  const q = ['x','y','z','w'].map(axis => stream.fields['pose_orientation_'+axis]?.[i]);
  if (!q.every(Number.isFinite) || Math.hypot(...q) < 1e-9) return null;
  const norm = Math.hypot(...q), [x,y,z,w] = q.map(v => v/norm);
  // Transpose of marker-to-world rotation: world displacement -> marker axes.
  return [
    (1-2*(y*y+z*z))*displacement[0] + 2*(x*y+z*w)*displacement[1] + 2*(x*z-y*w)*displacement[2],
    2*(x*y-z*w)*displacement[0] + (1-2*(x*x+z*z))*displacement[1] + 2*(y*z+x*w)*displacement[2],
  ];
}

export function landingPoint(topics) {
  const land = topic(topics, 'vehicle_land_detected');
  // PX4 can briefly toggle landed during ARM while still on the ground.
  // Prefer descent entry; other flights need recorded vertical travel first.
  const control = topics['/pl/control/status'];
  const descent = control?.t.find((t,i) => ['APPROACH','FINAL_APPROACH','LANDING'].includes(control.strings?.state?.[i]));
  let flightStart = descent;
  if (flightStart === undefined) {
    const local = topic(topics,'vehicle_local_position');
    const positions = local || topics['/pl/sim/vehicle_pose'];
    const z = positions?.fields[local ? 'z' : 'pose_position_z'];
    const first = z?.find(Number.isFinite);
    flightStart = positions?.t.find((t,i) => Number.isFinite(z?.[i]) && Math.abs(z[i]-first) > .5);
  }
  if (flightStart === undefined) return {message: '착륙 전환 기록이 없습니다.'};
  let airborne = false, t = null;
  for (let i=0; i<(land?.t.length || 0); i++) {
    const flag = land.fields.landed?.[i];
    if (flag === 0 || flag === false) airborne = true;
    if (airborne && land.t[i] >= flightStart && (flag === 1 || flag === true)) { t = land.t[i]; break; }
  }
  if (t === null) return {message: '착륙 전환 기록이 없습니다.'};
  const vehicle = topics['/pl/sim/vehicle_pose'], marker = topics['/pl/sim/marker_pose'];
  if (vehicle && marker) {
    // Match capture/source stamps before selecting the pair nearest touchdown.
    const stamps = marker.fields.source_stamp_ns;
    if (!stamps) return {t, message: '동일 시각의 실제 마커 위치가 없습니다.'};
    const lookup = new Map(stamps.map((s,i) => [s,i]));
    let pair = null, gap = Infinity;
    vehicle.t.forEach((stamp,i) => {
      const j = lookup.get(vehicle.fields.source_stamp_ns?.[i]);
      if (j !== undefined && Math.abs(stamp-t) < gap && Math.abs(marker.t[j]-t) <= .2) {
        pair = [i,j]; gap = Math.abs(stamp-t);
      }
    });
    if (!pair || gap > .2) return {t, message: '착륙 시각과 동기화된 실제 위치가 없습니다.'};
    const [i,j] = pair, drone = xyz(vehicle,i), target = xyz(marker,j);
    const point = drone && target && localPoint(drone.map((v,k) => v-target[k]), marker,j);
    return point ? {t, point, source: 'Gazebo 실제 위치', estimated: false} : {t, message: '마커 위치 또는 자세가 유효하지 않습니다.'};
  }
  const local = topic(topics, 'vehicle_local_position'), estimate = topics['/pl/target_pose_world'];
  const i = nearest(local,t), j = nearest(estimate,t,.2,true);
  if (i === null || j === null) return {t, message: '착륙 시각의 마커 위치가 없습니다. 실기체는 최근 KF 기록이 필요합니다.'};
  if (local.fields.xy_valid?.[i] === 0 || local.fields.z_valid?.[i] === 0) return {t, message: '착륙 시각의 기체 위치가 유효하지 않습니다.'};
  const drone = xyz(local,i,''), target = xyz(estimate,j);
  const point = drone && target && localPoint(drone.map((v,k) => v-target[k]),estimate,j);
  return point ? {t, point, source: '비행 중 KF 추정', estimated: true} : {t, message: '착륙 위치 추정에 필요한 기록이 없습니다.'};
}

export class LandingPad {
  constructor(canvas, status) {
    this.canvas = canvas; this.status = status;
    this.image = new Image(); this.image.onload = () => this.draw();
    this.image.src = '/api/landing-marker.png';
    this.observer = new ResizeObserver(() => this.draw()); this.observer.observe(canvas);
  }

  load(record) {
    this.result = landingPoint(record.topics);
    this.layout = record.marker_layout;
    const r = this.result;
    document.getElementById('landing-errors').hidden = !r.point;
    if (r.point) {
      const signed = value => `${value > 0 ? '+' : ''}${(value*100).toFixed(1)} cm`;
      document.getElementById('landing-error-x').textContent = signed(r.point[0]);
      document.getElementById('landing-error-y').textContent = signed(r.point[1]);
      document.getElementById('landing-error-distance').textContent = `${(Math.hypot(...r.point)*100).toFixed(1)} cm`;
    }
    this.status.textContent = r.point
      ? `${r.source} · t=${r.t.toFixed(2)}s · 가로/세로는 마커 평면 기준${r.point.some(v=>Math.abs(v)>4) ? ' · 점은 표시 범위 밖' : ''}${r.estimated ? ' · 실제 착륙 오차가 아닌 추정치' : ''}`
      : r.message;
    this.draw();
  }

  draw() {
    const canvas = this.canvas, size = canvas.clientWidth;
    if (!size) return;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = Math.round(size*ratio); canvas.height = canvas.width;
    const ctx = canvas.getContext('2d'); ctx.scale(ratio,ratio);
    ctx.fillStyle = '#111827'; ctx.fillRect(0,0,size,size);
    const point = this.result?.point;
    const extent = Math.min(4,Math.max(.8,...(point || []).map(v => Math.abs(v)+.18)));
    const scale = (size-68)/(2*extent), mid=size/2;
    ctx.strokeStyle = '#334155'; ctx.lineWidth=1;
    ctx.beginPath(); ctx.moveTo(24,mid);ctx.lineTo(size-24,mid);ctx.moveTo(mid,24);ctx.lineTo(mid,size-24);ctx.stroke();
    const layout = this.layout;
    if (layout && this.image.complete && this.image.naturalWidth) {
      const side = layout.outer_size_m*11/9*scale;
      ctx.imageSmoothingEnabled=false;ctx.drawImage(this.image,mid-side/2,mid-side/2,side,side);
    }
    ctx.fillStyle='#cbd5e1';ctx.font='12px system-ui';ctx.textAlign='right';ctx.fillText('+X',size-12,mid-7);ctx.textAlign='left';ctx.fillText('+Y',mid+7,20);
    if (point) {
      const x=mid+Math.max(-extent,Math.min(extent,point[0]))*scale;
      const y=mid-Math.max(-extent,Math.min(extent,point[1]))*scale;
      ctx.fillStyle='#ef4444';
      ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fill();
    }
    ctx.fillStyle='#94a3b8';ctx.font='11px system-ui';ctx.textAlign='left';
    ctx.fillText(layout ? `ID35 ${(layout.outer_size_m*100).toFixed(0)}cm / ID228 ${(layout.outer_size_m/9*100).toFixed(0)}cm${layout.assumed?' · 기본 규격':''}` : '마커 이미지·크기 미확인',12,size-12);
    ctx.textAlign='right';ctx.fillText(`축 범위 ±${extent.toFixed(2)}m`,size-12,size-12);
  }
}
