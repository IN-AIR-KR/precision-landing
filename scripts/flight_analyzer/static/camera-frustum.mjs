import * as THREE from './vendor/three/three.module.min.js';

// Display the calibrated image boundary, clipped to the ARM-height plane or
// 100 m along each ray. Wide-angle corners at 15 m altitude exceed the old
// 30 m cap. This is a view volume, not an obstacle/range estimate.
export class CameraFrustum extends THREE.Group {
  constructor(model) {
    super();
    this.position.set(...model.position);
    const [w, x, y, z] = model.rotation;
    this.quaternion.set(x, y, z, w).normalize();
    this.rays = model.rays.map(ray => new THREE.Vector3(...ray));
    this.vertices = new THREE.BufferAttribute(new Float32Array(15), 3);
    const sides = new THREE.BufferGeometry();
    sides.setAttribute('position', this.vertices);
    sides.setIndex([0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1]);
    const edges = new THREE.BufferGeometry();
    edges.setAttribute('position', this.vertices);
    edges.setIndex([0, 1, 0, 2, 0, 3, 0, 4, 1, 2, 2, 3, 3, 4, 4, 1]);
    const color = 0x77dced;
    const surface = new THREE.Mesh(sides, new THREE.MeshBasicMaterial({
      color, transparent: true, opacity: 0.08, side: THREE.DoubleSide, depthWrite: false,
    }));
    const outline = new THREE.LineSegments(edges, new THREE.LineBasicMaterial({
      color, transparent: true, opacity: 0.7, depthWrite: false,
    }));
    surface.frustumCulled = outline.frustumCulled = false;
    this.add(surface, outline);
    this.origin = new THREE.Vector3();
    this.orientation = new THREE.Quaternion();
    this.direction = new THREE.Vector3();
  }

  update() {
    this.getWorldPosition(this.origin);
    this.getWorldQuaternion(this.orientation);
    // Below the reference plane there is no meaningful downward footprint.
    this.visible = this.origin.z > 0.02;
    if (!this.visible) return;
    this.rays.forEach((ray, i) => {
      this.direction.copy(ray).applyQuaternion(this.orientation);
      const maximum = 100 / ray.length();
      const distance = this.direction.z < -1e-5
        ? Math.min(maximum, -this.origin.z / this.direction.z) : maximum;
      this.vertices.setXYZ(i + 1, ray.x*distance, ray.y*distance, ray.z*distance);
    });
    this.vertices.needsUpdate = true;
  }
}
