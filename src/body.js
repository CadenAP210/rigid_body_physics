// Shapes and rigid bodies.

import { cross, rotate, sub, vec } from './math.js';

/** A circle centred on the body's origin. */
export function circle(radius) {
  return { type: 'circle', radius };
}

/**
 * A convex polygon. Vertices are given counter-clockwise; they are re-centred on their centroid so the body's
 * origin is its centre of mass.
 */
export function polygon(points) {
  const n = points.length;
  if (n < 3) throw new Error('a polygon needs at least 3 vertices');
  let area = 0;
  let cx = 0;
  let cy = 0;
  for (let i = 0; i < n; i++) {
    const a = points[i];
    const b = points[(i + 1) % n];
    const c = cross(a, b);
    area += c / 2;
    cx += ((a.x + b.x) * c) / 6;
    cy += ((a.y + b.y) * c) / 6;
  }
  if (area <= 0) throw new Error('polygon vertices must be counter-clockwise');
  const centroid = vec(cx / area, cy / area);
  const vertices = points.map((p) => sub(p, centroid));
  for (let i = 0; i < n; i++) {
    const e = sub(vertices[(i + 1) % n], vertices[i]);
    if (cross(e, sub(vertices[(i + 2) % n], vertices[(i + 1) % n])) <= 0) throw new Error('polygon must be strictly convex');
  }
  const normals = vertices.map((v, i) => {
    const e = sub(vertices[(i + 1) % n], v);
    const l = Math.hypot(e.x, e.y);
    return vec(e.y / l, -e.x / l);
  });
  return { type: 'polygon', vertices, normals, centroidOffset: centroid };
}

export function box(width, height) {
  const w = width / 2;
  const h = height / 2;
  return polygon([vec(-w, -h), vec(w, -h), vec(w, h), vec(-w, h)]);
}

export function regularPolygon(n, radius) {
  const pts = [];
  for (let i = 0; i < n; i++) {
    const a = (2 * Math.PI * i) / n;
    pts.push(vec(radius * Math.cos(a), radius * Math.sin(a)));
  }
  return polygon(pts);
}

/** Area and moment of inertia per unit density, about the centre of mass. */
export function massProperties(shape) {
  if (shape.type === 'circle') {
    const a = Math.PI * shape.radius ** 2;
    return { area: a, inertia: (a * shape.radius ** 2) / 2 };
  }
  // sum of triangles (origin, v_i, v_i+1); the origin is the centroid
  const v = shape.vertices;
  let area = 0;
  let inertia = 0;
  for (let i = 0; i < v.length; i++) {
    const a = v[i];
    const b = v[(i + 1) % v.length];
    const c = cross(a, b);
    area += c / 2;
    inertia += (c / 12) * (a.x * a.x + a.x * b.x + b.x * b.x + a.y * a.y + a.y * b.y + b.y * b.y);
  }
  return { area, inertia };
}

let nextId = 0;

export class Body {
  /**
   * @param {object} shape  circle(...) or polygon(...)
   * @param {object} opts   position, angle, velocity, angularVelocity, density (0 = static), friction, restitution
   */
  constructor(shape, opts = {}) {
    this.id = nextId++;
    this.shape = shape;
    this.position = opts.position ? { ...opts.position } : vec();
    this.angle = opts.angle ?? 0;
    this.velocity = opts.velocity ? { ...opts.velocity } : vec();
    this.angularVelocity = opts.angularVelocity ?? 0;
    this.force = vec();
    this.torque = 0;
    this.friction = opts.friction ?? 0.6;
    this.restitution = opts.restitution ?? 0;
    this.gravityScale = opts.gravityScale ?? 1;
    const density = opts.density ?? 1;
    const mp = massProperties(shape);
    this.mass = density * mp.area;
    this.inertia = density * mp.inertia;
    this.invMass = this.mass > 0 ? 1 / this.mass : 0;
    this.invInertia = this.inertia > 0 ? 1 / this.inertia : 0;
    if (opts.fixedRotation) this.invInertia = 0;
    this.c = Math.cos(this.angle);
    this.s = Math.sin(this.angle);
    this.userData = opts.userData;
  }

  get isStatic() {
    return this.invMass === 0;
  }

  syncRotation() {
    this.c = Math.cos(this.angle);
    this.s = Math.sin(this.angle);
  }

  /** world position of a point given in body coordinates */
  toWorld(p) {
    const r = rotate(p, this.c, this.s);
    return { x: this.position.x + r.x, y: this.position.y + r.y };
  }

  worldVertices() {
    return this.shape.vertices.map((v) => this.toWorld(v));
  }

  aabb() {
    if (this.shape.type === 'circle') {
      const r = this.shape.radius;
      return { minX: this.position.x - r, minY: this.position.y - r, maxX: this.position.x + r, maxY: this.position.y + r };
    }
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    for (const v of this.shape.vertices) {
      const x = this.position.x + this.c * v.x - this.s * v.y;
      const y = this.position.y + this.s * v.x + this.c * v.y;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
    return { minX, minY, maxX, maxY };
  }

  applyImpulse(impulse, point) {
    this.velocity.x += impulse.x * this.invMass;
    this.velocity.y += impulse.y * this.invMass;
    this.angularVelocity += this.invInertia * cross(sub(point, this.position), impulse);
  }

  kineticEnergy() {
    return 0.5 * this.mass * (this.velocity.x ** 2 + this.velocity.y ** 2) + 0.5 * this.inertia * this.angularVelocity ** 2;
  }
}
