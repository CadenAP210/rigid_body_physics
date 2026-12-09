// The world: broad phase, contact constraints, joints and the time step.
//
// Velocities are solved with sequential impulses (Catto 2005): each contact and joint is fixed in turn, many
// times per step, with impulses clamped on their running totals rather than per iteration (so a contact can push
// but never pull, and friction stays inside its cone). Totals are kept from step to step to warm-start the next
// solve. Overlap left over is removed with a Baumgarte position bias, ignoring a small allowed penetration (slop)
// so resting contacts do not jitter.

import { collide } from './collide.js';
import { cross, crossSV, dot, sub, vec } from './math.js';

export class World {
  constructor(opts = {}) {
    this.gravity = opts.gravity ?? vec(0, -9.81);
    this.iterations = opts.iterations ?? 10;
    this.warmStarting = opts.warmStarting ?? true;
    this.baumgarte = opts.baumgarte ?? 0.2;
    this.slop = opts.slop ?? 0.005;
    this.restitutionThreshold = opts.restitutionThreshold ?? 0.5;
    this.bodies = [];
    this.joints = [];
    this.contacts = new Map(); // pair key -> contact
    this.time = 0;
    this.stats = { pairsTested: 0, contacts: 0 };
  }

  add(body) {
    this.bodies.push(body);
    return body;
  }

  addJoint(joint) {
    this.joints.push(joint);
    return joint;
  }

  remove(body) {
    this.bodies = this.bodies.filter((b) => b !== body);
    this.joints = this.joints.filter((j) => j.a !== body && j.b !== body);
    for (const [k, c] of this.contacts) if (c.a === body || c.b === body) this.contacts.delete(k);
  }

  /** Candidate pairs by sweep and prune along x. */
  broadPhase() {
    const items = this.bodies.map((b) => ({ b, box: b.aabb() }));
    items.sort((p, q) => p.box.minX - q.box.minX);
    const pairs = [];
    for (let i = 0; i < items.length; i++) {
      const A = items[i];
      for (let j = i + 1; j < items.length; j++) {
        const B = items[j];
        if (B.box.minX > A.box.maxX) break;
        if (A.b.isStatic && B.b.isStatic) continue;
        if (B.box.minY > A.box.maxY || B.box.maxY < A.box.minY) continue;
        pairs.push(A.b.id < B.b.id ? [A.b, B.b] : [B.b, A.b]);
      }
    }
    return pairs;
  }

  findContacts() {
    const pairs = this.broadPhase();
    this.stats.pairsTested = pairs.length;
    const next = new Map();
    for (const [a, b] of pairs) {
      if (this.joints.some((j) => j.noCollide && ((j.a === a && j.b === b) || (j.a === b && j.b === a)))) continue;
      const m = collide(a, b);
      if (!m) continue;
      const key = a.id * 1048576 + b.id;
      const old = this.contacts.get(key);
      const points = m.points.map((p) => {
        // carry the accumulated impulses of a matching point over from the last step
        const prev = old && this.warmStarting ? old.points.find((q) => q.id === p.id) : null;
        return { ...p, Pn: prev ? prev.Pn : 0, Pt: prev ? prev.Pt : 0 };
      });
      next.set(key, {
        a,
        b,
        normal: m.normal,
        points,
        friction: Math.sqrt(a.friction * b.friction),
        restitution: Math.max(a.restitution, b.restitution),
      });
    }
    this.contacts = next;
    this.stats.contacts = next.size;
  }

  step(dt) {
    const bodies = this.bodies;
    const g = this.gravity;
    // 1. forces -> velocities
    for (const b of bodies) {
      if (b.isStatic) continue;
      b.velocity.x += dt * (b.gravityScale * g.x + b.force.x * b.invMass);
      b.velocity.y += dt * (b.gravityScale * g.y + b.force.y * b.invMass);
      b.angularVelocity += dt * b.torque * b.invInertia;
    }
    // 2. collisions
    this.findContacts();
    const inv_dt = 1 / dt;
    for (const c of this.contacts.values()) this.preStep(c, inv_dt);
    for (const j of this.joints) j.preStep(inv_dt, this.warmStarting);
    // 3. solve velocities
    for (let it = 0; it < this.iterations; it++) {
      for (const j of this.joints) j.solve();
      for (const c of this.contacts.values()) this.solveContact(c);
    }
    // 4. velocities -> positions
    for (const b of bodies) {
      if (b.isStatic) continue;
      b.position.x += dt * b.velocity.x;
      b.position.y += dt * b.velocity.y;
      b.angle += dt * b.angularVelocity;
      b.syncRotation();
      b.force.x = 0;
      b.force.y = 0;
      b.torque = 0;
    }
    this.time += dt;
  }

  preStep(c, inv_dt) {
    const { a, b, normal: n } = c;
    const t = vec(n.y, -n.x);
    for (const p of c.points) {
      p.rA = sub(p.point, a.position);
      p.rB = sub(p.point, b.position);
      const rnA = cross(p.rA, n);
      const rnB = cross(p.rB, n);
      p.massN = 1 / (a.invMass + b.invMass + a.invInertia * rnA * rnA + b.invInertia * rnB * rnB);
      const rtA = cross(p.rA, t);
      const rtB = cross(p.rB, t);
      p.massT = 1 / (a.invMass + b.invMass + a.invInertia * rtA * rtA + b.invInertia * rtB * rtB);
      // relative normal velocity before solving, for restitution
      const dv = sub(add2(b.velocity, crossSV(b.angularVelocity, p.rB)), add2(a.velocity, crossSV(a.angularVelocity, p.rA)));
      const vn = dot(dv, n);
      p.bias = -this.baumgarte * inv_dt * Math.min(0, p.separation + this.slop);
      if (vn < -this.restitutionThreshold && c.restitution > 0) p.bias = Math.max(p.bias, -c.restitution * vn);
      if (this.warmStarting) {
        const P = { x: p.Pn * n.x + p.Pt * t.x, y: p.Pn * n.y + p.Pt * t.y };
        applyPair(a, b, P, p.rA, p.rB);
      } else {
        p.Pn = 0;
        p.Pt = 0;
      }
    }
  }

  solveContact(c) {
    const { a, b, normal: n } = c;
    const t = vec(n.y, -n.x);
    for (const p of c.points) {
      // friction: keep the total tangential impulse within mu x the normal impulse
      let dv = relVel(a, b, p);
      const vt = dot(dv, t);
      const maxPt = c.friction * p.Pn;
      const oldT = p.Pt;
      p.Pt = Math.max(-maxPt, Math.min(maxPt, oldT - p.massT * vt));
      const dPt = p.Pt - oldT;
      applyPair(a, b, { x: dPt * t.x, y: dPt * t.y }, p.rA, p.rB);
      // normal: the total impulse may push but never pull
      dv = relVel(a, b, p);
      const vn = dot(dv, n);
      const oldN = p.Pn;
      p.Pn = Math.max(0, oldN + p.massN * (p.bias - vn));
      const dPn = p.Pn - oldN;
      applyPair(a, b, { x: dPn * n.x, y: dPn * n.y }, p.rA, p.rB);
    }
  }

  totalMomentum() {
    let px = 0;
    let py = 0;
    let L = 0;
    for (const b of this.bodies) {
      if (b.isStatic) continue;
      px += b.mass * b.velocity.x;
      py += b.mass * b.velocity.y;
      L += b.mass * cross(b.position, b.velocity) + b.inertia * b.angularVelocity;
    }
    return { px, py, L };
  }

  kineticEnergy() {
    return this.bodies.reduce((s, b) => s + (b.isStatic ? 0 : b.kineticEnergy()), 0);
  }
}

function add2(a, b) {
  return { x: a.x + b.x, y: a.y + b.y };
}

function relVel(a, b, p) {
  return {
    x: b.velocity.x - b.angularVelocity * p.rB.y - a.velocity.x + a.angularVelocity * p.rA.y,
    y: b.velocity.y + b.angularVelocity * p.rB.x - a.velocity.y - a.angularVelocity * p.rA.x,
  };
}

/** apply impulse P to b and -P to a at the given offsets */
export function applyPair(a, b, P, rA, rB) {
  a.velocity.x -= a.invMass * P.x;
  a.velocity.y -= a.invMass * P.y;
  a.angularVelocity -= a.invInertia * cross(rA, P);
  b.velocity.x += b.invMass * P.x;
  b.velocity.y += b.invMass * P.y;
  b.angularVelocity += b.invInertia * cross(rB, P);
}
