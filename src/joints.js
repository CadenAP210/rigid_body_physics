// Joints: velocity constraints solved with the same sequential impulses as contacts.

import { cross, rotate, rotateInv, sub, vec } from './math.js';
import { applyPair } from './world.js';

/** Pins a point of body a to a point of body b (a hinge). Anchor is given in world coordinates. */
export class RevoluteJoint {
  constructor(a, b, anchor, opts = {}) {
    this.a = a;
    this.b = b;
    this.localA = rotateInv(sub(anchor, a.position), a.c, a.s);
    this.localB = rotateInv(sub(anchor, b.position), b.c, b.s);
    this.P = vec();
    this.baumgarte = opts.baumgarte ?? 0.2;
    this.noCollide = opts.noCollide ?? true;
  }

  preStep(inv_dt, warm) {
    const { a, b } = this;
    this.rA = rotate(this.localA, a.c, a.s);
    this.rB = rotate(this.localB, b.c, b.s);
    const { rA, rB } = this;
    const mA = a.invMass;
    const mB = b.invMass;
    const iA = a.invInertia;
    const iB = b.invInertia;
    // effective mass matrix K = (mA + mB) I + iA [rA]x^T [rA]x + iB [rB]x^T [rB]x, inverted
    const k11 = mA + mB + iA * rA.y * rA.y + iB * rB.y * rB.y;
    const k12 = -iA * rA.x * rA.y - iB * rB.x * rB.y;
    const k22 = mA + mB + iA * rA.x * rA.x + iB * rB.x * rB.x;
    const det = k11 * k22 - k12 * k12;
    this.M = det !== 0 ? [k22 / det, -k12 / det, k11 / det] : [0, 0, 0];
    const pA = { x: a.position.x + rA.x, y: a.position.y + rA.y };
    const pB = { x: b.position.x + rB.x, y: b.position.y + rB.y };
    const err = sub(pB, pA);
    this.bias = { x: -this.baumgarte * inv_dt * err.x, y: -this.baumgarte * inv_dt * err.y };
    this.error = Math.hypot(err.x, err.y);
    if (warm) applyPair(a, b, this.P, rA, rB);
    else this.P = vec();
  }

  solve() {
    const { a, b, rA, rB, M } = this;
    const dv = {
      x: b.velocity.x - b.angularVelocity * rB.y - a.velocity.x + a.angularVelocity * rA.y,
      y: b.velocity.y + b.angularVelocity * rB.x - a.velocity.y - a.angularVelocity * rA.x,
    };
    const rx = this.bias.x - dv.x;
    const ry = this.bias.y - dv.y;
    const imp = { x: M[0] * rx + M[1] * ry, y: M[1] * rx + M[2] * ry };
    this.P.x += imp.x;
    this.P.y += imp.y;
    applyPair(a, b, imp, rA, rB);
  }
}

/** Keeps two anchor points (world coordinates) at a fixed distance: a rigid rod. */
export class DistanceJoint {
  constructor(a, b, anchorA, anchorB, opts = {}) {
    this.a = a;
    this.b = b;
    this.localA = rotateInv(sub(anchorA, a.position), a.c, a.s);
    this.localB = rotateInv(sub(anchorB, b.position), b.c, b.s);
    this.length = opts.length ?? Math.hypot(anchorB.x - anchorA.x, anchorB.y - anchorA.y);
    this.P = 0;
    this.baumgarte = opts.baumgarte ?? 0.2;
    this.noCollide = opts.noCollide ?? true;
  }

  preStep(inv_dt, warm) {
    const { a, b } = this;
    this.rA = rotate(this.localA, a.c, a.s);
    this.rB = rotate(this.localB, b.c, b.s);
    const d = sub({ x: b.position.x + this.rB.x, y: b.position.y + this.rB.y }, { x: a.position.x + this.rA.x, y: a.position.y + this.rA.y });
    const len = Math.hypot(d.x, d.y);
    this.u = len > 1e-12 ? { x: d.x / len, y: d.y / len } : vec(1, 0);
    const crA = cross(this.rA, this.u);
    const crB = cross(this.rB, this.u);
    const k = a.invMass + b.invMass + a.invInertia * crA * crA + b.invInertia * crB * crB;
    this.mass = k > 0 ? 1 / k : 0;
    this.bias = -this.baumgarte * inv_dt * (len - this.length);
    if (warm) applyPair(a, b, { x: this.P * this.u.x, y: this.P * this.u.y }, this.rA, this.rB);
    else this.P = 0;
  }

  solve() {
    const { a, b, rA, rB, u } = this;
    const dvx = b.velocity.x - b.angularVelocity * rB.y - a.velocity.x + a.angularVelocity * rA.y;
    const dvy = b.velocity.y + b.angularVelocity * rB.x - a.velocity.y - a.angularVelocity * rA.x;
    const imp = this.mass * (this.bias - (dvx * u.x + dvy * u.y));
    this.P += imp;
    applyPair(a, b, { x: imp * u.x, y: imp * u.y }, rA, rB);
  }
}

/** A soft spring that drags a point of a body toward a target (for picking things up with the mouse). */
export class MouseJoint {
  constructor(body, anchor, opts = {}) {
    this.a = null;
    this.b = body;
    this.localB = rotateInv(sub(anchor, body.position), body.c, body.s);
    this.target = { ...anchor };
    this.hertz = opts.hertz ?? 5;
    this.damping = opts.damping ?? 0.7;
    this.maxForce = opts.maxForce ?? 1000 * body.mass;
    this.P = vec();
    this.noCollide = false;
  }

  preStep(inv_dt) {
    const b = this.b;
    const dt = 1 / inv_dt;
    const omega = 2 * Math.PI * this.hertz;
    const k = b.mass * omega * omega;
    const c = 2 * b.mass * this.damping * omega;
    // soft constraint (Catto, "Soft Constraints", GDC 2011)
    this.gamma = 1 / (dt * (c + dt * k));
    const beta = (dt * k) * this.gamma;
    this.rB = rotate(this.localB, b.c, b.s);
    const r = this.rB;
    const iB = b.invInertia;
    const k11 = b.invMass + iB * r.y * r.y + this.gamma;
    const k12 = -iB * r.x * r.y;
    const k22 = b.invMass + iB * r.x * r.x + this.gamma;
    const det = k11 * k22 - k12 * k12;
    this.M = [k22 / det, -k12 / det, k11 / det];
    const p = { x: b.position.x + r.x, y: b.position.y + r.y };
    this.C = { x: (p.x - this.target.x) * beta, y: (p.y - this.target.y) * beta };
    this.P = vec();
    b.angularVelocity *= 0.98;
  }

  solve() {
    const b = this.b;
    const r = this.rB;
    const v = { x: b.velocity.x - b.angularVelocity * r.y, y: b.velocity.y + b.angularVelocity * r.x };
    const rx = -(v.x + this.C.x + this.gamma * this.P.x);
    const ry = -(v.y + this.C.y + this.gamma * this.P.y);
    let imp = { x: this.M[0] * rx + this.M[1] * ry, y: this.M[1] * rx + this.M[2] * ry };
    const old = { ...this.P };
    this.P.x += imp.x;
    this.P.y += imp.y;
    const maxP = this.maxForce / 60;
    const l = Math.hypot(this.P.x, this.P.y);
    if (l > maxP) {
      this.P.x *= maxP / l;
      this.P.y *= maxP / l;
    }
    imp = { x: this.P.x - old.x, y: this.P.y - old.y };
    b.velocity.x += b.invMass * imp.x;
    b.velocity.y += b.invMass * imp.y;
    b.angularVelocity += b.invInertia * cross(r, imp);
  }
}
