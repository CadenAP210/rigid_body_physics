// Demo and test scenes. Units: metres, kilograms, seconds.

import { Body, box, circle, polygon, regularPolygon } from './body.js';
import { RevoluteJoint, DistanceJoint } from './joints.js';
import { rng, vec } from './math.js';
import { World } from './world.js';

function ground(world, width = 40, y = -0.5) {
  return world.add(new Body(box(width, 1), { position: vec(0, y), density: 0, friction: 0.6 }));
}

/** A pyramid of boxes, `base` boxes wide. */
export function pyramid(base = 20, opts = {}) {
  const world = new World(opts);
  ground(world);
  const s = 1;
  for (let row = 0; row < base; row++) {
    for (let i = 0; i < base - row; i++) {
      const x = (i - (base - row - 1) / 2) * (s * 1.02);
      world.add(new Body(box(s, s), { position: vec(x, s / 2 + row * s), friction: 0.6 }));
    }
  }
  return world;
}

/** A single column of boxes. */
export function tower(height = 10, opts = {}) {
  const world = new World(opts);
  ground(world);
  for (let i = 0; i < height; i++) world.add(new Body(box(1, 1), { position: vec(0, 0.5 + i), friction: 0.6 }));
  return world;
}

/** A rope bridge of planks joined by hinges, anchored at both ends, with some things dropped on it. */
export function bridge(planks = 24, opts = {}) {
  const world = new World(opts);
  const g = ground(world, 60, -8);
  const w = 1;
  const x0 = (-planks * w) / 2;
  const left = world.add(new Body(box(1, 1), { position: vec(x0 - 0.5, 4), density: 0 }));
  let prev = left;
  const bodies = [];
  for (let i = 0; i < planks; i++) {
    const p = world.add(new Body(box(w, 0.2), { position: vec(x0 + w / 2 + i * w, 4.4), density: 2, friction: 0.6 }));
    world.addJoint(new RevoluteJoint(prev, p, vec(x0 + i * w, 4.4)));
    bodies.push(p);
    prev = p;
  }
  const right = world.add(new Body(box(1, 1), { position: vec(x0 + planks * w + 0.5, 4), density: 0 }));
  world.addJoint(new RevoluteJoint(prev, right, vec(x0 + planks * w, 4.4)));
  const r = rng(3);
  for (let i = 0; i < 12; i++) {
    const shape = i % 3 === 0 ? circle(0.4 + 0.2 * r()) : i % 3 === 1 ? box(0.8, 0.8) : regularPolygon(5, 0.5);
    world.add(new Body(shape, { position: vec(x0 + 3 + r() * (planks - 6), 7 + i * 1.2), density: 1 }));
  }
  void g;
  return world;
}

/** A pendulum: a small heavy disc hinged to a fixed point, released from angle theta0. */
export function pendulum(theta0 = Math.PI / 3, length = 2, opts = {}) {
  const world = new World({ ...opts });
  const pivot = world.add(new Body(circle(0.05), { position: vec(0, 0), density: 0 }));
  const bob = world.add(new Body(circle(0.1), { position: vec(length * Math.sin(theta0), -length * Math.cos(theta0)), density: 10 }));
  world.addJoint(new RevoluteJoint(pivot, bob, vec(0, 0)));
  return { world, pivot, bob };
}

/** A box resting on a slope of angle `angle` with friction coefficient mu. */
export function incline(angle, mu, opts = {}) {
  const world = new World(opts);
  const slope = world.add(new Body(box(40, 1), { position: vec(0, 0), angle, density: 0, friction: mu }));
  const n = vec(-Math.sin(angle), Math.cos(angle));
  const block = world.add(new Body(box(1, 1), { position: vec(n.x * 1.0, n.y * 1.0), angle, friction: mu }));
  return { world, slope, block };
}

/** Pendulums hanging in a row with tiny gaps (a Newton's cradle). */
export function cradle(n = 5, opts = {}) {
  const world = new World({ ...opts, gravity: vec(0, -9.81) });
  const top = world.add(new Body(box(8, 0.2), { position: vec(0, 4), density: 0 }));
  const r = 0.4;
  const balls = [];
  for (let i = 0; i < n; i++) {
    const x = (i - (n - 1) / 2) * (2 * r + 0.001);
    const ball = world.add(new Body(circle(r), { position: vec(x, 1), density: 5, restitution: 1, friction: 0 }));
    world.addJoint(new DistanceJoint(top, ball, vec(x, 4), vec(x, 1)));
    balls.push(ball);
  }
  // pull the first ball back
  const L = 3;
  const th = 0.7;
  const b = balls[0];
  const ax = b.position.x;
  b.position = vec(ax - L * Math.sin(th), 4 - L * Math.cos(th));
  return { world, balls };
}

/** Assorted shapes raining into a box. */
export function rain(count = 150, opts = {}) {
  const world = new World(opts);
  ground(world, 24);
  world.add(new Body(box(1, 20), { position: vec(-12, 10), density: 0 }));
  world.add(new Body(box(1, 20), { position: vec(12, 10), density: 0 }));
  const r = rng(7);
  for (let i = 0; i < count; i++) {
    const k = i % 4;
    const shape =
      k === 0 ? circle(0.3 + 0.3 * r()) : k === 1 ? box(0.5 + r(), 0.5 + r()) : k === 2 ? regularPolygon(3 + Math.floor(r() * 5), 0.4 + 0.3 * r()) : polygon([vec(-0.6, -0.3), vec(0.6, -0.3), vec(0.2, 0.4), vec(-0.3, 0.4)]);
    world.add(new Body(shape, { position: vec(-10 + 20 * r(), 4 + i * 0.25), angle: r() * 6, friction: 0.5, restitution: 0.1 }));
  }
  return world;
}

export const DEMOS = {
  pyramid: () => pyramid(20),
  bridge: () => bridge(24),
  rain: () => rain(150),
  cradle: () => cradle(5).world,
  tower: () => tower(15),
};
