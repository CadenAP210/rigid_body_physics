// Reproduces every number in the README:  node scripts/experiments.js
// Writes results/results.json. Takes about a minute.

import { writeFileSync, mkdirSync } from 'node:fs';
import { Body, World, box, circle, ellipticK, scenes, vec } from '../src/index.js';

const out = {};
const log = (...a) => console.log(...a);
mkdirSync('results', { recursive: true });

// ---------------------------------------------------------------- stacking
log('== Stacking: 10 s at 60 Hz ==');
out.stacking = [];
for (const [name, make] of [
  ['tower of 10', (o) => scenes.tower(10, o)],
  ['pyramid of 210', (o) => scenes.pyramid(20, o)],
]) {
  for (const warm of [true, false]) {
    for (const iterations of [2, 4, 8, 16, 32]) {
      const world = make({ iterations, warmStarting: warm });
      const start = world.bodies.map((b) => ({ ...b.position }));
      for (let i = 0; i < 600; i++) world.step(1 / 60);
      let maxMove = 0;
      world.bodies.forEach((b, i) => (maxMove = Math.max(maxMove, Math.hypot(b.position.x - start[i].x, b.position.y - start[i].y))));
      const ke = world.kineticEnergy();
      const standing = maxMove < 0.5;
      out.stacking.push({ scene: name, warm, iterations, maxMove, ke, standing });
      log(`  ${name.padEnd(15)} warm start ${warm ? 'on ' : 'off'}  ${String(iterations).padStart(2)} iterations: max displacement ${maxMove.toFixed(3)} m, KE ${ke.toExponential(1)} J  ${standing ? 'standing' : 'COLLAPSED'}`);
    }
  }
}

// ---------------------------------------------------------------- pendulum
log('\n== Pendulum (60 degrees, 2 m arm): period and energy ==');
const theta0 = Math.PI / 3;
const L = 2;
out.pendulum = [];
for (const hz of [60, 120, 240, 480, 960, 1920]) {
  const { world, bob } = scenes.pendulum(theta0, L);
  const Ip = bob.inertia + bob.mass * L * L;
  const exact = 4 * Math.sqrt(Ip / (bob.mass * 9.81 * L)) * ellipticK(Math.sin(theta0 / 2));
  const energy = () => 0.5 * bob.mass * (bob.velocity.x ** 2 + bob.velocity.y ** 2) + 0.5 * bob.inertia * bob.angularVelocity ** 2 + bob.mass * 9.81 * bob.position.y;
  const e0 = energy();
  let prev = bob.position.x;
  const t = [];
  while (world.time < 30) {
    world.step(1 / hz);
    if (prev > 0 && bob.position.x <= 0) {
      // interpolate the crossing time
      const frac = prev / (prev - bob.position.x);
      t.push(world.time - (1 - frac) / hz);
    }
    prev = bob.position.x;
  }
  const period = (t[t.length - 1] - t[0]) / (t.length - 1);
  const drift = (energy() - e0) / (bob.mass * 9.81 * L * (1 - Math.cos(theta0)));
  out.pendulum.push({ hz, period, exact, relError: (period - exact) / exact, energyDrift: drift });
  log(`  ${String(hz).padStart(4)} Hz: period ${period.toFixed(5)} s (exact ${exact.toFixed(5)}), error ${(100 * (period - exact) / exact).toFixed(4)}%, energy after 30 s ${(100 * drift).toFixed(2)}% of the swing`);
}
// ---------------------------------------------------------------- bouncing
log('\n== Bouncing: rebound height / drop height (theory e^2) ==');
out.bounce = [];
for (const e of [0.2, 0.4, 0.6, 0.8, 0.95]) {
  const world = new World();
  world.add(new Body(box(10, 1), { position: vec(0, -0.5), density: 0, restitution: e }));
  const h = 2;
  const ball = world.add(new Body(circle(0.1), { position: vec(0, h + 0.1), restitution: e }));
  let peak = 0;
  let up = false;
  for (let i = 0; i < 5000; i++) {
    world.step(1 / 1000);
    if (ball.velocity.y > 0) up = true;
    if (up) peak = Math.max(peak, ball.position.y - 0.1);
    if (up && ball.velocity.y < 0) break;
  }
  out.bounce.push({ e, ratio: peak / h, theory: e * e });
  log(`  e = ${e}: ${(peak / h).toFixed(4)} (theory ${(e * e).toFixed(4)})`);
}

// ---------------------------------------------------------------- friction
log('\n== Box on a slope: acceleration vs g (sin - mu cos) ==');
out.incline = [];
for (const [deg, mu] of [[15, 0.4], [25, 0.4], [30, 0.2], [40, 0.5], [50, 0.8]]) {
  const a = (deg * Math.PI) / 180;
  const { world, block } = scenes.incline(a, mu);
  for (let i = 0; i < 30; i++) world.step(1 / 120);
  const v0 = Math.hypot(block.velocity.x, block.velocity.y);
  for (let i = 0; i < 120; i++) world.step(1 / 120);
  const v1 = Math.hypot(block.velocity.x, block.velocity.y);
  const measured = v1 - v0;
  const theory = Math.max(0, 9.81 * (Math.sin(a) - mu * Math.cos(a)));
  out.incline.push({ deg, mu, measured, theory });
  log(`  ${deg} degrees, mu ${mu}: ${measured.toFixed(4)} m/s^2 (theory ${theory.toFixed(4)})`);
}

// ---------------------------------------------------------------- performance
log('\n== Speed: shapes piled in a bin, 10 iterations ==');
out.speed = [];
for (const n of [100, 200, 400, 800]) {
  const world = scenes.rain(n);
  for (let i = 0; i < 900; i++) world.step(1 / 60);
  const t = performance.now();
  for (let i = 0; i < 120; i++) world.step(1 / 60);
  const ms = (performance.now() - t) / 120;
  const total = world.bodies.length;
  out.speed.push({ bodies: total, msPerStep: ms, contacts: world.stats.contacts, pairsTested: world.stats.pairsTested, allPairs: (total * (total - 1)) / 2 });
  log(`  ${String(total).padStart(4)} bodies: ${ms.toFixed(2)} ms/step, ${world.stats.contacts} touching pairs, ${world.stats.pairsTested} pairs tested of ${(total * (total - 1)) / 2}`);
}

// ---------------------------------------------------------------- Newton's cradle
log("\n== Newton's cradle ==");
{
  const { world, balls } = scenes.cradle(5);
  let first = null;
  for (let i = 0; i < 4000; i++) {
    world.step(1 / 2000);
    if (!first && world.stats.contacts > 0) first = world.time;
    if (first && world.time > first + 0.05) break;
  }
  const v = balls.map((b) => b.velocity.x);
  out.cradle = { velocities: v };
  log(`  ball velocities 50 ms after impact: ${v.map((x) => x.toFixed(3)).join(', ')}`);
}

writeFileSync('results/results.json', JSON.stringify(out, null, 1));
log('\nwrote results/results.json');
