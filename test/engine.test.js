import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Body, World, box, circle, collide, ellipticK, massProperties, polygon, regularPolygon, rng, scenes, vec } from '../src/index.js';

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg ?? ''} ${a} vs ${b} (tol ${tol})`);

test('mass properties of standard shapes', () => {
  const b = massProperties(box(2, 3));
  close(b.area, 6, 1e-12);
  close(b.inertia, (6 * (4 + 9)) / 12, 1e-12, 'box: m (w^2 + h^2) / 12');
  const c = massProperties(circle(0.5));
  close(c.inertia, (Math.PI * 0.25 * 0.25) / 2, 1e-12, 'disc: m r^2 / 2');
  const hex = massProperties(regularPolygon(6, 1));
  close(hex.area, (3 * Math.sqrt(3)) / 2, 1e-12, 'hexagon area');
  // an off-centre triangle is re-centred on its centroid
  const tri = polygon([vec(10, 10), vec(13, 10), vec(10, 13)]);
  const cx = tri.vertices.reduce((s, v) => s + v.x, 0) / 3;
  close(cx, 0, 1e-12);
  assert.throws(() => polygon([vec(0, 0), vec(0, 1), vec(1, 0)]), /counter-clockwise/);
});

test('box-on-box manifold: two points, correct normal and depth', () => {
  const a = new Body(box(2, 2), { position: vec(0, 0) });
  const b = new Body(box(1, 1), { position: vec(0.2, 1.4) });
  const m = collide(a, b);
  assert.equal(m.points.length, 2);
  close(m.normal.x, 0, 1e-12);
  close(m.normal.y, 1, 1e-12);
  for (const p of m.points) close(p.separation, -0.1, 1e-12);
  assert.equal(collide(a, new Body(box(1, 1), { position: vec(0, 1.6) })), null);
});

test('circle manifolds', () => {
  const m = collide(new Body(circle(1), { position: vec(0, 0) }), new Body(circle(1), { position: vec(1.5, 0) }));
  close(m.normal.x, 1, 1e-12);
  close(m.points[0].separation, -0.5, 1e-12);
  const pc = collide(new Body(box(2, 2), { position: vec(0, 0) }), new Body(circle(0.5), { position: vec(1.3, 1.3) }));
  // the circle touches the corner: normal along the diagonal
  close(pc.normal.x, Math.SQRT1_2, 1e-9);
  close(pc.points[0].separation, Math.hypot(0.3, 0.3) - 0.5, 1e-9);
  const cp = collide(new Body(circle(0.5), { position: vec(0, 1.3) }), new Body(box(2, 2), { position: vec(0, 0) }));
  close(cp.normal.y, -1, 1e-12, 'normal points from A (circle) to B (box)');
});

function separatedByBruteForce(a, b) {
  // project both shapes onto 3600 directions; separated if any gap
  const pts = (body) => (body.shape.type === 'circle' ? null : body.worldVertices());
  const pa = pts(a);
  const pb = pts(b);
  for (let i = 0; i < 3600; i++) {
    const t = (Math.PI * i) / 3600;
    const d = vec(Math.cos(t), Math.sin(t));
    const proj = (body, p) => {
      if (!p) {
        const c = body.position.x * d.x + body.position.y * d.y;
        return [c - body.shape.radius, c + body.shape.radius];
      }
      const v = p.map((q) => q.x * d.x + q.y * d.y);
      return [Math.min(...v), Math.max(...v)];
    };
    const [a0, a1] = proj(a, pa);
    const [b0, b1] = proj(b, pb);
    if (a1 < b0 - 1e-6 || b1 < a0 - 1e-6) return true;
  }
  return false;
}

test('narrow phase agrees with a brute-force separating-axis check on random pairs', () => {
  const r = rng(42);
  const shapes = [() => box(0.5 + r(), 0.5 + r()), () => regularPolygon(3 + Math.floor(r() * 6), 0.3 + r() * 0.7), () => circle(0.3 + r() * 0.6)];
  let overlaps = 0;
  for (let i = 0; i < 2000; i++) {
    const a = new Body(shapes[i % 3](), { position: vec(0, 0), angle: r() * 7 });
    const b = new Body(shapes[Math.floor(r() * 3)](), { position: vec((r() - 0.5) * 3, (r() - 0.5) * 3), angle: r() * 7 });
    const m = collide(a, b);
    const sep = separatedByBruteForce(a, b);
    if (m && m.points.every((p) => p.separation > -1e-3)) continue; // grazing: either answer is fine
    assert.equal(m === null, sep, `pair ${i}`);
    if (m) {
      overlaps++;
      close(Math.hypot(m.normal.x, m.normal.y), 1, 1e-9);
    }
  }
  assert.ok(overlaps > 300);
});

test('broad phase finds every overlapping pair that brute force finds', () => {
  const world = scenes.rain(120);
  for (let i = 0; i < 200; i++) world.step(1 / 60);
  const pairs = new Set(world.broadPhase().map(([a, b]) => `${a.id},${b.id}`));
  const bs = world.bodies;
  for (let i = 0; i < bs.length; i++)
    for (let j = i + 1; j < bs.length; j++) {
      const [a, b] = bs[i].id < bs[j].id ? [bs[i], bs[j]] : [bs[j], bs[i]];
      if (a.isStatic && b.isStatic) continue;
      if (collide(a, b)) assert.ok(pairs.has(`${a.id},${b.id}`), 'missed pair');
    }
});

test('momentum and angular momentum are conserved exactly in zero gravity', () => {
  const world = new World({ gravity: vec(0, 0) });
  const r = rng(5);
  for (let i = 0; i < 40; i++) {
    const shape = i % 2 ? circle(0.3 + 0.2 * r()) : box(0.4 + 0.4 * r(), 0.4 + 0.4 * r());
    world.add(new Body(shape, { position: vec((r() - 0.5) * 8, (r() - 0.5) * 8), velocity: vec((r() - 0.5) * 6, (r() - 0.5) * 6), angularVelocity: r() * 4 - 2, friction: 0.5, restitution: 0.5 }));
  }
  const p0 = world.totalMomentum();
  let contacts = 0;
  for (let i = 0; i < 600; i++) {
    world.step(1 / 60);
    contacts += world.stats.contacts;
  }
  const p1 = world.totalMomentum();
  assert.ok(contacts > 100, 'bodies should collide');
  close(p1.px, p0.px, 1e-9);
  close(p1.py, p0.py, 1e-9);
  close(p1.L, p0.L, 1e-8);
});

test('elastic head-on collision of equal discs swaps their velocities', () => {
  const world = new World({ gravity: vec(0, 0) });
  const a = world.add(new Body(circle(0.5), { position: vec(-2, 0), velocity: vec(3, 0), restitution: 1, friction: 0 }));
  const b = world.add(new Body(circle(0.5), { position: vec(2, 0), velocity: vec(-1, 0), restitution: 1, friction: 0 }));
  const e0 = world.kineticEnergy();
  for (let i = 0; i < 120; i++) world.step(1 / 120);
  close(a.velocity.x, -1, 1e-6);
  close(b.velocity.x, 3, 1e-6);
  close(world.kineticEnergy(), e0, 1e-6 * e0);
});

test('a dropped ball bounces to e^2 times its height', () => {
  for (const e of [0.5, 0.8]) {
    const world = new World();
    world.add(new Body(box(10, 1), { position: vec(0, -0.5), density: 0, restitution: e }));
    const h = 2;
    const ball = world.add(new Body(circle(0.1), { position: vec(0, h + 0.1), restitution: e }));
    let peak = 0;
    let bounced = false;
    for (let i = 0; i < 2000; i++) {
      world.step(1 / 1000);
      if (ball.velocity.y > 0) bounced = true;
      if (bounced) peak = Math.max(peak, ball.position.y - 0.1);
      if (bounced && ball.velocity.y < 0) break;
    }
    close(peak, e * e * h, 0.02 * h, `e = ${e}`);
  }
});

test('friction: a box sticks below the friction angle and slides with a = g (sin - mu cos) above it', () => {
  const g = 9.81;
  const stick = scenes.incline(0.3, 0.5); // tan 0.3 = 0.31 < 0.5
  for (let i = 0; i < 300; i++) stick.world.step(1 / 60);
  assert.ok(Math.hypot(stick.block.velocity.x, stick.block.velocity.y) < 1e-3, 'should stay put');
  const angle = 0.5;
  const mu = 0.3;
  const slide = scenes.incline(angle, mu);
  for (let i = 0; i < 60; i++) slide.world.step(1 / 60);
  const v0 = Math.hypot(slide.block.velocity.x, slide.block.velocity.y);
  for (let i = 0; i < 60; i++) slide.world.step(1 / 60);
  const v1 = Math.hypot(slide.block.velocity.x, slide.block.velocity.y);
  close(v1 - v0, g * (Math.sin(angle) - mu * Math.cos(angle)), 0.01 * g);
});

test('pendulum period matches the exact large-amplitude formula', () => {
  const theta0 = Math.PI / 3;
  const L = 2;
  const { world, bob } = scenes.pendulum(theta0, L);
  const Ip = bob.inertia + bob.mass * L * L;
  const exact = 4 * Math.sqrt(Ip / (bob.mass * 9.81 * L)) * ellipticK(Math.sin(theta0 / 2));
  let prev = bob.position.x;
  const t = [];
  while (t.length < 4) {
    world.step(1 / 1000);
    if (prev > 0 && bob.position.x <= 0) t.push(world.time);
    prev = bob.position.x;
  }
  close((t[3] - t[0]) / 3, exact, 1e-3 * exact);
});

test('a 20-wide pyramid comes to rest standing up', () => {
  const world = scenes.pyramid(20);
  const start = world.bodies.map((b) => ({ ...b.position }));
  for (let i = 0; i < 600; i++) world.step(1 / 60);
  let maxMove = 0;
  world.bodies.forEach((b, i) => (maxMove = Math.max(maxMove, Math.hypot(b.position.x - start[i].x, b.position.y - start[i].y))));
  assert.ok(maxMove < 0.1, `max displacement ${maxMove}`);
  assert.ok(world.kineticEnergy() < 1e-3);
});
