// Narrow phase: contact manifolds between pairs of shapes (after Box2D's b2Collide* routines).
//
// A manifold is { normal, points: [{ point, separation, id }] } or null. The normal points from body A to body B,
// separation is negative when the shapes overlap, and id names the features (edges, vertices) that touch so
// impulses can be carried over from one step to the next (warm starting).

import { dot, rotate, sub, vec } from './math.js';

function worldPoly(b) {
  const v = b.shape.vertices.map((p) => b.toWorld(p));
  const n = b.shape.normals.map((p) => rotate(p, b.c, b.s));
  return { v, n };
}

function circleCircle(a, b) {
  const d = sub(b.position, a.position);
  const dist2 = d.x * d.x + d.y * d.y;
  const r = a.shape.radius + b.shape.radius;
  if (dist2 > r * r) return null;
  const dist = Math.sqrt(dist2);
  const normal = dist > 1e-12 ? vec(d.x / dist, d.y / dist) : vec(0, 1);
  // contact point halfway between the two surfaces
  const pa = { x: a.position.x + normal.x * a.shape.radius, y: a.position.y + normal.y * a.shape.radius };
  const pb = { x: b.position.x - normal.x * b.shape.radius, y: b.position.y - normal.y * b.shape.radius };
  return { normal, points: [{ point: vec((pa.x + pb.x) / 2, (pa.y + pb.y) / 2), separation: dist - r, id: 0 }] };
}

/** polygon a against circle b */
function polygonCircle(a, b) {
  const { v, n } = worldPoly(a);
  const c = b.position;
  const r = b.shape.radius;
  let best = -Infinity;
  let edge = 0;
  for (let i = 0; i < v.length; i++) {
    const s = dot(n[i], sub(c, v[i]));
    if (s > r) return null;
    if (s > best) {
      best = s;
      edge = i;
    }
  }
  const v1 = v[edge];
  const v2 = v[(edge + 1) % v.length];
  if (best < 1e-12) {
    // centre inside the polygon: push out through the nearest face
    const normal = n[edge];
    const p = { x: c.x - normal.x * r, y: c.y - normal.y * r };
    const onFace = { x: c.x - normal.x * best, y: c.y - normal.y * best };
    return { normal, points: [{ point: vec((p.x + onFace.x) / 2, (p.y + onFace.y) / 2), separation: best - r, id: edge }] };
  }
  const u1 = dot(sub(c, v1), sub(v2, v1));
  const u2 = dot(sub(c, v2), sub(v1, v2));
  let normal;
  let closest;
  let id;
  if (u1 <= 0) {
    closest = v1;
    id = 100 + edge;
  } else if (u2 <= 0) {
    closest = v2;
    id = 100 + ((edge + 1) % v.length);
  } else {
    normal = n[edge];
    closest = { x: c.x - normal.x * best, y: c.y - normal.y * best };
    id = edge;
  }
  const d = sub(c, closest);
  const dist = Math.hypot(d.x, d.y);
  if (dist > r) return null;
  if (!normal) normal = vec(d.x / dist, d.y / dist);
  const p = { x: c.x - normal.x * r, y: c.y - normal.y * r };
  return { normal, points: [{ point: vec((p.x + closest.x) / 2, (p.y + closest.y) / 2), separation: dist - r, id }] };
}

/** max over edges of a of the min separation of b's vertices along that edge's normal */
function maxSeparation(pa, pb) {
  let best = -Infinity;
  let edge = 0;
  for (let i = 0; i < pa.v.length; i++) {
    const nrm = pa.n[i];
    const vi = pa.v[i];
    let m = Infinity;
    for (const w of pb.v) {
      const s = nrm.x * (w.x - vi.x) + nrm.y * (w.y - vi.y);
      if (s < m) m = s;
    }
    if (m > best) {
      best = m;
      edge = i;
    }
  }
  return { separation: best, edge };
}

function clip(points, normal, offset) {
  // keep the part of segment `points` with dot(normal, p) <= offset
  const out = [];
  const d0 = dot(normal, points[0].p) - offset;
  const d1 = dot(normal, points[1].p) - offset;
  if (d0 <= 0) out.push(points[0]);
  if (d1 <= 0) out.push(points[1]);
  if (d0 * d1 < 0) {
    const t = d0 / (d0 - d1);
    const p = { x: points[0].p.x + t * (points[1].p.x - points[0].p.x), y: points[0].p.y + t * (points[1].p.y - points[0].p.y) };
    out.push({ p, id: d0 > 0 ? points[0].id : points[1].id });
  }
  return out;
}

function polygonPolygon(a, b) {
  const pa = worldPoly(a);
  const pb = worldPoly(b);
  const sa = maxSeparation(pa, pb);
  if (sa.separation > 0) return null;
  const sb = maxSeparation(pb, pa);
  if (sb.separation > 0) return null;
  // prefer A's face unless B's is clearly better (avoids flip-flopping between steps)
  let ref = pa;
  let inc = pb;
  let edge = sa.edge;
  let flip = false;
  if (sb.separation > sa.separation + 1e-3) {
    ref = pb;
    inc = pa;
    edge = sb.edge;
    flip = true;
  }
  const nRef = ref.n[edge];
  // incident edge: the one most opposed to the reference normal
  let incEdge = 0;
  let minDot = Infinity;
  for (let i = 0; i < inc.n.length; i++) {
    const d = dot(nRef, inc.n[i]);
    if (d < minDot) {
      minDot = d;
      incEdge = i;
    }
  }
  const i2 = (incEdge + 1) % inc.v.length;
  let seg = [
    { p: inc.v[incEdge], id: incEdge },
    { p: inc.v[i2], id: i2 },
  ];
  const v1 = ref.v[edge];
  const v2 = ref.v[(edge + 1) % ref.v.length];
  const tangent = sub(v2, v1);
  const len = Math.hypot(tangent.x, tangent.y);
  const t = vec(tangent.x / len, tangent.y / len);
  seg = clip(seg, vec(-t.x, -t.y), -dot(t, v1));
  if (seg.length < 2) return null;
  seg = clip(seg, t, dot(t, v2));
  if (seg.length < 2) return null;
  const front = dot(nRef, v1);
  const points = [];
  for (const s of seg) {
    const sep = dot(nRef, s.p) - front;
    if (sep <= 0) {
      // contact point halfway between the incident vertex and the reference face
      const onRef = { x: s.p.x - nRef.x * sep, y: s.p.y - nRef.y * sep };
      points.push({ point: vec((s.p.x + onRef.x) / 2, (s.p.y + onRef.y) / 2), separation: sep, id: (flip ? 1 << 16 : 0) | (edge << 8) | s.id });
    }
  }
  if (points.length === 0) return null;
  return { normal: flip ? vec(-nRef.x, -nRef.y) : nRef, points };
}

export function collide(a, b) {
  const ta = a.shape.type;
  const tb = b.shape.type;
  if (ta === 'circle' && tb === 'circle') return circleCircle(a, b);
  if (ta === 'polygon' && tb === 'circle') return polygonCircle(a, b);
  if (ta === 'circle' && tb === 'polygon') {
    const m = polygonCircle(b, a);
    if (m) m.normal = vec(-m.normal.x, -m.normal.y);
    return m;
  }
  return polygonPolygon(a, b);
}
